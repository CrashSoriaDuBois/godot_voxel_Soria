#include "voxel_mesher_blocky.h"
#include "../../constants/cube_tables.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/containers/span.h"
#include "../../util/godot/core/array.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/macros.h"
#include "../../util/math/conv.h"
#include "../../util/math/funcs.h"
// TODO GDX: String has no `operator+=`
#include "../../util/containers/container_funcs.h"
#include "../../util/godot/core/string.h"
#include "../../util/profiling.h"
#include "../../util/string/format.h"
#include "blocky_connected_textures.h"
#include "blocky_fluids_meshing_impl.h"
#include "blocky_light.h"
#include "blocky_lod_skirts.h"
#include "blocky_shadow_occluders.h"
#include <queue>

#include "../../storage/metadata/voxel_grid_metadata.h"

using namespace zylann::godot;

namespace zylann::voxel {

namespace blocky {

// Deterministic hash used to pick random tile variants.
// `world_cell` MUST be in world space (not block-local), otherwise every block would get the same pattern.
// The side is mixed in so the faces of a same cell do not all pick the same variant.
inline uint32_t hash_tile_cell(const Vector3i world_cell, const uint32_t side) {
	uint32_t h = zylann::hash_djb2_one_32(static_cast<uint32_t>(world_cell.x));
	h = zylann::hash_djb2_one_32(static_cast<uint32_t>(world_cell.y), h);
	h = zylann::hash_djb2_one_32(static_cast<uint32_t>(world_cell.z), h);
	h = zylann::hash_djb2_one_32(side, h);
	// Avalanche the hash so its low bits do not produce a checkerboard.
	h ^= h >> 16;
	h *= 0x85ebca6b;
	h ^= h >> 13;
	h *= 0xc2b2ae35;
	h ^= h >> 16;
	return h;
}

// CHANNEL_DATA7 (16-bit): [ random part : 8 ][ blob part : 8 ], 0 = automatic for that part
struct TileOverrideSampler {
	Span<const uint8_t> data8;
	Span<const uint16_t> data16;
	Span<const uint32_t> data32;
	uint32_t uniform_value = 0;
	bool dense = false;
	bool active = false;

	static TileOverrideSampler create(const VoxelBuffer &voxels) {
		const unsigned int ch = VoxelBuffer::CHANNEL_DATA7;
		TileOverrideSampler s;
		if (voxels.get_channel_compression(ch) == VoxelBuffer::COMPRESSION_UNIFORM) {
			s.uniform_value = static_cast<uint32_t>(voxels.get_voxel(0, 0, 0, ch));
			s.active = s.uniform_value != 0;
			return s;
		}
		Span<const uint8_t> raw;
		if (!voxels.get_channel_as_bytes_read_only(ch, raw)) {
			return s;
		}
		switch (voxels.get_channel_depth(ch)) {
			case VoxelBuffer::DEPTH_8_BIT: // only the blob part exists
				s.data8 = raw;
				break;
			case VoxelBuffer::DEPTH_16_BIT:
				s.data16 = raw.reinterpret_cast_to<const uint16_t>();
				break;
			case VoxelBuffer::DEPTH_32_BIT:
				s.data32 = raw.reinterpret_cast_to<const uint32_t>();
				break;
			default:
				return s; // unsupported depth: no override
		}
		s.dense = true;
		s.active = true;
		return s;
	}

	inline uint32_t get(const unsigned int voxel_index) const {
		if (!active) {
			return 0;
		}
		if (!dense) {
			return uniform_value;
		}
		if (data8.size() > 0) {
			return data8[voxel_index];
		}
		if (data16.size() > 0) {
			return data16[voxel_index];
		}
		return data32[voxel_index];
	}
};



inline bool contributes_to_ao(const BakedLibrary &lib, uint32_t voxel_id) {
	if (voxel_id < lib.models.size()) {
		const BakedModel &t = lib.models[voxel_id];
		return t.contributes_to_ao && t.cast_ao;
	}
	return true;
}

StdVector<int> &get_tls_index_offsets() {
	static thread_local StdVector<int> tls_index_offsets;
	return tls_index_offsets;
}

struct NavmeshSurface {
	StdVector<Vector3f> positions;
	StdVector<int> indices;
};

inline uint8_t encode_light(uint8_t color, uint8_t intensity) {
	return ((color & 0xF) << 4) | (intensity & 0xF);
}
inline uint8_t get_light_color(uint8_t v) {
	return (v >> 4) & 0xF;
}
inline uint8_t get_light_intensity(uint8_t v) {
	return v & 0xF;
}
// voxel subgrid

struct GridContext {
	StdVector<uint16_t> slot_by_index; // padded volume; 0 = not a grid, else entries index + 1
	StdVector<const VoxelGridMetadata *> entries;
	void clear() {
		slot_by_index.clear();
		entries.clear();
	}
};

GridContext &get_tls_grid_context() {
	static thread_local GridContext ctx;
	return ctx;
}

inline bool is_usable_cell(const BakedLibrary &lib, uint16_t id) {
	return id != AIR_ID && lib.has_model(id) && lib.models[id].fluid_index == NULL_FLUID_INDEX;
}

inline std::array<Vector3i, 6> make_tile_jumps(const Vector3i jump) {
	std::array<Vector3i, 6> t;
	// Same table as in generate_mesh, for any index layout (jump = steps along x, y, z)
	t[Cube::SIDE_NEGATIVE_X] = Vector3i(jump.z, -jump.y, -jump.x);
	t[Cube::SIDE_POSITIVE_X] = Vector3i(-jump.z, -jump.y, jump.x);
	t[Cube::SIDE_NEGATIVE_Y] = Vector3i(jump.x, -jump.z, -jump.y);
	t[Cube::SIDE_POSITIVE_Y] = Vector3i(jump.x, jump.z, jump.y);
	t[Cube::SIDE_NEGATIVE_Z] = Vector3i(-jump.x, -jump.y, -jump.z);
	t[Cube::SIDE_POSITIVE_Z] = Vector3i(jump.x, -jump.y, jump.z);
	return t;
}

// Fills (res+2)^3 ids: the grid's own cells plus a one-cell border taken from the neighboring voxels.
// Layout matches the mesher: y fastest, then x, then z.
template <typename Type_T>
void build_grid_neighborhood(
		uint16_t *out,
		const GridContext &grids,
		const VoxelGridMetadata &grid,
		Span<const Type_T> type_buffer,
		const int voxel_index,
		const int row_size,
		const int deck_size
) {
	const int res = grid.res;
	const int S = res + 2;
	for (int cz = -1; cz <= res; ++cz) {
		for (int cx = -1; cx <= res; ++cx) {
			for (int cy = -1; cy <= res; ++cy) {
				const int ox = cx < 0 ? -1 : (cx >= res ? 1 : 0);
				const int oy = cy < 0 ? -1 : (cy >= res ? 1 : 0);
				const int oz = cz < 0 ? -1 : (cz >= res ? 1 : 0);
				uint16_t id;
				if (ox == 0 && oy == 0 && oz == 0) {
					id = grid.cells[grid.index(cx, cy, cz)];
				} else {
					const int nidx = voxel_index + ox * row_size + oy + oz * deck_size;
					const uint16_t slot = grids.slot_by_index[nidx];
					if (slot != 0) {
						const VoxelGridMetadata &ng = *grids.entries[slot - 1];
						if (ng.res == res) {
							const int lx = ox < 0 ? res - 1 : (ox > 0 ? 0 : cx);
							const int ly = oy < 0 ? res - 1 : (oy > 0 ? 0 : cy);
							const int lz = oz < 0 ? res - 1 : (oz > 0 ? 0 : cz);
							id = ng.cells[ng.index(lx, ly, lz)];
						} else {
							id = 0;
						}
					} else {
						id = static_cast<uint16_t>(type_buffer[nidx]);
					}
				}
				out[(cy + 1) + (cx + 1) * S + (cz + 1) * S * S] = id;
			}
		}
	}
}

template <typename Type_T>
void emit_grid_voxel(
		StdVector<VoxelMesherBlocky::Arrays> &out_arrays_per_material,
		StdVector<int> &index_offsets,
		VoxelMesher::Output::CollisionSurface *collision_surface,
		int &collision_surface_index_offset,
		const BakedLibrary &library,
		const GridContext &grids,
		const VoxelGridMetadata &grid,
		Span<const Type_T> type_buffer,
		const int voxel_index,
		const int row_size,
		const int deck_size,
		const Vector3i padded_pos, // x, y, z in the padded buffer
		const Vector3i block_world_origin,
		const Color tint
) {
	const int res = grid.res;
	const float inv = 1.f / float(res);
	const Vector3f voxel_pos(padded_pos.x - 1, padded_pos.y - 1, padded_pos.z - 1);

	uint16_t hood[6 * 6 * 6];
	bool hood_built = false;
	const int S = res + 2;

	const auto positive_mod = [](int value, int modulus) {
		const int r = value % modulus;
		return r < 0 ? r + modulus : r;
	};

	for (int cz = 0; cz < res; ++cz) {
		for (int cx = 0; cx < res; ++cx) {
			for (int cy = 0; cy < res; ++cy) {
				const unsigned int idx = grid.index(cx, cy, cz);
				const uint16_t id = grid.cells[idx];
				if (!is_usable_cell(library, id)) {
					continue;
				}
				const BakedModel &bm = library.models[id];
				const BakedModel::Model &model = bm.model;
				Color color = bm.color * tint;
				if (grid.has_color) {
					color = color * VoxelGridMetadata::decode_color(grid.colors[idx]);
				}
				const Vector3f cell_pos = voxel_pos + Vector3f(cx, cy, cz) * inv;

				// Integer cell coordinates in world space, used by random and extended tiles
				const Vector3i cell_world = (block_world_origin + padded_pos) * res + Vector3i(cx, cy, cz);

				for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
					if ((model.empty_sides_mask & (1 << side)) != 0) {
						continue;
					}
					const Vector3i n = Cube::g_side_normals[side];
					const int nx = cx + n.x, ny = cy + n.y, nz = cz + n.z;
					if (nx >= 0 && ny >= 0 && nz >= 0 && nx < res && ny < res && nz < res) {
						const uint16_t nid = grid.cells[grid.index(nx, ny, nz)];
						if (is_usable_cell(library, nid) && library.models[nid].culls_neighbors) {
							continue;
						}
					}

					const FixedArray<BakedModel::SideSurface, MAX_SURFACES> *side_surfaces =
							&model.sides_surfaces[side];
					unsigned int surface_count = model.surface_count;

					// UV offset selected by the tile logic, applied while appending vertices (no per-face surface copy).
					Vector2f tile_uv_offset(0.f, 0.f);
					bool has_tile_uv_offset = false;
					const uint16_t tile_index = model.side_tiles[side];
					if (tile_index != std::numeric_limits<uint16_t>::max()) {
						const BakedLibrary::Tile &tile = library.tiles[tile_index];
						Vector2i ltpos;
						bool has_tile = true;

						switch (tile.type) {
							case TILE_BLOB9:
							case TILE_BLOB9_RANDOM: {
								if (!hood_built) {
									build_grid_neighborhood<Type_T>(
											hood, grids, grid, type_buffer, voxel_index, row_size, deck_size
									);
									hood_built = true;
								}
								const std::array<Vector3i, 6> tj = make_tile_jumps(Vector3i(S, 1, S * S));
								const uint32_t connection_mask = fetch_connection_mask(
										Span<const uint16_t>(hood, S * S * S),
										bm,
										id,
										(cy + 1) + (cx + 1) * S + (cz + 1) * S * S,
										rotate_tile_jump(tj[side], model.side_tile_rotations[side]),
										static_cast<Cube::Side>(side),
										library,
										tile.connect_to_covered
								);
								const uint32_t case_index = get_case_index_from_connection_mask(connection_mask);

								if (tile.type == TILE_BLOB9) {
									ltpos.x = case_index % BLOB9_DEFAULT_LAYOUT_SIZE_X;
									ltpos.y = case_index / BLOB9_DEFAULT_LAYOUT_SIZE_X;
								} else {
									const uint32_t h = hash_tile_cell(cell_world, side);

									uint32_t atlas_index;
									if (case_index == 26) {
										static constexpr uint8_t PLAIN_VARIANTS[4] = { 26, 47, 74, 95 };
										atlas_index = PLAIN_VARIANTS[h % 4];
									} else {
										atlas_index = case_index + (h % 2) * BLOB9_RANDOM_HALF_TILE_COUNT;
									}
									ltpos.x = atlas_index % BLOB9_DEFAULT_LAYOUT_SIZE_X;
									ltpos.y = atlas_index / BLOB9_DEFAULT_LAYOUT_SIZE_X;
								}
							} break;

							case TILE_RANDOM: {
								const uint32_t h = hash_tile_cell(cell_world, side);
								const uint32_t index = h % (tile.group_size_x * tile.group_size_y);
								ltpos.x = index % tile.group_size_x;
								ltpos.y = index / tile.group_size_x;
							} break;

							case TILE_EXTENDED: {
								int u = 0;
								int v = 0;
								switch (side) {
									case Cube::SIDE_LEFT: // +X
										u = -cell_world.z;
										v = -cell_world.y;
										break;
									case Cube::SIDE_RIGHT: // -X
										u = cell_world.z;
										v = -cell_world.y;
										break;
									case Cube::SIDE_TOP: // +Y
										u = cell_world.x;
										v = cell_world.z;
										break;
									case Cube::SIDE_BOTTOM: // -Y
										u = cell_world.x;
										v = -cell_world.z;
										break;
									case Cube::SIDE_BACK: // -Z
										u = -cell_world.x;
										v = -cell_world.y;
										break;
									case Cube::SIDE_FRONT: // +Z
										u = cell_world.x;
										v = -cell_world.y;
										break;
								}
								rotate_tile_coords(u, v, model.side_tile_rotations[side]);
								ltpos.x = positive_mod(u, tile.group_size_x);
								ltpos.y = positive_mod(v, tile.group_size_y);
							} break;

							default:
								has_tile = false; // TILE_SINGLE: already baked into the surfaces
								break;
						}

						if (has_tile) {
							tile_uv_offset = to_vec2f(ltpos) * tile.atlas_uv_step;
							has_tile_uv_offset = true;
						}
						
					}

					for (unsigned int s = 0; s < surface_count; ++s) {
						const BakedModel::Surface &surface = model.surfaces[s];
						const BakedModel::SideSurface &ss = (*side_surfaces)[s];
						const unsigned int vertex_count = ss.positions.size();
						const unsigned int index_count = ss.indices.size();
						if (vertex_count == 0) {
							continue;
						}
						VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];
						int &index_offset = index_offsets[surface.material_id];

						for (unsigned int i = 0; i < vertex_count; ++i) {
							arrays.positions.push_back(ss.positions[i] * inv + cell_pos);
							arrays.normals.push_back(to_vec3f(n));
							arrays.uvs.push_back(ss.uvs[i] + tile_uv_offset);
							arrays.colors.push_back(color);
						}
						if (ss.tangents.size() > 0) {
							const int at = arrays.tangents.size();
							arrays.tangents.resize(at + vertex_count * 4);
							memcpy(arrays.tangents.data() + at, ss.tangents.data(), vertex_count * 4 * sizeof(float));
						}
						for (unsigned int j = 0; j < index_count; ++j) {
							arrays.indices.push_back(index_offset + ss.indices[j]);
						}
						if (collision_surface != nullptr && surface.collision_enabled) {
							for (unsigned int i = 0; i < vertex_count; ++i) {
								collision_surface->positions.push_back(ss.positions[i] * inv + cell_pos);
							}
							for (unsigned int j = 0; j < index_count; ++j) {
								collision_surface->indices.push_back(collision_surface_index_offset + ss.indices[j]);
							}
							collision_surface_index_offset += vertex_count;
						}
						index_offset += vertex_count;
					}
				}
			}
		}
	}
}


//used by navmesh to desimate inner verts
static void merge_navmesh_polygons(
		const PackedVector3Array &tri_soup,
		PackedVector3Array &out_vertices,
		TypedArray<PackedInt32Array> &out_polygons
) {
	// Step 1: deduplicate vertices
	HashMap<Vector3, int> vert_map;

	for (int i = 0; i < tri_soup.size(); i++) {
		Vector3 v = tri_soup[i];
		if (!vert_map.has(v)) {
			vert_map[v] = out_vertices.size();
			out_vertices.push_back(v);
		}
	}

	// Build index list from deduplicated verts
	PackedInt32Array indices;
	indices.resize(tri_soup.size());
	int32_t *idx_w = indices.ptrw();
	for (int i = 0; i < tri_soup.size(); i++) {
		idx_w[i] = vert_map[tri_soup[i]];
	}

	const int tri_count = indices.size() / 3;

	// Step 2: build edge → triangle map
	// key: edge as (min_vert, max_vert)
	// value: up to 2 triangle indices
	struct Edge {
		int a, b;
		bool operator==(const Edge &o) const {
			return a == o.a && b == o.b;
		}
	};
	struct EdgeHasher {
		static uint32_t hash(const Edge &e) {
			return hash_murmur3_one_32(e.a) ^ hash_murmur3_one_32(e.b);
		}
	};

	HashMap<Edge, Vector<int>, EdgeHasher> edge_to_tris;
	// also store directed version for winding order recovery
	HashMap<Edge, std::pair<int, int>, EdgeHasher> edge_directed;

	for (int t = 0; t < tri_count; t++) {
		int v[3] = { indices[t * 3], indices[t * 3 + 1], indices[t * 3 + 2] };
		for (int e = 0; e < 3; e++) {
			int ea = v[e];
			int eb = v[(e + 1) % 3];
			Edge edge{ MIN(ea, eb), MAX(ea, eb) };
			edge_to_tris[edge].push_back(t);
			edge_directed[edge] = { ea, eb };
		}
	}

	// Step 3: mark dissolvable edges
	// dissolve if: shared by exactly 2 tris with same normal
	auto get_normal = [&](int t) -> Vector3 {
		Vector3 a = out_vertices[indices[t * 3 + 0]];
		Vector3 b = out_vertices[indices[t * 3 + 1]];
		Vector3 c = out_vertices[indices[t * 3 + 2]];
		return (b - a).cross(c - a).normalized();
	};

	HashSet<Edge, EdgeHasher> dissolvable;
	for (const auto &kv : edge_to_tris) {
		if (kv.value.size() == 2) {
			Vector3 n0 = get_normal(kv.value[0]);
			Vector3 n1 = get_normal(kv.value[1]);
			if (n0.is_equal_approx(n1)) {
				dissolvable.insert(kv.key);
			}
		}
		// size == 1 → boundary/air edge → keep automatically
	}

	// Step 4: union-find to group triangles across dissolvable edges
	Vector<int> parent;
	parent.resize(tri_count);
	for (int i = 0; i < tri_count; i++)
		parent.write[i] = i;

	std::function<int(int)> find = [&](int x) -> int {
		if (parent[x] != x)
			parent.write[x] = find(parent[x]);
		return parent[x];
	};

	for (const auto &kv : edge_to_tris) {
		if (!dissolvable.has(kv.key))
			continue;
		int ra = find(kv.value[0]);
		int rb = find(kv.value[1]);
		if (ra != rb)
			parent.write[ra] = rb;
	}

	// Step 5: group triangles by root
	HashMap<int, Vector<int>> groups;
	for (int t = 0; t < tri_count; t++) {
		groups[find(t)].push_back(t);
	}

	// Step 6: for each group extract boundary polygon
	for (const auto &kv : groups) {
		const Vector<int> &group_tris = kv.value;

		if (group_tris.size() == 1) {
			// single triangle, no merging
			int t = group_tris[0];
			PackedInt32Array poly;
			poly.resize(3);
			int32_t *w = poly.ptrw();
			w[0] = indices[t * 3 + 0];
			w[1] = indices[t * 3 + 1];
			w[2] = indices[t * 3 + 2];
			out_polygons.push_back(poly);
			continue;
		}

		// count edge appearances within this group
		HashMap<Edge, int, EdgeHasher> edge_count;
		HashMap<Edge, std::pair<int, int>, EdgeHasher> group_edge_directed;
		for (int t : group_tris) {
			int v[3] = { indices[t * 3], indices[t * 3 + 1], indices[t * 3 + 2] };
			for (int e = 0; e < 3; e++) {
				int ea = v[e];
				int eb = v[(e + 1) % 3];
				Edge edge{ MIN(ea, eb), MAX(ea, eb) };
				edge_count[edge]++;
				group_edge_directed[edge] = { ea, eb };
			}
		}

		// boundary edges appear exactly once
		HashMap<int, int> next_vert;
		for (const auto &ec : edge_count) {
			if (ec.value == 1) {
				auto &d = group_edge_directed[ec.key];
				next_vert[d.first] = d.second;
			}
		}

		if (next_vert.is_empty())
			continue;

		// walk boundary loop
		PackedInt32Array poly;
		int start = next_vert.begin()->key;
		int cur = start;
		do {
			poly.push_back(cur);
			cur = next_vert[cur];
		} while (cur != start && poly.size() < 64);

		out_polygons.push_back(poly);
	}
}

static constexpr float OVERLAY_NORMAL_OFFSET = 0.002f;

// Appends `layer_count` copies of the face that was just written (the last `vertex_count` vertices), each pushed
// further along the normal and with its own UV shift. Call right after `index_offset += vertex_count`.
inline void append_overlay_faces(
		VoxelMesherBlocky::Arrays &a,
		int &index_offset,
		const BakedModel::SideSurface &ss,
		const unsigned int vertex_count,
		const Vector3f normal,
		const Vector2f *uv_deltas,
		const unsigned int layer_count
) {
	const size_t p0 = a.positions.size() - vertex_count;
	const size_t n0 = a.normals.size() - vertex_count;
	const size_t u0 = a.uvs.size() - vertex_count;
	const size_t c0 = a.colors.size() - vertex_count;
	const bool has_tangents = ss.tangents.size() > 0;
	const size_t t0 = has_tangents ? a.tangents.size() - vertex_count * 4 : 0;

	a.positions.reserve(a.positions.size() + vertex_count * layer_count);
	a.normals.reserve(a.normals.size() + vertex_count * layer_count);
	a.uvs.reserve(a.uvs.size() + vertex_count * layer_count);
	a.colors.reserve(a.colors.size() + vertex_count * layer_count);

	for (unsigned int layer = 0; layer < layer_count; ++layer) {
		const Vector3f offset = normal * (OVERLAY_NORMAL_OFFSET * static_cast<float>(layer + 1));
		for (unsigned int i = 0; i < vertex_count; ++i) {
			const Vector3f p = a.positions[p0 + i] + offset;
			const Vector3f n = a.normals[n0 + i];
			const Vector2f uv = a.uvs[u0 + i] + uv_deltas[layer];
			const Color c = a.colors[c0 + i];
			a.positions.push_back(p);
			a.normals.push_back(n);
			a.uvs.push_back(uv);
			a.colors.push_back(c);
		}
		if (has_tangents) {
			for (unsigned int i = 0; i < vertex_count * 4; ++i) {
				const float t = a.tangents[t0 + i];
				a.tangents.push_back(t);
			}
		}
		for (unsigned int j = 0; j < ss.indices.size(); ++j) {
			a.indices.push_back(index_offset + ss.indices[j]);
		}
		index_offset += vertex_count;
	}
}

template <typename Type_T>
void generate_mesh(
		StdVector<VoxelMesherBlocky::Arrays> &out_arrays_per_material,
		VoxelMesher::Output::CollisionSurface *collision_surface,
		NavmeshSurface *navmesh_surface,
		const Span<const Type_T> type_buffer,
		const Vector3i block_size,
		const Vector3i block_world_origin,
		const BakedLibrary &library,
		const bool bake_occlusion,
		const float baked_occlusion_darkness,
		const TintSampler tint_sampler,
		const Span<const uint8_t> light_buffer,
		const bool has_light,
		const GridContext *grids,
		const blocky::TileOverrideSampler &tile_override
) {
	// TODO Optimization: not sure if this mandates a template function. There is so much more happening in this
	// function other than reading voxels, although reading is on the hottest path. It needs to be profiled. If
	// changing makes no difference, we could use a function pointer or switch inside instead to reduce executable size.

	ERR_FAIL_COND(
			block_size.x < static_cast<int>(2 * VoxelMesherBlocky::PADDING) ||
			block_size.y < static_cast<int>(2 * VoxelMesherBlocky::PADDING) ||
			block_size.z < static_cast<int>(2 * VoxelMesherBlocky::PADDING)
	);

	// Build lookup tables so to speed up voxel access.
	// These are values to add to an address in order to get given neighbor.

	const int row_size = block_size.y;
	const int deck_size = block_size.x * row_size;

	const Vector3i jump(block_size.y, 1, block_size.x * block_size.y);

	// Data must be padded, hence the off-by-one
	const Vector3i min = Vector3iUtil::create(VoxelMesherBlocky::PADDING);
	const Vector3i max = block_size - Vector3iUtil::create(VoxelMesherBlocky::PADDING);

	StdVector<int> &index_offsets = get_tls_index_offsets();
	index_offsets.clear();
	index_offsets.resize(out_arrays_per_material.size(), 0);

	int collision_surface_index_offset = 0;

	FixedArray<int, Cube::SIDE_COUNT> side_neighbor_lut;
	side_neighbor_lut[Cube::SIDE_LEFT] = row_size;
	side_neighbor_lut[Cube::SIDE_RIGHT] = -row_size;
	side_neighbor_lut[Cube::SIDE_BACK] = -deck_size;
	side_neighbor_lut[Cube::SIDE_FRONT] = deck_size;
	side_neighbor_lut[Cube::SIDE_BOTTOM] = -1;
	side_neighbor_lut[Cube::SIDE_TOP] = 1;

	FixedArray<int, Cube::EDGE_COUNT> edge_neighbor_lut;
	edge_neighbor_lut[Cube::EDGE_BOTTOM_BACK] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_BACK];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_FRONT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_FRONT];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_LEFT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_RIGHT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_BACK_LEFT] = side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_FRONT_RIGHT] =
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_TOP_BACK] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_BACK];
	edge_neighbor_lut[Cube::EDGE_TOP_FRONT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_FRONT];
	edge_neighbor_lut[Cube::EDGE_TOP_LEFT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_TOP_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_RIGHT];

	FixedArray<int, Cube::CORNER_COUNT> corner_neighbor_lut;

	corner_neighbor_lut[Cube::CORNER_BOTTOM_BACK_LEFT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_FRONT_RIGHT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_TOP_BACK_LEFT] =
			side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_TOP_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_TOP_FRONT_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_TOP_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];

	std::array<Vector3i, 6> tile_jumps_per_side;
	// Tile coordinates are Y-down.
	// This depends on side UVs defined in Cube tables
	tile_jumps_per_side[Cube::SIDE_NEGATIVE_X] = Vector3i(jump.z, -jump.y, -jump.x);
	tile_jumps_per_side[Cube::SIDE_POSITIVE_X] = Vector3i(-jump.z, -jump.y, jump.x);
	tile_jumps_per_side[Cube::SIDE_NEGATIVE_Y] = Vector3i(jump.x, -jump.z, -jump.y);
	tile_jumps_per_side[Cube::SIDE_POSITIVE_Y] = Vector3i(jump.x, jump.z, jump.y);
	tile_jumps_per_side[Cube::SIDE_NEGATIVE_Z] = Vector3i(-jump.x, -jump.y, -jump.z);
	tile_jumps_per_side[Cube::SIDE_POSITIVE_Z] = Vector3i(jump.x, -jump.y, jump.z);

	// uint64_t time_prep = Time::get_singleton()->get_ticks_usec() - time_before;
	// time_before = Time::get_singleton()->get_ticks_usec();

	for (unsigned int z = min.z; z < (unsigned int)max.z; ++z) {
		for (unsigned int x = min.x; x < (unsigned int)max.x; ++x) {
			for (unsigned int y = min.y; y < (unsigned int)max.y; ++y) {
				// min and max are chosen such that you can visit 1 neighbor away from the current voxel without size
				// check

				const unsigned int voxel_index = y + x * row_size + z * deck_size;
				const uint32_t tile_override_value = tile_override.get(voxel_index);
				const uint32_t blob_part = tile_override_value & 0xFF;
				const uint32_t random_part = (tile_override_value >> 8) & 0xFF;
				const uint32_t placed_palette_id = (tile_override_value >> 16) & 0x1FFF;
				const uint32_t placed_face = (tile_override_value >> 29) & 7;
				// Out-of-range blob ids mean "automatic"
				const bool blob_forced = blob_part != 0 && blob_part <= BLOB9_TILE_COUNT;

				const Type_T voxel_id = type_buffer[voxel_index];

				if (grids != nullptr) {
					const uint16_t slot = grids->slot_by_index[voxel_index];
					if (slot != 0) {
						emit_grid_voxel<Type_T>(
								out_arrays_per_material,
								index_offsets,
								collision_surface,
								collision_surface_index_offset,
								library,
								*grids,
								*grids->entries[slot - 1],
								type_buffer,
								voxel_index,
								row_size,
								deck_size,
								Vector3i(x, y, z),
								block_world_origin,
								tint_sampler.evaluate(Vector3i(x, y, z))
						);
						continue;
					}
				}

				// TODO Don't assume air is 0?
				if (voxel_id == AIR_ID || !library.has_model(voxel_id)) {
					continue;
				}

				const BakedModel &voxel = library.models[voxel_id];
				const BakedModel::Model &model = voxel.model;

				// Calculate visibility of sides
				uint32_t visible_sides_mask = 0;
				for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
					if ((model.empty_sides_mask & (1 << side)) != 0) {
						// This side is empty
						continue;
					}

					if (grids != nullptr && grids->slot_by_index[voxel_index + side_neighbor_lut[side]] != 0) {
						visible_sides_mask |= (1 << side);
						continue;
					}

					const uint32_t neighbor_voxel_id = type_buffer[voxel_index + side_neighbor_lut[side]];

					if (is_face_visible(library, voxel, neighbor_voxel_id, static_cast<Cube::Side>(side))) {
						visible_sides_mask |= (1 << side);
					}
				}

				uint8_t model_surface_count = model.surface_count;

				Span<const BakedModel::Surface> model_surfaces = to_span(model.surfaces);

				const FixedArray<FixedArray<BakedModel::SideSurface, MAX_SURFACES>, Cube::SIDE_COUNT>
						*model_sides_surfaces = &model.sides_surfaces;

				// Hybrid approach: extract cube faces and decimate those that aren't visible,
				// and still allow voxels to have geometry that is not a cube.

				if (voxel.fluid_index != NULL_FLUID_INDEX) {
					if (!generate_fluid_model(
								voxel,
								type_buffer,
								voxel_index,
								1,
								row_size,
								deck_size,
								visible_sides_mask,
								library,
								model_surfaces,
								model_sides_surfaces
						)) {
						continue;
					}
					model_surface_count = 1;
				}

				const Color modulate_color = voxel.color * tint_sampler.evaluate(Vector3i(x, y, z));

				// Offset to the UVs of tiles that change at meshing time, for a side of this voxel
				const auto get_tile_uv_offset = [&](const unsigned int side, const uint16_t tile_index) -> Vector2f {
					// Note: tiles we handle here are expected to be non-single.
					// Single tiles are suppoed to bake into regular surfaces.

					// Tile orientation:
					// - -X, +X, -Z, +Z sides: Y up, X right
					// - +Y side: Y is -Z, X is +X
					// - -Y side: Y is -Z, X is +X

					// Tiles only change UVs. The model's own side surfaces are used as-is (all surfaces, any count).

					const BakedLibrary::Tile &tile = library.tiles[tile_index];
					Vector2i ltpos;


					switch (tile.type) {
						case TILE_SINGLE:
							// Not expected
							break;

						case TILE_BLOB9: {
							uint32_t case_index;
							if (blob_forced) {
								case_index = blob_part - 1; // skips the neighbor lookup entirely
							} else {
								const Vector3i tile_jump =
										rotate_tile_jump(tile_jumps_per_side[side], model.side_tile_rotations[side]);
								const uint32_t connection_mask = fetch_connection_mask(
										type_buffer,
										voxel,
										voxel_id,
										voxel_index,
										tile_jump,
										static_cast<Cube::Side>(side),
										library,
										tile.connect_to_covered,
										true
								);
								case_index = get_case_index_from_connection_mask(connection_mask);
							}
							ltpos.x = case_index % BLOB9_DEFAULT_LAYOUT_SIZE_X;
							ltpos.y = case_index / BLOB9_DEFAULT_LAYOUT_SIZE_X;
						} break;

						case TILE_BLOB9_RANDOM: {
							const Vector3i world_pos = block_world_origin + Vector3i(x, y, z);
							uint32_t case_index;
							if (blob_forced) {
								case_index = blob_part - 1; // skips the neighbor lookup entirely
							} else {
								const Vector3i tile_jump =
										rotate_tile_jump(tile_jumps_per_side[side], model.side_tile_rotations[side]);

								const uint32_t connection_mask = fetch_connection_mask(
										type_buffer,
										voxel,
										voxel_id,
										voxel_index,
										tile_jump,
										static_cast<Cube::Side>(side),
										library,
										tile.connect_to_covered,
										true
								);

								case_index = get_case_index_from_connection_mask(connection_mask);
							}
							const uint32_t h4 =
									random_part != 0 ? ((random_part - 1) % 4) : (hash_tile_cell(world_pos, side) % 4);
							uint32_t atlas_index;
							if (case_index == 26) {
								static constexpr uint8_t PLAIN_VARIANTS[4] = { 26, 47, 74, 95 };
								atlas_index = PLAIN_VARIANTS[h4];
							} else {
								atlas_index = case_index + (h4 & 1) * BLOB9_RANDOM_HALF_TILE_COUNT;
							}
							ltpos.x = atlas_index % BLOB9_DEFAULT_LAYOUT_SIZE_X;
							ltpos.y = atlas_index / BLOB9_DEFAULT_LAYOUT_SIZE_X;
						} break;

						case TILE_RANDOM: {
							const Vector3i world_pos = block_world_origin + Vector3i(x, y, z);
							const uint32_t count = tile.group_size_x * tile.group_size_y;
							const uint32_t index = random_part != 0 ? ((random_part - 1) % count)
																	: (hash_tile_cell(world_pos, side) % count);
							ltpos.x = index % tile.group_size_x;
							ltpos.y = index / tile.group_size_x;
						} break;

						case TILE_EXTENDED: {
							const Vector3i world_pos = block_world_origin + Vector3i(x, y, z);

							int u = 0;
							int v = 0;

							switch (side) {
								case Cube::SIDE_LEFT: // +X
									u = -world_pos.z;
									v = -world_pos.y;
									break;

								case Cube::SIDE_RIGHT: // -X
									u = world_pos.z;
									v = -world_pos.y;
									break;

								case Cube::SIDE_TOP: // +Y
									u = world_pos.x;
									v = world_pos.z;
									break;

								case Cube::SIDE_BOTTOM: // -Y
									u = world_pos.x;
									v = -world_pos.z;
									break;

								case Cube::SIDE_BACK: // -Z
									u = -world_pos.x;
									v = -world_pos.y;
									break;

								case Cube::SIDE_FRONT: // +Z
									u = world_pos.x;
									v = -world_pos.y;
									break;
							}

							const auto positive_mod = [](int value, int modulus) {
								const int r = value % modulus;
								return r < 0 ? r + modulus : r;
							};

							rotate_tile_coords(u, v, model.side_tile_rotations[side]);
							ltpos.x = positive_mod(u, tile.group_size_x);
							ltpos.y = positive_mod(v, tile.group_size_y);
						} break;

						default:
#ifdef DEV_ENABLED
							ZN_CRASH_MSG("Unhandled tile type");
#endif
							break;
					}

					// Source UVs are expected to match the first tile. We then offset to the selected tile.
					// We could assume UVs are always the same (a full square), which could save memory, but that
					// would prevent support for faces of different sizes or cropped tiles. Maybe that could be
					// improved.
					// However, we don't really support rotation here.
					return to_vec2f(ltpos) * tile.atlas_uv_step;
				};

				// Sides
				for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
					if ((visible_sides_mask & (1 << side)) == 0) {
						// This side is culled
						continue;
					}

					// By default we render the whole side if we consider it visible
					const FixedArray<BakedModel::SideSurface, MAX_SURFACES> *side_surfaces =
							&((*model_sides_surfaces)[side]);

					// UV offset selected by the tile logic, applied while appending vertices (no per-face surface
					// copy).
					Vector2f tile_uv_offset(0.f, 0.f);
					bool has_tile_uv_offset = false;
					const uint16_t tile_index = model.side_tiles[side];
					if (tile_index != std::numeric_limits<uint16_t>::max()) {
						tile_uv_offset = get_tile_uv_offset(side, tile_index);
						has_tile_uv_offset = true;
					}

					// Overlay layers: one plane per distinct overlay tile around the face
					std::array<Vector2f, 9> overlay_uv_deltas;
					unsigned int overlay_layer_count = 0;
					bool overlay_emitted = false;
					if (voxel.overlay_accept_mask != 0 && model.side_atlas_ids[side] != 0xFF) {
						const Vector3i overlay_jump =
								rotate_tile_jump(tile_jumps_per_side[side], model.side_tile_rotations[side]);
						const OverlayResult ov = fetch_overlay_layers<Type_T>(
								type_buffer,
								voxel_index,
								overlay_jump,
								static_cast<Cube::Side>(side),
								library,
								voxel.overlay_accept_mask
						);
						for (unsigned int li = 0; li < ov.count; ++li) {
							const OverlayLayer &layer = ov.layers[li];
							const BakedLibrary::Tile &ot = library.tiles[layer.tile_index];
							if (ot.type != TILE_BLOB9 || ot.atlas_id != model.side_atlas_ids[side]) {
								continue;
							}
							// Blob9 tiles draw their border where a neighbor is missing, so pass the inverse
							const uint8_t case_mask = static_cast<uint8_t>(~layer.mask);
							const uint32_t oc = get_case_index_from_connection_mask(case_mask);
							const Vector2i lt(oc % BLOB9_DEFAULT_LAYOUT_SIZE_X, oc / BLOB9_DEFAULT_LAYOUT_SIZE_X);
							overlay_uv_deltas[overlay_layer_count] = ot.atlas_uv_origin +
									to_vec2f(lt) * ot.atlas_uv_step - model.side_uv_origins[side] - tile_uv_offset;
							++overlay_layer_count;
						}
					}

					if (placed_palette_id != 0 && placed_face == side && model.side_atlas_ids[side] != 0xFF &&
						placed_palette_id <= library.overlay_palette.size()) {
						const uint16_t palette_tile = library.overlay_palette[placed_palette_id - 1];
						if (palette_tile != std::numeric_limits<uint16_t>::max()) {
							const BakedLibrary::Tile &ot = library.tiles[palette_tile];
							if (ot.atlas_id == model.side_atlas_ids[side]) {

								Vector2i lt(0, 0);
								switch (ot.type) {
									case TILE_RANDOM: {
										const Vector3i world_pos = block_world_origin + Vector3i(x, y, z);
										const uint32_t count = ot.group_size_x * ot.group_size_y;
										const uint32_t index = hash_tile_cell(world_pos, side) % count;
										lt = Vector2i(index % ot.group_size_x, index / ot.group_size_x);
									} break;
									case TILE_BLOB9:
									case TILE_BLOB9_RANDOM:
										lt = Vector2i(
												26 % BLOB9_DEFAULT_LAYOUT_SIZE_X, 26 / BLOB9_DEFAULT_LAYOUT_SIZE_X
										); // full case
										break;
									default:
										break; // Single / Extended: first tile
								}
								overlay_uv_deltas[overlay_layer_count] = ot.atlas_uv_origin +
										to_vec2f(lt) * ot.atlas_uv_step - model.side_uv_origins[side] - tile_uv_offset;
								++overlay_layer_count;
							}
						}
					}

					// Might be only partially visible
					// NOTE: Tiles don't support this. We don't expect this to be true for them.
					if (voxel.cutout_sides_enabled) {
						const uint32_t neighbor_voxel_id = type_buffer[voxel_index + side_neighbor_lut[side]];

						// Invalid voxels are treated like air
						if (neighbor_voxel_id < library.models.size()) {
							const BakedModel &other_vt = library.models[neighbor_voxel_id];

							const StdUnorderedMap<uint32_t, FixedArray<BakedModel::SideSurface, MAX_SURFACES>>
									&cutout_side_surfaces_by_neighbor_shape = model.cutout_side_surfaces[side];

							const unsigned int neighbor_shape_id =
									other_vt.model.side_pattern_indices[Cube::g_opposite_side[side]];

							// That's a hashmap lookup on a hot path. Cutting out sides like this should be used
							// sparsely if possible.
							// Unfortunately, use cases include certain water styles, which means oceans...
							// Eventually we should provide another approach for these
							auto it = cutout_side_surfaces_by_neighbor_shape.find(neighbor_shape_id);

							if (it != cutout_side_surfaces_by_neighbor_shape.end()) {
								// Use pre-cut side instead
								side_surfaces = &it->second;
							}
						}
					}

					// The face is visible

					int8_t shaded_corner[8] = { 0 };

					if (bake_occlusion) {
						// Combinatory solution for
						// https://0fps.net/2013/07/03/ambient-occlusion-for-minecraft-like-worlds/ (inverted)
						//	function vertexAO(side1, side2, corner) {
						//	  if(side1 && side2) {
						//		return 0
						//	  }
						//	  return 3 - (side1 + side2 + corner)
						//	}

						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int edge = Cube::g_side_edges[side][j];
							const int edge_neighbor_id = type_buffer[voxel_index + edge_neighbor_lut[edge]];
							if (contributes_to_ao(library, edge_neighbor_id)) {
								++shaded_corner[Cube::g_edge_corners[edge][0]];
								++shaded_corner[Cube::g_edge_corners[edge][1]];
							}
						}
						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int corner = Cube::g_side_corners[side][j];
							if (shaded_corner[corner] == 2) {
								shaded_corner[corner] = 3;
							} else {
								const int corner_neigbor_id = type_buffer[voxel_index + corner_neighbor_lut[corner]];
								if (contributes_to_ao(library, corner_neigbor_id)) {
									++shaded_corner[corner];
								}
							}
						}
					}

					// Subtracting 1 because the data is padded
					const Vector3f pos(x - 1, y - 1, z - 1);

					// TODO Move this into a function
					for (unsigned int surface_index = 0; surface_index < model_surface_count; ++surface_index) {
						const BakedModel::Surface &surface = model_surfaces[surface_index];

						VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];

						ZN_ASSERT(surface.material_id < index_offsets.size());
						int &index_offset = index_offsets[surface.material_id];

						const BakedModel::SideSurface &side_surface = (*side_surfaces)[surface_index];

						const StdVector<Vector3f> &side_positions = side_surface.positions;
						const unsigned int vertex_count = side_surface.positions.size();

						const StdVector<Vector2f> &side_uvs = side_surface.uvs;
						const StdVector<float> &side_tangents = side_surface.tangents;

						// Append vertices of the faces in one go, don't use push_back

						{
							const int append_index = arrays.positions.size();
							arrays.positions.resize(arrays.positions.size() + vertex_count);
							Vector3f *w = arrays.positions.data() + append_index;
							for (unsigned int i = 0; i < vertex_count; ++i) {
								w[i] = side_positions[i] + pos;
							}
						}

						{
							const int append_index = arrays.uvs.size();
							arrays.uvs.resize(arrays.uvs.size() + vertex_count);
							Vector2f *uvs_w = arrays.uvs.data() + append_index;
							if (has_tile_uv_offset) {
								for (unsigned int i = 0; i < vertex_count; ++i) {
									uvs_w[i] = side_uvs[i] + tile_uv_offset;
								}
							} else {
								memcpy(uvs_w, side_uvs.data(), vertex_count * sizeof(Vector2f));
							}
						}

						if (side_tangents.size() > 0) {
							const int append_index = arrays.tangents.size();
							arrays.tangents.resize(arrays.tangents.size() + vertex_count * 4);
							memcpy(arrays.tangents.data() + append_index,
								   side_tangents.data(),
								   (vertex_count * 4) * sizeof(float));
						}

						{
							const int append_index = arrays.normals.size();
							arrays.normals.resize(arrays.normals.size() + vertex_count);
							Vector3f *w = arrays.normals.data() + append_index;
							for (unsigned int i = 0; i < vertex_count; ++i) {
								w[i] = to_vec3f(Cube::g_side_normals[side]);
							}
						}

						{
							const int append_index = arrays.colors.size();
							arrays.colors.resize(arrays.colors.size() + vertex_count);
							Color *w = arrays.colors.data() + append_index;

							// compute light factor for this voxel face
							float light_factor = 1.0f;
							//	if (has_light) {
							//	 Sample light from the air voxel on the other side of this face. comment out to stop
							//test light propagation 		const int neighbor_light_idx = voxel_index +
							//side_neighbor_lut[side]; 		const uint8_t light_val = light_buffer[neighbor_light_idx]; 		const
							//float raw = get_light_intensity(light_val) / 15.0f; 		light_factor = 0.05f + raw * 0.95f;
							//	}

							if (bake_occlusion) {
								for (unsigned int i = 0; i < vertex_count; ++i) {
									const Vector3f vertex_pos = side_positions[i];
									float shade = 0;
									for (unsigned int j = 0; j < 4; ++j) {
										unsigned int corner = Cube::g_side_corners[side][j];
										if (shaded_corner[corner] != 0) {
											float s = baked_occlusion_darkness *
													static_cast<float>(shaded_corner[corner]);
											float k = 1.f -
													math::distance_squared(Cube::g_corner_position[corner], vertex_pos);
											if (k < 0.0) {
												k = 0.0;
											}
											s *= k;
											if (s > shade) {
												shade = s;
											}
										}
									}
									const float gs = (1.0f - shade) * light_factor;
									w[i] = Color(gs, gs, gs) * modulate_color;
								}

							} else {
								for (unsigned int i = 0; i < vertex_count; ++i) {
									w[i] = modulate_color * light_factor;
								}
							}
						}

						const StdVector<int> &side_indices = side_surface.indices;
						const unsigned int index_count = side_indices.size();

						{
							int i = arrays.indices.size();
							arrays.indices.resize(arrays.indices.size() + index_count);
							int *w = arrays.indices.data();
							for (unsigned int j = 0; j < index_count; ++j) {
								w[i++] = index_offset + side_indices[j];
							}
						}
						//collition part
						if (collision_surface != nullptr && surface.collision_enabled) {
							StdVector<Vector3f> &dst_positions = collision_surface->positions;
							StdVector<int> &dst_indices = collision_surface->indices;

							{
								const unsigned int append_index = dst_positions.size();
								dst_positions.resize(dst_positions.size() + vertex_count);
								Vector3f *w = dst_positions.data() + append_index;
								for (unsigned int i = 0; i < vertex_count; ++i) {
									w[i] = side_positions[i] + pos;
								}
							}

							{
								int i = dst_indices.size();
								dst_indices.resize(dst_indices.size() + index_count);
								int *w = dst_indices.data();
								for (unsigned int j = 0; j < index_count; ++j) {
									w[i++] = collision_surface_index_offset + side_indices[j];
								}
							}

							collision_surface_index_offset += vertex_count;
							// navmesh part
							if (navmesh_surface != nullptr && surface.collision_enabled && side == Cube::SIDE_TOP) {
								StdVector<Vector3f> &dst_positions = navmesh_surface->positions;
								StdVector<int> &dst_indices = navmesh_surface->indices;
								int nav_index_offset = dst_positions.size();

								const unsigned int append_index = dst_positions.size();
								dst_positions.resize(dst_positions.size() + vertex_count);
								Vector3f *w = dst_positions.data() + append_index;
								for (unsigned int i = 0; i < vertex_count; ++i) {
									w[i] = side_positions[i] + pos;
								}

								int idx = dst_indices.size();
								dst_indices.resize(dst_indices.size() + index_count);
								int *wi = dst_indices.data();
								for (unsigned int j = 0; j < index_count; ++j) {
									wi[idx++] = nav_index_offset + side_indices[j];
								}
							}
							// WALL faces - include only if neighbor is air with solid below (step down)
							if (navmesh_surface != nullptr && surface.collision_enabled && side != Cube::SIDE_TOP &&
								side != Cube::SIDE_BOTTOM) {
								// Must have air above itself
								const uint32_t above_self =
										type_buffer[voxel_index + side_neighbor_lut[Cube::SIDE_TOP]];
								const bool self_is_surface = (above_self == AIR_ID || !library.has_model(above_self));

								if (self_is_surface) {
									const uint32_t horiz_neighbor = type_buffer[voxel_index + side_neighbor_lut[side]];
									const bool horiz_is_air =
											(horiz_neighbor == AIR_ID || !library.has_model(horiz_neighbor));

									if (horiz_is_air) {
										const uint32_t below_neighbor = type_buffer
												[voxel_index + side_neighbor_lut[side] +
												 side_neighbor_lut[Cube::SIDE_BOTTOM]];
										const bool has_solid_below =
												(below_neighbor != AIR_ID && library.has_model(below_neighbor));

										if (has_solid_below) {
											StdVector<Vector3f> &dst_positions = navmesh_surface->positions;
											StdVector<int> &dst_indices = navmesh_surface->indices;
											int nav_index_offset = dst_positions.size();

											const unsigned int append_index = dst_positions.size();
											dst_positions.resize(dst_positions.size() + vertex_count);
											Vector3f *w = dst_positions.data() + append_index;
											for (unsigned int i = 0; i < vertex_count; ++i) {
												w[i] = side_positions[i] + pos;
											}

											int idx = dst_indices.size();
											dst_indices.resize(dst_indices.size() + index_count);
											int *wi = dst_indices.data();
											for (unsigned int j = 0; j < index_count; ++j) {
												wi[idx++] = nav_index_offset + side_indices[j];
											}
										}
									}
								}
							}
						}

						index_offset += vertex_count;

						if (overlay_layer_count > 0 && !overlay_emitted && vertex_count > 0) {
							overlay_emitted = true;
							append_overlay_faces(
									arrays,
									index_offset,
									side_surface,
									vertex_count,
									to_vec3f(Cube::g_side_normals[side]),
									overlay_uv_deltas.data(),
									overlay_layer_count
							);
						}
					}
				}

				// Inside
				for (unsigned int surface_index = 0; surface_index < model_surface_count; ++surface_index) {
					const BakedModel::Surface &surface = model_surfaces[surface_index];
					if (surface.positions.size() == 0) {
						continue;
					}
					// TODO Get rid of push_backs

					VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];

					ZN_ASSERT(surface.material_id < index_offsets.size());
					int &index_offset = index_offsets[surface.material_id];

					const StdVector<Vector3f> &positions = surface.positions;
					const unsigned int vertex_count = positions.size();

					const StdVector<Vector3f> &normals = surface.normals;
					const StdVector<Vector2f> &uvs = surface.uvs;
					const StdVector<float> &tangents = surface.tangents;

					const Vector3f pos(x - 1, y - 1, z - 1);

					if (tangents.size() > 0) {
						const int append_index = arrays.tangents.size();
						arrays.tangents.resize(arrays.tangents.size() + vertex_count * 4);
						memcpy(arrays.tangents.data() + append_index,
							   tangents.data(),
							   (vertex_count * 4) * sizeof(float));
					}

					for (unsigned int i = 0; i < vertex_count; ++i) {
						arrays.normals.push_back(normals[i]);
						arrays.uvs.push_back(uvs[i]);
						arrays.positions.push_back(positions[i] + pos);
						// TODO handle ambient occlusion on inner parts
						arrays.colors.push_back(modulate_color);
					}

					const StdVector<int> &indices = surface.indices;
					const unsigned int index_count = indices.size();

					for (unsigned int i = 0; i < index_count; ++i) {
						arrays.indices.push_back(index_offset + indices[i]);
					}

					if (collision_surface != nullptr && surface.collision_enabled) {
						StdVector<Vector3f> &dst_positions = collision_surface->positions;
						StdVector<int> &dst_indices = collision_surface->indices;

						for (unsigned int i = 0; i < vertex_count; ++i) {
							dst_positions.push_back(positions[i] + pos);
						}
						for (unsigned int i = 0; i < index_count; ++i) {
							dst_indices.push_back(collision_surface_index_offset + indices[i]);
						}

						collision_surface_index_offset += vertex_count;
					}

					index_offset += vertex_count;
				}

				// Inside faces that use tiles which change at meshing time (connected tiles on faces that are not on a
				// side of the voxel, like stairs or ladders). They connect like the sides do.
				for (const BakedModel::Model::InnerTileGroup &group : model.inner_tile_groups) {
					const Vector2f group_uv_offset = get_tile_uv_offset(group.side, group.tile_index);

					for (unsigned int surface_index = 0; surface_index < model_surface_count; ++surface_index) {
						const BakedModel::Surface &surface = group.surfaces[surface_index];
						if (surface.positions.size() == 0) {
							continue;
						}

						VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];

						ZN_ASSERT(surface.material_id < index_offsets.size());
						int &index_offset = index_offsets[surface.material_id];

						const StdVector<Vector3f> &positions = surface.positions;
						const unsigned int vertex_count = positions.size();

						const StdVector<Vector3f> &normals = surface.normals;
						const StdVector<Vector2f> &uvs = surface.uvs;
						const StdVector<float> &tangents = surface.tangents;

						const Vector3f pos(x - 1, y - 1, z - 1);

						if (tangents.size() > 0) {
							const int append_index = arrays.tangents.size();
							arrays.tangents.resize(arrays.tangents.size() + vertex_count * 4);
							memcpy(arrays.tangents.data() + append_index,
								   tangents.data(),
								   (vertex_count * 4) * sizeof(float));
						}

						for (unsigned int i = 0; i < vertex_count; ++i) {
							arrays.normals.push_back(normals[i]);
							arrays.uvs.push_back(uvs[i] + group_uv_offset);
							arrays.positions.push_back(positions[i] + pos);
							arrays.colors.push_back(modulate_color);
						}

						const StdVector<int> &indices = surface.indices;
						const unsigned int index_count = indices.size();

						for (unsigned int i = 0; i < index_count; ++i) {
							arrays.indices.push_back(index_offset + indices[i]);
						}

						if (collision_surface != nullptr && surface.collision_enabled) {
							StdVector<Vector3f> &dst_positions = collision_surface->positions;
							StdVector<int> &dst_indices = collision_surface->indices;

							for (unsigned int i = 0; i < vertex_count; ++i) {
								dst_positions.push_back(positions[i] + pos);
							}
							for (unsigned int i = 0; i < index_count; ++i) {
								dst_indices.push_back(collision_surface_index_offset + indices[i]);
							}

							collision_surface_index_offset += vertex_count;
						}

						index_offset += vertex_count;
					}
				}
			}
		}
	}
}

bool is_empty(const StdVector<VoxelMesherBlocky::Arrays> &arrays_per_material) {
	for (const VoxelMesherBlocky::Arrays &arrays : arrays_per_material) {
		if (arrays.indices.size() > 0) {
			return false;
		}
	}
	return true;
}

} // namespace blocky

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

VoxelMesherBlocky::VoxelMesherBlocky() {
	set_padding(PADDING, PADDING);
}

VoxelMesherBlocky::~VoxelMesherBlocky() {}

VoxelMesherBlocky::Cache &VoxelMesherBlocky::get_tls_cache() {
	thread_local Cache cache;
	return cache;
}

void VoxelMesherBlocky::set_library(Ref<VoxelBlockyLibraryBase> library) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.library = library;
}

Ref<VoxelBlockyLibraryBase> VoxelMesherBlocky::get_library() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.library;
}

void VoxelMesherBlocky::set_occlusion_darkness(float darkness) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.baked_occlusion_darkness = math::clamp(darkness, 0.0f, 1.0f);
}

float VoxelMesherBlocky::get_occlusion_darkness() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.baked_occlusion_darkness;
}

void VoxelMesherBlocky::set_occlusion_enabled(bool enable) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.bake_occlusion = enable;
}

bool VoxelMesherBlocky::get_occlusion_enabled() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.bake_occlusion;
}

void VoxelMesherBlocky::set_shadow_occluder_side(Side side, bool enabled) {
	RWLockWrite wlock(_parameters_lock);
	if (enabled) {
		_parameters.shadow_occluders_mask |= (1 << side);
	} else {
		_parameters.shadow_occluders_mask &= ~(1 << side);
	}
}

bool VoxelMesherBlocky::get_shadow_occluder_side(Side side) const {
	RWLockRead rlock(_parameters_lock);
	return (_parameters.shadow_occluders_mask & (1 << side)) != 0;
}

uint8_t VoxelMesherBlocky::get_shadow_occluder_mask() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.shadow_occluders_mask;
}

VoxelMesherBlocky::TintMode VoxelMesherBlocky::get_tint_mode() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.tint_mode;
}

void VoxelMesherBlocky::set_tint_mode(const VoxelMesherBlocky::TintMode new_mode) {
	ZN_ASSERT_RETURN(new_mode >= 0 && new_mode < TINT_MODE_COUNT);
	RWLockWrite wlock(_parameters_lock);
	_parameters.tint_mode = new_mode;
}

void VoxelMesherBlocky::build(VoxelMesher::Output &output, const VoxelMesher::Input &input) {
	//print_line(String("BUILD: light_dirty=") + (input.light_dirty ? "true" : "false"));

	const VoxelBuffer::ChannelId channel = VoxelBuffer::CHANNEL_TYPE;
	Parameters params;
	{
		RWLockRead rlock(_parameters_lock);
		params = _parameters;
	}

	if (params.library.is_null()) {
		// This may be a configuration warning, the mesh will be left empty.
		// If it was an error it would spam unnecessarily in the editor as users set things up.
		return;
	}
	// ERR_FAIL_COND(params.library.is_null());

	Cache &cache = get_tls_cache();

	StdVector<Arrays> &arrays_per_material = cache.arrays_per_material;
	for (unsigned int i = 0; i < arrays_per_material.size(); ++i) {
		Arrays &a = arrays_per_material[i];
		a.clear();
	}

	float baked_occlusion_darkness = 0;
	if (params.bake_occlusion) {
		baked_occlusion_darkness = params.baked_occlusion_darkness / 3.0f;
	}

	// The technique is Culled faces.
	// Could be improved with greedy meshing: https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/
	// However I don't feel it's worth it yet:
	// - Not so much gain for organic worlds with lots of texture variations
	// - Works well with cubes but not with any shape
	// - Slower
	// => Could be implemented in a separate class?

	const VoxelBuffer &voxels = input.voxels;
	const blocky::TileOverrideSampler tile_override = blocky::TileOverrideSampler::create(voxels);

	// Iterate 3D padded data to extract voxel faces.
	// This is the most intensive job in this class, so all required data should be as fit as possible.

	// The buffer we receive MUST be dense (i.e not compressed, and channels allocated).
	// That means we can use raw pointers to voxel data inside instead of using the higher-level getters,
	// and then save a lot of time.

	if (voxels.get_channel_compression(channel) == VoxelBuffer::COMPRESSION_UNIFORM) {
		// All voxels have the same type.
		// If it's all air, nothing to do. If it's all cubes, nothing to do either.
		// TODO Handle edge case of uniform block with non-cubic voxels!
		// If the type of voxel still produces geometry in this situation (which is an absurd use case but not an
		// error), decompress into a backing array to still allow the use of the same algorithm.
		return;

	} else if (voxels.get_channel_compression(channel) != VoxelBuffer::COMPRESSION_NONE) {
		// No other form of compression is allowed
		ERR_PRINT("VoxelMesherBlocky received unsupported voxel compression");
		return;
	}

	Span<const uint8_t> raw_channel;
	if (!voxels.get_channel_as_bytes_read_only(channel, raw_channel)) {
		// Case supposedly handled before...
		ERR_PRINT("Something wrong happened");
		return;
	}

	const Vector3i block_size = voxels.get_size();
	const VoxelBuffer::Depth channel_depth = voxels.get_channel_depth(channel);

	VoxelMesher::Output::CollisionSurface *collision_surface = nullptr;
	if (input.collision_hint) {
		collision_surface = &output.collision_surface;
	}

	blocky::NavmeshSurface navmesh_surface_;
	blocky::NavmeshSurface *navmesh_surface = nullptr;
	if (input.navmesh_hint) {
		navmesh_surface = &navmesh_surface_;
	}

	// light
	// The flood fill is NOT done here. It is done in mesh_block_task::build_mesh()
	// on the large 46^3 buffer BEFORE calling mesher->build().
	// Here we only read whatever light data was placed into CHANNEL_DATA5.
	const int padded_volume = block_size.x * block_size.y * block_size.z;
	bool has_light = false;/*
	 {
		 Span<const uint8_t> existing_light;
		 has_light = voxels.get_channel_as_bytes_read_only(VoxelBuffer::CHANNEL_DATA5, existing_light);
		 if (has_light) {
			 cache.light_buffer.assign(existing_light.data(), existing_light.data() + existing_light.size());

			 // ── PRINT 5: what did the mesher receive? ──
			 int non_zero = 0;
			 uint8_t max_val = 0;
			 for (uint8_t v : cache.light_buffer) {
				 if (v != 0) {
					 ++non_zero;
					 if (v > max_val)
						 max_val = v;
				 }
			 }
			 print_line(
					 String("MESHER_READ_LIGHT has_light=true") + String(" non_zero=") + itos(non_zero) +
					 String(" max_intensity=") + itos(max_val & 0xF) + String(" light_dirty=") +
					 (input.light_dirty ? "true" : "false") + String(" buf_size=") + itos(cache.light_buffer.size()) +
					 String(" voxels_size=") + String(voxels.get_size())
			 );
		 } else {
			 cache.light_buffer.assign(padded_volume, 0);
			 print_line(
					 String("MESHER_READ_LIGHT has_light=false") + String(" light_dirty=") +
					 (input.light_dirty ? "true" : "false") + String(" padded_volume=") + itos(padded_volume) +
					 String(" voxels_size=") + String(voxels.get_size())
			 );
		 }
	 } */

	unsigned int material_count = 0;
	{
		// We can only access baked data. Only this data is made for multithreaded access.
		RWLockRead lock(params.library->get_baked_data_rw_lock());
		const blocky::BakedLibrary &library_baked_data = params.library->get_baked_data();

		material_count = library_baked_data.indexed_materials_count;

		if (arrays_per_material.size() < material_count) {
			arrays_per_material.resize(material_count);
		}

		const blocky::TintSampler tint_sampler =
				blocky::TintSampler::create(voxels, static_cast<blocky::TintSampler::Mode>(params.tint_mode));

		blocky::GridContext &gc = blocky::get_tls_grid_context();
		gc.clear();
		const blocky::GridContext *grids = nullptr;
		if (input.lod_index == 0) {
			const int row = block_size.y;
			const int deck = block_size.x * row;
			voxels.for_each_voxel_metadata_in_area(
					Box3i(Vector3i(), block_size),
					[&](Vector3i p, const VoxelMetadata &meta) {
						if (meta.get_type() != VoxelGridMetadata::TYPE_INDEX) {
							return;
						}
						if (gc.slot_by_index.empty()) {
							gc.slot_by_index.assign(block_size.x * block_size.y * block_size.z, 0);
						}
						gc.entries.push_back(&static_cast<const VoxelGridMetadata &>(meta.get_custom()));
						gc.slot_by_index[p.y + p.x * row + p.z * deck] = uint16_t(gc.entries.size());
					}
			);
			if (!gc.entries.empty()) {
				grids = &gc;
			}
		}

		switch (channel_depth) {
			case VoxelBuffer::DEPTH_8_BIT:

				blocky::generate_mesh(
						arrays_per_material,
						collision_surface,
						navmesh_surface,
						raw_channel,
						block_size,
						input.origin_in_voxels,
						library_baked_data,
						params.bake_occlusion,
						baked_occlusion_darkness,
						tint_sampler,
						to_span_const(cache.light_buffer),
						has_light,
						grids,
						tile_override
				);
				if (input.lod_index > 0) {
					blocky::append_skirts(
							raw_channel, block_size, arrays_per_material, library_baked_data, tint_sampler
					);
				}
				break;

			case VoxelBuffer::DEPTH_16_BIT: {
				Span<const uint16_t> model_ids = raw_channel.reinterpret_cast_to<const uint16_t>();

				blocky::generate_mesh(
						arrays_per_material,
						collision_surface,
						navmesh_surface,
						model_ids,
						block_size,
						input.origin_in_voxels,
						library_baked_data,
						params.bake_occlusion,
						baked_occlusion_darkness,
						tint_sampler,
						to_span_const(cache.light_buffer),
						has_light,
						grids,
						tile_override
				);
				if (input.lod_index > 0) {
					blocky::append_skirts(model_ids, block_size, arrays_per_material, library_baked_data, tint_sampler);
				}
			} break;

			default:
				ERR_PRINT("Unsupported voxel depth");
				return;
		}
	}

	if (input.lod_index > 0) {
		// Might not look good, but at least it's something
		const float lod_scale = 1 << input.lod_index;
		for (Arrays &arrays : arrays_per_material) {
			for (Vector3f &p : arrays.positions) {
				p = p * lod_scale;
			}
		}
		if (collision_surface != nullptr) {
			for (Vector3f &p : collision_surface->positions) {
				p = p * lod_scale;
			}
		}
		if (navmesh_surface != nullptr) {
			for (Vector3f &p : navmesh_surface->positions) {
				p = p * lod_scale;
			}
		}
	}

	//	if (input.light_dirty && has_light) {
	//	const int pad = VoxelMesherBlocky::PADDING;
	//	const Vector3i inner = block_size - Vector3i(pad, pad, pad) * 2;
	//	const int inner_volume = inner.x * inner.y * inner.z;
	//	output.light_surface.data.resize(inner_volume);
	//
	//	for (int z = 0; z < inner.z; z++) {
	//		for (int x = 0; x < inner.x; x++) {
	//			for (int y = 0; y < inner.y; y++) {
	//				const int pi = (y + pad) + (x + pad) * block_size.y + (z + pad) * block_size.x * block_size.y;
	//				const int ii = y + x * inner.y + z * inner.x * inner.y;
	//				output.light_surface.data[ii] = cache.light_buffer[pi];
	//			}
	//		}
	//	}
	//output.light_surface.was_computed = true;
	//} else {
	//output.light_surface.was_computed = false;
	// }

	if (navmesh_surface != nullptr && !navmesh_surface_.positions.empty()) {
		const auto &positions = navmesh_surface_.positions;
		const auto &indices = navmesh_surface_.indices;

		PackedVector3Array tri_soup;
		tri_soup.resize(indices.size());
		Vector3 *dst = tri_soup.ptrw();
		for (int i = 0; i < (int)indices.size(); ++i) {
			dst[i] = to_vec3(positions[indices[i]]);
		}

		PackedVector3Array merged_verts;
		TypedArray<PackedInt32Array> merged_polys;
		blocky::merge_navmesh_polygons(tri_soup, merged_verts, merged_polys);

		Ref<NavigationMesh> nav_mesh;
		nav_mesh.instantiate();
		nav_mesh->set_cell_size(0.5f);
		nav_mesh->set_cell_height(0.25f);

		nav_mesh->set_vertices(merged_verts);
		for (int i = 0; i < (int)merged_polys.size(); ++i) {
			nav_mesh->add_polygon(merged_polys[i]);
		}
		output.navmesh_surface_mesh = nav_mesh;
	}

	// TODO Optimization: we could return a single byte array and use Mesh::add_surface down the line?
	// That API does not seem to exist yet though.

	for (unsigned int material_index = 0; material_index < material_count; ++material_index) {
		const Arrays &arrays = arrays_per_material[material_index];

		if (arrays.positions.size() != 0) {
			Array mesh_arrays;
			mesh_arrays.resize(Mesh::ARRAY_MAX);

			{
				PackedVector3Array positions;
				PackedVector2Array uvs;
				PackedVector3Array normals;
				PackedColorArray colors;
				PackedInt32Array indices;

				copy_to(positions, to_span_const(arrays.positions));
				copy_to(uvs, to_span_const(arrays.uvs));
				copy_to(normals, to_span_const(arrays.normals));
				copy_to(colors, to_span_const(arrays.colors));
				copy_to(indices, to_span_const(arrays.indices));

				mesh_arrays[Mesh::ARRAY_VERTEX] = positions;
				mesh_arrays[Mesh::ARRAY_TEX_UV] = uvs;
				mesh_arrays[Mesh::ARRAY_NORMAL] = normals;
				mesh_arrays[Mesh::ARRAY_COLOR] = colors;
				mesh_arrays[Mesh::ARRAY_INDEX] = indices;

				if (arrays.tangents.size() > 0) {
					PackedFloat32Array tangents;
					copy_to(tangents, to_span_const(arrays.tangents));
					mesh_arrays[Mesh::ARRAY_TANGENT] = tangents;
				}
			}

			output.surfaces.push_back(Output::Surface());
			Output::Surface &surface = output.surfaces.back();
			surface.arrays = mesh_arrays;
			surface.material_index = material_index;
		}
		//  else {
		// 	// Empty
		// 	output.surfaces.push_back(Output::Surface());
		// }
	}

	if (params.shadow_occluders_mask != 0 && !blocky::is_empty(arrays_per_material)) {
		// TODO Candidate for temp allocator (maybe even stack allocator in this case?)
		blocky::OccluderArrays occluder_arrays;

		RWLockRead lock(params.library->get_baked_data_rw_lock());
		const blocky::BakedLibrary &library_baked_data = params.library->get_baked_data();

		blocky::generate_shadow_occluders(
				occluder_arrays,
				raw_channel,
				channel_depth,
				block_size,
				library_baked_data,
				params.shadow_occluders_mask
		);

		if (input.lod_index > 0) {
			const float lod_scale = 1 << input.lod_index;
			for (Vector3f &p : occluder_arrays.vertices) {
				p *= lod_scale;
			}
		}

		if (occluder_arrays.indices.size() > 0) {
			Array mesh_arrays;
			mesh_arrays.resize(Mesh::ARRAY_MAX);

			{
				PackedVector3Array vertices;
				PackedInt32Array indices;

				copy_to(vertices, to_span_const(occluder_arrays.vertices));
				copy_to(indices, to_span_const(occluder_arrays.indices));

				mesh_arrays[Mesh::ARRAY_VERTEX] = vertices;
				mesh_arrays[Mesh::ARRAY_INDEX] = indices;
			}

			output.shadow_occluder = mesh_arrays;
			// output.surfaces.push_back(Output::Surface());
			// Output::Surface &surface = output.surfaces.back();
			// surface.arrays = mesh_arrays;
			// surface.material_index = 0;
		}
	}

	output.primitive_type = Mesh::PRIMITIVE_TRIANGLES;
}

// Ref<Resource> VoxelMesherBlocky::duplicate(bool p_subresources) const {
// 	Parameters params;
// 	{
// 		RWLockRead rlock(_parameters_lock);
// 		params = _parameters;
// 	}

// 	if (p_subresources && params.library.is_valid()) {
// 		params.library = params.library->duplicate(true);
// 	}

// 	Ref<VoxelMesherBlocky> c;
// 	c.instantiate();
// 	c->_parameters = params;
// 	return c;
// }

int VoxelMesherBlocky::get_used_channels_mask() const {
	int mask = (1 << VoxelBuffer::CHANNEL_TYPE);
	mask |= (1 << VoxelBuffer::CHANNEL_DATA5);
	mask |= (1 << VoxelBuffer::CHANNEL_DATA7);
	switch (get_tint_mode()) {
		case TINT_NONE:
			break;
		case TINT_RAW_COLOR:
			mask |= (1 << VoxelBuffer::CHANNEL_COLOR);
			break;
		default:
			ZN_PRINT_ERROR_ONCE("Unknown tint mode");
			break;
	}
	return mask;
}

Ref<Material> VoxelMesherBlocky::get_material_by_index(unsigned int index) const {
	Ref<VoxelBlockyLibraryBase> lib = get_library();
	if (lib.is_null()) {
		return Ref<Material>();
	}
	return lib->get_material_by_index(index);
}

unsigned int VoxelMesherBlocky::get_material_index_count() const {
	Ref<VoxelBlockyLibraryBase> lib = get_library();
	if (lib.is_null()) {
		return 0;
	}
	return lib->get_material_index_count();
}

#ifdef TOOLS_ENABLED

void VoxelMesherBlocky::get_configuration_warnings(PackedStringArray &out_warnings) const {
	Ref<VoxelBlockyLibraryBase> library = get_library();

	if (library.is_null()) {
		out_warnings.append(String(ZN_TTR("{0} has no {1} assigned."))
									.format(
											varray(VoxelMesherBlocky::get_class_static(),
												   VoxelBlockyLibraryBase::get_class_static())
									));
		return;
	}

	const blocky::BakedLibrary &baked_data = library->get_baked_data();
	RWLockRead rlock(library->get_baked_data_rw_lock());

	if (baked_data.models.size() == 0) {
		out_warnings.append(String(ZN_TTR("The {0} assigned to {1} has no baked models."))
									.format(varray(library->get_class(), VoxelMesherBlocky::get_class_static())));
		return;
	}

	library->get_configuration_warnings(out_warnings);
}

#endif // TOOLS_ENABLED

void VoxelMesherBlocky::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_library", "voxel_library"), &VoxelMesherBlocky::set_library);
	ClassDB::bind_method(D_METHOD("get_library"), &VoxelMesherBlocky::get_library);

	ClassDB::bind_method(D_METHOD("set_occlusion_enabled", "enable"), &VoxelMesherBlocky::set_occlusion_enabled);
	ClassDB::bind_method(D_METHOD("get_occlusion_enabled"), &VoxelMesherBlocky::get_occlusion_enabled);

	ClassDB::bind_method(D_METHOD("set_occlusion_darkness", "value"), &VoxelMesherBlocky::set_occlusion_darkness);
	ClassDB::bind_method(D_METHOD("get_occlusion_darkness"), &VoxelMesherBlocky::get_occlusion_darkness);

	ClassDB::bind_method(
			D_METHOD("set_shadow_occluder_side", "side", "enabled"), &VoxelMesherBlocky::set_shadow_occluder_side
	);
	ClassDB::bind_method(D_METHOD("get_shadow_occluder_side", "side"), &VoxelMesherBlocky::get_shadow_occluder_side);

	ClassDB::bind_method(D_METHOD("set_tint_mode", "mode"), &VoxelMesherBlocky::set_tint_mode);
	ClassDB::bind_method(D_METHOD("get_tint_mode"), &VoxelMesherBlocky::get_tint_mode);

	ADD_PROPERTY(
			PropertyInfo(
					Variant::OBJECT,
					"library",
					PROPERTY_HINT_RESOURCE_TYPE,
					VoxelBlockyLibraryBase::get_class_static(),
					PROPERTY_USAGE_DEFAULT
					// Sadly we can't use this hint because the property type is abstract... can't just choose a
					// default child class. This hint becomes less and less useful everytime I come across it...
					//| PROPERTY_USAGE_EDITOR_INSTANTIATE_OBJECT
			),
			"set_library",
			"get_library"
	);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "occlusion_enabled"), "set_occlusion_enabled", "get_occlusion_enabled");
	ADD_PROPERTY(
			PropertyInfo(Variant::FLOAT, "occlusion_darkness", PROPERTY_HINT_RANGE, "0,1,0.01"),
			"set_occlusion_darkness",
			"get_occlusion_darkness"
	);

	ADD_PROPERTY(
			PropertyInfo(Variant::INT, "tint_mode", PROPERTY_HINT_ENUM, "None,RawColor"),
			"set_tint_mode",
			"get_tint_mode"
	);

	ADD_GROUP("Shadow Occluders", "shadow_occluder_");

#define ADD_SHADOW_OCCLUDER_PROPERTY(m_name, m_flag)                                                                   \
	ADD_PROPERTYI(PropertyInfo(Variant::BOOL, m_name), "set_shadow_occluder_side", "get_shadow_occluder_side", m_flag);

	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_x", SIDE_NEGATIVE_X);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_x", SIDE_POSITIVE_X);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_y", SIDE_NEGATIVE_Y);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_y", SIDE_POSITIVE_Y);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_z", SIDE_NEGATIVE_Z);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_z", SIDE_POSITIVE_Z);

	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_X);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_X);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Z);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Z);

	BIND_ENUM_CONSTANT(TINT_NONE);
	BIND_ENUM_CONSTANT(TINT_RAW_COLOR);
}

} // namespace zylann::voxel
