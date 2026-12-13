#include "voxel_blocky_model_cube.h"
#include "../../util/containers/container_funcs.h"
#include "../../util/math/conv.h"
#include "blocky_atlas_indexer.h"
#include "blocky_material_indexer.h"
#include "blocky_model_baking_context.h"
#include "blocky_tile_orientation.h"
#include "voxel_blocky_model_mesh.h"
#include <array>

namespace zylann::voxel {

VoxelBlockyModelCube::VoxelBlockyModelCube() {
	_atlas_size_in_tiles = Vector2i(16, 16);
	_surface_count = 1;
	_collision_aabbs.push_back(AABB(Vector3(0, 0, 0), Vector3(1, 1, 1)));
	fill(_atlas_tiles, -1);
	fill(_overlay_atlas_tiles, -1);
}

Cube::Side VoxelBlockyModelCube::name_to_side(const String &s) {
	if (s == "left") {
		return Cube::SIDE_LEFT;
	}
	if (s == "right") {
		return Cube::SIDE_RIGHT;
	}
	if (s == "top") {
		return Cube::SIDE_TOP;
	}
	if (s == "bottom") {
		return Cube::SIDE_BOTTOM;
	}
	if (s == "front") {
		return Cube::SIDE_FRONT;
	}
	if (s == "back") {
		return Cube::SIDE_BACK;
	}
	return Cube::SIDE_COUNT; // Invalid
}

void VoxelBlockyModelCube::set_tile(VoxelBlockyModel::Side side, Vector2i pos) {
	ZN_ASSERT_RETURN(side >= 0 && side < SIDE_COUNT);
	pos.x = math::max(pos.x, 0);
	pos.y = math::max(pos.y, 0);
	if (_tiles[side] != pos) {
		_tiles[side] = pos;
		emit_changed();
	}
}

void VoxelBlockyModelCube::set_atlas_tile_id(VoxelBlockyModel::Side side, int tile_id) {
	ZN_ASSERT_RETURN(side >= 0 && side < SIDE_COUNT);
	if (tile_id == _atlas_tiles[side]) {
		return;
	}
	_atlas_tiles[side] = tile_id;
	emit_changed();
}

int VoxelBlockyModelCube::get_atlas_tile_id(VoxelBlockyModel::Side side) const {
	ZN_ASSERT_RETURN_V(side >= 0 && side < SIDE_COUNT, -1);
	return _atlas_tiles[side];
}

void VoxelBlockyModelCube::set_overlay_atlas_tile_id(VoxelBlockyModel::Side side, int tile_id) {
	ZN_ASSERT_RETURN(side >= 0 && side < SIDE_COUNT);
	if (tile_id == _overlay_atlas_tiles[side]) {
		return;
	}
	_overlay_atlas_tiles[side] = tile_id;
	emit_changed();
}

int VoxelBlockyModelCube::get_overlay_atlas_tile_id(VoxelBlockyModel::Side side) const {
	ZN_ASSERT_RETURN_V(side >= 0 && side < SIDE_COUNT, -1);
	return _overlay_atlas_tiles[side];
}

bool VoxelBlockyModelCube::_set(const StringName &p_name, const Variant &p_value) {
	const String property_name = p_name;

	// These are dynamic properties so their visibility can depend on the "use library" flags.
	if (property_name == "use_library_tile_size") {
		set_use_library_tile_size(p_value);
		return true;
	}
	if (property_name == "atlas_size_in_tiles") {
		// The flag is saved before the size. If it is still set here, the resource was saved before the flag
		// existed and has its own size, which must keep being used.
		_use_library_tile_size = false;
		set_atlas_size_in_tiles(p_value);
		return true;
	}
	if (property_name == "use_library_texture") {
		set_use_library_texture(p_value);
		return true;
	}
	if (property_name == "preview_texture") {
		set_preview_texture(p_value);
		return true;
	}

	if (property_name.begins_with("tile_")) {
		String s = property_name.substr(string_literal_length("tile_"), property_name.length());
		Cube::Side side = name_to_side(s);
		if (side != Cube::SIDE_COUNT) {
			Vector2i v = p_value;
			set_tile(VoxelBlockyModel::Side(side), v);
			return true;
		}
	}

	return false;
}

bool VoxelBlockyModelCube::_get(const StringName &p_name, Variant &r_ret) const {
	const String property_name = p_name;

	if (property_name == "use_library_tile_size") {
		r_ret = _use_library_tile_size;
		return true;
	}
	if (property_name == "atlas_size_in_tiles") {
		r_ret = _atlas_size_in_tiles;
		return true;
	}
	if (property_name == "use_library_texture") {
		r_ret = _use_library_texture;
		return true;
	}
	if (property_name == "preview_texture") {
		r_ret = _preview_texture;
		return true;
	}

	if (property_name.begins_with("tile_")) {
		String s = property_name.substr(string_literal_length("tile_"), property_name.length());
		Cube::Side side = name_to_side(s);
		if (side != Cube::SIDE_COUNT) {
			r_ret = get_tile(VoxelBlockyModel::Side(side));
			return true;
		}
	}

	return false;
}

void VoxelBlockyModelCube::_get_property_list(List<PropertyInfo> *p_list) const {
	p_list->push_back(PropertyInfo(Variant::BOOL, "use_library_tile_size"));
	// The model's own values are only shown (and saved) when the model does not follow the library
	p_list->push_back(PropertyInfo(
			Variant::VECTOR2I,
			"atlas_size_in_tiles",
			PROPERTY_HINT_NONE,
			"",
			_use_library_tile_size ? PROPERTY_USAGE_NONE : PROPERTY_USAGE_DEFAULT
	));
	p_list->push_back(PropertyInfo(Variant::BOOL, "use_library_texture"));
	p_list->push_back(PropertyInfo(
			Variant::OBJECT,
			"preview_texture",
			PROPERTY_HINT_RESOURCE_TYPE,
			"Texture2D",
			_use_library_texture ? PROPERTY_USAGE_NONE : PROPERTY_USAGE_DEFAULT
	));

	p_list->push_back(PropertyInfo(Variant::NIL, "Cube tiles", PROPERTY_HINT_NONE, "tile_", PROPERTY_USAGE_GROUP));

	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_left"));
	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_right"));
	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_bottom"));
	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_top"));
	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_back"));
	p_list->push_back(PropertyInfo(Variant::VECTOR2I, "tile_front"));
}

void VoxelBlockyModelCube::set_height(float h) {
	_height = math::clamp(h, 0.01f, 1.f);

	if (get_collision_aabb_count() > 0) {
		// Make collision box match
		set_collision_aabb(0, AABB(Vector3(0, 0, 0), Vector3(1, _height, 1)));
	}

	emit_changed();
}

// Allow to specify AtlasTextures?

void VoxelBlockyModelCube::set_atlas_size_in_tiles(Vector2i s) {
	ZN_ASSERT_RETURN(s.x > 0);
	ZN_ASSERT_RETURN(s.y > 0);
	if (s != _atlas_size_in_tiles) {
		_atlas_size_in_tiles = s;
		emit_changed();
	}
}

Vector2i VoxelBlockyModelCube::get_atlas_size_in_tiles() const {
	return _atlas_size_in_tiles;
}

void VoxelBlockyModelCube::set_use_library_tile_size(bool enabled) {
	if (enabled == _use_library_tile_size) {
		return;
	}
	_use_library_tile_size = enabled;
	// Shows/hides the model's own size in the inspector
	notify_property_list_changed();
	emit_changed();
}

bool VoxelBlockyModelCube::get_use_library_tile_size() const {
	return _use_library_tile_size;
}

void VoxelBlockyModelCube::set_use_library_texture(bool enabled) {
	if (enabled == _use_library_texture) {
		return;
	}
	_use_library_texture = enabled;
	notify_property_list_changed();
	emit_changed();
}

bool VoxelBlockyModelCube::get_use_library_texture() const {
	return _use_library_texture;
}

void VoxelBlockyModelCube::set_preview_texture(Ref<Texture2D> texture) {
	if (texture == _preview_texture) {
		return;
	}
	_preview_texture = texture;
	// Preview only: no re-bake needed, but editors showing the tile picker must refresh.
	emit_changed();
}

Ref<Texture2D> VoxelBlockyModelCube::get_preview_texture() const {
	return _preview_texture;
}

Vector2i VoxelBlockyModelCube::get_effective_atlas_size_in_tiles(const Vector2i library_size) const {
	return _use_library_tile_size ? library_size : _atlas_size_in_tiles;
}

Ref<Texture2D> VoxelBlockyModelCube::get_effective_preview_texture(const Ref<Texture2D> &library_texture) const {
	return _use_library_texture ? library_texture : _preview_texture;
}

void VoxelBlockyModelCube::set_atlas(Ref<VoxelBlockyTextureAtlas> atlas) {
	if (atlas == _atlas) {
		return;
	}
	_atlas = atlas;
	// Tile properties may switch to using the atlas
	notify_property_list_changed();
}

Ref<VoxelBlockyTextureAtlas> VoxelBlockyModelCube::get_atlas() const {
	return _atlas;
}

float VoxelBlockyModelCube::get_height() const {
	return _height;
}

void make_cube_side_vertices(StdVector<Vector3f> &positions, const unsigned int side_index, const float height) {
	positions.resize(4);
	for (unsigned int i = 0; i < 4; ++i) {
		const int corner = Cube::g_side_corners[side_index][i];
		Vector3f p = Cube::g_corner_position[corner];
		if (p.y > 0.9) {
			p.y = height;
		}
		positions[i] = p;
	}
}

void make_cube_side_indices(StdVector<int> &indices, const unsigned int side_index) {
	indices.resize(6);
	for (unsigned int i = 0; i < 6; ++i) {
		indices[i] = Cube::g_side_quad_triangles[side_index][i];
	}
}

void make_cube_side_tangents(StdVector<float> &tangents, const unsigned int side_index) {
	for (unsigned int i = 0; i < 4; ++i) {
		for (unsigned int j = 0; j < 4; ++j) {
			tangents.push_back(Cube::g_side_tangents[side_index][j]);
		}
	}
}

namespace {

void add(Span<Vector3f> vecs, Vector3f a) {
	for (Vector3f &v : vecs) {
		v += a;
	}
}

} // namespace

namespace blocky {

void make_cube_sides_vertices_tangents(
		Span<FixedArray<BakedModel::SideSurface, MAX_SURFACES>> sides_surfaces,
		const float height,
		const bool bake_tangents
) {
	for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
		BakedModel::SideSurface &side_surface = sides_surfaces[side][0];
		make_cube_side_vertices(side_surface.positions, side, height);
		make_cube_side_indices(side_surface.indices, side);
		if (bake_tangents) {
			make_cube_side_tangents(side_surface.tangents, side);
		}
	}
}

Cube::Side get_rotated_side(const Cube::Side src_side, const math::OrthoBasis ortho_basis) {
	const Vector3i dir = ortho_basis.xform(Cube::g_side_normals[src_side]);
	return Cube::dir_to_side(dir);
}

void rotate_ortho(
		FixedArray<FixedArray<BakedModel::SideSurface, VoxelBlockyModel::MAX_SURFACES>, Cube::SIDE_COUNT>
				&sides_surfaces,
		// Baked tile indices are per side too, so they must follow the faces when the model is rotated
		std::array<uint16_t, Cube::SIDE_COUNT> &side_tiles,
		// The texture of faces rotates with them
		std::array<uint8_t, Cube::SIDE_COUNT> &side_tile_rotations,
		std::array<uint16_t, Cube::SIDE_COUNT> &side_overlay_tiles,
		std::array<Vector2f, Cube::SIDE_COUNT> &side_uv_origins,
		std::array<uint8_t, Cube::SIDE_COUNT> &side_atlas_ids,
		const unsigned int ortho_rotation_index
) {
	const math::OrthoBasis ortho_basis = math::get_ortho_basis_from_index(ortho_rotation_index);
	const Basis3f basis(to_vec3f(ortho_basis.x), to_vec3f(ortho_basis.y), to_vec3f(ortho_basis.z));

	FixedArray<FixedArray<BakedModel::SideSurface, MAX_SURFACES>, Cube::SIDE_COUNT> rotated_sides_surfaces;
	std::array<uint16_t, Cube::SIDE_COUNT> rotated_side_tiles;
	rotated_side_tiles.fill(std::numeric_limits<uint16_t>::max());

	std::array<uint16_t, Cube::SIDE_COUNT> rotated_overlay_tiles;
	rotated_overlay_tiles.fill(std::numeric_limits<uint16_t>::max());
	std::array<Vector2f, Cube::SIDE_COUNT> rotated_uv_origins;
	std::array<uint8_t, Cube::SIDE_COUNT> rotated_atlas_ids;
	rotated_atlas_ids.fill(0xFF);

	for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
		FixedArray<BakedModel::SideSurface, MAX_SURFACES> &surfaces = sides_surfaces[side];

		const Cube::Side dst_side = get_rotated_side(static_cast<Cube::Side>(side), ortho_basis);
		rotated_side_tiles[dst_side] = side_tiles[side];
		rotated_overlay_tiles[dst_side] = side_overlay_tiles[side];
		rotated_uv_origins[dst_side] = side_uv_origins[side];
		rotated_atlas_ids[dst_side] = side_atlas_ids[side];

		FixedArray<Vector3f, 4> normals;
		for (Vector3f &n : normals) {
			n = to_vec3f(Cube::g_side_normals[side]);
		}

		unsigned int surface_index = 0;
		for (BakedModel::SideSurface &surface : surfaces) {
			// Move mesh to origin for easier rotation, since the baked mesh spans 0..1 instead of -0.5..0.5
			add(to_span(surface.positions), Vector3f(-0.5));
			rotate_mesh_arrays(to_span(surface.positions), to_span(normals), to_span(surface.tangents), basis);
			add(to_span(surface.positions), Vector3f(0.5));

			rotated_sides_surfaces[dst_side][surface_index] = std::move(surface);
			++surface_index;
		}
	}

	sides_surfaces = std::move(rotated_sides_surfaces);
	side_tiles = rotated_side_tiles;
	side_overlay_tiles = rotated_overlay_tiles;
	side_uv_origins = rotated_uv_origins;
	side_atlas_ids = rotated_atlas_ids;
	get_side_tile_rotations(ortho_basis, side_tile_rotations);
}

void bake_cube_geometry(
		const VoxelBlockyModelCube &config,
		Vector2i p_atlas_size,
		blocky::ModelBakingContext &baking_context
) {
	const float height = config.get_height();
	blocky::BakedModel &baked_data = baking_context.model;

	baked_data.model.surface_count = 1;

	BakedModel::Surface &surface = baked_data.model.surfaces[0];
	// The only way to specify materials in this model is via "material overrides", since there is no base mesh.
	// Even if none are specified, we should at least index the "empty" material.
	surface.material_id = baking_context.material_indexer.get_or_create_index(config.get_material_override(0));

	make_cube_sides_vertices_tangents(
			to_span(baked_data.model.sides_surfaces), config.get_height(), baking_context.tangents_enabled
	);

	std::array<std::array<Vector2f, 4>, 6> sides_uvs;

	const float inset_amount = 0.001;
	const float uv_top_y = Math::lerp(1.f - inset_amount, inset_amount, height);

	// Unit quad
	for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
		std::array<Vector2f, 4> &side_uvs = sides_uvs[side];
		for (unsigned int i = 0; i < 4; ++i) {
			Vector2f uv = Cube::g_side_uvs[side][i];
			if (uv.x < 0.1f) {
				uv.x += inset_amount;
			} else {
				uv.x -= inset_amount;
			}
			if (uv.y < 0.1f) {
				if (side == Cube::SIDE_POSITIVE_Y || side == Cube::SIDE_NEGATIVE_Y) {
					uv.y = uv_top_y;
				} else {
					uv.y += inset_amount;
				}
			} else {
				uv.y -= inset_amount;
			}
			side_uvs[i] = uv;
		}
	}

	Ref<VoxelBlockyTextureAtlas> atlas = config.get_atlas();
	if (atlas.is_valid()) {
		const Vector2i atlas_res = atlas->get_resolution();
		ZN_ASSERT_RETURN(atlas_res.x > 0 && atlas_res.y > 0);

		const Vector2f atlas_pixel_step_norm = Vector2f(1) / to_vec2f(atlas_res);

		const unsigned int atlas_index = baking_context.atlas_indexer.get_or_create_atlas_index(atlas);

		for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
			blocky::BakedModel::SideSurface &side_surface = baked_data.model.sides_surfaces[side][0];
			StdVector<Vector2f> &uvs = side_surface.uvs;
			uvs.resize(4);

			const std::array<Vector2f, 4> &uv_norm = sides_uvs[side];

			const int overlay_tile_id = config.get_overlay_atlas_tile_id(static_cast<VoxelBlockyModel::Side>(side));
			if (overlay_tile_id >= 0 && atlas->is_valid_tile_id(overlay_tile_id)) {
				baked_data.model.side_overlay_tiles[side] =
						baking_context.atlas_indexer.get_or_create_tile_index(atlas_index, overlay_tile_id);
			}

			const int tile_id = config.get_atlas_tile_id(static_cast<VoxelBlockyModel::Side>(side));
			if (tile_id >= 0) {
				const VoxelBlockyTextureAtlas::Tile &tile = atlas->get_tile(tile_id);

				// Set UVs to match the first tile in the group.

				const Vector2f uv00 = Vector2f(tile.position_x, tile.position_y) * atlas_pixel_step_norm;
				const Vector2f tile_step_norm = atlas_pixel_step_norm * to_vec2f(atlas->get_default_tile_resolution());
				baked_data.model.side_uv_origins[side] = uv00;
				baked_data.model.side_atlas_ids[side] = static_cast<uint8_t>(atlas_index);

				for (unsigned int i = 0; i < uv_norm.size(); ++i) {
					uvs[i] = uv00 + uv_norm[i] * tile_step_norm;
				}

				// We don't do special baking for Single tiles, it is equivalent to fixed UVs.
				if (tile.type != VoxelBlockyTextureAtlas::TILE_TYPE_SINGLE) {
					// UVs will be dynamically offset at meshing time
					const uint16_t baked_tile_index =
							baking_context.atlas_indexer.get_or_create_tile_index(atlas_index, tile_id);
					baked_data.model.side_tiles[side] = baked_tile_index;
				}
			} else {
				// Assigning some kind of default? This is not really a good case
				for (unsigned int i = 0; i < uv_norm.size(); ++i) {
					uvs[i] = uv_norm[i];
				}
			}
		}

	} else {
		// Legacy

		const Vector2f atlas_size = to_vec2f(p_atlas_size);
		ZN_ASSERT_RETURN(atlas_size.x > 0);
		ZN_ASSERT_RETURN(atlas_size.y > 0);
		const Vector2f s = Vector2f(1.0f) / atlas_size;

		for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
			blocky::BakedModel::SideSurface &side_surface = baked_data.model.sides_surfaces[side][0];
			StdVector<Vector2f> &uvs = side_surface.uvs;
			uvs.resize(4);

			const std::array<Vector2f, 4> &uv_norm = sides_uvs[side];

			for (unsigned int i = 0; i < 4; ++i) {
				uvs[i] = (to_vec2f(config.get_tile(VoxelBlockyModel::Side(side))) + uv_norm[i]) * s;
			}
		}
	}

	if (config.get_mesh_ortho_rotation_index() != 0) {
		rotate_ortho(
				baked_data.model.sides_surfaces,
				baked_data.model.side_tiles,
				baked_data.model.side_tile_rotations,
				baked_data.model.side_overlay_tiles,
				baked_data.model.side_uv_origins,
				baked_data.model.side_atlas_ids,
				config.get_mesh_ortho_rotation_index()
		);
	}

	baked_data.empty = false;
}

} // namespace blocky

void VoxelBlockyModelCube::bake(blocky::ModelBakingContext &ctx) const {
	ctx.model.clear();

	// Size comes from the library unless the model defines its own
	const Vector2i atlas_size = get_effective_atlas_size_in_tiles(ctx.atlas_indexer.cube_atlas_size_in_tiles);
	bake_cube_geometry(*this, atlas_size, ctx);

	VoxelBlockyModel::bake(ctx);
}

bool VoxelBlockyModelCube::is_empty() const {
	return false;
}

Ref<Mesh> VoxelBlockyModelCube::get_preview_mesh() const {
	// No library known here: assume the default library tile size.
	return get_preview_mesh_with_library_size(Vector2i(16, 16));
}

Ref<Mesh> VoxelBlockyModelCube::get_preview_mesh_with_library_size(const Vector2i library_size) const {
	const bool bake_tangents = false;

	blocky::BakedModel baked_data;
	baked_data.color = get_color();
	StdVector<Ref<Material>> materials;
	blocky::MaterialIndexer material_indexer{ materials };
	StdVector<Ref<VoxelBlockyFluid>> indexed_fluids;
	StdVector<blocky::BakedFluid> baked_fluids;
	StdVector<Ref<VoxelBlockyTextureAtlas>> atlases;
	StdVector<blocky::BakedLibrary::Tile> tiles;
	blocky::AtlasIndexer atlas_indexer(tiles);
	blocky::ModelBakingContext model_baking_context{
		baked_data, //
		bake_tangents, //
		material_indexer, //
		indexed_fluids, //
		baked_fluids, //
		atlas_indexer //
	};

	bake_cube_geometry(*this, get_effective_atlas_size_in_tiles(library_size), model_baking_context);

	Ref<Mesh> mesh = make_mesh_from_baked_data(baked_data, bake_tangents);

	for (unsigned int surface_index = 0; surface_index < _surface_count; ++surface_index) {
		Ref<Material> material = get_material_override(surface_index);
		mesh->surface_set_material(surface_index, material);
	}

	return mesh;
}

void VoxelBlockyModelCube::rotate_tiles_90(const math::Axis axis, const bool clockwise) {
	FixedArray<Vector2i, Cube::SIDE_COUNT> rotated_tiles;

	for (unsigned int src_side = 0; src_side < Cube::SIDE_COUNT; ++src_side) {
		const Vector3i dir = math::rotate_90(Cube::g_side_normals[src_side], axis, clockwise);
		Cube::Side dst_side = Cube::dir_to_side(dir);
		rotated_tiles[dst_side] = _tiles[src_side];
	}

	_tiles = rotated_tiles;

	// Collision boxes don't change with this kind of model. Height is always vertical.
	// VoxelBlockyModel::rotate_90(axis, clockwise);

	// Can't do that, it causes the sub-inspector to be entirely rebuilt, which fucks up the state of custom editors in
	// it...
	// notify_property_list_changed();

	emit_changed();
}

void VoxelBlockyModelCube::rotate_tiles_ortho(const math::OrthoBasis ortho_basis) {
	FixedArray<Vector2i, Cube::SIDE_COUNT> rotated_tiles;

	for (unsigned int src_side = 0; src_side < Cube::SIDE_COUNT; ++src_side) {
		const Cube::Side dst_side = blocky::get_rotated_side(static_cast<Cube::Side>(src_side), ortho_basis);
		rotated_tiles[dst_side] = _tiles[src_side];
	}

	_tiles = rotated_tiles;

	// Collision boxes don't change with this kind of model. Height is always vertical.
	// VoxelBlockyModel::rotate_90(axis, clockwise);

	// Can't do that, it causes the sub-inspector to be entirely rebuilt, which fucks up the state of custom editors in
	// it...
	// notify_property_list_changed();

	emit_changed();
}

void VoxelBlockyModelCube::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_height", "h"), &VoxelBlockyModelCube::set_height);
	ClassDB::bind_method(D_METHOD("get_height"), &VoxelBlockyModelCube::get_height);

	ClassDB::bind_method(D_METHOD("set_tile", "side", "position"), &VoxelBlockyModelCube::set_tile);
	ClassDB::bind_method(D_METHOD("get_tile", "side"), &VoxelBlockyModelCube::get_tile);

	ClassDB::bind_method(D_METHOD("set_atlas_size_in_tiles", "ts"), &VoxelBlockyModelCube::set_atlas_size_in_tiles);
	ClassDB::bind_method(D_METHOD("get_atlas_size_in_tiles"), &VoxelBlockyModelCube::get_atlas_size_in_tiles);

	ClassDB::bind_method(
			D_METHOD("set_use_library_tile_size", "enabled"), &VoxelBlockyModelCube::set_use_library_tile_size
	);
	ClassDB::bind_method(D_METHOD("get_use_library_tile_size"), &VoxelBlockyModelCube::get_use_library_tile_size);
	ClassDB::bind_method(
			D_METHOD("set_use_library_texture", "enabled"), &VoxelBlockyModelCube::set_use_library_texture
	);
	ClassDB::bind_method(D_METHOD("get_use_library_texture"), &VoxelBlockyModelCube::get_use_library_texture);
	ClassDB::bind_method(D_METHOD("set_preview_texture", "texture"), &VoxelBlockyModelCube::set_preview_texture);
	ClassDB::bind_method(D_METHOD("get_preview_texture"), &VoxelBlockyModelCube::get_preview_texture);

	ClassDB::bind_method(D_METHOD("set_atlas", "atlas"), &VoxelBlockyModelCube::set_atlas);
	ClassDB::bind_method(D_METHOD("get_atlas"), &VoxelBlockyModelCube::get_atlas);

	ClassDB::bind_method(D_METHOD("set_atlas_tile_id", "side", "tile_id"), &VoxelBlockyModelCube::set_atlas_tile_id);
	ClassDB::bind_method(D_METHOD("get_atlas_tile_id", "side"), &VoxelBlockyModelCube::get_atlas_tile_id);

	ADD_PROPERTY(
			PropertyInfo(Variant::FLOAT, "height", PROPERTY_HINT_RANGE, "0.001,1,0.001"), "set_height", "get_height"
	);

	ADD_PROPERTY(
			PropertyInfo(
					Variant::OBJECT, "atlas", PROPERTY_HINT_RESOURCE_TYPE, VoxelBlockyTextureAtlas::get_class_static()
			),
			"set_atlas",
			"get_atlas"
	);

	ADD_GROUP("Atlas tiles", "atlas_tile_id_");

	ClassDB::bind_method(D_METHOD("set_overlay_atlas_tile_id", "side", "tile_id"), &VoxelBlockyModelCube::set_overlay_atlas_tile_id);
	ClassDB::bind_method(D_METHOD("get_overlay_atlas_tile_id", "side"), &VoxelBlockyModelCube::get_overlay_atlas_tile_id);

	ADD_GROUP("Overlay tiles", "overlay_tile_id_");
#define ADD_OVERLAY_TILE_ID_PROPERTY(m_name, m_side)                                                                   \
	ADD_PROPERTYI(PropertyInfo(Variant::INT, m_name), "set_overlay_atlas_tile_id", "get_overlay_atlas_tile_id", m_side);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_left", Cube::SIDE_LEFT);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_right", Cube::SIDE_RIGHT);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_top", Cube::SIDE_TOP);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_bottom", Cube::SIDE_BOTTOM);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_front", Cube::SIDE_FRONT);
	ADD_OVERLAY_TILE_ID_PROPERTY("overlay_tile_id_back", Cube::SIDE_BACK);
	ADD_GROUP("", "");

#define ADD_ATLAS_TILE_ID_PROPERTY(m_name, m_side)                                                                     \
	ADD_PROPERTYI(PropertyInfo(Variant::INT, m_name), "set_atlas_tile_id", "get_atlas_tile_id", m_side);

	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_left", Cube::SIDE_LEFT);
	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_right", Cube::SIDE_RIGHT);
	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_top", Cube::SIDE_TOP);
	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_bottom", Cube::SIDE_BOTTOM);
	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_front", Cube::SIDE_FRONT);
	ADD_ATLAS_TILE_ID_PROPERTY("atlas_tile_id_back", Cube::SIDE_BACK);

	ADD_GROUP("", "");

	ADD_PROPERTY(
			PropertyInfo(Variant::INT, "mesh_ortho_rotation_index", PROPERTY_HINT_RANGE, "0,24"),
			"set_mesh_ortho_rotation_index",
			"get_mesh_ortho_rotation_index"
	);
}

} // namespace zylann::voxel
