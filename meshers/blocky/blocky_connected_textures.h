#ifndef VOXEL_BLOCKY_CONNECTED_TEXTURES_H
#define VOXEL_BLOCKY_CONNECTED_TEXTURES_H

#include "../../util/containers/span.h"
#include "../../util/godot/core/rect2i.h"
#include "../../util/godot/macros.h"
#include "blocky_baked_library.h"
#include <limits>

ZN_GODOT_FORWARD_DECLARE(class Image);

namespace zylann::voxel::blocky {

static constexpr unsigned int BLOB9_TILE_COUNT = 47;
// TODO Can't use Vector2i because Godot doesn't define a constexpr constructor
static constexpr unsigned int BLOB9_DEFAULT_LAYOUT_SIZE_X = 12;
static constexpr unsigned int BLOB9_DEFAULT_LAYOUT_SIZE_Y = 4;

static constexpr unsigned int BLOB9_RANDOM_LAYOUT_SIZE_Y = BLOB9_DEFAULT_LAYOUT_SIZE_Y * 2;
static constexpr unsigned int BLOB9_RANDOM_HALF_TILE_COUNT = BLOB9_DEFAULT_LAYOUT_SIZE_X * BLOB9_DEFAULT_LAYOUT_SIZE_Y;
static constexpr unsigned int BLOB9_RANDOM_UNUSED_TILE_INDEX = BLOB9_TILE_COUNT;

enum Compact5Index {
	COMPACT5_POINT = 0,
	COMPACT5_HORIZONTAL = 1,
	COMPACT5_VERTICAL = 2,
	COMPACT5_CROSS = 3,
	COMPACT5_FULL = 4,
	COMPACT5_TILE_COUNT = 5
};

void generate_atlas_from_compact5(
		const Image &input_image,
		const Vector2i tile_res,
		const std::array<Vector2i, Compact5Index::COMPACT5_TILE_COUNT> &input_positions,
		const Vector2i margin,
		Image &output_image,
		const Vector2i output_position
);

std::array<uint8_t, COMPACT5_TILE_COUNT> get_blob9_reference_cases_for_compact5();

uint8_t get_connection_mask_from_case_index(const uint8_t case_index);

// Tiles may be rotated on a side when the model is rotated (see blocky_tile_orientation.h). These functions express
// tile jumps and tile coordinates in the orientation the tile actually has, `quarter_turns` being the value found in BakedModel::Model::side_tile_rotations.
inline Vector3i rotate_tile_jump(const Vector3i jump, const uint8_t quarter_turns) {
	switch (quarter_turns & 3) {
		case 1:
			return Vector3i(jump.y, -jump.x, jump.z);
		case 2:
			return Vector3i(-jump.x, -jump.y, jump.z);
		case 3:
			return Vector3i(-jump.y, jump.x, jump.z);
		default:
			return jump;
	}
}

inline void rotate_tile_coords(int &u, int &v, const uint8_t quarter_turns) {
	const int pu = u;
	const int pv = v;
	switch (quarter_turns & 3) {
		case 1:
			u = pv;
			v = -pu;
			break;
		case 2:
			u = -pu;
			v = -pv;
			break;
		case 3:
			u = -pv;
			v = pu;
			break;
		default:
			break;
	}
}
uint8_t get_case_index_from_connection_mask(const uint8_t cm);

// True if `receiver`'s face on `side` will show an overlay emitted by `emitter`.
inline bool receives_overlay_from(
		const BakedLibrary &lib,
		const BakedModel &emitter,
		const BakedModel &receiver,
		const Cube::Side side
) {
	const uint8_t group = emitter.overlay_group;
	if (group == 0 || group > 32 || ((receiver.overlay_accept_mask >> (group - 1)) & 1) == 0) {
		return false;
	}
	const uint16_t ot_index = emitter.model.side_overlay_tiles[side];
	if (ot_index == std::numeric_limits<uint16_t>::max()) {
		return false;
	}
	const uint8_t atlas_id = receiver.model.side_atlas_ids[side];
	if (atlas_id == 0xFF) {
		return false;
	}
	const BakedLibrary::Tile &ot = lib.tiles[ot_index];
	return ot.type == TILE_BLOB9 && ot.atlas_id == atlas_id;
}

template <typename TModelID>
uint8_t fetch_connection_mask(
		const Span<const TModelID> model_buffer,
		const BakedModel &current_model,
		const TModelID current_model_index,
		const uint32_t voxel_index,
		// How much to move in `model_buffer` in order to go towards +X or +Y in the tile referential (X right Y down).
		// +Z may also be used to check the voxel above.
		const Vector3i jump,
		const Cube::Side side,
		const BakedLibrary &library,
		const bool connect_to_covered,
		const bool count_overlay_receivers = false
) {
	// 0 1 2   o---x
	// 3 x 4   |
	// 5 6 7   y
	const std::array<uint32_t, 8> neighbor_indices = { voxel_index - jump.y - jump.x, voxel_index - jump.y,
													   voxel_index - jump.y + jump.x, voxel_index - jump.x,
													   voxel_index + jump.x,		  voxel_index + jump.y - jump.x,
													   voxel_index + jump.y,		  voxel_index + jump.y + jump.x };

	uint8_t connection_mask = 0;
	const uint32_t air_id = 0;

	if (connect_to_covered) {
		for (unsigned int i = 0; i < neighbor_indices.size(); ++i) {
			const uint32_t ni = neighbor_indices[i];
			const TModelID nv = model_buffer[ni];

			// Try to check most common cases first

			if (nv == current_model_index) {
				connection_mask |= (1 << i);

			} else if (nv != air_id && nv < library.models.size()) {
				const BakedModel &neighbor_model = library.models[nv];

				const uint32_t current_tile = current_model.model.side_tiles[side];
				const uint32_t neighbor_tile = neighbor_model.model.side_tiles[side];

				if (current_tile == neighbor_tile) {
					connection_mask |= (1 << i);
				}
			}
		}

	} else {
		for (unsigned int i = 0; i < neighbor_indices.size(); ++i) {
			const uint32_t ni = neighbor_indices[i];
			const TModelID nv = model_buffer[ni];

			// Try to check most common cases first

			if (nv == current_model_index) {
				const uint32_t ani = ni + jump.z;
				const uint32_t anv = model_buffer[ani];

				if (anv == air_id || is_face_visible(library, current_model, anv, side)) {
					connection_mask |= (1 << i);
				}

			} else if (nv != air_id && nv < library.models.size()) {
				const BakedModel &neighbor_model = library.models[nv];

				const uint32_t current_tile = current_model.model.side_tiles[side];
				const uint32_t neighbor_tile = neighbor_model.model.side_tiles[side];

				if (current_tile == neighbor_tile) {
					const uint32_t ani = ni + jump.z;
					const TModelID anv = model_buffer[ani];

					if (anv == air_id || is_face_visible(library, current_model, anv, side)) {
						connection_mask |= (1 << i);
					}
				}
			}
		}
	}

	// Neighbors that will show this model's overlay count as connected, so the tile does not draw an edge towards
	// them (the overlay continues it).
	if (count_overlay_receivers && current_model.overlay_group != 0) {
		for (unsigned int i = 0; i < neighbor_indices.size(); ++i) {
			if (connection_mask & (1 << i)) {
				continue;
			}
			const uint32_t ni = neighbor_indices[i];
			const uint32_t nv = model_buffer[ni];
			if (nv == air_id || nv >= library.models.size()) {
				continue;
			}
			const BakedModel &neighbor_model = library.models[nv];
			if (!receives_overlay_from(library, current_model, neighbor_model, side)) {
				continue;
			}
			// The receiving face must be exposed, otherwise no overlay is drawn there
			const uint32_t ani = ni + jump.z;
			const uint32_t anv = model_buffer[ani];
			if (anv == air_id || is_face_visible(library, neighbor_model, anv, side)) {
				connection_mask |= (1 << i);
			}
		}
	}

	return connection_mask;
}

struct OverlayLayer {
	uint16_t tile_index = 0; // baked overlay tile (index in BakedLibrary::tiles)
	uint8_t group = 0; // lowest group among contributors, used as draw order
	uint8_t mask = 0; // neighbors (0 1 2 / 3 x 4 / 5 6 7) that contribute this overlay
};

struct OverlayResult {

	std::array<OverlayLayer, 8> layers;
	unsigned int count = 0;
};

// One layer per distinct overlay tile among the accepted neighbors, sorted by group then tile index.
template <typename TModelID>
OverlayResult fetch_overlay_layers(
		const Span<const TModelID> model_buffer,
		const uint32_t voxel_index,
		const Vector3i jump,
		const Cube::Side side,
		const BakedLibrary &library,
		const uint32_t accept_mask
) {
	const int vi = voxel_index;
	const std::array<int, 8> neighbor_indices = { vi - jump.y - jump.x, vi - jump.y,		 vi - jump.y + jump.x,
												  vi - jump.x,			vi + jump.x,		 vi + jump.y - jump.x,
												  vi + jump.y,			vi + jump.y + jump.x };
	OverlayResult result;

	for (unsigned int i = 0; i < 8; ++i) {
		const int ni = neighbor_indices[i];
		const uint32_t nv = model_buffer[ni];
		if (nv == 0 || nv >= library.models.size()) {
			continue;
		}
		const BakedModel &nm = library.models[nv];
		const uint8_t group = nm.overlay_group;
		if (group == 0 || group > 32 || ((accept_mask >> (group - 1)) & 1) == 0) {
			continue;
		}
		const uint16_t tile_index = nm.model.side_overlay_tiles[side];
		if (tile_index == std::numeric_limits<uint16_t>::max()) {
			continue;
		}
		// The emitter's own face must be exposed, otherwise buried grass would spread
		const uint32_t anv = model_buffer[ni + jump.z];
		if (anv != 0 && !is_face_visible(library, nm, anv, side)) {
			continue;
		}

		// Same overlay tile = same layer, whatever the block or group
		unsigned int li = 0;
		while (li < result.count && result.layers[li].tile_index != tile_index) {
			++li;
		}
		if (li == result.count) {
			result.layers[li].tile_index = tile_index;
			result.layers[li].group = group;
			++result.count;
		} else if (group < result.layers[li].group) {
			result.layers[li].group = group;
		}
		result.layers[li].mask |= (1 << i);
	}

	// Insertion sort, at most 8 entries: lower groups underneath
	for (unsigned int a = 1; a < result.count; ++a) {
		const OverlayLayer key = result.layers[a];
		int b = static_cast<int>(a) - 1;
		while (b >= 0 &&
			   (result.layers[b].group > key.group ||
				(result.layers[b].group == key.group && result.layers[b].tile_index > key.tile_index))) {
			result.layers[b + 1] = result.layers[b];
			--b;
		}
		result.layers[b + 1] = key;
	}
	return result;
}

} // namespace zylann::voxel::blocky

#endif // VOXEL_BLOCKY_CONNECTED_TEXTURES_H
