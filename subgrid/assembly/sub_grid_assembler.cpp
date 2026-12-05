#include "sub_grid_assembler.h"
#include "core/math/random_number_generator.h"
#include "edition/voxel_tool.h"
#include "storage/voxel_buffer.h"
#include "terrain/variable_lod/voxel_lod_terrain.h"

#include "../../meshers/blocky/blocky_baked_library.h"
#include "../../meshers/blocky/blocky_rotation_variants.h"
#include "../../meshers/blocky/voxel_blocky_library_base.h"
#include "../../meshers/blocky/voxel_mesher_blocky.h"
#include "../../streams/sqlite/voxel_stream_sqlite.h"
#include "../sub_grid_manager.h"
#include "core/io/dir_access.h"

#include "../../storage/metadata/voxel_grid_metadata.h"

namespace zylann::voxel {

namespace {
// Shared with the lambda-based versions elsewhere in the module (voxel_sub_grid.cpp,
// sub_grid_manager.cpp) — same hex-pairs-of-bytes scheme.
String uuid_to_string_bytes(const uint8_t *uuid) {
	String s;
	for (int i = 0; i < 16; i++) {
		s += String::num_int64(uuid[i] >> 4, 16);
		s += String::num_int64(uuid[i] & 0xF, 16);
	}
	return s;
}
} // namespace

// Matches SimAssemblyContraption::DIRECTION_OFFSETS exactly:
// 6 cardinal faces + 12 edge diagonals (no face-corners or body-diagonals)
const Vector3i SubGridAssembler::OFFSETS_CARDINAL_AND_EDGE[18] = {
	// cardinal
	{ 1, 0, 0 },
	{ -1, 0, 0 },
	{ 0, 1, 0 },
	{ 0, -1, 0 },
	{ 0, 0, 1 },
	{ 0, 0, -1 },
	// edge diagonals
	{ 1, 1, 0 },
	{ -1, -1, 0 },
	{ 1, -1, 0 },
	{ -1, 1, 0 },
	{ 1, 0, 1 },
	{ -1, 0, -1 },
	{ 1, 0, -1 },
	{ -1, 0, 1 },
	{ 0, 1, 1 },
	{ 0, -1, -1 },
	{ 0, -1, 1 },
	{ 0, 1, -1 }
};

// ________________________________________________________________
// Rotation helpers

// Creates a world-to-local rotation which makes `facing` point toward local +Z.
//
// The returned OrthoBasis transforms a vector expressed in world coordinates
// into the body's local voxel coordinates.

// A cube rotation sending `facing` to +Z. Among the 4 possible rolls, prefer the one that keeps +Y up.
math::OrthoBasis SubGridAssembler::rotation_facing_to_plus_z(Vector3i facing) {
	math::OrthoBasis fallback;
	bool has_fallback = false;
	for (int i = 0; i < math::ORTHOGONAL_BASIS_COUNT; ++i) {
		const math::OrthoBasis b = math::get_ortho_basis_from_index(i);
		if (!(b.xform(facing) == Vector3i(0, 0, 1))) {
			continue;
		}
		if (b.xform(Vector3i(0, 1, 0)) == Vector3i(0, 1, 0)) {
			return b;
		}
		if (!has_fallback) {
			fallback = b;
			has_fallback = true;
		}
	}
	return fallback;
}

Quaternion SubGridAssembler::ortho_to_quat(const math::OrthoBasis &r) {
	Basis b;
	b.set_column(0, Vector3(r.x));
	b.set_column(1, Vector3(r.y));
	b.set_column(2, Vector3(r.z));
	return b.get_rotation_quaternion();
}

// ________________________________________________________________
// Public entry point

// Assembles everything connected to `start_world_pos`.
// Bearings/barrels found on the way become child bodies.
SubGridAssembler::AssembledBody *SubGridAssembler::assemble(
		VoxelLodTerrain *terrain,
		SubGridManager *manager,
		const String &saves_dir,
		Vector3i start_world_pos,
		const AssemblyConfig &config,
		String &out_error
) {
	return _assemble_internal(
			terrain,
			manager,
			saves_dir,
			start_world_pos,
			Vector3i(INT32_MIN, INT32_MIN, INT32_MIN),
			nullptr,
			config,
			out_error
	);
}

// Decides whether a voxel acts as a barrel.
// A barrel is a block entity whose action type (bits 12..15 of CHANNEL_DATA6)
// equals config.barrel_action_type.
//
// Legacy ID-based bearings are also supported.
bool SubGridAssembler::is_barrel_voxel(
		const AssemblyConfig &config,
		Ref<VoxelBlockyLibraryBase> lib,
		uint32_t voxel_id,
		uint32_t data6,
		Vector3i &out_facing
) {
	const int at = SubGridChunkMap::channel6_action_type(data6);
	if ((config.barrel_action_type != 0 && at == config.barrel_action_type) ||
		(config.joint_bearing_action_type != 0 && at == config.joint_bearing_action_type))  {
		out_facing = config.default_barrel_facing;

		if (lib.is_valid()) {
			RWLockRead lock(lib->get_baked_data_rw_lock());

			const blocky::BakedLibrary &baked = lib->get_baked_data();

			Vector3i f;
			if (blocky::get_voxel_forward(baked, voxel_id, f)) {
				out_facing = Vector3i(-f.x, -f.y, -f.z);
			}
		}

		return true;
	}

	if (is_bearing_voxel(config, voxel_id)) {
		out_facing = facing_from_bearing_id(voxel_id);
		return true;
	}

	return false;
}

// Assembles the structure in front of a barrel placed in the terrain.
// The barrel itself stays in the terrain.
SubGridAssembler::AssembledBody *SubGridAssembler::assemble_barrel(
		VoxelLodTerrain *terrain,
		SubGridManager *manager,
		const String &saves_dir,
		Vector3i barrel_pos,
		const AssemblyConfig &config,
		String &out_error
) {
	ERR_FAIL_COND_V(terrain == nullptr, nullptr);

	Ref<VoxelTool> tool = terrain->get_voxel_tool();
	ERR_FAIL_COND_V(!tool.is_valid(), nullptr);

	tool->set_channel(VoxelBuffer::CHANNEL_DATA6);
	const uint32_t data6 = tool->get_voxel(barrel_pos);

	tool->set_channel(VoxelBuffer::CHANNEL_TYPE);
	const uint32_t barrel_id = tool->get_voxel(barrel_pos);

	Ref<VoxelMesherBlocky> mesher = terrain->get_mesher();

	Ref<VoxelBlockyLibraryBase> lib = mesher.is_valid() ? mesher->get_library() : Ref<VoxelBlockyLibraryBase>();

	Vector3i facing;

	if (barrel_id == 0 || SubGridChunkMap::channel6_action_type(data6) != config.barrel_action_type ||
		!is_barrel_voxel(config, lib, barrel_id, data6, facing)) {
		out_error = "Not a barrel";
		return nullptr;
	}

	const BarrelInfo info{ barrel_pos, facing, bearing_mode_for(config, data6) };

	return _assemble_internal(terrain, manager, saves_dir, barrel_pos + facing, barrel_pos, &info, config, out_error);
}

// ________________________________________________________________
// Shared implementation

SubGridAssembler::AssembledBody *SubGridAssembler::_assemble_internal(
		VoxelLodTerrain *terrain,
		SubGridManager *manager,
		const String &saves_dir,
		Vector3i start_world_pos,
		Vector3i anchor,
		const BarrelInfo *barrel,
		const AssemblyConfig &config,
		String &out_error
) {
	ERR_FAIL_COND_V(terrain == nullptr, nullptr);
	ERR_FAIL_COND_V(manager == nullptr, nullptr);

	Ref<VoxelTool> tool = terrain->get_voxel_tool();
	ERR_FAIL_COND_V(!tool.is_valid(), nullptr);

	const String saves_dir_abs = ProjectSettings::get_singleton()->globalize_path(saves_dir);

	// terrain->get_stream() returns Ref<VoxelStream> (base class) — downcast explicitly.
	// Null if the terrain isn't using VoxelStreamSQLite, which migrate_block_entity_blocking
	// handles gracefully (nothing to migrate found).
	Ref<VoxelStreamSQLite> terrain_stream = Object::cast_to<VoxelStreamSQLite>(terrain->get_stream().ptr());
	print_line(
			String("[assemble] terrain_stream valid=") + (terrain_stream.is_valid() ? "true" : "false") +
			(terrain_stream.is_valid() ? (" db_path=" + terrain_stream->get_database_path()) : "")
	);

	Ref<VoxelMesherBlocky> blocky_mesher = terrain->get_mesher();
	Ref<VoxelBlockyLibraryBase> lib =
			blocky_mesher.is_valid() ? blocky_mesher->get_library() : Ref<VoxelBlockyLibraryBase>();

	// Use the actual terrain format.
	VoxelFormat format;
	Ref<godot::VoxelFormat> terrain_format = terrain->get_format();
	if (terrain_format.is_valid()) {
		format = terrain_format->get_internal();
	}

	// Check starting block is not air.
	uint32_t start_voxel = tool->get_voxel(start_world_pos);
	if (start_voxel == 0) {
		out_error = barrel != nullptr ? "Nothing in front of the barrel" : "Assembly start position is air";

		return nullptr;
	}

	// Allocate the root body.
	AssembledBody *root = memnew(AssembledBody);
	generate_uuid_v4(root->uuid);
	root->metadata.is_root = true;
	memcpy(root->metadata.uuid, root->uuid, 16);

	root->local_origin_in_world = start_world_pos;

	if (barrel != nullptr) {
		// Terrain-anchored root.
		//
		// The barrel stays in the terrain, while the assembled structure
		// is stored in a local coordinate system where the barrel's facing
		// direction becomes local +Z.

		root->terrain_anchored = true;
		root->metadata.is_terrain_anchored = true;

		root->metadata.rotation_axis = barrel->facing;
		root->metadata.pivot_in_parent_local = barrel->pos;

		root->metadata.promoted_pivot_world = Vector3(barrel->pos) + Vector3(0.5f, 0.5f, 0.5f);
		root->metadata.bearing_mode = barrel->mode;
		root->to_local = rotation_facing_to_plus_z(barrel->facing);

		// anchor_base_rotation is local-to-world.
		root->metadata.anchor_base_rotation = ortho_to_quat(root->to_local.inverted());

		root->metadata.world_position = Vector3(start_world_pos);
		root->metadata.world_rotation = root->metadata.anchor_base_rotation;
	}

	const String root_uuid_str = uuid_to_string_bytes(root->uuid);

	HashSet<Vector3i> visited;

	{
		const String ships_dir = saves_dir_abs.path_join("ships");

		if (!DirAccess::dir_exists_absolute(ships_dir)) {
			DirAccess::make_dir_recursive_absolute(ships_dir);
		}
	}

	flood_fill(
			tool.ptr(),
			terrain_stream,
			manager,
			saves_dir_abs,
			root_uuid_str,
			start_world_pos,
			anchor,
			start_world_pos,
			config,
			visited,
			root,
			format,
			lib,
			out_error
	);

	if (!out_error.is_empty()) {
		// Clean up partial result
		_free_tree(root);
		return nullptr;
	}

	_migrate_entities(tool.ptr(), manager, terrain_stream, saves_dir_abs, root, out_error);
	if (!out_error.is_empty()) {
		_free_tree(root);
		return nullptr;
	}

	_copy_grids_from_terrain(terrain, root, lib);

	// Erase only after the entire flood-fill and migration succeeded.
	_erase_from_terrain(terrain, tool.ptr(), root, lib);

	return root;
}

// ________________________________________________________________
// Copy voxel-grid metadata

void SubGridAssembler::_copy_grids_from_terrain(
		VoxelLodTerrain *terrain,
		AssembledBody *body,
		Ref<VoxelBlockyLibraryBase> lib
) {
	// Matrix representation of the body's world-to-local rotation.
	//
	// OrthoBasis stores its matrix columns in x, y and z.
	// VoxelGridMetadata::rotate_into expects a row-major matrix.
	const math::OrthoBasis &r = body->to_local;

	const int M[3][3] = { { r.x.x, r.y.x, r.z.x }, { r.x.y, r.y.y, r.z.y }, { r.x.z, r.y.z, r.z.z } };

	for (const KeyValue<Vector3i, uint32_t> &kv : body->world_blocks) {
		VoxelGridMetadata g;

		if (!terrain->get_storage().try_get_voxel_grid(kv.key, g)) {
			continue;
		}

		VoxelGridMetadata rotated_grid;

		g.rotate_into(M, rotated_grid);

		// Rotate the individual block IDs stored inside the voxel grid.
		if (lib.is_valid()) {
			RWLockRead lock(lib->get_baked_data_rw_lock());

			const blocky::BakedLibrary &baked = lib->get_baked_data();

			const unsigned int count = VoxelGridMetadata::cell_count(rotated_grid.res);

			for (unsigned int i = 0; i < count; ++i) {
				rotated_grid.cells[i] = uint16_t(blocky::rotate_voxel_id(baked, rotated_grid.cells[i], body->to_local));
			}
		}
		const Vector3i local_pos = body->to_local.xform(kv.key - body->local_origin_in_world);
		body->chunks.set_voxel_grid(local_pos, rotated_grid);
	}
	for (AssembledBody *child : body->children) {
		_copy_grids_from_terrain(terrain, child, lib);
	}
}

// ________________________________________________________________
// Recursive flood-fill

void SubGridAssembler::flood_fill(
		VoxelTool *tool,
		Ref<VoxelStreamSQLite> terrain_stream,
		SubGridManager *manager,
		const String &saves_dir,
		const String &dst_ship_uuid,
		Vector3i start,
		Vector3i anchor,
		Vector3i local_origin,
		const AssemblyConfig &config,
		HashSet<Vector3i> &visited,
		AssembledBody *out_body,
		const VoxelFormat &format,
		Ref<VoxelBlockyLibraryBase> lib,
		String &out_error
) {
	out_body->chunks.set_format(format);

	LocalVector<Vector3i> frontier;
	frontier.push_back(start);
	uint32_t head = 0;

	int block_count = 0;

	// Set channel once for normal voxel reads
	tool->set_channel(VoxelBuffer::CHANNEL_TYPE);

	while (head < frontier.size()) {
		const Vector3i pos = frontier[head];
		head++;

		if (visited.has(pos)) {
			continue;
		}
		visited.insert(pos);

		// Stop at the anchor - prevents re-entering the parent body
		if (pos == anchor) {
			continue;
		}

		const uint32_t voxel = tool->get_voxel(pos);

		if (voxel == 0) {
			continue;
		}

		if (!is_movable(tool, pos)) {
			out_error = "Block is not movable";
			return;
		}

		block_count++;
		if (block_count > config.max_blocks) {
			out_error = "Structure too large";
			return;
		}

		// Read DATA6 once.
		tool->set_channel(VoxelBuffer::CHANNEL_DATA6);
		const uint32_t data6 = tool->get_voxel(pos);

		tool->set_channel(VoxelBuffer::CHANNEL_TYPE);

		Vector3i barrel_facing;

		const bool is_barrel = is_barrel_voxel(config, lib, voxel, data6, barrel_facing);

		// Convert the terrain position into this body's local coordinate system.
		const Vector3i local_pos = out_body->to_local.xform(pos - local_origin);

		// Keep the original world voxel ID for terrain cleanup.
		out_body->world_blocks[pos] = voxel;

		// Rotate the block's orientation into the body's local coordinate system.
		uint32_t local_voxel = voxel;

		if (lib.is_valid()) {
			RWLockRead lock(lib->get_baked_data_rw_lock());

			const blocky::BakedLibrary &baked = lib->get_baked_data();

			local_voxel = blocky::rotate_voxel_id(baked, voxel, out_body->to_local);
		}

		// Copy every tracked channel.
		for (int c = 0; c < SubGridChunkMap::SUBGRID_CHANNEL_COUNT; c++) {
			const VoxelBuffer::ChannelId channel = SubGridChunkMap::SUBGRID_CHANNELS[c];
			uint32_t v;
			if (channel == VoxelBuffer::CHANNEL_TYPE) {
				v = local_voxel;

			} else if (channel == VoxelBuffer::CHANNEL_DATA6) {
				if (data6 != 0) {
					out_body->entity_moves.push_back({ pos, local_pos });
				}

				// Raw markers (< 4096) have no row to migrate.
				// Entity encodings are filled in by _migrate_entities.
				v = data6 < 4096 ? data6 : 0;

			} else {
				tool->set_channel(channel);
				v = tool->get_voxel(pos);
			}
			out_body->chunks.set_voxel(v, local_pos, channel);
		}
		tool->set_channel(VoxelBuffer::CHANNEL_TYPE);

		// Barrel / bearing block: spawn a child body in front of it.
		if (is_barrel) {
			const Vector3i facing = barrel_facing;
			const Vector3i attach_pos = pos + facing;

			if (!visited.has(attach_pos) && tool->get_voxel(attach_pos) != 0) {
				AssembledBody *child = memnew(AssembledBody);
				generate_uuid_v4(child->uuid);

				// Convert the barrel's facing from world coordinates
				// into the parent's local coordinate system.
				const Vector3i local_facing = out_body->to_local.xform(facing);

				// This rotation maps the parent's local coordinates
				// into the child's local coordinate system.
				const math::OrthoBasis child_mount_rotation = rotation_facing_to_plus_z(local_facing);

				// Compose the child world-to-local rotation.
				child->to_local = child_mount_rotation * out_body->to_local;

				// The pivot belongs to the parent coordinate system.
				child->metadata.pivot_in_parent_local = local_pos;

				// The rotation axis is also expressed in parent-local coordinates.
				child->metadata.rotation_axis = local_facing;

				child->metadata.is_root = false;

				// The child's base orientation is child-local to parent-local.
				child->metadata.anchor_base_rotation = ortho_to_quat(child_mount_rotation.inverted());

				child->metadata.bearing_mode = bearing_mode_for(config, data6);

				child->local_origin_in_world = attach_pos;

				memcpy(child->metadata.uuid, child->uuid, 16);
				memcpy(child->metadata.parent_uuid, out_body->uuid, 16);

				const String child_uuid_str = uuid_to_string_bytes(child->uuid);

				flood_fill(
						tool,
						terrain_stream,
						manager,
						saves_dir,
						child_uuid_str,
						attach_pos,
						pos,
						attach_pos,
						config,
						visited,
						child,
						format,
						lib,
						out_error
				);

				if (!out_error.is_empty()) {
					_free_tree(child);
					return;
				}

				out_body->children.push_back(child);
			}

			continue;
		}

		//Normal block: add neighbors
		const int num_offsets = config.diagonal_stick ? 18 : 6;

		for (int i = 0; i < num_offsets; i++) {
			const Vector3i neighbor = pos + OFFSETS_CARDINAL_AND_EDGE[i];

			if (!visited.has(neighbor) && neighbor != anchor) {
				frontier.push_back(neighbor);
			}
		}
	}
}

// ________________________________________________________________
// Erase assembled blocks from terrain (called only on success)

void SubGridAssembler::_erase_from_terrain(
		VoxelLodTerrain *terrain,
		VoxelTool *tool,
		AssembledBody *body,
		Ref<VoxelBlockyLibraryBase> lib
) {
	for (const KeyValue<Vector3i, uint32_t> &kv : body->world_blocks) {
		bool relevant = false;
		if (lib.is_valid()) {
			RWLockRead lock(lib->get_baked_data_rw_lock());
			const blocky::BakedLibrary &baked = lib->get_baked_data();
			relevant = baked.has_model(kv.value) && baked.models[kv.value].light_emission > 0;
		}
		tool->set_channel(VoxelBuffer::CHANNEL_TYPE);

		tool->set_voxel(kv.key, 0, relevant);
		terrain->get_storage().clear_voxel_grid(kv.key);
		tool->set_channel(VoxelBuffer::CHANNEL_DATA6);
		tool->set_voxel(kv.key, 0, false); // clear stale entity marker too
	}
	for (AssembledBody *child : body->children) {
		_erase_from_terrain(terrain, tool, child, lib);
	}
}

// ________________________________________________________________
// Helpers

bool SubGridAssembler::is_movable(VoxelTool *tool, Vector3i pos) {
	// Non-movable = bedrock equivalent.
	// In your library, block ID 1 might be bedrock, etc.
	// For now: everything non-air is movable.
	// Replace with a lookup into VoxelBlockyLibrary tags when you have them.
	uint32_t v = tool->get_voxel(pos);
	return v != 0;
}
/*
Vector3i SubGridAssembler::_facing_from_index(uint32_t idx) {
	// Matches Godot's Direction enum order
	switch (idx) {
		case 0:
			return { 1, 0, 0 }; // +X
		case 1:
			return { -1, 0, 0 }; // -X
		case 2:
			return { 0, 1, 0 }; // +Y
		case 3:
			return { 0, -1, 0 }; // -Y
		case 4:
			return { 0, 0, 1 }; // +Z
		case 5:
			return { 0, 0, -1 }; // -Z
		default:
			ERR_PRINT("Invalid facing index");
			return { 0, 1, 0 };
	}
} */

void SubGridAssembler::_free_tree(AssembledBody *body) {
	if (body == nullptr)
		return;
	for (AssembledBody *child : body->children) {
		_free_tree(child);
	}
	memdelete(body);
}

void SubGridAssembler::generate_uuid_v4(uint8_t *out_16bytes) {
	// Simple UUID v4 using Godot's random number generator
	// Good enough for ship IDs - not cryptographically secure
	RandomNumberGenerator rng;
	rng.randomize();
	for (int i = 0; i < 16; i++) {
		out_16bytes[i] = (uint8_t)(rng.randi() & 0xFF);
	}
	// Set version 4 bits per RFC 4122
	out_16bytes[6] = (out_16bytes[6] & 0x0F) | 0x40;
	out_16bytes[8] = (out_16bytes[8] & 0x3F) | 0x80;
}

bool SubGridAssembler::is_bearing_voxel(const AssemblyConfig &config, uint32_t voxel_id) {
	if (config.bearing_voxel_id_max == 0)
		return false;
	return voxel_id >= config.bearing_voxel_id_min && voxel_id <= config.bearing_voxel_id_max;
}

Vector3i SubGridAssembler::facing_from_bearing_id(uint32_t voxel_id) {
	switch (voxel_id) {
		case 2:
			return { 1, 0, 0 }; // +X
		case 3:
			return { -1, 0, 0 }; // -X
		case 4:
			return { 0, 1, 0 }; // +Y
		case 5:
			return { 0, -1, 0 }; // -Y
		case 6:
			return { 0, 0, 1 }; // +Z
		case 7:
			return { 0, 0, -1 }; // -Z
		default:
			return { 0, 1, 0 };
	}
}

void SubGridAssembler::_migrate_entities(
		VoxelTool *tool,
		SubGridManager *manager,
		Ref<VoxelStreamSQLite> terrain_stream,
		const String &saves_dir_abs,
		AssembledBody *body,
		String &out_error
) {
	if (!body->entity_moves.empty()) {
		StdVector<sqlite::EntityChannelWrite> dst_values;
		StdVector<sqlite::EntityPromotion> src_promotions;
		const bool ok = manager->migrate_entities_blocking(
				terrain_stream,
				"",
				"",
				Ref<VoxelStreamSQLite>(),
				uuid_to_string_bytes(body->uuid),
				saves_dir_abs,
				body->entity_moves,
				dst_values,
				src_promotions
		);
		if (!ok) {
			out_error = "Failed to move block entities into the new ship";
			return;
		}
		for (const sqlite::EntityChannelWrite &w : dst_values) {
			body->chunks.set_voxel(w.value, w.voxel, VoxelBuffer::CHANNEL_DATA6);
		}

	}
	for (AssembledBody *child : body->children) {
		_migrate_entities(tool, manager, terrain_stream, saves_dir_abs, child, out_error);
		if (!out_error.is_empty()) {
			return;
		}
	}
}

uint8_t SubGridAssembler::bearing_mode_for(const AssemblyConfig &config, uint32_t data6) {
	return (config.joint_bearing_action_type != 0 &&
			SubGridChunkMap::channel6_action_type(data6) == config.joint_bearing_action_type)
			? 1
			: 0;
}

} // namespace zylann::voxel
