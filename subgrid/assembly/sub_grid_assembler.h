#pragma once

#include "../lod/sub_grid_chunk_map.h"
#include "../storage/voxel_format.h"
#include "../sub_grid_metadata.h"
#include "core/templates/hash_set.h"
#include "edition/voxel_tool.h"
#include "../../streams/sqlite/entity_types.h"
#include "../../meshers/blocky/blocky_rotation_variants.h"
#include "../../util/math/ortho_basis.h"


// Forward declarations
namespace zylann::voxel {
class VoxelToolTerrain;
class VoxelLodTerrain;
class SubGridManager;
class VoxelStreamSQLite;
} // namespace zylann::voxel

namespace zylann::voxel {

class SubGridAssembler {
public:
	struct AssembledBody {
		uint8_t uuid[16];
		SubGridMetadata metadata;
		SubGridChunkMap chunks;
		HashMap<Vector3i, uint32_t> world_blocks;
		Vector3i local_origin_in_world;
		Vector<AssembledBody *> children;
		bool terrain_anchored = false;
		StdVector<sqlite::EntityMove> entity_moves; // terrain voxel -> ship-local voxel, moved after the fill succeeded
		math::OrthoBasis to_local; // world offset from the body's origin -> local voxel index (identity for normal roots)
	};

	struct AssemblyConfig {
		int max_blocks = 4096;
		bool diagonal_stick = true;
		int barrel_action_type = SubGridChunkMap::BARREL_ACTION_TYPE; // 0 disables barrels
		int joint_bearing_action_type = SubGridChunkMap::JOINT_BEARING_ACTION_TYPE;
		Vector3i default_barrel_facing = Vector3i(0, 1, 0);
		uint32_t bearing_voxel_id_min = 0;
		uint32_t bearing_voxel_id_max = 0; // set to 0 to disable legacy id-based bearings
	};

	struct BarrelInfo {
		Vector3i pos;
		Vector3i facing;
		uint8_t mode = 0;
	};

	static AssembledBody *assemble_barrel(
			VoxelLodTerrain *terrain,
			SubGridManager *manager,
			const String &saves_dir,
			Vector3i barrel_pos,
			const AssemblyConfig &config,
			String &out_error
	);
	static AssembledBody *assemble(
			VoxelLodTerrain *terrain,
			SubGridManager *manager,
			const String &saves_dir,
			Vector3i start_world_pos,
			const AssemblyConfig &config,
			String &out_error
	);

	static bool is_barrel_voxel(
			const AssemblyConfig &config,
			Ref<VoxelBlockyLibraryBase> lib,
			uint32_t voxel_id,
			uint32_t data6,
			Vector3i &out_facing
	);

	static void _free_tree(AssembledBody *body);
	static void generate_uuid_v4(uint8_t *out_16bytes);
	static bool is_bearing_voxel(const AssemblyConfig &config, uint32_t voxel_id);
	static Vector3i facing_from_bearing_id(uint32_t voxel_id);

	static const Vector3i OFFSETS_CARDINAL_AND_EDGE[18];

	static math::OrthoBasis rotation_facing_to_plus_z(Vector3i facing);
	static Quaternion ortho_to_quat(const math::OrthoBasis &r);

	static uint8_t bearing_mode_for(const AssemblyConfig &config, uint32_t data6);

private:
	static void flood_fill(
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
			String &out_error);

	static void _erase_from_terrain(VoxelLodTerrain *terrain, VoxelTool *tool, AssembledBody *body, Ref<VoxelBlockyLibraryBase> lib);
	static void _copy_grids_from_terrain(VoxelLodTerrain *terrain, AssembledBody *body, Ref<VoxelBlockyLibraryBase> lib);

	static bool is_movable(VoxelTool *tool, Vector3i pos);
	static Vector3i _facing_from_index(uint32_t idx);
	static void _migrate_entities(
			VoxelTool *tool,
			SubGridManager *manager,
			Ref<VoxelStreamSQLite> terrain_stream,
			const String &saves_dir_abs,
			AssembledBody *body,
			String &out_error
	);
	static AssembledBody *_assemble_internal(
			VoxelLodTerrain *terrain,
			SubGridManager *manager,
			const String &saves_dir,
			Vector3i start_world_pos,
			Vector3i anchor,
			const BarrelInfo *barrel,
			const AssemblyConfig &config,
			String &out_error
	);
};

} // namespace zylann::voxel
