#include <hk_physics/physics.h>
#include <hk_physics/simunit/psi_info.h>
#include <hk_physics/core/vm_query_builder/vm_query_builder.h>
#include "constraint_limit_util.h"

/*
const fltx4 s_scMinDirLen = { 0.1f, 0.1f, 0.1f, 0.1f };
const fltx4 s_scIgnorableDirLen = { 1e-14f, 1e-14f, 1e-14f, 1e-14f };
const uint32 ALIGN16 s_limit_mask[2][4] = {
	{0,0,0,0},
	{0xFFFFFFFF,0xFFFFFFFF,0xFFFFFFFF,0xFFFFFFFF}
};

const static fltx4 s_pi = {HK_PI,HK_PI,HK_PI,HK_PI};
const static fltx4 s_2_pi = {2.0f*HK_PI,2.0f*HK_PI,2.0f*HK_PI,2.0f*HK_PI};
const fltx4 s_friction_tau_factor = {0.8f,0.8f,0.8f,0.8f};
const fltx4 s_scalar_min_cross_length = {0.1f, 0.1f, 0.1f, 0.1f};
*/


DLL_IMPORT CLinkedMiniProfiler *g_pPhysicsMiniProfilers;
//CLinkedMiniProfiler g_mp_do_angular_limit("do_angular_limit",&g_pPhysicsMiniProfilers);
//CLinkedMiniProfiler g_mp_init_APL("init_APL",&g_pPhysicsMiniProfilers);
//CLinkedMiniProfiler g_mp_do_angular_plane_limits("do_angular_plane_limits",&g_pPhysicsMiniProfilers);
//CLinkedMiniProfiler g_mp_do_angular_plane_limit1("do_angular_plane_limit1",&g_pPhysicsMiniProfilers);




