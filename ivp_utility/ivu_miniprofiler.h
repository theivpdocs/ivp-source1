#ifndef IVU_MINIPROFILER_HDR
#define IVU_MINIPROFILER_HDR
#include <tier0/miniprofiler.h>

#define ENABLE_PHYS_PROFILE 0

#if ENABLE_HARDWARE_PROFILER && ENABLE_PHYS_PROFILE
DLL_IMPORT CLinkedMiniProfiler *g_pPhysicsMiniProfilers;
#define PHYS_PROFILE(ID)   static CLinkedMiniProfiler s_miniprofiler_##ID(#ID, &g_pPhysicsMiniProfilers);		\
	CMiniProfilerGuard mpguard_##ID(&s_miniprofiler_##ID);
#else
#define PHYS_PROFILE(ID)
#endif

#endif