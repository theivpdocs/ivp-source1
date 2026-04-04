
#include <hk_base/base.h>
#include <stdlib.h>
#include "tier0/memalloc.h"

// NOTE: This has to be the last file included!
#include "tier0/memdbgon.h"
#ifdef POSIX
#include <stdlib.h>
#endif

hk_Memory::hk_Memory()
{
}

hk_Memory::~hk_Memory()
{
}



void* hk_Memory::allocate(int size, hk_MEMORY_CLASS cl)
{
	return MemAlloc_Alloc(size);
}

void hk_Memory::deallocate(void* p, int size, hk_MEMORY_CLASS cl)
{
	return g_pMemAlloc->Free(p);
}

void *hk_Memory::aligned_malloc( hk_size_t size, hk_size_t alignment)
{
	return MemAlloc_AllocAligned( size, alignment );
}

void hk_Memory::aligned_free(	 void *data )
{
	MemAlloc_FreeAligned(data);
}

hk_Memory *hk_Memory::get_instance()
{
	static hk_Memory s_memory_instance;
	return &s_memory_instance;
}

















