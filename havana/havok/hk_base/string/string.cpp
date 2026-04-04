#include <hk_base/base.h>
#include <hk_base/string/string.h>
//#include <string.h>

int hk_String::strcmp( const char* a, const char* b )
{
	return ::strcmp(a,b);
}

#if 0
void hk_String::strcpy( char* a, const char* b )
{
	::strcpy(a,b);
}
#endif

void hk_String::memcpy( void* a, const void* b, int size )
{
	::memcpy(a,b,size);
}

