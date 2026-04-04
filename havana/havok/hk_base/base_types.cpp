#include <hk_base/base.h>


void hk_assert(bool test, const char* cond, int line, const char* file)
{
	if (test==false)
	{
		hk_Console::get_instance()->printf("%s:%i: assertion failed : '%s'\n", file, line, cond);
		DebuggerBreakIfDebugging();
	}
}

void hk_check(bool test, const char* cond, int line, const char* file)
{
	if (test==false)
	{
		hk_Console::get_instance()->printf("%s(%i): check failed : '%s'\n", file, line, cond);
		DebuggerBreakIfDebugging();
	}
}

