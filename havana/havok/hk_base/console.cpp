
#include <hk_base/base.h>
#include "tier0/dbg.h"

DEFINE_LOGGING_CHANNEL_NO_TAGS( LOG_HavokConsole, "HavokConsole" );

hk_Console *hk_Console::m_console = HK_NULL;
hk_Console hk_Console::m_default_console_buffer;

hk_Console *hk_Console::get_instance()
{
	if ( !m_console )
	{
		m_console = &m_default_console_buffer;
	}
	return m_console;
}

void hk_Console::printf( const char *pMessageFormat, ...)
{
	if ( LoggingSystem_IsChannelEnabled( LOG_HavokConsole, LS_MESSAGE ) )
	{
		char formattedMessage[MAX_LOGGING_MESSAGE_LENGTH];

		va_list args;
		va_start( args, pMessageFormat );
		Tier0Internal_vsnprintf( formattedMessage, MAX_LOGGING_MESSAGE_LENGTH, pMessageFormat, args );
		va_end( args );

		LoggingSystem_LogDirect( LOG_HavokConsole, LS_MESSAGE, UNSPECIFIED_LOGGING_COLOR, formattedMessage );
	}
}

void hk_Console::exit( int code )
{
	::exit(code);
}

