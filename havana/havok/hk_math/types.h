#ifndef HK_MATH_TYPES_H
#define HK_MATH_TYPES_H

#ifdef WIN32
#pragma warning( disable: 4311 )		// pointer truncation
#pragma warning( disable: 4312 )		// type cast converting to pointer of greater size
#pragma warning( disable: 4127 )		// conditional expression is constant
#endif

typedef float hk_incrlu_real;

#if defined(HK_PIII_SSE)
#	include <xmmintrin.h>
#endif

#endif /* HK_MATH_TYPES_H */

