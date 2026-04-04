#ifndef HK_MATH_MATH_H
#define HK_MATH_MATH_H

#include <hk_base/base.h>
#include <hk_math/types.h>

#if defined( _PS3 )
#include <..\..\ppu\include\math.h>
#include <vectormath\cpp\vectormath_aos.h>
#else
#include <math.h>
#endif

#	define HK_PI        3.14159265358979323846f	/* pi */
#	define HK_PI_2      1.57079632679489661923f	/* pi/2 */

// The Xbox 360 pulls in platform.h, which defines 'min' and 'max'
#ifdef max
#undef max
#endif
#ifdef min
#undef min
#endif
#ifdef clamp
#undef clamp
#endif

#define HK_REAL_MAX 1e16f
#define HK_REAL_EPS 1e-16f		/* the minumum resolution of real */
#define HK_REAL_RES 1e-7f		/* resolution of hk_real of  relative to 1.0f */

class hk_Math
{
	public:
		static inline hk_double fabsd( hk_double );

		static inline hk_real sqrt( hk_real );
		static inline hk_real sqrt_inv( hk_real );
		static inline hk_real fast_sqrt( hk_real );
		static inline hk_real fast_sqrt_inv( hk_real );

		static inline hk_real fabs( hk_real );
		static inline hk_real tan( hk_real );
		static inline hk_real sin( hk_real );
		static inline hk_real cos( hk_real );
		static inline hk_real atan2( hk_real sinus, hk_real cosinus);
		static inline hk_real fast_approx_atan2( hk_real sinus, hk_real cosinus); // 0.01 error
		static inline hk_real fast_approx_atan2_normized( hk_real sinus, hk_real cosinus); // 0.01 error // input has to be normized
		
		static inline hk_real asin( hk_real );
		static inline hk_real acos( hk_real );
		static inline hk_real max( hk_real, hk_real );
		static inline hk_real min( hk_real, hk_real );

		static inline hk_real floor( hk_real );
		static inline hk_real ceil( hk_real );
		static inline hk_real clamp( hk_real v, hk_real min, hk_real max );
		static inline hk_real pow( hk_real, hk_real );
		static inline hk_real exp( hk_real );

		static void srand01( unsigned seedVal );
		static inline hk_real _rand01();
		static	      hk_real rand01();
		static inline int int_log2( hk_real ); // integer part of log2
		static unsigned int hk_random_seed;
};

#include <hk_math/math.inl>

#include "mathlib/ssemath.h"

extern const fltx4 g_scalar4_hk_epsilon;

inline fltx4 CrossSIMD( fltx4 a , fltx4 b )
{
#if defined( _PS3 )
	return _vmathVfCross( a, b );
#else

		// swizzles: the last component should be set to something that's not W (because W may be garbage)
	#ifdef _X360
		fltx4 a_yzx = __vpermwi( a, 0x60 );  
		fltx4 b_zxy = __vpermwi( b, 0x84 );
		fltx4 a_zxy = __vpermwi( a, 0x84 );
		fltx4 b_yzx = __vpermwi( b, 0x60 );
	#else
		fltx4 a_yzx = _mm_shuffle_ps( a, a, MM_SHUFFLE_REV(1,2,0,0) );  
		fltx4 b_zxy = _mm_shuffle_ps( b, b, MM_SHUFFLE_REV(2,0,1,0) );
		fltx4 a_zxy = _mm_shuffle_ps( a, a, MM_SHUFFLE_REV(2,0,1,0) );
		fltx4 b_yzx = _mm_shuffle_ps( b, b, MM_SHUFFLE_REV(1,2,0,0) );
	#endif
		// multiply (issue 2)
		fltx4 result = MsubSIMD(a_zxy, b_yzx, MulSIMD( a_yzx, b_zxy )); // w = a.x*b.x - a.x*b.x, should be 0 or close thereto
	#ifdef _DEBUG
		fltx4 testA = Dot3SIMD(result,a), testB = Dot3SIMD(result,b);
		(void)testA;(void)testB;
	#endif
		return result;
#endif
}

inline const fltx4 VectorMultiply(const fltx4 &vec, const float*xform)
{
	Assert(0 == (0xF & uintp(xform)));
	return 
		MaddSIMD(SplatXSIMD(vec),LoadAlignedSIMD(xform+0),
			MaddSIMD(SplatYSIMD(vec),LoadAlignedSIMD(xform+4),
				MulSIMD(SplatZSIMD(vec),LoadAlignedSIMD(xform+8))
			)
		);
}

inline const fltx4 VectorMultiplyAdd(const fltx4 &vec, const float*xform, const fltx4 add)
{
	Assert(0 == (0xF & uintp(xform)));
	return 
		MaddSIMD(SplatXSIMD(vec),LoadAlignedSIMD(xform+0),
			MaddSIMD(SplatYSIMD(vec),LoadAlignedSIMD(xform+4),
				MaddSIMD(SplatZSIMD(vec),LoadAlignedSIMD(xform+8), add)
			)
		);
}

#endif /* HK_MATH_MATH_H */
