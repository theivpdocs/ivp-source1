#ifdef HK_PS2
#	include <hk_math/math_ps2.inl>
#else	//HK_PS2

#ifdef _PS3
#include <ppu_intrinsics.h>
#endif

#if COMPILER_SNC
#define __fsqrt __fsqrts
#endif


#if defined( _WIN32 ) || defined( _PS3 )
inline hk_double hk_Math::fabsd( hk_double r ) { return hk_double(::fabs(r)); }

#if defined(_X360)  || defined (_PS3)
inline double isqrt_estimate(double square)
{
	return __frsqrte(square);
}

inline double isqrt_newton(double square)
{
	// Refinement (Newton-Raphson) for 1.0 / sqrt(x)
	//     y0 = reciprocal_sqrt_estimate(x)
	//     y1 = y0 + 0.5 * y0 * (1.0 - x * y0 * y0) 
	//        = y0 + y0 * (0.5 - 0.5 * x * y0 * y0)
	double y0 = __frsqrte(square);
	const double onehalf = 0.5f;
	return y0 + y0 * (onehalf - onehalf * square * y0 * y0);
}

inline double isqrt_full(double square)
{
	return 1.0f/__fsqrt(square);
}

inline hk_real hk_Math::sqrt( hk_real r) { return __fsqrt(r); }
inline hk_real hk_Math::sqrt_inv( hk_real r) { return isqrt_newton(r); }

inline hk_real hk_Math::fast_sqrt( hk_real r) { return __fsqrt(r); }
inline hk_real hk_Math::fast_sqrt_inv( hk_real r) { return isqrt_estimate(r); }

#else
inline hk_real hk_Math::sqrt( hk_real r) { return hk_real(::sqrt(r)); }
inline hk_real hk_Math::sqrt_inv( hk_real r) { return 1.0f / hk_real(::sqrt(r)); }

inline hk_real hk_Math::fast_sqrt( hk_real r) { return hk_real(::sqrt(r)); }
inline hk_real hk_Math::fast_sqrt_inv( hk_real r) { return 1.0f / hk_real(::sqrt(r)); }
#endif

inline hk_real hk_Math::fabs( hk_real r) { return hk_real(::fabs(r)); }
inline hk_real hk_Math::tan( hk_real r) { return hk_real(::tan(r)); }
inline hk_real hk_Math::sin( hk_real r) { return hk_real(::sin(r)); }
inline hk_real hk_Math::cos( hk_real r) { return hk_real(::cos(r)); }
inline hk_real hk_Math::atan2( hk_real a, hk_real b)  { return hk_real(::atan2(a,b)); }
inline hk_real hk_Math::asin( hk_real r) { return hk_real(::asin(r)); }
inline hk_real hk_Math::acos( hk_real r) { return hk_real(::acos(r)); }
inline hk_real hk_Math::max( hk_real a, hk_real b) { return a>b ? a : b; }
inline hk_real hk_Math::min( hk_real a, hk_real b) { return a<b ? a : b; }

inline hk_real hk_Math::exp( hk_real e) { return hk_real(::exp(e)); }

inline hk_real hk_Math::floor( hk_real r ) { return hk_real(::floor(r)); }
inline hk_real hk_Math::ceil( hk_real r) { return hk_real(::ceil(r)); }
inline hk_real hk_Math::pow( hk_real r, hk_real p) { return hk_real(::pow(r,p)); }

#elif POSIX
inline hk_double hk_Math::fabsd( hk_double r ) { return hk_double(__builtin_fabs((long double)r)); }

inline hk_real hk_Math::sqrt( hk_real r) { return hk_real(__builtin_sqrtf(r)); }
inline hk_real hk_Math::sqrt_inv( hk_real r) { return 1.0f / hk_real(__builtin_sqrtf(r)); }

inline hk_real hk_Math::fast_sqrt( hk_real r) { return hk_real(__builtin_sqrtf(r)); }
inline hk_real hk_Math::fast_sqrt_inv( hk_real r) { return 1.0f / hk_real(__builtin_sqrtf(r)); }

inline hk_real hk_Math::fabs( hk_real r) { return hk_real(__builtin_fabs((float)r)); }
inline hk_real hk_Math::tan( hk_real r) { return hk_real(__builtin_tan(r)); }
inline hk_real hk_Math::sin( hk_real r) { return hk_real(__builtin_sin(r)); }
inline hk_real hk_Math::cos( hk_real r) { return hk_real(__builtin_cos(r)); }
inline hk_real hk_Math::atan2( hk_real a, hk_real b)  { return hk_real(__builtin_atan2(a,b)); }
inline hk_real hk_Math::asin( hk_real r) { return hk_real(__builtin_asin(r)); }
inline hk_real hk_Math::acos( hk_real r) { return hk_real(__builtin_acos(r)); }
inline hk_real hk_Math::max( hk_real a, hk_real b) { return a>b ? a : b; }
inline hk_real hk_Math::min( hk_real a, hk_real b) { return a<b ? a : b; }

inline hk_real hk_Math::exp( hk_real e) { return hk_real(__builtin_exp(e)); }

inline hk_real hk_Math::floor( hk_real r ) { return hk_real(__builtin_floor(r)); }
inline hk_real hk_Math::ceil( hk_real r) { return hk_real(__builtin_ceil(r)); }
inline hk_real hk_Math::pow( hk_real r, hk_real p) { return hk_real(__builtin_pow(r,p)); }
#endif

inline hk_real hk_Math::clamp( hk_real r, hk_real mn, hk_real mx)
{
	HK_ASSERT(mn<=mx);
	return ((r<mn)
				? mn
				: ((r>mx) ? mx : r));
}

inline int hk_Math::int_log2( hk_real ) { return 0; }


inline hk_real hk_Math::_rand01()
{
	// BSD rand function
	const unsigned a = 1103515245;
	const unsigned c = 12345;
	const unsigned m = unsigned(-1) >> 1;
	hk_random_seed = (a * hk_random_seed + c ) & m;
	return hk_real(hk_random_seed) / m;
}

inline hk_real hk_Math::fast_approx_atan2_normized( hk_real y, hk_real x)
{
	//const hk_real delta_at_pi_4 = HK_PI * 0.25f - hk_Math::sin(HK_PI * 0.25f);
	//const hk_real f = delta_at_pi_4 / hk_Math::sin(HK_PI * 0.25f) / hk_Math::sin(HK_PI * 0.25f)/ hk_Math::sin(HK_PI * 0.25f);
	const hk_real f = 0.2214414775f;
	hk_real r;
	if ( x > y ){
		if ( x > - y){
			r = y;
			r += y * y * y * f;
		}else{
			r = x - HK_PI_2;
			r += x * x * x * f;
		}
	}else{
		if ( x > - y){
			r = HK_PI_2 - x;
			r -= x * x * x * f;
		}else{
			if ( y > 0 ){
				r = HK_PI - y;
			}else{
				r = -y - HK_PI;
			}
			r -= y * y * y * f;
		}
	}
	return r;
}

inline hk_real hk_Math::fast_approx_atan2( hk_real y, hk_real x)
{
	//const hk_real delta_at_pi_4 = HK_PI * 0.25f - hk_Math::sin(HK_PI * 0.25f);
	//const hk_real f = delta_at_pi_4 / hk_Math::sin(HK_PI * 0.25f) / hk_Math::sin(HK_PI * 0.25f)/ hk_Math::sin(HK_PI * 0.25f);
	const hk_real f = 0.2214414775f;
	hk_real r;
	hk_real q = hk_Math::sqrt_inv( x * x + y * y );
	if ( x > y ){
		if ( x > - y){
			y *= q;
			r = y;
			r += y * y * y * f;
		}else{
			x *= q;
			r = x - HK_PI_2;
			r += x * x * x * f;
		}
	}else{
		if ( x > - y){
			x *= q;
			r = HK_PI_2 - x;
			r -= x * x * x * f;
		}else{
			y *= q;
			if ( y > 0 ){
				r = HK_PI - y;
			}else{
				r = -y - HK_PI;
			}
			r -= y * y * y * f;
		}
	}
	return r;
}


#endif// HK_PS2

