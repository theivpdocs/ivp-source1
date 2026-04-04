#if defined (WIN32) || defined (_PS3)
#include <float.h>
#endif

#if defined(IVP_NO_DOUBLE) && !defined(SUN)
#include <math.h>

#if (defined(WIN32) && !defined(_X360)) || defined(PSXII) || defined(LINUX)
    union p_float_ieee {
		IVP_FLOAT val;
	    struct {
		    unsigned int valh:23;
			unsigned int exp:8;
			unsigned int signum:1;
	    } ln;    
	};
#else
    union p_float_ieee {	    
		IVP_FLOAT val;
	    struct {
			unsigned int signum:1;
			unsigned int exp:8; 
			unsigned int valh:23;   
	    } ln;    
	};
#endif

#define IVP_EXP_FOR_ONE 0x7f
inline int PFM_LD(float a){ return ((p_float_ieee *)&(a))->ln.exp - IVP_EXP_FOR_ONE; };

#else
#if ( defined(POSIX) || defined(WIN32) ) && !defined( _X360 )

union p_double_ieee {
	IVP_DOUBLE val;
	struct {
		int val;
		unsigned int valh:20;
		unsigned int exp:11;
		unsigned int signum:1;
	} ln;
	struct {
		int l;
		int h;
	} ln2;
};

#define IVP_EXP_FOR_ONE 0x3ff
inline int PFM_LD(double a){ return ((p_double_ieee *)&(a))->ln.exp - IVP_EXP_FOR_ONE; };
#endif

#if defined(SUN) || defined(SUN4) || defined(__POWERPC__) || defined(GEKKO) || defined( _X360 ) 

#if defined( _X360 )
// revert to ppc convention to match ieee layout
#pragma bitfield_order( push, msb_to_lsb )
#endif

union p_double_ieee {
	double val;
	struct {
		unsigned int signum:1;
		unsigned int exp:11;
		unsigned int valh:20;
		int val;
	} ln;
	struct {
		int h;
		int l;
	} ln2;
};

#if defined( _X360 )
#pragma bitfield_order( pop )
#endif

#define P_EXP_FOR_ONE 0x3ff
inline int PFM_LD(double a){ return ((p_double_ieee *)&(a))->ln.exp - P_EXP_FOR_ONE; };

#endif
#endif


class IVP_Fast_Math {
public:

#if defined(PSXII)
	/// Calculates the dot product of the calling vector with v.
	/// \param v   
	inline    static IVP_DOUBLE isqrt_internal(IVP_DOUBLE x, int /*resolution_steps*/)
	{
		float u = 1.0f;
		__asm__ __volatile__ (" \
		.set noreorder \
			rsqrt.s	%0, %1, %0 \
		.set reorder \
		" : "+f" (x) : "f" (u)); \
		return x;
	}


	/// Calculates the dot product of the calling vector with v.
	/// \param v   
	inline    static IVP_DOUBLE sqrt(IVP_DOUBLE x)
	{
		__asm__ __volatile__ (" \
		.set noreorder \
			sqrt.s	%0, %0 \
		.set reorder \
		" : "+f" (x) :); \
		return x;
	}

#elif defined(_X360) || defined ( _PS3 )

	static inline IVP_DOUBLE isqrt_estimate(IVP_DOUBLE square)
	{
		return __frsqrte(square);
	}

	static inline IVP_DOUBLE isqrt_newton(IVP_DOUBLE square)
	{
		// Refinement (Newton-Raphson) for 1.0 / sqrt(x)
		//     y0 = reciprocal_sqrt_estimate(x)
		//     y1 = y0 + 0.5 * y0 * (1.0 - x * y0 * y0) 
		//        = y0 + y0 * (0.5 - 0.5 * x * y0 * y0)
		double y0 = __frsqrte(square);
		const double onehalf = 0.5f;
		return y0 + y0 * (onehalf - onehalf * square * y0 * y0);
	}

	static inline IVP_DOUBLE isqrt_full(IVP_DOUBLE square)
	{
		return 1.0f/__fsqrt(square);
	}

	static inline IVP_DOUBLE sqrt(IVP_DOUBLE x)
	{
		return __fsqrt(x);
	}
#elif defined(IVP_NO_DOUBLE)

  static inline IVP_DOUBLE isqrt_internal(IVP_DOUBLE square, int /*resolution_steps*/)
  {
    return 1.0f/IVP_Inline_Math::ivp_sqrtf(square);
  }

  static inline IVP_DOUBLE sqrt(IVP_DOUBLE x)
  {
    return IVP_Inline_Math::ivp_sqrtf(x);
  }

#else
  // fast 1/sqrt(x),
  // resolution for resolution_steps
  // 0 -> 1e-3
  // 1 -> 1e-7
  // 2 -> 1e-14
  // 3 -> 1e-16
    static double isqrt_internal(double square, int resolution_steps)
	{
		p_double_ieee *ie = (p_double_ieee *)&square;
		IVP_ASSERT(IVP_Inline_Math::fabsd(square) > 0.0f);
		p_double_ieee h; h.val = 1.0f;
		h.ln2.h = ((0x07ff00000 - ie->ln2.h) >>1 ) + 0x1ff00000;
		IVP_DOUBLE squareh = square * 0.5f;
		IVP_DOUBLE inv_sqrt = h.val;
		
		inv_sqrt += inv_sqrt * (0.5f - inv_sqrt * inv_sqrt * squareh);
		inv_sqrt += inv_sqrt * (0.5f - inv_sqrt * inv_sqrt * squareh);
		if (resolution_steps > 0)	inv_sqrt += inv_sqrt * (0.5f - ( inv_sqrt * inv_sqrt * squareh ));
		if (resolution_steps > 1)	inv_sqrt += inv_sqrt * (0.5f - ( inv_sqrt * inv_sqrt * squareh ));
		if (resolution_steps > 2)	inv_sqrt += inv_sqrt * (0.5f - ( inv_sqrt * inv_sqrt * squareh ));

		IVP_ASSERT( IVP_Inline_Math::fabsd( 1.0f - inv_sqrt * inv_sqrt * square) < 0.001f );
		return inv_sqrt;
    }
    static IVP_DOUBLE sqrt(IVP_DOUBLE x) 
	{
		return ::sqrt(x);
    }
#endif

#if defined(_X360) || defined ( _PS3 )
	static inline IVP_DOUBLE isqrt_fastest(IVP_DOUBLE square)
	{
		return isqrt_estimate(square);
	}

	static inline IVP_DOUBLE isqrt_fast(IVP_DOUBLE square)
	{
		return isqrt_newton(square);
	}

	static inline IVP_DOUBLE isqrt_highprecision(IVP_DOUBLE square)
	{
		// NOTE: if this causes bugs, move it back to isqrt_full
		return isqrt_newton(square);
	}
#else
	static inline IVP_DOUBLE isqrt_fastest(IVP_DOUBLE square)
	{
		return isqrt_internal(square,1);
	}

	static inline IVP_DOUBLE isqrt_fast(IVP_DOUBLE square)
	{
		return isqrt_internal(square,2);
	}

	static inline IVP_DOUBLE isqrt_highprecision(IVP_DOUBLE square)
	{
		return isqrt_internal(square,3);
	}
#endif
};
