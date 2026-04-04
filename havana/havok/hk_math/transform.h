#ifndef HK_TRANSFORM_H
#define HK_TRANSFORM_H

#ifndef HK_MATH_VECMATH_H
#error Include <hk_math/vecmath.h> Do not include this file directly.
#endif // HK_MATH_VECMATH_H

#ifdef _PS3 
#include <vectormath/cpp/vectormath_aos.h>
#endif

//: An orthonormal rotation with translation.
// Note: some methods depend on the rotation component being orthonormal.
// If the user changes the values directly (ie either through set_cols
// or set_elem) some of these methods will silently fail or produce
// bad results.
class hk_Transform : public hk_Rotation
{
	public:

		HK_DECLARE_NONVIRTUAL_CLASS_ALLOCATOR(HK_MEMORY_CLASS_CONSTRAINT, hk_Transform)

		inline hk_Transform();
			//: Empty default constructor.

		hk_Transform(const hk_Quaternion &q, const hk_Vector3 &translation);

		void set_transform(const hk_Quaternion &q, const hk_Vector3 &translation);
			//: XXX
 
		inline void set_qtransform( const hk_QTransform& q );
		inline void set_rotation( const hk_Quaternion& q );

		void set_identity_transform();
			//: XXX

		inline hk_Vector3& get_translation();
		inline const fltx4 get_translation_sse()const;
		inline const hk_Vector3& get_translation() const;
			//: XXX

		inline void set_translation(const hk_Vector3& t0);
			//: XXX

		//hk_Transform_Utility& utility(){ return (hk_Transform_Utility&)(*this); }

		void set_cols4( const hk_Vector3& c0,
					   const hk_Vector3& c1,
					   const hk_Vector3& c2,
					   const hk_Vector3& c3);
			//:
		inline void _set_interpolate( hk_QTransform &a, hk_QTransform &b , hk_real t);
		void set_interpolate( hk_QTransform &a, hk_QTransform &b , hk_real t);

		void get_4x4_column_major(hk_real* p) const;
			//: write a 4x4 column major matrix into p
		

	protected:

		hk_Vector3 m_translation;
};



struct ALIGN16 hk_Rotation_sse_t
{
	fltx4 x,y,z;
	hk_Rotation_sse_t(){}
	hk_Rotation_sse_t(const hk_Rotation_sse_t &that)
	{
		x = that.x;
		y = that.y;
		z = that.z;
	}
	void LoadAligned(const void *pSource)
	{
		const fltx4 *rows = (const fltx4 *)pSource;
		x = rows[0];
		y = rows[1];
		z = rows[2];
	}

	FORCEINLINE void LoadZeros()
	{
		x = y = z = Four_Zeros;
	}

	void AddDiagonal(const fltx4 &diag)
	{
		x = SetXSIMD(x, AddSIMD(x,diag));
		y = SetYSIMD(y, AddSIMD(y,diag));
		z = SetZSIMD(z, AddSIMD(z,diag));
	}

	inline void AddMul(const hk_Rotation_sse_t &left, const hk_Rotation_sse_t &right);

	void operator += (const hk_Rotation_sse_t &right)
	{
		x = AddSIMD(x, right.x);
		y = AddSIMD(y, right.y);
		z = AddSIMD(z, right.z);
	}

	void operator = (const hk_Rotation_sse_t &that)
	{
		x = that.x;
		y = that.y;
		z = that.z;
	}
} ALIGN16_POST;

inline const hk_Rotation_sse_t Neg(const hk_Rotation_sse_t &mx)
{
	hk_Rotation_sse_t result;
	result.x = NegSIMD(mx.x);
	result.y = NegSIMD(mx.y);
	result.z = NegSIMD(mx.z);
	return result;
}


#ifdef _X360
FORCEINLINE fltx4 SwizzleYZXX( const fltx4 & a )
{
	return __vpermwi(a, VPERMWI_CONST(1, 2, 0, 0) );
}
FORCEINLINE fltx4 SwizzleZXYY( const fltx4 & a )
{
	return __vpermwi(a, VPERMWI_CONST(2, 0, 1, 1) );
}
#elif defined( _PS3 )
FORCEINLINE fltx4 SwizzleYZXX( const fltx4 & a )
{
	return vec_perm(a,a, (vec_uchar16)(vec_uint4){ _VECTORMATH_PERM_Y, _VECTORMATH_PERM_Z, _VECTORMATH_PERM_X, _VECTORMATH_PERM_X } );
}
FORCEINLINE fltx4 SwizzleZXYY( const fltx4 & a )
{
	return vec_perm(a,a, (vec_uchar16)(vec_uint4){ _VECTORMATH_PERM_Z, _VECTORMATH_PERM_X, _VECTORMATH_PERM_Y, _VECTORMATH_PERM_Y } );
}

#else
FORCEINLINE fltx4 SwizzleYZXX( const fltx4 & a )
{
	return _mm_shuffle_ps( a, a, MM_SHUFFLE_REV( 1, 2, 0, 0 ) );
}
FORCEINLINE fltx4 SwizzleZXYY( const fltx4 & a )
{
	return _mm_shuffle_ps( a, a, MM_SHUFFLE_REV(2, 0, 1, 1) );
}
#endif


inline const hk_Rotation_sse_t InvertSym3x3(const hk_Rotation_sse_t& mx)
{
	fltx4 x_yzx = SwizzleYZXX(mx.x);
	fltx4 x_zxy = SwizzleZXYY(mx.x);
	fltx4 y_yzx = SwizzleYZXX(mx.y);
	fltx4 y_zxy = SwizzleZXYY(mx.y);
	fltx4 z_zxy = SwizzleZXYY(mx.z);
	fltx4 z_yzx = SwizzleYZXX(mx.z);

	fltx4 adj_x = MsubSIMD(y_zxy,z_yzx, MulSIMD(z_zxy,y_yzx));
	fltx4 adj_y = MsubSIMD(x_yzx,z_zxy, MulSIMD(x_zxy,z_yzx));
	fltx4 adj_z = MsubSIMD(x_zxy,y_yzx, MulSIMD(x_yzx,y_zxy));

	fltx4 scDeterminant = Dot3SIMD(mx.z, adj_z);
	fltx4 invDeterminant = ReciprocalSIMD(scDeterminant);

	hk_Rotation_sse_t result;
	result.x = MulSIMD(adj_x, invDeterminant);
	result.y = MulSIMD(adj_y, invDeterminant);
	result.z = MulSIMD(adj_z, invDeterminant);
	
	return result;
};


FORCEINLINE const hk_Rotation_sse_t GetTransposed(const hk_Rotation_sse_t &rot)
{
	hk_Rotation_sse_t result;
#ifdef _X360
	fltx4 r0 = __vmrghw(rot.x, rot.z);
	fltx4 r1 = __vmrghw(rot.y, Four_Zeros);
	fltx4 r2 = __vmrglw(rot.x, rot.z);
	fltx4 r3 = __vmrglw(rot.y, Four_Zeros);

	result.x = __vmrghw(r0, r1);
	result.y = __vmrglw(r0, r1);
	result.z = __vmrghw(r2, r3);
#elif defined( _PS3 )
	fltx4 r0 = vec_mergeh(rot.x, rot.z);
	fltx4 r1 = vec_mergeh(rot.y, Four_Zeros);
	fltx4 r2 = vec_mergel(rot.x, rot.z);
	fltx4 r3 = vec_mergel(rot.y, Four_Zeros);

	result.x = vec_mergeh(r0, r1);
	result.y = vec_mergel(r0, r1);
	result.z = vec_mergeh(r2, r3);
#else
	fltx4 tmp0   = _mm_shuffle_ps(rot.x, rot.y, 0x44);          
	fltx4 tmp2   = _mm_shuffle_ps(rot.x, rot.y, 0xEE);          
	fltx4 tmp1   = _mm_shuffle_ps(rot.z, Four_Zeros, 0x44);          
	fltx4 tmp3   = _mm_shuffle_ps(rot.z, Four_Zeros, 0xEE);          

	result.x = _mm_shuffle_ps(tmp0, tmp1, 0x88);              
	result.y = _mm_shuffle_ps(tmp0, tmp1, 0xDD);              
	result.z = _mm_shuffle_ps(tmp2, tmp3, 0x88);              
#endif
	return result;
}


FORCEINLINE const hk_Rotation_sse_t GetScaled(const hk_Rotation_sse_t &rot, fltx4 diag)
{
	hk_Rotation_sse_t result;
	result.x = MulSIMD(rot.x, diag);
	result.y = MulSIMD(rot.y, diag);
	result.z = MulSIMD(rot.z, diag);
	return result;
}

struct ALIGN16 hk_Transform_sse_t: public hk_Rotation_sse_t
{
	fltx4 t; // note: translation vector won't necessarily contain 1.0  for now
	hk_Transform_sse_t(){}
	hk_Transform_sse_t(const hk_Transform_sse_t &that)
	{
		x = that.x;
		y = that.y;
		z = that.z;
		t = that.t;
	}
	void operator = (const hk_Transform_sse_t &that)
	{
		x = that.x;
		y = that.y;
		z = that.z;
		t = that.t;
	}

	FORCEINLINE void LoadFromIVP_U_Matrix(const class IVP_U_Matrix *p)
	{
		const float *pIVPUM = (const float*)p;
		HK_CHECK_ALIGNED(p);
		// transpose the first 3 rows; insert the last row untransposed; this is what it seems to be like in IVP_U_Matrix 
		fltx4 f4LastColumn = Four_Zeros; // If we need to, we can load the more correct 0,0,0,1 here, but we don't need for now
		fltx4 mx = LoadAlignedSIMD(pIVPUM + 0);
		fltx4 my = LoadAlignedSIMD(pIVPUM + 4);
		fltx4 mz = LoadAlignedSIMD(pIVPUM + 8);
#if defined( _X360 )
		fltx4 r0 = __vmrghw(mx, mz);
		fltx4 r1 = __vmrghw(my, f4LastColumn);
		fltx4 r2 = __vmrglw(mx, mz);
		fltx4 r3 = __vmrglw(my, f4LastColumn);

		x = __vmrghw(r0, r1);
		y = __vmrglw(r0, r1);
		z = __vmrghw(r2, r3);
#elif defined( _PS3 )
		fltx4 r0 = vec_mergeh(mx, mz);
		fltx4 r1 = vec_mergeh(my, f4LastColumn);
		fltx4 r2 = vec_mergel(mx, mz);
		fltx4 r3 = vec_mergel(my, f4LastColumn);

		x = vec_mergeh(r0, r1);
		y = vec_mergel(r0, r1);
		z = vec_mergeh(r2, r3);
#else
		fltx4 tmp0   = _mm_shuffle_ps(mx, my, 0x44);          
		fltx4 tmp2   = _mm_shuffle_ps(mx, my, 0xEE);          
		fltx4 tmp1   = _mm_shuffle_ps(mz, f4LastColumn, 0x44);          
		fltx4 tmp3   = _mm_shuffle_ps(mz, f4LastColumn, 0xEE);          
		                                                    
		x = _mm_shuffle_ps(tmp0, tmp1, 0x88);              
		y = _mm_shuffle_ps(tmp0, tmp1, 0xDD);              
		z = _mm_shuffle_ps(tmp2, tmp3, 0x88);              
#endif
		this->t = LoadAlignedSIMD(pIVPUM + 12);
	}
} ALIGN16_POST;



FORCEINLINE const fltx4 TransformVector(const fltx4 vec, const hk_Rotation_sse_t & xform)
{
	return
		MaddSIMD (SplatXSIMD (vec), xform.x,
			MaddSIMD (SplatYSIMD (vec), xform.y,
				MulSIMD (SplatZSIMD (vec), xform.z)
			)
		);
}

FORCEINLINE const hk_Rotation_sse_t TransformMatrix(const hk_Rotation_sse_t & left, const hk_Rotation_sse_t & right)
{
	hk_Rotation_sse_t result;
	result.x = TransformVector(left.x, right);
	result.y = TransformVector(left.y, right);
	result.z = TransformVector(left.z, right);
	return result;
}


FORCEINLINE const fltx4 TransformVectorAdd(const fltx4 vec, const hk_Rotation_sse_t & xform, const fltx4 pt)
{
	return
		MaddSIMD (SplatXSIMD (vec), xform.x,
			MaddSIMD (SplatYSIMD (vec), xform.y,
				MaddSIMD (SplatZSIMD (vec), xform.z, pt)
			)
		);
}


FORCEINLINE const fltx4 TransformPoint(const fltx4 pt, const hk_Transform_sse_t & xform)
{
	return
		MaddSIMD (SplatXSIMD (pt), xform.x,
			MaddSIMD (SplatYSIMD (pt), xform.y,
				MaddSIMD (SplatZSIMD (pt), xform.z, xform.t)
			)
		);
}


FORCEINLINE void hk_Rotation_sse_t::AddMul(const hk_Rotation_sse_t &left, const hk_Rotation_sse_t &right)
{
	x = TransformVectorAdd(left.x, right, x);
	y = TransformVectorAdd(left.y, right, y);
	z = TransformVectorAdd(left.z, right, z);
}


// example of the utility class for hk_Transform:
//class hk_Transform_Utility : public hk_Transform
//{
//	public:
//		void calc_eigen_vectors();
//};

#endif // HK_TRANSFORM_H
