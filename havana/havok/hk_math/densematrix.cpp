#include <hk_math/vecmath.h>
#include <hk_math/densematrix.h>
#include <hk_math/vector_fpu/vector_fpu.h>
#include "mathlib/ssemath.h"

/*
// JAY: This is tested but unused.  A 5D version of this is inlined in hinge_constraint.cpp
void hk_Dense_Matrix::mult_vector_2( const hk_real *x_vector, hk_real *result_vector ) const 
{
	fltx4 scale0 = LoadAlignedSIMD( x_vector );
	fltx4 scale1 = LoadAlignedSIMD( x_vector+4 );
	fltx4 result0 = Four_Zeros;
	fltx4 result1 = Four_Zeros;
	hk_real * RESTRICT start_column = m_elt;
	{
		fltx4 scaleX = SplatXSIMD(scale0);
		result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleX, result0 );
		result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleX, result1 );

		start_column += m_lda;
		fltx4 scaleY = SplatYSIMD(scale0);
		result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleY, result0 );
		result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleY, result1 );

		start_column += m_lda;
		fltx4 scaleZ = SplatZSIMD(scale0);
		result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleZ, result0 );
		result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleZ, result1 );

		start_column += m_lda;
		fltx4 scaleW = SplatWSIMD(scale0);
		result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleW, result0 );
		result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleW, result1 );
	}
	{
		start_column += m_lda;
		fltx4 scaleX = SplatXSIMD(scale1);
		result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleX, result0 );
		result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleX, result1 );

		if ( m_rows > 5 )
		{
			start_column += m_lda;
			fltx4 scaleY = SplatYSIMD(scale1);
			result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleY, result0 );
			result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleY, result1 );

			if ( m_rows > 6 )
			{
				start_column += m_lda;
				fltx4 scaleZ = SplatZSIMD(scale1);
				result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleZ, result0 );
				result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleZ, result1 );
				
				if ( m_rows > 7 )
				{
					start_column += m_lda;
					fltx4 scaleW = SplatWSIMD(scale1);
					result0 = MaddSIMD( LoadAlignedSIMD( start_column ), scaleW, result0 );
					result1 = MaddSIMD( LoadAlignedSIMD( start_column + 4 ), scaleW, result1 );
				}
			}
		}
	}

	StoreAlignedSIMD( result_vector, result0 );
	StoreAlignedSIMD( result_vector + 4, result1 );
}
*/

void hk_Dense_Matrix::mult_vector( hk_real *x_vector, hk_real *result_vector ) const
{
    for( int i = 0; i < m_rows; i++ )
	{
		result_vector[i]=0.0f;
    }

    hk_real *start_column = m_elt;
	for( int i = 0; i < m_rows; i++ )
	{
		hk_VecFPU::fpu_add_multiple_row(result_vector,start_column,x_vector[i],getNumCols(),HK_TRUE);
		start_column += m_lda;
    }
}


hk_Dynamic_Dense_Matrix::hk_Dynamic_Dense_Matrix(int r, int c)
	: hk_Dense_Matrix( hk_allocate(hk_real, HK_NEXT_MULTIPLE_OF(4,c)*r, HK_MEMORY_CLASS_DENSE_VECTOR),
						r,
						c,
						HK_NEXT_MULTIPLE_OF(4,c) )
{
}

hk_Dynamic_Dense_Matrix::~hk_Dynamic_Dense_Matrix()
{
	hk_deallocate(hk_real, m_elt, HK_NEXT_MULTIPLE_OF(4,m_cols)*m_rows, HK_MEMORY_CLASS_DENSE_VECTOR);
}
