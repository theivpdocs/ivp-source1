// TKBMS v1.0 -----------------------------------------------------
//
// PLATFORM		: ALL
// PRODUCT		: VPHYSICS
// VISIBILITY	: INTERNAL
//
// ------------------------------------------------------TKBMS v1.0

#include <hk_math/vecmath.h>
#include <hk_math/densematrix.h>
#include <hk_math/densematrix_util.h>
#include <hk_math/dense_vector.h>
#include <hk_math/matrix/matrix_inverter.h>
#include "tier0/miniprofiler.h"
#include "tier1/convar.h"
/*
 * MULT
 */
void hk_Dense_Matrix_Util::mult( const hk_Dense_Matrix& m, const hk_Dense_Vector& in, hk_Dense_Vector& out )
{
	const int rows = m.get_num_rows();
	const int cols = m.get_num_cols();

	HK_ASSERT( cols == in.get_size() );
	HK_ASSERT( in.get_size() == out.get_size() );

	out.set_zero();

	for(int c=0; c<cols; ++c)
	{
		for(int r=0; r<rows; ++r)
		{
			out(r) += m(r,c) * in(c);
		}
	}
}

/*
 * MULT
 */
void hk_Dense_Matrix_Util::mult( const hk_Dense_Matrix& m, const hk_real * in, hk_real * out )
{
	const int rows = m.get_num_rows();
	const int cols = m.get_num_cols();


	for(int r=0; r<rows; ++r)
	{
		hk_real sum = 0.0f;
		int c = 0;
		do {
			sum += m(r,c) * in[c];
		}while ( ++c < cols );
		out[r] = sum;
	}
}


/*
 * INVERT
 */

// matrix invert with pivoting - we exchange rows if the pivot
// is less than the tolerance
/*
hk_result hk_Dense_Matrix_Util::invert(hk_Dense_Matrix& m, hk_real tolerance)
{
	const int num_rows = m.get_num_rows();
	const int num_cols = m.get_num_cols();
	const int lda_size = m.get_lda();

	HK_ASSERT( num_cols == num_rows );
	HK_ASSERT( tolerance>= 0.0f );

	HK_BREAKPOINT(); // this inverter does not work

	int* permute = hkAllocate<int>( num_cols, HK_MEMORY_CLASS_UNKNOWN);

	for(int cur_row=0; cur_row<num_rows; ++cur_row)
	{
		// find best pivot

		hk_real f_pivot = 0;	// hkMath::fabs pivot
		int i_pivot;			// index pivot
		{
			for( int i=cur_row; i<num_cols; ++i)
			{
				hk_real fp = hk_Math::fabs(m(i,cur_row));

				if(fp > f_pivot)
				{
					i_pivot = i;
					f_pivot = fp;
				}
			}

			if( f_pivot < tolerance)
			{
				return HK_FAULT;
			}
		}

		// permute rows

		{
			permute[cur_row] = i_pivot;
			if(i_pivot != cur_row )
			{
				for( int i=0; i<num_cols; ++i)
				{
					hk_real t_ri = m(cur_row,i);
					m(cur_row,i) = m(i_pivot, i);
					m(i_pivot,i) = t_ri;
				}
			}
		}

		// scale this row
		{
			hk_real inv_pivot = 1.0f / m(cur_row,cur_row);
			m(cur_row,cur_row) = 1.0f;
			for( int i=0; i<num_cols; ++i)
			{
				m(cur_row, i) *= inv_pivot;
			}
		}

		// add to all other rows bar itself
		{
			for(int i=0; i<num_rows; ++i)
			{
				if( i != cur_row )
				{
					hk_real factor = m(i, cur_row);
					m(i, cur_row) = 0;

					for( int j=0; j<num_cols; ++j)
					{
						m(i,j) -= m(cur_row,j)*factor;
					}
				}
			}
		}
	}

	// now permute columns back
	for(int i=num_rows-2; i>=0; --i)
	{
		int perm = permute[i];
		if( perm != i )
		{
			for(int j=i+1; j<num_cols; j++)
			{
				hk_real t_jx = m(j,perm);
				m(j,perm) = m(j,i);
				m(j,i) = t_jx;
			}
		}
	}

	hkDeallocate(permute);

	return HK_OK;
}
*/

hk_result hk_Dense_Matrix_Util::invert_6x6(hk_Fixed_Dense_Matrix<6>& m, hk_real tolerance)
{
	HK_NOTE_UNUSED(tolerance);

	hk_real inverted[ 6 * 8 ];

	hk_Matrix_Inverter::invert_no_pivot_search( m.get_elems(), m.get_lda(), m.get_num_rows(), inverted);

	hk_real *s = &inverted[0];
	hk_real *d = m.get_elems();
	for (int i = 6-1; i>=0; i--){
		d[0] = s[0];
		d[1] = s[1];
		d[2] = s[2];
		d[3] = s[3];
		d[4] = s[4];
		d[5] = s[5];
		s += m.get_lda();
		d += m.get_lda();
	}
	return HK_OK;
}


//DLL_IMPORT CLinkedMiniProfiler *g_pPhysicsMiniProfilers;
//CLinkedMiniProfiler g_mp_invert_5x5("invert_5x5",&g_pPhysicsMiniProfilers);
//ConVar g_cv_use_hk_invert_5x5("phys_use_hk_invert_5x5", "1");



#if defined(_X360)
__declspec(naked) void hk_invert_5x5( hk_real *matrix/*r3*/, int lda/*r4*/, hk_real *outMatrix/*r5*/)
{
	// note: don't touch r12-r13, save r14-r31 to -0x10(r1)...-0x120?(r1), save vr64-vr128

	// we'll have 5x10 matrix, each row spread over 3 registers as follows:
	// row  0123 4--9 5678, here's the register layout:
	//   0  vr32 vr33 vr34
	//   1  vr35 vr36 vr37
	//   2  vr38 vr39 vr40
	//   3  vr41 vr42 vr43
	//   4  vr44 vr45 vr46
	// and we'll initialize the last 5 columns with identity; then we'll transform the whole 5x10 matrix so that the first 5 columns are identity, and the last are the inverse and save the matrix out
	
	// vr40 at first holds 0,0,1,0 that gets rolled to create identity
	// vr46 at first holds 0,0,0,0
	// vr47 permanently holds 1,1,1,1
	// vr62 holds 0x80000000
	__asm
	{
		rldicr r4,r4,2,62 // lda = lda * 4
		//stvx128 vr62,-0x20(r1)
		//stvx128 vr63,-0x30(r1)

		vxor128 vr46,vr46,vr46
		vupkd3d128 vr63,vr46,1 //VPACK_NORMSHORT2, this yields 3,3,0,1 that we can shift around
		vpermwi128 vr47,vr63,0xFF
		vpermwi128 vr40,vr63,0xAE  // 0010=zzwz

		vspltisw128 vr62,1
		vspltisw128 vr63,-1
		vrlw128 vr62,vr62,vr63 // rotate left by -1, thus creating vr62 = 0x80000000 

		li r7,0x10

		lvx128 vr32, r0,r3
		lvx128 vr33, r7,r3
		vpermwi128 vr34,vr40,0x80  // 1000
		add r3,r3,r4

		lvx128 vr35, r0,r3
		lvx128 vr36, r7,r3
		vpermwi128 vr37,vr40,0x20  // 0100
		add r3,r3,r4

		lvx128 vr38, r0,r3
		lvx128 vr39, r7,r3
		add r3,r3,r4

		lvx128 vr41, r0,r3
		lvx128 vr42, r7,r3
		vpermwi128 vr43,vr40,0x02 // 0001
		add r3,r3,r4

		lvx128 vr44, r0,r3
		lvx128 vr45, r7,r3

		// r3 now has the address of the last row
		// column 9 is still not filled in

		vrlimi128 vr33, vr46, 7, 0
		vrlimi128 vr36, vr46, 7, 0
		vrlimi128 vr39, vr46, 7, 0
		vrlimi128 vr42, vr46, 7, 0
		vrlimi128 vr45, vr43, 7, 0 // this is the only one that needs insertion of 1.0f to W, which we take from vr43

		///////////////////////////////////////////////
		// initialization is done
		// COLUMN 0

		// now we need some reciprocals; we can run Newton-raphson here: y + y * (1.0 - x * y), where y is the estimate
		vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		vrefp128 vr48, vr32  // invert the first row[0]: vr48 = 1/m00
		vnmsubfp128 vr49,vr32,vr48,vr49; // vr49 = 1-xy
		vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		//vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		//vnmsubfp128 vr49,vr32,vr48,vr49; // vr49 = 1-xy
		//vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		vspltw128 vr48, vr48, 0

		// multiply the first row by 1/m00 and zero the column 0
		
		vmulfp128  vr32, vr32, vr48
		vmulfp128  vr33, vr33, vr48
		vmulfp128  vr34, vr34, vr48
		// hopefully, vr32.x == 1.0f; now, subtract the row from the other rows to get zero in column 0
		// vnmsubfp128 needs the destination to be one of multiplicand, so I'm not sure how to use it here. Instead, I'll get negated splatted first row to vr50
		vspltw128 vr50, vr35, 0
		vspltw128 vr51, vr38, 0
		vspltw128 vr52, vr41, 0
		vspltw128 vr53, vr44, 0
		vxor128 vr50,vr50,vr62
		vxor128 vr51,vr51,vr62
		vxor128 vr52,vr52,vr62
		vxor128 vr53,vr53,vr62

		vmaddfp128 vr35, vr50,vr32,vr35 // row 1
		vmaddfp128 vr36, vr50,vr33,vr36
		vmaddfp128 vr37, vr50,vr34,vr37

		vmaddfp128 vr38, vr51,vr32,vr38 // row 2
		vmaddfp128 vr39, vr51,vr33,vr39
		vmaddfp128 vr40, vr51,vr34,vr40

		vmaddfp128 vr41, vr52,vr32,vr41 // row 3
		vmaddfp128 vr42, vr52,vr33,vr42
		vmaddfp128 vr43, vr52,vr34,vr43

		vmaddfp128 vr44, vr53,vr32,vr44 // row 4
		vmaddfp128 vr45, vr53,vr33,vr45
		vmaddfp128 vr46, vr53,vr34,vr46

		/////////////////////////////////////////////
		// the column 0 is zeroed out
		// COLUMN 1 - LOWER

		vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		vrefp128 vr48, vr35  // vr48 = 1/m11
		vnmsubfp128 vr49,vr35,vr48,vr49; // vr49 = 1-xy
		vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		//vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		//vnmsubfp128 vr49,vr35,vr48,vr49; // vr49 = 1-xy
		//vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)
			
		vspltw128 vr48, vr48, 1


		// multiply by 1/m11, zero lower column 1

		vmulfp128  vr35, vr35, vr48
		vmulfp128  vr36, vr36, vr48
		vmulfp128  vr37, vr37, vr48
		
		// hopefully, vr35.xy == {0,1} now zero the lower column 1
		
		vspltw128 vr51, vr38, 1
		vspltw128 vr52, vr41, 1
		vspltw128 vr53, vr44, 1
		vxor128 vr51,vr51,vr62
		vxor128 vr52,vr52,vr62
		vxor128 vr53,vr53,vr62

		vmaddfp128 vr38, vr51,vr35,vr38 // row 2
		vmaddfp128 vr39, vr51,vr36,vr39
		vmaddfp128 vr40, vr51,vr37,vr40

		vmaddfp128 vr41, vr52,vr35,vr41 // row 3
		vmaddfp128 vr42, vr52,vr36,vr42
		vmaddfp128 vr43, vr52,vr37,vr43

		vmaddfp128 vr44, vr53,vr35,vr44 // row 4
		vmaddfp128 vr45, vr53,vr36,vr45
		vmaddfp128 vr46, vr53,vr37,vr46

		/////////////////////////////////////////////
		// the lower columns 0,1 are zeroed out
		// COLUMN 2 - LOWER

		vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		vrefp128 vr48, vr38  // vr48 = 1/m22
		vnmsubfp128 vr49,vr38,vr48,vr49; // vr49 = 1-xy
		vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		//vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		//vnmsubfp128 vr49,vr38,vr48,vr49; // vr49 = 1-xy
		//vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)
			
		vspltw128 vr48, vr48, 2


		// multiply by 1/m22, zero lower column 2

		vmulfp128  vr38, vr38, vr48
		vmulfp128  vr39, vr39, vr48
		vmulfp128  vr40, vr40, vr48
		
		// hopefully, vr38.xyz == {0,0,1} now zero the lower column 2
		
		vspltw128 vr52, vr41, 2
		vspltw128 vr53, vr44, 2
		vxor128 vr52,vr52,vr62
		vxor128 vr53,vr53,vr62

		vmaddfp128 vr41, vr52,vr38,vr41 // row 3
		vmaddfp128 vr42, vr52,vr39,vr42
		vmaddfp128 vr43, vr52,vr40,vr43

		vmaddfp128 vr44, vr53,vr38,vr44 // row 4
		vmaddfp128 vr45, vr53,vr39,vr45
		vmaddfp128 vr46, vr53,vr40,vr46

		/////////////////////////////////////////////
		// the lower columns 0,1,2 are zeroed out
		// COLUMN 3 - LOWER

		vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		vrefp128 vr48, vr41  // vr48 = 1/m33
		vnmsubfp128 vr49,vr41,vr48,vr49; // vr49 = 1-xy
		vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		//vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		//vnmsubfp128 vr49,vr41,vr48,vr49; // vr49 = 1-xy
		//vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)
			
		vspltw128 vr48, vr48, 3

		// multiply by 1/m33, zero lower column 3

		vmulfp128  vr41, vr41, vr48
		vmulfp128  vr42, vr42, vr48
		vmulfp128  vr43, vr43, vr48
		
		// hopefully, vr41 == {0,0,0,1} now zero the lower column 3
		
		vspltw128 vr53, vr44, 3
		vxor128 vr53,vr53,vr62

		vmaddfp128 vr44, vr53,vr41,vr44 // row 4 ; vr44 should yield {0,0,0,0}
		vmaddfp128 vr45, vr53,vr42,vr45
		vmaddfp128 vr46, vr53,vr43,vr46

		/////////////////////////////////////////////
		// the lower left triangle is zeroed out
		// LR element m44

		vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		vrefp128 vr48, vr45  // vr48 = 1/m44
		vnmsubfp128 vr49,vr45,vr48,vr49; // vr49 = 1-xy
		vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		//vor128 vr49,vr47,vr47 ;// vr49 = 1,1,1,1
		//vnmsubfp128 vr49,vr45,vr48,vr49; // vr49 = 1-xy
		//vmaddfp128 vr48,vr48,vr49,vr48 // vr48 = y + y * (1-xy)

		vspltw128 vr48, vr48, 0


		// multiply by 1/m44; no need to multiply the vr44, which should be zero by now
		vmulfp128 vr45, vr45, vr48
		vmulfp128 vr46, vr46, vr48

		// hopefully, vr45.x == 1 now zero the upper column 4

		vspltw128 vr50, vr33, 0
		vspltw128 vr51, vr36, 0
		vspltw128 vr52, vr39, 0
		vspltw128 vr53, vr42, 0
		vxor128 vr50,vr50,vr62
		vxor128 vr51,vr51,vr62
		vxor128 vr52,vr52,vr62
		vxor128 vr53,vr53,vr62

		vmaddfp128 vr33, vr50,vr45,vr33 // row 0
		vmaddfp128 vr34, vr50,vr46,vr34

		vmaddfp128 vr36, vr51,vr45,vr36 // row 1
		vmaddfp128 vr37, vr51,vr46,vr37

		vmaddfp128 vr39, vr52,vr45,vr39 // row 2
		vmaddfp128 vr40, vr52,vr46,vr40

		vmaddfp128 vr42, vr53,vr45,vr42 // row 3
		vmaddfp128 vr43, vr53,vr46,vr43

		//////////////////////////////////////////////////////////////////
		// LR part is done, do upper columns 3..0 - no need to actually update the first 4 columns
		// COLUMN 3 UPPER

		vspltw128 vr50, vr32, 3
		vspltw128 vr51, vr35, 3
		vspltw128 vr52, vr38, 3
		vxor128 vr50,vr50,vr62
		vxor128 vr51,vr51,vr62
		vxor128 vr52,vr52,vr62

		vmaddfp128 vr33, vr50,vr42, vr33 // row 0
		vmaddfp128 vr34, vr50,vr43, vr34

		vmaddfp128 vr36, vr51,vr42, vr36 // row 1
		vmaddfp128 vr37, vr51,vr43, vr37

		vmaddfp128 vr39, vr52,vr42, vr39 // row 2
		vmaddfp128 vr40, vr52,vr43, vr40

		//////////////////////////////////////////////
		// COLUMN 2 upper

		vspltw128 vr50, vr32, 2
		vspltw128 vr51, vr35, 2
		vxor128 vr50,vr50,vr62
		vxor128 vr51,vr51,vr62

		vmaddfp128 vr33, vr50,vr39, vr33 // row 0
		vmaddfp128 vr34, vr50,vr40, vr34

		vmaddfp128 vr36, vr51,vr39, vr36 // row 1
		vmaddfp128 vr37, vr51,vr40, vr37

		//////////////////////////////////////////////
		// COLUMN 1 upper
		vspltw128 vr50, vr32, 1
		vxor128 vr50,vr50,vr62

		vmaddfp128 vr33, vr50,vr36, vr33 // row 0
		vmaddfp128 vr34, vr50,vr37, vr34

		// rotate the middle section to save the last column of result padded with zeroes
		vpermwi128 vr33,vr33,0xEA
		vpermwi128 vr36,vr36,0xEA
		vpermwi128 vr39,vr39,0xEA
		vpermwi128 vr42,vr42,0xEA
		vpermwi128 vr45,vr45,0xEA

		stvx128 vr34, r0,r5
		stvx128 vr33, r7,r5
		add r5,r5,r4

		stvx128 vr37, r0,r5
		stvx128 vr36, r7,r5
		add r5,r5,r4

		stvx128 vr40, r0,r5
		stvx128 vr39, r7,r5
		add r5,r5,r4

		stvx128 vr43, r0,r5
		stvx128 vr42, r7,r5
		add r5,r5,r4

		stvx128 vr46, r0,r5
		stvx128 vr45, r7,r5

		//lvx128 vr62,-0x20(r1)
		//lvx128 vr63,-0x30(r1)
		blr // this is needed in case of naked function
	}
}

__declspec(naked) void hk_precache_invert_5x5()
{
/*
	__asm
	{
		lau r3, hk_invert_5x5
		lal r3,r3,hk_invert_5x5
		dcbt r0,r3
		blr
	}
*/
}


hk_result hk_Dense_Matrix_Util::invert_5x5(hk_Fixed_Dense_Matrix<5>& m, hk_real tolerance)
{
	//CMiniProfilerGuard mpguard(&g_mp_invert_5x5);
	//if(g_cv_use_hk_invert_5x5.GetBool())
	{
		hk_invert_5x5(m.get_elems(),m.get_lda(),m.get_elems());
	}
	/*else
	{
		hk_real inverted[ 5 * 8 ];
		hk_Matrix_Inverter::invert_no_pivot_search( m.get_elems(), m.get_lda(), m.get_num_rows(), inverted);

		hk_real *s = &inverted[0];
		hk_real *d = m.get_elems();
		for (int i = 5-1; i>=0; i--){
			d[0] = s[0];
			d[1] = s[1];
			d[2] = s[2];
			d[3] = s[3];
			d[4] = s[4];
			s += m.get_lda();
			d += m.get_lda();
		}
	}*/
	return HK_OK;
}

#else


void hk_precache_invert_5x5()
{

}

hk_result hk_Dense_Matrix_Util::invert_5x5(hk_Fixed_Dense_Matrix<5>& m, hk_real tolerance)
{
	HK_NOTE_UNUSED(tolerance);
	hk_real inverted[ 5 * 8 ];
	hk_Matrix_Inverter::invert_no_pivot_search( m.get_elems(), m.get_lda(), m.get_num_rows(), inverted);

	hk_real *s = &inverted[0];
	hk_real *d = m.get_elems();
	for (int i = 5-1; i>=0; i--){
		d[0] = s[0];
		d[1] = s[1];
		d[2] = s[2];
		d[3] = s[3];
		d[4] = s[4];
		s += m.get_lda();
		d += m.get_lda();
	}
	return HK_OK;
}
#endif


hk_result hk_Dense_Matrix_Util::invert_4x4(hk_Fixed_Dense_Matrix<4>& m, hk_real tolerance)
{
	HK_NOTE_UNUSED(tolerance);

	hk_real inverted[ 4 * 4 ];

	hk_Matrix_Inverter::invert_no_pivot_search( m.get_elems(), m.get_lda(), m.get_num_rows(), inverted);

	hk_real *s = &inverted[0];
	hk_real *d = m.get_elems();
	for (int i = 4-1; i>=0; i--){
		d[0] = s[0];
		d[1] = s[1];
		d[2] = s[2];
		d[3] = s[3];
		s += m.get_lda();
		d += m.get_lda();
	}
	return HK_OK;
}


hk_result hk_Dense_Matrix_Util::invert_3x3_symmetric(hk_Dense_Matrix& m, hk_real tolerance)
{
	hk_real *co0 = m.getRealPointer();
	hk_real *co1 = co0 + m.getLda();
	hk_real *co2 = co1 + m.getLda();

	hk_Vector3 r0; r0.set_cross( *(hk_Vector3 *)co1, *(hk_Vector3 *)co2 );
    hk_Vector3 r1; r1.set_cross( *(hk_Vector3 *)co2, *(hk_Vector3 *)co0 );
    hk_Vector3 r2; r2.set_cross( *(hk_Vector3 *)co0, *(hk_Vector3 *)co1 );

    hk_real D = ((hk_Vector3 *)co0)->dot(r0);	// main determinant
    
    if( hk_Math::fabs(D)< tolerance * tolerance * tolerance ){
		return HK_FAULT;  // cannot invert, may happen
    }

    hk_real DI = 1.0f/D;

	((hk_Vector3 *)co0)->set_mul( DI, r0 );
	((hk_Vector3 *)co1)->set_mul( DI, r1 );
	((hk_Vector3 *)co2)->set_mul( DI, r2 );
	return HK_OK;
}

hk_result hk_Dense_Matrix_Util::invert_2x2(const hk_Dense_Matrix& m, hk_Dense_Matrix& out, hk_real tolerance)
{
	const hk_real *co0 = m.get_const_real_pointer();
	const hk_real *co1 = co0 + m.getLda();

	hk_real D =  (co0[0] * co1[1]) - (co0[1] * co1[0]);

    if(D*D < tolerance * tolerance){
		return HK_FAULT;  // may be an ordinary result
    }
    
    hk_real DI = 1.0f/D;
    hk_real a1 =  co1[1] * DI;
    hk_real b1 = -co0[1] * DI;
    hk_real a2 = -co1[0] * DI;
    hk_real b2 =  co0[0] * DI;

	hk_real *o_co0 = out.getRealPointer();
	hk_real *o_co1 = o_co0 + out.getLda();

	o_co0[0] = a1;
	o_co1[0] = b1;
	o_co0[1] = a2;
	o_co1[1] = b2;
	return HK_OK;
}


/*
 * SOLVE
 */
hk_result hk_Dense_Matrix_Util::solve(
		hk_Dense_Matrix& m,
		hk_Dense_Vector& v,
		hk_real tolerance)
{
	int rows = m.get_num_rows();
	int cols = m.get_num_cols();

	HK_ASSERT(rows==cols);
	HK_ASSERT(rows==v.get_size());
  
	for(int elim_row=0; elim_row<rows; elim_row++)
	{
		hk_real pivot = m(elim_row,elim_row);
		hk_real fpivot = hk_Math::fabs(pivot);
	
		// pivot too small, try to find another
		if( fpivot < tolerance )
		{
			int swap_row = -1;
			for(int i=elim_row+1; i<rows; i++)
			{
				if( hk_Math::fabs(m(i,elim_row)) > fpivot)
				{
					swap_row = i;
					pivot = m(i,elim_row);
					fpivot = hk_Math::fabs(pivot);
				}
			}

			// if didnt find good row to swap with
			if(swap_row < 0)
			{
				return HK_FAULT;
			}

			// now swap rows in a=matrix
			for(int j=elim_row; j<cols; j++)
			{
				hk_real h = m(elim_row,j);
				m(elim_row,j) = m(swap_row,j);
				m(swap_row,j) = h;
			}
			// and swap elts in v
			{
				hk_real h = v(elim_row);
				v(elim_row) = v(swap_row);
				v(swap_row) = h;
			}
		}
	
		hk_real inv_pivot = 1.0f/pivot;
		for(int i=elim_row+1; i<rows; i++)
		{
			hk_real factor = -inv_pivot * m(i,elim_row);
			m(i, elim_row) = 0.0f;
			for(int j=elim_row+1; j<cols; j++)
			{
				m(i,j) += factor * m(elim_row,j);
			}
			v(i) += factor * v(elim_row);
		}
	}

	// now back substitute
	v(rows-1) /= m(rows-1,rows-1);
	for(int i=rows-2; i>=0; --i)
	{
		hk_real sum = 0.0f;
		for(int j=i+1; j<rows; j++)
		{
			sum += m(i,j) * v(j);
		}
		v(i) = (v(i)-sum) / m(i,i);
	}

	return HK_OK;
}


void hk_Dense_Matrix_Util::print(const hk_Dense_Matrix &m)
{
	for (int row = 0; row < m.get_num_rows(); row ++)
	{
		hkprintf("%2i: ", row);
		for (int col = 0; col < m.get_num_cols(); col ++)
		{
			hkprintf("%3.3f, ", m( row,col));
		}
		hkprintf("\n");
	}
}
