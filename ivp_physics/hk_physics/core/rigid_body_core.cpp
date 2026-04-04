#include <ivp_physics.hxx>
#include <hk_physics/physics.h>
//#include "mathlib/ssemath.h"
#include "tier0/miniprofiler.h"

inline int min(int a, int b)
{
	return a < b ? a : b;
}
				
//CMiniProfiler g_mp_add_to_mass_matrix_inv[16];

void hk_Rigid_Body_Core::add_to_mass_matrix_inv(
	hk_Core_VMQ_Input &input,
	hk_Dense_Matrix& matrix_out,
	hk_real  velocities_out[])
{
	if ( physical_unmoveable | pinned ) return;
	hk_Single_Rigid_Body_CFAD *delta_spins = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;

	// first step multiply all angular forces with the inertia tensor and calculate the velocities
	//CMiniProfilerGuard mpGuard(&g_mp_add_to_mass_matrix_inv[min(input.m_n_queries,15)]);
#ifdef _X360
	HK_CHECK_ALIGNED(&_get_spin());
	HK_CHECK_ALIGNED(&_get_linear_velocity());
	HK_CHECK_ALIGNED(&_get_inv_body_inertia());
	HK_CHECK_ALIGNED(get_inv_rot_inertia());
	extern bool phys_enable_simd_optimizations;
	if(phys_enable_simd_optimizations)
	{
		if(input.m_n_queries == 1)
		{ 
			hk_Virtual_Mass_Query *mq_a = input.m_vmq;
			hk_Single_Rigid_Body_CFAD *ds_a = &delta_spins[0];
			hk_real *vel = &velocities_out[0];
			HK_CHECK_ALIGNED(&ds_a->m_delta_spin);
			HK_CHECK_ALIGNED(&mq_a->m_angular);
			HK_CHECK_ALIGNED(&mq_a->m_linear);
			HK_CHECK_ALIGNED(&ds_a->m_delta_spin);

			/////
			//hk_real spin_projected_vel   = mq_a->m_angular.dot( _get_spin() );  // IPION
			//hk_real linear_projected_vel = mq_a->m_linear.dot( _get_linear_velocity() );		// IPION
			//
			XMVECTOR vfAngular = __lvx(&mq_a->m_angular,0);
			XMVECTOR vfInvBodyInertia = __lvx(&_get_inv_body_inertia(), 0);
			XMVECTOR vfSpin = __lvx(&_get_spin(),0);
			XMVECTOR vfLinear = __lvx(&mq_a->m_linear,0), vfLinearVelocity = __lvx(&_get_linear_velocity(),0);
			XMVECTOR vfDeltaSpin = __vmulfp(vfInvBodyInertia, vfAngular);
			XMVECTOR scSpinProjectedVel = __vmsum3fp(vfAngular, vfSpin);
			XMVECTOR scLinearProjectedVel = __vmsum3fp(vfLinear, vfLinearVelocity);

			int i_dest_index = mq_a->m_matrix_index;
			hk_real *pMatrixEntry = &matrix_out(i_dest_index,i_dest_index);
			XMVECTOR vxMatrixEntry = __lvewx(pMatrixEntry,0);
			XMVECTOR vxVelOut = __lvewx(vel,i_dest_index*4);
			vxVelOut = vxVelOut + scSpinProjectedVel + scLinearProjectedVel;

			XMVECTOR scSpinPart = __vmsum3fp(vfDeltaSpin, vfAngular);
			XMVECTOR scInvMass = __vspltw(__lvx(get_inv_rot_inertia(),0),3);
			XMVECTOR scAngularPlusLinearPart = __vmaddfp(scInvMass, __vmsum3fp(vfLinear,vfLinear), scSpinPart);
			vxMatrixEntry = vxMatrixEntry + scAngularPlusLinearPart;
			__stvx(vfDeltaSpin,&ds_a->m_delta_spin,0);
			__stvewx(vxMatrixEntry,pMatrixEntry,0);
			__stvewx(vxVelOut,vel,i_dest_index*4);
		}
		/*else
		if(input.m_n_queries == 3)
		{
			hk_Virtual_Mass_Query *mq_a = input.m_vmq;
			hk_Single_Rigid_Body_CFAD *ds_a = &delta_spins[0];
			hk_real *vel = &velocities_out[0];

			// i == 0

			/////
			//hk_real spin_projected_vel   = mq_a->m_angular.dot( _get_spin() );  // IPION
			//hk_real linear_projected_vel = mq_a->m_linear.dot( _get_linear_velocity() );		// IPION
			//
			XMVECTOR vfAngular = __lvx(&mq_a->m_angular,0), vfSpin = __lvx(&_get_spin(),0);
			XMVECTOR vfLinear = __lvx(&mq_a->m_linear,0), vfLinearVelocity = __lvx(&_get_linear_velocity(),0);
			XMVECTOR scSpinProjectedVel = __vmsum3fp(vfAngular, vfSpin);
			XMVECTOR scLinearProjectedVel = __vmsum3fp(vfLinear, vfLinearVelocity);

			XMVECTOR vfInvBodyInertia = __lvx(&_get_inv_body_inertia(), 0);
			XMVECTOR vfDeltaSpin = __vmulfp(vfInvBodyInertia, vfAngular);

			__stvx(vfDeltaSpin,&ds_a->m_delta_spin,0);

			int i_dest_index = mq_a->m_matrix_index;
			hk_real *pMatrixEntry = &matrix_out(i_dest_index,i_dest_index);
			XMVECTOR vxMatrixEntry = __lvewx(pMatrixEntry,0);
			XMVECTOR vxVelOut = __lvewx(vel,i_dest_index*4);
			vxVelOut = vxVelOut + scSpinProjectedVel + scLinearProjectedVel;

			XMVECTOR scSpinPart = __vmsum3fp(vfDeltaSpin, vfAngular);
			XMVECTOR scInvMass = __vspltw(__lvx(get_inv_rot_inertia(),0),3);
			XMVECTOR scAngularPlusLinearPart = __vmaddfp(scInvMass,__vmsum3fp(vfLinear,vfLinear),  scSpinPart);
			vxMatrixEntry = vxMatrixEntry + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntry,pMatrixEntry,0);
			__stvewx(vxVelOut,vel,i_dest_index*4);

			mq_a ++;
			ds_a ++;

			// i == 1
			vfAngular = __lvx(&mq_a->m_angular,0);
			vfLinear = __lvx(&mq_a->m_linear,0);
			scSpinProjectedVel = __vmsum3fp(vfAngular, vfSpin);
			scLinearProjectedVel = __vmsum3fp(vfLinear, vfLinearVelocity);

			vfDeltaSpin = __vmulfp(vfInvBodyInertia, vfAngular);

			__stvx(vfDeltaSpin,&ds_a->m_delta_spin,0);

			i_dest_index = mq_a->m_matrix_index;
			hk_real *pMatrixEntryII = &matrix_out(i_dest_index,i_dest_index);
			XMVECTOR vxMatrixEntryII = __lvewx(pMatrixEntryII,0);
			vxVelOut = __lvewx(vel,i_dest_index*4);
			vxVelOut = vxVelOut + scSpinProjectedVel + scLinearProjectedVel;

			hk_Virtual_Mass_Query *mq_b = input.m_vmq;
			scSpinPart = __vmsum3fp(vfDeltaSpin,__lvx(&mq_b->m_angular,0)); 
			scAngularPlusLinearPart = __vmaddfp(
				scInvMass,
				__vmsum3fp(vfLinear, __lvx(&mq_b->m_linear,0) ),
					scSpinPart);
			int j_dest_index = mq_b->m_matrix_index;
			hk_real *pMatrixEntryIJ = &matrix_out(i_dest_index,j_dest_index), *pMatrixEntryJI = &matrix_out(j_dest_index,i_dest_index);
			XMVECTOR vxMatrixEntryIJ = __lvewx(pMatrixEntryIJ,0) + scAngularPlusLinearPart, vxMatrixEntryJI = __lvewx(pMatrixEntryJI,0) + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntryIJ,pMatrixEntryIJ,0);
			__stvewx(vxMatrixEntryJI,pMatrixEntryJI,0);
			mq_b++;

			scSpinPart = __vmsum3fp(vfDeltaSpin, vfAngular);
			scAngularPlusLinearPart = __vmaddfp(scInvMass, __vmsum3fp(vfLinear,vfLinear), scSpinPart);
			vxMatrixEntryII = vxMatrixEntryII + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntryII,pMatrixEntryII,0);
			__stvewx(vxVelOut,vel,i_dest_index*4);

			mq_a ++;
			ds_a ++;

			// i == 2

			vfAngular = __lvx(&mq_a->m_angular,0);
			vfLinear = __lvx(&mq_a->m_linear,0);
			scSpinProjectedVel = __vmsum3fp(vfAngular, vfSpin);
			scLinearProjectedVel = __vmsum3fp(vfLinear, vfLinearVelocity);

			vfDeltaSpin = __vmulfp(vfInvBodyInertia, vfAngular);

			__stvx(vfDeltaSpin,&ds_a->m_delta_spin,0);

			i_dest_index = mq_a->m_matrix_index;
			pMatrixEntryII = &matrix_out(i_dest_index,i_dest_index);
			vxMatrixEntryII = __lvewx(pMatrixEntryII,0);
			vxVelOut = __lvewx(vel,i_dest_index*4);
			vxVelOut = vxVelOut + scSpinProjectedVel + scLinearProjectedVel;

			mq_b = input.m_vmq;
			/////////////////
			// j == 1
			scSpinPart = __vmsum3fp(vfDeltaSpin,__lvx(&mq_b->m_angular,0)); 
			scAngularPlusLinearPart = __vmaddfp(
				scInvMass,
				__vmsum3fp(vfLinear, __lvx(&mq_b->m_linear,0) ),
				scSpinPart);
			j_dest_index = mq_b->m_matrix_index;
			pMatrixEntryIJ = &matrix_out(i_dest_index,j_dest_index); pMatrixEntryJI = &matrix_out(j_dest_index,i_dest_index);
			vxMatrixEntryIJ = __lvewx(pMatrixEntryIJ,0) + scAngularPlusLinearPart, vxMatrixEntryJI = __lvewx(pMatrixEntryJI,0) + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntryIJ,pMatrixEntryIJ,0);
			__stvewx(vxMatrixEntryJI,pMatrixEntryJI,0);
			mq_b++;
			
			// j == 0
			scSpinPart = __vmsum3fp(vfDeltaSpin,__lvx(&mq_b->m_angular,0)); 
			scAngularPlusLinearPart = __vmaddfp(
				scInvMass,
				__vmsum3fp(vfLinear, __lvx(&mq_b->m_linear,0) ),
				scSpinPart);
			j_dest_index = mq_b->m_matrix_index;
			pMatrixEntryIJ = &matrix_out(i_dest_index,j_dest_index); pMatrixEntryJI = &matrix_out(j_dest_index,i_dest_index);
			vxMatrixEntryIJ = __lvewx(pMatrixEntryIJ,0) + scAngularPlusLinearPart, vxMatrixEntryJI = __lvewx(pMatrixEntryJI,0) + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntryIJ,pMatrixEntryIJ,0);
			__stvewx(vxMatrixEntryJI,pMatrixEntryJI,0);
			mq_b++;
			//////////////

			scSpinPart = __vmsum3fp(vfDeltaSpin, vfAngular);
			scAngularPlusLinearPart = __vmaddfp(scInvMass, __vmsum3fp(vfLinear,vfLinear), scSpinPart);
			vxMatrixEntryII = vxMatrixEntryII + scAngularPlusLinearPart;
			__stvewx(vxMatrixEntryII,pMatrixEntryII,0);
			__stvewx(vxVelOut,vel,i_dest_index*4);

			//mq_a ++;
			//ds_a ++;
		}*/
		else
		{
			hk_Virtual_Mass_Query *__restrict mq_a = input.m_vmq;
			hk_Single_Rigid_Body_CFAD *__restrict ds_a = &delta_spins[0];
			hk_real *__restrict vel = &velocities_out[0];

			int i = 0;
			do 
			{

				/////
				//hk_real spin_projected_vel   = mq_a->m_angular.dot( _get_spin() );  // IPION
				//hk_real linear_projected_vel = mq_a->m_linear.dot( _get_linear_velocity() );		// IPION
				//
				XMVECTOR vfAngular = __lvx(&mq_a->m_angular,0), vfSpin = __lvx(&_get_spin(),0);
				XMVECTOR vfLinear = __lvx(&mq_a->m_linear,0), vfLinearVelocity = __lvx(&_get_linear_velocity(),0);
				XMVECTOR scSpinProjectedVel = __vmsum3fp(vfAngular, vfSpin);
				XMVECTOR scInvMass = __vspltw(__lvx(get_inv_rot_inertia(),0),3);
				XMVECTOR scLinearProjectedVel = __vmsum3fp(vfLinear, vfLinearVelocity);

				XMVECTOR vfInvBodyInertia = __lvx(&_get_inv_body_inertia(), 0);
				XMVECTOR vfDeltaSpin = __vmulfp(vfInvBodyInertia, vfAngular);

				int i_dest_index = mq_a->m_matrix_index;
				hk_real *__restrict pMatrixEntry = &matrix_out(i_dest_index,i_dest_index);
				XMVECTOR vxVelOut = __lvewx(vel,i_dest_index*4);
				vxVelOut = vxVelOut + scSpinProjectedVel + scLinearProjectedVel;
				__stvx(vfDeltaSpin,&ds_a->m_delta_spin,0);

				hk_Virtual_Mass_Query *mq_b = input.m_vmq;
				for ( int j = i-1; j>=0; j--)
				{
					XMVECTOR scSpinPart = __vmsum3fp(vfDeltaSpin,__lvx(&mq_b->m_angular,0)); 
					XMVECTOR scAngularPlusLinearPart = __vmaddfp(
						scInvMass,
						__vmsum3fp(vfLinear, __lvx(&mq_b->m_linear,0) ),
						scSpinPart);
					int j_dest_index = mq_b->m_matrix_index;
					hk_real *__restrict pMatrixEntryIJ = &matrix_out(i_dest_index,j_dest_index), *__restrict pMatrixEntryJI = &matrix_out(j_dest_index,i_dest_index);
					XMVECTOR vxMatrixEntryIJ = __lvewx(pMatrixEntryIJ,0) + scAngularPlusLinearPart, vxMatrixEntryJI = __lvewx(pMatrixEntryJI,0) + scAngularPlusLinearPart;
					__stvewx(vxMatrixEntryIJ,pMatrixEntryIJ,0);
					__stvewx(vxMatrixEntryJI,pMatrixEntryJI,0);
					mq_b++;
				}

				XMVECTOR vxMatrixEntry = __lvewx(pMatrixEntry,0);
				XMVECTOR scSpinPart = __vmsum3fp(vfDeltaSpin, vfAngular);
				XMVECTOR scAngularPlusLinearPart = __vmaddfp(scInvMass,__vmsum3fp(vfLinear,vfLinear),  scSpinPart);
				vxMatrixEntry = vxMatrixEntry + scAngularPlusLinearPart;
				__stvewx(vxMatrixEntry,pMatrixEntry,0);
				__stvewx(vxVelOut,vel,i_dest_index*4);

				mq_a ++;
				ds_a ++;
			} while ( ++i < input.m_n_queries );
		}
	}
	else
#endif
	{
		// here's timing for Xbox:
		// input.m_n_queries   |  unoptimized  | vectorized
		//        1            |     280       |    105-110
		//        3            |    1100       |	800 (sometimes 420??)
		//        5            |    3100       |   2100
		int i = 0;
		hk_Virtual_Mass_Query *mq_a = input.m_vmq;
		hk_Single_Rigid_Body_CFAD *ds_a = &delta_spins[0];
		hk_real *vel = &velocities_out[0];

		do {
			hk_real spin_projected_vel   = mq_a->m_angular.dot( _get_spin() );  // IPION
			hk_real linear_projected_vel = mq_a->m_linear.dot( _get_linear_velocity() );		// IPION

			ds_a->m_delta_spin.set_mul3( _get_inv_body_inertia(), mq_a->m_angular );

			int i_dest_index = mq_a->m_matrix_index;
			vel[i_dest_index] +=  spin_projected_vel + linear_projected_vel;  // Note: a double dot will perform faster on PS2

			hk_Virtual_Mass_Query *mq_b = input.m_vmq;

			for ( int j = i-1; j>=0; j--){
				hk_real spin_part = ds_a->m_delta_spin.dot( mq_b->m_angular );  // Note double dot will be faster on PS2
				hk_real linear_part = get_inv_mass() * mq_a->m_linear.dot( mq_b->m_linear );
				int j_dest_index = mq_b->m_matrix_index;
				matrix_out(i_dest_index,j_dest_index) +=  spin_part + linear_part;
				matrix_out(j_dest_index,i_dest_index) +=  spin_part + linear_part;
				mq_b++;
			}

			hk_real spin_part = ds_a->m_delta_spin.dot( mq_a->m_angular );  // Note double dot will be faster on PS2
			hk_real linear_part = get_inv_mass() * mq_a->m_linear.dot( mq_a->m_linear );
			matrix_out(i_dest_index,i_dest_index) +=  spin_part + linear_part;

			mq_a ++;
			ds_a ++;
		} while ( ++i < input.m_n_queries );
	}
}


void hk_Rigid_Body_Core::apply_impulse3_spin( hk_Core_VMQ_Input &input, const fltx4 impulse3 )
{
	HK_ASSERT(input.m_n_queries == 3);
	hk_Single_Rigid_Body_CFAD * RESTRICT ds = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;
	fltx4 dsX = LoadAlignedSIMD(&ds[0].m_delta_spin.x);
	fltx4 dsY = LoadAlignedSIMD(&ds[1].m_delta_spin.x);
	fltx4 dsZ = LoadAlignedSIMD(&ds[2].m_delta_spin.x);
	
	add_spin_sse(MaddSIMD(dsX, SplatXSIMD(impulse3), MaddSIMD(dsY, SplatYSIMD(impulse3), MulSIMD(dsZ, SplatZSIMD(impulse3)))));
}

#ifndef _X360
void hk_Rigid_Body_Core::apply_impulses( hk_Core_VMQ_Input &input,
										const hk_real impulse_strength[])
{
	if ( physical_unmoveable || pinned ) return;
	int i = input.m_n_queries-1;
	hk_Impulse_Info * RESTRICT mq = input.m_vmq;
	hk_Single_Rigid_Body_CFAD * RESTRICT ds = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;
	hk_real invmass = get_inv_rot_inertia()->hesse_val; ///< for some reason this contortion is necessary to avoid an LHS
	HK_IF_CHECK (HK_TRUE)
	{
		HK_CHECK(IsFinite(_get_spin().x));
		HK_CHECK(IsFinite(_get_spin().y));
		HK_CHECK(IsFinite(_get_spin().z));

		HK_CHECK(IsFinite(_get_linear_velocity().x));
		HK_CHECK(IsFinite(_get_linear_velocity().y));
		HK_CHECK(IsFinite(_get_linear_velocity().z));
	}
	do {
		hk_real fImpulseStrength = impulse_strength[mq->m_matrix_index];
		_get_spin().add_mul(  fImpulseStrength , ds->m_delta_spin );
		_get_linear_velocity().add_mul( fImpulseStrength * invmass, mq->m_linear );

		HK_IF_CHECK (HK_TRUE)
		{
			HK_CHECK(IsFinite(_get_spin().x));
			HK_CHECK(IsFinite(_get_spin().y));
			HK_CHECK(IsFinite(_get_spin().z));

			HK_CHECK(IsFinite(_get_linear_velocity().x));
			HK_CHECK(IsFinite(_get_linear_velocity().y));
			HK_CHECK(IsFinite(_get_linear_velocity().z));
		}

		mq ++;
		ds ++;
	} while ( --i >= 0);
}
#else // loop scheduled version for VMX
void hk_Rigid_Body_Core::apply_impulses( hk_Core_VMQ_Input &input,
										const hk_real impulse_strength[])
{
	if ( physical_unmoveable || pinned ) return;
	hk_Impulse_Info * RESTRICT mq = input.m_vmq;
	hk_Single_Rigid_Body_CFAD * RESTRICT ds = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;

	int i = input.m_n_queries;
	XMVECTOR scInvMass = __vspltw(__lvlx(&get_inv_rot_inertia()->hesse_val,0),0); // splat hesse_val onto the invMass
	if (i < 3)	// not worth using SIMD, use scalar code
	{
		/*
		--i;
		do {
			XMVECTOR scImpulseStrength = __vspltw(__lvlx(&impulse_strength[mq->m_matrix_index],0),0);
			XMVECTOR vfSpin = __lvx(&_get_spin(),0);
			XMVECTOR vfNewSpin = __vmaddfp(scImpulseStrength, __lvx(&ds->m_delta_spin,0), vfSpin);
			__stvx(vfNewSpin,&_get_spin(),0);

			XMVECTOR vfLinearVelocity = __lvx(&_get_linear_velocity(), 0);
			XMVECTOR vfNewLinearVelocity = __vmaddfp(scInvMass * scImpulseStrength,__lvx(&mq->m_linear,0),vfLinearVelocity);
			__stvx(vfNewLinearVelocity, &_get_linear_velocity(), 0);

			HK_IF_CHECK (HK_TRUE)
			{
				HK_CHECK(IsFinite(_get_spin().x));
				HK_CHECK(IsFinite(_get_spin().y));
				HK_CHECK(IsFinite(_get_spin().z));

				HK_CHECK(IsFinite(_get_linear_velocity().x));
				HK_CHECK(IsFinite(_get_linear_velocity().y));
				HK_CHECK(IsFinite(_get_linear_velocity().z));
			}

			mq ++;
			ds ++;
		} while ( --i >= 0);
		*/
		--i;
		hk_real invmass = get_inv_rot_inertia()->hesse_val; ///< for some reason this contortion is necessary to avoid an LHS
		do {
			hk_real fImpulseStrength = impulse_strength[mq->m_matrix_index];
			_get_spin().add_mul(  fImpulseStrength , ds->m_delta_spin );
			_get_linear_velocity().add_mul( fImpulseStrength * invmass, mq->m_linear );

			HK_IF_CHECK (HK_TRUE)
			{
				HK_CHECK(IsFinite(_get_spin().x));
				HK_CHECK(IsFinite(_get_spin().y));
				HK_CHECK(IsFinite(_get_spin().z));

				HK_CHECK(IsFinite(_get_linear_velocity().x));
				HK_CHECK(IsFinite(_get_linear_velocity().y));
				HK_CHECK(IsFinite(_get_linear_velocity().z));
			}

			mq ++;
			ds ++;
		} while ( --i >= 0);
	}
	else // use a sort-of loop-scheduled version
	{
		// luckily hk_Vector3 is aligned... but let's just make sure of that
		HK_CHECK( (reinterpret_cast<unsigned int>(&(_get_spin().x)) & 0x0F) == 0 );
		HK_CHECK( (reinterpret_cast<unsigned int>(&(_get_linear_velocity().x)) & 0x0F) == 0 );
		// load the aligned vectors
		XMVECTOR vSpin = XMLoadVector3A(&(_get_spin().x));
		XMVECTOR vLinVel = XMLoadVector3A(&(_get_linear_velocity().x));
		XMVECTOR vfImpulseStrengthPreSplat, vfImpulseStrengthSplat, vfImpulseTimesInvMass;
		// this loop is sort of pseudo-scheduled to slightly reduce the dependency of the operations
		// however properly hiding the latency would involve unrolling it to about twelve deep, which 
		// is more than the average value of input.m_n_queries

		// first, prime the pump with three steps
		{
			// STEP ONE
			// load impulse_strength[mq->m_matrix_index] into word x of vector
			vfImpulseStrengthPreSplat = __lvlx( impulse_strength, mq->m_matrix_index * sizeof(*impulse_strength) );
			mq ++;
			ds ++;
	
			// STEP TWO
			// splat x out
			vfImpulseStrengthSplat = __vspltw(vfImpulseStrengthPreSplat, 0);
			vfImpulseStrengthPreSplat = __lvlx( impulse_strength, mq->m_matrix_index * sizeof(*impulse_strength) );
			mq ++;
			ds ++;
	
			// STEP THREE
			// accumulate onto spin
			vSpin = XMVectorMultiplyAdd(vfImpulseStrengthSplat, XMLoadVector3A(&(ds-2)->m_delta_spin.x), vSpin);
			// multiply impulse against invmass
			vfImpulseTimesInvMass = XMVectorMultiply(vfImpulseStrengthSplat, scInvMass);
			vfImpulseStrengthSplat = __vspltw(vfImpulseStrengthPreSplat, 0);
			vfImpulseStrengthPreSplat = __lvlx( impulse_strength, mq->m_matrix_index * sizeof(*impulse_strength) );
			mq ++;
			ds ++;
	
			i-=3;
		}
	
		while (--i >= 0)
		{
			// THREE STEPS BEHIND: accumulate impulse/mass onto linear velocity
			vLinVel = XMVectorMultiplyAdd(vfImpulseTimesInvMass, XMLoadVector3A(&((mq-3)->m_linear.x)), vLinVel);
	
			// TWO STEPS BEHIND: multiply impulse against invmass
			vfImpulseTimesInvMass = XMVectorMultiply(vfImpulseStrengthSplat, scInvMass);
	
			// TWO STEPS BEHIND: accumulate onto spin
			vSpin = XMVectorMultiplyAdd(vfImpulseStrengthSplat, XMLoadVector3A(&(ds-2)->m_delta_spin.x), vSpin);
	
			// ONE STEP BEHIND: splat x out
			vfImpulseStrengthSplat = __vspltw(vfImpulseStrengthPreSplat, 0);
	
			// LEADING EDGE: load impulse_strength[mq->m_matrix_index] into word x of vector
			vfImpulseStrengthPreSplat = __lvlx( impulse_strength, mq->m_matrix_index * sizeof(*impulse_strength) ); 
	
			// INCREMENT STEP
			mq ++;
			ds ++;
	
			/* // this is the unscheduled loop
			// load impulse_strength[mq->m_matrix_index] into word x of vector
			vfImpulseStrengthPreSplat = __lvlx( impulse_strength, mq->m_matrix_index * sizeof(*impulse_strength) ); 
	
			// ONE STEP BEHIND: splat x out
			vfImpulseStrengthSplat = __vspltw(vfImpulseStrengthPreSplat);
	
			// TWO STEPS BEHIND: accumulate onto spin
			vSpin = XMVectorMultiplyAdd(vfImpulseStrengthSplat, XMLoadVector3A(&ds->m_delta_spin.x), vSpin);
	
			// TWO STEPS BEHIND: multiply impulse against invmass
			vfImpulseTimesInvMass = XMVectorMultiply(vfImpulseStrengthSplat, scInvMass);
	
			// THREE STEPS BEHIND: accumulate impulse/mass onto linear velocity
			vLinVel = XMVectorMultiplyAdd(vfImpulseTimesInvMass, XMLoadVector3A(&(mq->m_linear.x)), vLinVel);
			*/
		}
	
		// epilog : write out data in the pipe
		// mq and ds no longer point at anything valid
		{
			vLinVel = XMVectorMultiplyAdd(vfImpulseTimesInvMass, XMLoadVector3A(&((mq-3)->m_linear.x)), vLinVel);
			vfImpulseTimesInvMass = XMVectorMultiply(vfImpulseStrengthSplat, scInvMass);
			vSpin = XMVectorMultiplyAdd(vfImpulseStrengthSplat, XMLoadVector3A(&(ds-2)->m_delta_spin.x), vSpin);
			vfImpulseStrengthSplat = __vspltw(vfImpulseStrengthPreSplat, 0);
	
			vLinVel = XMVectorMultiplyAdd(vfImpulseTimesInvMass, XMLoadVector3A(&((mq-2)->m_linear.x)), vLinVel);
			vfImpulseTimesInvMass = XMVectorMultiply(vfImpulseStrengthSplat, scInvMass);
			vSpin = XMVectorMultiplyAdd(vfImpulseStrengthSplat, XMLoadVector3A(&(ds-1)->m_delta_spin.x), vSpin);
	
			vLinVel = XMVectorMultiplyAdd(vfImpulseTimesInvMass, XMLoadVector3A(&((mq-1)->m_linear.x)), vLinVel);
		}

		// save results
		XMStoreVector3A(&_get_spin().x,vSpin);
		XMStoreVector3A(&_get_linear_velocity().x,vLinVel);
	}
}
#endif
