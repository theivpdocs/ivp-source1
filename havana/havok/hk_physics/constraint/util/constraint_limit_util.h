
#ifndef HK_PHYSICS_CONSTRAINT_LIMIT_UTIL_H
#define HK_PHYSICS_CONSTRAINT_LIMIT_UTIL_H

#include "tier0/miniprofiler.h"
#include "mathlib/math_pfns.h"
#include "mathlib/ssemath.h"

// IVP_EXPORT_PUBLIC
class hk_Constraint_Limit_Util {
public:

	// this takes 1450 cycles on Xbox360 in mob scenario; using FastRecip instead of 1.0f/.. saves maybe 30 cycles (2008-07-08)
	static void do_angular_limit(
		hk_PSI_Info& pi,
		hk_APL_Query &query,
		hk_Rigid_Body *b0,
		const fltx4 &rot_axis_Ref_ws, // the axis the objects are rotating around
		fltx4 scAlpha,				// the current angle
		hk_Rigid_Body *b1,
		hk_Constraint_Limit &limit,
		fltx4 tau_and_damp_factor
		);

	static inline void init_angular_limit(
		hk_Vector3 &cos_axis_Ref_ws,	// the axis of Ref object which is used to sinus measure the angle
		hk_Vector3 &sin_axis_Ref_ws,	// the axis of Ref object which is used to cosin measure the angle
		hk_Constraint_Limit &limit,
		hk_Vector3 &axis_Att_ws
		)
	{
		hk_real sin_alpha = axis_Att_ws.dot( sin_axis_Ref_ws );
		hk_real cos_alpha = axis_Att_ws.dot( cos_axis_Ref_ws );
			
		// don't reset the reference position
		hk_real proposed_ref_position = hk_Math::atan2( sin_alpha, cos_alpha );
		
		if(proposed_ref_position < 0.0f && limit.m_ref_position > 0.0f)
		{
			if((limit.m_ref_position - proposed_ref_position) > HK_PI)
			{
				limit.m_ref_position = proposed_ref_position + 2.0f * HK_PI;
			}
		}

		if(proposed_ref_position > 0.0f && limit.m_ref_position < 0.0f)
		{
			if((proposed_ref_position - limit.m_ref_position) > HK_PI)
			{
				limit.m_ref_position = proposed_ref_position - 2.0f * HK_PI;
			}
		}
	}

	static inline void init_angular_limit(
		hk_Constraint_Limit &limit,
		hk_real alpha
		)
	{
		limit.m_ref_position = alpha;
	}



	static inline void do_linear_limit(
		hk_PSI_Info& pi,
		hk_Rigid_Body *b0,
		hk_Rigid_Body *b1,
		hk_Vector3 &pos_ws,
		hk_Vector3 &axis_ws,		// the axis the objects are rotating around
		hk_Vector3 &delta_ws,		// the axis of Att object which is used to measure the angle (should be equal to the sin_axis to get zero angles
		hk_Constraint_Limit &limit,
		hk_real		tau_factor,
		hk_real		damp_factor
		)
	{
		hk_real alpha = axis_ws.dot( delta_ws );

		hk_VM_Query_Builder< hk_VMQ_Storage<1> > query;
		query.begin(1);
		{
			query.begin_entries(1);
			query.add_linear( 0, HK_BODY_A, b0, pos_ws, axis_ws,  1.0f );
			query.add_linear( 0, HK_BODY_B, b1, pos_ws, axis_ws, -1.0f );
			query.commit_entries(1);
		}

		query.commit( HK_BODY_A, b0 );
		query.commit( HK_BODY_B, b1 );

		hk_real impulse = 0.0f;
		hk_real virtual_mass = 1.0f / query.get_vmq_storage().get_dense_matrix()(0,0);

		if (limit.m_friction_is_enabled){
			hk_real d_alpha = alpha - limit.m_ref_position;

			limit.m_ref_position += limit.m_desired_velocity * pi.get_delta_time();

			const hk_real friction_tau = 0.8f * tau_factor;
			const hk_real friction_damp = 1.0f * damp_factor;
			hk_real correction_per_psi = d_alpha * friction_tau * pi.get_inv_delta_time() -
													friction_damp * query.get_vmq_storage().get_velocities()[0];


			impulse = correction_per_psi * virtual_mass;

			if ( hk_Math::fabs( impulse ) * pi.get_inv_delta_time() > limit.m_joint_friction )
			{
				hk_real factor = ( limit.m_joint_friction / hk_Math::fabs( impulse ) ) * pi.get_delta_time();

				impulse *= factor;
				limit.m_ref_position += (1.0f - factor) * d_alpha;
			}
		}

		if ( limit.m_limit_is_enabled ) // do the limits
		{
			hk_real vel = query.get_vmq_storage().get_velocities()[0] + impulse * query.get_vmq_storage().get_dense_matrix()(0,0);

			hk_real next_pos = alpha - vel * pi.get_delta_time();
			if ( next_pos > limit.m_limit_max ){
				hk_real delta = (next_pos - limit.m_limit_max) * tau_factor * limit.m_limit_tau * pi.get_inv_delta_time();
				impulse += virtual_mass * delta;
			}else if ( next_pos < limit.m_limit_min) {
				hk_real delta = (next_pos - limit.m_limit_min) * tau_factor * limit.m_limit_tau * pi.get_inv_delta_time();
				impulse += virtual_mass * delta;	
			}
		}
		if (impulse)
		{
			hk_real impulses[1];
			impulses[0] = impulse;
			query.apply_impulses( HK_BODY_A, b0, impulses );
			query.apply_impulses( HK_BODY_B, b1, impulses );
		}
	}

	static inline void init_linear_limit(
		hk_Vector3 &axis_ws,
		hk_Vector3 &delta,
		hk_Constraint_Limit &limit
		)
	{
		limit.m_ref_position = delta.dot( axis_ws );
	}


	// on Xbox360 in mob scenario, this drains ~0.7-1ms; 1700 ticks * 1200-1800 calls (2008-07-08 morning)
	// after replacing divisions with FastRecip : 1350 ticks
	static void do_angular_plane_limit(
		// a fake angular constraint based on a linear direction clipping against a plane
		hk_PSI_Info& pi,
		hk_APL_Query &query,
		hk_Rigid_Body *b0,
		hk_Rigid_Body *b1,
		const fltx4 &axis_ws,		// the axis the objects are rotating around
		const fltx4 &plane_normal_ws,		// the plane we are clipping 
		const fltx4 &alpha,			// the current distance (e.g. initialized with axis_ws.dot( plane_normal_ws )
		hk_Constraint_Limit &limit,
		const fltx4 &tau_and_damp_factor
		);

	private:

		hk_Constraint_Limit_Util(); //not implemented
};




// loads at least one floats from the specified unaligned address into element X 
inline const fltx4 LoadUnalignedIncompleteSIMD(const float *pSIMD)
{
#if USE_STDC_FOR_SIMD
	return LoadUnalignedFloatSIMD(pSIMD);
#elif defined(_X360)
	return __lvlx( pSIMD, 0 );
#else
	return SplatXSIMD(LoadUnalignedFloatSIMD(pSIMD)); // on PC, we don't want denormals and NaNs slowing down computations
#endif
}


// stores at least one float (up to all 4) starting as specified unaligned address, starting with element X of the register
inline void StoreUnalignedIncompleteSIMD(float *pSIMD, const fltx4 & a )
{
#if USE_STDC_FOR_SIMD
	*pSIMD = SubFloat(a,0);
#elif defined(_X360)
	__stvlx(a,pSIMD,0);
#elif defined( _PS3 )
	fltx4 shifted = vec_perm( a,a, vec_lvsr( 0, pSIMD ) );
	vec_ste( shifted, 0, pSIMD );
#else
	_mm_store_ss(pSIMD, a);
#endif
}


inline fltx4 LoadFloatsSIMD(float x, float y, float z = 0.0f, float w = 0.0f)
{
	union
	{
		fltx4 f4;
		float f1[4];
	}result;
	result.f1[0] = x;
	result.f1[1] = y;
	result.f1[2] = z;
	result.f1[3] = w;
	return result.f4;
}


const fltx4 s_scMinDirLen = { 0.1f, 0.1f, 0.1f, 0.1f };
const fltx4 s_scIgnorableDirLen = { 1e-14f, 1e-14f, 1e-14f, 1e-14f };
const uint32 ALIGN16 s_limit_mask[2][4] ALIGN16_POST = {
	{0,0,0,0},
	{0xFFFFFFFF,0xFFFFFFFF,0xFFFFFFFF,0xFFFFFFFF}
};

const static fltx4 s_pi = {HK_PI,HK_PI,HK_PI,HK_PI};
const static fltx4 s_2_pi = {2.0f*HK_PI,2.0f*HK_PI,2.0f*HK_PI,2.0f*HK_PI};
const fltx4 s_friction_tau_factor = {0.8f,0.8f,0.8f,0.8f};
const fltx4 s_scalar_min_cross_length = {0.1f, 0.1f, 0.1f, 0.1f};





// this takes 1450 cycles on Xbox360 in mob scenario; using FastRecip instead of 1.0f/.. saves maybe 30 cycles (2008-07-08)
// 700 ticks : cached VM query
// 320 ticks : when applied all the optimizations from do_angular_plane_limit()
inline void hk_Constraint_Limit_Util::do_angular_limit(
									hk_PSI_Info& pi,
									hk_APL_Query &query,
									hk_Rigid_Body *b0,
									const fltx4 &rot_axis_Ref_ws,		// the axis the objects are rotating around
									fltx4 scAlpha,				// the current angle
									hk_Rigid_Body *b1,
									hk_Constraint_Limit &limit,
									fltx4 tau_and_damp_factor
									)
{
	//CMiniProfilerGuard mpguard1(&g_mp_do_angular_limit);	//hk_Rigid_Body_Core * core0 = b0->get_rigid_body_core(), *core1 = b1->get_rigid_body_core();
	hk_Rigid_Body_Core * core0 = b0->get_rigid_body_core(), *core1 = b1->get_rigid_body_core();
	fltx4 maskLimit = query.m_maskLimit, velocity;
	{	// xbox360: originally 900 ticks (after removing division; 1100-1200 with division)
		// now it's 290 ticks on average; this function gets called 220 times for each ragdoll
		if(query.m_state == query.kStateReady)
		{
			velocity = query.update_velocity_angular_only(core0,core1);
		}
		else
		{
			//CMiniProfilerGuard mpguard3(&g_mp_init_APL);
			// 900 ticks before vectorization and folding; 450-500 after folding and vectorization
			if(query.m_state == query.kStateIgnore) // we already know that we shouldn't execute anything; it's unclear whether it may be better to just compute the cross product every time or cache this error code somewhere more decent
				return;

			velocity = query.initialize(core0,core1,rot_axis_Ref_ws);
			query.m_maskLimit = maskLimit = LoadAlignedSIMD( (float *) s_limit_mask[uint8(limit.m_limit_is_enabled)&1]);
		}
	}

	fltx4 f1FrictionImpulse = Four_Zeros, f1LimitRefPosition = LoadUnalignedIncompleteSIMD(&limit.m_ref_position);
	fltx4 f1LimitDesiredVelocity = LoadUnalignedIncompleteSIMD(&limit.m_desired_velocity);
	fltx4 f1LimitJointFriction = LoadUnalignedIncompleteSIMD(&limit.m_joint_friction);
	fltx4 f1DeltaTime = pi.get_delta_time_sse_f1(), f1InvDeltaTime = pi.get_inv_delta_time_sse_f1();

	if (limit.m_friction_is_enabled)
	{
		fltx4 d_alpha = SubSIMD(f1LimitRefPosition, scAlpha);
		fltx4 f1NewLimitRefPosition = MaddSIMD(f1LimitDesiredVelocity, f1DeltaTime,  f1LimitRefPosition);

		bi32x4 isAlphaHigh = CmpGtSIMD(d_alpha, s_pi), isAlphaLow = CmpLtSIMD(d_alpha, NegSIMD(s_pi));
		fltx4 addToAlpha = MaskedAssign(isAlphaHigh, s_2_pi, MaskedAssign(isAlphaLow, NegSIMD(s_2_pi), Four_Zeros));
		scAlpha = AddSIMD(scAlpha, addToAlpha);
		d_alpha = SubSIMD(d_alpha, addToAlpha);

		fltx4 friction_tau = MulSIMD(s_friction_tau_factor, tau_and_damp_factor);
		fltx4 friction_damp = SplatYSIMD(tau_and_damp_factor);
		fltx4 angular_correction_per_psi = MsubSIMD(friction_damp, velocity, MulSIMD(MulSIMD(d_alpha, friction_tau), f1InvDeltaTime ));
		// angular_correction_per_psi may sometimes be zero

		f1FrictionImpulse = MulSIMD(angular_correction_per_psi, query.m_virtualMass);

		// NOTE: on intel SSE (tested on i7) the Reciprocal estimate can return -1.INF for very small positive numbers.
		// So do the fabs() after the reciprocal to catch this
		fltx4 f1FactorOrGarbage = MulSIMD(MulSIMD(f1LimitJointFriction, f1DeltaTime), fabs(ReciprocalSIMD(f1FrictionImpulse)));
		// Note: f1FactorOrGarbage will sometimes be 1.#IND due to f1FrictionImpulse
		fltx4 f1Factor = MaskedAssign(CmpLtSIMD(f1FactorOrGarbage, Four_Ones), f1FactorOrGarbage, Four_Ones);
		f1FrictionImpulse = MulSIMD(f1FrictionImpulse, f1Factor);

		f1NewLimitRefPosition = SubSIMD(f1NewLimitRefPosition, MsubSIMD(f1Factor, d_alpha, d_alpha));

		HK_ASSERT(SubFloat(Dot3SIMD(f1FrictionImpulse,f1FrictionImpulse),0) < 1e+5f);
		HK_ASSERT(fabs(SubFloat(f1NewLimitRefPosition,0)) < 1e+5f);

		StoreUnalignedIncompleteSIMD(&limit.m_ref_position, SetXSIMD(f1LimitRefPosition,f1NewLimitRefPosition));
	}

	fltx4 f1NegLimitImpulse;
	{ // do the limits
		fltx4 f1LimitTau = LoadUnalignedIncompleteSIMD(&limit.m_limit_tau), f1LimitMax = LoadUnalignedIncompleteSIMD(&limit.m_limit_max), f1LimitMin = LoadUnalignedIncompleteSIMD(&limit.m_limit_min);
		fltx4 angular_vel = MaddSIMD(f1FrictionImpulse, query.m_invVirtualMass, velocity);

		fltx4 next_alpha = MaddSIMD(angular_vel, f1DeltaTime, scAlpha);

		fltx4 f1Tmp = MulSIMD(MulSIMD(tau_and_damp_factor, f1LimitTau), MulSIMD(f1InvDeltaTime,query.m_virtualMass));

		fltx4 f1LimitMaxImpulse = MulSIMD(SubSIMD(next_alpha, f1LimitMax), f1Tmp); // apply if ( next_pos > limit.m_limit_max )
		fltx4 f1LimitMinImpulse = MulSIMD(SubSIMD(next_alpha, f1LimitMin), f1Tmp); // apply if ( next_pos < limit.m_limit_min)

 		f1NegLimitImpulse = AndSIMD(query.m_maskLimit, AddSIMD(MaxSIMD(f1LimitMaxImpulse,Four_Zeros), MinSIMD(f1LimitMinImpulse,Four_Zeros)));
		HK_ASSERT(fabs(SubFloat(SplatXSIMD(f1NegLimitImpulse),0)) < 1e+5f);
	}
	query.apply_impulse_angular_only( core0, core1, SplatXSIMD(SubSIMD(f1FrictionImpulse, f1NegLimitImpulse)) );
}



// on Xbox360 in mob scenario, this drains ~0.7-1ms; 1700 ticks * 1200-1800 calls (2008-07-08 morning)
// after replacing divisions with FastRecip : 1350 ticks
// after query caching                      : 580 ticks on average
// after folding & vectorization of the query: 470 ticks on average * 2000-2400 calls (2008-07-29 evening)
// after folding & vectorization & making branchless the limit code & rescheduling: 330-350 ticks on average
// after putting m_velocities in return value: 270-290 ticks
inline void hk_Constraint_Limit_Util::do_angular_plane_limit(
	// a fake angular constraint based on a linear direction clipping against a plane
	hk_PSI_Info& pi,
	hk_APL_Query &query,
	hk_Rigid_Body *b0,
	hk_Rigid_Body *b1,
	const fltx4 &axis_ws,		// the axis the objects are rotating around
	const fltx4 &plane_normal_ws,		// the plane we are clipping 
	const fltx4 &scAlpha,			// the current distance (e.g. initialized with axis_ws.dot( plane_normal_ws )
	hk_Constraint_Limit &limit,
	const fltx4 &tau_and_damp_factor
	)
{
	//CMiniProfilerGuard mpguard1(&g_mp_do_angular_plane_limits);
	hk_Rigid_Body_Core * core0 = b0->get_rigid_body_core(), *core1 = b1->get_rigid_body_core();
	fltx4 maskLimit = query.m_maskLimit, velocity;
	{	// xbox360: originally 900 ticks (after removing division; 1100-1200 with division)
		// now it's 290 ticks on average; this function gets called 220 times for each ragdoll
		if(query.m_state == query.kStateReady)
		{
			velocity = query.update_velocity_angular_only(core0,core1);
		}
		else
		{
			//CMiniProfilerGuard mpguard3(&g_mp_init_APL);
			// 900 ticks before vectorization and folding; 450-500 after folding and vectorization
			if(query.m_state == query.kStateIgnore) // we already know that we shouldn't execute anything; it's unclear whether it may be better to just compute the cross product every time or cache this error code somewhere more decent
				return;

			fltx4 vfCross = CrossSIMD ( axis_ws, plane_normal_ws );
			fltx4 scCrossLenSq = Dot4SIMD(vfCross,vfCross);
			if(IsAllGreaterThan(scCrossLenSq, g_scalar4_hk_epsilon))
			{
				vfCross = MulSIMD(vfCross,MaxSIMD(MulSIMD(ReciprocalSqrtSIMD(scCrossLenSq),s_scalar_min_cross_length), Four_Ones)); // make it at least  0.1 long
				velocity = query.initialize(core0,core1,vfCross);
			}
			else
			{
				query.m_state = query.kStateIgnore; // special value means we should not attempt to execute anything in the next iterations
				return;
			}
			query.m_maskLimit = maskLimit = LoadAlignedSIMD( (float *) s_limit_mask[uint8(limit.m_limit_is_enabled)&1]);
		}
	}

	fltx4 f1FrictionImpulse = Four_Zeros, f1LimitRefPosition = LoadUnalignedIncompleteSIMD(&limit.m_ref_position);
	fltx4 f1LimitDesiredVelocity = LoadUnalignedIncompleteSIMD(&limit.m_desired_velocity);
	fltx4 f1LimitJointFriction = LoadUnalignedIncompleteSIMD(&limit.m_joint_friction);
	fltx4 f1DeltaTime = pi.get_delta_time_sse_f1(), f1InvDeltaTime = pi.get_inv_delta_time_sse_f1();

	if (limit.m_friction_is_enabled)
	{
		// xbox360: doesn't seem to get called often
		fltx4 d_alpha = SubSIMD(scAlpha, f1LimitRefPosition);

		fltx4 f1NewLimitRefPosition = MaddSIMD(f1LimitDesiredVelocity, f1DeltaTime,  f1LimitRefPosition);

		const fltx4 friction_tau = MulSIMD(s_friction_tau_factor, tau_and_damp_factor);
		const fltx4 friction_damp = SplatYSIMD(tau_and_damp_factor);
		fltx4 correction_per_psi = MsubSIMD(friction_damp, velocity, MulSIMD(MulSIMD(d_alpha, friction_tau), f1InvDeltaTime ));

		f1FrictionImpulse = MulSIMD(correction_per_psi, query.m_virtualMass);
		// clamp to avoid zero (and negative zero) causing INF results
		f1FrictionImpulse = MaxSIMD(f1FrictionImpulse, Four_Epsilons);

		fltx4 f1Factor = MinSIMD(Four_Ones,MulSIMD(MulSIMD(f1LimitJointFriction, f1DeltaTime), ReciprocalSIMD(fabs(f1FrictionImpulse))));

		f1FrictionImpulse = MulSIMD(f1FrictionImpulse, f1Factor);
		f1NewLimitRefPosition = AddSIMD(f1NewLimitRefPosition, MsubSIMD(f1Factor, d_alpha, d_alpha));

		StoreUnalignedIncompleteSIMD(&limit.m_ref_position, SetXSIMD(f1LimitRefPosition,f1NewLimitRefPosition));
	}

	fltx4 f1LimitImpulse;
	fltx4 f1LimitTau = LoadUnalignedIncompleteSIMD(&limit.m_limit_tau), f1LimitMax = LoadUnalignedIncompleteSIMD(&limit.m_limit_max), f1LimitMin = LoadUnalignedIncompleteSIMD(&limit.m_limit_min);

		fltx4 vel = MaddSIMD(f1FrictionImpulse, query.m_invVirtualMass, velocity);
		// Note: computing these values branchlessly saves 50-70 cycles!

		fltx4 next_pos = MsubSIMD(vel, f1DeltaTime, scAlpha);
		
		fltx4 f1Tmp = MulSIMD(MulSIMD(tau_and_damp_factor, f1LimitTau), MulSIMD(f1InvDeltaTime,query.m_virtualMass));
		//HK_ASSERT(SubFloat(f1Tmp,0) >= 0.0f);

		fltx4 f1LimitMaxImpulse = MulSIMD(SubSIMD(next_pos, f1LimitMax), f1Tmp); // apply if ( next_pos > limit.m_limit_max )
		fltx4 f1LimitMinImpulse = MulSIMD(SubSIMD(next_pos, f1LimitMin), f1Tmp); // apply if ( next_pos < limit.m_limit_min)

		f1LimitImpulse = AndSIMD(query.m_maskLimit, AddSIMD(MaxSIMD(f1LimitMaxImpulse,Four_Zeros), MinSIMD(f1LimitMinImpulse,Four_Zeros)));

	// this part here takes only around 90 ticks gross on xbox360
	// after vectorization, it takes 74 ticks  gross
	query.apply_impulse_angular_only( core0, core1, SplatXSIMD(AddSIMD(f1FrictionImpulse, f1LimitImpulse)) );
}
 

#endif /*HK_PHYSICS_CONSTRAINT_LIMIT_UTIL_H */

 