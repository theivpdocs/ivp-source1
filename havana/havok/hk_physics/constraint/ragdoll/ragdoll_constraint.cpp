
#include <hk_physics/physics.h>
#include <hk_physics/simunit/psi_info.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp.h>
#include <hk_physics/core/vm_query_builder/vm_query_builder.h>

#include <hk_math/densematrix_util.h>
#include <hk_math/dense_vector.h>
#include <hk_math/eulerangles.h>
#include <hk_math/quaternion/quaternion_util.h>

#include <hk_physics/constraint/util/constraint_limit_util.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system.h>
#include <tier0/miniprofiler.h>
#include <tier1/convar.h>

// IVP_EXPORT_PUBLIC

#if defined( HK_ARCH_PPC ) || defined( OSX )
#include <stddef.h> // for size_t
#endif

#ifdef WIN32
#pragma warning(disable: 4189)			// 'qe' : local variable is initialized but not referenced)
#endif

/****************************************************************
 * Local class
 */ 
class hk_Ragdoll_Constraint_Work
{
	public:

#if defined(HK_ARCH_PPC) || defined(GNUC)
		static inline void *operator new (size_t size, void *addr){
			return addr;
		}
#else
		static inline void *operator new (size_t size, void *addr){
			return addr;
		}

		static inline void operator delete (void *, void *){ }
#endif
		/* linear */
		fltx4 dir;
		hk_Linear_Query query_engine_linear;

		/* angular*/
		fltx4 joint_angles;
		fltx4 twist_axis_ws;	// w part is the length

		fltx4 twist_axis_Ref_ws;
		fltx4 twist_axis_Att_ws;

		fltx4 plane_Axis_Ref_ws;

		hk_APL_Query query_engine_angle_twist;
		hk_APL_Query query_engine_angle_planes, query_engine_angle_cone;
		fltx4 tau_strength_X_twist_factors;

		inline const fltx4 get_twist_axis_length()const
		{
			return SplatWSIMD(twist_axis_ws);
		}	

		void uninitialize()
		{
			query_engine_linear.uninitialize();
			query_engine_angle_twist.uninitialize();
			query_engine_angle_planes.uninitialize();
			query_engine_angle_cone.uninitialize();
		}


		/*inline const float old_get_twist_axis_length()const
		{
			return SubFloat(twist_axis_ws,3);
		}

		struct  
		{
			hk_Vector3 dir;
			hk_VM_Query_Builder< hk_VMQ_Storage<3> > query_engine_linear;

			hk_Vector3 joint_angles;
			hk_Vector3 twist_axis_ws;	// w part is the length

			hk_Vector3 twist_axis_Ref_ws;
			hk_Vector3 twist_axis_Att_ws;

			hk_Vector3 plane_Axis_Ref_ws;
		}old;*/
};


/****************************************************************
 * Constructors
 */

void hk_Ragdoll_Constraint::init_constraint(const void* vbp)
{
	const hk_Ragdoll_Constraint_BP* bp = static_cast<const hk_Ragdoll_Constraint_BP*>(vbp);
	this->init_ragdoll_constraint(bp);
}

void hk_Ragdoll_Constraint::init_ragdoll_constraint(const hk_Ragdoll_Constraint_BP *bp, hk_Local_Constraint_System *sys)
{
	m_transform_os_ks[0]	= bp->m_transform_os_ks[0];
	m_transform_os_ks[1]	= bp->m_transform_os_ks[1];

	m_tau					= bp->m_tau;
	m_strength				= bp->m_strength;
	m_constrainTranslation  = bp->m_constrainTranslation;
	m_axisMap[0]			= bp->m_axisMap[0];
	m_axisMap[1]			= bp->m_axisMap[1];
	m_axisMap[2]			= bp->m_axisMap[2];

	// VALVE: This doesn't make any sense?  Multiply by 0.2f when in a constraint system?
	// VALVE: This breaks save/load - should I be fixing this up?
	// VALVE: Removed, can't see where this is desirable.
	const hk_real factor = 1.0f; //(sys) ? sys->get_epsilon() : 1.0f;
	for(int i=0; i<3; i++)
	{
		m_limits[i].init_angular_limit(bp->m_limits[i], factor);
	}

	// check for unsymmetric cone limits
	hk_real center_cone = (bp->m_limits[HK_LIMIT_CONE].m_limit_max  + bp->m_limits[HK_LIMIT_CONE].m_limit_min) * 0.5f;
	hk_real diff_cone   =  bp->m_limits[HK_LIMIT_CONE].m_limit_max  - bp->m_limits[HK_LIMIT_CONE].m_limit_min;

	if ( hk_Math::fabs( center_cone ) > 0.001f ){
		m_transform_os_ks[0].rotate( 2, center_cone);
	}
	m_limits[HK_LIMIT_CONE].m_limit_min = hk_Math::cos(0.5f * diff_cone);
	m_limits[HK_LIMIT_CONE].m_limit_max = 100.0f;


	// note: the max min and directions are reversed !!!!!!!!!
	m_limits[HK_LIMIT_PLANES].m_limit_min = -hk_Math::sin( bp->m_limits[HK_LIMIT_PLANES].m_limit_max );
	m_limits[HK_LIMIT_PLANES].m_limit_max = -hk_Math::sin( bp->m_limits[HK_LIMIT_PLANES].m_limit_min );

	m_inputLimits[0] = bp->m_limits[0];
	m_inputLimits[1] = bp->m_limits[1];
	m_inputLimits[2] = bp->m_limits[2];
}

void hk_Ragdoll_Constraint::write_to_blueprint( hk_Ragdoll_Constraint_BP *bp )
{
	bp->m_transform_os_ks[0] = m_transform_os_ks[0];
	bp->m_transform_os_ks[1] = m_transform_os_ks[1];

	// HACKHACK: UNDO the coordinate remapping done by initialize_from_limited_ball_socket_bp
	hk_Rotation m0 = m_transform_os_ks[0];
	hk_Rotation m1 = m_transform_os_ks[1];

	bp->m_transform_os_ks[0].get_column(m_axisMap[HK_LIMIT_TWIST]) = m0.get_column(0);
	bp->m_transform_os_ks[1].get_column(m_axisMap[HK_LIMIT_TWIST]) = m1.get_column(0);
	bp->m_transform_os_ks[0].get_column(m_axisMap[HK_LIMIT_PLANES]) = m0.get_column(1);
	bp->m_transform_os_ks[1].get_column(m_axisMap[HK_LIMIT_PLANES]) = m1.get_column(1);
	bp->m_transform_os_ks[0].get_column(m_axisMap[HK_LIMIT_CONE]) = m0.get_column(2);
	bp->m_transform_os_ks[1].get_column(m_axisMap[HK_LIMIT_CONE]) = m1.get_column(2);

	// twist is flipping in ballsocket conversion, flip it back
	bp->m_limits[ HK_LIMIT_TWIST ] = m_inputLimits[ HK_LIMIT_TWIST ];
	bp->m_limits[ HK_LIMIT_TWIST ].m_limit_min = -m_inputLimits[ HK_LIMIT_TWIST] .m_limit_max;
	bp->m_limits[ HK_LIMIT_TWIST ].m_limit_max = -m_inputLimits[ HK_LIMIT_TWIST] .m_limit_min;
	
	bp->m_limits[ HK_LIMIT_CONE ] = m_inputLimits[ HK_LIMIT_CONE ];
	bp->m_limits[ HK_LIMIT_PLANES ] = m_inputLimits[ HK_LIMIT_PLANES ];
	// -------------------------------------------------------------------

	bp->m_strength = m_strength;
	bp->m_tau = m_tau;
	bp->m_constrainTranslation = m_constrainTranslation;
	bp->m_axisMap[0] = m_axisMap[0];
	bp->m_axisMap[1] = m_axisMap[1];
	bp->m_axisMap[2] = m_axisMap[2];
}

void hk_Ragdoll_Constraint::update_transforms( const hk_Transform &os_ks_0, const hk_Transform &os_ks_1 )
{
	// HACKHACK: UNDO the coordinate remapping done by initialize_from_limited_ball_socket_bp
	hk_Rotation m0 = m_transform_os_ks[0];
	hk_Rotation m1 = m_transform_os_ks[1];

	m_transform_os_ks[0].get_column(0) = os_ks_0.get_column(m_axisMap[HK_LIMIT_TWIST]);
	m_transform_os_ks[1].get_column(0) = os_ks_1.get_column(m_axisMap[HK_LIMIT_TWIST]);
	m_transform_os_ks[0].get_column(1) = os_ks_0.get_column(m_axisMap[HK_LIMIT_PLANES]);
	m_transform_os_ks[1].get_column(1) = os_ks_1.get_column(m_axisMap[HK_LIMIT_PLANES]);
	m_transform_os_ks[0].get_column(2) = os_ks_0.get_column(m_axisMap[HK_LIMIT_CONE]);
	m_transform_os_ks[1].get_column(2) = os_ks_1.get_column(m_axisMap[HK_LIMIT_CONE]);
}

void hk_Ragdoll_Constraint::update_friction( float friction )
{
	for ( int i = 0; i < 3; i++ )
	{
		m_limits[i].set_friction( friction );
		m_inputLimits[i].set_friction( friction );
	}
}

hk_Ragdoll_Constraint::hk_Ragdoll_Constraint(
		hk_Environment *env,
		const hk_Ragdoll_Constraint_BP *bp,
		hk_Rigid_Body* a,
		hk_Rigid_Body* b )
	: hk_Constraint( env, a, b, HK_PRIORITY_LOCAL_CONSTRAINT)
{	
	init_ragdoll_constraint(bp, HK_NULL);
}


hk_Ragdoll_Constraint::hk_Ragdoll_Constraint( 
		hk_Local_Constraint_System* constraint_system,
		const hk_Ragdoll_Constraint_BP* bp,
		hk_Rigid_Body* a ,
		hk_Rigid_Body* b )
	: hk_Constraint( constraint_system, a, b,
			HK_PRIORITY_LOCAL_CONSTRAINT,
			HK_NEXT_MULTIPLE_OF(16,sizeof(hk_Ragdoll_Constraint_Work)))
{
	init_ragdoll_constraint(bp, constraint_system);
}


int hk_Ragdoll_Constraint::get_vmq_storage_size()
{
	return HK_NEXT_MULTIPLE_OF(16, sizeof(hk_Ragdoll_Constraint_Work));
}

/********************************************************************************
 * Common function between setup_ang_step and step_constraint
 */

DLL_IMPORT CLinkedMiniProfiler *g_pPhysicsMiniProfilers;
//CLinkedMiniProfiler g_mp_apply_angular_part("apply_angular_part",&g_pPhysicsMiniProfilers);
//CLinkedMiniProfiler g_mp_apply_angular_part2("apply_angular_part2",&g_pPhysicsMiniProfilers);
//CLinkedMiniProfiler g_mp_apply_angular_part3("apply_angular_part3",&g_pPhysicsMiniProfilers);

// XBox unoptimized version: 4k-5k ticks, mob scenario: peak of 2ms/1200 calls
// 2200 ticks after folding
// 1150-1200 after vectorizing and doing lots of stuff  [2008-08-01]
// 1050 ticks * 1500 calls [2008-08-03] after inlining stuff
// 1000 ticks [2008-08-14] after removing float params (probably saving 1 LHS)
void hk_Ragdoll_Constraint::apply_angular_part( hk_PSI_Info &pi, hk_Ragdoll_Constraint_Work& work )
{
	//CMiniProfilerGuard mpguard(&g_mp_apply_angular_part);
	hk_Rigid_Body* b0 = get_rigid_body(0);
	hk_Rigid_Body* b1 = get_rigid_body(1);

	fltx4 tau_and_strength_factors = work.tau_strength_X_twist_factors;
	
	{
		//CMiniProfilerGuard mpg(&g_mp_apply_angular_part1);
		// 730 ticks
		// twist first
		hk_Constraint_Limit_Util::do_angular_limit( pi,
			work.query_engine_angle_twist, b0, work.twist_axis_ws,
			SplatXSIMD(work.joint_angles), b1,
			m_limits[ HK_LIMIT_TWIST], MulSIMD(tau_and_strength_factors, SplatWSIMD(tau_and_strength_factors)));
	}

	{
		//CMiniProfilerGuard mpg(&g_mp_apply_angular_part2);
		// T: 700 ticks	on average
		// planar parts

		HK_CHECK_ALIGNED(&work.plane_Axis_Ref_ws);
		hk_Constraint_Limit_Util::do_angular_plane_limit(pi,
			work.query_engine_angle_planes, b0, b1, work.twist_axis_Att_ws, work.plane_Axis_Ref_ws,
			SplatZSIMD(work.joint_angles), m_limits[HK_LIMIT_PLANES], tau_and_strength_factors);
	}

	{ // 620 ticks
		//CMiniProfilerGuard mpg(&g_mp_apply_angular_part3);
		HK_CHECK_ALIGNED(&work.twist_axis_Att_ws);
		hk_Constraint_Limit_Util::do_angular_plane_limit(pi,
			work.query_engine_angle_cone, b0, b1, work.twist_axis_Att_ws, work.twist_axis_Ref_ws,
			SplatYSIMD(work.joint_angles), m_limits[HK_LIMIT_CONE], tau_and_strength_factors);
	}
}




/********************************************************************************
 * SETUP AND STEP
 */


DLL_IMPORT CLinkedMiniProfiler *g_pPhysicsMiniProfilers;
/*CLinkedMiniProfiler g_mp_ragdoll_setup("ragdoll_setup", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_setupA("ragdoll_setupA", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_setupL("ragdoll_setupL", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_step("ragdoll_step", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_setupA1("ragdoll_setupA1", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_setupA2("ragdoll_setupA2", &g_pPhysicsMiniProfilers);
CLinkedMiniProfiler g_mp_ragdoll_setupA3("ragdoll_setupA3", &g_pPhysicsMiniProfilers);*/



fltx4 g_sc_tan_pi_8 = {0.4142135623731f,0.4142135623731f,0.4142135623731f,0.4142135623731f};
//fltx4 g_scTermArcTanR3 = {-0.29917900736777764f,-0.29917900736777764f,-0.29917900736777764f,-0.29917900736777764f};
//fltx4 g_scTermArcTanR1 = {0.9987902064496417,0.9987902064496417,0.9987902064496417,0.9987902064496417};

fltx4 g_scTermArcTanR5 = {0.16591104661961664f,0.16591104661961664f,0.16591104661961664f,0.16591104661961664f};
fltx4 g_scTermArcTanR3 = {-0.33080793282460347f,-0.33080793282460347f,-0.33080793282460347f,-0.33080793282460347f};
fltx4 g_scTermArcTanR1 = {0.9999530714539839f,0.9999530714539839f,0.9999530714539839f,0.9999530714539839f};
fltx4 g_scPi = {3.1415926535897932f,3.1415926535897932f,3.1415926535897932f,3.1415926535897932f};
fltx4 g_scPiDiv2 = {1.5707963267948966f,1.5707963267948966f,1.5707963267948966f,1.5707963267948966f};
fltx4 g_scPiDiv4 = {0.7853981633974483f,0.7853981633974483f,0.7853981633974483f,0.7853981633974483f};


// arctan2 with full range, max error 8.3e-6f
// ArcTan2SIMD has 1.7e-7f error (50 times better), but appears to be 1.5 times slower (in latency)... I'm not sure which is better, it'll only save up to 30mcs, probably less
fltx4 ArcTan2Alt(fltx4 f4Y, fltx4 f4X)
{
	fltx4 maskSign = LoadAlignedSIMD((const float*)g_SIMD_signmask);

	fltx4 f4AbsX = AndNotSIMD(maskSign, f4X), f4AbsY = AndNotSIMD(maskSign, f4Y);
	bi32x4 isUpper = CmpGtSIMD(f4AbsY, f4AbsX);
	fltx4 f4Minor = MaskedAssign(isUpper, f4AbsX, f4AbsY);
	fltx4 f4Major = MaskedAssign(isUpper, f4AbsY, f4AbsX);
	bi32x4 notDegraded = CmpGtSIMD(f4Major, Four_Epsilons);
	fltx4 f4Ratio = AndSIMD(MulSIMD(f4Minor, ReciprocalSIMD(f4Major)), notDegraded);
	fltx4 f4Diag = MulSIMD(SubSIMD(f4AbsY, f4AbsX), ReciprocalSIMD(AddSIMD(f4AbsX, f4AbsY)));
	bi32x4 isDiagBetter = AndSIMD(CmpLtSIMD(AndNotSIMD(maskSign, f4Diag), f4Ratio), notDegraded);
	f4Ratio = MaskedAssign(isDiagBetter, f4Diag, f4Ratio);

	// now we decided what value to use to compute atan, let's compute it!
	Assert(IsAllGreaterThan(g_sc_tan_pi_8, AndNotSIMD(maskSign, f4Ratio)));

	// the formulas that approximate arctan best on the interval (-pi/8; +pi/8) are:
	// 0.9987902064496417 r - 0.29917900736777764 r^3                                 error < 0.000246797
	// 0.9999530714539839 r - 0.33080793282460347 r^3 + 0.16591104661961664 r^5		  error < 0.00000825086

	fltx4 f4x2 = MulSIMD(f4Ratio, f4Ratio);
	fltx4 f4Approximation = MaddSIMD(f4x2, g_scTermArcTanR5, g_scTermArcTanR3); // k3 + k5 r^2
	f4Approximation = MaddSIMD(f4x2,f4Approximation,g_scTermArcTanR1); // k1 + (k3 + k5 r^2)r^2 = k1 + k3 r^2 + k5 r^4
	f4Approximation = MulSIMD(f4Approximation,f4Ratio); // final approximation

	// now compute the bias angle within the quadrant:
	// diagonal: pi/4 + x
	// upper:    pi/2 - x
	// lower:           x

	fltx4 f4Approximation2 = MaskedAssign(isUpper, SubSIMD(g_scPiDiv2,f4Approximation), f4Approximation);
	f4Approximation2 = MaskedAssign(isDiagBetter, AddSIMD(g_scPiDiv4, f4Approximation), f4Approximation2);

	// now extract quadrant information:
	// +x +y :        a
	// -x +y : pi   - a
	// +x -y :      - a
	// -x -y :-pi   + a

	fltx4 f4BigBias = AndSIMD(CmpLtSIMD(f4X,Four_Zeros), OrSIMD(g_scPi,AndSIMD(f4Y,maskSign)));
	fltx4 f4Approximation3 = XorSIMD(AndSIMD(XorSIMD(f4X,f4Y), maskSign), f4Approximation2);
	return AddSIMD(f4Approximation3, f4BigBias);
}


bool IsSimilar3(const fltx4 &a, const fltx4 &b, float threshold = 1e-5f)
{
	return IsAllGreaterThan(ReplicateX4(threshold), fabs(SubSIMD(SetWToZeroSIMD(a), SetWToZeroSIMD(b))));
}

bool IsSimilar3(const fltx4 &a, const hk_Vector3 &b, float threshold = 1e-5f)
{
	return IsSimilar3(a, LoadUnaligned3SIMD(&b.x), threshold);
}

fltx4 g_f4_111half = {1,1,1,0.5f};


// 9000 ticks * 300-400 calls  [2008-08-03] 0.8-1.1 ms
// 5500 ticks * 300-400 calls  [2008-08-15] after full vectorization and folding
int	hk_Ragdoll_Constraint::setup_and_step_constraint(
		hk_PSI_Info& pi, void *__restrict mem,
		hk_real tau_factor, hk_real strength_factor )
{
	//CMiniProfilerGuard mpguard(&g_mp_ragdoll_setup);
	union
	{
		fltx4 f4;
		float f1[4];
	} tau_strength_X_twist_factors;
	tau_strength_X_twist_factors.f1[0] = tau_factor;
	tau_strength_X_twist_factors.f1[1] = strength_factor;

	hk_Ragdoll_Constraint_Work& work = *new (mem) hk_Ragdoll_Constraint_Work;
	work.uninitialize(); // mark as uninitialized 
	hk_Rigid_Body* b0 = get_rigid_body(0), *b1 = get_rigid_body(1);
	hk_Rigid_Body_Core *core0 = b0->get_rigid_body_core(), *core1 = b1->get_rigid_body_core();

	const hk_Transform_sse_t t0 = b0->get_cached_transform_sse();
	const hk_Transform_sse_t t1 = b1->get_cached_transform_sse();
	
	{ // setup and step ANGULAR PARTS
		//CMiniProfilerGuard mpguardA(&g_mp_ragdoll_setupA);
		// get the body joint axes, if specified
		fltx4 twist_axis_Ref_ws = TransformVector( SetWToZeroSIMD (m_transform_os_ks[0].get_column_sse(0)), t0);
		fltx4 plane_Axis_Ref_ws = TransformVector( SetWToZeroSIMD (m_transform_os_ks[0].get_column_sse(2)), t0);
		fltx4 twist_axis_Att_ws = TransformVector( SetWToZeroSIMD (m_transform_os_ks[1].get_column_sse(0)), t1);

		work.twist_axis_Ref_ws = twist_axis_Ref_ws;
		work.plane_Axis_Ref_ws = plane_Axis_Ref_ws;
		work.twist_axis_Att_ws = twist_axis_Att_ws;

		// get the relative joint axes and angles
		 // twist setup
			fltx4 twist_axis_ws = AddSIMD(twist_axis_Ref_ws, twist_axis_Att_ws);
			fltx4 length_sqr = Dot3SIMD(twist_axis_ws, twist_axis_ws);
			fltx4 length_inv = ReciprocalSqrtSIMD(length_sqr);
			HK_ASSERT(IsFinite(SubFloat(length_inv,0)));

			twist_axis_ws = MulSIMD(MulSIMD(length_inv, g_f4_111half), SetWSIMD(twist_axis_ws, length_sqr));
			tau_strength_X_twist_factors.f4 = SetWSIMD(tau_strength_X_twist_factors.f4, twist_axis_ws);

			fltx4 m_ws_us_x = twist_axis_ws;
			fltx4 m_ws_us_y = Normalized3SIMD(CrossSIMD( twist_axis_ws, plane_Axis_Ref_ws ));
			fltx4 m_ws_us_z = CrossSIMD ( m_ws_us_y, m_ws_us_x );

			fltx4 perp_axes_Att_ws = TransformVector( m_transform_os_ks[1].get_column_sse(2), t1 );

			work.twist_axis_ws = twist_axis_ws;
			work.tau_strength_X_twist_factors = tau_strength_X_twist_factors.f4;

			fltx4 scAtan = ArcTan2Alt( Dot3SIMD(m_ws_us_y,perp_axes_Att_ws), Dot3SIMD(m_ws_us_z,perp_axes_Att_ws));
		
		// planes setup
		fltx4 joint_angles/*( HK_LIMIT_CONE == 1) */  = Dot3SIMD(twist_axis_Ref_ws, twist_axis_Att_ws );
		joint_angles/*( HK_LIMIT_PLANES == 2 )*/ = SetZSIMD(joint_angles,Dot3SIMD(plane_Axis_Ref_ws, twist_axis_Att_ws ));
		joint_angles/*( HK_LIMIT_TWIST == 0)*/ = SetXSIMD(joint_angles, NegSIMD(scAtan));

		work.joint_angles = joint_angles;

		this->apply_angular_part(pi, work);
	}

	if ( m_constrainTranslation )
	{	/* setup and step LINEAR PART */
		//CMiniProfilerGuard mpguardL(&g_mp_ragdoll_setupL);
		hk_Linear_Query &query_engine = work.query_engine_linear;

		fltx4 position_ws[2];
		position_ws[0] = TransformPoint( m_transform_os_ks[0].get_translation_sse(), t0 );
		position_ws[1] = TransformPoint( m_transform_os_ks[1].get_translation_sse(), t1 );

		fltx4 dir = SubSIMD( position_ws[1], position_ws[0] );
		work.dir = dir;

		if ( get_constraint_system() )
		{
			get_constraint_system()->report_square_error( Dot3SIMD(dir,dir) );
		}

		fltx4 mcr_0 = SubSIMD( position_ws[0], b0->get_center_of_mass_sse());
		fltx4 mcr_1 = SubSIMD( position_ws[1], b1->get_center_of_mass_sse());

		fltx4 approaching_velocity = query_engine.initialize(core0, core1, mcr_0, mcr_1);

		fltx4 delta_dist_3 = MaddSIMD(
				SplatXSIMD(MulSIMD(MulSIMD(tau_strength_X_twist_factors.f4, LoadUnalignedFloatSIMD(&m_tau)), pi.get_inv_delta_time_sse_f1())),
				dir,
				NegSIMD(MulSIMD(MulSIMD(SplatXSIMD(LoadUnalignedFloatSIMD(&m_strength)), SplatYSIMD(tau_strength_X_twist_factors.f4)), approaching_velocity))
			);

		const hk_Rotation_sse_t &mass_matrix = query_engine.m_mass_matrix;
		fltx4 impulse3 = TransformVector(delta_dist_3, mass_matrix);
		HK_ASSERT(fabs(SubFloat(impulse3,0)) < 1e5f && fabs(SubFloat(impulse3,1)) < 1e5f && fabs(SubFloat(impulse3,2)) < 1e5f);

		query_engine.apply_impulse3( core0, core1, impulse3 );
	}

	return HK_NEXT_MULTIPLE_OF(16, sizeof(hk_Ragdoll_Constraint_Work));
}

/********************************************************************************
 * STEP
 */
// 1450 ticks * 1200 calls [2008-08-03]  .55 ms

void hk_Ragdoll_Constraint::step_constraint( hk_PSI_Info& pi, void *mem, hk_real tau_factor, hk_real strength_factor )
{
	//CMiniProfilerGuard mpguard(&g_mp_ragdoll_step);
	hk_Rigid_Body *b0 = get_rigid_body(0), *b1 = get_rigid_body(1);
	hk_Rigid_Body_Core *core0 = b0->get_rigid_body_core(), *core1 = b1->get_rigid_body_core();
	hk_Ragdoll_Constraint_Work& work = *(hk_Ragdoll_Constraint_Work*)mem;

	fltx4 tau_strength_X_twist_factors = SetWSIMD(LoadFloatsSIMD(tau_factor, strength_factor, 1e+20f), work.twist_axis_ws);
	work.tau_strength_X_twist_factors = tau_strength_X_twist_factors;

	this->apply_angular_part(pi, work );

	if ( m_constrainTranslation )
	{ /* step LINEAR */
		hk_Linear_Query &query_engine = work.query_engine_linear;
		fltx4 impulse3;
		{
			// 680 ticks before vectorization, 260 ticks after (gross; net: 630/210)
			//CMiniProfilerGuard mpguard(&g_mp_step_constraint1);
			HK_ASSERT(0 == (uintp(&work.dir) & 0xF));
			fltx4 vfDir = SetWToZeroSIMD(work.dir);

			//query_engine.validate_linear();
			fltx4 vfApproachingVelocity = query_engine.get_updated_velocities_linear_only(core0,core1);
			
			fltx4 delta_dist_3 = MsubSIMD ( MulSIMD(SplatYSIMD(tau_strength_X_twist_factors), SplatXSIMD(LoadUnalignedFloatSIMD(&m_strength))), vfApproachingVelocity,
				                            MulSIMD ( SplatXSIMD(MulSIMD(MulSIMD(tau_strength_X_twist_factors, LoadUnalignedFloatSIMD(&m_tau)), pi.get_inv_delta_time_sse_f1()) ) , vfDir ) );
			//hk_Preallocated_Dense_Vector delta (delta_dist_3.get_real_pointer(), 3, 4);

			impulse3 = TransformVector(delta_dist_3, query_engine.m_mass_matrix);

			HK_ASSERT(fabs(SubFloat(impulse3,0)) < 1e5f && fabs(SubFloat(impulse3,1)) < 1e5f && fabs(SubFloat(impulse3,2)) < 1e5f);

			//CMiniProfilerGuard mpguard(&g_mp_step_constraint2);
			query_engine.apply_impulse3( core0,core1, impulse3);
		}
	}

}

/****************************************************************
 * Apply constraint only once
 */

void hk_Ragdoll_Constraint::apply_effector_PSI( hk_PSI_Info& pi )
{
#ifdef _X360
	void *temp = stackalloc(sizeof(hk_Ragdoll_Constraint_Work) + 256);
	void *work = (void*)((uint32(temp) + 0x7F) & ~0x7F);
	__dcbz(0,work); // zero out the cache line to avoid pulling it from RAM
#else
	hk_Ragdoll_Constraint_Work rcw;
	void *work = &rcw;
#endif
	hk_Ragdoll_Constraint::setup_and_step_constraint( pi,work, 1.0f, 1.0f );
	stackfree(temp);
}

// HAVOK DO NOT EDIT

 
