#ifndef HK_PHYSICS_VM_QUERY_BUILDER
#define HK_PHYSICS_VM_QUERY_BUILDER

#include <hk_math/densematrix.h>
#include <hk_math/dense_vector.h>
#include <hk_physics/core/vm_query_builder/mass_relative_vector3.h>
#include <hk_physics/core/vm_query.h>

// IVP_EXPORT_PUBLIC

#ifndef HK_TRANSFORM_TO_CORE_SPACE // for ipion compatibility
#	define HK_TRANSFORM_TO_CORE_SPACE(body,vector)
#endif

#define HK_MAX_IMPULSE 1e3

template <int N>
class hk_VMQ_Storage
{
	public:

		inline hk_VMQ_Storage() { }
		inline ~hk_VMQ_Storage(){ }

		inline void initialize()
		{
			m_dense_matrix.set_zero();
			clear_velocities();
		}

		inline void clear_velocities()
		{
			hk_Vector4* p = (hk_Vector4*) (&m_velocities[0]);
			for( int i= ((N-1)>>2); i>=0; p++, i--)
			{
				p->set_zero4();
			}
		}
		
		inline int length() { return N;		}

		inline hk_Dense_Matrix&	get_dense_matrix()
		{ return m_dense_matrix;	}

		inline hk_Fixed_Dense_Matrix<N>&	get_fixed_dense_matrix()
		{ return m_dense_matrix;	}

		inline hk_Cached_Force_Axis_Description* get_cfad_buffer_0()
		{ return (hk_Cached_Force_Axis_Description *)&m_buffer_0[0];		}

		inline hk_Cached_Force_Axis_Description* get_cfad_buffer_1()
		{ return (hk_Cached_Force_Axis_Description *)&m_buffer_1[0];		}

		inline hk_real *get_velocities() { return m_velocities;	}

		inline hk_Virtual_Mass_Query *get_vmq(int x)
		{ return (hk_Virtual_Mass_Query *)&m_impulse_info[x][0];	}

	protected:

		hk_real m_velocities[ HK_NEXT_MULTIPLE_OF(4,N) ];
		char m_buffer_0[ HK_MAX_SIZEOF_CACHED_FORCE_AXIS_DESCRIPTION * N];
		char m_buffer_1[ HK_MAX_SIZEOF_CACHED_FORCE_AXIS_DESCRIPTION * N];
		hk_real HK_ALIGNED_VARIABLE(m_impulse_info[2][sizeof( hk_Virtual_Mass_Query ) * N / sizeof( hk_real)],16);
		hk_Fixed_Dense_Matrix<N> m_dense_matrix;
};


// Note T is a storage class for hk_VM_Query_Builder
// see hk_VMQ_Storage_3 public elements for details
// 
enum hk_Body_Index
{
	HK_BODY_A = 0,
	HK_BODY_B = 1
};

enum hk_Axis_Index
{
	HK_X_DIRECTION = 0,
	HK_Y_DIRECTION = 1,
	HK_Z_DIRECTION = 2
};

template<class T>
class ALIGN16 hk_VM_Query_Builder
{
	public:

		inline hk_VM_Query_Builder(){}
		void uninitialize(int special_value = -1){m_dense_matrix_offset = special_value;}

		void begin(int size)
		{
			m_input[0].m_buffer = m_vmq_storage.get_cfad_buffer_0();
			m_input[1].m_buffer = m_vmq_storage.get_cfad_buffer_1();
			m_input[0].m_vmq = m_vmq_storage.get_vmq(0);
			m_input[1].m_vmq = m_vmq_storage.get_vmq(1);

			m_vmq_offset = 0;
			m_dense_matrix_offset = 0;

			m_vmq_storage.initialize();
		}


		inline T& get_vmq_storage()
		{
			return m_vmq_storage;
		}


		inline void begin_entries(int size) {}
		

		inline void add_angular(
				int index_offset,
				hk_Body_Index body_index,
				hk_Rigid_Body *rb,
				const hk_Vector3 &axis_ws,
				hk_real sign )
		{
			HK_ASSERT(	int(index_offset + m_vmq_offset/sizeof(hk_Virtual_Mass_Query)) < m_vmq_storage.length() );

			hk_Virtual_Mass_Query &vmq = *offset_vmq (m_vmq_storage.get_vmq(body_index), index_offset);
			vmq.m_linear.set_zero();
			vmq.m_angular.set_mul( sign, axis_ws );

			HK_TRANSFORM_TO_CORE_SPACE( rb, vmq.m_angular );

			vmq.m_matrix_index = m_dense_matrix_offset + index_offset;
		}


		inline void add_linear( int index_offset, hk_Body_Index body_index, hk_Rigid_Body *rb,
				const hk_Vector3 &position_ws, const hk_Vector3 &direction_ws, hk_real signum )
		{
			HK_ASSERT( int(index_offset + m_vmq_offset/sizeof(hk_Virtual_Mass_Query)) < m_vmq_storage.length() );

			hk_Virtual_Mass_Query &vmq = *offset_vmq (m_vmq_storage.get_vmq(body_index), index_offset);

			hk_Vector3 mass_center_relative; mass_center_relative.set_sub( position_ws, rb->get_center_of_mass() );

			vmq.m_linear.set_mul( signum, direction_ws);
			vmq.m_angular.set_cross( mass_center_relative, vmq.m_linear );
			HK_TRANSFORM_TO_CORE_SPACE( rb, vmq.m_angular );

			vmq.m_matrix_index = m_dense_matrix_offset + index_offset;
		}

		inline void add_linear( int index_offset, hk_Body_Index body_index, hk_Rigid_Body *rb,
				const hk_Mass_Relative_Vector3 &pos_rel, const hk_Vector3 &direction_ws, hk_real signum )
		{
			HK_ASSERT( int(index_offset + m_vmq_offset/sizeof(hk_Virtual_Mass_Query)) < m_vmq_storage.length() );

			hk_Virtual_Mass_Query &vmq = *offset_vmq (m_vmq_storage.get_vmq(body_index), index_offset);
			const hk_Vector3 &mass_center_relative = pos_rel.m_vector;

			vmq.m_linear.set_mul( signum, direction_ws);
			vmq.m_angular.set_cross( mass_center_relative, vmq.m_linear );
			HK_TRANSFORM_TO_CORE_SPACE( rb, vmq.m_angular );

			vmq.m_matrix_index = m_dense_matrix_offset + index_offset;
		}


		inline void add_linear_xyz( int index_offset, hk_Axis_Index axis,
				hk_Body_Index body_index, hk_Rigid_Body *rb,
				const hk_Mass_Relative_Vector3 &mass_center_relative, hk_real signum)
		{
			HK_ASSERT( int(index_offset + m_vmq_offset/sizeof(hk_Virtual_Mass_Query)) < m_vmq_storage.length() );

			hk_Virtual_Mass_Query &vmq = *offset_vmq (m_vmq_storage.get_vmq(body_index), index_offset);
			vmq.m_linear.set_zero();
			vmq.m_linear( axis ) = signum;

			const hk_Vector3 &mcr = mass_center_relative.m_vector;
#if 1
			if (axis == 0){			vmq.m_angular.set( 0.0f, signum * mcr.z, -mcr.y * signum  );   //A * r == a x r
			}else if ( axis == 1){	vmq.m_angular.set( -mcr.z * signum, 0.0f, mcr.x *signum );
			}else{					vmq.m_angular.set( mcr.y * signum, -mcr.x * signum, 0.0f   );
			}
#else
			vmq.m_angular.set_cross( mcr, vmq.m_linear );
#endif
			HK_TRANSFORM_TO_CORE_SPACE( rb, vmq.m_angular );
			/*
			{ // ipion check hack
				IVP_U_Float_Point dir_ws( vmq.m_linear(0), vmq.m_linear(1),vmq.m_linear(2) );
				IVP_U_Float_Point dir_cs;
				rb->get_core()->get_m_world_f_core_PSI()->vimult3( &dir_ws, &dir_cs );

				IVP_U_Float_Point pos_ws( mass_center_relative(0), mass_center_relative(1), mass_center_relative(2) );
				IVP_U_Float_Point pos_cs;
				rb->get_core()->get_m_world_f_core_PSI()->vimult3( &pos_ws, &pos_cs );
	
				IVP_U_Float_Point cross_cs;
				cross_cs.inline_calc_cross_product( &pos_cs, &dir_cs );
				ivp_message("hav %1.3f %1.3f %1.3f   ipion %1.3f %1.3f %1.3f\n", vmq.m_angular.x, vmq.m_angular.y, vmq.m_angular.z, cross_cs.k[0], cross_cs.k[1], cross_cs.k[2]);
			}
			// */

			vmq.m_matrix_index = m_dense_matrix_offset + index_offset;
		}


		inline void commit_entries(int size)
		{
			m_dense_matrix_offset += size;
			m_vmq_offset += size * sizeof( hk_Virtual_Mass_Query );
		}

		inline void commit(hk_Body_Index body_index, hk_Rigid_Body *rb)
		{
			m_input[0].m_n_queries = m_dense_matrix_offset;
			m_input[1].m_n_queries = m_dense_matrix_offset;
	
			hk_Rigid_Body_Core *core = rb->get_rigid_body_core();
			hk_Dense_Matrix &matrix = m_vmq_storage.get_dense_matrix();
			hk_real *velocities = m_vmq_storage.get_velocities();

			core->add_to_mass_matrix_inv( m_input[ body_index ],matrix, velocities);
		}

		inline void commit_setup_angular_only(hk_Body_Index body_index, hk_Rigid_Body *rb)
		{
			m_input[0].m_n_queries = m_dense_matrix_offset;
			m_input[1].m_n_queries = m_dense_matrix_offset;

			hk_Rigid_Body_Core *core = rb->get_rigid_body_core();
			hk_Dense_Matrix &matrix = m_vmq_storage.get_dense_matrix();
			hk_real *velocities = m_vmq_storage.get_velocities();

			core->add_to_mass_matrix_inv_setup_angular_only( m_input[ body_index ],matrix, velocities);
		}

		inline void commit_angular_only(hk_Body_Index body_index, hk_Rigid_Body *rb)
		{
			hk_Rigid_Body_Core *core = rb->get_rigid_body_core();
			hk_real *velocities = m_vmq_storage.get_velocities();

			velocities[0] += m_input[ body_index ].m_vmq->m_angular.dot( core->_get_spin() );
		}


		inline void clear_velocities(hk_Body_Index body_index, hk_Rigid_Body *rb)
		{
			m_vmq_storage.clear_velocities();
		}

		inline void update_velocities(hk_Body_Index body_index, hk_Rigid_Body *rb)
		{
			rb->get_rigid_body_core()->add_to_velocities(	m_input[ body_index ],
															m_vmq_storage.get_velocities());
		}

		inline fltx4 get_updated_velocities_linear_only(hk_Rigid_Body *rb0, hk_Rigid_Body *rb1)
		{
			hk_Rigid_Body_Core *core0 = rb0->get_rigid_body_core(), *core1 = rb1->get_rigid_body_core();
			return AddSIMD(AddSIMD(core0->get_spin_projected_linear_only(m_input[0]), core1->get_spin_projected_linear_only(m_input[1])),
				   SubSIMD(core0->_get_linear_velocity_sse(), core1->_get_linear_velocity_sse()));
		}

		inline void apply_impulses( hk_Body_Index body_index, hk_Rigid_Body *rb,
									const hk_real impulses[] )
		{
			HK_IF_CHECK (HK_FALSE)
			{
				for (int i = 0; i < m_dense_matrix_offset;i++)
				{
					HK_CHECK( impulses[i] < HK_MAX_IMPULSE );
				}
			}
			rb->get_rigid_body_core()->apply_impulses(	m_input[ body_index ],	impulses);
		}

		inline void apply_impulse3( hk_Rigid_Body *rb0, hk_Rigid_Body *rb1, const fltx4 impulse3 )
		{
			hk_Rigid_Body_Core *core0 = rb0->get_rigid_body_core(), *core1 = rb1->get_rigid_body_core();
			if ( core0->is_moveable() ) 
			{
				fltx4 invMass = core0->get_inv_mass_sse();
				core0->apply_impulse3_spin(m_input[0], impulse3);
				core0->add_linear_velocity_sse(MulSIMD(impulse3, invMass));
			}
			if ( core1->is_moveable() ) 
			{
				fltx4 invMass = core1->get_inv_mass_sse();
				core1->apply_impulse3_spin(m_input[1], impulse3);
				core1->add_linear_velocity_sse(NegSIMD(MulSIMD(impulse3, invMass)));
			}
		}

		inline void apply_impulse_angular_only( hk_Rigid_Body *b0, hk_Rigid_Body *b1, hk_real impulse )
		{
			HK_IF_CHECK (HK_FALSE)
			{
				HK_CHECK( impulse < HK_MAX_IMPULSE );
			}
			b0->get_rigid_body_core()->apply_impulse_angular_only( m_input[ HK_BODY_A ], impulse );
			b1->get_rigid_body_core()->apply_impulse_angular_only( m_input[ HK_BODY_B ], impulse );
		}

		bool operator != (const hk_VM_Query_Builder<T>&that)const
		{
			return /*m_vmq_storage != that.m_vmq_storage ||*/ m_input[0] != that.m_input[0] || m_input[1] != that.m_input[1] ||
				m_vmq_offset != that.m_vmq_offset || m_dense_matrix_offset != that.m_dense_matrix_offset;
		}

		int get_special_value()const {return m_dense_matrix_offset ;}

		void update_velocity_angular_only(hk_Rigid_Body * b0, hk_Rigid_Body * b1)
		{
			m_vmq_storage.get_velocities()[0] =
				m_input[ HK_BODY_A ].m_vmq->m_angular.dot( b0->get_rigid_body_core()->_get_spin() ) +
				m_input[ HK_BODY_B ].m_vmq->m_angular.dot( b1->get_rigid_body_core()->_get_spin() );
		}

		void validate_linear()
		{
#ifdef _DEBUG
			HK_ASSERT(m_input[0].m_n_queries == 3 && m_input[1].m_n_queries == 3);
			for(uint32 nBody = 0; nBody < 2; ++nBody)
			{
				hk_Virtual_Mass_Query *mq = m_input[nBody].m_vmq;
				for(uint32 i = 0; i < 3; ++i)
				{
					HK_ASSERT(mq[i].m_matrix_index == (int)i);
	
					hk_Vector3 linearError(0,0,0);
					linearError(i) = nBody ? -1.0f : 1.0f;
					linearError -= mq[i].m_linear;
					HK_ASSERT(linearError.length() < 1e-8f);
				}
			}
#endif
		}
	protected:

		T	m_vmq_storage;
		hk_Core_VMQ_Input m_input[2];
		unsigned int m_vmq_offset;
		int m_dense_matrix_offset;

		inline hk_Virtual_Mass_Query *offset_vmq( hk_Virtual_Mass_Query *base, int index )
		{
			return (hk_Virtual_Mass_Query *) ( ((char *)&base[index]) + m_vmq_offset );
		}
} ALIGN16_POST;


// Angular Plane Limit query
class ALIGN16 hk_APL_Query
{
public:
	fltx4 m_angular[2];
	fltx4 m_delta_spin[2];

	fltx4 /*m_velocities,*/ m_invVirtualMass, m_virtualMass; // scalars

	fltx4 m_maskLimit;

	enum StateEnum
	{
		kStateUninitialized,
		kStateReady,
		kStateIgnore
	};
	StateEnum m_state;

	void uninitialize()
	{
		m_state = kStateUninitialized;
	}

	inline fltx4 update_velocity_angular_only(hk_Rigid_Body_Core * core0, hk_Rigid_Body_Core *core1)
	{
		fltx4 velocities =
			AddSIMD(Dot3SIMD(m_angular[ HK_BODY_A ], core0->_get_spin_sse() ),
					Dot3SIMD(m_angular[ HK_BODY_B ], core1->_get_spin_sse() )
				   );
		//m_velocities = velocities;
		return velocities;
	}

	inline void apply_impulse_angular_only( hk_Rigid_Body_Core * core0, hk_Rigid_Body_Core *core1, fltx4 scImpulse )
	{
		core0->add_spin_sse( MulSIMD(m_delta_spin[ HK_BODY_A ], scImpulse) );
		core1->add_spin_sse( MulSIMD(m_delta_spin[ HK_BODY_B ], scImpulse) );
	}

	inline fltx4 initialize(hk_Rigid_Body_Core * core0, hk_Rigid_Body_Core * core1, fltx4 vfCross)
	{
		m_state = kStateReady;

		fltx4 vfAngular0 = VectorMultiply(vfCross, (const float*)core0->get_m_world_f_core_PSI());
		fltx4 vfAngular1 = VectorMultiply(NegSIMD(vfCross), (const float*)core1->get_m_world_f_core_PSI());
		m_angular[HK_BODY_A] = vfAngular0;
		m_angular[HK_BODY_B] = vfAngular1;

		fltx4 scVelocities = Four_Zeros, invVirtualMass = Four_Zeros;

		if ( core0->is_moveable() )
		{
			fltx4 scSpinProjectedVel = Dot3SIMD(vfAngular0, core0->_get_spin_sse() ); 

			fltx4 vfDeltaSpin0 = MulSIMD(core0->_get_inv_body_inertia_sse(), vfAngular0);
			m_delta_spin[HK_BODY_A] = vfDeltaSpin0;

			scVelocities = scSpinProjectedVel;
			invVirtualMass = Dot3SIMD(vfDeltaSpin0, vfAngular0);
		}
		else
			m_delta_spin[HK_BODY_A] = Four_Zeros;

		if ( core1->is_moveable() )
		{
			fltx4 scSpinProjectedVel = Dot3SIMD(vfAngular1, core1->_get_spin_sse() ); 

			fltx4 vfDeltaSpin1 = MulSIMD(core1->_get_inv_body_inertia_sse(), vfAngular1);
			m_delta_spin[HK_BODY_B] = vfDeltaSpin1;

			scVelocities = AddSIMD(scVelocities, scSpinProjectedVel);
			invVirtualMass = AddSIMD(invVirtualMass, Dot3SIMD(vfDeltaSpin1, vfAngular1) );
		}
		else
		{
			m_delta_spin[HK_BODY_B] = Four_Zeros;
		}

		//m_velocities = scVelocities;
		m_invVirtualMass = invVirtualMass;
		m_virtualMass = AndSIMD( ReciprocalSIMD( invVirtualMass ), CmpGtSIMD( invVirtualMass, Four_Epsilons ) );
		return scVelocities;
	}
} ALIGN16_POST;


class ALIGN16 hk_Linear_Query
{
public:
	hk_Rotation_sse_t m_angularT[2];
	hk_Rotation_sse_t m_delta_spin[2];

	hk_Rotation_sse_t m_mass_matrix;

	inline void uninitialize()
	{

	}
	//const float *m_core_xform[2];
	fltx4 initialize(hk_Rigid_Body_Core * core0, hk_Rigid_Body_Core * core1, fltx4 mcr_0, fltx4 mcr_1);

	inline fltx4 get_updated_velocities_linear_only(hk_Rigid_Body_Core *core0, hk_Rigid_Body_Core *core1)
	{
		fltx4 spin_proj_0 = TransformVectorAdd(core0->_get_spin_sse(), m_angularT[0], core0->_get_linear_velocity_sse());
		fltx4 spin_proj_1 = TransformVectorAdd(core1->_get_spin_sse(), m_angularT[1], NegSIMD(core1->_get_linear_velocity_sse()));
																														 
		return AddSIMD(spin_proj_0, spin_proj_1);
	}

	inline void apply_impulse3( hk_Rigid_Body_Core *core0, hk_Rigid_Body_Core *core1, const fltx4 f4Impulse )
	{
		if ( core0->is_moveable() ) 
		{
			fltx4 invInertia = core0->_get_inv_body_inertia_sse(), invMass = SplatWSIMD(invInertia);
			core0->add_spin_sse(TransformVector(f4Impulse, m_delta_spin[0]));
			core0->add_linear_velocity_sse(MulSIMD(f4Impulse, invMass));
		}
		if ( core1->is_moveable() ) 
		{
			fltx4 invInertia = core1->_get_inv_body_inertia_sse(), invMass = SplatWSIMD(invInertia);
			core1->add_spin_sse(TransformVector(f4Impulse, m_delta_spin[1]));
			core1->add_linear_velocity_sse(MulSIMD(NegSIMD(f4Impulse), invMass));
		}
	}


} ALIGN16_POST;









inline fltx4 hk_Linear_Query::initialize(hk_Rigid_Body_Core * core0, hk_Rigid_Body_Core * core1, fltx4 mcr_0, fltx4 mcr_1)
{
	//CMiniProfilerGuard mpguard(&g_mp_linear_query_initialize);
	// m_angular matrix is such that we do TransformVector(CrossSIMD(m_mcr[nBody], spin), core0->get_m_world_f_core_PSI())

	// m_linear is I for body 0 and -I for body 1
	// delta_spin matrix is _get_inv_body_inertia() * m_angular matrix

	// mass_matrix = Sum(M^-1 + R r* I^-1 r*^T R^T) for both bodies , where
	//       0  z -y
	// r* = -z  0  x
	//       y -x  0
	// 
	//

	hk_Rotation_sse_t inv_mass_matrix;
	inv_mass_matrix.LoadZeros();
	if(core0->is_not_moveable())
	{
		m_delta_spin[0].LoadZeros();
		m_angularT[0].LoadZeros();
	}
	else
	{
		FourVectors scMcr0;
		hk_Rotation_sse_t tmCore0, angular0;
		tmCore0.LoadAligned(core0->get_m_world_f_core_PSI());
		scMcr0.x = SplatXSIMD(mcr_0);
		scMcr0.y = SplatYSIMD(mcr_0);
		scMcr0.z = SplatZSIMD(mcr_0);
		angular0.x = MsubSIMD(scMcr0.y,tmCore0.z,MulSIMD(scMcr0.z,tmCore0.y));
		angular0.y = MsubSIMD(scMcr0.z,tmCore0.x,MulSIMD(scMcr0.x,tmCore0.z));
		angular0.z = MsubSIMD(scMcr0.x,tmCore0.y,MulSIMD(scMcr0.y,tmCore0.x));
		hk_Rotation_sse_t angular0T = GetTransposed(angular0);

		fltx4 invInertia = core0->_get_inv_body_inertia_sse();
		hk_Rotation_sse_t delta_spin = GetScaled(angular0, invInertia);
		inv_mass_matrix.AddMul(delta_spin, angular0T);
		inv_mass_matrix.AddDiagonal(SplatWSIMD(invInertia));
		m_angularT[0] = angular0T;
		m_delta_spin[0] = delta_spin;
	}

	if(core1->is_not_moveable())
	{
		m_delta_spin[1].LoadZeros();
		m_angularT[1].LoadZeros();
	}
	else
	{
		FourVectors scMcr1;
		hk_Rotation_sse_t tmCore1, angular1;
		tmCore1.LoadAligned(core1->get_m_world_f_core_PSI());
		scMcr1.x = SplatXSIMD(mcr_1);
		scMcr1.y = SplatYSIMD(mcr_1);
		scMcr1.z = SplatZSIMD(mcr_1);
		angular1.x = MsubSIMD(scMcr1.z,tmCore1.y,MulSIMD(scMcr1.y,tmCore1.z));
		angular1.y = MsubSIMD(scMcr1.x,tmCore1.z,MulSIMD(scMcr1.z,tmCore1.x));
		angular1.z = MsubSIMD(scMcr1.y,tmCore1.x,MulSIMD(scMcr1.x,tmCore1.y));
		hk_Rotation_sse_t angular1T = GetTransposed(angular1);

		fltx4 invInertia = core1->_get_inv_body_inertia_sse();
		hk_Rotation_sse_t delta_spin = GetScaled(angular1, invInertia);
		inv_mass_matrix.AddMul(delta_spin,angular1T); //  += TransformMatrix...
		inv_mass_matrix.AddDiagonal(SplatWSIMD(invInertia));
		m_angularT[1] = angular1T;
		m_delta_spin[1] = delta_spin;
	}

	m_mass_matrix = InvertSym3x3(inv_mass_matrix);
#ifdef _DEBUG
	hk_Rotation_sse_t testIdentity = TransformMatrix(inv_mass_matrix, m_mass_matrix);
	(void)testIdentity;
#endif

	fltx4 spin_proj_0 = TransformVectorAdd(core0->_get_spin_sse(), m_angularT[0], core0->_get_linear_velocity_sse());

	// instead of doing this:
	//fltx4 spin_proj_1 = TransformVectorAdd(core1->_get_spin_sse(), m_angularT[1], NegSIMD(core1->_get_linear_velocity_sse()));
	//return AddSIMD(spin_proj_0, spin_proj_1);
	// we'll do this:
	return TransformVectorAdd(core1->_get_spin_sse(), m_angularT[1], SubSIMD(spin_proj_0, core1->_get_linear_velocity_sse()));
}




/* Typical usage of this class :
 * 
 *	VMQB.begin();
 *	for ( xxx ){
 *		VMQB.begin_entry()
 *		VMQB.add_linear ( first_body.... )  or something else
 *		[VMQB.add_linear ( second_body ...  )  ] only if second body exists
 *		VMQB.commit_entry()
 *	}
 *  VMQB.commit(0, first_body, 1.0f)
 *  [VMQB.commit(1, second_body, -1.0f)] only if second body exists
 * 
  */

#endif /* HK_PHYSICS_VM_QUERY_BUILDER */

 
