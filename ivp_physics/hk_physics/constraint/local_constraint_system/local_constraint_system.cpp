#include <ivp_physics.hxx>
#include <ivp_template_constraint.hxx>

#include <hk_physics/physics.h>

#include <hk_physics/constraint/constraint.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system_bp.h>

#include <hk_physics/constraint/limited_ball_socket/limited_ball_socket_bp.h>
#include <hk_physics/constraint/limited_ball_socket/limited_ball_socket_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp_builder.h>
#include <ivp_anomaly_manager.hxx>

hk_Local_Constraint_System::hk_Local_Constraint_System( hk_Environment *env, hk_Local_Constraint_System_BP *bp )
	: hk_Link_EF(env)
{
	HK_CHECK_ALIGNED(&m_scErrorThisTick);
	m_size_of_all_vmq_storages = 0;
	m_is_active = false;
	m_scErrorThisTick = Four_Zeros;
	m_errorCount = 0;
	m_client_data = 0;
	m_n_iterations = bp->m_n_iterations + 2;
	m_errorTolerance = bp->m_errorTolerance;
	m_minErrorTicks = bp->m_minErrorTicks;
	m_needsSort = false;
	m_penetrationCount = 0;
}

hk_Local_Constraint_System::~hk_Local_Constraint_System()
{
	for ( hk_Array<hk_Constraint *>::iterator i = m_constraints.start();
			m_constraints.is_valid(i);
			i = m_constraints.next( i ) )
	{
		hk_Constraint *constraint = m_constraints.get_element(i);
		constraint->constraint_system_deleted_event( this );
	}

	if ( m_is_active )
	{
		m_environment->get_controller_manager()->remove_controller_from_environment(this,IVP_TRUE); //silently    
	}
}

void hk_Local_Constraint_System::write_to_blueprint( hk_Local_Constraint_System_BP *bp )
{
	bp->m_damp = 1.0f;
	bp->m_tau = 1.0f;
	bp->m_n_iterations = m_n_iterations - 2;
	bp->m_active = m_is_active;
	bp->m_minErrorTicks = m_minErrorTicks;
	bp->m_errorTolerance = m_errorTolerance;
}

//@@CB
void hk_Local_Constraint_System::entity_deletion_event(hk_Entity *entity)
{
	m_bodies.search_and_remove_element(entity);
	if ( !entity->get_core()->physical_unmoveable )
	{
		actuator_controlled_cores.remove(entity->get_core());
	}

//	HK_BREAK;
}


//@@CB
void hk_Local_Constraint_System::core_is_going_to_be_deleted_event(IVP_Core *my_core)
{
	hk_Rigid_Body* rigid_body;

	if( m_bodies.length() )
	{
		for ( hk_Array<hk_Rigid_Body *>::iterator i = m_bodies.start();
				m_bodies.is_valid(i);
				i = m_bodies.next( i ) )
		{
			rigid_body = m_bodies.get_element(i);

			if(rigid_body->get_core() == my_core)
			{
				this->entity_deletion_event(rigid_body);
			}
		}
	}
}


void hk_Local_Constraint_System::constraint_deletion_event( hk_Constraint *constraint )
{
	m_constraints.search_and_remove_element_sorted(constraint);
	if ( m_constraints.length() != 0)
	{
		recalc_storage_size();
	}
}


void hk_Local_Constraint_System::recalc_storage_size()
{
	m_size_of_all_vmq_storages = 0;
	for ( hk_Array<hk_Constraint *>::iterator i = m_constraints.start();
			m_constraints.is_valid(i);
			i = m_constraints.next( i ) )
	{
		m_size_of_all_vmq_storages += m_constraints.get_element(i)->get_vmq_storage_size();
	}
}


void hk_Local_Constraint_System::add_constraint( hk_Constraint * constraint, int storage_size)
{
	bool isActive = m_is_active;
	if ( isActive )
	{
		deactivate();
	}
	m_constraints.add_element( constraint );
	
	int i = 1;
	do 
	{
		hk_Rigid_Body *b = constraint->get_rigid_body(i);
		if ( m_bodies.index_of( b ) <0)
		{
			m_bodies.add_element(b);
			if ( !b->get_core()->physical_unmoveable )
			{
				actuator_controlled_cores.add( b->get_core());
			}
		}
	} while (--i>=0);

	// new constraint added, resort them before you step the constraints
	m_needsSort = true;

	if ( isActive )
	{
		activate();
	}
	m_size_of_all_vmq_storages += storage_size;	
}

void hk_Local_Constraint_System::activate()
{
	if ( !m_is_active && m_bodies.length() )
	{
	    m_environment->get_controller_manager()->announce_controller_to_environment(this);
		m_is_active = true;
	}
}

//@@CB
void hk_Local_Constraint_System::deactivate()
{
	if ( m_is_active && actuator_controlled_cores.len() )
	{
		m_environment->get_controller_manager()->remove_controller_from_environment(this, IVP_FALSE);
		m_is_active = false;
	}
}

//@@CB
void hk_Local_Constraint_System::deactivate_silently()
{
	if ( m_is_active && actuator_controlled_cores.len() )
	{
		m_is_active = false;
		m_environment->get_controller_manager()->remove_controller_from_environment(this, IVP_TRUE);
	}
}

void hk_Local_Constraint_System::get_effected_entities(hk_Array<hk_Entity*> &ent_out)
{
	for ( hk_Array<hk_Entity*>::iterator i = m_bodies.start();
			m_bodies.is_valid(i);
			i = m_bodies.next(i))
	{
		ent_out.add_element( m_bodies.get_element(i));
	}
}

void hk_Local_Constraint_System::get_constraints_in_system(hk_Array<hk_Constraint*> &constraint_out)
{
	for ( hk_Array<hk_Constraint*>::iterator i = m_constraints.start();
		m_constraints.is_valid(i);
		i = m_constraints.next(i))
	{
		constraint_out.add_element( m_constraints.get_element(i));
	}
}


//virtual hk_real get_minimum_simulation_frequency(hk_Array<hk_Entity> *);

// This sorts the constraints in the container.  Generally the constraints at the end of the list will be 
// more effective than the constraints at the beginning because of the solver order in apply_effector_PSI
// Because of this we generally want the constraints with fewer degrees of freedom to be solved last
// For now use the heuristic of moving all 0-dof constraints to the end to make sure they are satisfied most
void hk_Local_Constraint_System::sort_constraints()
{
	// push the fixed constraints to the end
	hk_Array<hk_Constraint *> list;
	// find 0 dof constraints
	for ( hk_Array<hk_Constraint *>::iterator i = m_constraints.start(); m_constraints.is_valid(i); i = m_constraints.next( i ) )
	{
		if ( m_constraints.element_at(i)->get_constraint_dof() == 0 )
		{
			list.add_element( m_constraints.element_at(i) );
		}
	}
	// remove them
	for ( hk_Array<hk_Constraint *>::iterator i = list.start(); list.is_valid(i); i = list.next( i ) )
	{
		m_constraints.search_and_remove_element( list.element_at(i) );
	}
	// re-insert at the end
	for ( hk_Array<hk_Constraint *>::iterator i = list.start(); list.is_valid(i); i = list.next( i ) )
	{
		m_constraints.add_element(list.element_at(i));
	}
}

void hk_Local_Constraint_System::solve_penetration( IVP_Real_Object *pivp0, IVP_Real_Object *pivp1 )
{
	if ( m_penetrationCount < NUM_PENETRATION_PAIRS )
	{
		hk_Rigid_Body *pHK0 = (hk_Rigid_Body *)pivp0;
		hk_Rigid_Body *pHK1 = (hk_Rigid_Body *)pivp1;
		m_penetrationPairs[m_penetrationCount].obj0 = m_bodies.index_of(pHK0);
		m_penetrationPairs[m_penetrationCount].obj1 = m_bodies.index_of(pHK1);
		HK_ASSERT(m_penetrationPairs[m_penetrationCount].obj0 >= 0);
		HK_ASSERT(m_penetrationPairs[m_penetrationCount].obj1 >= 0);
		if ( m_penetrationPairs[m_penetrationCount].obj0 >= 0 && m_penetrationPairs[m_penetrationCount].obj1 >= 0 )
		{
			m_penetrationCount++;
		}
	}
}

static float GetMoveableMass( IVP_Core *pCore )
{
	if ( pCore->pinned || pCore->physical_unmoveable )
		return 0.0f;
	return pCore->get_mass();
}

void hk_Local_Constraint_System::apply_effector_PSI( hk_PSI_Info& pi )
{
	if ( m_needsSort )
	{
		sort_constraints();
		m_needsSort = false;
	}

	// clear error flag
	m_scErrorThisTick = Four_Zeros;
	const int buffer_size = 150000;
	const int max_constraints = 1000;
	void *vmq_buffers[ max_constraints ];
	char buffer[buffer_size];  
	HK_ASSERT( m_size_of_all_vmq_storages < buffer_size );

	hk_real taus[] =  { 1.0f, 1.0f, 0.8f, 0.6f, 0.4f, 0.4f, 0.4f, 0.4f, 0.4f, 0.0f };
	hk_real damps[] = { 1.0f, 1.0f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.0f };
	//first do the setup
	{
		char *p_buffer = (char *)ALIGN_VALUE( (uintptr_t)buffer, 16 );
		for ( int i = 0; i < m_constraints.length(); i++ )
		{
			vmq_buffers[i] = p_buffer;
			int b_size = m_constraints.element_at(i)->setup_and_step_constraint( pi, p_buffer, 1.0f, 1.0f);
			p_buffer += b_size;
			HK_CHECK_ALIGNED(p_buffer);
		}
	}

	// do the steps
	for (int x = 0; x<m_n_iterations && taus[x]!=0; x++)	
	{ 
		for ( int i = m_constraints.length()-1; i >=0 ; i-- )
		{
			m_constraints.element_at(i)->step_constraint( pi, (void *)vmq_buffers[i],taus[x], damps[x]);
		}
		for ( int j = 0; j < m_constraints.length(); j++ )
		{
			m_constraints.element_at(j)->step_constraint( pi, (void *)vmq_buffers[j],taus[x], damps[x]);
		}
	}

	if ( m_penetrationCount )
	{
		IVP_DOUBLE d_time = m_environment->get_delta_PSI_time();
		IVP_DOUBLE grav = m_environment->get_gravity()->real_length();
		IVP_DOUBLE speedChange = (grav * 2.0f) * d_time;

		float totalMass = 0.0f;
		for ( int i = m_bodies.length(); --i >= 0; )
		{
			hk_Rigid_Body *pObj = m_bodies.element_at(i);
			if ( !pObj )
				continue;
			IVP_Core *core = pObj->get_core();
			totalMass += GetMoveableMass(core);
		}
		// these penetration solves must run after solving constraints so they are allowed to bypass those
		// solutions to get out of the penetration condition

		// NOTE: This is a copy of the simple penetration solver from the base anomaly manager
		// The anomaly manager already got this penetration and sent it to us to solve
		for ( int i = 0; i < m_penetrationCount; i++ )
		{
			hk_Rigid_Body *pObj0 = m_bodies.element_at(m_penetrationPairs[i].obj0);
			hk_Rigid_Body *pObj1 = m_bodies.element_at(m_penetrationPairs[i].obj1);
			IVP_Core *core0 = pObj0->get_core();
			IVP_Core *core1 = pObj1->get_core();
			const IVP_U_Matrix *m_world_f_core0 = core0->get_m_world_f_core_PSI();
			const IVP_U_Matrix *m_world_f_core1 = core1->get_m_world_f_core_PSI();

			IVP_U_Float_Point vec01;
			vec01.subtract( &m_world_f_core1->vv, &m_world_f_core0->vv);
			float deltaLength = vec01.real_length_plus_normize();
			if ( deltaLength <= 0.01 )
			{
				// if the objects are exactly on top of each other just push down X the axis
				vec01.set( 1, 0, 0 );
			}

			// scale by the ragdoll's total mass in case the penetration pair is underneath
			// the rest of the ragdoll
			IVP_U_Float_Point p0;
			p0.set_multiple(&vec01, speedChange * totalMass);

			if(IVP_MTIS_SIMULATED(core1->movement_state) && !core1->pinned)
			{
				pObj1->async_push_object_ws(&m_world_f_core0->vv, &p0);
				IVP_U_Float_Point rot_speed_object(d_time,0,0);
				pObj1->async_add_rot_speed_object_cs( &rot_speed_object);
			}
			if(IVP_MTIS_SIMULATED(core0->movement_state) && !core0->pinned)
			{
				p0.mult(-1.0f);
				pObj0->async_push_object_ws(&m_world_f_core0->vv, &p0);
				IVP_U_Float_Point rot_speed_object(-d_time,0,0);
				pObj0->async_add_rot_speed_object_cs( &rot_speed_object);
			}
		}
		m_penetrationCount = 0;
	}

	if ( m_fErrorThisTick > m_errorTolerance*m_errorTolerance )
	{
		if ( m_errorCount <= m_minErrorTicks )
		{
			m_errorCount++;
		}
	}
	else
	{
		m_errorCount = 0;
	}
}

hk_real hk_Local_Constraint_System::get_epsilon()
{
	return 0.2f;
}


void hk_Local_Constraint_System::report_square_error( float errorSq )
{
	if ( errorSq > m_fErrorThisTick )
	{
		m_fErrorThisTick = errorSq;
	}
}


void hk_Local_Constraint_System::report_square_error( fltx4 errorSq )
{
	m_scErrorThisTick = MaxSIMD(m_scErrorThisTick, errorSq);
}
