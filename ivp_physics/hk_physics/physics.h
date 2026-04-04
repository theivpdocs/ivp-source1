#ifndef IVP_PHYSICS_PHYSICS_H
#define IVP_PHYSICS_PHYSICS_H

#include <hk_base/base.h>
#include <hk_math/vecmath.h>
#include <hk_math/densematrix.h>

#include <hk_physics/constraint/constraint_limit.h>

#include <ivp_physics.hxx>
#include <ivu_matrix_macros.hxx>
#include <ivp_controller.hxx>

#include <hk_physics/types/types.h>
#include <hk_physics/core/vm_query.h>


// NOTE: This has to be the last file included! (turned off below, since this is a header)
#include "tier0/memdbgon.h"
#include "tier0/miniprofiler.h"
#include "mathlib/ssemath.h"


class hk_Rigid_Body;

typedef IVP_CONTROLLER_PRIORITY hk_effector_priority;
#define HK_PRIORITY_LOCAL_CONSTRAINT_SYSTEM IVP_CP_CONSTRAINTS
#define HK_PRIORITY_LOCAL_CONSTRAINT IVP_CP_CONSTRAINTS
#define HK_PRIORITY_NONE			IVP_CP_NONE
class hk_Environment : public IVP_Environment
{
public:
	hk_Environment(const IVP_Environment &env):IVP_Environment(env){}

};

class hk_Rigid_Body: public IVP_Real_Object
{
public:
	hk_Rigid_Body(const IVP_Real_Object &real):IVP_Real_Object(real) {}

	/**************************************************************************************
	 *	Section:	    havana	
	 *	Description:	Havana compatibility functions
	 **************************************************************************************/
	inline const hk_Vector3 get_center_of_mass(){
		 return hk_Vector3(&get_core()->get_position_PSI()->k[0]); 
	}

	inline const fltx4 get_center_of_mass_sse()const{
		return LoadAlignedSIMD(get_core()->get_position_PSI()->k);
	}

	inline hk_Transform get_transform_next_PSI( hk_real deltaTime )
	{
		IVP_U_Matrix next_m_world_f_core;
		IVP_U_Quat q_core_f_core;
		IVP_U_Quat q_next_PSI;

		q_core_f_core.set_fast_multiple_with_clip( &this->get_core()->rot_speed,deltaTime );

		q_next_PSI.inline_set_mult_quat( &this->get_core()->q_world_f_core_next_psi, &q_core_f_core);
		q_next_PSI.fast_normize_quat();

		q_next_PSI.set_matrix( &next_m_world_f_core );

		next_m_world_f_core.get_position()->add_multiple( this->get_core()->get_m_world_f_core_PSI()->get_position(), &this->get_core()->speed, deltaTime );

		hk_Transform t;
		if ( !this->flags.shift_core_f_object_is_zero )
		{
			next_m_world_f_core.vmult4( this->get_shift_core_f_object(), &next_m_world_f_core.vv );
		}
		next_m_world_f_core.get_4x4_column_major( (hk_real *)&t );

		return t;
	}

	inline hk_Transform get_cached_transform()
	{
		hk_Transform t;
		if ( this->flags.shift_core_f_object_is_zero )
		{
			this->get_core()->get_m_world_f_core_PSI()->get_4x4_column_major( (hk_real *)&t );
		}
		else
		{
			IVP_U_Matrix coreShiftMatrix;
			coreShiftMatrix.set_matrix( this->get_core()->get_m_world_f_core_PSI() );
			coreShiftMatrix.vmult4( this->get_shift_core_f_object(), &coreShiftMatrix.vv );
			coreShiftMatrix.get_4x4_column_major( (hk_real *)&t );
		}
		return t;
	}


	inline hk_Transform_sse_t get_cached_transform_sse()
	{
		hk_Transform_sse_t t;
		const IVP_U_Matrix *core_psi = this->get_core()->get_m_world_f_core_PSI();
		t.LoadFromIVP_U_Matrix(core_psi);
		if ( !this->flags.shift_core_f_object_is_zero )
		{
			t.t = TransformPoint(this->get_shift_core_f_object_sse(), t);
		}
		return t;
	}


	class hk_Rigid_Body_Core *get_rigid_body_core()
	{
		return (hk_Rigid_Body_Core *)this->get_core();
	}

	inline float get_mass() { return this->get_core()->get_mass(); }
};

#define HK_TRANSFORM_TO_CORE_SPACE(body, vec) body->get_core()->get_m_world_f_core_PSI()->inline_vimult3((IVP_U_Float_Point *)&vec, (IVP_U_Float_Point *)&vec);
//#define HK_TRANSFORM_TO_CORE_SPACE(body, vec) vec.set_zero();

class hk_Dense_Matrix;


class hk_Single_Rigid_Body_CFAD
{
public:
    hk_Vector3 m_delta_spin; // based on a unit push
};


class hk_Rigid_Body_Core: protected IVP_Core 
{
public:
	hk_Rigid_Body_Core(const IVP_Core &core): IVP_Core(core) {} 

	inline  hk_bool is_moveable() { return (physical_unmoveable || pinned) ? false : true; }
	inline unsigned is_not_moveable() {return physical_unmoveable | pinned;}

	hk_Vector3 &_get_spin()
	{
		return *(hk_Vector3*)&rot_speed;
	}

	hk_Vector3 &_get_linear_velocity()
	{
		return *(hk_Vector3*)&speed;
	}

	const fltx4 _get_spin_sse()
	{
		HK_ASSERT((uintp(rot_speed.k) & 0xF) == 0);
		return LoadAlignedSIMD(rot_speed.k);
	}

	void add_spin_sse(fltx4 add_spin)
	{
		HK_CHECK(SubFloat(Length3SIMD(add_spin), 0) < 1e+5f);
		StoreAlignedSIMD(rot_speed.k, SetWToZeroSIMD(AddSIMD(add_spin, LoadAlignedSIMD(rot_speed.k))));
		HK_CHECK(IsFinite(_get_spin().x));
		HK_CHECK(IsFinite(_get_spin().y));
		HK_CHECK(IsFinite(_get_spin().z));
	}

	const fltx4 _get_linear_velocity_sse()
	{
		HK_ASSERT((uintp(speed.k) & 0xF) == 0);
		return LoadAlignedSIMD(&speed.k[0]);
	}

	void add_linear_velocity_sse(fltx4 add_speed)
	{
		StoreAlignedSIMD(&speed.k[0], SetWToZeroSIMD(AddSIMD(add_speed, LoadAlignedSIMD(&speed.k[0]))));
		HK_CHECK(IsFinite(_get_linear_velocity().x));
		HK_CHECK(IsFinite(_get_linear_velocity().y));
		HK_CHECK(IsFinite(_get_linear_velocity().z));
	}

	inline hk_real get_mass()
	{
		return IVP_Core::get_mass();
	}

	inline hk_real get_inv_mass()
	{
		return IVP_Core::get_inv_mass();
	}

	inline const fltx4 get_inv_mass_sse()const
	{
		return SplatWSIMD(_get_inv_body_inertia_sse());
	}

	inline const fltx4 _get_inv_body_inertia_sse()const
	{
		return LoadAlignedSIMD(IVP_Core::get_inv_rot_inertia()->k);
	}

	hk_Diagonal_Matrix &_get_inv_body_inertia()
	{
		return *(hk_Diagonal_Matrix *)get_inv_rot_inertia();
	}

	hk_Diagonal_Matrix &_get_body_inertia()
	{
		return *(hk_Diagonal_Matrix *)get_rot_inertia();
	}

	void add_to_mass_matrix_inv(	hk_Core_VMQ_Input &input,	hk_Dense_Matrix& matrix_out,	hk_real velocities_out[]);
	void add_to_mass_matrix_inv_setup_angular_only(hk_Core_VMQ_Input &input, hk_Dense_Matrix& matrix_out, hk_real velocities_out[])
	{
		if ( physical_unmoveable | pinned ) return;

		hk_Virtual_Mass_Query *mq_a = input.m_vmq;
		hk_Single_Rigid_Body_CFAD *ds_a = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;
		hk_real *vel = &velocities_out[0];
		HK_ASSERT(input.m_n_queries == 1 && mq_a->m_linear.length() < 1e-10f && mq_a->m_matrix_index == 0);

		hk_Vector3 angular = mq_a->m_angular;
		hk_real spin_projected_vel = angular.dot( _get_spin() );  // IPION

		hk_Vector3 delta_spin;
		delta_spin.set_mul3( _get_inv_body_inertia(), angular );
		ds_a->m_delta_spin = delta_spin;

		vel[0] +=  spin_projected_vel;

		hk_real spin_part = delta_spin.dot( angular );  // Note double dot will be faster on PS2
		*matrix_out.getRealPointer() +=  spin_part;
	}

	/*void add_to_mass_matrix_inv_angular_only(hk_Core_VMQ_Input &input, hk_Dense_Matrix& matrix_out, hk_real velocities_out[])
	{
		if ( physical_unmoveable | pinned ) return;
		HK_ASSERT(input.m_n_queries == 1 && mq_a->m_linear.length() < 1e-10f && mq_a->m_matrix_index == 0);

		velocities_out[0] +=  input.m_vmq->m_angular.dot( _get_spin() );
	}*/

	inline void add_to_velocities( hk_Core_VMQ_Input &input, hk_real velocities_out[])
	{
		int i = input.m_n_queries - 1;

		hk_Virtual_Mass_Query *mq_a = input.m_vmq;
		hk_real *vel = &velocities_out[0];

		do {
			hk_real spin_projected_vel =   mq_a->m_angular.dot( _get_spin() );
			hk_real linear_projected_vel = mq_a->m_linear.dot(_get_linear_velocity() );
			int i_dest_index = mq_a->m_matrix_index;

			vel[i_dest_index] +=  spin_projected_vel + linear_projected_vel; 

			mq_a ++;
		} while ( --i >= 0 );
	}

	inline fltx4 get_spin_projected_linear_only(hk_Core_VMQ_Input &input)
	{
		hk_Virtual_Mass_Query *mq = input.m_vmq;
		HK_ASSERT(0 == ((uintp(&mq[0].m_angular.x)|uintp(&mq[1].m_angular.x)|uintp(&mq[2].m_angular.x)) & 0xF));
		fltx4 vfSpin = _get_spin_sse();
		fltx4 vfAngularX = LoadAlignedSIMD(&mq[0].m_angular.x);
		fltx4 vfAngularY = LoadAlignedSIMD(&mq[1].m_angular.x);
		fltx4 vfAngularZ = LoadAlignedSIMD(&mq[2].m_angular.x);

		fltx4 x = Dot3SIMD(vfSpin, vfAngularX);
		fltx4 y = Dot3SIMD(vfSpin, vfAngularY);
		fltx4 z = Dot3SIMD(vfSpin, vfAngularZ);

		return SetZSIMD(SetYSIMD(x,y), z);
	}

	void apply_impulses( hk_Core_VMQ_Input &input, const hk_real impulse_strength[] );

	void apply_impulse3_spin( hk_Core_VMQ_Input &input, const fltx4 impulse3 );

	inline void apply_impulse_angular_only( hk_Core_VMQ_Input &input, hk_real impulse_strength )
	{
		if ( physical_unmoveable || pinned ) 
			return;
		HK_ASSERT(input.m_n_queries==1);
		hk_Single_Rigid_Body_CFAD * RESTRICT ds = (hk_Single_Rigid_Body_CFAD *)input.m_buffer;
		_get_spin().add_mul( impulse_strength, ds->m_delta_spin );
	}

	const IVP_U_Matrix *get_m_world_f_core_PSI()  { return &m_world_f_core_last_psi; };
};

typedef hk_Rigid_Body hk_Entity;

class hk_Rigid_Body_Binary_EF : public CAlignedNewDelete<16> {
protected:
	hk_Rigid_Body *m_entities[2];
	hk_Environment *m_environment;

protected:
	hk_Rigid_Body_Binary_EF( hk_Environment *, hk_Rigid_Body *, hk_Rigid_Body *, hk_effector_priority );
	~hk_Rigid_Body_Binary_EF(){

	}
	
public:
	virtual void get_effected_entities(hk_Array<hk_Entity*> &ent_out)
	{
		ent_out.add_element( m_entities[0] );
		ent_out.add_element( m_entities[1] );
	}

	inline hk_Environment *get_environment();
	inline hk_Rigid_Body	  *get_rigid_body(int i){
		return m_entities[i];
	}	
protected:
};



// this is the ipion interface for the local_constraint_system
class hk_Link_EF : public IVP_Controller_Dependent
{
    friend class IVP_Actuator_Manager;
protected:
	hk_Environment *m_environment;
public:
    //Controller Section
    IVP_U_Vector<IVP_Core> actuator_controlled_cores;
    IVP_U_Vector<IVP_Core> *get_associated_controlled_cores() { return &actuator_controlled_cores; };
    IVP_CONTROLLER_PRIORITY get_controller_priority() { return IVP_CP_CONSTRAINTS; };
	virtual const char *get_controller_name() { return "sys:constraint"; }

	virtual void apply_effector_PSI( class hk_PSI_Info& pi ) = 0;

	void do_simulation_controller(IVP_Event_Sim *es,IVP_U_Vector<IVP_Core> * /*core_list*/) 
	{
		apply_effector_PSI( *(hk_PSI_Info *)(es) );
	}

    hk_Link_EF(hk_Environment *env)
	{
			m_environment = env;
	}

    virtual void anchor_will_be_deleted_event(IVP_Anchor *del_anchor){ // when an object is deleted it sends events to its connected actuators
		delete this;
	}

    virtual void core_is_going_to_be_deleted_event(IVP_Core *my_core){
		delete this;
	}

    virtual ~hk_Link_EF(){
		;
	}

	inline hk_Environment *get_environment() const
	{
		return m_environment;
	}
};
class hk_Limited_Ball_Socket_BP *ivp_create_limited_ball_socket_bp(IVP_Template_Constraint *tmpl );
class hk_Constraint *ivp_create_ragdoll_constraint_from_local_constraint_system(class hk_Local_Constraint_System *, IVP_Template_Constraint * );


// Turn off memdbg macros (turned on up top) since this is a header
#include "tier0/memdbgoff.h"


#endif /*IVP_PHYSICS_PHYSICS_H*/
