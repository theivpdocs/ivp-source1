#ifndef HK_PHYSICS_LOCAL_CONSTRAINT_SYSTEM_DEPRECATED_H
#define HK_PHYSICS_LOCAL_CONSTRAINT_SYSTEM_DEPRECATED_H

#include <ivp/ivp_physics/hk_physics/constraint/local_constraint_system/local_constraint_system.h>

#if 0
class hk_Local_Constraint_System_BP;

// IVP_EXPORT_PUBLIC

class hk_Local_Constraint_System : public hk_Link_EF
{
public:
	hk_Local_Constraint_System( hk_Environment *, hk_Local_Constraint_System_BP* );
	//: creates a deactivated empty constraint system

	inline void *operator new( size_t nBytes )
	{
		return MemAlloc_AllocAligned ( nBytes, 16 );
	}

	inline void operator delete( void *pMem )
	{
		MemAlloc_FreeAligned ( pMem );
	}

	void activate();
	//: activates the constraint

	virtual ~hk_Local_Constraint_System();

//	inline hk_Environment *get_environment() const;
public:	// internal
	virtual void entity_deletion_event(hk_Entity *);

	void constraint_deletion_event( hk_Constraint * );

	virtual hk_effector_priority get_effector_priority(){
		return HK_PRIORITY_LOCAL_CONSTRAINT_SYSTEM;
	}

	void get_effected_entities(hk_Array<hk_Entity*> &ent_out);
		
	//virtual hk_real get_minimum_simulation_frequency(hk_Array<hk_Entity> *);

	void apply_effector_PSI(	hk_PSI_Info& );

	hk_real get_epsilon();
	//: get the epsilon which defines the softness of the constraint

	void write_to_blueprint( hk_Local_Constraint_System_BP * );

protected:
	friend class hk_Constraint;
	void add_constraint( hk_Constraint *, int storage_size);
	//: adds a constraint to the constraint system,
	//: Note: if the constraint is deactivated, than adding constraints is much faster


	void recalc_storage_size();
	int							m_n_iterations;
	int							m_size_of_all_vmq_storages;
	hk_Array<hk_Constraint *> 	m_constraints;
	hk_Array<hk_Rigid_Body*>	m_bodies;
};

#endif
#endif /* HK_PHYSICS_LOCAL_CONSTRAINT_SYSTEM_H */

