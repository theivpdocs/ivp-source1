// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

#include <ivp_physics.hxx>

#ifndef WIN32
#	 pragma implementation "ivp_phantom.hxx"
#endif
#include <ivp_phantom.hxx>

#include <ivp_mindist_intern.hxx>
#include <ivp_hull_manager.hxx>
#include <ivu_min_hash.hxx>

// NOTE: This has to be the last file included!
#include "tier0/memdbgon.h"


IVP_Template_Phantom::IVP_Template_Phantom()
{
	P_MEM_CLEAR(this);
	exit_policy_extra_radius = 0.5f;
	exit_policy_extra_time = 0.5f;
}

void IVP_Controller_Phantom::add_listener_phantom( IVP_Listener_Phantom *listener)
{
	listeners.add(listener);
}

void IVP_Controller_Phantom::remove_listener_phantom( IVP_Listener_Phantom *listener)
{
	listeners.remove(listener);
}

IVP_Controller_Phantom::~IVP_Controller_Phantom()
{
	if ( set_of_cores )
	{
		// This loop is required for endtouch calls to be made
		IVP_Core *pCore;
		IVP_U_Set_Enumerator<IVP_Core> setEnum( set_of_cores );
		while ( pCore = setEnum.get_next_element( set_of_cores ) ) 
		{
			fire_event_core_left( pCore );
		}
	}

	if ( set_of_sleeping_cores )
	{
		// This loop is required for endtouch calls to be made
		IVP_Core *pCore;
		IVP_U_Set_Enumerator<IVP_Core> setEnum( set_of_sleeping_cores );
		while ( pCore = setEnum.get_next_element( set_of_sleeping_cores ) ) 
		{
			fire_event_core_left( pCore );
		}
	}

	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->phantom_is_going_to_be_deleted_event(this);
	}
	object->controller_phantom = 0;
	P_DELETE(mindist_core_counter);
	P_DELETE(mindist_object_counter);
	
	P_DELETE(set_of_objects);
	if ( set_of_sleeping_cores )
	{
		// to listen for wakeup
		IVP_U_Set_Enumerator<IVP_Core> setEnum( set_of_sleeping_cores );
		while ( IVP_Core *pCore = setEnum.get_next_element( set_of_sleeping_cores ) ) 
		{
			IVP_Real_Object *pivp = pCore->objects.element_at(0);
			pivp->remove_listener_object( this );
		}
		P_DELETE(set_of_sleeping_cores);
	}
	P_DELETE(set_of_cores);
}

void IVP_Controller_Phantom::add_sleeping_object( IVP_Real_Object *pObject )
{
	// to listen for wakeup
	pObject->add_listener_object( this );
	set_of_sleeping_cores->add_element( pObject->get_core() );
}

void IVP_Controller_Phantom::remove_sleeping_object( IVP_Real_Object *pObject )
{
	// to listen for wakeup
	pObject->remove_listener_object( this );
	set_of_sleeping_cores->remove_element( pObject->get_core() );
}

void IVP_Controller_Phantom::wake_all_sleeping_objects( )
{
	if ( set_of_sleeping_cores )
	{
		IVP_Core *pCore;
		IVP_U_Set_Enumerator<IVP_Core> setEnum( set_of_sleeping_cores );
		while ( pCore = setEnum.get_next_element( set_of_sleeping_cores ) ) 
		{
			IVP_Real_Object *pivp = pCore->objects.element_at(0);
			pivp->ensure_in_simulation();
		}
	}

	if ( set_of_cores )
	{
		IVP_Core *pCore;
		IVP_U_Set_Enumerator<IVP_Core> setEnum( set_of_cores );
		while ( pCore = setEnum.get_next_element( set_of_cores ) ) 
		{
			IVP_Real_Object *pivp = pCore->objects.element_at(0);
			pivp->ensure_in_simulation();
		}
	}
}

// UNDONE: Can't find a case where this is actually called, but it could happen
// by teleporting a sleeping object...
void IVP_Controller_Phantom::event_object_revived( IVP_Event_Object *pEvent )
{
	IVP_ASSERT( set_of_sleeping_cores != NULL );
	if ( set_of_sleeping_cores->find_element( pEvent->real_object->get_core() ) )
	{
		remove_sleeping_object( pEvent->real_object );
		if ( set_of_cores )
		{
			IVP_Core *pCore = pEvent->real_object->get_core();
			intptr_t x = (intptr_t)mindist_core_counter->find_elem( pCore );
			if (!x)
			{
				fire_event_core_left( pCore );
			}
		}
	}
}

void IVP_Controller_Phantom::event_object_deleted( IVP_Event_Object *pEvent )
{
	event_object_revived( pEvent );
}

void IVP_Controller_Phantom::fire_event_core_entered( IVP_Core *pCore )
{
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->core_entered_volume(this,pCore);
	}
}

void IVP_Controller_Phantom::fire_event_core_left( IVP_Core *pCore )
{
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->core_left_volume(this,pCore);
	}
}

void IVP_Controller_Phantom::mindist_entered_volume(class IVP_Mindist *mindist)
{
	set_of_mindists.add_element(mindist);
	
	if (set_of_objects)
	{
		IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		intptr_t x = (intptr_t)mindist_object_counter->find_elem( other_object );
		if (x)
		{
			mindist_object_counter->change_elem( other_object, (void *)(x+1));
		}
		else
		{
			mindist_object_counter->add_elem( other_object, (void *)1);
			set_of_objects->add_element(other_object);
		}
	}
	if (set_of_cores)
	{
		IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		IVP_Core *other_core= other_object->get_core();
		intptr_t x = (intptr_t)mindist_core_counter->find_elem( other_core );
		if (x)
		{
			mindist_core_counter->change_elem( other_core, (void *)(x+1));
		}
		else
		{
			mindist_core_counter->add_elem( other_core, (void *)1);
			set_of_cores->add_element(other_core);
			if ( set_of_sleeping_cores->find_element( other_core ) )
			{
				remove_sleeping_object( other_object );
			}
			else
			{
				fire_event_core_entered( other_core );
			}
		}
	}
	
	
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->mindist_entered_volume(this,mindist);
	}
}

void IVP_Controller_Phantom:: mindist_left_volume(class IVP_Mindist *mindist)
{
	set_of_mindists.remove_element(mindist);
	if (set_of_objects)
	{
        IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		intptr_t x = (intptr_t)mindist_object_counter->find_elem( other_object );
		if (x>1)
		{
			mindist_object_counter->change_elem( other_object, (void *)(x-1));
		}
		else
		{
			mindist_object_counter->remove_elem( other_object);
			set_of_objects->remove_element(other_object);
		}
	}
	if (set_of_cores)
	{
        IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		IVP_Core *other_core= other_object->get_core();
		intptr_t x = (intptr_t)mindist_core_counter->find_elem( other_core );
		if (x>1)
		{
			mindist_core_counter->change_elem( other_core, (void *)(x-1));
		}
		else
		{
			mindist_core_counter->remove_elem( other_core);
			set_of_cores->remove_element(other_core);
			// asleep, move to sleeping list
			if ( other_object->get_movement_state() == IVP_MT_NOT_SIM )
			{
				add_sleeping_object( other_object );
			}
			else
			{
				fire_event_core_left( other_core );
			}
		}
	}
	
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->mindist_left_volume(this,mindist);
	}
}

IVP_Controller_Phantom::IVP_Controller_Phantom(IVP_Real_Object *object_in, const IVP_Template_Phantom *templat):
set_of_mindists(16)
{
	object = object_in;
	if (templat->manage_intruding_objects)
	{
		set_of_objects = new IVP_U_Set_Active<IVP_Real_Object>(16);
		mindist_object_counter = new IVP_VHash_Store(16);
	} 
	else 
	{
		set_of_objects = NULL;
		mindist_object_counter = NULL;
	}
	
	if (templat->manage_intruding_cores)
	{
		set_of_cores = new IVP_U_Set_Active<IVP_Core>(16);
		mindist_core_counter = new IVP_VHash_Store(16);
		if ( templat->manage_sleeping_cores )
		{
			set_of_sleeping_cores = new IVP_U_Set<IVP_Core>(16);
		}
	} 
	else 
	{
		set_of_cores = NULL;
		set_of_sleeping_cores = NULL;
		mindist_core_counter = NULL;
	}
	
	
	if (templat->dont_check_for_unmoveables)
	{
		// don´t change anything here
		
	}
	else
	{
		if (object->get_movement_state() == IVP_MT_STATIC)
		{
			object->set_movement_state(IVP_MT_STATIC_PHANTOM);
			object->get_environment()->get_mindist_manager()->recheck_ov_element(object);
		}
	}
	
	exit_policy_extra_radius = templat->exit_policy_extra_radius;
	
	// loop through all invalid mindists and insert them into mindist set
	{
		IVP_Synapse_Real *syn;
		for (syn = object->invalid_synapses; syn; syn = syn->get_next())
		{
			IVP_Mindist *mindist = syn->get_mindist();
			mindist->mindist_function = IVP_MF_PHANTOM;
			
			mindist_entered_volume( mindist );
			mindist->is_in_phantom_set = IVP_TRUE;
		}
	}
	
	// loop through all exact mindists and mark them as phantom mindists
	{
		IVP_Synapse_Real *syn;
		for (syn = object->exact_synapses; syn; syn = syn->get_next())
		{
			IVP_Mindist *mindist = syn->get_mindist();
			mindist->mindist_function = IVP_MF_PHANTOM;
			
			if (mindist->get_length() < 0.0f)
			{
				mindist_entered_volume( mindist );
				mindist->is_in_phantom_set = IVP_TRUE;
			}
			else
			{
				mindist->is_in_phantom_set = IVP_FALSE;
			}
		}
	}
	
	// loop through all hull mindists and mark them as phantom mindists
	{
		IVP_Hull_Manager *hm = object->get_hull_manager();
		IVP_U_Min_List *ss = hm->get_sorted_synapses();
		
		IVP_U_Min_List_Enumerator mindists(ss);
		IVP_Listener_Hull *supers;
		while ( (supers = (IVP_Listener_Hull*)mindists.get_next_element()) != NULL )
		{
			if (supers->get_type() != IVP_HULL_ELEM_POLYGON) continue;
			IVP_Synapse_Real *syn = (IVP_Synapse_Real*)supers;
			
			
			IVP_Mindist *md = syn->get_mindist();
			if (md->mindist_function == IVP_MF_COLLISION)
			{
				md->mindist_function = IVP_MF_PHANTOM;
			}
		}
	}
	client_data = 0;
}


