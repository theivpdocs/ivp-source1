// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

#include <ivp_physics.hxx>
#include <ivp_betterdebugmanager.hxx>

#include <ivp_convex_decompositor.hxx>

// NOTE: This has to be the last file included!
#include "tier0/memdbgon.h"


void IVP_Concave_Polyhedron_Face::add_offset(int offset_in) {

    IVP_Concave_Polyhedron_Face_Pointoffset *p_offset = new IVP_Concave_Polyhedron_Face_Pointoffset;
    p_offset->offset = offset_in;
    this->point_offset.add(p_offset);

    return;
}


IVP_Concave_Polyhedron_Face::~IVP_Concave_Polyhedron_Face() {

    int i;
    for (i=0; i<this->point_offset.len(); i++) {
	IVP_Concave_Polyhedron_Face_Pointoffset *offset = this->point_offset.element_at(i);
	P_DELETE(offset);
    }
    return;
}


IVP_Convex_Subpart::~IVP_Convex_Subpart() {

    int i;
    for (i=0; i<this->points.len(); i++) {
	delete (this->points.element_at(i));
    }
    return;
}




/********************************************************************************
 *  Class:	    IVP_Convex_Subpart_Work
 *  Description:    ???
 *******************************************************************************/

class IVP_Convex_Subpart_Work {
public:
    IVP_U_Vector<int> offsets; // @@@SF: replace with IVP_VHash someday!!!

    void add_offset(int offset_in);
};


void IVP_Convex_Subpart_Work::add_offset(int offset_in) {

    int i;
    for (i=0; i<this->offsets.len(); i++) {
	if ( this->offsets.element_at(i) == (int *)offset_in ) {
	    return;
	}
    }
    this->offsets.add((int *)offset_in);
    return;
}

