// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

//IVP_EXPORT_PUBLIC


#ifndef WIN32
#	pragma interface
#endif


#ifdef _PS3_TEST

#include <vectormath/c/vectormath_aos.h>

#define _IVP_VEC_ZEROF			  (vec_float4) {0.0f,0.0f,0.0f,0.0f}
#define _VEC_PERMUTE_XYZ0W1   (vector unsigned char){0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x1c,0x1d,0x1e,0x1f}

// unaligned loads stores
//#define _LOAD_SRC(_res,pData)	_res = vec_ld(0,pData);
#define _STORE_DST(_src,_pData) vec_stvlx(_src,0,_pData);\
								vec_stvrx(_src,16,_pData);


//#define _STORE_RES(src) vec_st(src,0,k);\
//					    hesse_val = hesse;
#define _STORE_RES(_src)	vec_stvlx(_src,0,k);\
							vec_stvrx(_src,16,k);\
							hesse_val = hesse;


#define _GET_HESSE	IVP_FLOAT hesse = hesse_val;

//#define _DBG_VMXPPU

inline void DBG_DATAVMXVSPPU(IVP_FLOAT fVMX, IVP_FLOAT fPPU)
{
#ifdef _DBG_VMXPPU
	extern float gDBGEps;

	if( fabs(fVMX-fPPU) > (gDBGEps*fPPU) )
	{
		while(1)
		{
			printf("** DBGERR IVP VMX vs PPU **");
			for(int i=0; i<10000; )
			{
				i++;
			}
		}
	}
#endif
}

inline vec_float4 _LOAD_SRC(const void* _pData)
{
	vec_float4 _tmp0, _tmp1;

//	if( (unsigned int)_pData & 0xf )
//	{
		_tmp0 = (vec_float4)vec_lvlx(0, (float*)_pData);
		_tmp1 = (vec_float4)vec_lvrx(16, (float*)_pData);

		return vec_or(_tmp0, _tmp1);

//	}
//	else
//	{
//		return vec_ld(0, _pData);
//	}
}

inline IVP_FLOAT Vec_Dot3f( const vec_float4& a )
{
	vec_float4 result;

	result = vec_madd( a, a, _IVP_VEC_ZEROF );
	vec_float4 sla4 = vec_sld(a,a,4);
	result = vec_madd( sla4, sla4, result );
	vec_float4 sla8 = vec_sld(a,a,8);
	result = vec_madd( sla8, sla8, result );

	return vec_extract(result,0);
}

inline IVP_FLOAT Vec_Dot3f( const vec_float4& a, const vec_float4& b )
{
	vec_float4 result;

	result = vec_madd( a, b, _IVP_VEC_ZEROF );
	result = vec_madd( vec_sld(a,a,4), vec_sld(b,b,4), result );
	result = vec_madd( vec_sld(a,a,8), vec_sld(b,b,8), result );

	return vec_extract(result,0);
}

inline vec_float4 Vec_Dot3( const vec_float4& a, const vec_float4& b )
{
	vec_float4 result;

	result = vec_madd( a, b, _IVP_VEC_ZEROF );
	result = vec_madd( vec_sld(a,a,4), vec_sld(b,b,4), result );
	result = vec_madd( vec_sld(a,a,8), vec_sld(b,b,8), result );

	return result;
}

inline IVP_FLOAT Vec_Dot4f( const vec_float4& a, const vec_float4& b)
{
	vec_float4 result;

	result = vec_madd( a, b, _IVP_VEC_ZEROF );
	result = vec_madd( vec_sld(a,a,4), vec_sld(b,b,4), result );
	result = vec_add( vec_sld(result,result,8), result );

	return vec_extract(result,0);
}

inline vec_float4 Vec_Dot4( const vec_float4& a, const vec_float4& b)
{
	vec_float4 result;

	result = vec_madd( a, b, _IVP_VEC_ZEROF );
	result = vec_madd( vec_sld(a,a,4), vec_sld(b,b,4), result );
	result = vec_add( vec_sld(result,result,8), result );

	// replicate across all
	result = vec_splat(result,0);

	return result;
}




inline void IVP_U_Float_Point::set_to_zero() 
{
	k[0]=0.0f;
	k[1]=0.0f;
	k[2]=0.0f;
}


inline void IVP_U_Float_Point::set(const IVP_U_Float_Point *p_source){
	IVP_DOUBLE a = p_source->k[0];
	IVP_DOUBLE b = p_source->k[1];
	IVP_DOUBLE c = p_source->k[2];
	k[0]= (IVP_FLOAT)a;
	k[1]= (IVP_FLOAT)b;
	k[2]= (IVP_FLOAT)c;
}

inline void IVP_U_Float_Point::set_multiple(const IVP_U_Float_Point *v, IVP_DOUBLE f)
{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a = v->k[0] * f;
	IVP_DOUBLE b = v->k[1] * f;
	IVP_DOUBLE c = v->k[2] * f;
#endif

	vec_float4 src, v_f;

	_GET_HESSE

	src = _LOAD_SRC(v->k);

	v_f = vec_splats(f);

	src = vec_madd(src, v_f, _IVP_VEC_ZEROF);

	_STORE_RES(src);


#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a = v->k[0] * f;
	IVP_DOUBLE b = v->k[1] * f;
	IVP_DOUBLE c = v->k[2] * f;
	k[0]= (IVP_FLOAT)a;
	k[1]= (IVP_FLOAT)b;
	k[2]= (IVP_FLOAT)c;
#endif
}


inline void IVP_U_Float_Point::set_negative(const IVP_U_Float_Point *p_source){
	IVP_DOUBLE a = p_source->k[0];
	IVP_DOUBLE b = p_source->k[1];	a = -a;
	IVP_DOUBLE c = p_source->k[2];	b = -b;
	c = -c;
	k[0]= (IVP_FLOAT)a;
	k[1]= (IVP_FLOAT)b;
	k[2]= (IVP_FLOAT)c;
}

inline void IVP_U_Float_Point::mult(IVP_DOUBLE factor){
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a,b,c;
	a = k[0] * factor;
	b = k[1] * factor;
	c = k[2] * factor;
#endif

	vec_float4 src;

	src = _LOAD_SRC(k);

	vec_float4 v_f = vec_splats(factor);

	_GET_HESSE;

	src = vec_madd(src, v_f, _IVP_VEC_ZEROF);

	_STORE_RES(src);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a,b,c;
	a = k[0] * factor;
	b = k[1] * factor;
	c = k[2] * factor;
	k[0] = (IVP_FLOAT)a; k[1] = (IVP_FLOAT)b; k[2] = (IVP_FLOAT)c;
#endif
}

inline IVP_DOUBLE IVP_U_Float_Point::dot_product(const IVP_U_Float_Point *v2) const {
#if 1

	Assert(sizeof(IVP_DOUBLE)==4);
	vec_float4 v_k;
	v_k = _LOAD_SRC(k);
	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);


	IVP_DOUBLE ret = Vec_Dot3f(v_k, v_v2);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(ret, k[0]*v2->k[0] + k[1]*v2->k[1] + k[2]*v2->k[2]);
#endif

	return ret;

#else

	return( k[0]*v2->k[0] + k[1]*v2->k[1] + k[2]*v2->k[2] );

#endif
};

inline void IVP_U_Float_Point::add_multiple (const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2, IVP_DOUBLE factor2){	// vektor addition
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a,b,c;

	a = v2->k[0] * factor2;
	b = v2->k[1] * factor2;    a += v1->k[0];
	c = v2->k[2] * factor2;    b += v1->k[1];
	c += v1->k[2];
#endif

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);
	_GET_HESSE
	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	vec_float4 v_f  = vec_splats(factor2);

	vec_float4 res = vec_madd(v_v2, v_f, v_v1);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a,b,c;

	a = v2->k[0] * factor2;
	b = v2->k[1] * factor2;    a += v1->k[0];
	c = v2->k[2] * factor2;    b += v1->k[1];
	c += v1->k[2];
	k[0] = a;
	k[1] = b;
	k[2] = c;
#endif
}

inline void IVP_U_Float_Point::set_pairwise_mult (const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2){	// pairwise multiple 
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a,b,c;
	a = v1->k[0] * v2->k[0];
	b = v1->k[1] * v2->k[1];
	c = v1->k[2] * v2->k[2];
#endif

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	_GET_HESSE

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	vec_float4 res = vec_madd(v_v1, v_v2, _IVP_VEC_ZEROF);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a,b,c;
	a = v1->k[0] * v2->k[0];
	b = v1->k[1] * v2->k[1];
	c = v1->k[2] * v2->k[2];

	k[0] = a;
	k[1] = b;
	k[2] = c;
#endif
}



inline void IVP_U_Float_Point::add(const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2){
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a = v1->k[0] + v2->k[0];
	IVP_DOUBLE b = v1->k[1] + v2->k[1];
	IVP_DOUBLE c = v1->k[2] + v2->k[2];
#endif

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	_GET_HESSE

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	vec_float4 res = vec_add(v_v1, v_v2);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a = v1->k[0] + v2->k[0];
	IVP_DOUBLE b = v1->k[1] + v2->k[1];
	IVP_DOUBLE c = v1->k[2] + v2->k[2];
	k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;k[2] = (IVP_FLOAT)c;  
#endif
}

inline void IVP_U_Float_Point::subtract(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2){
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a,b,c;
	a = v1->k[0] - v2->k[0];
	b = v1->k[1] - v2->k[1];
	c = v1->k[2] - v2->k[2];
#endif

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	_GET_HESSE

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	vec_float4 res = vec_sub(v_v1, v_v2);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a,b,c;
	a = v1->k[0] - v2->k[0];
	b = v1->k[1] - v2->k[1];
	c = v1->k[2] - v2->k[2];

	k[0] = (IVP_FLOAT)a;
	k[1] = (IVP_FLOAT)b;
	k[2] = (IVP_FLOAT)c;
#endif
}

inline void IVP_U_Float_Point::inline_subtract_and_mult(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2, IVP_DOUBLE factor){	// vektor addition
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a,b,c;
	a = (v1->k[0] - v2->k[0]);
	b = (v1->k[1] - v2->k[1]);	a *= factor;
	c = (v1->k[2] - v2->k[2]);	b *= factor;
	c *=factor;
#endif


	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	_GET_HESSE;

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	vec_float4 res = vec_sub(v_v1, v_v2);
	vec_float4 v_f  = vec_splats(factor);

	res = vec_madd(res, v_f, _IVP_VEC_ZEROF);

	_STORE_RES(res);


#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0],a);
	DBG_DATAVMXVSPPU(k[1],b);
	DBG_DATAVMXVSPPU(k[2],c);
#endif

#else
	IVP_DOUBLE a,b,c;
	a = (v1->k[0] - v2->k[0]);
	b = (v1->k[1] - v2->k[1]);	a *= factor;
	c = (v1->k[2] - v2->k[2]);	b *= factor;
	c *=factor;
	k[0] = a;
	k[1] = b;
	k[2] = c;
#endif
}

inline IVP_DOUBLE IVP_U_Float_Point::quad_length() const {
#if 1
	Assert(sizeof(IVP_DOUBLE)==4);

	vec_float4 v_k;
	v_k = _LOAD_SRC(k);

	IVP_DOUBLE ret = Vec_Dot3f(v_k);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(ret, k[0]*k[0] + k[1]*k[1] + k[2]*k[2]);
#endif

	return ret;
#else
	return (k[0]*k[0] + k[1]*k[1] + k[2]*k[2]);
#endif
}

inline IVP_DOUBLE IVP_U_Float_Point::quad_distance_to(const IVP_U_Float_Point *p)const{
#if 1
	vec_float4 v_k;
	v_k = _LOAD_SRC(k);

	_GET_HESSE;

	vec_float4 v_pk;
	v_pk = _LOAD_SRC(p->k);

	vec_float4 res = vec_sub(v_k, v_pk);

	IVP_DOUBLE ret = Vec_Dot3f(res);

#ifdef _DBG_VMXPPU
	IVP_DOUBLE a = k[0] - p->k[0];
	IVP_DOUBLE b = k[1] - p->k[1];
	IVP_DOUBLE c = k[2] - p->k[2];
	a *=a; b*= b; c*=c;
	DBG_DATAVMXVSPPU(ret, a+b+c);
#endif

	return ret;
#else
	IVP_DOUBLE a = k[0] - p->k[0];
	IVP_DOUBLE b = k[1] - p->k[1];
	IVP_DOUBLE c = k[2] - p->k[2];
	a *=a; b*= b; c*=c;
	return a+b+c;
#endif
}

//////////////////////////////////////////////////////////////////////

inline IVP_DOUBLE IVP_U_Hesse::get_dist(const IVP_U_Float_Point *p) const {
	return this->dot_product(p) + hesse_val;
}

inline IVP_DOUBLE IVP_U_Float_Hesse::get_dist(const IVP_U_Float_Point *p) const {
	return this->dot_product(p) + hesse_val;
}


inline void IVP_U_Matrix::inline_vimult4( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out )const{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE af = p_in->k[0] - vv.k[0];
	IVP_DOUBLE bf = p_in->k[1] - vv.k[1];
	IVP_DOUBLE cf = p_in->k[2] - vv.k[2];

	IVP_DOUBLE k0 = get_elem(0,0)*af + get_elem(1,0)*bf + get_elem(2,0)*cf;
	IVP_DOUBLE k1 = get_elem(0,1)*af + get_elem(1,1)*bf + get_elem(2,1)*cf;
	IVP_DOUBLE k2 = get_elem(0,2)*af + get_elem(1,2)*bf + get_elem(2,2)*cf;
#endif

	vec_float4 row0;
	row0 = _LOAD_SRC(rows[0].k);

	vec_float4 a = vec_splats(p_in->k[0] - vv.k[0]);

	vec_float4 row1;
	row1 = _LOAD_SRC(rows[1].k);

	vec_float4 b = vec_splats(p_in->k[1] - vv.k[1]);

	vec_float4 row2;
	row2 = _LOAD_SRC(rows[2].k);

	vec_float4 c = vec_splats(p_in->k[2] - vv.k[2]);
	IVP_FLOAT hesse = p_out->hesse_val;

	a = vec_madd(row0,a, _IVP_VEC_ZEROF);
	b = vec_madd(row1,b, _IVP_VEC_ZEROF);
	c = vec_madd(row2,c, _IVP_VEC_ZEROF);

	vec_float4 res = vec_add( vec_add(a,b), c );

	_STORE_DST(res,p_out->k);

	p_out->hesse_val = hesse;

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(p_out->k[0], k0);
	DBG_DATAVMXVSPPU(p_out->k[1], k1);
	DBG_DATAVMXVSPPU(p_out->k[2], k2);
#endif

#else

	IVP_DOUBLE a = p_in->k[0] - vv.k[0];
	IVP_DOUBLE b = p_in->k[1] - vv.k[1];
	IVP_DOUBLE c = p_in->k[2] - vv.k[2];

	p_out->k[0] = get_elem(0,0)*a + get_elem(1,0)*b + get_elem(2,0)*c;
	p_out->k[1] = get_elem(0,1)*a + get_elem(1,1)*b + get_elem(2,1)*c;
	p_out->k[2] = get_elem(0,2)*a + get_elem(1,2)*b + get_elem(2,2)*c;

#endif
};


inline void IVP_U_Matrix3::inline_vmult3( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out ) const{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE af = get_elem(0,0)*p_in->k[0] + get_elem(0,1)*p_in->k[1] + get_elem(0,2)*p_in->k[2];
	IVP_DOUBLE bf = get_elem(1,0)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(1,2)*p_in->k[2];
	IVP_DOUBLE cf = get_elem(2,0)*p_in->k[0] + get_elem(2,1)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
#endif

	vec_float4 a;
	a = _LOAD_SRC(rows[0].k);

	vec_float4 b;
	b = _LOAD_SRC(rows[1].k);

	vec_float4 c;
	c = _LOAD_SRC(rows[2].k);

	IVP_FLOAT hesse = p_out->hesse_val;

	vec_float4 in_k;
	in_k = _LOAD_SRC(p_in->k);

	vec_float4 res;

	res = vec_insert( Vec_Dot3f(a,in_k), res, 0 );
	res = vec_insert( Vec_Dot3f(b,in_k), res, 1 );
	res = vec_insert( Vec_Dot3f(c,in_k), res, 2 );

	_STORE_DST(res, p_out->k);

	p_out->hesse_val = hesse;

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(p_out->k[0], af);
	DBG_DATAVMXVSPPU(p_out->k[1], bf);
	DBG_DATAVMXVSPPU(p_out->k[2], cf);
#endif

#else
	IVP_DOUBLE a = get_elem(0,0)*p_in->k[0] + get_elem(0,1)*p_in->k[1] + get_elem(0,2)*p_in->k[2];
	IVP_DOUBLE b = get_elem(1,0)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(1,2)*p_in->k[2];
	IVP_DOUBLE c = get_elem(2,0)*p_in->k[0] + get_elem(2,1)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
	p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
#endif
};


inline void IVP_U_Matrix3::inline_vimult3( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out )const{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE af = get_elem(0,0)*p_in->k[0] + get_elem(1,0)*p_in->k[1] + get_elem(2,0)*p_in->k[2];
	IVP_DOUBLE bf = get_elem(0,1)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(2,1)*p_in->k[2];
	IVP_DOUBLE cf = get_elem(0,2)*p_in->k[0] + get_elem(1,2)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
#endif

	vec_float4 row0;
	row0 = _LOAD_SRC(rows[0].k);

	vec_float4 k0 = vec_splats(p_in->k[0]);

	vec_float4 row1;
	row1 = _LOAD_SRC(rows[1].k);

	vec_float4 k1 = vec_splats(p_in->k[1]);

	vec_float4 row2;
	row2 = _LOAD_SRC(rows[2].k);

	vec_float4 k2 = vec_splats(p_in->k[2]);

	IVP_FLOAT hesse = p_out->hesse_val;

	vec_float4 a = vec_madd(row0, k0, _IVP_VEC_ZEROF);
	vec_float4 b = vec_madd(row1, k1, _IVP_VEC_ZEROF);
	vec_float4 c = vec_madd(row2, k2, _IVP_VEC_ZEROF);

	vec_float4 res = vec_add( vec_add(a,b), c );

	_STORE_DST(res, p_out->k);

	p_out->hesse_val = hesse;

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(p_out->k[0], af);
	DBG_DATAVMXVSPPU(p_out->k[1], bf);
	DBG_DATAVMXVSPPU(p_out->k[2], cf);
#endif

#else
	IVP_DOUBLE a = get_elem(0,0)*p_in->k[0] + get_elem(1,0)*p_in->k[1] + get_elem(2,0)*p_in->k[2];
	IVP_DOUBLE b = get_elem(0,1)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(2,1)*p_in->k[2];
	IVP_DOUBLE c = get_elem(0,2)*p_in->k[0] + get_elem(1,2)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
	p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
#endif

}; // eigentlich transformation


inline void IVP_U_Matrix::inline_vmult4(const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out)const{
#if 1


#ifdef _DBG_VMXPPU
	IVP_DOUBLE hf = p_in->k[0];
	IVP_DOUBLE af = hf * get_elem(0,0);
	IVP_DOUBLE bf = hf * get_elem(1,0);
	IVP_DOUBLE cf = hf * get_elem(2,0);
	IVP_DOUBLE xf,yf;
	hf = p_in->k[1]; xf = hf*get_elem(0,1);	yf = hf*get_elem(1,1);	af += xf;	xf = hf*get_elem(2,1);	 bf+=yf, cf+= xf;
	hf = p_in->k[2]; xf = hf*get_elem(0,2);	yf = hf*get_elem(1,2);	af += xf;	xf = hf*get_elem(2,2);	 bf+=yf, cf+= xf;
	af += vv.k[0];    bf += vv.k[1];    cf += vv.k[2];

#endif

	vec_float4 h;
	h = _LOAD_SRC(p_in->k);

	vec_float4 row0;
	row0 = _LOAD_SRC(rows[0].k);
	vec_float4 row1;
	row1 = _LOAD_SRC(rows[1].k);
	vec_float4 row2;
	row2 = _LOAD_SRC(rows[2].k);

	vec_float4 res;

	res = vec_insert( Vec_Dot3f(h, row0), res, 0 );

	vec_float4 vvk;
	vvk = _LOAD_SRC(vv.k);

	res = vec_insert( Vec_Dot3f(h, row1), res, 1 );
	res = vec_insert( Vec_Dot3f(h, row2), res, 2 );

	IVP_FLOAT hesse = p_out->hesse_val;

	res = vec_add(res, vvk);

	_STORE_DST(res, p_out->k);

	p_out->hesse_val = hesse;

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(p_out->k[0], af);
	DBG_DATAVMXVSPPU(p_out->k[1], bf);
	DBG_DATAVMXVSPPU(p_out->k[2], cf);
#endif

#else
	IVP_DOUBLE h = p_in->k[0];
	IVP_DOUBLE a = h * get_elem(0,0);
	IVP_DOUBLE b = h * get_elem(1,0);
	IVP_DOUBLE c = h * get_elem(2,0);
	IVP_DOUBLE x,y;
	h = p_in->k[1]; x = h*get_elem(0,1);	y = h*get_elem(1,1);	a += x;	x = h*get_elem(2,1);	 b+=y, c+= x;
	h = p_in->k[2]; x = h*get_elem(0,2);	y = h*get_elem(1,2);	a += x;	x = h*get_elem(2,2);	 b+=y, c+= x;
	a += vv.k[0];    b += vv.k[1];    c += vv.k[2];
	p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
#endif

}


void IVP_U_Float_Point::inline_calc_cross_product(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2)
{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE af = v1->k[1]*v2->k[2];
	IVP_DOUBLE a2f = v2->k[1]*v1->k[2];
	IVP_DOUBLE bf = v1->k[2]*v2->k[0];	
	IVP_DOUBLE b2f = v2->k[2]*v1->k[0];	af -= a2f;
	IVP_DOUBLE cf = v1->k[0]*v2->k[1];
	IVP_DOUBLE c2f = v2->k[0]*v1->k[1];	bf -= b2f;
	cf -= c2f;
#endif

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	_GET_HESSE;

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	vec_float4 res;

	vmathV3Cross((VmathVector3*)&res, (VmathVector3*)&v_v1, (VmathVector3*)&v_v2);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0], af);
	DBG_DATAVMXVSPPU(k[1], bf);
	DBG_DATAVMXVSPPU(k[2], cf);
#endif

#else
	IVP_DOUBLE a = v1->k[1]*v2->k[2];
	IVP_DOUBLE a2 = v2->k[1]*v1->k[2];
	IVP_DOUBLE b = v1->k[2]*v2->k[0];	
	IVP_DOUBLE b2 = v2->k[2]*v1->k[0];	a -= a2;
	IVP_DOUBLE c = v1->k[0]*v2->k[1];
	IVP_DOUBLE c2 = v2->k[0]*v1->k[1];	b -= b2;
	k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;			c -= c2;
	k[2] = (IVP_FLOAT)c;  
#endif
}

void IVP_U_Float_Point::inline_calc_cross_product_and_normize(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2)
{
#if 1

#ifdef _DBG_VMXPPU
	IVP_DOUBLE af = v1->k[1]*v2->k[2];
	IVP_DOUBLE a2f = v2->k[1]*v1->k[2];
	IVP_DOUBLE bf = v1->k[2]*v2->k[0];	
	IVP_DOUBLE b2f = v2->k[2]*v1->k[0];	af -= a2f;
	IVP_DOUBLE cf = v1->k[0]*v2->k[1];
	IVP_DOUBLE c2f = v2->k[0]*v1->k[1];	bf -= b2f;
	cf -= c2f;
#endif

	vec_float4 v_v1;
	v_v1 = _LOAD_SRC(v1->k);

	_GET_HESSE;

	vec_float4 v_v2;
	v_v2 = _LOAD_SRC(v2->k);

	vec_float4 res;

	vmathV3Cross((VmathVector3*)&res, (VmathVector3*)&v_v1, (VmathVector3*)&v_v2);

	_STORE_RES(res);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0], af);
	DBG_DATAVMXVSPPU(k[1], bf);
	DBG_DATAVMXVSPPU(k[2], cf);
#endif


	this->normize();

#else
	IVP_DOUBLE a = v1->k[1]*v2->k[2];
	IVP_DOUBLE a2 = v2->k[1]*v1->k[2];
	IVP_DOUBLE b = v1->k[2]*v2->k[0];	
	IVP_DOUBLE b2 = v2->k[2]*v1->k[0];	a -= a2;
	IVP_DOUBLE c = v1->k[0]*v2->k[1];
	IVP_DOUBLE c2 = v2->k[0]*v1->k[1];	b -= b2;
	k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;			c -= c2;
	k[2] = (IVP_FLOAT)c;
	this->normize();
#endif
}

void IVP_U_Float_Point::inline_set_vert_to_area_defined_by_three_points(const IVP_U_Float_Point *tp0,const IVP_U_Float_Point *tp1,const IVP_U_Float_Point *tp2)
{
#if 0
	unsigned int adress;
	unsigned int ali_adress;

	adress=(unsigned int)tp0;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);

	adress=(unsigned int)tp1;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);

	adress=(unsigned int)tp2;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);
#endif

#if 1


#ifdef _DBG_VMXPPU

	IVP_DOUBLE a0, a1, a2, b0, b1, b2;
	// calculate (not-normized) normal
	IVP_DOUBLE fp0 = tp0->k[0];
	IVP_DOUBLE fp1 = tp0->k[1];
	IVP_DOUBLE fp2 = tp0->k[2];
	a0 = tp1->k[0] - fp0;
	a1 = tp1->k[1] - fp1;
	a2 = tp1->k[2] - fp2;
	b0 = tp2->k[0] - fp0;
	b1 = tp2->k[1] - fp1;
	b2 = tp2->k[2] - fp2;

	IVP_DOUBLE c0 = b1*a2 - a1*b2;
	IVP_DOUBLE c1 = b2*a0 - a2*b0;
	IVP_DOUBLE c2 = b0*a1 - a0*b1;

#endif

	vec_float4 a,b;

	vec_float4 fp;
	fp = _LOAD_SRC(tp0->k);

	a = _LOAD_SRC(tp1->k);
	b = _LOAD_SRC(tp2->k);

	_GET_HESSE;

	a = vec_sub(a, fp);
	b = vec_sub(b, fp);

	vec_float4 c;

	vmathV3Cross((VmathVector3*)&c, (VmathVector3*)&b, (VmathVector3*)&a);

	_STORE_RES(c);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(k[0], c0);
	DBG_DATAVMXVSPPU(k[1], c1);
	DBG_DATAVMXVSPPU(k[2], c2);
#endif

#else
	IVP_DOUBLE a0, a1, a2, b0, b1, b2;
	// calculate (not-normized) normal
	IVP_DOUBLE fp0 = tp0->k[0];
	IVP_DOUBLE fp1 = tp0->k[1];
	IVP_DOUBLE fp2 = tp0->k[2];
	a0 = tp1->k[0] - fp0;
	a1 = tp1->k[1] - fp1;
	a2 = tp1->k[2] - fp2;
	b0 = tp2->k[0] - fp0;
	b1 = tp2->k[1] - fp1;
	b2 = tp2->k[2] - fp2;

	IVP_DOUBLE c0 = b1*a2 - a1*b2;
	IVP_DOUBLE c1 = b2*a0 - a2*b0;
	IVP_DOUBLE c2 = b0*a1 - a0*b1;

	// calculate hesse-area
	this->k[0]=	c0;
	this->k[1]=	c1;
	this->k[2]=	c2;
#endif
}



inline void IVP_U_Quat::init(){
	x = y = z = 0.0f;
	w = 1.0f;
}

inline IVP_DOUBLE IVP_U_Quat::acos_quat(const IVP_U_Quat* q) const{ // acosinus between two quats
#if 1


	vec_float4 v_q;
	v_q = _LOAD_SRC(&q->x);

	vec_float4 v_this;
	v_this = _LOAD_SRC(&x);

	IVP_DOUBLE ret = Vec_Dot4f(v_q, v_this);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(ret, x* q->x + y * q->y + z * q->z + w * q->w);
#endif

	return ret;


#else
	return x* q->x + y * q->y + z * q->z + w * q->w;
#endif
}

#define _VEC_PERM_XYZ0X1 (vector unsigned char) {0x00,0x01,0x02,0x03, 0x04,0x05,0x06,0x07, 0x08,0x09,0x0a,0x0b, 0x10,0x11,0x12,0x13}
#define _VEC_PERM_YZX0Y1 (vector unsigned char) {0x04,0x05,0x06,0x07, 0x08,0x09,0x0a,0x0b, 0x00,0x01,0x02,0x03, 0x14,0x15,0x16,0x17}
#define _VEC_PERM_ZXYZ0  (vector unsigned char) {0x08,0x09,0x0a,0x0b, 0x00,0x01,0x02,0x03, 0x04,0x05,0x06,0x07, 0x08,0x09,0x0a,0x0b}
#define _VEC_PERM_WWWX0  (vector unsigned char) {0x0c,0x0d,0x0e,0x0f, 0x0c,0x0d,0x0e,0x0f, 0x0c,0x0d,0x0e,0x0f, 0x00,0x01,0x02,0x03}
#define _VEC_PERM_ZXYY0  (vector unsigned char) {0x08,0x09,0x0a,0x0b, 0x00,0x01,0x02,0x03, 0x04,0x05,0x06,0x07, 0x04,0x05,0x06,0x07}
#define _VEC_PERM_YZXZ0  (vector unsigned char) {0x04,0x05,0x06,0x07, 0x08,0x09,0x0a,0x0b, 0x00,0x01,0x02,0x03, 0x08,0x09,0x0a,0x0b}

inline void IVP_U_Quat::inline_set_mult_quat(const IVP_U_Quat* q1,const  IVP_U_Quat* q2) {
#if 1


#ifdef _DBG_VMXPPU

	IVP_DOUBLE xx,yy,zz,ww;
	xx = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y;
	yy = q1->w * q2->y + q1->y * q2->w + q1->z * q2->x - q1->x * q2->z;
	zz = q1->w * q2->z + q1->z * q2->w + q1->x * q2->y - q1->y * q2->x;
	ww = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z;

#endif

	vec_float4 v_q1;
	v_q1 = _LOAD_SRC(&q1->x);

	vec_float4 v_q2;
	v_q2 = _LOAD_SRC(&q2->x);

	vec_float4 v_q1w = vec_splats(q1->w);
	vec_float4 v_q1n = vec_sub(_IVP_VEC_ZEROF, v_q1);

	vec_float4 v_q1xyznx = vec_perm(v_q1, v_q1n, _VEC_PERM_XYZ0X1);
	vec_float4 v_q1yzxny = vec_perm(v_q1, v_q1n, _VEC_PERM_YZX0Y1);
	vec_float4 v_q1nzxyz = vec_perm(v_q1n, v_q1n, _VEC_PERM_ZXYZ0);
	vec_float4 v_q2wwwx  = vec_perm(v_q2, v_q2, _VEC_PERM_WWWX0);
	vec_float4 v_q2zxyy  = vec_perm(v_q2, v_q2, _VEC_PERM_ZXYY0);
	vec_float4 v_q2yzxz  = vec_perm(v_q2, v_q2, _VEC_PERM_YZXZ0);

	vec_float4 res = vec_madd(v_q1w, v_q2, _IVP_VEC_ZEROF);
	res = vec_madd(v_q1xyznx, v_q2wwwx, res);
	res = vec_madd(v_q1yzxny, v_q2zxyy, res);
	res = vec_madd(v_q1nzxyz, v_q2yzxz, res);
	IVP_FLOAT* pRes = &this->x;

	_STORE_DST(res, pRes);

#ifdef _DBG_VMXPPU
	IVP_U_Quat *res2=this;

	DBG_DATAVMXVSPPU(res2->x, xx);
	DBG_DATAVMXVSPPU(res2->y, yy);
	DBG_DATAVMXVSPPU(res2->z, zz);
	DBG_DATAVMXVSPPU(res2->w, ww);
#endif

#else
	IVP_U_Quat *res=this;
	IVP_DOUBLE xx,yy,zz,ww;
	xx = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y;
	yy = q1->w * q2->y + q1->y * q2->w + q1->z * q2->x - q1->x * q2->z;
	zz = q1->w * q2->z + q1->z * q2->w + q1->x * q2->y - q1->y * q2->x;
	ww = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z;
	res->x = xx;
	res->y = yy;
	res->z = zz;
	res->w = ww;
#endif
}

#define _IVP_VEC_HALFF (vec_float4) {0.5f, 0.5f, 0.5f, 0.5f}

void IVP_U_Quat::normize_correct_step(int steps) {
#if 1
	IVP_U_Quat *quat = this;

#ifdef _DBG_VMXPPU
	IVP_DOUBLE squaref = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z + quat->w * quat->w;
	squaref *= 0.5f;
	IVP_DOUBLE factorf = 1.5f - squaref;
	if (steps > 1)    factorf += 0.5f - ( factorf * factorf * squaref );
	if (steps > 2)    factorf += 0.5f - ( factorf * factorf * squaref );
	if (steps > 3)    factorf += 0.5f - ( factorf * factorf * squaref );
	if (steps > 4)    factorf += 0.5f - ( factorf * factorf * squaref );
	if (steps > 5)    factorf += 0.5f - ( factorf * factorf * squaref );
	IVP_DOUBLE xx = quat->x * factorf;
	IVP_DOUBLE yy = quat->y * factorf;
	IVP_DOUBLE zz = quat->z * factorf;
	IVP_DOUBLE ww = quat->w * factorf;
#endif


	vec_float4 v_q;;
	v_q = _LOAD_SRC(&quat->x);

	IVP_DOUBLE square = Vec_Dot4f(v_q, v_q);
	square = 0.5f;

	IVP_DOUBLE factor = 1.5f - square;

	if (steps > 1)    factor += 0.5f - ( factor * factor * square );
	if (steps > 2)    factor += 0.5f - ( factor * factor * square );
	if (steps > 3)    factor += 0.5f - ( factor * factor * square );
	if (steps > 4)    factor += 0.5f - ( factor * factor * square );
	if (steps > 5)    factor += 0.5f - ( factor * factor * square );

	vec_float4 v_f = vec_splats(factor);

	v_q = vec_madd(v_q, v_f, _IVP_VEC_ZEROF);

	_STORE_DST(v_q, &quat->x);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(quat->x, xx);
	DBG_DATAVMXVSPPU(quat->y, yy);
	DBG_DATAVMXVSPPU(quat->z, zz);
	DBG_DATAVMXVSPPU(quat->w, ww);
#endif


#else
	IVP_U_Quat *quat = this;
	IVP_DOUBLE square = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z + quat->w * quat->w;
	square *= 0.5f;
	IVP_DOUBLE factor = 1.5f - square;
	if (steps > 1)    factor += 0.5f - ( factor * factor * square );
	if (steps > 2)    factor += 0.5f - ( factor * factor * square );
	if (steps > 3)    factor += 0.5f - ( factor * factor * square );
	if (steps > 4)    factor += 0.5f - ( factor * factor * square );
	if (steps > 5)    factor += 0.5f - ( factor * factor * square );
	quat->x *= factor;
	quat->y *= factor;
	quat->z *= factor;
	quat->w *= factor;
#endif
}

void IVP_U_Float_Quat::set(const IVP_U_Quat *source){
#if 1
	vec_float4 q;
	q = _LOAD_SRC(&source->x);

	_STORE_DST(q, &x);

#ifdef _DBG_VMXPPU
	DBG_DATAVMXVSPPU(x, source->x);
	DBG_DATAVMXVSPPU(y, source->y);
	DBG_DATAVMXVSPPU(z, source->z);
	DBG_DATAVMXVSPPU(w, source->w);
#endif

#else
	x = (IVP_FLOAT)source->x;
	y = (IVP_FLOAT)source->y;
	z = (IVP_FLOAT)source->z;
	w = (IVP_FLOAT)source->w;
#endif
}


#else

inline void IVP_U_Float_Point::set_to_zero() {
    k[0]=0.0f;
    k[1]=0.0f;
    k[2]=0.0f;
}

inline void IVP_U_Float_Point::set(const IVP_U_Float_Point *p_source){
    IVP_DOUBLE a = p_source->k[0];
    IVP_DOUBLE b = p_source->k[1];
    IVP_DOUBLE c = p_source->k[2];
    k[0]= (IVP_FLOAT)a;
    k[1]= (IVP_FLOAT)b;
    k[2]= (IVP_FLOAT)c;
}


inline void IVP_U_Float_Point::set_multiple(const IVP_U_Float_Point *v, IVP_DOUBLE f){
    IVP_DOUBLE a = v->k[0] * f;
    IVP_DOUBLE b = v->k[1] * f;
    IVP_DOUBLE c = v->k[2] * f;
    k[0]= (IVP_FLOAT)a;
    k[1]= (IVP_FLOAT)b;
    k[2]= (IVP_FLOAT)c;
}


inline void IVP_U_Float_Point::set_negative(const IVP_U_Float_Point *p_source){
    IVP_DOUBLE a = p_source->k[0];
    IVP_DOUBLE b = p_source->k[1];	a = -a;
    IVP_DOUBLE c = p_source->k[2];	b = -b;
                                c = -c;
    k[0]= (IVP_FLOAT)a;
    k[1]= (IVP_FLOAT)b;
    k[2]= (IVP_FLOAT)c;
}


inline void IVP_U_Float_Point::mult(IVP_DOUBLE factor){
    IVP_DOUBLE a,b,c;
    a = k[0] * factor;
    b = k[1] * factor;
    c = k[2] * factor;
    k[0] = (IVP_FLOAT)a; k[1] = (IVP_FLOAT)b; k[2] = (IVP_FLOAT)c;
}

inline IVP_DOUBLE IVP_U_Float_Point::dot_product(const IVP_U_Float_Point *v2) const {
    return( k[0]*v2->k[0] + k[1]*v2->k[1] + k[2]*v2->k[2] );
};


inline void IVP_U_Float_Point::add_multiple (const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2, IVP_DOUBLE factor2){	// vektor addition
    IVP_DOUBLE a,b,c;

    a = v2->k[0] * factor2;
    b = v2->k[1] * factor2;    a += v1->k[0];
    c = v2->k[2] * factor2;    b += v1->k[1];
                               c += v1->k[2];
    k[0] = a;
    k[1] = b;
    k[2] = c;
}


inline void IVP_U_Float_Point::set_pairwise_mult (const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2){	// pairwise multiple 
    IVP_DOUBLE a,b,c;
    a = v1->k[0] * v2->k[0];
    b = v1->k[1] * v2->k[1];
    c = v1->k[2] * v2->k[2];

    k[0] = a;
    k[1] = b;
    k[2] = c;
}




inline void IVP_U_Float_Point::add(const IVP_U_Float_Point *v1, const IVP_U_Float_Point *v2){
    IVP_DOUBLE a = v1->k[0] + v2->k[0];
    IVP_DOUBLE b = v1->k[1] + v2->k[1];
    IVP_DOUBLE c = v1->k[2] + v2->k[2];
    k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;k[2] = (IVP_FLOAT)c;  
}


inline void IVP_U_Float_Point::subtract(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2){
    IVP_DOUBLE a,b,c;
    a = v1->k[0] - v2->k[0];
    b = v1->k[1] - v2->k[1];
    c = v1->k[2] - v2->k[2];

    k[0] = (IVP_FLOAT)a;
    k[1] = (IVP_FLOAT)b;
    k[2] = (IVP_FLOAT)c;
}


inline void IVP_U_Float_Point::inline_subtract_and_mult(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2, IVP_DOUBLE factor){	// vektor addition
    IVP_DOUBLE a,b,c;
    a = (v1->k[0] - v2->k[0]);
    b = (v1->k[1] - v2->k[1]);	a *= factor;
    c = (v1->k[2] - v2->k[2]);	b *= factor;
    c *=factor;
    k[0] = a;
    k[1] = b;
    k[2] = c;
}

inline IVP_DOUBLE IVP_U_Float_Point::quad_length() const {
    return (k[0]*k[0] + k[1]*k[1] + k[2]*k[2]);
}


inline IVP_DOUBLE IVP_U_Float_Point::quad_distance_to(const IVP_U_Float_Point *p)const{
    IVP_DOUBLE a = k[0] - p->k[0];
    IVP_DOUBLE b = k[1] - p->k[1];
    IVP_DOUBLE c = k[2] - p->k[2];
    a *=a; b*= b; c*=c;
    return a+b+c;
}

inline IVP_DOUBLE IVP_U_Float_Point::quad_distance_to(const IVP_U_Float_Point3 *p)const{
	IVP_DOUBLE a = k[0] - p->k[0];
	IVP_DOUBLE b = k[1] - p->k[1];
	IVP_DOUBLE c = k[2] - p->k[2];
	a *=a; b*= b; c*=c;
	return a+b+c;
}

//////////////////////////////////////////////////////////////////////

inline IVP_DOUBLE IVP_U_Hesse::get_dist(const IVP_U_Float_Point *p) const {
    return this->dot_product(p) + hesse_val;
}

inline IVP_DOUBLE IVP_U_Float_Hesse::get_dist(const IVP_U_Float_Point *p) const {
    return this->dot_product(p) + hesse_val;
}


inline void IVP_U_Matrix::inline_vimult4( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out )const{
    IVP_DOUBLE a = p_in->k[0] - vv.k[0];
    IVP_DOUBLE b = p_in->k[1] - vv.k[1];
    IVP_DOUBLE c = p_in->k[2] - vv.k[2];
    
    p_out->k[0] = get_elem(0,0)*a + get_elem(1,0)*b + get_elem(2,0)*c;
    p_out->k[1] = get_elem(0,1)*a + get_elem(1,1)*b + get_elem(2,1)*c;
    p_out->k[2] = get_elem(0,2)*a + get_elem(1,2)*b + get_elem(2,2)*c;
};



inline void IVP_U_Matrix3::inline_vmult3( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out ) const{
	IVP_DOUBLE a = get_elem(0,0)*p_in->k[0] + get_elem(0,1)*p_in->k[1] + get_elem(0,2)*p_in->k[2];
	IVP_DOUBLE b = get_elem(1,0)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(1,2)*p_in->k[2];
	IVP_DOUBLE c = get_elem(2,0)*p_in->k[0] + get_elem(2,1)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
	p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
};



inline void IVP_U_Matrix3::inline_vimult3( const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out )const{
    IVP_DOUBLE a = get_elem(0,0)*p_in->k[0] + get_elem(1,0)*p_in->k[1] + get_elem(2,0)*p_in->k[2];
    IVP_DOUBLE b = get_elem(0,1)*p_in->k[0] + get_elem(1,1)*p_in->k[1] + get_elem(2,1)*p_in->k[2];
    IVP_DOUBLE c = get_elem(0,2)*p_in->k[0] + get_elem(1,2)*p_in->k[1] + get_elem(2,2)*p_in->k[2];
	p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
}; // eigentlich transformation



inline void IVP_U_Matrix::inline_vmult4(const IVP_U_Float_Point *p_in, IVP_U_Float_Point * p_out)const{
    
    IVP_DOUBLE h = p_in->k[0];
    IVP_DOUBLE a = h * get_elem(0,0);
    IVP_DOUBLE b = h * get_elem(1,0);
    IVP_DOUBLE c = h * get_elem(2,0);
    IVP_DOUBLE x,y;
    h = p_in->k[1]; x = h*get_elem(0,1);	y = h*get_elem(1,1);	a += x;	x = h*get_elem(2,1);	 b+=y, c+= x;
    h = p_in->k[2]; x = h*get_elem(0,2);	y = h*get_elem(1,2);	a += x;	x = h*get_elem(2,2);	 b+=y, c+= x;
    a += vv.k[0];    b += vv.k[1];    c += vv.k[2];
    p_out->k[0] = (IVP_FLOAT)a;p_out->k[1] = (IVP_FLOAT)b; p_out->k[2] = (IVP_FLOAT)c;
}


void IVP_U_Float_Point::inline_calc_cross_product(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2)
{
    IVP_DOUBLE a = v1->k[1]*v2->k[2];
    IVP_DOUBLE a2 = v2->k[1]*v1->k[2];
    IVP_DOUBLE b = v1->k[2]*v2->k[0];	
    IVP_DOUBLE b2 = v2->k[2]*v1->k[0];	a -= a2;
    IVP_DOUBLE c = v1->k[0]*v2->k[1];
    IVP_DOUBLE c2 = v2->k[0]*v1->k[1];	b -= b2;
    k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;			c -= c2;
    k[2] = (IVP_FLOAT)c;  
}

void IVP_U_Float_Point::inline_calc_cross_product_and_normize(const IVP_U_Float_Point *v1,const IVP_U_Float_Point *v2)
{
    IVP_DOUBLE a = v1->k[1]*v2->k[2];
    IVP_DOUBLE a2 = v2->k[1]*v1->k[2];
    IVP_DOUBLE b = v1->k[2]*v2->k[0];	
    IVP_DOUBLE b2 = v2->k[2]*v1->k[0];	a -= a2;
    IVP_DOUBLE c = v1->k[0]*v2->k[1];
    IVP_DOUBLE c2 = v2->k[0]*v1->k[1];	b -= b2;
    k[0] = (IVP_FLOAT)a;k[1] = (IVP_FLOAT)b;			c -= c2;
    k[2] = (IVP_FLOAT)c;
    this->normize();
}


void IVP_U_Float_Point::inline_set_vert_to_area_defined_by_three_points(const IVP_U_Float_Point *tp0,const IVP_U_Float_Point *tp1,const IVP_U_Float_Point *tp2)
{
#if 0
	unsigned int adress;
	unsigned int ali_adress;

	adress=(unsigned int)tp0;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);

	adress=(unsigned int)tp1;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);

	adress=(unsigned int)tp2;
	ali_adress=(adress & 0xfffffff0);
	IVP_ASSERT(adress==ali_adress);
#endif

	IVP_DOUBLE a0, a1, a2, b0, b1, b2;
	// calculate (not-normized) normal
	IVP_DOUBLE fp0 = tp0->k[0];
	IVP_DOUBLE fp1 = tp0->k[1];
	IVP_DOUBLE fp2 = tp0->k[2];
	a0 = tp1->k[0] - fp0;
	a1 = tp1->k[1] - fp1;
	a2 = tp1->k[2] - fp2;
	b0 = tp2->k[0] - fp0;
	b1 = tp2->k[1] - fp1;
	b2 = tp2->k[2] - fp2;

	IVP_DOUBLE c0 = b1*a2 - a1*b2;
	IVP_DOUBLE c1 = b2*a0 - a2*b0;
	IVP_DOUBLE c2 = b0*a1 - a0*b1;
	
	// calculate hesse-area
	this->k[0]=	c0;
	this->k[1]=	c1;
	this->k[2]=	c2;
}




inline void IVP_U_Quat::init(){
  x = y = z = 0.0f;
  w = 1.0f;
}

inline IVP_DOUBLE IVP_U_Quat::acos_quat(const IVP_U_Quat* q) const{ // acosinus between two quats
    return x* q->x + y * q->y + z * q->z + w * q->w;
}

inline void IVP_U_Quat::inline_set_mult_quat(const IVP_U_Quat* q1,const  IVP_U_Quat* q2) {
  IVP_U_Quat *res=this;
  IVP_DOUBLE xx,yy,zz,ww;
  xx = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y;
  yy = q1->w * q2->y + q1->y * q2->w + q1->z * q2->x - q1->x * q2->z;
  zz = q1->w * q2->z + q1->z * q2->w + q1->x * q2->y - q1->y * q2->x;
  ww = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z;
  res->x = xx;
  res->y = yy;
  res->z = zz;
  res->w = ww;
}

inline void IVP_U_Quat::inline_set_mult_quat(const IVP_U_Quat* q1,const  IVP_U_Float_Quat* q2) {
  IVP_U_Quat *res=this;
  IVP_DOUBLE xx,yy,zz,ww;
  xx = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y;
  yy = q1->w * q2->y + q1->y * q2->w + q1->z * q2->x - q1->x * q2->z;
  zz = q1->w * q2->z + q1->z * q2->w + q1->x * q2->y - q1->y * q2->x;
  ww = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z;
  res->x = xx;
  res->y = yy;
  res->z = zz;
  res->w = ww;
}


void IVP_U_Quat::normize_correct_step(int steps) {
    IVP_U_Quat *quat = this;
    IVP_DOUBLE square = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z + quat->w * quat->w;
    square *= 0.5f;
    IVP_DOUBLE factor = 1.5f - square;
    if (steps > 1)    factor += 0.5f - ( factor * factor * square );
    if (steps > 2)    factor += 0.5f - ( factor * factor * square );
    if (steps > 3)    factor += 0.5f - ( factor * factor * square );
    if (steps > 4)    factor += 0.5f - ( factor * factor * square );
    if (steps > 5)    factor += 0.5f - ( factor * factor * square );
    quat->x *= factor;
    quat->y *= factor;
    quat->z *= factor;
    quat->w *= factor;
}

void IVP_U_Float_Quat::set(const IVP_U_Quat *source){
    x = (IVP_FLOAT)source->x;
    y = (IVP_FLOAT)source->y;
    z = (IVP_FLOAT)source->z;
    w = (IVP_FLOAT)source->w;
}

#endif
