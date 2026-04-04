#include "mathlib/ssemath.h"

class hk_PSI_Info: protected IVP_Event_Sim {
public:
	hk_PSI_Info(const IVP_Event_Sim &sim) : IVP_Event_Sim(sim) {}

	hk_real get_inv_delta_time()const{
		return i_delta_time;
	}

	hk_real get_delta_time()const{
		return delta_time;
	}

	fltx4 get_delta_time_sse_f1()const
	{
		return LoadUnalignedFloatSIMD(&delta_time);
	}

	fltx4 get_inv_delta_time_sse_f1()const
	{
		return LoadUnalignedFloatSIMD(&i_delta_time);
	}
};
