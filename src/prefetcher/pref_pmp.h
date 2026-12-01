#ifndef __PREF_PMP_H__
#define __PREF_PMP_H__

#include "pref_common.h"

void pref_pmp_init(HWP* hwp);
void pref_pmp_umlc_miss(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist);
void pref_pmp_umlc_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist);

#endif
