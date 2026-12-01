#ifndef __PREF_SPP_H__
#define __PREF_SPP_H__

#include "pref_common.h"

void pref_spp_init(HWP* hwp);
void pref_spp_umlc_miss(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist);
void pref_spp_umlc_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist);
void pref_spp_umlc_pref_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist);
void pref_spp_ul1_fill(uns8 proc_id, Addr fill_addr, Flag prefetch, Addr evicted_addr, uns32 metadata);
void pref_spp_umlc_fill(uns8 proc_id, Addr fill_addr, Flag prefetch, Addr evicted_addr, uns32 metadata);

#endif
