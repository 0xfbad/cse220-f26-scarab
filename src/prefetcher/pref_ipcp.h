#ifndef __PREF_IPCP_H__
#define __PREF_IPCP_H__

#include "pref_common.h"

void pref_ipcp_init(HWP* hwp);
void pref_ipcp_dl0_miss(Addr line_addr, Addr load_pc);
void pref_ipcp_dl0_hit(Addr line_addr, Addr load_pc);
void pref_ipcp_dl0_pref_hit(Addr line_addr, Addr load_pc);
uns pref_ipcp_queue_pct(void);
void pref_ipcp_afp_umlc_miss(Addr line, Addr pc);

#endif
