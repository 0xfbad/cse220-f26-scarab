#ifndef __PREF_LAB4_UTIL_H__
#define __PREF_LAB4_UTIL_H__

#include "globals/global_types.h"

#include "prefetcher/lab4.param.h"

void lab4_seen_add(Addr line);
Flag lab4_seen_test(Addr line);
uns pref_ipcp_queue_share(void);
void lab4_hole_fill(Addr evicted);
void lab4_hole_seen(void);
void lab4_quiet_train(Flag throttled);
Flag lab4_quiet(void);
Flag lab4_hole_ready(void);
Flag lab4_hole_low(void);
void lab4_hole_guard_train(Flag new_page);
Flag lab4_hole_guard_allow(uns bit);
Flag lab4_hole_under(uns pct);
Flag lab4_hole_band(uns bit);
uns lab4_hole_drop(Flag spp);
void lab4_scale_host(uns bit);
void lab4_scale_miss(Addr line, Addr pc);
Flag lab4_scale_next(uns part, Addr* line);
void lab4_scale_queued(Flag queued);
Flag lab4_scale_used(Addr line);
void lab4_scale_hit(Addr line, Addr pc);
Flag lab4_scale_own_fill(Addr line);
void lab4_scale_dl0_miss(Addr line, Addr pc);

#endif
