/* spp, signature path prefetcher, kim et al, micro 2016 */

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "memory/memory.param.h"
#include "prefetcher/lab4.param.h"
#include "prefetcher/pref.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_ipcp.h"
#include "prefetcher/pref_lab4_util.h"
#include "prefetcher/pref_spp.h"
#include "statistics.h"

#define PAGE_LINES 64
#define SIG_BITS 12
#define SIG_SHIFT 3
#define ST_TAG_BITS 16
#define PT_WAYS 4
#define C_SIG_MAX 15
#define C_DELTA_MAX 15
#define GLOBAL_MAX 1023
#define FILTER_TAG_MASK 0xFFF
#define FILTER_VALID 0x1000
#define FILTER_NL 0x2000 /* set when lab4_mlc_nl queued the line of the slot */
#define NL_PEND_MAX 4
#define SPP_SCALE_HOST_BIT 1
#define SPP_SCALE_PART 0
#define NL_HOLE_BAND_BIT 2

typedef struct {
  Flag valid;
  uns tag;
  uns last_offset;
  uns sig;
  uns lru;
} Spp_St;

typedef struct {
  int delta[PT_WAYS];
  uns c_delta[PT_WAYS];
  uns c_sig;
} Spp_Pt;

static struct {
  HWP_Info* hwp_info;
  HWP_Type dest;
  Spp_St* st;
  Counter st_cycle;
  Spp_Pt* pt;
  uns16* filter;
  uns issued, useful;

  Addr nl_pend_line[NL_PEND_MAX]; // next line to issue of a refused window, 58 bits
  uns8 nl_pend_left[NL_PEND_MAX]; // 1 to 12
  uns8 nl_pend_head, nl_pend_n;
  Addr nl_chain_line; // window line of the latest first use, 58 bits, waits for its umlc_hit
  Flag nl_chain_valid;
} spp;

void pref_spp_init(HWP* hwp) {
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;

  ASSERTM(0, NUM_CORES == 1, "spp models one core\n");
  ASSERTUM(0, LAB4_HOLE_GUARD_WINDOW >= 1 && LAB4_HOLE_GUARD_WINDOW <= 2048, "lab4_hole_guard_window must be 1 to 2048\n");
  ASSERTUM(0, LAB4_HOLE_COLD <= 100, "lab4_hole_cold must be 0 to 100\n");
  ASSERTUM(0, LAB4_HOLE_GUARD_MASK <= 7, "lab4_hole_guard_mask must be 0 to 7\n");
  ASSERTUM(0, LAB4_HOLE_UNTHROTTLE_PCT <= 100, "lab4_hole_unthrottle_pct must be 0 to 100\n");
  ASSERTUM(0, LAB4_HOLE <= SPP_PF_THRESH, "lab4 hole spp drop exceeds spp_pf_thresh\n");
  ASSERTUM(0, LAB4_HOLE_PMP <= PMP_THRESH, "lab4 hole pmp drop exceeds pmp_thresh\n");
  ASSERTUM(0, LAB4_MLC_NL <= 12, "lab4_mlc_nl must be 0 to 12\n");
  ASSERTUM(0, LAB4_MLC_NL_PCT <= 100, "lab4_mlc_nl_pct must be 0 to 100\n");
  ASSERTUM(0, LAB4_MLC_NL_PEND <= NL_PEND_MAX && (!LAB4_MLC_NL_PEND || LAB4_MLC_NL),
           "lab4_mlc_nl_pend must be 0 to 4 and needs lab4_mlc_nl\n");
  ASSERTUM(0, LAB4_MLC_NL_PEND_FILL <= 4 && (!LAB4_MLC_NL_PEND_FILL || LAB4_MLC_NL_PEND),
           "lab4_mlc_nl_pend_fill must be 0 to 4 and needs lab4_mlc_nl_pend\n");
  ASSERTUM(0, LAB4_MLC_NL_CHAIN_DEG <= 12, "lab4_mlc_nl_chain_deg must be 0 to 12\n");
  ASSERTUM(0, !LAB4_HOLE_BAND_PCT || (LAB4_HOLE && LAB4_HOLE_COLD && LAB4_HOLE_BAND_PCT <= LAB4_HOLE_PCT && LAB4_HOLE_BAND_PCT <= 63),
           "lab4_hole_band_pct must be at most lab4_hole_pct and 63 and needs lab4_hole and lab4_hole_cold\n");
  ASSERTUM(0, !LAB4_HOLE_BAND_PCT || (LAB4_HOLE_BAND_COLD >= 1 && LAB4_HOLE_BAND_COLD <= 100), "lab4_hole_band_cold must be 1 to 100\n");
  ASSERTUM(0, !LAB4_HOLE_BAND_PCT || (LAB4_HOLE_BAND_MASK >= 1 && LAB4_HOLE_BAND_MASK <= 3 && (!(LAB4_HOLE_BAND_MASK & 2) || LAB4_MLC_NL)),
           "lab4_hole_band_mask must be 1 to 3, bit 2 needs lab4_mlc_nl\n");
  ASSERTUM(0, LAB4_SCALE_DEG <= 8 && LAB4_SCALE_SKIP <= 8, "lab4_scale_deg and lab4_scale_skip must be 0 to 8\n");

  hwp->hwp_info->enabled = TRUE;
  spp.hwp_info = hwp->hwp_info;
  spp.dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
  ASSERTUM(0, spp.dest == PREF_TO_UMLC, "the scaled pair class needs spp with DEST_MLC\n");
  lab4_scale_host(SPP_SCALE_HOST_BIT);

  spp.st = calloc(SPP_ST_N, sizeof(Spp_St));
  spp.pt = calloc(1 << SIG_BITS, sizeof(Spp_Pt));
  spp.filter = calloc(SPP_FILTER_N, sizeof(uns16));
}

static uns sig_update(uns sig, int delta) {
  uns d = delta < 0 ? (((uns)-delta) & 0x3F) | 0x40 : (uns)delta & 0x3F; /* 7 bit sign magnitude */
  return ((sig << SIG_SHIFT) ^ d) & ((1 << SIG_BITS) - 1);
}

// ranks count strictly newer entries, accesses in one cycle keep equal ranks
static void st_touch(Spp_St* e) {
  uns old = e->valid ? e->lru : SPP_ST_N;
  Flag fresh = spp.st_cycle != cycle_count;

  for (uns i = 0; i < SPP_ST_N; i++) {
    Spp_St* x = &spp.st[i];
    if (x != e && x->valid && x->lru <= old && (fresh || x->lru))
      x->lru++;
  }

  e->lru = 0;
  spp.st_cycle = cycle_count;
}

static Spp_St* st_access(Addr page, Flag* hit) {
  uns tag = page & ((1 << ST_TAG_BITS) - 1);
  Spp_St* victim = &spp.st[0];

  for (uns i = 0; i < SPP_ST_N; i++) {
    Spp_St* e = &spp.st[i];
    if (e->valid && e->tag == tag) {
      *hit = TRUE;
      st_touch(e);
      return e;
    }

    if (!e->valid || (victim->valid && e->lru > victim->lru))
      victim = e;
  }

  *hit = FALSE;
  st_touch(victim);
  *victim = (Spp_St){.valid = TRUE, .tag = tag};
  return victim;
}

static void pt_update(uns sig, int delta) {
  Spp_Pt* p = &spp.pt[sig];

  if (p->c_sig == C_SIG_MAX) {
    p->c_sig = (p->c_sig + 1) / 2;
    for (uns w = 0; w < PT_WAYS; w++)
      p->c_delta[w] /= 2;
  }

  p->c_sig++;
  uns victim = 0;

  for (uns w = 0; w < PT_WAYS; w++) {
    if (p->c_delta[w] && p->delta[w] == delta) {
      p->c_delta[w] = MIN2(p->c_delta[w] + 1, C_DELTA_MAX);
      return;
    }

    if (p->c_delta[w] < p->c_delta[victim])
      victim = w;
  }

  p->delta[victim] = delta;
  p->c_delta[victim] = 1;
}

static uns alpha(void) {
  return spp.issued ? MIN2(100, 100 * spp.useful / spp.issued) : 100;
}

static uns spp_thresh(void) {
  return SPP_PF_THRESH - lab4_hole_drop(TRUE);
}

static uns16 spp_filter_tag(Addr line) {
  return ((line / SPP_FILTER_N) & FILTER_TAG_MASK) | FILTER_VALID;
}

static Flag issue(Addr line, Flag nl) {
  uns slot = line % SPP_FILTER_N;
  uns16 tag = spp_filter_tag(line);

  if ((spp.filter[slot] & ~FILTER_NL) == tag) {
    STAT_EVENT(0, SPP_FILTERED);
    return TRUE;
  }

  // a line the dcache recently held would miss the exclusive mlc and come from dram again
  if (LAB4_DC_FILTER && lab4_seen_test(line)) {
    STAT_EVENT(0, LAB4_DC_FILTERED);
    return TRUE;
  }

  Flag queued = pref_addto_dest_req_queue(0, spp.dest, line, spp.hwp_info->id);
  if (!queued) {
    STAT_EVENT(0, SPP_QUEUE_FULL);
    return FALSE;
  }

  STAT_EVENT(0, SPP_ISSUED);
  spp.filter[slot] = tag;

  // window lines stay out of the accuracy that scales the spp lookahead
  if (nl)
    return TRUE;

  if (++spp.issued > GLOBAL_MAX) {
    spp.issued /= 2;
    spp.useful /= 2;
  }

  return TRUE;
}

static void spp_train(Addr line_addr, Addr load_pc) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Addr page = line / PAGE_LINES;
  uns offset = line % PAGE_LINES;
  STAT_EVENT(0, SPP_TRAIN);

  Flag hit;
  Spp_St* e = st_access(page, &hit);
  lab4_hole_guard_train(!hit);
  uns sig;

  if (hit) {
    int delta = (int)offset - (int)e->last_offset;
    if (delta == 0)
      return;

    pt_update(e->sig, delta);
    sig = sig_update(e->sig, delta);
  } else {
    // a new page seeds from the trigger pc hash, so pages of one loop share a path and different pcs stay apart
    sig = (uns)((load_pc * 0x9E3779B97F4A7C15ULL) >> 52) & ((1 << SIG_BITS) - 1);
    STAT_EVENT(0, SPP_SIG_PC_SEED);
  }

  e->sig = sig;
  e->last_offset = offset;

  // while the dcache queue refuses, mlc prefetches only compete with the dcache misses
  if (pref_ipcp_queue_pct() > LAB4_MLC_PAUSE_QPCT) {
    STAT_EVENT(0, LAB4_MLC_PAUSED);
    return;
  }

  if (LAB4_HOLE && lab4_hole_low())
    STAT_EVENT(0, LAB4_HOLE_LOW);

  uns conf = 100;
  int base = offset;

  for (uns depth = 0; depth < SPP_MAX_DEPTH; depth++) {
    Spp_Pt* p = &spp.pt[sig];
    if (!p->c_sig)
      break;

    uns best_conf = 0;
    int best_delta = 0;

    for (uns w = 0; w < PT_WAYS; w++) {
      if (!p->c_delta[w])
        continue;

      uns c = conf * p->c_delta[w] / p->c_sig;
      if (depth)
        c = c * alpha() / 100;

      if (c > best_conf) {
        best_conf = c;
        best_delta = p->delta[w];
      }

      if (c < spp_thresh())
        continue;

      int target = base + p->delta[w];
      if (target < 0 || target >= PAGE_LINES)
        continue;

      if (!issue(page * PAGE_LINES + target, FALSE))
        return;
    }

    if (best_conf < spp_thresh() || !best_delta)
      break;

    base += best_delta;
    if (base < 0 || base >= PAGE_LINES)
      break;

    sig = sig_update(sig, best_delta);
    conf = best_conf;
  }
}

// the slot of a line lab4_mlc_nl issued and nothing used or missed since
static Flag nl_held(Addr line) {
  return spp.filter[line % SPP_FILTER_N] == (spp_filter_tag(line) | FILTER_NL);
}

static Flag nl_marked(Addr line_addr) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  if (!nl_held(line))
    return FALSE;

  spp.filter[line % SPP_FILTER_N] &= ~FILTER_NL;
  return TRUE;
}

static Flag nl_gate(void) {
  return lab4_hole_ready() && (lab4_hole_under(LAB4_MLC_NL_PCT) || lab4_hole_band(NL_HOLE_BAND_BIT)) &&
         pref_ipcp_queue_pct() <= LAB4_MLC_PAUSE_QPCT;
}

static Flag nl_issue(Addr target, Flag pend, Flag fill) {
  uns16* f = &spp.filter[target % SPP_FILTER_N];
  uns16 before = *f;

  if (!issue(target, TRUE))
    return FALSE;

  // issue rewrites the slot only when the line was queued
  if (*f == before)
    return TRUE;

  STAT_EVENT(0, LAB4_MLC_NL_ISSUED);
  if (pend)
    STAT_EVENT(0, LAB4_MLC_NL_PEND_ISSUED);
  if (fill)
    STAT_EVENT(0, LAB4_MLC_NL_PEND_FILL_ISSUED);

  *f |= FILTER_NL;
  return TRUE;
}

static void nl_push(Addr line, uns left) {
  uns slot = (spp.nl_pend_head + spp.nl_pend_n) % LAB4_MLC_NL_PEND;

  if (spp.nl_pend_n == LAB4_MLC_NL_PEND) {
    STAT_EVENT(0, LAB4_MLC_NL_PEND_DROP);
    spp.nl_pend_head = (spp.nl_pend_head + 1) % LAB4_MLC_NL_PEND;
  } else {
    spp.nl_pend_n++;
  }

  STAT_EVENT(0, LAB4_MLC_NL_PEND_PUSH);
  spp.nl_pend_line[slot] = line;
  spp.nl_pend_left[slot] = left;
}

// chained is an opening fired by the first use of a window line
static void mlc_nl(Addr line_addr, Flag chained) {
  if (!nl_gate()) {
    if (!lab4_hole_ready())
      STAT_EVENT(0, LAB4_MLC_NL_WAITING);
    return;
  }

  STAT_EVENT(0, LAB4_MLC_NL_OPEN);
  if (LAB4_HOLE_BAND_PCT && !lab4_hole_under(LAB4_MLC_NL_PCT))
    STAT_EVENT(0, LAB4_HOLE_BAND_NL);

  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns deg = chained && LAB4_MLC_NL_CHAIN_DEG ? LAB4_MLC_NL_CHAIN_DEG : LAB4_MLC_NL;
  uns n = MIN2(deg, PAGE_LINES - 1 - line % PAGE_LINES);

  if (n > LAB4_MLC_NL)
    INC_STAT_EVENT(0, LAB4_MLC_NL_CHAIN_DEEP, n - LAB4_MLC_NL);

  for (uns i = 1; i <= n; i++) {
    if (!nl_issue(line + i, FALSE, FALSE)) {
      STAT_EVENT(0, LAB4_MLC_NL_CAP);
      if (LAB4_MLC_NL_PEND)
        nl_push(line + i, n - i + 1);
      return;
    }
  }
}

// the fill hooks run before the spp walk in a cycle, a limit leaves the per id inserts to the walk
static void nl_drain(uns limit, Flag fill) {
  if (!spp.nl_pend_n)
    return;

  if (fill)
    STAT_EVENT(0, LAB4_MLC_NL_PEND_FILL_CALL);

  if (!nl_gate()) {
    for (; spp.nl_pend_n; spp.nl_pend_n--)
      STAT_EVENT(0, LAB4_MLC_NL_PEND_SHUT);
    return;
  }

  uns done = 0;
  while (spp.nl_pend_n) {
    uns h = spp.nl_pend_head;
    if (!nl_issue(spp.nl_pend_line[h], TRUE, fill)) {
      STAT_EVENT(0, LAB4_MLC_NL_PEND_REFUSED);
      return;
    }

    spp.nl_pend_line[h]++;
    if (!--spp.nl_pend_left[h]) {
      spp.nl_pend_head = (h + 1) % LAB4_MLC_NL_PEND;
      spp.nl_pend_n--;
    }

    if (limit && ++done == limit)
      return;
  }
}

// the first burst lines go out under the spp id before the spp walk, the pmp hook of the same miss queues the rest
static void scale_miss(Addr line_addr, Addr load_pc) {
  Addr line;
  lab4_scale_miss(line_addr >> LOG2(DCACHE_LINE_SIZE), load_pc);

  if (lab4_scale_next(SPP_SCALE_PART, &line) && pref_ipcp_queue_pct() > LAB4_MLC_PAUSE_QPCT)
    STAT_EVENT(0, LAB4_SCALE_BURST_PAUSE);

  while (lab4_scale_next(SPP_SCALE_PART, &line))
    lab4_scale_queued(pref_addto_dest_req_queue(0, spp.dest, line, spp.hwp_info->id));
}

void pref_spp_umlc_miss(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist) {
  pref_ipcp_afp_umlc_miss(line_addr >> LOG2(DCACHE_LINE_SIZE), load_pc);

  if (spp.nl_chain_valid) {
    STAT_EVENT(0, LAB4_MLC_NL_CHAIN_DROP);
    spp.nl_chain_valid = FALSE;
  }

  lab4_hole_seen();
  if (LAB4_MLC_NL && nl_marked(line_addr))
    STAT_EVENT(0, LAB4_MLC_NL_MISS);

  scale_miss(line_addr, load_pc);
  spp_train(line_addr, load_pc);

  if (LAB4_MLC_NL)
    mlc_nl(line_addr, FALSE);
  if (LAB4_MLC_NL_PEND)
    nl_drain(0, FALSE);
}

void pref_spp_umlc_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  lab4_scale_hit(line, load_pc);
  spp_train(line_addr, load_pc);

  if (spp.nl_chain_valid && spp.nl_chain_line == line) {
    STAT_EVENT(0, LAB4_MLC_NL_CHAIN_FIRE);
    spp.nl_chain_valid = FALSE;
    mlc_nl(line_addr, TRUE);
  }

  if (LAB4_MLC_NL_PEND)
    nl_drain(0, FALSE);
}

void pref_spp_umlc_pref_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);

  // a first use of a burst line stays out of the spp accuracy and the window marks and chain
  if (lab4_scale_used(line))
    return;

  STAT_EVENT(0, SPP_USEFUL);

  // a tag with no window mark means the spp walk queued the line, not pmp
  if (spp.filter[line % SPP_FILTER_N] == spp_filter_tag(line))
    STAT_EVENT(0, SPP_USEFUL_OWN);

  // the umlc_hit of the same access opens the window, opening it here would take the per id inserts before the spp walk
  if (LAB4_MLC_NL && nl_marked(line_addr)) {
    STAT_EVENT(0, LAB4_MLC_NL_USED);
    if (spp.nl_chain_valid)
      STAT_EVENT(0, LAB4_MLC_NL_CHAIN_DROP);

    STAT_EVENT(0, LAB4_MLC_NL_CHAIN_LATCH);
    spp.nl_chain_line = line;
    spp.nl_chain_valid = TRUE;
    STAT_EVENT(0, LAB4_MLC_NL_OWN_SKIP);
    return;
  }

  if (spp.useful < spp.issued)
    spp.useful++;
}

void pref_spp_umlc_fill(uns8 proc_id, Addr fill_addr, Flag prefetch, Addr evicted_addr, uns32 metadata) {
  if (LAB4_MLC_NL_PEND_FILL)
    nl_drain(LAB4_MLC_NL_PEND_FILL, TRUE);

  if (!prefetch)
    return;

  // burst fills stay out of the hole share traffic
  if (lab4_scale_own_fill(fill_addr >> LOG2(DCACHE_LINE_SIZE))) {
    STAT_EVENT(0, LAB4_SCALE_FILL_SKIP);
    return;
  }

  // spp sees mlc prefetch fills from pmp too
  lab4_hole_seen();
}

void pref_spp_ul1_fill(uns8 proc_id, Addr fill_addr, Flag prefetch, Addr evicted_addr, uns32 metadata) {
  lab4_hole_fill(evicted_addr);
  if (LAB4_MLC_NL_PEND_FILL)
    nl_drain(LAB4_MLC_NL_PEND_FILL, TRUE);
}
