/* pmp, pattern merging prefetcher, jiang et al, micro 2022 */

#include <string.h>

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
#include "prefetcher/pref_pmp.h"
#include "statistics.h"

#define REGION_LINES 64
#define CNT_MAX 31
#define PC_TAG_BITS 10
#define PTT_TAG_BITS 16
#define SRC_NONE PMP_PPT_N
#define SRC_INVALID 1023 /* the top code of the 10 bit src field */

#define GATE_MIN 16
#define GATE_WINDOW 64
#define GATE_SAMPLE 8

typedef struct {
  Flag valid;
  Addr region;
  uns trigger;
  uns pc_index, pc_tag;
  uns64 bits;
  uns lru;
} Pmp_At;

typedef struct {
  uns cnt[REGION_LINES]; /* the trigger is at offset 0, so cnt[0] counts the merged generations */
} Pmp_Pattern;

typedef struct {
  uns tag;
  Pmp_Pattern p; /* a merged pattern has a non zero generation count, 0 is an empty entry */
  uns issued, useful;
} Pmp_Pc;

typedef struct {
  Addr line;
  uns16 src; /* pc pattern table index the prediction came from, SRC_NONE for the offset table */
} Pmp_Pending;

typedef struct {
  uns16 tag;
  uns16 src; /* SRC_INVALID is an empty slot */
} Pmp_Ptt;

static struct {
  HWP_Info* hwp_info;
  HWP_Type dest;
  Pmp_At* at;
  Counter at_cycle;
  Pmp_Pattern opt[REGION_LINES];
  Pmp_Pc* ppt;
  Pmp_Pending* pending;
  uns head, count;
  Pmp_Ptt* ptt;
  uns gate_tick;
} pmp;

void pref_pmp_init(HWP* hwp) {
  // trains at the mlc so footprints skip lines the dcache holds, which the exclusive mlc would refetch from dram
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;

  ASSERTM(0, NUM_CORES == 1, "pmp models one core\n");
  ASSERTM(0, PMP_PPT_N >= 512 && PMP_PPT_N < SRC_INVALID, "pmp_ppt_n must be 512 to 1022\n");

  hwp->hwp_info->enabled = TRUE;
  pmp.hwp_info = hwp->hwp_info;
  pmp.dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
  ASSERTM(0, pmp.dest == PREF_TO_UMLC, "the scaled pair class needs pmp with DEST_MLC\n");
  lab4_scale_host(2);

  pmp.at = calloc(PMP_AT_N, sizeof(Pmp_At));
  pmp.ppt = calloc(PMP_PPT_N, sizeof(Pmp_Pc));
  pmp.pending = calloc(PMP_PENDING_N, sizeof(Pmp_Pending));
  pmp.ptt = calloc(PMP_PTT_N, sizeof(Pmp_Ptt));
  for (uns i = 0; i < PMP_PTT_N; i++)
    pmp.ptt[i].src = SRC_INVALID;
}

static uns16 ptt_tag(Addr line) {
  return (line / PMP_PTT_N) & ((1 << PTT_TAG_BITS) - 1);
}

static Pmp_Ptt* ptt_find(Addr line) {
  Pmp_Ptt* t = &pmp.ptt[line % PMP_PTT_N];
  return t->src != SRC_INVALID && t->tag == ptt_tag(line) ? t : NULL;
}

/* a demand on a tagged line counts as used even while the prefetch is in flight */
static void pmp_feedback(Addr line_addr, Flag miss) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Pmp_Ptt* t = ptt_find(line);

  if (!t)
    return;

  if (miss) {
    STAT_EVENT(0, PMP_USED_MISS);
    if (lab4_hole_low())
      STAT_EVENT(0, PMP_USED_MISS_LOW);
  }
  STAT_EVENT(0, PMP_USED);

  if (t->src != SRC_NONE) {
    Pmp_Pc* e = &pmp.ppt[t->src];
    e->useful = MIN2(e->useful + 1, e->issued);
  }
  t->src = SRC_INVALID;
}

static uns64 anchor(uns64 bits, uns trigger) {
  return trigger ? (bits >> trigger) | (bits << (REGION_LINES - trigger)) : bits;
}

static void merge(Pmp_Pattern* p, uns64 anchored) {
  if (p->cnt[0] >= CNT_MAX)
    for (uns i = 0; i < REGION_LINES; i++)
      p->cnt[i] /= 2;

  for (uns i = 0; i < REGION_LINES; i++)
    if (anchored >> i & 1)
      p->cnt[i]++;
}

static uns pc_index(Addr pc) {
  return (pc ^ (pc >> 7) ^ (pc >> 15)) % PMP_PPT_N;
}

static uns pc_tag(Addr pc) {
  return (pc >> 3) & ((1 << PC_TAG_BITS) - 1);
}

static void at_retire(Pmp_At* a) {
  if (!a->valid)
    return;

  uns64 anchored = anchor(a->bits, a->trigger);
  STAT_EVENT(0, PMP_GENERATIONS);
  merge(&pmp.opt[a->trigger], anchored);
  Pmp_Pc* e = &pmp.ppt[a->pc_index];

  if (!e->p.cnt[0] || e->tag != a->pc_tag) {
    memset(e, 0, sizeof(*e));
    e->tag = a->pc_tag;
  }

  merge(&e->p, anchored);
}

static void pmp_gate_issued(uns16 src) {
  if (src == SRC_NONE)
    return;

  Pmp_Pc* e = &pmp.ppt[src];

  if (++e->issued < GATE_WINDOW)
    return;

  e->issued /= 2;
  e->useful /= 2;
}

static void drain(void) {
  while (pmp.count) {
    Pmp_Pending* p = &pmp.pending[pmp.head];
    Addr line = p->line;

    if (!pref_addto_dest_req_queue(0, pmp.dest, line, pmp.hwp_info->id))
      break;

    STAT_EVENT(0, PMP_ISSUED);
    pmp.ptt[line % PMP_PTT_N] = (Pmp_Ptt){ptt_tag(line), p->src};
    pmp_gate_issued(p->src);

    pmp.head = (pmp.head + 1) % PMP_PENDING_N;
    pmp.count--;
  }
}

static void push(Addr line, uns16 src) {
  if (pmp.count == PMP_PENDING_N) {
    STAT_EVENT(0, PMP_PENDING_FULL);
    return;
  }

  pmp.pending[(pmp.head + pmp.count) % PMP_PENDING_N] = (Pmp_Pending){line, src};
  pmp.count++;
}

static Flag pmp_gate_closed(const Pmp_Pc* e) {
  // the cold guard vetoes threshold drops but leaves the per pc gate open
  uns gate = LAB4_HOLE_G0 && lab4_hole_low() && lab4_hole_guard_allow(4) ? 0 : PMP_GATE;
  Flag poor = gate && e->issued >= GATE_MIN && 100 * e->useful < gate * e->issued;

  if (!poor)
    return FALSE;

  pmp.gate_tick = (pmp.gate_tick + 1) % GATE_SAMPLE;
  return pmp.gate_tick != 0;
}

static void predict(Addr region, uns trigger, Addr pc) {
  if (pref_ipcp_queue_pct() > LAB4_MLC_PAUSE_QPCT) {
    STAT_EVENT(0, LAB4_MLC_PAUSED);
    return;
  }

  Pmp_Pattern* p = &pmp.opt[trigger];
  uns16 src = SRC_NONE;
  Pmp_Pc* e = &pmp.ppt[pc_index(pc)];

  if (e->p.cnt[0] && e->tag == pc_tag(pc) && e->p.cnt[0] >= PMP_MIN_GEN) {
    if (pmp_gate_closed(e)) {
      STAT_EVENT(0, PMP_GATED);
      return;
    }

    p = &e->p;
    src = pc_index(pc);
    STAT_EVENT(0, PMP_PREDICT_PC);
  } else {
    STAT_EVENT(0, PMP_PREDICT_OFFSET);
  }

  if (p->cnt[0] < PMP_MIN_GEN)
    return;

  // nearest lines first, so a full pending queue drops the far ones
  for (uns dist = 1; dist < REGION_LINES; dist++) {
    for (int sign = 1; sign >= -1; sign -= 2) {
      int off = (int)trigger + sign * (int)dist;

      if (off < 0 || off >= REGION_LINES)
        continue;

      uns rel = (uns)(off - (int)trigger + REGION_LINES) % REGION_LINES;
      Addr target = region * REGION_LINES + off;

      if (100 * p->cnt[rel] / p->cnt[0] < PMP_THRESH - lab4_hole_drop(FALSE))
        continue;

      // a line the dcache recently held would miss the exclusive mlc and come from dram again
      if (LAB4_DC_FILTER && lab4_seen_test(target)) {
        STAT_EVENT(0, LAB4_DC_FILTERED);
        continue;
      }

      push(target, src);
    }
  }
}

// ranks count strictly newer entries, accesses in one cycle keep equal ranks
static void at_touch(Pmp_At* a) {
  uns old = a->valid ? a->lru : PMP_AT_N;
  Flag fresh = pmp.at_cycle != cycle_count;

  for (uns i = 0; i < PMP_AT_N; i++) {
    Pmp_At* x = &pmp.at[i];

    if (x != a && x->valid && x->lru <= old && (fresh || x->lru))
      x->lru++;
  }

  a->lru = 0;
  pmp.at_cycle = cycle_count;
}

static void pmp_train(Addr line_addr, Addr load_pc) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Addr region = line / REGION_LINES;
  uns offset = line % REGION_LINES;

  drain();

  Pmp_At* victim = &pmp.at[0];

  for (uns i = 0; i < PMP_AT_N; i++) {
    Pmp_At* a = &pmp.at[i];

    if (a->valid && a->region == region) {
      a->bits |= 1ULL << offset;
      at_touch(a);
      return;
    }

    if (!a->valid || (victim->valid && a->lru > victim->lru))
      victim = a;
  }

  at_touch(victim);
  at_retire(victim);
  *victim = (Pmp_At){.valid = TRUE, .region = region, .trigger = offset,
                     .pc_index = pc_index(load_pc), .pc_tag = pc_tag(load_pc), .bits = 1ULL << offset};
  STAT_EVENT(0, PMP_TRIGGER);

  predict(region, offset, load_pc);
  drain();
}

void pref_pmp_umlc_miss(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist) {
  Addr line;

  // burst lines the spp hook of this miss left over go first, under the pmp id
  while (lab4_scale_next(1, &line))
    lab4_scale_queued(pref_addto_dest_req_queue(0, pmp.dest, line, pmp.hwp_info->id));

  pmp_feedback(line_addr, TRUE);
  pmp_train(line_addr, load_pc);
}

void pref_pmp_umlc_hit(uns8 proc_id, Addr line_addr, Addr load_pc, uns32 global_hist) {
  pmp_feedback(line_addr, FALSE);
  pmp_train(line_addr, load_pc);
}
