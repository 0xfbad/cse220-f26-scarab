#include <stdlib.h>
#include <string.h>

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "prefetcher/lab4.param.h"
#include "prefetcher/pref_lab4_util.h"
#include "statistics.h"

static uns64* seen[2]; // the older half is cleared every lab4_seen_period adds, a set bit means the line is likely in the dcache
static uns seen_cur, seen_adds;

static uns seen_index(Addr line) {
  return (uns)((line * 0x9E3779B97F4A7C15ULL) >> 32) % LAB4_SEEN_BITS;
}

void lab4_seen_add(Addr line) {
  if (!seen[0]) {
    ASSERTM(0, LAB4_SEEN_BITS && LAB4_SEEN_BITS % 64 == 0, "lab4_seen_bits must be a multiple of 64\n");
    seen[0] = calloc(LAB4_SEEN_BITS / 64, sizeof(uns64));
    seen[1] = calloc(LAB4_SEEN_BITS / 64, sizeof(uns64));
  }

  if (++seen_adds >= LAB4_SEEN_PERIOD) {
    seen_adds = 0;
    seen_cur ^= 1;
    memset(seen[seen_cur], 0, LAB4_SEEN_BITS / 8);
  }

  uns i = seen_index(line);
  seen[seen_cur][i / 64] |= 1ULL << (i % 64);
}

Flag lab4_seen_test(Addr line) {
  if (!seen[0])
    return FALSE;

  uns i = seen_index(line);
  return ((seen[0][i / 64] | seen[1][i / 64]) >> (i % 64)) & 1;
}

// an llc hit leaves an empty way, holes over mlc traffic separate llc hits from dram misses
static uns hole_empty, hole_seen, hole_share;
static uns hole_raw; // share of the last closed window, 0 to 400, written only while lab4_hole_band_pct is set
// the share starts at 0 and reads as dram bound until the first window closes, the mlc next line window waits for it
static Flag hole_ready;
static uns16 cold_n, cold_new;
static uns8 cold_share;

#define QUIET_EVENT_MAX 511

static uns16 quiet_trains; // ipcp trains of the open window
static uns quiet_events, quiet_streak; // mlc events of the open window, closed windows in a row under the cut
static Flag quiet_on; // opens the ipcp class throttle

static void quiet_event(void) {
  STAT_EVENT(0, IPCP_QUIET_EVENT);
  if (quiet_events < QUIET_EVENT_MAX)
    quiet_events++;
}

// throttled is the class throttle before the bit
void lab4_quiet_train(Flag throttled) {
  if (quiet_on) {
    STAT_EVENT(0, IPCP_QUIET_TRAIN);
    if (throttled)
      STAT_EVENT(0, IPCP_QUIET_OPEN);
  }

  if (++quiet_trains)
    return;

  Flag under = quiet_events < IPCP_QUIET_CUT;
  quiet_streak = under ? MIN2(quiet_streak + 1, IPCP_QUIET_M) : 0;
  Flag on = quiet_streak >= IPCP_QUIET_M;

  STAT_EVENT(0, IPCP_QUIET_WINDOW);
  if (under)
    STAT_EVENT(0, IPCP_QUIET_UNDER);
  if (on)
    STAT_EVENT(0, IPCP_QUIET_SET);
  if (on != quiet_on)
    STAT_EVENT(0, IPCP_QUIET_FLIP);
  quiet_on = on;
  quiet_events = 0;
}

Flag lab4_quiet(void) {
  return quiet_on;
}

void lab4_hole_fill(Addr evicted) {
  if (!LAB4_HOLE)
    return;

  STAT_EVENT(0, LAB4_HOLE_FILLS);
  if (!evicted) {
    hole_empty++;
    STAT_EVENT(0, LAB4_HOLE_EMPTY);
  }
}

void lab4_hole_seen(void) {
  quiet_event();
  if (!LAB4_HOLE)
    return;

  STAT_EVENT(0, LAB4_HOLE_SEEN);
  if (++hole_seen < LAB4_HOLE_WINDOW)
    return;

  uns raw = MIN2(400, 100 * hole_empty / hole_seen);
  hole_share = (3 * hole_share + raw) / 4;
  if (LAB4_HOLE_BAND_PCT)
    hole_raw = raw;
  hole_empty = hole_seen = 0;
  hole_ready = TRUE;
}

Flag lab4_hole_ready(void) {
  return hole_ready;
}

// few holes per mlc miss or fill means the mlc lines come from dram, where less confident candidates pay
Flag lab4_hole_low(void) {
  return LAB4_HOLE && hole_share < LAB4_HOLE_PCT && pref_ipcp_queue_share() < LAB4_HOLE_DCQ;
}

void lab4_hole_guard_train(Flag new_page) {
  if (!LAB4_HOLE)
    return;

  STAT_EVENT(0, LAB4_HOLE_COLD_TRAIN);
  if (new_page)
    STAT_EVENT(0, LAB4_HOLE_COLD_NEW);

  if (LAB4_HOLE_COLD) {
    cold_new += new_page;
    if (++cold_n >= LAB4_HOLE_GUARD_WINDOW) {
      uns pct = 100 * (uns)cold_new / cold_n;
      cold_share = (3 * (uns)cold_share + pct + 2) / 4;
      cold_n = cold_new = 0;
    }
  }

  if (!lab4_hole_low())
    return;

  if (LAB4_HOLE_COLD && cold_share >= LAB4_HOLE_COLD)
    STAT_EVENT(0, LAB4_HOLE_LOW_COLD);
  if (!lab4_hole_guard_allow(1))
    STAT_EVENT(0, LAB4_HOLE_GUARD_VETO);
}

Flag lab4_hole_guard_allow(uns bit) {
  if (!(LAB4_HOLE_GUARD_MASK & bit))
    return TRUE;

  if (LAB4_HOLE_COLD && cold_share >= LAB4_HOLE_COLD)
    return FALSE;

  return TRUE;
}

Flag lab4_hole_under(uns pct) {
  return pct && lab4_hole_low() && hole_share < pct &&
         lab4_hole_guard_allow(1);
}

// the average climbs from 0 through the band, so the share of the last window must be under the cut too
Flag lab4_hole_band(uns bit) {
  return LAB4_HOLE_BAND_PCT && (LAB4_HOLE_BAND_MASK & bit) && lab4_hole_low() && hole_share < LAB4_HOLE_BAND_PCT &&
         hole_raw < LAB4_HOLE_BAND_PCT && LAB4_HOLE_COLD && cold_share < LAB4_HOLE_BAND_COLD;
}

uns lab4_hole_drop(Flag spp) {
  if (!lab4_hole_low() || !lab4_hole_guard_allow(spp ? 1 : 2))
    return 0;
  return spp ? LAB4_HOLE : LAB4_HOLE_PMP;
}

// pc b misses on the line of pc a shifted left by s plus c plus up to 2 to the s, s from 2 to 4, a burst covers that window
#define SC_RING 4      /* demand mlc misses kept as trigger candidates */
#define SC_PAIRS 8     /* vote entries */
#define SC_TRIGS 4     /* issue entries */
#define SC_WAYS 3      /* windows of an issue entry, a buffer that wraps has two */
#define SC_SHIFTS 3
#define SC_SHIFT_MIN 2
#define SC_LOCK 4      /* agreeing samples in a row that fix a shift */
#define SC_CONF 2      /* window confidence that issues */
#define SC_CONF_MAX 7
#define SC_JUMP 16     /* lines pc a must move between two votes, two streams fit a shift too */
#define SC_SPAN_MIN 64 /* lines past the range of a window that still pick it */
#define SC_PC_BITS 12
#define SC_LINE_BITS 58
#define SC_LINE_MASK N_BIT_MASK(SC_LINE_BITS)
#define SC_ADDR_BITS 52 /* line bits of an address a request can carry */
#define SC_HIST 32
#define SC_BASES 2
#define SC_LATCHES 2
#define SC_FILLS 8
#define SC_PART 4 /* burst lines one instance queues, equals pref_insert_per_cycle */
#define SC_POS_MAX 8

typedef struct {
  uns16 pc;  /* 12 bit hash */
  Addr line; /* 0 is the empty slot */
} Scale_Ev;

typedef struct {
  Flag valid;
  uns16 a, b;
  uns8 s;              /* the fixed shift, 0 while the vote runs */
  int64 d[SC_SHIFTS];  /* the last line_b minus line_a shifted by s per shift, 58 bits signed */
  uns8 run[SC_SHIFTS]; /* 0 before the first sample, else the agreeing samples in a row plus 1 */
  Addr la;
  uns8 rank; /* pairs trained later, the pairs of one train share it */
} Scale_Pair;

typedef struct {
  int64 c; /* 58 bits signed */
  uns8 conf;
  Addr alo, ahi; /* the lines of pc a it was confirmed on */
  Flag ref;
} Scale_Win;

typedef struct {
  Flag valid;
  uns16 a;
  uns8 s;
  Scale_Win w[SC_WAYS];
  uns32 hist; /* a bit per burst, newest lowest, set when one of its lines was used, nothing issues on it */
  uns8 nhist;
  Addr base[SC_BASES]; /* first line of the last bursts */
  Flag pend[SC_BASES]; /* no line of that burst was used yet */
} Scale_Trig;

typedef struct {
  Addr line; /* line of the trigger, 0 is the empty latch */
  Addr base;
  uns8 s;
  Flag cancelled;
} Scale_Latch;

typedef struct {
  Addr base;
  uns8 len; /* 0 is the empty slot */
} Scale_Fill;

// both lists keep their entries in the order they came in, the valid ones first, a removed entry closes the gap
static struct {
  Scale_Ev ring[SC_RING]; /* newest first */
  Scale_Pair pair[SC_PAIRS];
  Scale_Trig trig[SC_TRIGS];
  uns16 clock; /* 10 bits */
  Scale_Latch latch[SC_LATCHES]; /* newest first */
  Scale_Fill fill[SC_FILLS];     /* the last bursts, newest first */
  uns8 burst_i;                  /* the next line of the newest burst to queue, its length when none is left */
  Flag use; /* the umlc_hit of the same access follows a first use, it has the pc */
  uns hosts;
} scale;

static uns16 scale_pch(Addr pc) {
  return (uns16)((pc ^ (pc >> SC_PC_BITS) ^ (pc >> 2 * SC_PC_BITS)) & N_BIT_MASK(SC_PC_BITS));
}

static int64 scale_sext(uns64 x) {
  x &= SC_LINE_MASK;
  return x >> (SC_LINE_BITS - 1) ? (int64)x - ((int64)1 << SC_LINE_BITS) : (int64)x;
}

static int64 scale_abs(int64 x) {
  return x < 0 ? -x : x;
}

// first is FALSE once a pair of this train was touched, those keep rank 0 together
static void scale_pair_touch(uns n, uns old, Flag* first) {
  for (uns i = 0; i < SC_PAIRS; i++) {
    Scale_Pair* x = &scale.pair[i];
    if (i != n && x->valid && x->rank <= old && (*first || x->rank))
      x->rank++;
  }

  scale.pair[n].rank = 0;
  *first = FALSE;
}

// a full table gives up the pair trained longest ago among those that fixed no shift, NULL when all did
static Scale_Pair* scale_pair_get(uns16 a, uns16 b, Flag* first) {
  uns n = 0;
  for (; n < SC_PAIRS && scale.pair[n].valid; n++) {
    if (scale.pair[n].a == a && scale.pair[n].b == b) {
      scale_pair_touch(n, scale.pair[n].rank, first);
      return &scale.pair[n];
    }
  }

  uns old = SC_PAIRS;
  if (n == SC_PAIRS) {
    int v = -1;
    for (int i = 0; i < SC_PAIRS; i++)
      if (!scale.pair[i].s && (v < 0 || scale.pair[i].rank > scale.pair[v].rank))
        v = i;
    if (v < 0)
      return NULL;

    old = scale.pair[v].rank;
    memmove(&scale.pair[v], &scale.pair[v + 1], (SC_PAIRS - 1 - v) * sizeof(Scale_Pair));
    n = SC_PAIRS - 1;
  }

  scale.pair[n] = (Scale_Pair){.valid = TRUE, .a = a, .b = b};
  scale_pair_touch(n, old, first);
  return &scale.pair[n];
}

static Scale_Trig* scale_trig_find(uns16 a) {
  for (uns i = 0; i < SC_TRIGS && scale.trig[i].valid; i++)
    if (scale.trig[i].a == a)
      return &scale.trig[i];
  return NULL;
}

static uns scale_trig_best(const Scale_Trig* t) {
  uns best = 0;
  for (uns k = 0; k < SC_WAYS; k++)
    best = MAX2(best, t->w[k].conf);
  return best;
}

// a full table gives up the entry whose best window is weakest
static Scale_Trig* scale_trig_get(uns16 a, uns s) {
  Scale_Trig* t = scale_trig_find(a);
  if (t)
    return t;

  uns n = 0;
  while (n < SC_TRIGS && scale.trig[n].valid)
    n++;

  if (n == SC_TRIGS) {
    uns v = 0;
    for (uns i = 1; i < SC_TRIGS; i++)
      if (scale_trig_best(&scale.trig[i]) < scale_trig_best(&scale.trig[v]))
        v = i;
    memmove(&scale.trig[v], &scale.trig[v + 1], (SC_TRIGS - 1 - v) * sizeof(Scale_Trig));
    n = SC_TRIGS - 1;
    STAT_EVENT(0, LAB4_SCALE_ENTRY_EVICT);
  }

  scale.trig[n] = (Scale_Trig){.valid = TRUE, .a = a, .s = s};
  return &scale.trig[n];
}

// a window follows its samples by at most its own width, a sample outside every window costs the weakest a step
static void scale_sample(Scale_Trig* t, int64 d, Addr la) {
  int64 w = 1 << t->s;
  for (uns k = 0; k < SC_WAYS; k++) {
    Scale_Win* x = &t->w[k];
    if (!x->conf)
      continue;

    int64 off = d - x->c;
    if (off < -w || off > 2 * w)
      continue;

    if (off < 0)
      x->c = d;
    else if (off > w)
      x->c = scale_sext((uns64)(d - w));
    x->conf = MIN2(SC_CONF_MAX, x->conf + 1);
    x->alo = MIN2(x->alo, la);
    x->ahi = MAX2(x->ahi, la);
    x->ref = TRUE;
    return;
  }

  Scale_Win* x = &t->w[0];
  for (uns k = 1; k < SC_WAYS; k++)
    if (t->w[k].conf < x->conf)
      x = &t->w[k];

  if (x->conf)
    x->conf--;
  if (!x->conf)
    *x = (Scale_Win){.c = d, .conf = 1, .alo = la, .ahi = la, .ref = TRUE};
}

// line is a demand mlc miss of pc or the first use of a burst line, which hid a miss
static void scale_train(Addr pc, Addr line) {
  uns16 b = scale_pch(pc);
  Flag first = TRUE;

  // a window nothing confirmed for 1024 trains loses a step, a buffer that moved leaves its windows dead
  scale.clock = (scale.clock + 1) & 1023;
  if (!scale.clock) {
    for (uns i = 0; i < SC_TRIGS && scale.trig[i].valid; i++) {
      for (uns k = 0; k < SC_WAYS; k++) {
        Scale_Win* x = &scale.trig[i].w[k];
        if (!x->ref && x->conf)
          x->conf--;
        x->ref = FALSE;
      }
    }
  }

  for (uns i = 0; i < SC_RING; i++) {
    uns16 a = scale.ring[i].pc;
    Addr la = scale.ring[i].line;
    Flag dup = !la || a == b;
    // only the newest miss of a pc is its candidate
    for (uns j = 0; j < i && !dup; j++)
      dup = scale.ring[j].line && scale.ring[j].pc == a;
    if (dup)
      continue;

    Scale_Pair* e = scale_pair_get(a, b, &first);
    if (!e)
      continue;

    if (!e->s) {
      Flag moved = !e->run[0] || scale_abs((int64)la - (int64)e->la) >= SC_JUMP;
      e->la = la;
      if (!moved)
        continue;

      for (uns k = 0; k < SC_SHIFTS && !e->s; k++) {
        uns s = SC_SHIFT_MIN + k;
        int64 d = scale_sext(line - (la << s));
        e->run[k] = e->run[k] && scale_abs(d - e->d[k]) <= (1 << s) ? e->run[k] + 1 : 1;
        e->d[k] = d;

        if (e->run[k] > SC_LOCK) {
          e->s = s;
          STAT_EVENT(0, LAB4_SCALE_LOCK);
        }
      }

      if (!e->s)
        continue;
    }

    Scale_Trig* t = scale_trig_get(a, e->s);
    if (t->s == e->s)
      scale_sample(t, scale_sext(line - (la << t->s)), la);
  }

  memmove(&scale.ring[1], &scale.ring[0], (SC_RING - 1) * sizeof(Scale_Ev));
  scale.ring[0] = (Scale_Ev){b, line};
}

// a line close past a range counts since the range grows with the buffer, a line far from every range is a stale pointer
static int scale_window(const Scale_Trig* t, Addr line) {
  int pick = -1, strict = -1;
  uns n_in = 0, n_strict = 0;

  for (int k = 0; k < SC_WAYS; k++) {
    const Scale_Win* x = &t->w[k];
    if (x->conf < SC_CONF)
      continue;

    int64 m = MAX2((int64)SC_SPAN_MIN, (int64)((x->ahi - x->alo) >> 4));
    if ((int64)line < (int64)x->alo - m || (int64)line > (int64)x->ahi + m)
      continue;

    n_in++;
    if (line >= x->alo && line <= x->ahi && !n_strict++)
      strict = k;
    if (pick < 0 || x->conf > t->w[pick].conf)
      pick = k;
  }

  return n_in > 1 && n_strict == 1 ? strict : pick;
}

static Addr scale_base(const Scale_Trig* t, int k, Addr line) {
  return ((line << t->s) + (uns64)t->w[k].c) & SC_LINE_MASK;
}

static uns scale_burst_len(const Scale_Trig* t) {
  return MIN2((1u << t->s) + 1, LAB4_SCALE_DEG);
}

static int scale_fill_find(Addr line) {
  for (int i = 0; i < SC_FILLS; i++)
    if (((line - scale.fill[i].base) & SC_LINE_MASK) < scale.fill[i].len)
      return i;
  return -1;
}

void lab4_scale_host(uns bit) {
  scale.hosts |= bit;
}

// a latch that saw a dcache miss inside its window means the core issued the pair together and fetched the target itself
void lab4_scale_miss(Addr line, Addr pc) {
  ASSERTM(0, scale.hosts == 3, "the scaled pair class needs spp and pmp at the mlc\n");
  scale.use = FALSE;
  scale.burst_i = scale.fill[0].len;
  if (!pc)
    return;

  STAT_EVENT(0, LAB4_SCALE_TRAIN);
  if (scale_fill_find(line) >= 0)
    STAT_EVENT(0, LAB4_SCALE_MISS_BURST);
  scale_train(pc, line);

  Scale_Trig* t = scale_trig_find(scale_pch(pc));
  if (!t)
    return;

  STAT_EVENT(0, LAB4_SCALE_CALL);
  int k = scale_window(t, line);
  if (k < 0) {
    STAT_EVENT(0, LAB4_SCALE_OUT_OF_RANGE);
    return;
  }

  STAT_EVENT(0, LAB4_SCALE_TRIG);

  Flag latched = FALSE, cancelled = FALSE;
  for (uns i = 0; i < SC_LATCHES; i++) {
    Scale_Latch* l = &scale.latch[i];
    if (l->line != line)
      continue;

    latched = TRUE;
    cancelled |= l->cancelled;
    *l = (Scale_Latch){0};
  }

  if (!latched)
    STAT_EVENT(0, LAB4_SCALE_NOLATCH);
  if (cancelled) {
    STAT_EVENT(0, LAB4_SCALE_CANCEL);
    return;
  }

  if (!LAB4_SCALE_DEG)
    return;

  Addr base = (scale_base(t, k, line) + LAB4_SCALE_SKIP) & SC_LINE_MASK;
  STAT_EVENT(0, LAB4_SCALE_BURST);
  INC_STAT_EVENT(0, LAB4_SCALE_HIST_ONES, __builtin_popcount(t->hist));
  INC_STAT_EVENT(0, LAB4_SCALE_HIST_BITS, t->nhist);

  t->hist <<= 1;
  t->nhist = MIN2(SC_HIST, t->nhist + 1);
  t->base[1] = t->base[0];
  t->pend[1] = t->pend[0];
  t->base[0] = base;
  t->pend[0] = TRUE;

  memmove(&scale.fill[1], &scale.fill[0], (SC_FILLS - 1) * sizeof(Scale_Fill));
  scale.fill[0] = (Scale_Fill){base, scale_burst_len(t)};
  scale.burst_i = 0;
}

// part 0 is spp with the first SC_PART lines, part 1 is pmp with the rest, both in the umlc_miss hooks of the same miss
Flag lab4_scale_next(uns part, Addr* line) {
  uns end = MIN2(scale.fill[0].len, (part + 1) * SC_PART);
  while (scale.burst_i < end) {
    Addr l = (scale.fill[0].base + scale.burst_i) & SC_LINE_MASK;
    // no request can carry the line
    if (!l || l >> SC_ADDR_BITS) {
      STAT_EVENT(0, LAB4_SCALE_BAD_LINE);
      scale.burst_i++;
      continue;
    }

    *line = l;
    return TRUE;
  }

  return FALSE;
}

// a refusal ends the part, the inserts of this cycle or the queue are used up
void lab4_scale_queued(Flag queued) {
  if (queued) {
    STAT_EVENT(0, LAB4_SCALE_LINES);
    if (scale.burst_i >= SC_PART)
      STAT_EVENT(0, LAB4_SCALE_LINES_PMP);
    if (lab4_seen_test((scale.fill[0].base + scale.burst_i) & SC_LINE_MASK))
      STAT_EVENT(0, LAB4_SCALE_LINES_SEEN);
    scale.burst_i++;
    return;
  }

  uns end = MIN2(scale.fill[0].len, (scale.burst_i / SC_PART + 1) * SC_PART);
  INC_STAT_EVENT(0, LAB4_SCALE_QF, end - scale.burst_i);
  scale.burst_i = end;
}

// umlc_pref_hit has no pc of the demand, the umlc_hit of the same access trains
Flag lab4_scale_used(Addr line) {
  int f = scale_fill_find(line);
  if (f < 0)
    return FALSE;

  uns pos = LAB4_SCALE_SKIP + (uns)((line - scale.fill[f].base) & SC_LINE_MASK);
  STAT_EVENT(0, LAB4_SCALE_USED);
  STAT_EVENT(0, LAB4_SCALE_USED_POS0 + MIN2(pos, SC_POS_MAX));
  scale.use = TRUE;

  for (uns i = 0; i < SC_TRIGS && scale.trig[i].valid; i++) {
    Scale_Trig* t = &scale.trig[i];
    for (uns j = 0; j < SC_BASES; j++) {
      if (!t->pend[j] || ((line - t->base[j]) & SC_LINE_MASK) >= scale_burst_len(t))
        continue;

      t->pend[j] = FALSE;
      t->hist |= 1u << j;
      STAT_EVENT(0, LAB4_SCALE_BURST_USED);
      return TRUE;
    }
  }

  return TRUE;
}

// a first use of a burst line is a miss the burst hid and still a sample
void lab4_scale_hit(Addr line, Addr pc) {
  if (!scale.use)
    return;

  scale.use = FALSE;
  if (!pc || scale_fill_find(line) < 0)
    return;

  STAT_EVENT(0, LAB4_SCALE_TRAIN_USE);
  scale_train(pc, line);
}

Flag lab4_scale_own_fill(Addr line) {
  return scale_fill_find(line) >= 0;
}

// the umlc_miss of a trigger follows the dcache miss of a son issued with it and precedes one that waits on its data, so no timer
void lab4_scale_dl0_miss(Addr line, Addr pc) {
  line &= SC_LINE_MASK;
  for (uns i = 0; i < SC_LATCHES; i++) {
    Scale_Latch* l = &scale.latch[i];
    if (l->line && !l->cancelled && ((line - l->base) & SC_LINE_MASK) <= (1u << l->s)) {
      l->cancelled = TRUE;
      STAT_EVENT(0, LAB4_SCALE_LATCH_CANCEL);
    }
  }

  if (!pc || !line)
    return;

  Scale_Trig* t = scale_trig_find(scale_pch(pc));
  if (!t)
    return;

  int k = scale_window(t, line);
  if (k < 0)
    return;

  // a load that waits on the same line repeats the hook, the latch and what it saw stay
  for (uns i = 0; i < SC_LATCHES; i++)
    if (scale.latch[i].line == line)
      return;

  STAT_EVENT(0, LAB4_SCALE_LATCH);
  scale.latch[1] = scale.latch[0];
  scale.latch[0] = (Scale_Latch){line, scale_base(t, k, line), t->s, FALSE};
}
