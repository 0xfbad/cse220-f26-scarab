/* ipcp, instruction pointer classifier prefetcher, pakalapati and panda, isca 2020, the classes after CLASS_NL are additions */

#include <stdint.h>
#include <stdlib.h>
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
#include "statistics.h"

#define REGION_LINES 32
#define PAGE_LINES 64
#define CONF_MAX 3
#define IP_TAG_BITS 9
#define PS_HIST_MAX 16
#define GATE_MIN 16
#define GATE_WINDOW 64

#define LINE_BITS 24 /* low line bits a stored line keeps, the storage budget sets the width */
#define STRIDE_MAX 4095
#define DELTA_MAX 32767
#define DELTA_NONE (-32768)
#define PTT_TAG_BITS 16

#define TS_RING_MAX 8
#define TS_WINDOW 256
#define TS_ADJ_MAX 511
#define TF_EPOCH 32768 /* kept temporal events per general epoch */
#define TEMPO_WAYS 4
#define TEMPO_SETS 4864 /* the memo, the run class and the 13 bit sweep pointer are built for this geometry */

/* ipcp_ps_anchor, fifo entries built */
#define PS_ANC_MAX 32
#define PS_DOM_MAX ((1u << IPCP_PS_LA_BITS) - 1) /* ipcp_ps_la_hi, the top of the periodic share counter */
#define PS_DOM_ON (1u << (IPCP_PS_LA_BITS - 1)) /* the high lookahead needs the top bit */

#define PAM_COLL 32 /* memo collect slots */
#define PAM_RING_MAX 64
#define PAM_PROBES 3 /* temporal sets a line may lie in, each with its own index */
#define PAM_STEP 1217 /* lines one table span apart share their first set, the step parts them by a quarter of the table in the next */
#define PAM_WAY_TAG 11
#define PAM_WAY_DATA 52
#define PAM_CHUNKS 6 /* temporal ways one record takes at most */
#define PAM_WAY_OTHER 0
#define PAM_WAY_FREE 1
#define PAM_WAY_OWN 2
#define PAM_RUN 4 /* lines an anchor stands for at most */
#define PAM_ANCH_MAX 55 /* anchors one record decodes at most */
#define PAM_NEAR 2 /* lines around the register line that are not collected */
#define PAM_LOCK 8 /* the confidence that locks */
#define PAM_CNT_MAX 15 /* loads on one line that drop a candidate */
#define PAM_AGE 256 /* hook calls without its pc that drop a candidate */
#define PAM_WINDOW 1024 /* memo issues per used share window */
#define PAM_USED_MAX 4095

#define PT_SAMPLE 93 /* memo trial, every 93rd temporal set, the ratio scales trial uses to the table by it */
#define PT_WINDOW 256
#define PT_USED_MAX 511
#define PT_TUSED_MAX 65535
#define PT_PASS 2
#define PT_RFAIL 4

#define DBL_REGS 2 /* doubling class registers */
#define DBL_FAR 8 /* lines a step must move to vote, the top levels of a heap move less */
#define DBL_SLACK 2 /* how far the constant of a step may lie from the held one, a child pair starts on one of three lines */
#define DBL_LOCK 4 /* the confidence that issues */
#define DBL_CONF_MAX 7
#define DBL_TRIES 16 /* far steps an unlocked register may take before it is freed */
#define DBL_AGE 255 /* hook calls without its pc that free an unlocked register */
#define DBL_DEGREE 3 /* lines of a trigger */
#define DBL_OFF 64 /* triggers the class skips after a poor epoch */
#define DBL_BACK_MAX 6 /* times that count doubles while poor epochs follow each other */

#define TR_RING 33 /* run mode, lines the run ring holds */
#define TR_FAR 32 /* the events back the second successor of a run pair lies */
#define TR_LEN_MAX 63
#define TR_STREAK 2 /* epochs in a row that pass the gate and enter run mode */
#define TR_CNT_MAX 4095
#define TR_IDLE 64 /* lines a run epoch must queue to stay */
#define TR_OUT 8 /* general epochs run mode stays out after its first epoch under ipcp_tempo_run_exit */

#define SIFT_LEVELS 16 /* sift class, levels of a pop the queue holds */
#define SIFT_PEND 4 /* lines the pending register holds */
#define SIFT_LOW_BITS 23 /* low line bits a stored line keeps under the index of its window */
#define SIFT_TYPE 0x400 /* the type bit of the 11 bit tag */
#define SIFT_VOTE_MAX 7
#define SIFT_VOTE_ON 4 /* the 3 bit vote a role holds from */
#define SIFT_PC_NEAR 8 /* pc bytes a dereference lies above its array load at most */
#define SIFT_WINDOW 1024 /* queued lines per used share window */
#define SIFT_WIN_MAX 3
#define SIFT_PLAIN 0
#define SIFT_SPEC 1
#define SIFT_CHAIN 2
#define SIFT_LEAF_UNKNOWN 0
#define SIFT_LEAF_NONE 1
#define SIFT_LEAF_KIDS 2

#define IP_STRIDE_INVALID (-STRIDE_MAX - 1) /* stands for a cleared valid bit, the one 13 bit stride a train never stores */
#define PTT_CLS_INVALID CLASS_NUM /* stands for a cleared valid bit, a class id no prefetch has */

#define AFP_N_MAX 16
#define AFP_REACH 64
#define AFP_SPAN (2 * AFP_REACH)
#define AFP_LINE_BITS 30
#define AFP_TAG_MASK 0xFFF
#define AFP_RING 64
#define AFP_RING_SKIP 8
#define AFP_CAND 32
#define AFP_NOM 8
#define AFP_CTR_MAX 3
#define AFP_THR_RAISED 3
#define AFP_WINDOW 256
#define AFP_CNT_MAX 511
#define AFP_OWN_NONE AFP_N_MAX
#define AFP_STRIKE_MAX 6
#define AFP_SCORE_MAX 1023

typedef enum {
  CLASS_GS,
  CLASS_CS,
  CLASS_NL,
  CLASS_PS,
  CLASS_TEMPO,
  CLASS_SPAT,
  CLASS_DBL,
  CLASS_SIFT,
  CLASS_DFAR,
  CLASS_AFP,
  CLASS_PAMT,
  CLASS_NUM
} Ipcp_Class;

typedef enum { MODE_FULL, MODE_ONE, MODE_SAMPLE } Ipcp_Mode;

/* EV_PREF_HIT is the first hit of a prefetched line, its later hits come as EV_HIT */
typedef enum { EV_MISS, EV_HIT, EV_PREF_HIT } Ipcp_Event;

typedef struct {
  uns tag;
  Addr last_line;
  int stride;
  uns conf;
  Addr run_front;
  int64 run_step;
  int16_t hist[PS_HIST_MAX];
  uns hpos, hcount;
  uns ps_match; /* accesses whose delta matched the one a period earlier */
  uns ps_ahead; /* future accesses of the period already prefetched */
  uns g_issued, g_used;
  uns gs_rec; /* 2 bits, a countdown from the last stream train of this ip */
} Ipcp_Ip;

typedef struct {
  Flag valid;
  Addr region;
  uns64 bits;
  uns count;
  Flag tentative;
  int dir_count;
  uns last_offset;
  uns lru;
} Ipcp_Rst;

typedef struct {
  uns16 tag;
  uns8 cls; /* PTT_CLS_INVALID is an empty slot */
  uns16 ip;
} Ipcp_Ptt;

/* sift class, a level of a pop */
typedef struct {
  uns a, b;       /* the two message lines as stored lines */
  Flag va, vb, w; /* w, the second line won */
  uns leaf;
} Ipcp_Sift_Lv;

static struct {
  HWP_Info* hwp_info;
  uns q_att, q_ref, q_share;
  HWP_Type dest;
  Ipcp_Ip* ip;
  Ipcp_Rst* rst;
  Counter rst_cycle;
  Addr* filter;
  uns filter_head;
  Ipcp_Ptt* ptt;
  uns issued[CLASS_NUM];
  uns32 useful[CLASS_NUM];
  Ipcp_Mode mode[CLASS_NUM];
  uns sample_tick[CLASS_NUM];
  uns cur_ip;
  uns gate_tick;

  /* next miss table of the temporal class, a target keeps its low line bits and borrows the rest from the trigger */
  struct {
    uns tag, conf, conf2; /* an entry is valid while a confidence or next is not zero, one out of confidence keeps next at 1 */
    Addr next, next2; /* the miss that followed, and the one after it */
  } * tempo;
  uns8* tempo_lru; /* most recently used way per set */
  Addr tempo_prev, tempo_prev2;
  Ipcp_Class train_class; /* class the latest train chose, throttled or not */

  struct {
    Flag valid;
    Addr region;
    uns trig;
    uns pc_index, pc_tag;
    uns64 fp, pend;
    uns lru;
  } * spat_at; /* spatial footprint class, live regions */
  uns8* spat_opt; /* region x region counters, row = trigger offset, column 0 counts generations */
  struct {
    uns tag;
    uns8 cnt[64]; /* a merged pattern has a non zero generation count, 0 is an empty entry */
  } * spat_ppt; /* per pc patterns */

  /* ips that own periodic history, the others keep none */
  struct {
    Flag valid;
    uns ip;
    uns lru;
  } * ps_side;

  uns64 q_hist; /* dcache queue refusals of the last 64 attempts */
  Counter ins_cycle;
  uns ins_count; /* inserts of the current cycle, the memo ring waits while it is at the cap */

  /* ipcp_tempo_sel, low lines of the last distinct temporal events, 0 is an empty slot, the head is the newest */
  uns ts_ring[TS_RING_MAX];
  uns ts_head;
  uns ts_adj, ts_n; /* near events and events of the open window, 9 and 8 bits */
  Flag ts_on;       /* the last window had enough near events to leave them out */

  uns tf_ev;             /* kept events of the open epoch, 15 bits */
  uns tf_learn, tf_repl; /* table learns of the open epoch and the ones that replaced a live way, 17 bits each */
  uns tf_sweep;          /* the next set the flush sweep clears, the set count when done, 13 bits */

  /* ipcp_ps_anchor fifo, the 10 bit ip table slot and the low line an ip left on a far stride */
  struct {
    Flag valid;
    uns16 ip;
    uns anchor;
  } ps_anc[PS_ANC_MAX];
  uns ps_anc_head;
  Flag anc_ok;     /* ipcp_ps_anchor_acc, the latch that lets the anchor save lines */
  Flag anc_streak; /* the last periodic epoch reached the cut */
  uns ps_dom;      /* ipcp_ps_la_hi, up by ipcp_ps_la_up on a queued periodic line and down by ipcp_ps_la_dn on any other */

  uns pam_pc, pam_line, pam_conf, pam_cnt, pam_age; /* memo register, 16 bit pc hash, low line, confidence up to 8, loads on the line up to 15 with 0 a free register, hook calls since its pc was seen under 256 for an unlocked one */
  Flag pam_lock;
  Addr pam_high; /* the line bits above the low 24 */
  uns pam_idle, pam_wait, pam_bar; /* hook calls since a locked register last took a line in ipcp_pam_idle bits, hook calls since memo mode started or closed a window of issues in ipcp_pam_slow bits, the pc hash a slow memo barred */
  Flag pam_barred;
  uns pam_cand, pam_candn; /* the low line a locked register may jump to and the 3 bit count of loads in a row that agreed on it, before the lock the loads in a row off its walk */
  Flag pam_on, pam_done; /* pam_done, memo mode ended for the rest of the run */
  Flag pam_passed; /* a trial passed, the temporal class is off for the rest of the run */
  uns pam_iss, pam_used; /* memo issues and first uses of memo lines in the open window, 11 and 12 bits */
  /* anchors seen since the last register step, a low line and the 1 to 4 lines it stands for */
  struct {
    uns line, run;
  } pam_coll[PAM_COLL];
  uns pam_coll_n;
  /* decoded low lines waiting for the dcache queue, the oldest slot and the count */
  uns pam_ring[PAM_RING_MAX];
  uns pam_ring_head, pam_ring_n;
  uns pam_pace;   /* hook calls since a ring line was queued, saturates at ipcp_pam_pace */
  Flag pam_drain; /* a wire, the candidate being issued left the ring */

  struct {
    Flag valid, alt_valid, armed; /* armed, the last line was reached by a far step that kept or set the constant */
    uns pc, last, alt, c, conf, tries, age, vbase; /* 16 bit pc hash, low line of the last load, low line of a far load that matched nothing, 24 bit constant c of line as 2 x last plus c, confidence 0 to 7, far steps unlocked since taken or last locked 0 to 16, hook calls since its pc was seen under 255 for an unlocked one, the low line its last vote stepped from */
  } dbl[DBL_REGS];
  /* the pc hash the tries count barred from the registers */
  uns dbl_bar;
  Flag dbl_barred;
  uns dbl_off, dbl_back; /* triggers the class still skips after a poor epoch up to 4096, poor epochs in a row behind it up to 6 */

  uns tr_pc, tr_len; /* run mode, a 16 bit hash of the 64 byte code window of the last run event, the open run length with 0 for no run */
  Addr tr_ring[TR_RING]; /* lines of the last 33 events newest first, kept whole since a walk crosses the high line bits, a pair is written when both lines share them */
  uns tr_use, tr_streak; /* on time first uses of temporal lines in the open general epoch in 12 bits, epochs in a row that passed the gate in 2 bits */
  Flag tr_fed; /* a run reached ipcp_tempo_run_k in the open general epoch */
  Flag tr_on, tr_done, tr_struck; /* run mode is on, it ended for the rest of the run, a run epoch ended it once */
  uns tr_out; /* general epochs run mode still stays out, 4 bits */
  uns tr_ev, tr_iss, tr_used; /* run epoch events in ipcp_tempo_run_ep bits, queued temporal lines and their first uses on time or late in 12 bits, per run epoch in run mode where a full queued count closes it, else per general epoch for the gate */

  struct {
    Flag valid;
    uns sig;
  } sf_a[2]; /* sift class, the two array pcs as 28 bit signatures, the low 12 pc bits under a 16 bit fold of the rest */
  Flag sf_old, sf_ord_seen; /* the older slot, the bit of a far level line the other slot loaded first */
  uns sf_order, sf_c; /* the 3 bit order vote with slot 0 opening the levels at 4 or more, the constant c of the doubling registers */
  uns sf_rl, sf_rl_vote, sf_dx, sf_dx_vote, sf_arr; /* signature and 3 bit vote of the reload pc and of the sinking element pc, the signature of the last pc that is no array pc and read an array line */
  Flag sf_arr_valid;
  struct {
    Flag valid, bad;
    uns sig, line, count;
  } sf_cand; /* candidate of the open pop, signature, stored line, up to 3 accesses to it, bad for an access to another line */
  /* the windows the message lines lie in, the 35 line bits above the low 23, a valid bit and a 2 bit count each */
  struct {
    Flag valid;
    Addr high;
    uns count;
  } sf_win[2];
  Ipcp_Sift_Lv sf_lv[SIFT_LEVELS]; /* levels of the open pop, oldest first */
  uns sf_n, sf_walk, sf_end; /* their count 0 to 16, the array line of the newest level and the highest one since tracking began as low lines */
  Flag sf_walk_valid, sf_end_valid;
  /* the line of the sinking element in the open pop and the winner of the first level of the pop before, stored lines */
  uns sf_x, sf_root;
  Flag sf_x_valid, sf_root_valid;
  Ipcp_Sift_Lv sf_q[SIFT_LEVELS]; /* the closed pop the sequencer writes one table operation per hook call, its complete levels */
  uns sf_qk, sf_qx, sf_seq; /* their count, its x, the next step 0 to 18 */
  Flag sf_qx_valid, sf_busy, sf_qleaf; /* sf_qleaf, the pop ended on a leaf pair */
  /* stored lines the dcache queue refused */
  struct {
    Flag valid;
    uns line;
  } sf_pend[SIFT_PEND];
  Flag sf_armed, sf_off, sf_flush; /* sf_off, off after its own exit until run mode is entered again, sf_flush, the sweep after run mode ended under it still runs */
  uns sf_iss, sf_used; /* lines queued in the open window and the ones a load then asked for, 10 bits each */

  struct {
    Flag valid;
    uns pc, last, rank;
    int step;
  }* dfar_pc;
  struct {
    uns tag, conf;
    int step, alt;
  }* dfar_tab;
  uns dfar_off, dfar_back;

  /* anchored footprint anchors, line is the low 30 bits of the first load of its pc in the open generation, offsets run -64 to +63 */
  struct {
    Flag valid, raised;
    uns pc, line, score, sent, used;
    uns owned; /* lab4_afp_own, first uses of the window by calls a stride or stream class trains */
    uns8 ctr[AFP_SPAN];
    Flag fp[AFP_SPAN], pend[AFP_SPAN];
  } afp_an[AFP_N_MAX];
  struct {
    uns pc, line;
    Flag owned;
  } afp_ring[AFP_RING];
  uns afp_ring_head, afp_ring_n;
  struct {
    uns pc, cnt;
    Flag barred;
    uns strikes, wait; /* lab4_afp_own, frees for serving lines the stride classes own and the timer wraps the bar lasts */
  } afp_cand[AFP_CAND];
  uns16* afp_filt;
  uns afp_bar_tick, afp_last;
  Flag afp_first; /* a wire, the call line was not in the first touch filter */
  uns afp_use;    /* lab4_afp_own, a wire, the anchor whose line this call used first, AFP_OWN_NONE when none */

  Flag pam_trial;          /* memo trial, the memo runs on the sampled sets only */
  uns pt_streak, pt_rfail; /* passing windows in a row and ratio failures of the trial, 2 and 3 bits */
  uns pt_iss, pt_used;     /* issues and first uses of the open trial window, 9 bits each */
  uns pt_tused;            /* first uses of temporal lines in the open trial window, 16 bits */
} ipcp;

/* the classes ipcp_train chooses, in enum order */
static const uns class_stat[] = {IPCP_CLASS_GS, IPCP_CLASS_CS, IPCP_CLASS_NL, IPCP_CLASS_PS};

static Flag ip_valid(const Ipcp_Ip* e) {
  return e->stride != IP_STRIDE_INVALID;
}

static void ip_drop(Ipcp_Ip* e) {
  e->stride = IP_STRIDE_INVALID;
}

/* the class throttle before the quiet bit opens it */
static Flag class_throttled(void) {
  return IPCP_THROTTLE && !lab4_hole_under(LAB4_HOLE_UNTHROTTLE_PCT) && !lab4_hole_band(1);
}

static Flag ipcp_throttled(void) {
  return class_throttled() && !lab4_quiet();
}

/* the sets a line may lie in, one while a trial holds only the sampled sets */
static uns pam_probes(void) {
  return ipcp.pam_trial ? 1 : PAM_PROBES;
}

/* a memo record is one temporal way, its 11 bit tag in tag and its 52 data bits in next, pam_lent and pam_active keep the temporal class off the sets that hold records */
static uns64 pam_way_get(uns i) {
  return ipcp.tempo[i].tag | ipcp.tempo[i].next << PAM_WAY_TAG;
}

static void pam_way_put(uns i, uns64 v) {
  ipcp.tempo[i] = (typeof(*ipcp.tempo)){.tag = v & ((1 << PAM_WAY_TAG) - 1), .next = v >> PAM_WAY_TAG};
}

static Flag pam_sampled(uns line) {
  return line % TEMPO_SETS % PT_SAMPLE == 0;
}

/* TRUE while a trial holds temporal set t for the memo */
static Flag pam_lent(uns t) {
  return ipcp.pam_trial && t % PT_SAMPLE == 0;
}

/* the lent sets go back empty to both readers */
static void pam_lend_clear(void) {
  for (uns t = 0; t < TEMPO_SETS; t++) {
    if (!pam_lent(t))
      continue;

    for (uns w = 0; w < TEMPO_WAYS; w++)
      ipcp.tempo[t * TEMPO_WAYS + w] = (typeof(*ipcp.tempo)){0};
    ipcp.tempo_lru[t] = 0;
  }
}

void pref_ipcp_init(HWP* hwp) {
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE))
    return;

  ASSERTM(0, NUM_CORES == 1, "ipcp models one core\n");
  ASSERTM(0, IPCP_IP_TABLE_N && !(IPCP_IP_TABLE_N & (IPCP_IP_TABLE_N - 1)), "ipcp_ip_table_n must be a power of 2\n");
  ASSERTM(0, IPCP_PS_HIST >= 1 && IPCP_PS_HIST <= PS_HIST_MAX, "ipcp_ps_hist must be 1 to 16\n");
  ASSERTM(0, IPCP_PTT_N && IPCP_FILTER_N && IPCP_SAMPLE_N, "ipcp needs its tag table, filter and sampling\n");

  hwp->hwp_info->enabled = TRUE;

  ASSERTM(0, IPCP_TEMPO_SEL <= 63, "ipcp_tempo_sel must be 0 to 63\n");
  ASSERTM(0, IPCP_TEMPO_SEL_RING >= 1 && IPCP_TEMPO_SEL_RING <= 8, "ipcp_tempo_sel_ring must be 1 to 8\n");
  ASSERTM(0, IPCP_TEMPO_SEL_GATE <= 100, "ipcp_tempo_sel_gate must be 0 to 100\n");
  ASSERTM(0, IPCP_PS_ANCHOR <= PS_ANC_MAX && IPCP_PS_ANCHOR_MIN <= 7, "ipcp_ps_anchor is at most 32, ipcp_ps_anchor_min at most 7\n");
  ASSERTM(0, IPCP_PS_ANCHOR_ACC <= 100 && (!IPCP_PS_ANCHOR_ACC || IPCP_PS_ANCHOR), "ipcp_ps_anchor_acc is at most 100 and needs ipcp_ps_anchor\n");
  ASSERTM(0, IPCP_PS_ANCHOR_SHUT <= IPCP_PS_ANCHOR_ACC, "ipcp_ps_anchor_shut is at most ipcp_ps_anchor_acc and needs it\n");
  ASSERTM(0, !IPCP_PS_LA_HI || (IPCP_PS_LA_HI > IPCP_PS_LOOKAHEAD && IPCP_PS_LA_HI <= 63 && IPCP_PS_ANCHOR_ACC),
          "ipcp_ps_la_hi must be over ipcp_ps_lookahead, at most 63 and needs ipcp_ps_anchor_acc\n");
  ASSERTM(0, IPCP_PS_LA_UP >= 1 && IPCP_PS_LA_UP <= 7, "ipcp_ps_la_up must be 1 to 7\n");
  ASSERTM(0, IPCP_PS_LA_DN >= 1 && IPCP_PS_LA_DN <= 7, "ipcp_ps_la_dn must be 1 to 7\n");
  ASSERTM(0, IPCP_PS_LA_BITS >= 10 && IPCP_PS_LA_BITS <= 24, "ipcp_ps_la_bits must be 10 to 24\n");
  ASSERTM(0, IPCP_TEMPO_CONF >= 1, "ipcp_tempo_conf must be at least 1\n");
  ASSERTM(0, IPCP_PAM_EXIT_PCT <= 100 && IPCP_PAM_RING >= 1 && IPCP_PAM_RING <= PAM_RING_MAX && IPCP_PAM_PACE >= 1 &&
                 IPCP_PAM_PACE <= 15 && IPCP_PAM_HYST >= 1 && IPCP_PAM_HYST <= 7,
          "ipcp_pam_exit must be at most 100, ipcp_pam_ring 1 to 64, ipcp_pam_pace 1 to 15, ipcp_pam_hyst 1 to 7\n");
  ASSERTM(0, IPCP_PAM_IDLE <= 24 && IPCP_PAM_SLOW <= 26, "ipcp_pam_idle must be 0 to 24, ipcp_pam_slow 0 to 26\n");
  ASSERTM(0, IPCP_PAM_DUEL_X >= 1 && IPCP_PAM_DUEL_X <= 7, "ipcp_pam_duel_x must be 1 to 7\n");
  // the doubling class closes its epochs in class_issued
  ASSERTM(0, IPCP_DBL_QMAX <= 100 && IPCP_DBL_EXIT_PCT <= 100 && IPCP_ACC_EPOCH,
          "ipcp_dbl_qmax and ipcp_dbl_exit must be at most 100, the doubling class needs ipcp_acc_epoch\n");
  // the run ring holds a run of ipcp_tempo_run_k lines
  ASSERTM(0, IPCP_TEMPO_RUN_K >= 2 && IPCP_TEMPO_RUN_K <= TR_FAR && IPCP_TEMPO_RUN_CUT <= 100 && IPCP_TEMPO_RUN_PRES <= 100 &&
                 IPCP_TEMPO_RUN_ACC <= 100 && IPCP_TEMPO_RUN_EXIT_PCT <= 100 && IPCP_TEMPO_RUN_CONF >= 1 &&
                 IPCP_TEMPO_RUN_CONF <= CONF_MAX && IPCP_TEMPO_RUN_EP >= 15 && IPCP_TEMPO_RUN_EP <= 20 &&
                 IPCP_TEMPO_RUN_MIN <= TR_CNT_MAX,
          "ipcp_tempo_run_k must be 2 to 32, ipcp_tempo_run_cut, ipcp_tempo_run_pres, ipcp_tempo_run_acc and ipcp_tempo_run_exit at"
          " most 100, ipcp_tempo_run_conf 1 to 3, ipcp_tempo_run_ep 15 to 20, ipcp_tempo_run_min at most 4095\n");
  ASSERTM(0, IPCP_SIFT_LMIN >= 2 && IPCP_SIFT_LMIN <= 15 && IPCP_SIFT_EXIT_PCT <= 100,
          "ipcp_sift_lmin must be 2 to 15, ipcp_sift_exit at most 100\n");
  // the event counter is 9 bits, the streak 3
  ASSERTM(0, IPCP_QUIET_CUT <= 511 && IPCP_QUIET_M >= 1 && IPCP_QUIET_M <= 7, "ipcp_quiet_cut must be at most 511, ipcp_quiet_m 1 to 7\n");

  ipcp.hwp_info = hwp->hwp_info;
  ipcp.dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_DCACHE);
  ipcp.ip = calloc(IPCP_IP_TABLE_N, sizeof(Ipcp_Ip));
  ipcp.rst = calloc(IPCP_RST_N, sizeof(Ipcp_Rst));
  ipcp.filter = calloc(IPCP_FILTER_N, sizeof(Addr));
  ipcp.ptt = calloc(IPCP_PTT_N, sizeof(Ipcp_Ptt));
  ipcp.tempo = calloc(TEMPO_SETS * TEMPO_WAYS, sizeof(*ipcp.tempo));
  ipcp.tempo_lru = calloc(TEMPO_SETS, 1);
  ipcp.tf_sweep = TEMPO_SETS;
  ipcp.sf_order = SIFT_VOTE_ON;
  ipcp.ps_side = calloc(IPCP_PS_SIDE_N, sizeof(*ipcp.ps_side));

  ASSERTM(0, IPCP_SPAT_REGION == 32 || IPCP_SPAT_REGION == 64, "ipcp_spat_region must be 32 or 64\n");
  ipcp.spat_at = calloc(IPCP_SPAT_AT_N, sizeof(*ipcp.spat_at));
  ipcp.spat_opt = calloc(IPCP_SPAT_REGION * IPCP_SPAT_REGION, 1);
  ipcp.spat_ppt = calloc(IPCP_SPAT_PPT_N, sizeof(*ipcp.spat_ppt));

  // the reset state of the two tables whose invalid code is not all zeroes
  for (uns i = 0; i < IPCP_IP_TABLE_N; i++)
    ip_drop(&ipcp.ip[i]);
  for (uns i = 0; i < IPCP_PTT_N; i++)
    ipcp.ptt[i].cls = PTT_CLS_INVALID;

  // the lru rank is 6 bits, the settings charge a step table of at most 1024 entries
  ASSERTM(0, IPCP_DFAR_N >= 1 && IPCP_DFAR_N <= 64 && IPCP_DFAR_TAB_N >= 2 && IPCP_DFAR_TAB_N <= 1024 &&
                 !(IPCP_DFAR_TAB_N & (IPCP_DFAR_TAB_N - 1)) && IPCP_DFAR_CONF >= 1 && IPCP_DFAR_CONF <= 3 && IPCP_DFAR_DEG >= 1 &&
                 IPCP_DFAR_DEG <= 3 && IPCP_DFAR_QMAX <= 100 && IPCP_DFAR_EXIT_PCT <= 100,
          "ipcp_dfar_n must be 1 to 64, ipcp_dfar_tab_n a power of 2 from 2 to 1024, ipcp_dfar_conf and ipcp_dfar_deg 1 to 3,"
          " ipcp_dfar_qmax and ipcp_dfar_exit at most 100\n");
  ipcp.dfar_pc = calloc(IPCP_DFAR_N, sizeof(*ipcp.dfar_pc));
  ipcp.dfar_tab = calloc(IPCP_DFAR_TAB_N, sizeof(*ipcp.dfar_tab));

  // the anchor closed last is a 4 bit register, an issued line names its anchor in the prefetch tag ip field
  ASSERTM(0, LAB4_AFP_N >= 1 && LAB4_AFP_N <= AFP_N_MAX && LAB4_AFP_THR >= 1 && LAB4_AFP_THR <= AFP_CTR_MAX && LAB4_AFP_DEG >= 1 &&
                 LAB4_AFP_DEG <= 7 && LAB4_AFP_QMAX <= 100 && LAB4_AFP_FILT >= 1 && LAB4_AFP_FILT <= 1024,
          "lab4_afp_n must be 1 to 16, lab4_afp_thr 1 to 3, lab4_afp_deg 1 to 7, lab4_afp_qmax at most 100, lab4_afp_filt 1 to"
          " 1024\n");
  ipcp.afp_filt = calloc(LAB4_AFP_FILT, sizeof(uns16));
  ASSERTM(0, LAB4_AFP_OWN <= 100 && (!LAB4_AFP_OWN || (LAB4_AFP_OWN_MIN >= 1 && LAB4_AFP_OWN_MIN <= AFP_CNT_MAX)),
          "lab4_afp_own must be 0 to 100, lab4_afp_own_min 1 to 511\n");
  ASSERTM(0, LAB4_AFP_AGE <= 1, "lab4_afp_age must be 0 or 1\n");
  ipcp.afp_use = AFP_OWN_NONE;
}

static Addr low_line(Addr line) {
  return line & ((1ULL << LINE_BITS) - 1);
}

static uns16 ptt_tag(Addr line) {
  return (line / IPCP_PTT_N) & ((1 << PTT_TAG_BITS) - 1);
}

/* memo mode learns and issues only behind the sweep that cleared the table */
static Flag pam_active(void) {
  return ipcp.pam_on && ipcp.tf_sweep >= TEMPO_SETS;
}

/* outside a trial memo lines carry CLASS_TEMPO, the memo is then the only temporal issuer */
static Flag pam_tagged(Addr line) {
  const Ipcp_Ptt* p = &ipcp.ptt[line % IPCP_PTT_N];
  return p->cls == (ipcp.pam_trial ? CLASS_PAMT : CLASS_TEMPO) && p->tag == ptt_tag(line);
}

static Flag tempo_run_on(void) {
  return ipcp.tr_on;
}

/* run mode learns and issues only behind the sweep that cleared the table */
static Flag tempo_run_live(void) {
  return tempo_run_on() && ipcp.tf_sweep >= TEMPO_SETS;
}

/* while the sift class is armed the top tag bit types each temporal entry, 0 for run and 1 for sift */
static Flag sift_fmt(void) {
  return ipcp.sf_armed;
}

/* no valid bit, an entry out of confidence stays live through the non zero first successor tempo_mark sets */
static Flag tempo_live(const typeof(*ipcp.tempo)* t) {
  return t->conf || t->conf2 || t->next;
}

static Flag sift_typed(const typeof(*ipcp.tempo)* t) {
  return tempo_live(t) && (t->tag & SIFT_TYPE);
}

static void tempo_run_used(Flag on_time) {
  if (tempo_run_on() && !tempo_run_live())
    return;

  ipcp.tr_used = MIN2(ipcp.tr_used + 1, TR_CNT_MAX);
  if (tempo_run_live()) {
    STAT_EVENT(0, IPCP_TEMPO_RUN_USED);
    if (!on_time)
      STAT_EVENT(0, IPCP_TEMPO_RUN_LATE);
  } else if (on_time) {
    ipcp.tr_use = MIN2(ipcp.tr_use + 1, TR_CNT_MAX);
  }
}

static uns sample_next(uns* tick) {
  ++*tick;

  // the tick keeps only the bits of a power of two ipcp_sample_n, its residue equals that of the free running count
  if (!(IPCP_SAMPLE_N & (IPCP_SAMPLE_N - 1)))
    *tick &= IPCP_SAMPLE_N - 1;

  return *tick % IPCP_SAMPLE_N;
}

static uns ps_la(void) {
  return IPCP_PS_LA_HI && ipcp.anc_ok && ipcp.ps_dom >= PS_DOM_ON ? IPCP_PS_LA_HI : IPCP_PS_LOOKAHEAD;
}

static void class_backoff_epoch(uns acc, uns exit_pct, uns* off, uns* back, uns exit_stat) {
  if (acc >= exit_pct) {
    *back = 0;
    return;
  }

  *off = DBL_OFF << *back;
  *back = MIN2(*back + 1, DBL_BACK_MAX);
  STAT_EVENT(0, exit_stat);
}

static void class_ps_anchor_latch(uns acc) {
  if (!IPCP_PS_ANCHOR_ACC)
    return;

  Flag good = acc >= IPCP_PS_ANCHOR_ACC;
  Flag keep = acc >= (IPCP_PS_ANCHOR_SHUT ? IPCP_PS_ANCHOR_SHUT : IPCP_PS_ANCHOR_ACC);
  Flag was = ipcp.anc_ok;
  ipcp.anc_ok = was ? keep : good && ipcp.anc_streak;
  ipcp.anc_streak = good;

  if (ipcp.anc_ok && !was)
    STAT_EVENT(0, IPCP_PS_ANC_OPEN_EPOCH);
  if (was && !ipcp.anc_ok)
    STAT_EVENT(0, IPCP_PS_ANC_SHUT_EPOCH);
}

static void class_ps_epoch(uns acc) {
  STAT_EVENT(0, IPCP_PS_EPOCH);
  if (acc >= 30)
    STAT_EVENT(0, IPCP_PS_EPOCH_GE30);
  if (acc >= 40)
    STAT_EVENT(0, IPCP_PS_EPOCH_GE40);
  if (acc >= 50)
    STAT_EVENT(0, IPCP_PS_EPOCH_GE50);
  if (acc >= 55)
    STAT_EVENT(0, IPCP_PS_EPOCH_GE55);
  if (acc >= 60)
    STAT_EVENT(0, IPCP_PS_EPOCH_GE60);

  class_ps_anchor_latch(acc);
  if (IPCP_PS_LA_HI && ps_la() == IPCP_PS_LA_HI)
    STAT_EVENT(0, IPCP_PS_LA_DOM_EPOCH);
}

static void class_issued(Ipcp_Class c) {
  // ps_dom rises while periodic lines exceed ipcp_ps_la_dn over the sum of ipcp_ps_la_up and ipcp_ps_la_dn of the queued lines
  if (IPCP_PS_LA_HI && c == CLASS_PS)
    ipcp.ps_dom = MIN2(ipcp.ps_dom + IPCP_PS_LA_UP, PS_DOM_MAX);
  else if (IPCP_PS_LA_HI)
    ipcp.ps_dom = ipcp.ps_dom > IPCP_PS_LA_DN ? ipcp.ps_dom - IPCP_PS_LA_DN : 0;

  if (++ipcp.issued[c] < IPCP_ACC_EPOCH)
    return;

  uns acc = 100 * ipcp.useful[c] / ipcp.issued[c];
  ipcp.mode[c] = acc >= IPCP_ACC_HI ? MODE_FULL : acc >= IPCP_ACC_LO ? MODE_ONE : MODE_SAMPLE;
  if (c == CLASS_TEMPO)
    ipcp.mode[c] = acc >= IPCP_TEMPO_ACC ? MODE_FULL : MODE_SAMPLE;

  if (c == CLASS_PS)
    class_ps_epoch(acc);

  // the class reads no mode and bars no pc, an epoch under ipcp_dbl_exit pauses it, single epochs of a heap walk fall under a cut its long run share is far over
  if (c == CLASS_DBL)
    class_backoff_epoch(acc, IPCP_DBL_EXIT_PCT, &ipcp.dbl_off, &ipcp.dbl_back, IPCP_DBL_EXIT);
  if (c == CLASS_DFAR)
    class_backoff_epoch(acc, IPCP_DFAR_EXIT_PCT, &ipcp.dfar_off, &ipcp.dfar_back, IPCP_DFAR_EXIT);

  STAT_EVENT(0, IPCP_MODE_FULL + ipcp.mode[c]);
  ipcp.issued[c] = 0;
  ipcp.useful[c] = 0;
}

static void ipcp_feedback_used(const Ipcp_Ptt* p, Ipcp_Ip* owner, Flag charge, Flag pref_hit, Flag miss) {
  ipcp.useful[p->cls]++;
  if (charge)
    owner->g_used = MIN2(owner->g_used + 1, owner->g_issued);

  // the memo is the only temporal issuer while it is active
  if (pam_active() && p->cls == CLASS_TEMPO) {
    ipcp.pam_used = MIN2(ipcp.pam_used + 1, PAM_USED_MAX);
    STAT_EVENT(0, IPCP_PAM_USED);
    if (miss)
      STAT_EVENT(0, IPCP_PAM_LATE);
  }
  if (ipcp.pam_trial && p->cls == CLASS_PAMT) {
    ipcp.pt_used = MIN2(ipcp.pt_used + 1, PT_USED_MAX);
    STAT_EVENT(0, IPCP_PAM_TRIAL_USED);
    if (miss)
      STAT_EVENT(0, IPCP_PAM_TRIAL_LATE);
  }
  if (ipcp.pam_trial && p->cls == CLASS_TEMPO) {
    ipcp.pt_tused = MIN2(ipcp.pt_tused + 1, PT_TUSED_MAX);
    STAT_EVENT(0, IPCP_PAM_TRIAL_TEMPO_USED);
  }

  if (p->cls == CLASS_TEMPO)
    tempo_run_used(pref_hit);

  if (p->cls == CLASS_SIFT)
    ipcp.sf_used = MIN2(ipcp.sf_used + 1, SIFT_WINDOW - 1);

  if (p->cls == CLASS_AFP && p->ip < AFP_N_MAX && ipcp.afp_an[p->ip].valid) {
    if (LAB4_AFP_OWN)
      ipcp.afp_use = p->ip;
    ipcp.afp_an[p->ip].used = MIN2(ipcp.afp_an[p->ip].used + 1, AFP_CNT_MAX);
    ipcp.afp_an[p->ip].score = MIN2(ipcp.afp_an[p->ip].score + 1, AFP_SCORE_MAX);
  }
}

static void ipcp_feedback_redundant(const Ipcp_Ptt* p, Ipcp_Ip* owner, Flag charge) {
  // a plain hit means the prefetch found the line already cached, so it does not count as issued
  if (ipcp.issued[p->cls])
    ipcp.issued[p->cls]--;
  if (charge && owner->g_issued)
    owner->g_issued--;

  if (pam_active() && p->cls == CLASS_TEMPO) {
    ipcp.pam_iss -= ipcp.pam_iss > 0;
    STAT_EVENT(0, IPCP_PAM_REDUNDANT);
  }
  if (ipcp.pam_trial && p->cls == CLASS_PAMT)
    ipcp.pt_iss -= ipcp.pt_iss > 0;

  if (tempo_run_live() && p->cls == CLASS_TEMPO) {
    ipcp.tr_iss -= ipcp.tr_iss > 0;
    STAT_EVENT(0, IPCP_TEMPO_RUN_REDUNDANT);
  }

  // the sift window measures whether the class names the lines the walk loads, a line a load found cached counts as asked for too
  if (p->cls == CLASS_SIFT)
    ipcp.sf_used = MIN2(ipcp.sf_used + 1, SIFT_WINDOW - 1);

  if (p->cls == CLASS_AFP && p->ip < AFP_N_MAX && ipcp.afp_an[p->ip].sent)
    ipcp.afp_an[p->ip].sent--;
}

static Flag ipcp_feedback(Addr line_addr, Flag pref_hit, Flag miss) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Ipcp_Ptt* p = &ipcp.ptt[line % IPCP_PTT_N];

  if (p->cls == PTT_CLS_INVALID || p->tag != ptt_tag(line))
    return FALSE;

  Ipcp_Ip* owner = &ipcp.ip[p->ip];
  // the gate counters of an ip count only the classes its own entry trains
  Flag charge = p->cls != CLASS_TEMPO && p->cls != CLASS_SPAT && p->cls != CLASS_DBL && p->cls != CLASS_SIFT &&
                p->cls != CLASS_DFAR && p->cls != CLASS_AFP && p->cls != CLASS_PAMT;

  if (pref_hit || miss)
    ipcp_feedback_used(p, owner, charge, pref_hit, miss);
  else
    ipcp_feedback_redundant(p, owner, charge);

  STAT_EVENT(0, pref_hit ? IPCP_USED_L1 : miss ? IPCP_USED_LATE : IPCP_REDUNDANT);
  STAT_EVENT(0, (pref_hit ? IPCP_GS_USED_L1 : miss ? IPCP_GS_USED_LATE : IPCP_GS_REDUNDANT) + 4 * p->cls);

  p->cls = PTT_CLS_INVALID;
  return TRUE;
}

static void rst_touch(Ipcp_Rst* r) {
  uns old = r->valid ? r->lru : IPCP_RST_N;
  Flag fresh = ipcp.rst_cycle != cycle_count;

  for (uns i = 0; i < IPCP_RST_N; i++) {
    Ipcp_Rst* x = &ipcp.rst[i];
    // ranks count strictly newer entries, accesses in one cycle keep equal ranks
    if (x != r && x->valid && x->lru <= old && (fresh || x->lru))
      x->lru++;
  }

  r->lru = 0;
  ipcp.rst_cycle = cycle_count;
}

static Ipcp_Rst* rst_find(Addr region) {
  for (uns i = 0; i < IPCP_RST_N; i++)
    if (ipcp.rst[i].valid && ipcp.rst[i].region == region)
      return &ipcp.rst[i];

  return NULL;
}

static Flag rst_dense(const Ipcp_Rst* r) {
  return r && r->count >= IPCP_RST_DENSE;
}

static Ipcp_Rst* rst_alloc(Addr region, uns offset) {
  Ipcp_Rst* r = &ipcp.rst[0];

  for (uns i = 0; i < IPCP_RST_N; i++) {
    if (!ipcp.rst[i].valid) {
      r = &ipcp.rst[i];
      break;
    }

    if (ipcp.rst[i].lru > r->lru)
      r = &ipcp.rst[i];
  }

  // a region next to a dense one continues its stream before it is dense itself
  Ipcp_Rst* prev = rst_find(region - 1);
  Ipcp_Rst* next = rst_find(region + 1);
  int inherit = rst_dense(prev) && prev->dir_count >= 0 ? 1 : rst_dense(next) && next->dir_count < 0 ? -1 : 0;
  rst_touch(r);
  *r = (Ipcp_Rst){.valid = TRUE, .region = region, .last_offset = offset, .tentative = inherit != 0,
                  .dir_count = inherit};
  return r;
}

static int rst_update(Addr line) {
  Addr region = line / REGION_LINES;
  uns offset = line % REGION_LINES;
  Ipcp_Rst* r = rst_find(region);

  if (r)
    rst_touch(r);
  else
    r = rst_alloc(region, offset);

  if (!(r->bits >> offset & 1)) {
    r->bits |= 1ULL << offset;
    r->count++;
  }

  if (offset != r->last_offset)
    r->dir_count += offset > r->last_offset ? 1 : -1;
  r->last_offset = offset;

  if (!rst_dense(r) && !r->tentative)
    return 0;

  return r->dir_count >= 0 ? 1 : -1;
}

static Flag filter_hit(Addr key) {
  for (uns i = 0; i < IPCP_FILTER_N; i++)
    if (ipcp.filter[i] == key)
      return TRUE;

  return FALSE;
}

static void filter_add(Addr key) {
  ipcp.filter[ipcp.filter_head] = key;
  ipcp.filter_head = (ipcp.filter_head + 1) % IPCP_FILTER_N;
}

/* smoothed percent of dcache queue attempts refused */
uns pref_ipcp_queue_share(void) {
  return ipcp.q_share;
}

uns pref_ipcp_queue_pct(void) {
  return 100 * (uns)__builtin_popcountll(ipcp.q_hist) / 64;
}

#define ISSUE_Q_WINDOW 1024
#define PS_MATCH_MAX 64
#define GS_REC_TRAINS 3

/* FALSE stops the prefetches of this access, at a page end or a full queue */
static Flag issue(Addr trigger, Addr line, Ipcp_Class c) {
  // the dcache can translate a periodic run into the next page, heap levels and their messages lie anywhere
  Flag cross = c == CLASS_PS || c == CLASS_TEMPO || c == CLASS_DBL || c == CLASS_SIFT || c == CLASS_DFAR || c == CLASS_AFP ||
               c == CLASS_PAMT;

  if (!cross && line / PAGE_LINES != trigger / PAGE_LINES) {
    STAT_EVENT(0, IPCP_PAGE_STOP);
    return FALSE;
  }

  Addr key = low_line(line);

  if (filter_hit(key)) {
    STAT_EVENT(0, IPCP_FILTERED);
    return TRUE;
  }

  Flag queued = pref_addto_dest_req_queue(0, ipcp.dest, line, ipcp.hwp_info->id);

  // the pauses that read the refusal history assume class traffic only
  Flag quiet = ipcp.pam_drain || c == CLASS_SIFT || c == CLASS_AFP;

  if (!quiet)
    ipcp.q_hist = ipcp.q_hist << 1 | !queued;
  if (LAB4_HOLE && !quiet) {
    ipcp.q_ref += !queued;
    if (++ipcp.q_att >= ISSUE_Q_WINDOW) {
      ipcp.q_share = (3 * ipcp.q_share + 100 * ipcp.q_ref / ipcp.q_att) / 4;
      ipcp.q_att = ipcp.q_ref = 0;
    }
  }

  if (!queued) {
    STAT_EVENT(0, IPCP_QUEUE_FULL);
    Flag cap = ipcp.ins_cycle == cycle_count && ipcp.ins_count >= PREF_INSERT_PER_CYCLE;
    STAT_EVENT(0, cap ? IPCP_QF_CAP : IPCP_QF_DEPTH);
    if (c == CLASS_DBL)
      STAT_EVENT(0, IPCP_DBL_QF);
    if (c == CLASS_DFAR)
      STAT_EVENT(0, IPCP_DFAR_QF);
    return FALSE;
  }

  if (ipcp.ins_cycle != cycle_count) {
    ipcp.ins_cycle = cycle_count;
    ipcp.ins_count = 0;
  }

  // line 0 is accepted without an insert
  ipcp.ins_count += line != 0;
  STAT_EVENT(0, IPCP_ISSUED);
  STAT_EVENT(0, IPCP_GS_ISSUED + 4 * c);

  // a line the memo queued and no demand used keeps the memo tag when a class queues it again, the class is not charged for it
  if ((pam_active() || ipcp.pam_trial) && !ipcp.pam_drain && pam_tagged(line)) {
    STAT_EVENT(0, IPCP_PAM_KEEP_TAG);
    filter_add(key);
    return TRUE;
  }

  ipcp.ptt[line % IPCP_PTT_N] = (Ipcp_Ptt){.tag = ptt_tag(line), .cls = c, .ip = ipcp.cur_ip};
  class_issued(c);

  Ipcp_Ip* owner = &ipcp.ip[ipcp.cur_ip];
  // the accuracy gate of an ip counts only the classes ipcp_train issues for it
  Flag own = c != CLASS_TEMPO && c != CLASS_SPAT && c != CLASS_DBL && c != CLASS_SIFT && c != CLASS_DFAR &&
             c != CLASS_AFP && c != CLASS_PAMT;

  if (own && ++owner->g_issued >= GATE_WINDOW) {
    owner->g_issued /= 2;
    owner->g_used /= 2;
  }

  filter_add(key);
  return TRUE;
}

static int64 ip_low_delta(Addr to, Addr from) {
  return (int64)((to - from) << (64 - LINE_BITS)) >> (64 - LINE_BITS);
}

static void issue_run(Ipcp_Ip* e, Addr line, int64 step, uns lookahead, uns degree, Ipcp_Class c) {
  if (e->run_step != step) {
    e->run_step = step;
    e->run_front = low_line(line);
  }

  int64 k = 1;
  int64 ahead = ip_low_delta(e->run_front, low_line(line));

  if (ahead % step == 0 && ahead / step >= 1 && ahead / step <= (int64)lookahead)
    k = ahead / step + 1;

  for (uns n = 0; n < degree && k <= (int64)lookahead; n++, k++) {
    if (!issue(line, line + step * k, c))
      break;

    e->run_front = low_line(line + step * k);
  }
}

static Flag ps_next_delta(const Ipcp_Ip* e, uns at, int64* offset) {
  int d = e->hist[at];

  // a far stride is kept in the history as a marker, the walk stops at it until it has left the history
  if (d == DELTA_NONE) {
    STAT_EVENT(0, IPCP_PS_NONE_STOP);
    return FALSE;
  }

  *offset += d;
  return TRUE;
}

static void issue_periodic(Ipcp_Ip* e, Addr line, uns degree, uns lookahead, uns* ahead, Ipcp_Class c) {
  int64 offset = 0;
  uns k = 0;

  // the next deltas repeat the last period, oldest first
  for (; k < *ahead; k++)
    if (!ps_next_delta(e, (e->hpos + k) % IPCP_PS_HIST, &offset))
      return;

  for (uns n = 0; n < degree && k < lookahead; k++) {
    if (!ps_next_delta(e, (e->hpos + k) % IPCP_PS_HIST, &offset))
      return;

    if (!issue(line, line + offset, c))
      break;

    *ahead = k + 1;
    n++;
  }
}

static void ps_clear(Ipcp_Ip* e) {
  for (uns i = 0; i < PS_HIST_MAX; i++)
    e->hist[i] = 0;
  e->hpos = e->hcount = e->ps_match = e->ps_ahead = 0;
}

static void ps_side_touch(typeof(ipcp.ps_side) e) {
  uns old = e->valid ? e->lru : IPCP_PS_SIDE_N;
  for (uns i = 0; i < IPCP_PS_SIDE_N; i++) {
    typeof(ipcp.ps_side) x = &ipcp.ps_side[i];
    if (x != e && x->valid && x->lru <= old)
      x->lru++;
  }

  e->lru = 0;
}

static Flag ps_side_own(uns ip, Flag want) {
  uns victim = 0;
  for (uns i = 0; i < IPCP_PS_SIDE_N; i++) {
    if (ipcp.ps_side[i].valid && ipcp.ps_side[i].ip == ip) {
      ps_side_touch(&ipcp.ps_side[i]);
      return TRUE;
    }

    // the victim is an empty slot, else the weakest periodic match, else the oldest
    typeof(ipcp.ps_side) v = &ipcp.ps_side[victim], x = &ipcp.ps_side[i];
    uns mv = v->valid ? ipcp.ip[v->ip].ps_match : 0, mx = x->valid ? ipcp.ip[x->ip].ps_match : 0;

    if (!v->valid)
      continue;

    if (!x->valid || mx < mv || (mx == mv && x->lru > v->lru))
      victim = i;
  }

  if (!want)
    return FALSE;

  typeof(ipcp.ps_side) v = &ipcp.ps_side[victim];

  if (v->valid)
    ps_clear(&ipcp.ip[v->ip]);

  ps_side_touch(v);
  *v = (typeof(*v)){.valid = TRUE, .ip = ip};
  ps_clear(&ipcp.ip[ip]);
  STAT_EVENT(0, IPCP_PS_SIDE_ALLOC);
  return TRUE;
}

static void ps_anchor_free(uns ip) {
  for (uns i = 0; i < IPCP_PS_ANCHOR; i++) {
    if (ipcp.ps_anc[i].valid && ipcp.ps_anc[i].ip == ip) {
      ipcp.ps_anc[i].valid = FALSE;
      STAT_EVENT(0, IPCP_PS_ANC_LOST);
    }
  }
}

/* TRUE for an access the periodic history leaves out, a far stride saves the line it left and the return sets ps_stride to one delta from it */
static Flag ps_anchor(const Ipcp_Ip* e, Addr before, Addr line, int stride, int* ps_stride) {
  typeof(&ipcp.ps_anc[0]) a = NULL;
  for (uns i = 0; i < IPCP_PS_ANCHOR; i++)
    if (ipcp.ps_anc[i].valid && ipcp.ps_anc[i].ip == ipcp.cur_ip)
      a = &ipcp.ps_anc[i];

  // a read of the side table, the claim and the lru update stay with ps_side_own
  Flag has = FALSE;
  for (uns i = 0; i < IPCP_PS_SIDE_N; i++)
    has = has || (ipcp.ps_side[i].valid && ipcp.ps_side[i].ip == ipcp.cur_ip);

  if (a && !has) {
    a->valid = FALSE;
    STAT_EVENT(0, IPCP_PS_ANC_LOST);
    return FALSE;
  }

  if (a) {
    int back = (int)ip_low_delta(low_line(line), a->anchor);

    if (abs(back) <= DELTA_MAX) {
      *ps_stride = back;
      a->valid = FALSE;
      STAT_EVENT(0, IPCP_PS_ANC_RETURN);
      return back == 0;
    }

    if (abs(stride) > DELTA_MAX) {
      STAT_EVENT(0, IPCP_PS_ANC_STAY);
      return TRUE;
    }

    // a near stride far from the saved line, the ip moved for good
    a->valid = FALSE;
    STAT_EVENT(0, IPCP_PS_ANC_MOVED);
    return FALSE;
  }

  if (!has || abs(stride) <= DELTA_MAX || e->ps_match < IPCP_PS_ANCHOR_MIN)
    return FALSE;

  // gs_rec is read before this access sets its class, the count ignores the latch below
  STAT_EVENT(0, IPCP_PS_ANC_OPEN_GS0 + e->gs_rec);

  if (IPCP_PS_ANCHOR_ACC && !ipcp.anc_ok) {
    STAT_EVENT(0, IPCP_PS_ANC_GATED);
    return FALSE;
  }

  typeof(&ipcp.ps_anc[0]) n = &ipcp.ps_anc[ipcp.ps_anc_head];

  if (n->valid)
    STAT_EVENT(0, IPCP_PS_ANC_LOST);
  *n = (typeof(*n)){.valid = TRUE, .ip = ipcp.cur_ip, .anchor = before};
  ipcp.ps_anc_head = (ipcp.ps_anc_head + 1) % IPCP_PS_ANCHOR;
  STAT_EVENT(0, IPCP_PS_ANC_START);
  return TRUE;
}

static int ip_stride(const Ipcp_Ip* e, Addr line) {
  return (int)ip_low_delta(low_line(line), e->last_line);
}

static uns ip_slot(Addr pc, uns* tag) {
  *tag = (pc >> LOG2(IPCP_IP_TABLE_N)) & ((1 << IP_TAG_BITS) - 1);
  return pc & (IPCP_IP_TABLE_N - 1);
}

static Ipcp_Ip* ip_find(Addr pc) {
  uns tag;
  Ipcp_Ip* e = &ipcp.ip[ip_slot(pc, &tag)];
  return ip_valid(e) && e->tag == tag ? e : NULL;
}

static void ip_learn_stride(Ipcp_Ip* e, int stride) {
  if (stride == e->stride) {
    e->conf = MIN2(e->conf + 1, CONF_MAX);
  } else if (e->conf > 0) {
    e->conf--;
  } else if (abs(stride) <= STRIDE_MAX) {
    e->stride = stride;
  }
}

static void ps_hist_train(Ipcp_Ip* e, int ps_stride) {
  // a byte stride that is a multiple of 8 bytes repeats its line deltas every 8 accesses, the default ipcp_ps_hist
  if (e->hcount >= IPCP_PS_HIST) {
    if (e->hist[e->hpos] == ps_stride && abs(ps_stride) <= DELTA_MAX) {
      e->ps_match = MIN2(e->ps_match + 1, PS_MATCH_MAX);
    } else {
      // one access the core reordered breaks two matches, so a mismatch only halves the confidence
      e->ps_match /= 2;
      e->ps_ahead = 0;
    }
  }

  e->hist[e->hpos] = abs(ps_stride) <= DELTA_MAX ? ps_stride : DELTA_NONE;
  e->hpos = (e->hpos + 1) % IPCP_PS_HIST;
  e->hcount = MIN2(e->hcount + 1, IPCP_PS_HIST);
}

static Flag ps_hist_constant(const Ipcp_Ip* e) {
  Flag constant = TRUE;
  for (uns i = 1; i < IPCP_PS_HIST; i++)
    constant = constant && e->hist[i] == e->hist[0];

  return constant;
}

static void ipcp_train(Addr line_addr, Addr load_pc) {
  Flag thr = ipcp_throttled();
  if (LAB4_HOLE_UNTHROTTLE_PCT && lab4_hole_under(LAB4_HOLE_UNTHROTTLE_PCT))
    STAT_EVENT(0, LAB4_HOLE_UNDER_UNTHROTTLE);

  if (!load_pc)
    return;

  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  STAT_EVENT(0, IPCP_TRAIN);
  lab4_quiet_train(class_throttled());
  ipcp.train_class = CLASS_NUM;
  int dir = rst_update(line);

  uns tag;
  ipcp.cur_ip = ip_slot(load_pc, &tag);
  Ipcp_Ip* e = &ipcp.ip[ipcp.cur_ip];
  Flag conflict = ip_valid(e) && e->tag != tag;

  if (conflict) {
    STAT_EVENT(0, IPCP_IP_CONFLICT);
    ip_drop(e);
    return;
  }

  if (!ip_valid(e)) {
    *e = (Ipcp_Ip){.tag = tag, .last_line = low_line(line)};
    STAT_EVENT(0, IPCP_IP_ALLOC);
    if (IPCP_PS_ANCHOR)
      ps_anchor_free(ipcp.cur_ip);
    return;
  }

  int stride = ip_stride(e, line);

  if (stride == 0) {
    // a repeat load to the same line keeps the class the ip state implies, so spatial still yields to its run
    ipcp.train_class = dir ? CLASS_GS : e->conf > 1 ? CLASS_CS : e->ps_match >= IPCP_PS_CONF ? CLASS_PS : CLASS_NUM;
    return;
  }

  int ps_stride = stride;
  Flag ps_skip = FALSE;
  Addr before = e->last_line;
  e->last_line = low_line(line);

  ip_learn_stride(e, stride);

  if (IPCP_PS_ANCHOR)
    ps_skip = ps_anchor(e, before, line, stride, &ps_stride);

  // only ips holding a side table slot keep a history, a confident stride or a dense region never claims one
  Flag owns = ps_side_own(ipcp.cur_ip, !dir && e->conf <= 1);

  if (owns && !ps_skip)
    ps_hist_train(e, ps_stride);

  if (e->ps_ahead && !ps_skip)
    e->ps_ahead--;

  // an access left out of the history issues the class the rest of the entry gives, never a periodic run from its line
  Flag periodic = IPCP_PS && e->ps_match >= IPCP_PS_CONF && !ps_skip;

  // a single repeated delta is a constant stride, the stride class covers it with its own lookahead and accuracy
  if (ps_hist_constant(e))
    periodic = FALSE;

  Ipcp_Class c = dir ? CLASS_GS : periodic ? CLASS_PS : e->conf > 1 ? CLASS_CS : CLASS_NL;

  if (c == CLASS_NL && !IPCP_NL)
    return;

  STAT_EVENT(0, class_stat[c]);
  ipcp.train_class = c;

  // an ip that streamed in its last three trains is still sweeping, spatial would fetch its lines ahead of the run
  if (c == CLASS_GS)
    e->gs_rec = GS_REC_TRAINS;
  else if (c == CLASS_NL && e->gs_rec)
    e->gs_rec--;

  if (IPCP_IP_GATE && e->g_issued >= GATE_MIN && 100 * e->g_used < IPCP_IP_GATE * e->g_issued &&
      sample_next(&ipcp.gate_tick)) {
    STAT_EVENT(0, IPCP_IP_GATED);
    return;
  }

  uns degree = c == CLASS_GS   ? IPCP_GS_DEGREE
               : c == CLASS_CS ? IPCP_CS_DEGREE
               : c == CLASS_PS ? IPCP_PS_DEGREE
                               : IPCP_NL_DEGREE;

  if (c != CLASS_PS && !ps_skip)
    e->ps_ahead = 0;

  if (thr && ipcp.mode[c] == MODE_SAMPLE && sample_next(&ipcp.sample_tick[c])) {
    STAT_EVENT(0, IPCP_SAMPLE_SKIP);
    return;
  }

  if (thr && ipcp.mode[c] != MODE_FULL)
    degree = 1;

  if (c == CLASS_PS) {
    // an ahead count above a lookahead that dropped back issues nothing until the accesses walk it down
    uns la = ps_la();
    if (IPCP_PS_LA_HI)
      STAT_EVENT(0, la == IPCP_PS_LA_HI ? IPCP_PS_LA_HI_CALL : IPCP_PS_LA_LO_CALL);
    issue_periodic(e, line, degree, la, &e->ps_ahead, CLASS_PS);
  } else if (c == CLASS_GS) {
    issue_run(e, line, dir, IPCP_GS_LOOKAHEAD, degree, c);
  } else if (c == CLASS_CS) {
    issue_run(e, line, e->stride, IPCP_CS_LOOKAHEAD, degree, c);
  } else {
    for (uns k = 1; k <= degree; k++)
      if (!issue(line, line + k, c))
        break;
  }
}

static uns tempo_cmax(const typeof(*ipcp.tempo)* t) {
  return MAX2(t->conf, t->conf2);
}

static void tempo_mark(typeof(ipcp.tempo) t) {
  if (t->conf || t->conf2)
    return;

  // every confidence is 0 here, so next is free to hold the mark tempo_live reads
  t->next = 1;
  STAT_EVENT(0, LAB4_VENC_TEMPO_MARK);
}

static typeof(ipcp.tempo) tempo_find(Addr line, uns* set, uns* tag) {
  uns64 h = line * 0x9E3779B97F4A7C15ULL;
  *tag = (uns)(h >> 50) & 0x7FF;

  // sift class, the general and run entries are type 0 while the class is armed
  if (sift_fmt())
    *tag &= SIFT_TYPE - 1;

  *set = (h >> 20) % TEMPO_SETS;

  if (pam_lent(*set)) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_LENT_MISS);
    return NULL;
  }

  for (uns w = 0; w < TEMPO_WAYS; w++) {
    typeof(ipcp.tempo) t = &ipcp.tempo[*set * TEMPO_WAYS + w];
    if (tempo_live(t) && t->tag == *tag) {
      ipcp.tempo_lru[*set] = w;
      return t;
    }
  }

  return NULL;
}

static void tempo_weaken(typeof(ipcp.tempo) t) {
  if (t->conf)
    t->conf--;
  if (t->conf2)
    t->conf2--;

  tempo_mark(t);
}

static uns tempo_victim(typeof(ipcp.tempo) a, uns set) {
  uns w = 0;
  Flag fmt = sift_fmt();

  // sift class, a way holding a sift entry is not for this class to take or weaken
  while (fmt && w < TEMPO_WAYS && sift_typed(&a[w]))
    w++;

  for (uns i = w + 1; i < TEMPO_WAYS; i++) {
    if (fmt && sift_typed(&a[i]))
      continue;

    uns ci = tempo_live(&a[i]) ? tempo_cmax(&a[i]) + 1 : 0;
    uns cw = tempo_live(&a[w]) ? tempo_cmax(&a[w]) + 1 : 0;

    // an invalid way first, then the weakest, a tie between valid ways goes to one other than the last used
    if (ci < cw || (ci == cw && cw && w == ipcp.tempo_lru[set]))
      w = i;
  }

  return w;
}

/* TRUE only when the learn replaced a live way, not when it learned */
static Flag tempo_learn(Addr src, Addr line, uns k) {
  uns set, tag;
  Flag repl = FALSE;
  typeof(ipcp.tempo) t = tempo_find(src, &set, &tag);
  typeof(ipcp.tempo) a = &ipcp.tempo[set * TEMPO_WAYS];

  if (pam_lent(set))
    return FALSE;

  if (!t) {
    uns w = tempo_victim(a, set);

    if (w == TEMPO_WAYS) {
      STAT_EVENT(0, IPCP_SIFT_RUN_FULL);
      return FALSE;
    }

    // a confident entry survives one conflicting pair, as the ip table does
    if (tempo_live(&a[w]) && tempo_cmax(&a[w]) > 0) {
      tempo_weaken(&a[w]);
      return FALSE;
    }

    t = &a[w];
    repl = tempo_live(t);
    if (repl)
      STAT_EVENT(0, IPCP_TEMPO_REPL);
    *t = (typeof(*t)){.tag = tag};
  }

  Addr code = low_line(line);
  Addr* nx = k ? &t->next2 : &t->next;
  uns* cf = k ? &t->conf2 : &t->conf;

  if (*cf && *nx == code) {
    *cf = MIN2(*cf + 1, CONF_MAX);
  } else if (*cf) {
    (*cf)--;
    tempo_mark(t);
  } else {
    *nx = code;
    *cf = 1;
    ipcp.tempo_lru[set] = t - a;
  }

  return repl;
}

static Flag tempo_sel_on(void) {
  return !IPCP_TEMPO_SEL_GATE || ipcp.ts_on;
}

/* a call that is not a repeat advances the ring, so one call per event */
static Flag tempo_sel_skip(Addr line) {
  uns low = low_line(line);

  // the hooks fire several times per missing line, a left out line never reaches tempo_prev, so its repeats stop here
  if (low && low == ipcp.ts_ring[ipcp.ts_head])
    return TRUE;

  Flag adj = FALSE;

  for (uns i = 0; i < IPCP_TEMPO_SEL_RING; i++) {
    int d = (int)((int64)((uns64)(low - ipcp.ts_ring[i]) << (64 - LINE_BITS)) >> (64 - LINE_BITS));
    adj = adj || (ipcp.ts_ring[i] && abs(d) <= (int)IPCP_TEMPO_SEL);
  }

  ipcp.ts_head = (ipcp.ts_head + 1) % IPCP_TEMPO_SEL_RING;
  ipcp.ts_ring[ipcp.ts_head] = low;

  STAT_EVENT(0, IPCP_TEMPO_SEL_EVENTS);
  if (adj)
    STAT_EVENT(0, IPCP_TEMPO_SEL_ADJ);
  ipcp.ts_adj = MIN2(ipcp.ts_adj + adj, TS_ADJ_MAX);

  if (++ipcp.ts_n == TS_WINDOW) {
    ipcp.ts_on = 100 * ipcp.ts_adj >= IPCP_TEMPO_SEL_GATE * TS_WINDOW;
    ipcp.ts_adj = ipcp.ts_n = 0;
    if (tempo_sel_on())
      STAT_EVENT(0, IPCP_TEMPO_SEL_ON);
  }

  if (!tempo_sel_on() || !adj)
    return FALSE;

  STAT_EVENT(0, IPCP_TEMPO_SEL_SKIP);
  return TRUE;
}

/* an epoch passes when the general class replaces entries at a high rate, its lines go unused and a run was seen */
static void tempo_run_gate(void) {
  Flag low = 100 * ipcp.tr_use < IPCP_TEMPO_RUN_CUT * ipcp.tf_repl;
  Flag pres = 100 * ipcp.tf_repl >= IPCP_TEMPO_RUN_PRES * ipcp.tf_learn;
  // a class starting on an empty table queues few lines at first, their used share says nothing
  Flag thin = IPCP_TEMPO_RUN_ACC && ipcp.tr_iss < IPCP_TEMPO_RUN_MIN;
  Flag under = 100 * ipcp.tr_used < IPCP_TEMPO_RUN_ACC * ipcp.tr_iss;
  // used counts late lines too, a late class is not wrong and run mode would clear a table that predicts
  Flag wrong = !IPCP_TEMPO_RUN_ACC || (under && !thin);
  Flag pass = low && pres && wrong && ipcp.tr_fed;

  STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH);
  if (low)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_LOW);
  if (pres)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_PRES);
  if (wrong)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_WRONG);
  if (ipcp.tr_fed)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_FED);
  if (low && pres) {
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_BOTH);
    if (thin)
      STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_THIN);
    else
      STAT_EVENT(0, IPCP_TEMPO_RUN_ACC_0 + (ipcp.tr_iss ? MIN2(10 * ipcp.tr_used / ipcp.tr_iss, 9) : 9));
    if (thin && under && ipcp.tr_fed)
      STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_FLOOR);
  }
  if (pass)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_PASS);

  ipcp.tr_streak = pass ? MIN2(ipcp.tr_streak + 1, TR_STREAK) : 0;
  ipcp.tr_use = ipcp.tr_iss = ipcp.tr_used = 0;
  ipcp.tr_fed = FALSE;

  if (ipcp.tr_out) {
    ipcp.tr_out--;
    STAT_EVENT(0, IPCP_TEMPO_RUN_EPOCH_OUT);
    return;
  }

  if (ipcp.tr_streak < TR_STREAK || ipcp.tr_done)
    return;

  STAT_EVENT(0, IPCP_TEMPO_RUN_ENTER);
  ipcp.tr_on = TRUE;
  // sift class, a class that left on its own may arm again
  ipcp.sf_off = FALSE;
  ipcp.tr_streak = 0;
  ipcp.tr_len = ipcp.tr_ev = ipcp.tr_iss = ipcp.tr_used = 0;
  ipcp.tf_sweep = 0;
}

/* closes the general epoch the run gate reads */
static void tempo_epoch_event(void) {
  if (++ipcp.tf_ev < TF_EPOCH)
    return;

  STAT_EVENT(0, IPCP_TEMPO_EPOCH);

  // the run mode gate reads the epoch counters before they clear, a memo trial holds it
  if (ipcp.pam_trial) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_RUN_HELD);
    ipcp.tr_use = ipcp.tr_iss = ipcp.tr_used = ipcp.tr_streak = 0;
    ipcp.tr_fed = FALSE;
  } else {
    tempo_run_gate();
  }

  ipcp.tf_ev = ipcp.tf_learn = ipcp.tf_repl = 0;
}

/* a table with no valid bit has no flash clear, so each temporal event clears one set */
static void tempo_sweep(void) {
  typeof(ipcp.tempo) a = &ipcp.tempo[ipcp.tf_sweep * TEMPO_WAYS];

  for (uns w = 0; w < TEMPO_WAYS; w++)
    a[w] = (typeof(a[w])){0};

  ipcp.tempo_lru[ipcp.tf_sweep] = 0;
  ipcp.tf_sweep++;
  STAT_EVENT(0, IPCP_TEMPO_SWEEP);
}

/* a learn of the general class, the run gate reads the counts */
static void tempo_gate_learn(Addr src, Addr line, uns k) {
  Flag repl = tempo_learn(src, line, k);
  ipcp.tf_learn++;
  ipcp.tf_repl += repl;
}

static Flag tempo_issue(Addr trigger, Addr line) {
  // issue returns TRUE for a line the filter holds, the run gate counts only new lines of the general class, run mode counts its own
  Flag fresh = !tempo_run_on() && !filter_hit(low_line(line));
  Flag ok = issue(trigger, line, CLASS_TEMPO);

  if (ok && fresh)
    ipcp.tr_iss = MIN2(ipcp.tr_iss + 1, TR_CNT_MAX);
  if (!ok)
    STAT_EVENT(0, IPCP_TEMPO_QF);

  return ok;
}

static void sift_disarm(Flag own);

static void tempo_run_epoch(void) {
  Flag idle = ipcp.tr_iss < TR_IDLE;
  Flag poor = 100 * ipcp.tr_used < IPCP_TEMPO_RUN_EXIT_PCT * ipcp.tr_iss;
  STAT_EVENT(0, IPCP_TEMPO_RUN_RUN_EPOCH);
  ipcp.tr_ev = ipcp.tr_iss = ipcp.tr_used = 0;

  if (!idle && !poor)
    return;

  STAT_EVENT(0, idle ? IPCP_TEMPO_RUN_EXIT_IDLE : IPCP_TEMPO_RUN_EXIT_ACC);
  ipcp.tr_on = FALSE;

  // the sift class leaves with run mode, FALSE makes general training wait for the sweep that clears its entries
  if (ipcp.sf_armed)
    sift_disarm(FALSE);

  ipcp.tr_done = idle || ipcp.tr_struck;
  ipcp.tr_struck = TRUE;
  if (!idle && ipcp.tr_done)
    STAT_EVENT(0, IPCP_TEMPO_RUN_EXIT_STRUCK);
  ipcp.tr_out = ipcp.tr_done ? 0 : TR_OUT;

  ipcp.tr_fed = FALSE;
  ipcp.tr_use = ipcp.tr_streak = 0;
  ipcp.tf_ev = ipcp.tf_learn = ipcp.tf_repl = 0;
  for (uns i = 0; i < TS_RING_MAX; i++)
    ipcp.ts_ring[i] = 0;
  ipcp.ts_head = 0;
  ipcp.tempo_prev = ipcp.tempo_prev2 = 0;
}

static Addr tempo_pair_target(Addr cur, Addr low) {
  return (cur & ~((1ULL << LINE_BITS) - 1)) | low;
}

/* the class mode and the throttle are not read, the run epoch judges the class */
static void tempo_run_issue(Addr line, Addr load_pc) {
  uns set, tag, ip_tag;
  typeof(ipcp.tempo) t = tempo_find(line, &set, &tag);

  if (!t)
    return;

  STAT_EVENT(0, IPCP_TEMPO_RUN_HIT);
  Addr succ[2] = {tempo_pair_target(line, t->next2), tempo_pair_target(line, t->next)};
  uns conf[2] = {t->conf2, t->conf};
  ipcp.cur_ip = ip_slot(load_pc, &ip_tag);

  for (uns j = 0; j < 2; j++) {
    if (conf[j] < IPCP_TEMPO_RUN_CONF || succ[j] == line)
      continue;

    STAT_EVENT(0, IPCP_TEMPO_RUN_PRED);
    // issue() returns TRUE for a line the filter holds without a second request, such a line is not counted
    Flag fresh = !filter_hit(low_line(succ[j]));
    if (!tempo_issue(line, succ[j])) {
      STAT_EVENT(0, IPCP_TEMPO_RUN_QF);
      return;
    }
    if (!fresh) {
      STAT_EVENT(0, IPCP_TEMPO_RUN_FILTERED);
      continue;
    }

    ipcp.tr_iss = MIN2(ipcp.tr_iss + 1, TR_CNT_MAX);
    STAT_EVENT(0, IPCP_TEMPO_RUN_ISSUED);
  }
}

static void tempo_run_learn(Addr src, Addr line, uns k, Flag live) {
  // an entry keeps only the low line bits of its targets, so a pair across two windows of the high bits is not written
  if (src >> LINE_BITS != line >> LINE_BITS) {
    STAT_EVENT(0, IPCP_TEMPO_RUN_WINDOW);
    return;
  }

  STAT_EVENT(0, IPCP_TEMPO_RUN_LEARN);
  if (live && tempo_learn(src, line, k))
    STAT_EVENT(0, IPCP_TEMPO_RUN_REPL);
}

static void tempo_run_push(Addr line, Addr load_pc) {
  uns hash = ((load_pc >> 6) ^ (load_pc >> 22) ^ (load_pc >> 38)) & 0xFFFF;

  if (ipcp.tr_len && hash == ipcp.tr_pc) {
    ipcp.tr_len = MIN2(ipcp.tr_len + 1, TR_LEN_MAX);
  } else {
    ipcp.tr_len = 1;
    ipcp.tr_pc = hash;
  }

  for (uns i = TR_RING - 1; i > 0; i--)
    ipcp.tr_ring[i] = ipcp.tr_ring[i - 1];
  ipcp.tr_ring[0] = line;
}

/* outside run mode an event only moves the run register and feeds the gate */
static void tempo_run_event(Addr line, Addr load_pc) {
  Flag live = tempo_run_live();
  STAT_EVENT(0, ipcp.tr_on ? IPCP_TEMPO_RUN_EVENT : IPCP_TEMPO_RUN_PRE_EVENT);

  // a full queued count closes the epoch before its events are through, so a wrong class is out early
  if (live && (++ipcp.tr_ev >> IPCP_TEMPO_RUN_EP || ipcp.tr_iss >= TR_CNT_MAX)) {
    tempo_run_epoch();
    if (!ipcp.tr_on)
      return;
  }

  Ipcp_Class tc = ipcp.train_class;
  if (tc == CLASS_GS || tc == CLASS_CS || tc == CLASS_PS) {
    STAT_EVENT(0, IPCP_TEMPO_RUN_CLASS_SKIP);
    return;
  }

  // the hooks repeat a missing line per waiting load
  if (ipcp.tr_len && line == ipcp.tr_ring[0])
    return;

  STAT_EVENT(0, ipcp.tr_on ? IPCP_TEMPO_RUN_RUN_EVENT : IPCP_TEMPO_RUN_PRE_RUN_EVENT);
  if (live)
    tempo_run_issue(line, load_pc);

  tempo_run_push(line, load_pc);
  if (ipcp.tr_len < IPCP_TEMPO_RUN_K)
    return;

  STAT_EVENT(0, ipcp.tr_on ? IPCP_TEMPO_RUN_LONG_EVENT : IPCP_TEMPO_RUN_PRE_LONG_EVENT);
  // latches the gate of the open general epoch, run mode closes no general epoch
  if (!live)
    ipcp.tr_fed = TRUE;
  if (!ipcp.tr_on)
    return;

  if (ipcp.tr_len == IPCP_TEMPO_RUN_K) {
    STAT_EVENT(0, IPCP_TEMPO_RUN_RUNS);
    for (uns j = IPCP_TEMPO_RUN_K - 1; j > 0; j--)
      tempo_run_learn(ipcp.tr_ring[j], ipcp.tr_ring[j - 1], 0, live);
  } else {
    tempo_run_learn(ipcp.tr_ring[1], line, 0, live);
  }
  if (ipcp.tr_len > TR_FAR)
    tempo_run_learn(ipcp.tr_ring[TR_FAR], line, 1, live);
}

static void tempo_pair_learn(Addr line) {
  // an entry keeps only the low line bits of its targets, so it only learns pairs inside one window of the high bits
  if (ipcp.tempo_prev && line >> LINE_BITS == ipcp.tempo_prev >> LINE_BITS)
    tempo_gate_learn(ipcp.tempo_prev, line, 0);
  if (ipcp.tempo_prev2 && line >> LINE_BITS == ipcp.tempo_prev2 >> LINE_BITS)
    tempo_gate_learn(ipcp.tempo_prev2, line, 1);
  ipcp.tempo_prev2 = ipcp.tempo_prev;
  ipcp.tempo_prev = line;
}

static void tempo_pair_walk(Addr line, uns degree) {
  Addr cur = line;

  for (uns k = 0; k < degree; k++) {
    uns set, tag;
    typeof(ipcp.tempo) t = tempo_find(cur, &set, &tag);

    // the second successor is two misses ahead even when the first is unknown
    if (t && t->conf2 >= IPCP_TEMPO_CONF) {
      Addr far = tempo_pair_target(cur, t->next2);
      if (far != line && !tempo_issue(line, far))
        break;
    }

    if (!t || t->conf < IPCP_TEMPO_CONF)
      break;

    Addr target = tempo_pair_target(cur, t->next);
    if (target == line || !tempo_issue(line, target))
      break;

    cur = target;
  }
}

static Flag tempo_sweep_open(void) {
  return ipcp.tf_sweep < TEMPO_SETS;
}

static void ipcp_tempo(Addr line_addr, Addr load_pc) {
  Flag thr = ipcp_throttled();
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  STAT_EVENT(0, ipcp.train_class == CLASS_NUM ? IPCP_TEMPO_CALL_NONE : IPCP_TEMPO_CALL_GS + ipcp.train_class);

  // sift class, the general class waits for the sweep, so it reads no entry of the other format
  if (ipcp.sf_flush) {
    if (tempo_sweep_open()) {
      tempo_sweep();
      STAT_EVENT(0, IPCP_SIFT_FLUSH_EVENT);
      return;
    }

    ipcp.sf_flush = FALSE;
  }

  // a passed trial ends the temporal class, in memo mode an event still moves the sweep that clears the table for the memo
  if (ipcp.pam_passed) {
    if (ipcp.pam_on && tempo_sweep_open())
      tempo_sweep();
    return;
  }

  Flag run = tempo_run_on();

  if (run && tempo_sweep_open()) {
    tempo_sweep();
    STAT_EVENT(0, IPCP_TEMPO_RUN_SWEEP_EVENT);
  } else {
    tempo_run_event(line, load_pc);
  }

  // run mode takes every event, the general class below is off and no general epoch runs
  if (run)
    return;

  if (line == ipcp.tempo_prev)
    return;

  // with near events left out tempo_prev and tempo_prev2 hold run starts, the table chains run start to run start
  if (IPCP_TEMPO_SEL && tempo_sel_skip(line))
    return;

  tempo_epoch_event();
  tempo_pair_learn(line);
  if (thr && ipcp.mode[CLASS_TEMPO] == MODE_SAMPLE && sample_next(&ipcp.sample_tick[CLASS_TEMPO]))
    return;

  uns degree = thr && ipcp.mode[CLASS_TEMPO] != MODE_FULL ? 1 : IPCP_TEMPO_DEGREE;
  uns ip_tag;
  ipcp.cur_ip = ip_slot(load_pc, &ip_tag);
  tempo_pair_walk(line, degree);
}

static uns64 spat_region_mask(void) {
  uns r = IPCP_SPAT_REGION;
  return r == 64 ? ~0ULL : (1ULL << r) - 1;
}

static uns64 spat_anchor(uns64 bits, uns trig) {
  uns r = IPCP_SPAT_REGION;
  uns64 mask = spat_region_mask();
  return trig ? ((bits >> trig) | (bits << (r - trig))) & mask : bits & mask;
}

#define SPAT_CNT_MAX 31

static void spat_merge(uns8* cnt, uns64 anchored) {
  if (cnt[0] >= SPAT_CNT_MAX)
    for (uns i = 0; i < IPCP_SPAT_REGION; i++)
      cnt[i] /= 2;

  for (uns i = 0; i < IPCP_SPAT_REGION; i++)
    if (anchored >> i & 1)
      cnt[i]++;
}

static uns spat_pc_index(Addr pc) {
  return (pc ^ (pc >> 7) ^ (pc >> 15)) % IPCP_SPAT_PPT_N;
}

static uns spat_pc_tag(Addr pc) {
  return (pc >> 3) & 0x3FF;
}

static void spat_retire(typeof(ipcp.spat_at) a) {
  if (!a->valid)
    return;

  uns64 anchored = spat_anchor(a->fp, a->trig);
  spat_merge(&ipcp.spat_opt[a->trig * IPCP_SPAT_REGION], anchored);

  typeof(ipcp.spat_ppt) e = &ipcp.spat_ppt[a->pc_index];

  if (!e->cnt[0] || e->tag != a->pc_tag) {
    for (uns i = 0; i < 64; i++)
      e->cnt[i] = 0;
    e->tag = a->pc_tag;
  }

  spat_merge(e->cnt, anchored);
  a->valid = FALSE;
}

static uns64 spat_predict(Addr pc, uns trig) {
  typeof(ipcp.spat_ppt) e = &ipcp.spat_ppt[spat_pc_index(pc)];
  uns8* cnt = &ipcp.spat_opt[trig * IPCP_SPAT_REGION];

  if (e->cnt[0] && e->tag == spat_pc_tag(pc) && e->cnt[0] >= IPCP_SPAT_MIN_GEN) {
    cnt = e->cnt;
    STAT_EVENT(0, IPCP_SPAT_PREDICT_PC);
  } else if (cnt[0] >= IPCP_SPAT_MIN_GEN) {
    STAT_EVENT(0, IPCP_SPAT_PREDICT_OFFSET);
  } else {
    return 0;
  }

  uns64 anchored = 0;
  for (uns i = 1; i < IPCP_SPAT_REGION; i++)
    if (100 * cnt[i] >= IPCP_SPAT_THRESH * cnt[0])
      anchored |= 1ULL << i;

  uns r = IPCP_SPAT_REGION;
  return trig ? ((anchored << trig) | (anchored >> (r - trig))) & spat_region_mask() : anchored;
}

static Flag ip_stream_recent(Addr pc) {
  const Ipcp_Ip* e = ip_find(pc);
  return e && e->gs_rec;
}

static void spat_drain(typeof(ipcp.spat_at) a, Addr line, Addr pc) {
  Flag thr = ipcp_throttled();

  if (!a->pend)
    return;

  Ipcp_Class tc = ipcp.train_class;

  // the stride, stream and periodic runs keep their own lookahead, spatial lines would only arrive late in front of them
  if (tc == CLASS_GS || tc == CLASS_CS || tc == CLASS_PS)
    return;

  // pending lines stay, a later access of the region from a non stream ip drains them
  if (ip_stream_recent(pc)) {
    STAT_EVENT(0, IPCP_SPAT_GS_SKIP);
    return;
  }

  // spatial waits while the dcache queue turns candidates away, the runs need those slots first
  if (100 * (uns)__builtin_popcountll(ipcp.q_hist) > IPCP_SPAT_QMAX * 64)
    return;

  if (thr && ipcp.mode[CLASS_SPAT] == MODE_SAMPLE && sample_next(&ipcp.sample_tick[CLASS_SPAT]))
    return;

  uns degree = thr && ipcp.mode[CLASS_SPAT] != MODE_FULL ? 1 : IPCP_SPAT_DEGREE;
  uns r = IPCP_SPAT_REGION;
  int cur = line % r;
  uns n = 0;
  uns ip_tag;
  ipcp.cur_ip = ip_slot(pc, &ip_tag);

  for (int d = 1; d < (int)r && n < degree; d++) {
    for (int s = 0; s < 2 && n < degree; s++) {
      int o = s ? cur - d : cur + d;

      if (o < 0 || o >= (int)r || !(a->pend >> o & 1))
        continue;

      // the entry holds the region of this access, its line is rebuilt from the access, not from the stored region bits
      if (!issue(line, line / r * r + o, CLASS_SPAT))
        return;

      a->pend &= ~(1ULL << o);
      n++;
    }
  }
}

static void spat_touch(typeof(ipcp.spat_at) a) {
  uns old = a->valid ? a->lru : IPCP_SPAT_AT_N;
  for (uns i = 0; i < IPCP_SPAT_AT_N; i++) {
    typeof(ipcp.spat_at) x = &ipcp.spat_at[i];

    if (x != a && x->valid && x->lru <= old)
      x->lru++;
  }

  a->lru = 0;
}

static void spat_access(Addr line_addr, Addr pc) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Addr region = line / IPCP_SPAT_REGION;
  uns off = line % IPCP_SPAT_REGION;
  typeof(ipcp.spat_at) a = NULL;
  typeof(ipcp.spat_at) victim = &ipcp.spat_at[0];

  for (uns i = 0; i < IPCP_SPAT_AT_N; i++) {
    typeof(ipcp.spat_at) x = &ipcp.spat_at[i];

    if (x->valid && x->region == region) {
      a = x;
      break;
    }

    if (!x->valid || (victim->valid && x->lru > victim->lru))
      victim = x;
  }

  if (a) {
    a->fp |= 1ULL << off;
    a->pend &= ~(1ULL << off);
    spat_touch(a);
    spat_drain(a, line, pc);
    return;
  }

  spat_touch(victim);
  spat_retire(victim);
  STAT_EVENT(0, IPCP_SPAT_TRIGGER);
  *victim = (typeof(*victim)){.valid = TRUE, .region = region, .trig = off,
                              .pc_index = spat_pc_index(pc), .pc_tag = spat_pc_tag(pc), .fp = 1ULL << off,
                              .pend = spat_predict(pc, off) & ~(1ULL << off)};
  spat_drain(victim, line, pc);
}

typedef struct {
  uns line, run;
} Pam_Anchor;

#define PAM_GAP_ADJACENT 3
#define PAM_GAP_NONE 4

/* an adjacent anchor starts where the run before it ends, its record holds no gap */
static const uns pam_gap_bits[4] = {4, 8, 14, 0};

static uns pam_gap_class(uns gap, uns lower_run) {
  if (gap == lower_run)
    return PAM_GAP_ADJACENT;

  uns c = 0;
  while (c < PAM_GAP_ADJACENT && gap >> pam_gap_bits[c])
    c++;
  return c < PAM_GAP_ADJACENT ? c : PAM_GAP_NONE;
}

static uns pam_set(uns line, uns j) {
  uns sets = TEMPO_SETS;
  uns q = line / sets;
  return (line % sets + j * (PAM_STEP * (q % sets) + 1)) % sets;
}

static uns pam_way_tag(uns line, uns c) {
  uns64 h = (uns64)line * 0x9E3779B97F4A7C15ULL;
  // one multiply as in tempo_find leaves many lines a fixed number of table spans apart on one tag
  h = (h ^ h >> 32) * 0x9E3779B97F4A7C15ULL;
  return (uns)(h >> (64 - PAM_WAY_TAG)) ^ c;
}

static uns pam_way_chunks(const Pam_Anchor* s, uns n) {
  uns chunks = 1, pos = LINE_BITS + 2;
  for (uns i = 1; i < n; i++) {
    uns c = pam_gap_class(s[i].line - s[i - 1].line, s[i - 1].run);

    if (c == PAM_GAP_NONE)
      return 0;

    uns w = 2 + pam_gap_bits[c] + 2;

    if (pos + w > PAM_WAY_DATA) {
      chunks++;
      pos = 0;
    }

    pos += w;
  }

  return chunks;
}

static uns pam_way_at(uns line, uns slot) {
  return 4 * pam_set(line, slot / 4) + slot % 4;
}

/* of two ways that match one chunk the first in probe order is the chunk, the other is stale */
static int pam_way_find(const uns8* st, uns c) {
  for (uns i = 0; i < 4 * pam_probes(); i++) {
    if (st[i] == PAM_WAY_OWN + c)
      return i;
  }
  return -1;
}

static uns pam_way_scan(uns line, uns8* st) {
  uns set[PAM_PROBES];
  for (uns j = 0; j < pam_probes(); j++) {
    set[j] = pam_set(line, j);
    Flag again = FALSE;
    for (uns i = 0; i < j; i++)
      again = again || set[i] == set[j];

    for (uns w = 0; w < 4; w++) {
      uns64 v = pam_way_get(4 * set[j] + w);
      st[4 * j + w] = !again && !v ? PAM_WAY_FREE : PAM_WAY_OTHER;

      for (uns c = 0; !again && v && c < PAM_CHUNKS; c++) {
        if ((v & ((1 << PAM_WAY_TAG) - 1)) == pam_way_tag(line, c)) {
          st[4 * j + w] = PAM_WAY_OWN + c;
          break;
        }
      }
    }
  }

  uns m = 0;
  while (m < PAM_CHUNKS && pam_way_find(st, m) >= 0)
    m++;
  return m;
}

static uns pam_way_unpack(uns line, const uns8* st, uns m, Pam_Anchor* out) {
  uns64 d = pam_way_get(pam_way_at(line, pam_way_find(st, 0))) >> PAM_WAY_TAG;
  uns at = low_line(d ^ line);
  uns n = 0;
  out[n++] = (Pam_Anchor){at, (d >> LINE_BITS & 3) + 1};

  for (uns k = 0; k < m; k++) {
    uns pos = k ? 0 : LINE_BITS + 2;

    if (k)
      d = pam_way_get(pam_way_at(line, pam_way_find(st, k))) >> PAM_WAY_TAG;

    // capped since a chunk of another line with a matching tag may follow
    while (n < PAM_ANCH_MAX && pos + 2 + 2 <= PAM_WAY_DATA) {
      uns w = pam_gap_bits[d >> pos & 3];

      if (pos + 2 + w + 2 > PAM_WAY_DATA)
        break;

      uns gap = w ? d >> (pos + 2) & ((1u << w) - 1) : out[n - 1].run;

      if (!gap)
        break;

      at += gap;
      out[n++] = (Pam_Anchor){at, (d >> (pos + 2 + w) & 3) + 1};
      pos += 2 + w + 2;
    }
  }

  return n;
}

static uns pam_select(const Pam_Anchor* old, uns old_n, Pam_Anchor* out, uns line, uns lim) {
  uns n = 0;
  // anchors within a run of one the record held go first, so a line seen once cannot push out a line seen twice
  for (uns pass = 0; pass < 2; pass++) {
    for (uns i = 0; i < ipcp.pam_coll_n; i++) {
      Pam_Anchor x = {ipcp.pam_coll[i].line, ipcp.pam_coll[i].run};

      // an anchor on the register line can pack chunk 0 to 0, which reads as a free way
      if (x.line == line) {
        STAT_EVENT(0, IPCP_PAM_WAY_SELF);
        continue;
      }

      Flag held = FALSE;
      for (uns k = 0; k < old_n; k++)
        held = held || abs((int)x.line - (int)old[k].line) < PAM_RUN;

      if (held != !pass)
        continue;

      Pam_Anchor t[PAM_ANCH_MAX + 1];
      uns at = 0;
      while (at < n && out[at].line < x.line)
        at++;
      for (uns k = 0; k < n; k++)
        t[k + (k >= at)] = out[k];
      t[at] = x;

      uns chunks = pam_way_chunks(t, n + 1);

      if (!chunks) {
        STAT_EVENT(0, IPCP_PAM_ANCHOR_WIDE);
        continue;
      }

      if (chunks > lim || n + 1 > PAM_ANCH_MAX) {
        STAT_EVENT(0, IPCP_PAM_ANCHOR_CUT);
        continue;
      }

      n++;
      for (uns k = 0; k < n; k++)
        out[k] = t[k];
    }
  }

  return n;
}

static int pam_way_next(const uns8* st, uns* cur) {
  uns slots = 4 * pam_probes();
  for (; *cur < 2 * slots; (*cur)++) {
    uns8 s = st[*cur % slots];

    if (*cur < slots ? s >= PAM_WAY_OWN : s == PAM_WAY_FREE)
      return (*cur)++ % slots;
  }

  return -1;
}

/* in hardware the sort and the pack are a sequencer over the collect slots that runs while the register is on the next line */
static void pam_commit(uns line) {
  if (!ipcp.pam_coll_n)
    return;

  uns8 st[4 * PAM_PROBES];
  uns m = pam_way_scan(line, st);
  Pam_Anchor old[PAM_ANCH_MAX], out[PAM_ANCH_MAX];
  uns old_n = m ? pam_way_unpack(line, st, m, old) : 0;

  uns usable = 0;
  for (uns i = 0; i < 4 * pam_probes(); i++)
    usable += st[i] != PAM_WAY_OTHER;
  uns lim = MIN2(PAM_CHUNKS, usable);
  STAT_EVENT(0, IPCP_PAM_COMMIT);

  // a set never evicts, the lines that filled it come back on the next pass of the walk
  if (!lim) {
    STAT_EVENT(0, IPCP_PAM_SET_REFUSED);
    return;
  }

  if (lim < PAM_CHUNKS)
    STAT_EVENT(0, IPCP_PAM_WAY_LIMIT);

  uns n = pam_select(old, old_n, out, line, lim);
  INC_STAT_EVENT(0, IPCP_PAM_ANCHOR_KEPT, n);
  if (!n)
    return;

  if (!m)
    STAT_EVENT(0, IPCP_PAM_ENTRY_NEW);

  uns cur = 0, k = 0, pos = LINE_BITS + 2;
  uns64 d = low_line(out[0].line ^ line) | (uns64)(out[0].run - 1) << LINE_BITS;

  for (uns i = 1; i <= n; i++) {
    uns gap = i < n ? out[i].line - out[i - 1].line : 0;
    uns c = i < n ? pam_gap_class(gap, out[i - 1].run) : 0;
    uns w = pam_gap_bits[c];

    if (i == n || pos + 2 + w + 2 > PAM_WAY_DATA) {
      int slot = pam_way_next(st, &cur);
      ASSERTU(0, slot >= 0 && d && !(d >> PAM_WAY_DATA));
      pam_way_put(pam_way_at(line, slot), pam_way_tag(line, k++) | d << PAM_WAY_TAG);
      d = 0;
      pos = 0;
    }

    if (i == n)
      break;

    d |= (uns64)c << pos;
    if (w)
      d |= (uns64)gap << (pos + 2);
    d |= (uns64)(out[i].run - 1) << (pos + 2 + w);
    pos += 2 + w + 2;
  }

  INC_STAT_EVENT(0, IPCP_PAM_WAY_CHUNK, k);

  for (; cur < 4 * pam_probes(); cur++) {
    if (st[cur] < PAM_WAY_OWN)
      continue;

    pam_way_put(pam_way_at(line, cur), 0);
    STAT_EVENT(0, IPCP_PAM_WAY_FREED);
  }
}

static Flag pam_lookup(uns line) {
  uns8 st[4 * PAM_PROBES];
  uns m = pam_way_scan(line, st);
  STAT_EVENT(0, IPCP_PAM_LOOKUP);

  if (!m)
    return FALSE;

  Pam_Anchor a[PAM_ANCH_MAX];
  uns n = pam_way_unpack(line, st, m, a);
  STAT_EVENT(0, IPCP_PAM_HIT);

  for (uns i = 0; i < n; i++) {
    for (uns k = 0; k < a[i].run; k++) {
      STAT_EVENT(0, IPCP_PAM_DECODED);
      // a line that finds the ring full is dropped, a ring that backed up would lose the lead of every line behind it
      if (ipcp.pam_ring_n >= IPCP_PAM_RING) {
        STAT_EVENT(0, IPCP_PAM_RING_LOST);
        continue;
      }

      ipcp.pam_ring[(ipcp.pam_ring_head + ipcp.pam_ring_n) % IPCP_PAM_RING] = low_line(a[i].line + k);
      ipcp.pam_ring_n++;
    }
  }

  return TRUE;
}

static void pam_collect(Addr line) {
  if (line >> LINE_BITS != ipcp.pam_high) {
    STAT_EVENT(0, IPCP_PAM_HIGH_DROP);
    return;
  }

  uns low = low_line(line);

  // the lines around the register line are the walk itself
  if (abs((int)low - (int)ipcp.pam_line) <= PAM_NEAR)
    return;

  STAT_EVENT(0, IPCP_PAM_COLLECT);
  for (uns i = 0; i < ipcp.pam_coll_n; i++) {
    uns base = ipcp.pam_coll[i].line;

    if (low >= base && low - base < PAM_RUN) {
      ipcp.pam_coll[i].run = MAX2(ipcp.pam_coll[i].run, low - base + 1);
      return;
    }
  }

  if (ipcp.pam_coll_n >= PAM_COLL) {
    STAT_EVENT(0, IPCP_PAM_COLL_FULL);
    return;
  }

  ipcp.pam_coll[ipcp.pam_coll_n].line = low;
  ipcp.pam_coll[ipcp.pam_coll_n].run = 1;
  ipcp.pam_coll_n++;
}

static void pam_window(void) {
  Flag stay = 100 * ipcp.pam_used >= IPCP_PAM_EXIT_PCT * PAM_WINDOW;
  ipcp.pam_iss = ipcp.pam_used = ipcp.pam_wait = 0;
  STAT_EVENT(0, IPCP_PAM_WINDOW);

  if (stay)
    return;

  STAT_EVENT(0, IPCP_PAM_EXIT);
  ipcp.pam_on = FALSE;
  ipcp.pam_done = TRUE;
  ipcp.pam_ring_n = ipcp.pam_coll_n = 0;
}

static void pam_release(void) {
  ipcp.pam_lock = FALSE;
  ipcp.pam_cnt = ipcp.pam_conf = ipcp.pam_candn = ipcp.pam_idle = 0;

  if (!ipcp.pam_on)
    return;

  STAT_EVENT(0, IPCP_PAM_LEAVE);
  ipcp.pam_on = FALSE;
  ipcp.pam_ring_n = ipcp.pam_coll_n = ipcp.pam_wait = 0;
}

static void pam_bar_release(void) {
  if (ipcp.pam_barred)
    ipcp.pam_done = TRUE;
  ipcp.pam_bar = ipcp.pam_pc;
  ipcp.pam_barred = TRUE;
  pam_release();
}

/* a memo that closes no window in 2^ipcp_pam_slow hook calls has a pc that produces nothing */
static void pam_slow(void) {
  STAT_EVENT(0, IPCP_PAM_SLOW_EXIT);
  pam_bar_release();
}

static void pam_trial_start(void) {
  STAT_EVENT(0, IPCP_PAM_TRIAL);
  ipcp.pam_trial = TRUE;
  ipcp.pt_streak = ipcp.pt_rfail = ipcp.pt_iss = ipcp.pt_used = ipcp.pt_tused = 0;
  ipcp.pam_coll_n = ipcp.pam_ring_n = ipcp.pam_ring_head = ipcp.pam_pace = ipcp.pam_wait = 0;
  pam_lend_clear();
}

static void pam_trial_stop(void) {
  pam_lend_clear();
  ipcp.pam_trial = FALSE;
  ipcp.pam_ring_n = ipcp.pam_coll_n = ipcp.pam_wait = 0;
}

static void pam_trial_fail(uns stat) {
  STAT_EVENT(0, stat);
  pam_trial_stop();
  pam_bar_release();
}

static void pam_trial_window(void) {
  Flag used = 100 * ipcp.pt_used >= IPCP_PAM_EXIT_PCT * PT_WINDOW;
  Flag ratio = PT_SAMPLE * ipcp.pt_used >= IPCP_PAM_DUEL_X * ipcp.pt_tused;
  STAT_EVENT(0, IPCP_PAM_TRIAL_WINDOW);
  ipcp.pt_iss = ipcp.pt_used = ipcp.pt_tused = ipcp.pam_wait = 0;

  if (!used) {
    pam_trial_fail(IPCP_PAM_TRIAL_FAIL);
    return;
  }

  if (!ratio) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_RATIO_FAIL);
    ipcp.pt_streak = 0;
    if (++ipcp.pt_rfail >= PT_RFAIL)
      pam_trial_fail(IPCP_PAM_TRIAL_FAIL);
    return;
  }

  STAT_EVENT(0, IPCP_PAM_TRIAL_PASS);
  if (++ipcp.pt_streak < PT_PASS)
    return;

  STAT_EVENT(0, IPCP_PAM_TRIAL_LATCH);
  ipcp.pam_trial = FALSE;
  // the latch leaves the start of memo mode to the lock test of the next hook call
  ipcp.pam_passed = TRUE;
}

static void pam_trial_step(uns from, uns low, Flag jump) {
  if (ipcp.pam_coll_n && pam_sampled(from)) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_COMMIT);
    pam_commit(from);
  }
  ipcp.pam_coll_n = 0;

  for (uns k = jump ? 0 : 1; k <= 1; k++) {
    uns at = low_line(low + k);
    if (!pam_sampled(at))
      continue;

    STAT_EVENT(0, IPCP_PAM_TRIAL_LOOKUP);
    if (pam_lookup(at))
      STAT_EVENT(0, IPCP_PAM_TRIAL_HIT);
  }
}

static void pam_ring_issue(Addr line) {
  ipcp.pam_pace = MIN2(ipcp.pam_pace + 1, IPCP_PAM_PACE);
  if (!ipcp.pam_ring_n || ipcp.pam_pace < IPCP_PAM_PACE)
    return;

  // the classes of this call went first, the ring does not spend an attempt on a cycle that is at its insert cap
  if (ipcp.ins_cycle == cycle_count && ipcp.ins_count >= PREF_INSERT_PER_CYCLE)
    return;

  Addr target = (ipcp.pam_high << LINE_BITS) | ipcp.pam_ring[ipcp.pam_ring_head];
  Flag recent = filter_hit(low_line(target));
  ipcp.pam_drain = TRUE;
  Flag ok = issue(line, target, ipcp.pam_trial ? CLASS_PAMT : CLASS_TEMPO);
  ipcp.pam_drain = FALSE;

  // a line the queue refuses stays at the head for the next call
  if (!ok) {
    STAT_EVENT(0, ipcp.pam_trial ? IPCP_PAM_TRIAL_QF : IPCP_PAM_QF);
    return;
  }

  ipcp.pam_ring_head = (ipcp.pam_ring_head + 1) % IPCP_PAM_RING;
  ipcp.pam_ring_n--;

  // a line the filter dropped took no queue slot, the next call tries the line behind it
  if (recent) {
    STAT_EVENT(0, IPCP_PAM_FILTERED);
    return;
  }

  ipcp.pam_pace = 0;
  if (ipcp.pam_trial) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_ISSUED);
    if (++ipcp.pt_iss >= PT_WINDOW)
      pam_trial_window();
    return;
  }

  STAT_EVENT(0, IPCP_PAM_ISSUED);
  if (++ipcp.pam_iss >= PAM_WINDOW)
    pam_window();
}

static Flag pam_reg_claim(uns hash) {
  Flag gone = !ipcp.pam_cnt || ipcp.pam_age + 1 >= PAM_AGE;

  if (!gone) {
    ipcp.pam_age++;
    return FALSE;
  }

  if (ipcp.pam_barred && hash == ipcp.pam_bar)
    return FALSE;

  ipcp.pam_pc = hash;
  ipcp.pam_conf = ipcp.pam_age = ipcp.pam_candn = 0;
  STAT_EVENT(0, IPCP_PAM_CAND);
  return TRUE;
}

static Flag pam_reg_train(uns low, uns next) {
  ipcp.pam_age = 0;
  if (low == ipcp.pam_line) {
    ipcp.pam_candn = 0;
    // a candidate that stays on its line is no walk
    if (++ipcp.pam_cnt >= PAM_CNT_MAX)
      ipcp.pam_cnt = 0;
    return FALSE;
  }

  if (low != next) {
    // a single load off the walk would end every walk whose pc also loads elsewhere now and then
    if (++ipcp.pam_candn >= IPCP_PAM_HYST)
      ipcp.pam_cnt = ipcp.pam_candn = 0;
    return FALSE;
  }

  ipcp.pam_candn = 0;
  // a walk loads a line more than once before it steps
  ipcp.pam_conf = ipcp.pam_cnt >= 2 ? ipcp.pam_conf + 1 : ipcp.pam_conf - (ipcp.pam_conf > 0);
  if (ipcp.pam_conf >= PAM_LOCK) {
    ipcp.pam_lock = TRUE;
    STAT_EVENT(0, IPCP_PAM_LOCK);
  }
  return TRUE;
}

static Flag pam_reg_follow(uns low, uns next, Flag active, Flag* jump) {
  if (low == ipcp.pam_line || low == next) {
    ipcp.pam_candn = 0;
    return low == next;
  }

  if (low == low_line(ipcp.pam_line - 1))
    return FALSE;

  if (active)
    STAT_EVENT(0, IPCP_PAM_OFFSTREAM);
  Flag agree = ipcp.pam_candn && (low == ipcp.pam_cand || low == low_line(ipcp.pam_cand + 1));
  ipcp.pam_candn = agree ? ipcp.pam_candn + 1 : 1;
  ipcp.pam_cand = low;

  if (ipcp.pam_candn < IPCP_PAM_HYST)
    return FALSE;

  ipcp.pam_candn = 0;
  *jump = TRUE;
  return TRUE;
}

static void pam_reg_step(Addr line, uns low, Flag active, Flag jump) {
  uns from = ipcp.pam_line;
  ipcp.pam_line = low;
  ipcp.pam_high = line >> LINE_BITS;
  ipcp.pam_cnt = 1;

  if (!active) {
    if (ipcp.pam_trial)
      pam_trial_step(from, low, jump);
    return;
  }

  pam_commit(from);
  ipcp.pam_coll_n = 0;
  STAT_EVENT(0, jump ? IPCP_PAM_JUMP : IPCP_PAM_STEP);
  for (uns k = jump ? 0 : 1; k <= 1; k++)
    pam_lookup(low_line(low + k));
}

static void pam_access(Addr line_addr, Addr pc, Ipcp_Event ev) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns low = low_line(line);
  uns next = low_line(ipcp.pam_line + 1);
  uns hash = (pc ^ (pc >> 16) ^ (pc >> 32)) & 0xFFFF;
  Flag mine = ipcp.pam_cnt && hash == ipcp.pam_pc;
  Flag active = pam_active();
  Flag moved = FALSE;
  Flag jump = FALSE;

  if (ipcp.pam_on)
    STAT_EVENT(0, IPCP_PAM_ON_CALL);
  if (ipcp.pam_trial)
    STAT_EVENT(0, IPCP_PAM_TRIAL_CALL);
  if (active)
    STAT_EVENT(0, IPCP_PAM_ACTIVE_CALL);
  if (ipcp.pam_lock && mine)
    STAT_EVENT(0, IPCP_PAM_MINE);

  if (!mine && ipcp.pam_lock) {
    if ((active || ipcp.pam_trial) && ev != EV_HIT)
      pam_collect(line);
  } else if (!mine) {
    moved = pam_reg_claim(hash);
  } else if (!ipcp.pam_lock) {
    moved = pam_reg_train(low, next);
  } else {
    moved = pam_reg_follow(low, next, active, &jump);
  }

  if (moved)
    pam_reg_step(line, low, active, jump);

  // a lock on a pc that walked once and stopped would hold memo mode for the rest of the run
  if (ipcp.pam_lock && IPCP_PAM_IDLE) {
    ipcp.pam_idle = moved ? 0 : ipcp.pam_idle + 1;
    if (ipcp.pam_idle >> IPCP_PAM_IDLE) {
      STAT_EVENT(0, IPCP_PAM_UNLOCK);
      pam_release();
    }
  }

  if (ipcp.pam_on && IPCP_PAM_SLOW && ++ipcp.pam_wait >> IPCP_PAM_SLOW)
    pam_slow();
  if (ipcp.pam_trial && !ipcp.pam_lock) {
    STAT_EVENT(0, IPCP_PAM_TRIAL_UNLOCK);
    pam_trial_stop();
  }
  if (ipcp.pam_trial && IPCP_PAM_SLOW && ++ipcp.pam_wait >> IPCP_PAM_SLOW)
    pam_trial_fail(IPCP_PAM_TRIAL_SLOW);
  if (!ipcp.pam_trial && !ipcp.pam_on && !ipcp.pam_done && !ipcp.pam_passed && ipcp.pam_lock && !tempo_run_on() &&
      ipcp.tf_sweep >= TEMPO_SETS && !ipcp.sf_flush)
    pam_trial_start();

  if (!ipcp.pam_on && !ipcp.pam_done && ipcp.pam_passed && ipcp.pam_lock) {
    ipcp.pam_on = TRUE;
    ipcp.pam_iss = ipcp.pam_used = ipcp.pam_coll_n = ipcp.pam_ring_n = ipcp.pam_ring_head = ipcp.pam_pace = 0;
    ipcp.pam_wait = 0;
    ipcp.tf_sweep = 0; // the sweep clears the temporal entries
    STAT_EVENT(0, IPCP_PAM_ENTER);
  }

  if (pam_active() || ipcp.pam_trial)
    pam_ring_issue(line);
}

static int64 dbl_sext(uns x) {
  return (int64)((uns64)x << (64 - LINE_BITS)) >> (64 - LINE_BITS);
}

static Flag dbl_far(uns low, uns x) {
  return llabs(dbl_sext(low - x)) >= DBL_FAR;
}

/* low equals 2 x plus d modulo the 24 bit line space */
static uns dbl_d(uns low, uns x) {
  return low_line((Addr)low - 2 * (Addr)x);
}

static Flag dbl_match(const typeof(ipcp.dbl[0])* r, uns low, uns x) {
  return dbl_far(low, x) && r->conf && llabs(dbl_sext(dbl_d(low, x) - r->c)) <= DBL_SLACK;
}

static void dbl_train(typeof(ipcp.dbl[0])* r, uns low) {
  Flag was = r->conf >= DBL_LOCK;
  Flag on_last = dbl_match(r, low, r->last);
  Flag on_alt = !on_last && r->alt_valid && dbl_match(r, low, r->alt);
  Flag step = TRUE; /* a far step that left the last line or the outlier */
  Flag arm = FALSE;

  if (on_last || on_alt) {
    uns base = on_last ? r->last : r->alt;
    arm = TRUE;

    // an unlocked register votes only on the next level of a walk, a pc that repeats one jump or swings between two lines keeps one constant too
    if (was || (on_last && r->armed && dbl_far(base, r->vbase))) {
      uns d = dbl_d(low, base);
      // the lowest of the three values a pair takes is kept
      if (dbl_sext(d - r->c) < 0)
        r->c = d;
      r->vbase = base;
      r->conf = MIN2(r->conf + 1, DBL_CONF_MAX);
      STAT_EVENT(0, IPCP_DBL_VOTE);
    } else {
      STAT_EVENT(0, IPCP_DBL_NOVOTE);
    }

    if (on_alt)
      STAT_EVENT(0, IPCP_DBL_ALT_MATCH);
  } else if (r->alt_valid && !dbl_far(low, r->alt)) {
    step = FALSE;
    STAT_EVENT(0, IPCP_DBL_ALT_NEAR);
  } else if (!dbl_far(low, r->last)) {
    // an outlier, when one is held, stays for the next far step
    r->last = low;
    r->armed = FALSE;
    return;
  } else if (!r->conf) {
    r->c = dbl_d(low, r->last);
    r->vbase = r->last;
    r->conf = 1;
    arm = TRUE;
  } else if (!r->alt_valid) {
    // a held outlier lets a load off the walk between two of its steps cost nothing
    r->alt = low;
    r->alt_valid = TRUE;
    STAT_EVENT(0, IPCP_DBL_ALT);
    return;
  } else {
    r->conf--;
    STAT_EVENT(0, IPCP_DBL_DOWN);
  }

  r->last = low;
  r->alt_valid = FALSE;
  r->armed = arm;

  Flag now = r->conf >= DBL_LOCK;
  if (now && !was)
    STAT_EVENT(0, IPCP_DBL_LOCK);
  if (was && !now)
    STAT_EVENT(0, IPCP_DBL_UNLOCK);

  if (now) {
    r->tries = 0;
  } else if (step && ++r->tries >= DBL_TRIES) {
    r->valid = FALSE;
    ipcp.dbl_bar = r->pc;
    ipcp.dbl_barred = TRUE;
    STAT_EVENT(0, IPCP_DBL_FREE_TRIES);
  }
}

/* the line of the next far load of a pc is twice its line plus a constant, the array walk of an implicit binary heap */
static void dbl_access(Addr line_addr, Addr pc, Ipcp_Event ev) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns low = low_line(line);
  uns hash = (pc ^ (pc >> 16) ^ (pc >> 32)) & 0xFFFF;
  typeof(&ipcp.dbl[0]) r = NULL;
  typeof(&ipcp.dbl[0]) spare = NULL;

  for (uns i = 0; i < DBL_REGS; i++) {
    typeof(&ipcp.dbl[0]) x = &ipcp.dbl[i];
    if (x->valid && x->pc == hash) {
      r = x;
      continue;
    }

    if (x->valid && x->conf < DBL_LOCK && ++x->age >= DBL_AGE) {
      x->valid = FALSE;
      STAT_EVENT(0, IPCP_DBL_FREE_AGE);
    }

    if (!x->valid && !spare)
      spare = x;
  }

  if (!r) {
    Ipcp_Class tc = ipcp.train_class;
    if (!spare || ev == EV_HIT || tc == CLASS_GS || tc == CLASS_CS || tc == CLASS_PS || (ipcp.dbl_barred && hash == ipcp.dbl_bar))
      return;

    *spare = (typeof(*spare)){.valid = TRUE, .pc = hash, .last = low};
    STAT_EVENT(0, IPCP_DBL_CAND);
    return;
  }

  r->age = 0;
  if (low != r->last)
    dbl_train(r, low);
  if (!r->valid || ev == EV_HIT || r->conf < DBL_LOCK)
    return;

  // the run classes need the queue slots first
  if (pref_ipcp_queue_pct() > IPCP_DBL_QMAX) {
    STAT_EVENT(0, IPCP_DBL_PAUSED);
    return;
  }

  // a poor epoch is paid in triggers that would have sent their lines
  if (ipcp.dbl_off) {
    ipcp.dbl_off--;
    STAT_EVENT(0, IPCP_DBL_OFF);
    return;
  }

  STAT_EVENT(0, IPCP_DBL_TRIG);
  uns ip_tag;
  ipcp.cur_ip = ip_slot(pc, &ip_tag);

  for (uns j = 0; j < DBL_DEGREE && !ipcp.dbl_off; j++) {
    uns target = low_line((Addr)2 * low + r->c + j);
    // the top of a heap doubles onto its own line
    if (target == low) {
      STAT_EVENT(0, IPCP_DBL_SELF);
      continue;
    }

    // the register keeps low lines only, the full target is rebuilt from the access line
    if (!issue(line, line + dbl_sext(target - low), CLASS_DBL))
      break;
  }
}

#define SIFT_SIG_LOW_BITS 12
#define SIFT_SIG_LOW 0xFFF
#define SIFT_LOW_MASK ((1u << SIFT_LOW_BITS) - 1)
#define SIFT_HAS_NEXT 1
#define SIFT_HAS_NEXT2 2

static uns sift_sig(Addr pc) {
  Addr h = pc >> SIFT_SIG_LOW_BITS;
  return (uns)(pc & SIFT_SIG_LOW) | (uns)((h ^ (h >> 16) ^ (h >> 32) ^ (h >> 48)) & 0xFFFF) << SIFT_SIG_LOW_BITS;
}

/* a load a few bytes above another load reads the value that one loaded */
static Flag sift_above(uns s, uns base) {
  return s >> SIFT_SIG_LOW_BITS == base >> SIFT_SIG_LOW_BITS && (s & SIFT_SIG_LOW) > (base & SIFT_SIG_LOW) &&
         (s & SIFT_SIG_LOW) - (base & SIFT_SIG_LOW) <= SIFT_PC_NEAR;
}

static Flag sift_store(Addr line, uns* stored) {
  for (uns i = 0; i < 2; i++) {
    if (ipcp.sf_win[i].valid && ipcp.sf_win[i].high == line >> SIFT_LOW_BITS) {
      *stored = (uns)(line & SIFT_LOW_MASK) | i << SIFT_LOW_BITS;
      return TRUE;
    }
  }
  return FALSE;
}

static Addr sift_line(uns stored) {
  return ipcp.sf_win[stored >> SIFT_LOW_BITS].high << SIFT_LOW_BITS | (stored & SIFT_LOW_MASK);
}

static void sift_win_vote(Addr line) {
  Addr high = line >> SIFT_LOW_BITS;
  uns weak = 0;

  for (uns i = 0; i < 2; i++) {
    if (ipcp.sf_win[i].valid && ipcp.sf_win[i].high == high) {
      ipcp.sf_win[i].count = MIN2(ipcp.sf_win[i].count + 1, SIFT_WIN_MAX);
      return;
    }

    if (ipcp.sf_win[i].count < ipcp.sf_win[weak].count)
      weak = i;
  }

  if (ipcp.sf_win[weak].count) {
    ipcp.sf_win[weak].count--;
    return;
  }

  ipcp.sf_win[weak] = (typeof(ipcp.sf_win[0])){TRUE, high, 1};
  STAT_EVENT(0, IPCP_SIFT_WIN);
}

static Flag sift_vote(uns* holder, uns* vote, uns sig) {
  if (*vote && *holder == sig) {
    *vote = MIN2(*vote + 1, SIFT_VOTE_MAX);
    return TRUE;
  }

  if (*vote) {
    (*vote)--;
    return FALSE;
  }

  if (*holder != sig)
    STAT_EVENT(0, IPCP_SIFT_ROLE_FLIP);

  *holder = sig;
  *vote = 1;
  return TRUE;
}

/* the class reads the table only behind the sweep that cleared it */
static Flag sift_on(void) {
  return ipcp.sf_armed && tempo_run_live();
}

/* the set and tag hash matches tempo_find, the top tag bit marks the type */
static typeof(ipcp.tempo) sift_find(Addr line, uns* set, uns* tag) {
  uns64 h = line * 0x9E3779B97F4A7C15ULL;
  *tag = SIFT_TYPE | ((uns)(h >> 50) & (SIFT_TYPE - 1));
  *set = (h >> 20) % TEMPO_SETS;
  typeof(ipcp.tempo) a = &ipcp.tempo[*set * TEMPO_WAYS];

  for (uns w = 0; w < TEMPO_WAYS; w++) {
    if (tempo_live(&a[w]) && a[w].tag == *tag) {
      ipcp.tempo_lru[*set] = w;
      return &a[w];
    }
  }

  return NULL;
}

static typeof(ipcp.tempo) sift_victim(typeof(ipcp.tempo) a, uns set) {
  uns w = TEMPO_WAYS;
  for (uns i = 0; i < TEMPO_WAYS && w == TEMPO_WAYS; i++)
    if (!tempo_live(&a[i]))
      w = i;

  if (w == TEMPO_WAYS) {
    w = (ipcp.tempo_lru[set] + 1) % TEMPO_WAYS;
    STAT_EVENT(0, IPCP_SIFT_REPL);
  }
  if (tempo_live(&a[w]) && !(a[w].tag & SIFT_TYPE))
    STAT_EVENT(0, IPCP_SIFT_REPL_RUN);

  return &a[w];
}

static void sift_put(uns key, uns c0, uns c1, uns kind) {
  uns set, tag;
  typeof(ipcp.tempo) t = sift_find(sift_line(key), &set, &tag);
  typeof(ipcp.tempo) a = &ipcp.tempo[set * TEMPO_WAYS];

  if (!t)
    t = sift_victim(a, set);

  *t = (typeof(*t)){.tag = tag, .conf = kind, .conf2 = SIFT_HAS_NEXT | SIFT_HAS_NEXT2, .next = c0, .next2 = c1};
  ipcp.tempo_lru[set] = t - a;
  STAT_EVENT(0, IPCP_SIFT_WRITE);
}

static void sift_drop(uns key) {
  uns set, tag;
  typeof(ipcp.tempo) t = sift_find(sift_line(key), &set, &tag);

  if (!t)
    return;

  *t = (typeof(*t)){0};
  STAT_EVENT(0, IPCP_SIFT_DROP);
}

static void sift_disarm(Flag own) {
  ipcp.sf_armed = FALSE;
  ipcp.sf_busy = FALSE;
  for (uns i = 0; i < SIFT_PEND; i++)
    ipcp.sf_pend[i].valid = FALSE;

  ipcp.sf_off = own;
  STAT_EVENT(0, own ? IPCP_SIFT_EXIT : IPCP_SIFT_RUN_END);
  ipcp.tf_sweep = 0;
  ipcp.sf_flush = !own; // run mode moves the sweep after an own exit, once run mode ended only this flag does
}

static void sift_queued(void) {
  if (++ipcp.sf_iss < SIFT_WINDOW)
    return;

  // the used share is half when every entry is right
  Flag poor = 100 * ipcp.sf_used < IPCP_SIFT_EXIT_PCT * SIFT_WINDOW;
  STAT_EVENT(0, IPCP_SIFT_WINDOW);
  STAT_EVENT(0, IPCP_SIFT_SHARE_0 + MIN2(10 * ipcp.sf_used / SIFT_WINDOW, 9));
  ipcp.sf_iss = ipcp.sf_used = 0;

  if (poor)
    sift_disarm(TRUE);
}

static Flag sift_issue(uns stored) {
  Addr line = sift_line(stored);
  // a line the filter holds was queued a moment ago and does not count toward the window
  Flag fresh = !filter_hit(low_line(line));

  if (!issue(line, line, CLASS_SIFT)) {
    STAT_EVENT(0, IPCP_SIFT_QF);
    return FALSE;
  }

  if (fresh)
    sift_queued();
  return TRUE;
}

/* the lines of a call keep their order, once one waits in the pending register every later line waits too */
static void sift_send(const uns* lines, uns n) {
  Flag open = TRUE;
  for (uns i = 0; i < SIFT_PEND; i++)
    open = open && !ipcp.sf_pend[i].valid;

  for (uns k = 0; k < n && ipcp.sf_armed; k++) {
    if (open && sift_issue(lines[k]))
      continue;

    open = FALSE;
    uns i = 0;
    while (i < SIFT_PEND && ipcp.sf_pend[i].valid)
      i++;

    if (i == SIFT_PEND) {
      STAT_EVENT(0, IPCP_SIFT_PEND_FULL);
      continue;
    }

    ipcp.sf_pend[i] = (typeof(ipcp.sf_pend[0])){TRUE, lines[k]};
    STAT_EVENT(0, IPCP_SIFT_PEND);
  }
}

static void sift_pend_drain(void) {
  for (uns i = 0; i < SIFT_PEND && ipcp.sf_armed; i++) {
    if (!ipcp.sf_pend[i].valid)
      continue;

    if (!sift_issue(ipcp.sf_pend[i].line))
      return;

    ipcp.sf_pend[i].valid = FALSE;
  }
}

static void sift_lookup(Addr line) {
  uns set, tag, n = 0;
  uns out[3];
  STAT_EVENT(0, IPCP_SIFT_LOOKUP);
  typeof(ipcp.tempo) t = sift_find(line, &set, &tag);

  if (!t)
    return;

  STAT_EVENT(0, IPCP_SIFT_HIT);
  if (t->conf2 & SIFT_HAS_NEXT)
    out[n++] = t->next;
  if (t->conf2 & SIFT_HAS_NEXT2)
    out[n++] = t->next2;

  // a chain entry has room for one of the two readings of its second child, the speculative entry of that child holds the other
  if (t->conf == SIFT_CHAIN && (t->conf2 & SIFT_HAS_NEXT2)) {
    STAT_EVENT(0, IPCP_SIFT_CHAIN);
    typeof(ipcp.tempo) u = sift_find(sift_line(t->next2), &set, &tag);
    if (u && u->conf == SIFT_SPEC && (u->conf2 & SIFT_HAS_NEXT2)) {
      out[n++] = u->next2;
      STAT_EVENT(0, IPCP_SIFT_CHAIN_HIT);
    }
  }

  sift_send(out, n);
}

static uns sift_lv_won(const Ipcp_Sift_Lv* lv) {
  return lv->w ? lv->b : lv->a;
}

static uns sift_lv_lost(const Ipcp_Sift_Lv* lv) {
  return lv->w ? lv->a : lv->b;
}

/* a pop moves the winner of every level one level up, so the children of the winner of level d are its old sibling and the winner of level d plus 1 */
static void sift_seq(void) {
  const Ipcp_Sift_Lv* q = ipcp.sf_q;
  uns k = ipcp.sf_qk;
  uns s = ipcp.sf_seq++;
  uns set, tag;

  if (!sift_on()) {
    ipcp.sf_busy = FALSE;
    STAT_EVENT(0, IPCP_SIFT_SEQ_LOST);
    return;
  }

  if (s == 0) {
    if (ipcp.sf_root_valid)
      sift_drop(ipcp.sf_root);
    ipcp.sf_root = sift_lv_won(&q[0]);
    ipcp.sf_root_valid = TRUE;
    return;
  }

  if (s + 1 < k) {
    sift_put(sift_lv_won(&q[s - 1]), sift_lv_lost(&q[s - 1]), sift_lv_won(&q[s]), SIFT_PLAIN);
    return;
  }

  uns last = k - 1;
  uns step = s - MAX2(last, 1);

  if (!ipcp.sf_qx_valid) {
    if (k >= 2)
      sift_put(sift_lv_won(&q[last - 1]), sift_lv_lost(&q[last - 1]), sift_lv_won(&q[last]), SIFT_PLAIN);
    ipcp.sf_busy = FALSE;
    return;
  }

  if (step == 0) {
    uns leaf = q[last].leaf;

    if (leaf == SIFT_LEAF_UNKNOWN) {
      typeof(ipcp.tempo) t = sift_find(sift_line(sift_lv_won(&q[last])), &set, &tag);
      leaf = t && t->conf == SIFT_PLAIN && t->conf2 ? SIFT_LEAF_KIDS : SIFT_LEAF_NONE;
    }
    ipcp.sf_qleaf = leaf == SIFT_LEAF_NONE;
    STAT_EVENT(0, ipcp.sf_qleaf ? IPCP_SIFT_END_LEAF : IPCP_SIFT_END_KIDS);
    return;
  }

  if (step == 1) {
    if (k >= 2)
      sift_put(sift_lv_won(&q[last - 1]), sift_lv_lost(&q[last - 1]), ipcp.sf_qleaf ? sift_lv_won(&q[last]) : ipcp.sf_qx,
               ipcp.sf_qleaf ? SIFT_CHAIN : SIFT_PLAIN);
    return;
  }

  // a leaf pair hides whether the element swapped with its winner, both readings are written as speculative
  if (step == 2 && ipcp.sf_qleaf) {
    sift_put(sift_lv_won(&q[last]), sift_lv_lost(&q[last]), ipcp.sf_qx, SIFT_SPEC);
    return;
  }

  sift_put(ipcp.sf_qx, q[last].a, q[last].b, ipcp.sf_qleaf ? SIFT_SPEC : SIFT_PLAIN);
  ipcp.sf_busy = FALSE;
}

#define SIFT_CAND_VOTE 2
#define SIFT_CAND_MAX 3

static void sift_pop_close(void) {
  STAT_EVENT(0, IPCP_SIFT_POP);
  if (ipcp.sf_cand.valid && ipcp.sf_cand.count >= SIFT_CAND_VOTE && !ipcp.sf_cand.bad)
    sift_vote(&ipcp.sf_dx, &ipcp.sf_dx_vote, ipcp.sf_cand.sig);
  ipcp.sf_cand.valid = FALSE;

  uns k = 0;
  while (k < ipcp.sf_n && ipcp.sf_lv[k].va && ipcp.sf_lv[k].vb)
    k++;
  INC_STAT_EVENT(0, IPCP_SIFT_POP_LEVELS, k);
  if (ipcp.sf_x_valid)
    STAT_EVENT(0, IPCP_SIFT_POP_X);

  if (sift_on() && k) {
    if (ipcp.sf_busy)
      STAT_EVENT(0, IPCP_SIFT_SEQ_LOST);
    for (uns i = 0; i < k; i++)
      ipcp.sf_q[i] = ipcp.sf_lv[i];
    ipcp.sf_qk = k;
    ipcp.sf_qx = ipcp.sf_x;
    ipcp.sf_qx_valid = ipcp.sf_x_valid;
    ipcp.sf_seq = 0;
    ipcp.sf_busy = TRUE;
  }

  ipcp.sf_n = 0;
  ipcp.sf_x_valid = FALSE;
}

static void sift_order_vote(uns s) {
  Flag was = ipcp.sf_order >= SIFT_VOTE_ON;

  if (s == 0)
    ipcp.sf_order = MIN2(ipcp.sf_order + 1, SIFT_VOTE_MAX);
  else
    ipcp.sf_order -= ipcp.sf_order > 0;

  if (was != (ipcp.sf_order >= SIFT_VOTE_ON))
    STAT_EVENT(0, IPCP_SIFT_ROLE_FLIP);
}

static uns sift_level_leaf(uns low) {
  // a pair whose children would start past the heap end is a leaf
  uns kids = low_line((Addr)2 * low + ipcp.sf_c);

  if (dbl_sext(low_line((Addr)kids - ipcp.sf_end)) > 0)
    return SIFT_LEAF_NONE;

  if (dbl_sext(low_line((Addr)kids + DBL_SLACK - ipcp.sf_end)) < 0)
    return SIFT_LEAF_KIDS;

  return SIFT_LEAF_UNKNOWN;
}

static void sift_array(uns s, uns a1, uns low) {
  int64 d = dbl_sext(low_line((Addr)low - 2 * (Addr)ipcp.sf_walk - ipcp.sf_c));
  Flag span = ipcp.sf_walk_valid && d >= 0 && d <= DBL_SLACK;

  if (span && dbl_far(low, ipcp.sf_walk) && !ipcp.sf_ord_seen) {
    sift_order_vote(s);
    // one vote per level, the array pc that loads the line second does not vote
    ipcp.sf_ord_seen = TRUE;
  }

  if (s != a1)
    return;

  // the root line, where the heap array starts
  if (low == low_line(-(Addr)ipcp.sf_c - 1)) {
    sift_pop_close();
  } else if (!span) {
    STAT_EVENT(0, IPCP_SIFT_LEVEL_REJECT);
    return;
  }

  ipcp.sf_ord_seen = FALSE;
  ipcp.sf_walk = low;
  ipcp.sf_walk_valid = TRUE;
  if (!ipcp.sf_end_valid || dbl_sext(low_line((Addr)low - ipcp.sf_end)) > 0) {
    ipcp.sf_end = low;
    ipcp.sf_end_valid = TRUE;
  }

  if (ipcp.sf_n == SIFT_LEVELS) {
    STAT_EVENT(0, IPCP_SIFT_LEVEL_FULL);
    return;
  }

  uns leaf = sift_level_leaf(low);
  ipcp.sf_lv[ipcp.sf_n++] = (Ipcp_Sift_Lv){.leaf = leaf};
  STAT_EVENT(0, IPCP_SIFT_LEVEL);
}

static void sift_message(Addr line, Flag second, Ipcp_Event ev) {
  uns stored;
  if (ev == EV_MISS)
    STAT_EVENT(0, IPCP_SIFT_MSG_MISS);
  if (ev != EV_HIT)
    sift_win_vote(line);

  if (!sift_store(line, &stored)) {
    STAT_EVENT(0, IPCP_SIFT_MSG_NOWIN);
    return;
  }

  uns i = 0;
  while (i < ipcp.sf_n && (second ? ipcp.sf_lv[i].vb : ipcp.sf_lv[i].va))
    i++;

  if (i == ipcp.sf_n) {
    STAT_EVENT(0, IPCP_SIFT_ORPHAN);
    return;
  }

  if (second) {
    ipcp.sf_lv[i].b = stored;
    ipcp.sf_lv[i].vb = TRUE;
  } else {
    ipcp.sf_lv[i].a = stored;
    ipcp.sf_lv[i].va = TRUE;
  }
  STAT_EVENT(0, IPCP_SIFT_MSG);

  // the children of this pair load at pop level i plus 2
  if (sift_on() && i + 2 >= IPCP_SIFT_LMIN && ipcp.sf_lv[i].leaf != SIFT_LEAF_NONE)
    sift_lookup(line);
}

static void sift_other(Addr line, uns low, uns sig) {
  uns stored;
  if (ipcp.sf_end_valid && dbl_sext(low_line((Addr)low + ipcp.sf_c + 1)) >= 0 && dbl_sext(low_line((Addr)ipcp.sf_end - low)) >= 0) {
    ipcp.sf_arr = sig; // a load right above this pc reads the value it loaded
    ipcp.sf_arr_valid = TRUE;
    return;
  }

  if (!sift_store(line, &stored))
    return;

  for (uns i = ipcp.sf_n; i-- > 0;) {
    if (!ipcp.sf_lv[i].vb || ipcp.sf_lv[i].b != stored)
      continue;

    if (sift_vote(&ipcp.sf_rl, &ipcp.sf_rl_vote, sig))
      ipcp.sf_lv[i].w = TRUE;
    break;
  }

  if (ipcp.sf_arr_valid && sift_above(sig, ipcp.sf_arr)) {
    if (!ipcp.sf_cand.valid)
      ipcp.sf_cand = (typeof(ipcp.sf_cand)){.valid = TRUE, .sig = sig, .line = stored, .count = 1};
    else if (ipcp.sf_cand.sig == sig && ipcp.sf_cand.line == stored)
      ipcp.sf_cand.count = MIN2(ipcp.sf_cand.count + 1, SIFT_CAND_MAX);
    else if (ipcp.sf_cand.sig == sig)
      ipcp.sf_cand.bad = TRUE;
  }

  if (ipcp.sf_dx_vote && sig == ipcp.sf_dx && !ipcp.sf_x_valid) {
    ipcp.sf_x = stored;
    ipcp.sf_x_valid = TRUE;
  }
}

static void sift_latch(uns sig, uns c) {
  if ((ipcp.sf_a[0].valid && ipcp.sf_a[0].sig == sig) || (ipcp.sf_a[1].valid && ipcp.sf_a[1].sig == sig)) {
    if (dbl_sext(low_line((Addr)c - ipcp.sf_c)) < 0)
      ipcp.sf_c = c;
    return;
  }

  uns s = !ipcp.sf_a[0].valid ? 0 : !ipcp.sf_a[1].valid ? 1 : ipcp.sf_old;
  ipcp.sf_a[s] = (typeof(ipcp.sf_a[0])){TRUE, sig};
  ipcp.sf_old = !s;
  ipcp.sf_c = c;
  ipcp.sf_order = SIFT_VOTE_ON;
  ipcp.sf_n = 0;
  ipcp.sf_ord_seen = ipcp.sf_walk_valid = ipcp.sf_end_valid = ipcp.sf_x_valid = ipcp.sf_arr_valid = ipcp.sf_cand.valid = FALSE;
  STAT_EVENT(0, IPCP_SIFT_ROLE_FLIP);
}

static void sift_arm(void) {
  if (ipcp.sf_armed || ipcp.sf_off || !tempo_run_live() || !ipcp.sf_a[0].valid || !ipcp.sf_a[1].valid ||
      ipcp.sf_rl_vote < SIFT_VOTE_ON || ipcp.sf_dx_vote < SIFT_VOTE_ON || !(ipcp.sf_win[0].valid || ipcp.sf_win[1].valid))
    return;

  ipcp.sf_armed = TRUE;
  ipcp.sf_root_valid = FALSE;
  ipcp.sf_iss = ipcp.sf_used = 0;
  STAT_EVENT(0, IPCP_SIFT_ARM);
  ipcp.tf_sweep = 0;
}

/* the sift down of an implicit binary heap of pointers, the parent to children table is kept by replaying each pop from the load lines alone */
static void sift_access(Addr line_addr, Addr pc, Ipcp_Event ev) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns low = low_line(line);
  uns sig = sift_sig(pc);
  uns hash = (pc ^ (pc >> 16) ^ (pc >> 32)) & 0xFFFF;

  if (!ipcp.sf_armed) {
    STAT_EVENT(0, IPCP_SIFT_WAIT);
  } else {
    uns ip_tag;
    ipcp.cur_ip = ip_slot(pc, &ip_tag);
    sift_pend_drain();
  }

  if (ipcp.sf_busy)
    sift_seq();

  // the 16 bit hash aliases other pcs, only a load on the armed step of the walk latches its pc
  for (uns i = 0; i < DBL_REGS; i++) {
    const typeof(ipcp.dbl[0])* r = &ipcp.dbl[i];

    if (r->valid && r->pc == hash && r->conf >= DBL_LOCK && r->armed && r->last == low)
      sift_latch(sig, r->c);
  }

  if (!ipcp.sf_a[0].valid || !ipcp.sf_a[1].valid)
    return;

  uns a1 = ipcp.sf_order >= SIFT_VOTE_ON ? 0 : 1;
  Flag d1 = sift_above(sig, ipcp.sf_a[a1].sig);

  if (sig == ipcp.sf_a[0].sig || sig == ipcp.sf_a[1].sig)
    sift_array(sig == ipcp.sf_a[0].sig ? 0 : 1, a1, low);
  else if (d1 || sift_above(sig, ipcp.sf_a[!a1].sig))
    sift_message(line, !d1, ev);
  else
    sift_other(line, low, sig);

  sift_arm();
}

#define DFAR_STEP_MAX 4095
#define DFAR_FAR_MIN 2
#define DFAR_STEP_NONE (-4096)
#define DFAR_TAG_BITS 12
#define DFAR_KEY_STEP_BITS 13
#define DFAR_CONF_MAX 3

static uns dfar_key(uns hash, int step, uns* tag) {
  uns ib = LOG2(IPCP_DFAR_TAB_N);
  uns key = hash << DFAR_KEY_STEP_BITS | ((uns)step & ((1 << DFAR_KEY_STEP_BITS) - 1));
  uns idx = 0;
  *tag = 0;

  for (uns x = key; x; x >>= ib)
    idx ^= x & (IPCP_DFAR_TAB_N - 1);
  for (uns x = key >> ib; x; x >>= DFAR_TAG_BITS)
    *tag ^= x & ((1 << DFAR_TAG_BITS) - 1);

  return idx;
}

static void dfar_touch(typeof(&ipcp.dfar_pc[0]) e) {
  uns old = e->valid ? e->rank : IPCP_DFAR_N;

  for (uns i = 0; i < IPCP_DFAR_N; i++) {
    typeof(&ipcp.dfar_pc[0]) x = &ipcp.dfar_pc[i];
    if (x != e && x->valid && x->rank < old)
      x->rank++;
  }
  e->rank = 0;
}

static typeof(&ipcp.dfar_pc[0]) dfar_find(uns hash) {
  for (uns i = 0; i < IPCP_DFAR_N; i++)
    if (ipcp.dfar_pc[i].valid && ipcp.dfar_pc[i].pc == hash)
      return &ipcp.dfar_pc[i];

  return NULL;
}

static void dfar_alloc(uns hash, uns low) {
  typeof(&ipcp.dfar_pc[0]) e = NULL;

  for (uns i = 0; i < IPCP_DFAR_N; i++) {
    typeof(&ipcp.dfar_pc[0]) x = &ipcp.dfar_pc[i];
    if (!x->valid) {
      e = x;
      break;
    }

    if (!e || x->rank > e->rank)
      e = x;
  }

  if (e->valid)
    STAT_EVENT(0, IPCP_DFAR_PC_EVICT);
  e->valid = FALSE;
  dfar_touch(e);
  e->valid = TRUE;
  e->pc = hash;
  e->last = low;
  e->step = DFAR_STEP_NONE;
  STAT_EVENT(0, IPCP_DFAR_PC_ALLOC);
}

static void dfar_train(uns hash, int d1, int d) {
  uns tag;
  typeof(&ipcp.dfar_tab[0]) t = &ipcp.dfar_tab[dfar_key(hash, d1, &tag)];

  STAT_EVENT(0, IPCP_DFAR_TRAIN);
  if (t->tag == tag && abs(d - t->step) <= 1) {
    t->conf = MIN2(t->conf + 1, DFAR_CONF_MAX);
    if (t->step != d)
      t->alt = t->step - d;
    t->step = d;
    STAT_EVENT(0, IPCP_DFAR_TRAIN_AGREE);
    return;
  }

  if (t->tag == tag) {
    *t = (typeof(*t)){tag, 0, d, 0};
    STAT_EVENT(0, IPCP_DFAR_TRAIN_FLIP);
    return;
  }

  if (abs(d) < DFAR_FAR_MIN)
    return;

  if (t->conf) {
    t->conf--;
    STAT_EVENT(0, IPCP_DFAR_TAB_KEPT);
    return;
  }

  // step 0 marks an unwritten entry, a written step always moves the line
  if (t->step)
    STAT_EVENT(0, IPCP_DFAR_TAB_REPL);
  *t = (typeof(*t)){tag, 0, d, 0};
  STAT_EVENT(0, IPCP_DFAR_TAB_NEW);
}

static void dfar_issue(Addr line, Addr pc, const typeof(ipcp.dfar_tab[0])* t) {
  int step[3] = {t->step, 0, 0};
  uns n = 1;

  if (IPCP_DFAR_DEG == 2 && t->alt)
    step[n++] = t->step + t->alt;
  if (IPCP_DFAR_DEG == 3) {
    step[n++] = t->step - 1;
    step[n++] = t->step + 1;
  }

  STAT_EVENT(0, IPCP_DFAR_TRIG);
  uns ip_tag;
  ipcp.cur_ip = ip_slot(pc, &ip_tag);

  for (uns j = 0; j < n && !ipcp.dfar_off; j++) {
    if (!issue(line, line + step[j], CLASS_DFAR))
      break;
    if (abs(step[j]) > 127)
      STAT_EVENT(0, IPCP_DFAR_D127);
  }
}

/* far delta class, a pc that walks objects in memory order repeats its line steps in a short cycle while its lines never repeat */
static void dfar_access(Addr line_addr, Addr pc, Ipcp_Event ev) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns low = low_line(line);
  uns hash = (pc ^ (pc >> 16) ^ (pc >> 32)) & 0xFFFF;
  Ipcp_Class tc = ipcp.train_class;
  Flag gated = tc == CLASS_GS || tc == CLASS_CS || tc == CLASS_PS;
  typeof(&ipcp.dfar_pc[0]) e = dfar_find(hash);

  if (!e) {
    if (ev == EV_HIT || gated)
      return;

    dfar_alloc(hash, low);
    return;
  }

  dfar_touch(e);
  if (low == e->last)
    return;

  int64 d = dbl_sext(low - e->last);
  e->last = low;
  STAT_EVENT(0, IPCP_DFAR_STEP);

  if (llabs(d) > DFAR_STEP_MAX) {
    e->step = DFAR_STEP_NONE;
    STAT_EVENT(0, IPCP_DFAR_STEP_FAR);
    return;
  }

  // a plain hit does not train, the class would unlearn the lines it covers
  if (e->step != DFAR_STEP_NONE && ev != EV_HIT)
    dfar_train(hash, e->step, d);
  e->step = d;

  if (ev == EV_HIT)
    return;

  if (gated) {
    STAT_EVENT(0, IPCP_DFAR_GATED);
    return;
  }

  if (pref_ipcp_queue_pct() > IPCP_DFAR_QMAX) {
    STAT_EVENT(0, IPCP_DFAR_PAUSED);
    return;
  }

  uns tag;
  const typeof(ipcp.dfar_tab[0])* t = &ipcp.dfar_tab[dfar_key(hash, e->step, &tag)];
  STAT_EVENT(0, IPCP_DFAR_LOOKUP);

  if (t->tag != tag)
    return;

  STAT_EVENT(0, IPCP_DFAR_TAG_HIT);
  if (t->conf < IPCP_DFAR_CONF)
    return;

  STAT_EVENT(0, IPCP_DFAR_CONF_OK);
  if (abs(t->step) < DFAR_FAR_MIN) {
    STAT_EVENT(0, IPCP_DFAR_NEAR);
    return;
  }

  // a poor epoch is paid in triggers that would have sent their lines
  if (ipcp.dfar_off) {
    ipcp.dfar_off--;
    STAT_EVENT(0, IPCP_DFAR_OFF);
    return;
  }

  dfar_issue(line, pc, t);
}

#define AFP_TICK_MASK 0xFFFF
#define AFP_POOR_DIV 4

static uns afp_hash(Addr pc) {
  return (pc ^ (pc >> 16) ^ (pc >> 32)) & 0xFFFF;
}

static uns afp_low(Addr line) {
  return line & ((1ULL << AFP_LINE_BITS) - 1);
}

static int64 afp_off(uns from, Addr line) {
  int64 d = (afp_low(line) - from) & ((1ULL << AFP_LINE_BITS) - 1);
  return d >= (1LL << (AFP_LINE_BITS - 1)) ? d - (1LL << AFP_LINE_BITS) : d;
}

static Flag afp_held(Addr line) {
  return ipcp.afp_filt[line % LAB4_AFP_FILT] == ((line / LAB4_AFP_FILT) & AFP_TAG_MASK);
}

static void afp_peek(Addr line_addr) {
  ipcp.afp_first = !afp_held(line_addr >> LOG2(DCACHE_LINE_SIZE));
  // ipcp_feedback sets afp_use for this call, so the reset runs before it
  ipcp.afp_use = AFP_OWN_NONE;
}

static int afp_find(uns hash) {
  for (uns k = 0; k < LAB4_AFP_N; k++)
    if (ipcp.afp_an[k].valid && ipcp.afp_an[k].pc == hash)
      return k;
  return -1;
}

static typeof(ipcp.afp_cand[0])* afp_cand_find(uns hash) {
  for (uns i = 0; i < AFP_CAND; i++)
    if ((ipcp.afp_cand[i].cnt || ipcp.afp_cand[i].barred || ipcp.afp_cand[i].strikes) && ipcp.afp_cand[i].pc == hash)
      return &ipcp.afp_cand[i];
  return NULL;
}

static typeof(ipcp.afp_cand[0])* afp_cand_take(uns hash) {
  typeof(ipcp.afp_cand[0])* c = afp_cand_find(hash);
  if (c)
    return c;

  typeof(ipcp.afp_cand[0])* low = &ipcp.afp_cand[0];
  for (uns i = 1; i < AFP_CAND; i++) {
    typeof(ipcp.afp_cand[0])* x = &ipcp.afp_cand[i];
    if (low->barred != x->barred ? low->barred : x->cnt < low->cnt)
      low = x;
  }

  *low = (typeof(*low)){.pc = hash};
  return low;
}

static void afp_bar(uns hash) {
  typeof(ipcp.afp_cand[0])* c = afp_cand_take(hash);
  c->cnt = 0;
  c->barred = TRUE;
}

static void afp_own_free(typeof(&ipcp.afp_an[0]) a) {
  STAT_EVENT(0, IPCP_AFP_OWN_FREE);
  a->valid = FALSE;
  afp_bar(a->pc);
  typeof(ipcp.afp_cand[0])* c = afp_cand_find(a->pc);
  c->strikes = MIN2(c->strikes + 1, AFP_STRIKE_MAX);
  c->wait = 1 << (c->strikes - 1);
}

static void afp_close(uns k, Addr line) {
  typeof(ipcp.afp_an[0])* a = &ipcp.afp_an[k];
  for (uns o = 0; o < AFP_SPAN; o++) {
    if (a->fp[o])
      a->ctr[o] = MIN2(a->ctr[o] + 1, AFP_CTR_MAX);
    else if (a->ctr[o])
      a->ctr[o]--;
    a->fp[o] = FALSE;
  }
  STAT_EVENT(0, IPCP_AFP_CLOSE);

  if (a->sent >= AFP_WINDOW) {
    a->owned = 0;
    Flag poor = AFP_POOR_DIV * a->used < a->sent;
    if (poor && a->raised) {
      STAT_EVENT(0, IPCP_AFP_FREE);
      a->valid = FALSE;
      afp_bar(a->pc);
      return;
    }

    if (poor && !a->raised)
      STAT_EVENT(0, IPCP_AFP_THR_UP);
    a->raised = poor;
    a->sent = a->used = 0;
  }

  uns thr = a->raised ? AFP_THR_RAISED : LAB4_AFP_THR;
  a->line = afp_low(line);
  ipcp.afp_last = k;

  for (uns o = 0; o < AFP_SPAN; o++) {
    a->pend[o] = FALSE;
    if (o == AFP_REACH || a->ctr[o] < thr)
      continue;

    if (afp_held(line + o - AFP_REACH)) {
      STAT_EVENT(0, IPCP_AFP_PEND_SEEN);
      continue;
    }

    a->pend[o] = TRUE;
    STAT_EVENT(0, IPCP_AFP_PEND);
  }
}

static Flag afp_stride_trained(void) {
  Ipcp_Class tc = ipcp.train_class;
  return tc == CLASS_GS || tc == CLASS_CS || tc == CLASS_PS;
}

static void afp_timer(void) {
  ipcp.afp_bar_tick = (ipcp.afp_bar_tick + 1) & AFP_TICK_MASK;
  if (ipcp.afp_bar_tick)
    return;

  // lab4_afp_age, a score is the uses of the last few timer periods, an anchor without recent uses becomes replaceable
  for (uns k = 0; LAB4_AFP_AGE && k < LAB4_AFP_N; k++)
    ipcp.afp_an[k].score /= 2;

  for (uns i = 0; i < AFP_CAND; i++) {
    if (ipcp.afp_cand[i].wait > 1) {
      ipcp.afp_cand[i].wait--;
      continue;
    }

    if (ipcp.afp_cand[i].barred)
      STAT_EVENT(0, IPCP_AFP_BAR);
    ipcp.afp_cand[i].barred = FALSE;
  }
}

static void afp_own_check(void) {
  if (!LAB4_AFP_OWN || ipcp.afp_use == AFP_OWN_NONE)
    return;

  typeof(ipcp.afp_an[0])* u = &ipcp.afp_an[ipcp.afp_use];

  if (u->valid && afp_stride_trained()) {
    u->owned = MIN2(u->owned + 1, AFP_CNT_MAX);
    STAT_EVENT(0, IPCP_AFP_OWN_USE);
  }

  // the lines belong to the stride and stream classes, afp only takes their queue slots
  if (u->valid && u->used >= LAB4_AFP_OWN_MIN && 100 * u->owned > LAB4_AFP_OWN * u->used)
    afp_own_free(u);
  ipcp.afp_use = AFP_OWN_NONE;
}

/* call after ipcp_train, the ring records whether train_class owns the line */
static void afp_access(Addr line_addr, Addr pc) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  uns hash = afp_hash(pc);
  Flag first = ipcp.afp_first;

  afp_timer();
  afp_own_check();

  for (uns k = 0; k < LAB4_AFP_N; k++) {
    typeof(ipcp.afp_an[0])* a = &ipcp.afp_an[k];
    int64 d = afp_off(a->line, line);
    if (!a->valid || d < -AFP_REACH || d >= AFP_REACH)
      continue;

    a->fp[d + AFP_REACH] = TRUE;
    if (a->pend[d + AFP_REACH])
      STAT_EVENT(0, IPCP_AFP_PEND_READ);
    a->pend[d + AFP_REACH] = FALSE;
  }

  if (!first)
    return;

  STAT_EVENT(0, IPCP_AFP_TOUCH);
  int own = afp_find(hash);
  if (own >= 0)
    afp_close(own, line);

  ipcp.afp_filt[line % LAB4_AFP_FILT] = (line / LAB4_AFP_FILT) & AFP_TAG_MASK;
  ipcp.afp_ring[ipcp.afp_ring_head] = (typeof(ipcp.afp_ring[0])){hash, afp_low(line), afp_stride_trained()};
  ipcp.afp_ring_head = (ipcp.afp_ring_head + 1) % AFP_RING;
  ipcp.afp_ring_n = MIN2(ipcp.afp_ring_n + 1, AFP_RING);
}

static void afp_install(typeof(ipcp.afp_cand[0])* c, uns from, int64 d) {
  int v = -1;
  for (uns k = 0; k < LAB4_AFP_N && v < 0; k++)
    if (!ipcp.afp_an[k].valid)
      v = k;

  if (v < 0) {
    uns lo = 0;
    for (uns k = 1; k < LAB4_AFP_N; k++)
      if (ipcp.afp_an[k].score < ipcp.afp_an[lo].score)
        lo = k;

    if (ipcp.afp_an[lo].score < AFP_NOM) {
      v = lo;
      STAT_EVENT(0, IPCP_AFP_REPLACE);
    }
  }

  c->cnt = 0;
  if (v < 0)
    return;

  typeof(ipcp.afp_an[0])* a = &ipcp.afp_an[v];
  *a = (typeof(*a)){
    .valid = TRUE,
    .pc = c->pc,
    // the nominated first touch opens the first generation, an anchor without a line would cost 16 more valid bits
    .line = from,
    // lab4_afp_age, a new anchor holds its slot until the first halving instead of until the next install
    .score = LAB4_AFP_AGE ? AFP_NOM : 0
  };
  a->fp[d + AFP_REACH] = TRUE;
  STAT_EVENT(0, IPCP_AFP_INSTALL);
}

/* the demand mlc miss tap of spp */
void pref_ipcp_afp_umlc_miss(Addr line, Addr pc) {
  uns hash = afp_hash(pc);

  STAT_EVENT(0, IPCP_AFP_UMLC_MISS);
  for (uns k = 0; k < LAB4_AFP_N; k++) {
    int64 d = afp_off(ipcp.afp_an[k].line, line);
    if (ipcp.afp_an[k].valid && d >= -AFP_REACH && d < AFP_REACH) {
      STAT_EVENT(0, IPCP_AFP_UMLC_COVERED);
      return;
    }
  }

  Flag owned = FALSE, barred = FALSE;
  for (uns j = 0; j + AFP_RING_SKIP < ipcp.afp_ring_n; j++) {
    const typeof(ipcp.afp_ring[0])* r = &ipcp.afp_ring[(ipcp.afp_ring_head + AFP_RING - ipcp.afp_ring_n + j) % AFP_RING];
    int64 d = afp_off(r->line, line);

    if (r->pc == hash || !d || d < -AFP_REACH || d >= AFP_REACH)
      continue;

    if (r->owned) {
      owned = TRUE;
      continue;
    }

    typeof(ipcp.afp_cand[0])* c = afp_cand_find(r->pc);
    if (c && c->barred) {
      barred = TRUE;
      continue;
    }

    if (afp_find(r->pc) >= 0)
      return;

    STAT_EVENT(0, IPCP_AFP_NOM);
    c = afp_cand_take(r->pc);
    if (++c->cnt >= AFP_NOM)
      afp_install(c, r->line, d);
    return;
  }

  if (owned)
    STAT_EVENT(0, IPCP_AFP_NOM_OWNED);
  if (barred)
    STAT_EVENT(0, IPCP_AFP_NOM_BARRED);
}

static void afp_drain(Addr line_addr) {
  Addr line = line_addr >> LOG2(DCACHE_LINE_SIZE);
  Flag any = FALSE;

  for (uns k = 0; k < LAB4_AFP_N && !any; k++)
    for (uns o = 0; o < AFP_SPAN && !any && ipcp.afp_an[k].valid; o++)
      any = ipcp.afp_an[k].pend[o];

  if (!any)
    return;

  if (ipcp.pam_ring_n) {
    STAT_EVENT(0, IPCP_AFP_RING_WAIT);
    return;
  }

  if (100 * (uns)__builtin_popcountll(ipcp.q_hist) > LAB4_AFP_QMAX * 64) {
    STAT_EVENT(0, IPCP_AFP_PAUSED);
    return;
  }

  uns cur_ip = ipcp.cur_ip;
  uns n = 0;
  for (uns i = 0; i < LAB4_AFP_N && n < LAB4_AFP_DEG; i++) {
    uns k = (ipcp.afp_last + i) % LAB4_AFP_N;
    typeof(ipcp.afp_an[0])* a = &ipcp.afp_an[k];

    if (!a->valid)
      continue;

    Addr base = line - afp_off(a->line, line);
    for (int d = 1; d <= AFP_REACH && n < LAB4_AFP_DEG; d++) {
      for (int s = 0; s < 2 && n < LAB4_AFP_DEG; s++) {
        int o = s ? -d : d;
        if (o >= AFP_REACH || !a->pend[o + AFP_REACH])
          continue;

        if (ipcp.ins_cycle == cycle_count && ipcp.ins_count >= PREF_INSERT_PER_CYCLE) {
          STAT_EVENT(0, IPCP_AFP_CAP_WAIT);
          ipcp.cur_ip = cur_ip;
          return;
        }

        Addr target = base + o;
        Flag recent = filter_hit(low_line(target));
        ipcp.cur_ip = k;
        Flag ok = issue(line, target, CLASS_AFP);
        ipcp.cur_ip = cur_ip;
        if (!ok) {
          STAT_EVENT(0, IPCP_AFP_QF);
          return;
        }

        a->pend[o + AFP_REACH] = FALSE;
        if (recent)
          continue;

        a->sent = MIN2(a->sent + 1, AFP_CNT_MAX);
        n++;
      }
    }
  }
}

void pref_ipcp_dl0_miss(Addr line_addr, Addr load_pc) {
  if (load_pc)
    afp_peek(line_addr);

  // the cancel tap of the mlc class, it shares no state with ipcp
  lab4_scale_dl0_miss(line_addr >> LOG2(DCACHE_LINE_SIZE), load_pc);
  if (LAB4_DC_FILTER)
    lab4_seen_add(line_addr >> LOG2(DCACHE_LINE_SIZE));

  ipcp_feedback(line_addr, FALSE, TRUE);
  ipcp_train(line_addr, load_pc);
  if (!load_pc)
    return;

  afp_access(line_addr, load_pc);
  ipcp_tempo(line_addr, load_pc);
  spat_access(line_addr, load_pc);
  dbl_access(line_addr, load_pc, EV_MISS);
  dfar_access(line_addr, load_pc, EV_MISS);
  sift_access(line_addr, load_pc, EV_MISS);
  pam_access(line_addr, load_pc, EV_MISS);
  afp_drain(line_addr);
}

void pref_ipcp_dl0_hit(Addr line_addr, Addr load_pc) {
  if (load_pc)
    afp_peek(line_addr);

  if (LAB4_DC_FILTER)
    lab4_seen_add(line_addr >> LOG2(DCACHE_LINE_SIZE));

  ipcp_feedback(line_addr, FALSE, FALSE);
  ipcp_train(line_addr, load_pc);
  if (!load_pc)
    return;

  afp_access(line_addr, load_pc);
  spat_access(line_addr, load_pc);
  dbl_access(line_addr, load_pc, EV_HIT);
  dfar_access(line_addr, load_pc, EV_HIT);
  sift_access(line_addr, load_pc, EV_HIT);
  pam_access(line_addr, load_pc, EV_HIT);
  afp_drain(line_addr);
}

void pref_ipcp_dl0_pref_hit(Addr line_addr, Addr load_pc) {
  if (load_pc)
    afp_peek(line_addr);

  if (LAB4_DC_FILTER)
    lab4_seen_add(line_addr >> LOG2(DCACHE_LINE_SIZE));

  ipcp_feedback(line_addr, TRUE, FALSE);
  ipcp_train(line_addr, load_pc);
  if (!load_pc)
    return;

  afp_access(line_addr, load_pc);

  // prefetched hits train the table too, a hidden miss still belongs to the miss sequence
  ipcp_tempo(line_addr, load_pc);
  spat_access(line_addr, load_pc);
  dbl_access(line_addr, load_pc, EV_PREF_HIT);
  dfar_access(line_addr, load_pc, EV_PREF_HIT);
  sift_access(line_addr, load_pc, EV_PREF_HIT);
  pam_access(line_addr, load_pc, EV_PREF_HIT);
  afp_drain(line_addr);
}
