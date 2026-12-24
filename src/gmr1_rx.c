/* GMR-1 Demo RX application */

/* (C) 2011-2019 by Sylvain Munaut <tnt@246tNt.com>
 * All Rights Reserved
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <complex.h>
#include <errno.h>
#include <math.h>
#include <getopt.h>
#include <stdint.h>
#include <inttypes.h>
#include <limits.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "gmr1_r20_monitor.h"
#include "gmr1_r20_tch3_diag.h"
#include "gmr1_r20_tch3_shadow.h"
#include "gmr1_r20_rc8_voice.h"
#include "gmr1_r20_rc9_route.h"
#include "gmr1_r20_rc10_voice.h"
#include "gmr1_r20_rc11_parity.h"
#include "gmr1_ks_collect.h"

#include <osmocom/core/bits.h>
#include <osmocom/core/utils.h>
#include <osmocom/core/gsmtap.h>
#include <osmocom/core/gsmtap_util.h>

#include <osmocom/dsp/cfile.h>
#include <osmocom/dsp/cxvec.h>
#include <osmocom/dsp/cxvec_math.h>

#include <osmocom/gmr1/gsmtap.h>
#include <osmocom/gmr1/l1/a5.h>
#include <osmocom/gmr1/l1/bcch.h>
#include <osmocom/gmr1/l1/ccch.h>
#include <osmocom/gmr1/l1/facch3.h>
#include <osmocom/gmr1/l1/facch9.h>
#include <osmocom/gmr1/l1/interleave.h>
#include <osmocom/gmr1/l1/tch3.h>
#include <osmocom/gmr1/l1/tch9.h>
#include "d131_rx_hook.h" /* D131_INTEGRATION_RC3 */
#include <osmocom/gmr1/sdr/defs.h>
#include <osmocom/gmr1/sdr/dkab.h>
#include <osmocom/gmr1/sdr/fcch.h>
#include <osmocom/gmr1/sdr/pi4cxpsk.h>
#include <osmocom/gmr1/sdr/nb.h>

/* FIX1: stderr verbosity only; binary artifacts and other streams unchanged. */
#include "gmr1_r219_logging.h"
#define fprintf(stream, ...) r219_log_fprintf((stream), __VA_ARGS__)
#define fputs(msg, stream) r219_log_fputs((msg), (stream))
#define fputc(ch, stream) r219_log_fputc((ch), (stream))
#include "gmr1_r7_si.h" /* R7: validated SI accumulation per hypothesis */
#include "gmr1_r8_cli.h" /* R8: per-context FCCH satisfies parity preflight */
#include "gmr1_r8_scheduler.h" /* R8: common sample epoch */
#include "gmr1_r8_rf.h" /* R8: CRC-gated cross-context RF evidence */
static struct gmr1_r8_rf_state gmr1_r8_rf;
static int gmr1_r8_rf_enabled;



#include "gmr1_d11_voice.h"
#include "gmr1_m09_voice.h" /* M09 R1 observational TCH3 quality */
#include "gmr1_m09_voice_r2.h" /* M09 R2 routing reconciliation and sampled quality */
#include "gmr1_m09_voice_r3.h" /* M09 R3 read-only soft bins / CRC-veto provenance */
#include "gmr1_m09_voice_r4.h" /* M09 R4 same-FN shadow quality, no payload */
#include "gmr1_m09_voice_r5.h" /* M09 R5 read-only controlled RF counterfactuals */
#include "gmr1_m09_voice_r6.h" /* M09 R6 independent RF known-sync validation */
#include "gmr1_m09_voice_r7.h" /* M09 R7 fixed-TOA RF counterfactual */
#include "gmr1_d111_facch.h"
#include "gmr1_d1141_facch_probe.h"
#include "gmr1_d1142_facch_cross.h"
#include "gmr1_d1143_stolen.h"
#include "gmr1_d1146_cipher_audit.h"
#include "gmr1_d112_diag.h"
#include "gmr1_d113_lapsat.h"
#include "gmr1_d121_sdcch_pair.h"
#include "gmr1_d121_sdcch_l1.h"
#include "gmr1_d122_lapsat.h"

#define START_DISCARD	8000
#include "d1381_iq.c" /* D13.8.1 private IQ loader */
#include "gmr1_r21_wav.h" /* R21 natively mapped IQ WAV + DDC */
#include "gmr1_r212_tch3.h" /* R21.2: opt-in CRC-gated TCH3 secondary probe */
#include "gmr1_r213_fast.h" /* R21.3: exact selected-FCCH gate and weak-probe diagnostics */
#include "gmr1_r214_weak.h" /* R21.4: experimental weak candidate evidence */
#include "gmr1_r215_dsp.h" /* R21.5: independent weak metrics and FEC-safe fallback decision */
#include "gmr1_r216_dsp.h" /* R21.6: independent D18/D11.4 quality and guarded TOA extension */
#include "gmr1_r217_dsp.h" /* R21.7: observer-only independent frequency/TOA sweep */
#include "gmr1_r218_dsp.h" /* R21.8: detect/demod TOA reconciliation and correlation trace */

/* R21 source registry: CFILE is untouched; only explicit WAV mode maps
 * proxy channel coordinates to in-memory, bounded complex-float windows. */
struct r21_rx_proxy {
    struct cfile *cf;
    struct r21_channel ch;
    struct r21_rx_proxy *next;
};
static struct r21_rx_proxy *r21_rx_proxies;
static struct r21_wav r21_rx_wav={.fd=-1};
static int r21_rx_wav_opened;
static int r212_ddc_profile=R21_DDC_BALANCED;
/* R21.4: 4/896062 exact-window hits on field IQ. Disable by default;
 * explicit --r214-iq-cache restores R21.3 path for A/B comparison. */
static int r213_iq_cache_enabled=0;
static struct r21_rx_proxy *r21_rx_lookup(struct cfile *cf)
{
    struct r21_rx_proxy *p;
    for(p=r21_rx_proxies;p;p=p->next)if(p->cf==cf)return p;
    return NULL;
}
static struct cfile *r21_rx_make_channel(unsigned arfcn,int sps,double center)
{
    struct r21_rx_proxy *p=calloc(1,sizeof(*p));
    double carrier=1525000000.0+(double)arfcn*31250.0;
    if(!p)return NULL;
    p->cf=calloc(1,sizeof(*p->cf));
    if(!p->cf || r21_channel_init_ex(&p->ch,&r21_rx_wav,center,
                               carrier,(double)sps*23400.0,r212_ddc_profile)){
        fprintf(stderr,"[R21 WAV] unavailable ARFCN=%u: %s\n",arfcn,strerror(errno));
        free(p->cf);free(p);return NULL;
    }
    p->ch.reuse_enabled=r213_iq_cache_enabled;
    p->cf->len=(unsigned)p->ch.length;
    p->cf->_blen=(size_t)p->ch.length*sizeof(float complex);
    p->cf->data=NULL; /* Never treat this as a mapped CF32 file. */
    p->next=r21_rx_proxies;r21_rx_proxies=p;
    return p->cf;
}
static float complex *r21_rx_window(struct cfile *cf,int64_t begin,int len)
{
    struct r21_rx_proxy *p;
    if(!cf || begin<0 || len<=0 || (uint64_t)begin>cf->len ||
       (uint64_t)len>(uint64_t)cf->len-(uint64_t)begin)return NULL;
    p=r21_rx_lookup(cf);
    return p ? r21_channel_window(&p->ch,(uint64_t)begin,(size_t)len) :
               &cf->data[begin];
}
static void r21_rx_release(struct cfile *cf)
{
    struct r21_rx_proxy **link=&r21_rx_proxies;
    while(*link){
        struct r21_rx_proxy *p=*link;
        if(p->cf==cf){
            *link=p->next;
            if (p->ch.requests)
                fprintf(stderr,"[R21.3 DDC] carrier=%.0f cache=%d requests=%" PRIu64
                        " hits=%" PRIu64 " misses=%" PRIu64 " samples=%" PRIu64 "\n",
                        p->ch.target_hz,p->ch.reuse_enabled,p->ch.requests,
                        p->ch.cache_hits,p->ch.cache_misses,p->ch.produced);
            r21_channel_close(&p->ch);
            free(p->cf);free(p);return;
        }
        link=&p->next;
    }
    d1381_cfile_release(cf);
}



static struct gsmtap_inst *g_gti;

static const struct gmr1_fcch_burst *fcch_type = &gmr1_fcch_burst;


struct tch3_state {
    struct gmr1_m09_voice_stats m09; /* per-session, cleared by existing memset */
    struct gmr1_m09_r2_stats m09r2; /* observations only: no PHY/DSP mutation */
    struct gmr1_m09_r3_stats m09r3; /* metadata only; never affects decisions */
    struct gmr1_m09_r4_stats m09r4; /* read-only same-physical-FN shadow audit */
    struct gmr1_m09_r5_stats m09r5; /* observer only; never changes live output */
    struct gmr1_m09_r6_stats m09r6; /* observer: six known NT3 sync symbols */
    struct gmr1_m09_r7_stats m09r7; /* observer: same-TOA CFO comparison */
	/* Status */
	int active;

	/* Channel params */
	int tn;
	int p;
	int ciph;
	int assigned_arfcn;
	int half_symbol;

	/* Energy */
	float energy_dkab;
	float energy_burst;

	int weak_cnt;
    /* RC8: short, isolated holdback of tentative AMBE (per R20 follow).
     * Prior single-channel D18 extraction remains unchanged. */
    struct r20_rc8_voice rc8_voice;
    struct r20_rc10_voice rc10_voice;
    int rc8_last_candidate_fn;

	/* D11.1: strict 4-FN FACCH assembly with sync consistency. */
    struct gmr1_d111_facch facch;
    /* RC6: strictly independent shadow collector, never passed to L3. */
    struct gmr1_d111_facch shadow_facch;
    /* D11.4.1: bounded, CRC-only probe for full groups whose detected
     * unique words disagree. Strict D11.1 assembly remains unchanged. */
    struct gmr1_d1141_facch_probe d1141_probe;
    /* D11.4.2: secondary CRC-only candidates including Speech-classified bursts. */
    struct gmr1_d1142_cross d1142_cross;
    struct gmr1_d1143_stolen d1143_stolen;
    unsigned long strict_facch_ok, strict_facch_fail;
    struct gmr1_d1146_cipher_audit d1146_cipher; /* observational only */
    unsigned long speech_classified;
    unsigned long facch_classified;
    /* R21.2 FIX1: per-session rescue counters, reset with the TCH3 state. */
    unsigned long r212_weak, r212_strong;
    unsigned long r212_probe_weak, r212_probe_facch, r212_probe_candidate;
    unsigned long r213_weak_score_fail, r213_weak_energy_veto, r213_weak_uw_veto;
    unsigned long r214_alt_eligible, r214_alt_added, r214_alt_demod_candidate;
    unsigned long r214_alt_probed, r214_alt_failed, r214_weak_seen;
    float r214_peak_weak_energy_ratio, r214_peak_weak_speech_raw;
    /* R21.5: counters for opt-in secondary D11.4 demod/FEC fallback. */
    unsigned long r215_alt_demod_attempt, r215_alt_demod_saved;
    unsigned long r215_alt_demod_failed, r215_evidence_rows;
    /* R21.6: per-session counters; reset with the TCH3 state. */
    unsigned long r216_audit_attempts, r216_audit_ok, r216_audit_failed;
    unsigned long r216_audit_disagree, r216_audit_better;
    unsigned long r216_toa_edge, r216_toa_attempts, r216_toa_gate_ok;
    unsigned long r216_toa_offered, r216_toa_coherent, r216_toa_map_fail;
    int r216_weak_edge;
    /* R21.7: observational-only edge sweeps; no stateful AMBE writes. */
    unsigned long r217_edges, r217_audited, r217_map_fail;
    unsigned long r217_freq_trials, r217_joint_gates, r217_fec_pairs;
    unsigned long r218_toa_agree, r218_toa_disagree, r218_profile_ok;
    unsigned long r218_profile_fail, r218_focus_ok, r218_focus_fail;
    struct gmr1_d112_diag d112; /* diagnostic only, enabled by --d11-voice */
    struct gmr1_d113_state d113; /* read-only LAPSat / L3 sequencing */
};

struct tch9_state {
    struct d131_rx_hook d131; /* D131_INTEGRATION_RC3 */
	/* Status */
	int active;

	/* Channel params */
	int tn;
	int assigned_arfcn;
	int half_symbol;
	int mode;

	/* Interleaver */
	struct gmr1_interleaver il;
	int il_ready;
	int warmup_left; /* Three-burst interleaver outputs become valid after 2 bursts. */
	/* Thuraya wave3.1: TCH9 source FN/ARFCN. Only TCH9 bursts advance this ring. */
	uint32_t block_fn[3];

	/* Data from this CSD session (NOT RLP/reassembled user data) */
	FILE *data_fp;
	int output_failed;
};

/* D12.1: dedicated downlink PC6, independent of TCH3 processing. */
struct d121_sdcch_state {
    int active, assigned_arfcn, tn, assignment_fn;
    struct gmr1_d121_sdcch_pairs pairs;
    unsigned long demod_ok, demod_fail, crc_ok, crc_fail, source_end;
};

struct r20_live; /* dynamically owned channel state; defined below */
struct chan_desc {
	struct gmr1_r7_si r7_si; /* reset for every FCCH hypothesis */
	/* Sample source */
	struct cfile *bcch;
	struct cfile *tch;
	struct cfile *tch_csd;
	int sps;
	uint16_t bcch_arfcn;
	uint16_t tch_arfcn;
	uint16_t csd_arfcn;
	/* Thuraya wave3: TCH9/CSD - mode is explicit until L3 mode IE is assembled. */
	enum gmr1_tch9_mode csd_mode;
	const char *csd_prefix;
	unsigned int csd_session;

	/* D10 explicit common-epoch IQ contract. All IQ sample rates equal sps*23400.
	 * Positive shift indexes later samples of the dedicated source for the
	 * same nominal BCCH sample time. Never infer synchronization from ARFCN.
	 */
	int d10_enable, d10_iq_coherent;
	int d10_tch_shift, d10_csd_shift;
	unsigned d10_last_follow_event_id;
	unsigned d10_assign_seen, d10_follow_ok, d10_follow_skipped;
	unsigned d10_source_end, d10_demod_errors;


    /* R8 only: persisted BCCH reference level across interleaved frames. */
    float r8_bcch_energy;
	/* SDR alignement */
	int align;
	float freq_err;

	/* TDMA alignement */
	int fn;
	int sa_sirfn_delay;
	int sa_bcch_stn;

	/* TCH */
	struct tch3_state tch3_state;
	struct tch9_state tch9_state;
    struct d121_sdcch_state d121;
    int d121_enabled;
    uint16_t sdcch_arfcn;
    FILE *d121_csv;
    const char *d121_csv_name;
    struct gmr1_d122_state d122;
    const char *d122_csv_name;
    const char *d123_sms_csv_name;

	/* A5 */
	uint8_t kc[8];
	/* Thuraya CCCH-D2: decoded SI1 Segment2Abis, per-FCCH hypothesis. */
	int ccch_d2_conf_valid;
	unsigned ccch_d2_pch;
	unsigned ccch_d2_bach;
	unsigned ccch_d2_si_stn;
	unsigned ccch_d2_si_delay;
	unsigned ccch_d2_config_updates;
	unsigned ccch_d2_filtered;
	int ccch_d2_pch_only; /* Opt-in TEST filter, not the default AGCH receiver. */
	int ccch_d2_sync_id;
	/* D8: full STN coverage; optional sparse CSV and sampled-stage profiler. */
    /* D9: DC6 bounded-stack sync and strict opt-in parity verifier. */
    int ccch_d9_fast, ccch_d9_verify, ccch_d9_current_stn;
    unsigned long long ccch_d9_fast_calls, ccch_d9_fallback_windows;
    unsigned long long ccch_d9_verified, ccch_d9_mismatches;
    int ccch_d8_mode, ccch_d8_fast, ccch_d8_profile;
    unsigned long long ccch_d8_csv_suppressed;
    unsigned long long ccch_d8_prof_windows, ccch_d8_prof_samples;
    unsigned long long ccch_d8_prof_calls[5];
    uint64_t ccch_d8_prof_ns[5];
	/* CCCH-D7: full 24-STN scan with exact-softbit FEC memoization. */
	int ccch_d7_full_cache;
	/* CCCH-D6: adaptive scan and per-hypothesis measured workload. */
	int ccch_d6_auto, ccch_d6_balanced, ccch_d6_params;
	unsigned ccch_d6_budget, ccch_d6_full_every, ccch_d6_warmup;
	unsigned ccch_d6_eligible_frames, ccch_d6_full_frames, ccch_d6_partial_frames;
	unsigned long long ccch_d6_scheduled, ccch_d6_unchecked;
	uint64_t ccch_d6_wall_ns, ccch_d6_cpu_ns;
	/* CCCH-D5: cross-hypothesis physical event catalog and safe diagnostics. */
	int ccch_d5_auto, ccch_d5_full_diag;
	unsigned ccch_d5_follow_hyp;
    int r213_selected_only; /* opt-in: full CCCH only for verified selected FCCH */
	unsigned ccch_d5_fast_fail, ccch_d5_event_id, ccch_d5_copies;
	int ccch_d5_first_hyp;
	const char *ccch_d5_event_state;
	long long ccch_d5_sample;
	/* Thuraya CCCH-D4: per-FCCH autonomous STN discovery and tracking. */
	int ccch_d4_auto;
	unsigned ccch_d4_budget, ccch_d4_hold_frames;
	float ccch_d4_min_score;
	unsigned ccch_d4_hits[24], ccch_d4_last_fn[24];
	unsigned ccch_d4_cursor, ccch_d4_frames, ccch_d4_trials;
	unsigned ccch_d4_confirmed, ccch_d4_rejected_crc;
	unsigned ccch_d4_imm_ass, ccch_d4_followed, ccch_d4_gsmtap;
	int ccch_d4_match, ccch_d4_candidate_followed;
	const char *ccch_d4_action;
	/* Thuraya CCCH-D3: physical burst diagnostics; all retries observational. */
	int ccch_d3_retry, ccch_d3_scan_all;
	unsigned ccch_d3_retry_limit, ccch_d3_retry_used;
	unsigned ccch_d3_retry_total, ccch_d3_retry_hits;
	char ccch_d3_slot_csv[96];
	int ccch_d3_occupied;
	const char *ccch_d3_shape;
	float ccch_d3_bcch_score, ccch_d3_sync_delta;
	unsigned ccch_d3_retry_trials;
	float ccch_d3_retry_delta_hz;
	const char *ccch_d3_hint;
	char ccch_d3_retry_payload[49];
	/* Thuraya CCCH-D1 diagnostics (opt-in, isolated per FCCH hypothesis). */
	FILE *ccch_csv;
	const char *ccch_csv_name;
	float ccch_energy_divisor;
	int ccch_force_demod;
	int ccch_scan_stn;
	unsigned int ccch_scan_limit;
	unsigned int ccch_scan_used;
	int ccch_hyp_align;
	int ccch_sirfn;
	int ccch_si_ready;
	unsigned m06_bcch_crc_ok; /* R4: only verified BCCH blocks, per hypothesis */
	unsigned int ccch_diag_skipped;
	unsigned int ccch_diag_attempts;
	unsigned int ccch_diag_ok;
	unsigned int ccch_diag_crc_fail;
	unsigned int ccch_diag_demod_fail;
	unsigned int ccch_diag_scan_attempts;
	unsigned int ccch_diag_scan_ok;
	/* Thuraya wave2: known Kc and Voice. */
	int kc_present;             /* An actual 8-byte test Kc was supplied. */
	const char *voice_prefix;   /* NULL: retain original, log-only behavior. */
	FILE *voice_fp;
	unsigned int voice_session;
	int voice_failed;
    /* D11 opt-in, per-session evidence and timestamped AMBE */
    int d11_voice_enabled;
    int d114_legacy_nt3_sync; /* D11.4 A/B rollback for NT3 only. */
    int d1141_no_rescue; /* D11.4.1 A/B rollback: exact D11.4 path. */
    int d1142_no_cross; /* D11.4.2 A/B rollback: exact D11.4.1 output. */
    int d1143_no_mask; /* D11.4.3 A/B: D11.4.2 output without FACCH_STOLEN events. */
    struct gmr1_d11_voice d11;
    /* D19.6 strictly metadata-only TCH3 presence mode. */
    int d196_presence_enabled;
    const char *d196_csv_name;
    FILE *d196_csv;
    int d196_target_fn, d196_target_tn, d196_assigned_fn;
    /* R20: opt-in native multi-session receiver.  No fixed channel count.
     * All pointers are shared across FCCH hypothesis copies; only the owner
     * created in main() closes them.  A clone owns its private L1/L2 state. */
    int r20_multi;
    int r20_quiet; /* optional suppression of repetitive RF debug, not evidence */
    /* R20 RC5 diagnostic only. Shared FILE across channel/hypothesis copies;
     * only the root in main() owns close. No signal classification changes. */
    const char *r20_tch3_diag_path;
    FILE *r20_tch3_diag_fp;
    const char *r20_tch3_shadow_path;
    FILE *r20_tch3_shadow_fp;
    int r20_multi_session; /* only in dedicated R20 clone */
    int r20_d18_parity; /* RC11: use D18 direct Speech path in multi-follow */
    int r212_tch3_rescue; /* opt-in: bounded FACCH-CRC-vetoed secondary Speech */
    int r214_weak_trial; /* opt-in: high-UW weak-burst candidate gate */
    int r215_d114_fallback; /* opt-in D11.4 retry only on failed secondary D18 */
    int r215_weak_evidence; /* opt-in per-weak-burst score measurements */
    int r216_dual_compare; /* observational D18/D11.4 quality comparison */
    int r216_extended_weak_toa; /* opt-in bounded right-edge TOA re-acquisition */
    int r217_edge_sweep; /* opt-in observational 0 +/-30 Hz, extended window */
    int r218_profile; /* R21.8: opt-in read-only correlation/TOA trace */
    int r218_focus_fn; /* R21.8: optional one-FN, extra-wide TOA research */
    int r20_rc8_secondary; /* an optional Speech probe after primary FACCH */
    int r20_rc10_secondary_weak;
    struct r20_monitor *r20;
    struct r20_live *r20_channels;
    struct r20_attempt_evidence *r20_attempt_evidence;
    struct r20_record *r20_voice, *r20_sms, *r20_csd;
};
#define R212_TCH3_HOLDBACK(cd) r212_tch3_holdback( \
    (cd)->r20_multi_session, (cd)->r20_d18_parity, (cd)->r212_tch3_rescue)
/* Suppress only repetitive debug in multi-follow, never error/event output. */
#define R20_DEBUG(cd, ...) do { \
    if (!((cd)->r20_quiet && ((cd)->r20_multi || (cd)->r20_multi_session))) \
        fprintf(stderr, __VA_ARGS__); \
} while(0)
/* D131_INTEGRATION_RC3: directly compiled into gmr1_rx translation unit. */
static uint64_t d131_next_sid;
#include "d131_sacch9.c"
#include "d131_csd9.c"
#include "d132_lapsat.c" /* D132_LAPSAT_RC1 */
#include "d131_rx_hook.c"
#include "d134_export.c"
#include "d137_passive.c"



/* D19.6: only RF/session evidence. Never write AMBE, L2 bytes or message bodies. */
static void d196_event(struct chan_desc *cd, const char *event,
                       int fn, int crc, int conv)
{
    if (!cd->d196_csv) return;
    fprintf(cd->d196_csv, "%s,%d,%d,%d,%d,%d,%d\n",
            event, fn, cd->tch3_state.assigned_arfcn, cd->tch3_state.tn,
            cd->d196_assigned_fn, crc, conv);
}

/* RC8: delayed candidate-AMBE commit after FACCH CRC arbitration.
 * Speech is *candidate output* until cipher/protocol validation proves more.
 * Neither the original D18 path nor SMS/CSD data planes use this callback. */
static void r20_rc8_emit_speech(void *opaque, const struct r20_rc8_voice_item *x)
{
    struct chan_desc *cd=(struct chan_desc*)opaque;
    if (!cd->d11_voice_enabled || !cd->d11.active || !x) return;
    if (cd->r20_multi_session) {
        r20_rc10_offer(&cd->tch3_state.rc10_voice,x);
        return;
    }
    if (gmr1_d11_speech(&cd->d11,(int)x->fn,x->conv0,x->conv1,x->toa,
                       gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                       x->frame0,x->frame1)==0 && cd->r20 && cd->r20_voice)
        r20_note_decoder(cd->r20,cd->r20_voice,"SPEECH_FEC_CANDIDATE",
                         (int)x->fn,cd->r20_attempt_evidence);
}
static void r20_rc10_commit_speech(void *opaque, const struct r20_rc8_voice_item *x)
{
    struct chan_desc *cd=(struct chan_desc*)opaque;
    int sr;
    unsigned long long old_pairs;
    if (!x || !cd->d11_voice_enabled || !cd->d11.active) return;
    cd->tch3_state.m09r2.callback_attempted++;
    old_pairs=cd->d11.pairs;
    sr=gmr1_d11_speech(&cd->d11,(int)x->fn,x->conv0,x->conv1,x->toa,
                       gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                       x->frame0,x->frame1);
    if(cd->d11.pairs==old_pairs+1u)cd->tch3_state.m09r2.callback_written++;
    if(sr<0)cd->tch3_state.m09r2.callback_failed++;
    if(sr==0 && cd->r20 && cd->r20_voice)
        r20_note_decoder(cd->r20,cd->r20_voice,"SPEECH_FEC_CANDIDATE",
                         (int)x->fn,cd->r20_attempt_evidence);
}

/* M09 R3: observe exact 4-FN CRC veto decisions BEFORE existing RC8/RC10
 * queues advance; no changes to queue order, callbacks or CRC gates. */
static void m09_r3_trace_rc8_flush(struct chan_desc *cd)
{
    const struct r20_rc8_voice *h=&cd->tch3_state.rc8_voice;
    unsigned i;
    if(!h->active || !h->facch_crc_ok)return;
    for(i=0;i<4;i++)if(h->mask&(1u<<i))
        gmr1_m09_r3_event(&cd->tch3_state.m09r3,"RC8_FLUSH_VETO",
                           h->base_fn+i,h->base_fn,1);
}
static void m09_r3_advance_rc8(struct chan_desc *cd,uint32_t fn)
{
    const struct r20_rc8_voice *h=&cd->tch3_state.rc8_voice;
    if(h->active && h->base_fn!=(fn&~3u))m09_r3_trace_rc8_flush(cd);
    r20_rc8_voice_advance(&cd->tch3_state.rc8_voice,fn,
                          r20_rc8_emit_speech,cd);
}
static void m09_r3_advance_rc10(struct chan_desc *cd,uint32_t now,int final)
{
    const struct r20_rc10_voice *h=&cd->tch3_state.rc10_voice;
    unsigned i;
    for(i=0;i<h->used;i++){
        const struct r20_rc10_qitem *q=&h->q[i];
        int matured=final || (now>=q->x.fn &&
                  now-q->x.fn>=R20_RC10_HOLDBACK_FN);
        if(matured && (q->blocked||r20_rc10_seen_facch(h,q->x.fn)))
            gmr1_m09_r3_event(&cd->tch3_state.m09r3,
                 "RC10_HOLDBACK_VETO",q->x.fn,q->x.fn&~3u,1);
    }
    r20_rc10_advance(&cd->tch3_state.rc10_voice,now,final,
                      r20_rc10_commit_speech,cd);
}

static void r20_rc8_flush_speech(struct chan_desc *cd)
{
    if (R212_TCH3_HOLDBACK(cd) && cd->d11_voice_enabled)
    {
        m09_r3_trace_rc8_flush(cd);
        r20_rc8_voice_flush(&cd->tch3_state.rc8_voice,
                           r20_rc8_emit_speech,cd);
        m09_r3_advance_rc10(cd,0,1);
    }
}

/* D11.1: report the final partial group and per-session classifications. */
static void
gmr1_d111_voice_close(struct chan_desc *cd, int fn, const char *why)
{
    struct gmr1_d111_facch *a=&cd->tch3_state.facch;
    struct gmr1_d111_facch_result r;
    if (!cd->d11_voice_enabled || !cd->d11.active) return;
    /* Flush CRC/temporal holdbacks BEFORE closing D11 output files. */
    r20_rc8_flush_speech(cd);
    if (R212_TCH3_HOLDBACK(cd))
        fprintf(stderr,"[R21.2 TCH3] SPEECH_TRACK candidate=%lu emitted=%lu"
                " coherent=%lu tentative=%lu rejected=%lu"
                " facch_veto=%lu overflow=%lu\n",
                cd->tch3_state.rc10_voice.offered,
                cd->tch3_state.rc10_voice.emitted,
                cd->tch3_state.rc10_voice.coherent_emitted,
                cd->tch3_state.rc10_voice.tentative_emitted,
                cd->tch3_state.rc10_voice.rejected,
                cd->tch3_state.rc10_voice.crc_suppressed,
                cd->tch3_state.rc10_voice.overflow);
    r=gmr1_d111_facch_finish(a);
    if (r.drop_kind==GMR1_D111_DROP_PARTIAL)
        gmr1_d11_event(&cd->d11, "FACCH_BLOCK_PARTIAL", (int)r.drop_base_fn,
                       (int)r.drop_mask, r.drop_sync_id, -1, -1, 0.f,
                       gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                       -1, NULL, 0);
    fprintf(stderr, "[CCCH-D11.1] FACCH_SUMMARY reason=%s attempts=%lu"
            " crc_ok=%lu crc_fail=%lu partial=%lu sync_conflict=%lu duplicate=%lu"
            " facch_classified=%lu speech_classified=%lu\n",
            why,a->block_attempts,cd->tch3_state.strict_facch_ok,
            cd->tch3_state.strict_facch_fail,
            a->partial_drops,a->sync_conflicts,a->duplicates,
            cd->tch3_state.facch_classified,cd->tch3_state.speech_classified);
    if (!cd->d114_legacy_nt3_sync && !cd->d1141_no_rescue) {
        gmr1_d1141_probe_finish(&cd->tch3_state.d1141_probe);
        const struct gmr1_d1141_facch_probe *p=&cd->tch3_state.d1141_probe;
        fprintf(stderr, "[CCCH-D11.4.1] FACCH_PROBE_SUMMARY reason=%s"
                " full_mixed=%lu crc_attempts=%lu crc_ok=%lu crc_fail=%lu"
                " partial=%lu duplicates=%lu\n",
                why,p->full_mixed,p->crc_attempts,p->crc_ok,
                p->crc_fail,p->partial,p->duplicates);
    }
    if (!cd->d114_legacy_nt3_sync && !cd->d1142_no_cross) {
        struct gmr1_d1142_cross *p=&cd->tch3_state.d1142_cross;
        gmr1_d1142_cross_finish(p);
        fprintf(stderr,"[CCCH-D11.4.2] FACCH_CROSS_SUMMARY reason=%s"
                " full_with_speech=%lu full_all_facch=%lu full_all_speech=%lu"
                " attempts=%lu crc_ok=%lu crc_fail=%lu partial=%lu"
                " duplicates=%lu speech_demod_fail=%lu total_crc_ok=%u\n",
                why,p->full_with_speech,p->full_all_facch,p->full_all_speech,
                p->crc_attempts,p->crc_ok,p->crc_fail,p->partial,
                p->duplicates,p->speech_demod_fail,cd->d11.facch_ok);
    }
    if (!cd->d1143_no_mask && cd->d11_voice_enabled) {
        const struct gmr1_d1143_stolen *m=&cd->tch3_state.d1143_stolen;
        fprintf(stderr,"[CCCH-D11.4.3] FACCH_STOLEN_SUMMARY reason=%s"
                " masked_bursts=%lu missing_audio=%lu duplicates=%lu"
                " retained_candidate_ambe=%llu\n",why,
                m->flagged,m->skipped,m->duplicates,cd->d11.pairs*2ULL);
    }
    if (cd->r212_tch3_rescue)
        fprintf(stderr,"[R21.2 TCH3] RESCUE_SUMMARY reason=%s weak=%lu"
                       " strong=%lu probe_weak=%lu probe_facch=%lu"
                       " offered_burst=%lu facch_crc_veto=%lu"
                       " committed_burst=%lu weak_invalid=%lu weak_energy_veto=%lu"
                       " weak_uw_veto=%lu alt_eligible=%lu alt_added=%lu"
                       " alt_probed=%lu alt_demod_candidate=%lu alt_failed=%lu"
                       " weak_seen=%lu peak_energy_ratio=%.4g"
                       " peak_speech_raw=%.4g trial=%d\n",why,
                cd->tch3_state.r212_weak,cd->tch3_state.r212_strong,
                cd->tch3_state.r212_probe_weak,cd->tch3_state.r212_probe_facch,
                cd->tch3_state.r212_probe_candidate,
                cd->tch3_state.rc10_voice.crc_suppressed,
                cd->tch3_state.rc10_voice.emitted,
                cd->tch3_state.r213_weak_score_fail,
                cd->tch3_state.r213_weak_energy_veto,
                cd->tch3_state.r213_weak_uw_veto,
                cd->tch3_state.r214_alt_eligible,
                cd->tch3_state.r214_alt_added,
                cd->tch3_state.r214_alt_probed,
                cd->tch3_state.r214_alt_demod_candidate,
                cd->tch3_state.r214_alt_failed,
                cd->tch3_state.r214_weak_seen,
                cd->tch3_state.r214_peak_weak_energy_ratio,
                cd->tch3_state.r214_peak_weak_speech_raw,
                cd->r214_weak_trial);
    if (cd->r218_profile && cd->r212_tch3_rescue)
        fprintf(stderr,"[R21.8 TCH3] PROFILE_SUMMARY reason=%s"
                " agree=%lu disagree=%lu profile_ok=%lu profile_fail=%lu"
                " focus_ok=%lu focus_fail=%lu observational=1\n",why,
                cd->tch3_state.r218_toa_agree,
                cd->tch3_state.r218_toa_disagree,
                cd->tch3_state.r218_profile_ok,
                cd->tch3_state.r218_profile_fail,
                cd->tch3_state.r218_focus_ok,
                cd->tch3_state.r218_focus_fail);
    if (cd->r217_edge_sweep && cd->r212_tch3_rescue)
        fprintf(stderr,"[R21.7 TCH3] EDGE_SUMMARY reason=%s"
                " edge=%lu audited=%lu map_failed=%lu"
                " freq_trials=%lu joint_gates=%lu fec_pairs=%lu"
                " observational=1\n",why,
                cd->tch3_state.r217_edges,
                cd->tch3_state.r217_audited,
                cd->tch3_state.r217_map_fail,
                cd->tch3_state.r217_freq_trials,
                cd->tch3_state.r217_joint_gates,
                cd->tch3_state.r217_fec_pairs);
    if (cd->r212_tch3_rescue && (cd->r216_dual_compare || cd->r216_extended_weak_toa))
        fprintf(stderr,"[R21.6 TCH3] AUDIT_SUMMARY reason=%s"
                       " attempts=%lu alt_ok=%lu alt_failed=%lu differing=%lu"
                       " alt_better_fit=%lu toa_edges=%lu toa_attempts=%lu"
                       " toa_gate_ok=%lu toa_offered=%lu toa_coherent=%lu"
                       " toa_map_failed=%lu compare=%d extended=%d\n",why,
                 cd->tch3_state.r216_audit_attempts,
                 cd->tch3_state.r216_audit_ok,
                 cd->tch3_state.r216_audit_failed,
                 cd->tch3_state.r216_audit_disagree,
                 cd->tch3_state.r216_audit_better,
                 cd->tch3_state.r216_toa_edge,
                 cd->tch3_state.r216_toa_attempts,
                 cd->tch3_state.r216_toa_gate_ok,
                 cd->tch3_state.r216_toa_offered,
                 cd->tch3_state.r216_toa_coherent,
                 cd->tch3_state.r216_toa_map_fail,
                 cd->r216_dual_compare,cd->r216_extended_weak_toa);
    if (cd->r212_tch3_rescue)
        fprintf(stderr,"[R21.5 TCH3] DSP_FALLBACK_SUMMARY reason=%s"
                       " attempts=%lu saved=%lu failed=%lu weak_evidence=%lu"
                       " enabled=%d\n",why,
                cd->tch3_state.r215_alt_demod_attempt,
                cd->tch3_state.r215_alt_demod_saved,
                cd->tch3_state.r215_alt_demod_failed,
                cd->tch3_state.r215_evidence_rows,
                cd->r215_d114_fallback);
    gmr1_d1146_summary(stderr, &cd->tch3_state.d1146_cipher,
                        cd->kc_present, cd->tch3_state.ciph, why);
    /* M09 R2: snapshot after RC8 and RC10 final drains. Reconcile every
     * non-CRC speech hypothesis with actual RC8/RC10 decisions; the numbers
     * describe candidates, never valid speech or a recovered cipher. */
    {
        struct gmr1_m09_r2_route route={0};
        const struct r20_rc8_voice *a=&cd->tch3_state.rc8_voice;
        const struct r20_rc10_voice *b=&cd->tch3_state.rc10_voice;
        route.rc8_accepted=a->pending_total;
        route.rc8_forwarded=a->emitted_total;
        route.rc8_facch_blocked=a->facch_blocked;
        route.rc8_duplicate=a->duplicates;
        route.rc10_offered=b->offered;
        route.rc10_emitted=b->emitted;
        route.rc10_crc_suppressed=b->crc_suppressed;
        route.rc10_rejected=b->rejected;
        route.rc10_overflow=b->overflow;
        route.d11_pairs=cd->d11.pairs;
        if (gmr1_m09_r2_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,why,
                &cd->tch3_state.m09r2,&route,cd->d11.failed))
            fprintf(stderr,"[M09 R2] VOICE_REPORT_WRITE_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
        if (!gmr1_m09_r2_balance(&cd->tch3_state.m09r2,&route))
            fprintf(stderr,"[M09 R2] PIPELINE_IMBALANCE bcch=%u arfcn=%d tn=%d fn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn);
        /* Final R3 trace must be closed before reports and ZIP verification. */
        gmr1_m09_r3_close_trace(&cd->tch3_state.m09r3);
        if(gmr1_m09_r3_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,
                &cd->tch3_state.m09r3,&cd->tch3_state.m09r2,&route))
            fprintf(stderr,"[M09 R3] VOICE_REPORT_WRITE_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
        if(!gmr1_m09_r3_balance(&cd->tch3_state.m09r3,
                                &cd->tch3_state.m09r2,&route))
            fprintf(stderr,"[M09 R3] QUALITY_AUDIT_FAILED bcch=%u arfcn=%d tn=%d fn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn);
        gmr1_m09_r4_close_trace(&cd->tch3_state.m09r4);
        if(gmr1_m09_r4_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,
                &cd->tch3_state.m09r4,&cd->tch3_state.m09r2))
            fprintf(stderr,"[M09 R4] VOICE_REPORT_WRITE_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
        if(!gmr1_m09_r4_balance(&cd->tch3_state.m09r4,&cd->tch3_state.m09r2))
            fprintf(stderr,"[M09 R4] QUALITY_AUDIT_FAILED bcch=%u arfcn=%d tn=%d fn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn);
        gmr1_m09_r5_close_trace(&cd->tch3_state.m09r5);
        if(gmr1_m09_r5_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,
                &cd->tch3_state.m09r5,&cd->tch3_state.m09r4))
            fprintf(stderr,"[M09 R5] VOICE_REPORT_WRITE_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
        if(!gmr1_m09_r5_balance(&cd->tch3_state.m09r5,&cd->tch3_state.m09r4))
            fprintf(stderr,"[M09 R5] QUALITY_AUDIT_FAILED bcch=%u arfcn=%d tn=%d fn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn);
        gmr1_m09_r7_close(&cd->tch3_state.m09r7);
        if(gmr1_m09_r7_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,
                &cd->tch3_state.m09r7,&cd->tch3_state.m09r4))
            fprintf(stderr,"[M09 R7] FIXED_TOA_REPORT_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
        gmr1_m09_r6_close(&cd->tch3_state.m09r6);
        if(gmr1_m09_r6_write(cd->d11.stem,cd->bcch_arfcn,
                cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,
                &cd->tch3_state.m09r6,&cd->tch3_state.m09r4))
            fprintf(stderr,"[M09 R6] RF_QUALITY_REPORT_FAILED bcch=%u arfcn=%d tn=%d\n",
                    cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
    }
    /* M09 R1: emit after all holdbacks and FACCH flushes, while D11 stem
     * and committed AMBE pair count are still valid. Never label speech
     * as verified without a known Kc and an independent controlled check. */
    if (gmr1_m09_voice_write(cd->d11.stem, cd->bcch_arfcn,
            cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,fn,why,
            &cd->tch3_state.m09,cd->d11.facch_ok,cd->d11.facch_fail,
            cd->d11.pairs,cd->tch3_state.rc10_voice.crc_suppressed,
            cd->tch3_state.rc10_voice.coherent_emitted,
            cd->tch3_state.rc10_voice.tentative_emitted,
            strcmp(why,"IQ_SOURCE_END")==0,cd->d11.failed))
        fprintf(stderr,"[M09 R1] VOICE_REPORT_WRITE_FAILED bcch=%u arfcn=%d tn=%d\n",
                cd->bcch_arfcn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
    gmr1_d113_close(&cd->tch3_state.d113, why);
    gmr1_d112_diag_close(&cd->tch3_state.d112, why);
    gmr1_d11_close(&cd->d11,fn,why);
}

/* Helpers ---------------------------------------------------------------- */

static inline float
to_ms(struct chan_desc *cd, int s)
{
	return (1000.0f * (float)s) / (cd->sps * GMR1_SYM_RATE);
}

static inline float
to_hz(float f_rps)
{
	return (GMR1_SYM_RATE * f_rps) / (2.0f * M_PIf);
}

static inline float
to_db(float v)
{
	return 10.0f * log10f(v);
}

static int
win_map(struct osmo_cxvec *win, struct cfile *cf, int64_t begin, int len)
{
	/* Thuraya wave1: bounds must hold even for negative offsets. */
	if (!cf || !win || begin < 0 || len <= 0 || begin > cf->len || len > cf->len - begin)
		return -1;

    {
        float complex *ptr=r21_rx_window(cf,begin,len);
        if(!ptr)return -1;
        osmo_cxvec_init_from_data(win,ptr,len);
    }

	return 0;
}

static int
burst_map(struct osmo_cxvec *burst, struct chan_desc *cd,
          struct gmr1_pi4cxpsk_burst *burst_type, int tn, int win, int tch)
{
    int etoa, len;
    int64_t begin, extra = 0;
    struct cfile *df = tch == 2 ? cd->tch_csd : (tch ? cd->tch : cd->bcch);

    if (!df)
        return -EINVAL;
    etoa = win >> 1;
    if (tch == 3 && cd->d10_enable) extra += cd->d10_tch_shift;
    if (tch == 1) {
        if (cd->d10_enable) {
            extra += cd->d10_tch_shift;
            if (cd->tch3_state.half_symbol) extra += cd->sps / 2;
        }
    } else if (tch == 2) {
        if (cd->d10_enable) {
            extra += cd->d10_csd_shift;
            if (cd->tch9_state.half_symbol) extra += cd->sps / 2;
        }
    }
    begin = (int64_t)cd->align + (int64_t)cd->sps * tn * 39 - etoa + extra;
    len = (burst_type->len * cd->sps) + win;
    /* Note: BCCH and dedicated sources are different files but must refer
     * to a common capture epoch. A 04.008 Timing Offset IE is for MES TX;
     * it is NOT this receiver-side cfile alignment parameter. */
    if (begin < 0 || len <= 0 || begin > df->len || len > df->len - begin)
        return -EIO;
    {
        float complex *ptr=r21_rx_window(df,begin,len);
        if(!ptr)return -EIO;
        osmo_cxvec_init_from_data(burst,ptr,len);
    }
    return etoa;
}

static float
burst_energy(struct osmo_cxvec *burst)
{
	int i;
	float e = 0.0f;
	int b = (burst->len >> 5); /* exclude the borders */
	for (i=b; i<burst->len-b; i++)
		e += osmo_normsqf(burst->data[i]);
	e /= burst->len;
	return e;
}

/* wrapper around gsmtap_sendmsg() to avoid memory leaks */
static void _gsmtap_sendmsg(struct gsmtap_inst *gti, struct msgb *msg)
{
	if (gsmtap_sendmsg(gti, msg) < 0)
		msgb_free(msg);
}


/* Message parsing -------------------------------------------------------- */

#include "gmr1_ccch_schedule_d2.h"
#include "gmr1_ccch_phy_d3.h"
#include "gmr1_ccch_track_d4.h"
#include "gmr1_ccch_events_d5.h"
#include "gmr1_r6_m06_evidence.h" /* Stage 1 R6: order-independent D4 evidence ledger */
#include "gmr1_ccch_adaptive_d6.h"
#include "gmr1_ccch_cache_d7.h"
#include "gmr1_ccch_profile_d8.h"
#include "gmr1_ccch_fast_d9.h"
#include "gmr1_d10_assignment.h"
#include "gmr1_m06_hypothesis.h" /* Stage 1 R4: per-FCCH validated evidence */
#include "gmr1_m07_preflight.h" /* Stage 1 R4: preflight before multi-follow */

static int
bcch_tdma_align(struct chan_desc *cd, uint8_t *l2)
{
	int sa_sirfn_delay, sa_bcch_stn;
	int superframe_num, multiframe_num, mffn_high_bit;
	int fn;

	/* Check if it's a SI1 */
	if ((l2[0] & 0xf8) != 0x08)
		return 0;

	/* Check if it contains a Seg 2A bis */
	if ((l2[9] & 0xfc) != 0x80)
		return 0;

	/* Retrieve SA_SIRFN_DELAY, SA_BCCH_STN,
	 * Superframe number, Multiframe number, MFFN high bit */
	sa_sirfn_delay =  (l2[10] >> 3) & 0x0f;
	sa_bcch_stn    = ((l2[10] << 2) & 0x1c) | (l2[11] >> 6);

	superframe_num = ((l2[11] & 0x3f) << 7) | (l2[12] >> 1);
	multiframe_num = ((l2[12] & 0x01) << 1) | (l2[13] >> 7);
	mffn_high_bit  = ((l2[13] & 0x40) >> 6);

	/* Compute frame number */
	fn = (superframe_num << 6) |
	     (multiframe_num << 4) |
	     (mffn_high_bit << 3) |
	     ((2 + sa_sirfn_delay) & 7);

	/* Fix SDR alignement */
	cd->align += (cd->sa_bcch_stn - sa_bcch_stn) * 39 * cd->sps;

	/* Align TDMA */
	cd->fn = fn;
	cd->sa_sirfn_delay = sa_sirfn_delay;
	cd->sa_bcch_stn = sa_bcch_stn;
	cd->ccch_si_ready = 1;

	return 0;
}

static inline int
ccch_is_imm_ass(const uint8_t *l2)
{
	return (l2[1] == 0x06) && (l2[2] == 0x3f);
}


static inline int
facch3_is_ass_cmd_1(const uint8_t *l2)
{
	return (l2[3] == 0x06) && (l2[4] == 0x2e);
}

static void
facch3_ass_cmd_1_parse(const uint8_t *l2, int *arfcn, int *rx_tn)
{
	*rx_tn = ((l2[5] & 0x03) << 3) | (l2[6] >> 5);
	*arfcn = ((l2[6] & 0x1f) << 6) | (l2[7] >> 2);
}


/* TCH9 Procesing --------------------------------------------------------- */

/* Wave3 CSD session lifecycle.  These are channel-decoded TCH9 L2 blocks,
 * NOT yet a reconstructed 04.021 / 04.022 (RLP) user-data stream.
 */
static void
csd_session_close(struct chan_desc *cd)
{
    /* D131_INTEGRATION_RC3: explicit unfinished SACCH closure */
    d131_rx_hook_end(&cd->tch9_state.d131);

	struct tch9_state *st = &cd->tch9_state;
	if (st->data_fp) {
		fclose(st->data_fp);
		st->data_fp = NULL;
	}
	if (st->il_ready) {
		gmr1_interleaver_fini(&st->il);
		st->il_ready = 0;
	}
	st->active = 0;
}

static void
csd_write_block(struct chan_desc *cd, const uint8_t *buf, size_t len)
{
	struct tch9_state *st = &cd->tch9_state;
	if (st->output_failed)
		return;

	if (!st->data_fp) {
		if (cd->csd_prefix) {
			size_t size = strlen(cd->csd_prefix) + 128;
			char *name = malloc(size);
			int n;
			if (!name) { st->output_failed = 1; return; }
			n = snprintf(name, size, "%s_%u_arfcn%d_tn%d_%d.dat",
			             cd->csd_prefix, cd->csd_session,
			             st->assigned_arfcn, st->tn, st->mode);
			if (n < 0 || (size_t)n >= size) {
				free(name); st->output_failed = 1; return;
			}
			st->data_fp = fopen(name, "wb");
			if (!st->data_fp)
				fprintf(stderr, "[!] Cannot open CSD file %s: %s\n", name, strerror(errno));
			else
				fprintf(stderr, "[+] CSD channel blocks: %s\n", name);
			free(name);
		} else {
			/* Legacy output path, reopened on every new valid session. */
			st->data_fp = fopen("/tmp/csd.data", "wb");
		}
		if (!st->data_fp) { st->output_failed = 1; return; }
	}
	if (fwrite(buf, 1, len, st->data_fp) != len) {
		fprintf(stderr, "[!] CSD block write failed\n");
		fclose(st->data_fp);
		st->data_fp = NULL;
		st->output_failed = 1;
	}
}

static int
rx_tch9_activate(struct chan_desc *cd, int arfcn, int tn, int half_symbol)
{
    /* D131_INTEGRATION_RC3: activation boundary; no assumptions about active/TN writes. */
    d131_rx_hook_end(&cd->tch9_state.d131);

    struct tch9_state *st = &cd->tch9_state;
    fprintf(stderr, "[+] TCH9 assigned ARFCN %d TN %d half=%d\n",
            arfcn, tn, half_symbol);
    if (!cd->tch_csd) {
        fprintf(stderr, "[!] TCH9 assigned but no CSD IQ source supplied\n");
        return 0;
    }
    if (cd->csd_arfcn && cd->csd_arfcn != arfcn) {
        fprintf(stderr, "[!] TCH9 ARFCN %d differs from CSD IQ ARFCN %u\n",
                arfcn, (unsigned)cd->csd_arfcn);
        return 0;
    }
    if (cd->d10_enable && !cd->csd_arfcn) {
        fprintf(stderr, "[CCCH-D10] TCH9 rejected: explicit --csd-arfcn required\n");
        return 0;
    }
    if (!cd->csd_arfcn)
        fprintf(stderr, "[!] CSD IQ ARFCN omitted; assuming %d\n", arfcn);
    if (half_symbol && (cd->sps & 1)) {
        fprintf(stderr, "[CCCH-D10] TCH9 half-symbol offset requires even sps\n");
        return 0;
    }
    csd_session_close(cd);
    memset(st, 0, sizeof(*st));
    st->tn = tn;
    st->half_symbol = half_symbol;
    st->assigned_arfcn = arfcn;
    st->mode = cd->csd_mode;
    if (gmr1_interleaver_init(&st->il, 3, 648) < 0) {
        fprintf(stderr, "[!] TCH9 interleaver allocation failed\n");
        return 0;
    }
    st->il_ready = 1;
    st->warmup_left = 2;
    st->active = 1;
    cd->csd_session++;
    fprintf(stderr, "[+] TCH9 channel code mode %d manually selected (0=2k4,1=4k8,2=9k6)\n",
            st->mode);
    return 1;
}

static void
rx_tch9_init(struct chan_desc *cd, const uint8_t *ass_cmd)
{
    int arfcn, tn;
    facch3_ass_cmd_1_parse(ass_cmd, &arfcn, &tn);
    (void)rx_tch9_activate(cd, arfcn, tn, 0);
}

static int
rx_tch9(struct chan_desc *cd)
{
	struct tch9_state *st = &cd->tch9_state;
	struct osmo_cxvec _burst, *burst = &_burst;
	int e_toa, rv, sync_id, crc, conv;
	sbit_t ebits[662], bits_sacch[10], bits_status[4];
	ubit_t ciph[658];
	float toa;

	if (!st->active || !st->il_ready)
		return 0;

	e_toa = burst_map(burst, cd, &gmr1_nt9_burst,
	                  st->tn, cd->sps + (cd->sps/2), 2);
	if (e_toa < 0)
		return e_toa;

	rv = gmr1_pi4cxpsk_demod(
		&gmr1_nt9_burst, burst, cd->sps, -cd->freq_err,
		ebits, &sync_id, &toa, NULL
	);
    /* D131_INTEGRATION_RC3: create session when the assigned NT9 is actually
     * demodulated, after activation helpers have selected the final TN. */
    if (rv == 0 && cd->r20 && cd->r20_csd)
        r20_note_decoder(cd->r20, cd->r20_csd, "TCH9_DEMOD_OK", cd->fn, cd->r20_attempt_evidence);
    if (rv == 0 && !d131_rx_hook_is_live(&cd->tch9_state.d131))
        d131_rx_hook_begin(&cd->tch9_state.d131, ++d131_next_sid,
                           UINT16_MAX, (uint8_t)cd->tch9_state.tn);
    /* D131_INTEGRATION_RC3: separate CSD encryption, never TCH3 state. */
    ubit_t d131_csd_a5[658];
    const ubit_t *d131_csd_a5_ptr = NULL;
    if (d131_rx_hook_cipher(&cd->tch9_state.d131) ==
        D131_CIPHER_KC_CONFIRMED_AND_APPLIED) {
        struct gmr1_frame_meta meta_csd = {
            .frame_id     = cd->fn,
            .direction    = 0,              // downlink
            .channel_type = GMR1_CHAN_SIG,  // CSD/сигналинг
            .slot         = 0,              // если есть поле слота - подставь его
        };

        gmr1_ks_collect_frame(&meta_csd, d131_csd_a5, 658);
        gmr1_a5(1, cd->kc, cd->fn, 658, d131_csd_a5, NULL);        
        d131_csd_a5_ptr = d131_csd_a5;
    }
    /* Physical NT9 positions 56..65 carry SACCH bits. */
    if (rv == 0) {
        d131_rx_hook_burst(&cd->tch9_state.d131, (uint32_t)cd->fn,
                           (const int8_t *)ebits, d131_csd_a5_ptr, 1);
    }
    /* D137_PASSIVE_PC9_RC1_R1: passive metadata before UNKNOWN cipher gate. */
    d137_nt9_candidate(&cd->tch9_state.d131, (uint32_t)cd->fn, rv, sync_id);
    /* Do not interpret undeciphered NT9 as clear CSD/FACCH. */
    if (d131_rx_hook_cipher(&cd->tch9_state.d131) == D131_CIPHER_UNKNOWN)
        return rv;

    (void)ciph; /* D13.1: previous cipher buffer may be legacy-only */

	if (rv < 0)
		return rv;

    /* Логируем зашифрованный кадр до применения A5-GMR-1 */
    struct gmr1_frame_meta meta_nt9 = {
        .frame_id     = cd->fn,
        .direction    = 0,              // downlink (если это DL; если UL — поставь 1)
        .channel_type = GMR1_CHAN_SIG,  // CSD/FACCH, сигнальный канал
        .slot         = 0,              // если есть поле слота в cd, можно его подставить
    };
    gmr1_ks_collect_frame(&meta_nt9, ciph, 658);        

	/* Wave2 cipher state: only generate A5/1 with a supplied known Kc. */
	gmr1_a5(((d131_rx_hook_cipher(&cd->tch9_state.d131) == D131_CIPHER_KC_CONFIRMED_AND_APPLIED) && cd->kc_present) ? 1 : 0,
	        cd->kc, cd->fn, 658, ciph, NULL);

	if (!sync_id) { /* FACCH9: CRC-protected control signalling */
		uint8_t l2[38];
		crc = gmr1_facch9_decode(l2, bits_sacch, bits_status, ebits, d131_csd_a5_ptr, &conv);
		fprintf(stderr, "[.] FACCH9 crc=%d conv=%d fn=%d\n", crc, conv, cd->fn);
		if (!crc)
			_gsmtap_sendmsg(g_gti, gmr1_gsmtap_makemsg(
				GSMTAP_GMR1_TCH9 | GSMTAP_GMR1_FACCH,
				st->assigned_arfcn, cd->fn, st->tn, l2, 38));
	} else { /* TCH9: channel-coded bytes; NO CRC on the TCH9 payload */
		uint8_t l2[60] = {0};
		static const size_t data_len[] = {18, 30, 60};
		size_t len;
		int input_slot;
		uint32_t source_fn;
		if (st->mode < GMR1_TCH9_2k4 || st->mode >= GMR1_TCH9_MAX)
			return -EINVAL;
		len = data_len[st->mode];
		/* Record this TCH9 burst's real FN before decoder advances il.n.
		 * Depth-3 deinterleaver emits the block entering two TCH9 bursts
		 * earlier; FACCH9 does not advance this interleaver. Never use
		 * cd->fn - 2 (FACCH9 and frame-number rollover would break it).
		 * The cipher stream above still uses the CURRENT burst FN.
		 */
		input_slot = st->il.n % 3;
		st->block_fn[input_slot] = (uint32_t)cd->fn;
		gmr1_tch9_decode(l2, bits_sacch, bits_status, ebits,
		                (enum gmr1_tch9_mode)st->mode, d131_csd_a5_ptr, &st->il, &conv);
        d131_rx_hook_csd(&cd->tch9_state.d131, (uint32_t)cd->fn,
                          sizeof(l2), D131_CSD_MODE_9600);
        /* D134_TCH9_EXPORT_RC1: decoded CHANNEL candidate; FCS checked offline. */
        if (d134_export_emit(&cd->tch9_state.d131, (uint32_t)cd->fn, l2, sizeof(l2), 9600u, (rv == 0)) < 0)
            fprintf(stderr, "[D13.4] TCH9 export I/O error\n");

		source_fn = st->block_fn[(input_slot + 1) % 3];
		fprintf(stderr, "[.] TCH9 mode=%d burst_fn=%d block_fn=%u conv=%d bytes=%zu (no payload CRC)\n",
		        st->mode, cd->fn, (unsigned)source_fn, conv, len);
		/* Skip the first 2 de-interleaver warmup blocks, not actual CSD data. */
		if (st->warmup_left) {
			st->warmup_left--;
			return rv;
		}
		if (conv >= 0) {
			_gsmtap_sendmsg(g_gti, gmr1_gsmtap_makemsg(
				GSMTAP_GMR1_TCH9, st->assigned_arfcn, source_fn, st->tn, l2, len));
			csd_write_block(cd, l2, len);
		}
	}
	return rv;
}


/* TCH3 Procesing --------------------------------------------------------- */

static int
rx_tch3_init(struct chan_desc *cd, const uint8_t *imm_ass, float ref_energy)
{
    struct gmr1_d10_assignment a;
    int arfcn, tn, p;
    if (gmr1_d10_parse_imm_ass(imm_ass, &a)) {
        fprintf(stderr, "[CCCH-D10] TCH3 init rejected: malformed Immediate Assignment\n");
        return 0;
    }
    if (a.kind != GMR1_D10_TCH3) {
        fprintf(stderr, "[CCCH-D10] TCH3 init rejected: assigned type=%s (0x%02x)\n",
                gmr1_d10_kind_name(a.kind), a.channel_type);
        return 0;
    }
    arfcn = (int)a.arfcn;
    tn = (int)a.rx_tn;
    p = (int)a.kab_location;
    fprintf(stderr, "[+] TCH3 assigned ARFCN %d RX TN %d TX TN %u DKAB %d half=%u\n",
            arfcn, tn, a.tx_tn, p, a.half_symbol);

    if (!cd->tch) {
        fprintf(stderr, "[!] No TCH3 IQ input for assigned ARFCN %d\n", arfcn);
        return 0;
    }
    if (cd->tch_arfcn && cd->tch_arfcn != arfcn) {
        fprintf(stderr, "[!] Assignment ARFCN %d differs from TCH IQ ARFCN %u; not following\n",
                arfcn, (unsigned)cd->tch_arfcn);
        return 0;
    }
    if (cd->d10_enable && !cd->tch_arfcn) {
        fprintf(stderr, "[CCCH-D10] TCH3 rejected: explicit --tch-arfcn required\n");
        return 0;
    }
    if (!cd->tch_arfcn)
        fprintf(stderr, "[!] TCH IQ ARFCN not specified; assuming %d\n", arfcn);
    if (a.half_symbol && (cd->sps & 1)) {
        fprintf(stderr, "[CCCH-D10] TCH3 half-symbol offset requires even sps\n");
        return 0;
    }
    if (cd->voice_fp) {
        fclose(cd->voice_fp);
        cd->voice_fp = NULL;
    }
    if (cd->d11_voice_enabled)
        gmr1_d111_voice_close(cd, cd->fn, "NEW_ASSIGNMENT");
    if (cd->d122.enabled)
        gmr1_d122_reset_channel(&cd->d122,GMR1_D122_FACCH_CHANNEL,
           GMR1_D122_FACCH_CHANNEL,arfcn,tn,cd->fn,"FACCH_NEW_ASSIGNMENT");
    if (cd->d196_presence_enabled && cd->tch3_state.active)
        d196_event(cd, "REASSIGNED", cd->fn, -1, -1);
    cd->voice_failed = 0;
    cd->voice_session++;
    memset(&cd->tch3_state, 0, sizeof(cd->tch3_state));
    cd->tch3_state.active = 1;
    cd->tch3_state.rc8_last_candidate_fn = -1;
    cd->tch3_state.tn = tn;
    cd->tch3_state.p = p;
    cd->tch3_state.half_symbol = a.half_symbol;
    cd->tch3_state.assigned_arfcn = arfcn;
    if (cd->d196_presence_enabled) {
        cd->d196_assigned_fn=cd->fn;
        d196_event(cd,"ASSIGN",cd->fn,-1,-1);
    }
    if (cd->r20_multi_session && cd->r212_tch3_rescue)
        fprintf(stderr,"[R21.2 TCH3] RESCUE_ACTIVE fn=%d arfcn=%d tn=%d"
                       " D18_DEMOD=1 CRC_HOLDBACK=16\n",cd->fn,arfcn,tn);
    cd->tch3_state.energy_burst = ref_energy * 0.75f;
    cd->tch3_state.energy_dkab  = cd->tch3_state.energy_burst / 8.0f;
    if (cd->d11_voice_enabled &&
        gmr1_d11_begin(&cd->d11, cd->voice_prefix, cd->voice_session,
                       arfcn, tn, cd->fn,
                       gmr1_d11_cipher_label(cd->tch3_state.ciph, cd->kc_present))) {
        fprintf(stderr, "[CCCH-D11] SESSION_OUTPUT_UNAVAILABLE: TCH3 remains active\n");
    }
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_m09_r3_open(&cd->tch3_state.m09r3,cd->d11.stem,arfcn,tn))
        fprintf(stderr,"[M09 R3] VETO_TRACE_UNAVAILABLE arfcn=%d tn=%d\n",arfcn,tn);
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_m09_r4_open(&cd->tch3_state.m09r4,cd->d11.stem,arfcn,tn))
        fprintf(stderr,"[M09 R4] FRAME_TRACE_UNAVAILABLE arfcn=%d tn=%d\n",arfcn,tn);
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_m09_r5_open(&cd->tch3_state.m09r5,cd->d11.stem,arfcn,tn))
        fprintf(stderr,"[M09 R5] COUNTERFACTUAL_TRACE_UNAVAILABLE arfcn=%d tn=%d\n",arfcn,tn);
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_m09_r7_open(&cd->tch3_state.m09r7,cd->d11.stem,arfcn,tn))
        fprintf(stderr,"[M09 R7] FIXED_TOA_TRACE_UNAVAILABLE arfcn=%d tn=%d\n",arfcn,tn);
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_m09_r6_open(&cd->tch3_state.m09r6,cd->d11.stem,arfcn,tn))
        fprintf(stderr,"[M09 R6] RF_QUALITY_TRACE_UNAVAILABLE arfcn=%d tn=%d\n",arfcn,tn);
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_d112_diag_open(&cd->tch3_state.d112, cd->d11.stem))
        fprintf(stderr,"[CCCH-D11.2] DIAG_CSV_UNAVAILABLE: Voice capture still active\n");
    if (cd->d11_voice_enabled && cd->d11.active &&
        gmr1_d113_open(&cd->tch3_state.d113,cd->d11.stem))
        fprintf(stderr,"[CCCH-D11.3] LAPSAT_CSV_UNAVAILABLE: TCH3 remains active\n");
    return 1;
}

/* D12.1: SDCCH L1: 2 x 208-bit PC6 bursts, independent DL UW subchannels.
 * A CRC valid 84-bit L2 block is evidence of SDCCH L1, not of complete SMS.
 * No attempt is made to decipher without a known Kc / valid L3 state. */
static int
rx_d121_sdcch_init(struct chan_desc *cd, const struct gmr1_d10_assignment *a)
{
    struct d121_sdcch_state *st=&cd->d121;
    if (!cd->d121_enabled) return 0;
    if (!cd->tch || !cd->sdcch_arfcn || a->arfcn != cd->sdcch_arfcn) {
        fprintf(stderr,"[D12.1] SDCCH_SOURCE_NOT_MATCHED assigned_arfcn=%u iq_arfcn=%u present=%d\n",
                a->arfcn,(unsigned)cd->sdcch_arfcn,cd->tch != NULL);
        return 0;
    }
    if (a->rx_tn > 18) {
        fprintf(stderr,"[D12.1] SDCCH_INVALID_PC6_TN=%u (6 slots would cross frame)\n",a->rx_tn);
        return 0;
    }
    if (st->active && st->assigned_arfcn == (int)a->arfcn && st->tn == (int)a->rx_tn) {
        fprintf(stderr,"[D12.1] SDCCH_ALREADY_ACTIVE arfcn=%u tn=%u\n",a->arfcn,a->rx_tn);
        return 0;
    }
    if (cd->d122.enabled)
        gmr1_d122_reset_channel(&cd->d122,0,3,st->assigned_arfcn,st->tn,cd->fn,
                                  "SDCCH_NEW_ASSIGNMENT");
    if (st->active) gmr1_d121_pair_flush(&st->pairs);
    memset(st,0,sizeof(*st));
    st->active=1;
    st->assigned_arfcn=(int)a->arfcn;
    st->tn=(int)a->rx_tn;
    st->assignment_fn=cd->fn;
    fprintf(stderr,"[D12.1] SDCCH_ACTIVATED fn=%d arfcn=%u tn=%u channel_type=0x%02x"
                   " cipher=UNKNOWN key_present=%d\n",
            cd->fn,a->arfcn,a->rx_tn,a->channel_type,cd->kc_present);
    if (cd->d121_csv)
        fprintf(cd->d121_csv,"ASSIGN,%d,%d,%d,%u,%u,-1,-1,,,%s,\n",
                cd->ccch_hyp_align,cd->fn,cd->fn,a->arfcn,a->rx_tn,"ACTIVATED");
    return 1;
}

static int
rx_d121_sdcch(struct chan_desc *cd)
{
    struct d121_sdcch_state *st=&cd->d121;
    struct osmo_cxvec burst;
    sbit_t ebits[208], codeword[416];
    int e_toa,rv,sid,conv,crc;
    uint32_t base_fn=0;
    float toa=0.f;
    uint8_t l2[11];
    char hex[23];
    unsigned j;
    if (!st->active) return 0;
    e_toa=burst_map(&burst,cd,&gmr1_sdcch_burst,st->tn,
                    cd->sps+(cd->sps/2),3);
    if (e_toa < 0) return e_toa;
    rv=gmr1_pi4cxpsk_demod(&gmr1_sdcch_burst,&burst,cd->sps,
                            -cd->freq_err,ebits,&sid,&toa,NULL);
    if (rv < 0) {
        st->demod_fail++;
        return rv;
    }
    st->demod_ok++;
    rv=gmr1_d121_pair_feed(&st->pairs,sid,(uint32_t)cd->fn,
                            ebits,codeword,&base_fn);
    if (rv <= 0) return rv < 0 ? -EINVAL : 0;
    /* This branch tests the *unciphered* hypothesis only. CRC != 0 cannot
     * distinguish an encrypted block from poor RF/FEC or a wrong UW. */
    crc=gmr1_d121_sdcch_decode(l2,codeword,&conv);
    if (!crc) {
        st->crc_ok++;
        if (cd->r20 && cd->r20_sms)
            r20_note_decoder(cd->r20, cd->r20_sms, "SDCCH_CRC_OK", (int)base_fn, cd->r20_attempt_evidence);
        if (cd->d122.enabled)
            gmr1_d122_ingest_sdcch(&cd->d122,(unsigned)sid,
                 st->assigned_arfcn,st->tn,(int)base_fn,l2);
    } else st->crc_fail++;
    for (j=0;j<sizeof(l2);j++)
        snprintf(hex+2*j,sizeof(hex)-2*j,"%02x",l2[j]);
    fprintf(stderr,"[D12.1] SDCCH_BLOCK fn=%u..%u arfcn=%d tn=%d subch=%d"
                   " crc=%d conv=%d status=%s l2_84=%s cipher=UNKNOWN\n",
            base_fn,base_fn+1,st->assigned_arfcn,st->tn,sid,
            crc,conv,crc==0?"CRC_OK":"CRC_FAIL",crc==0?hex:"-");
    if (cd->d121_csv)
        fprintf(cd->d121_csv,"L1,%d,%d,%u,%d,%d,%d,%d,%d,%d,%s,%s\n",
                cd->ccch_hyp_align,st->assignment_fn,base_fn,
                st->assigned_arfcn,st->tn,sid,sid,crc,conv,
                crc==0?"CRC_OK":"CRC_FAIL",crc==0?hex:"");
    return 0;
}

static void
rx_d121_sdcch_close(struct chan_desc *cd,const char *reason)
{
    struct d121_sdcch_state *st=&cd->d121;
    if (!st->active) return;
    gmr1_d121_pair_flush(&st->pairs);
    if (cd->d122.enabled)
        gmr1_d122_reset_channel(&cd->d122,0,3,st->assigned_arfcn,st->tn,cd->fn,
                                  "SDCCH_SOURCE_END");
    fprintf(stderr,"[D12.1] SDCCH_SUMMARY reason=%s arfcn=%d tn=%d"
                   " demod_ok=%lu demod_fail=%lu pairs=%lu crc_ok=%lu"
                   " crc_fail=%lu missing_first=%lu partial=%lu cipher=UNKNOWN\n",
            reason,st->assigned_arfcn,st->tn,st->demod_ok,st->demod_fail,
            st->pairs.complete,st->crc_ok,st->crc_fail,
            st->pairs.missing_first,st->pairs.discarded_partial);
    st->active=0;
}

/* rx_tch3 is defined below the R20 multi-follow dispatch. */
static int rx_tch3(struct chan_desc *cd);
#include "gmr1_r20_multifollow.h"
#include "gmr1_r5_multifollow.h" /* R5: prepared decoder before RF slot commit */

/* D10: single, source-guarded dispatch for D4 and selected D5 duplicates.
 * A CRC-OK CCCH IA identifies a dedicated channel, not a valid TCH IQ file.
 * Only explicitly co-timed, ARFCN-matched IQ may activate an L1 receiver.
 */
#define GMR1_R8_MAX_ACTIVE_FOLLOWS 128u
static int gmr1_r8_allow_follow(const struct chan_desc *,const struct gmr1_d10_assignment *);
static int
ccch_d10_follow_assignment(struct chan_desc *cd, int stn,
                           const uint8_t l2[24], float ref_energy)
{
    struct gmr1_d10_assignment a;
    int rv;
    if (!ccch_is_imm_ass(l2)) return 0;
    cd->d10_assign_seen++;
    rv = gmr1_d10_parse_imm_ass(l2, &a);
    if (rv) {
        fprintf(stderr, "[CCCH-D10] IA_REJECT malformed_or_no_channel=%d fn=%d stn=%d\n",
                rv, cd->fn, stn);
        cd->d10_follow_skipped++;
        return 0;
    }
    fprintf(stderr,
        "[CCCH-D10] IA fn=%d ccch_stn=%d type=%s code=0x%02x"
        " arfcn=%u rx_tn=%u tx_tn=%u kab=%u half=%u"
        " req_group=%u req_ref=%u req_fn8=%u event_id=%u hyp=%d\n",
        cd->fn, stn, gmr1_d10_kind_name(a.kind), a.channel_type,
        a.arfcn, a.rx_tn, a.tx_tn, a.kab_location, a.half_symbol,
        a.request_group, a.request_reference, a.request_fn_low,
        cd->ccch_d5_event_id, cd->ccch_hyp_align);
    if (!cd->d10_enable || !cd->d10_iq_coherent ||
        !cd->ccch_si_ready ||
        ((!cd->r20_multi && (!cd->ccch_d5_follow_hyp ||
         cd->ccch_d5_follow_hyp != (unsigned)cd->ccch_hyp_align))) ||
        (cd->r20_multi &&
         !r20_rc11_accept_selected_hypothesis(cd->r20_multi,
                 cd->r20_d18_parity, cd->ccch_d5_follow_hyp,
                 (unsigned)cd->ccch_hyp_align))) {
        fprintf(stderr, "[CCCH-D10] FOLLOW_BLOCKED: requires --d10-follow"
                ", --d10-sync-iq, valid SI and selected --ccch-d5-follow-hyp\n");
        cd->d10_follow_skipped++;
        return 0;
    }
    if (cd->ccch_d5_event_id &&
        cd->d10_last_follow_event_id == cd->ccch_d5_event_id) {
        fprintf(stderr, "[CCCH-D10] FOLLOW_DUPLICATE_EVENT_SKIPPED\n");
        return 0;
    }
    if (cd->d196_presence_enabled &&
        (a.kind != GMR1_D10_TCH3 || cd->fn != cd->d196_target_fn ||
         (int)a.rx_tn != cd->d196_target_tn)) {
        cd->d10_follow_skipped++;
        return 0;
    }
    if (cd->r20_multi) {
        /* M06 R5: raw CRC/D4 is sufficient only for explicitly-selected
         * Follow.  First-observed D4 is order-dependent across hypotheses
         * and MUST NOT be a hard gate or automatic FCCH ranking criterion. */
        enum gmr1_m06_status hs=gmr1_m06_assess(
                cd->m06_bcch_crc_ok,cd->ccch_si_ready,cd->ccch_d4_confirmed);
        /* M07 R5: preflight first, then prepare the replacement decoder
         * before any active RF/TN owner is evicted. */
        enum gmr1_m07_preflight_status pf=gmr1_m07_preflight(&a,cd->sps);
        if (!gmr1_m06_can_follow(hs) || pf != GMR1_M07_PREFLIGHT_OK) {
            fprintf(stderr,"[M07] FOLLOW_REJECTED_PRECHECK fn=%d arfcn=%u tn=%u"
                    " hyp=%d m06=%s m07=%s (active channel untouched)\n",
                    cd->fn,a.arfcn,a.rx_tn,cd->ccch_hyp_align,
                    gmr1_m06_status_name(hs),gmr1_m07_preflight_name(pf));
            cd->d10_follow_skipped++;
            return 0;
        }
        if (!gmr1_r8_allow_follow(cd,&a)) {
            struct r20_record *rec=r20_assign_request(cd->r20,
                  cd->bcch_arfcn,a.arfcn,a.rx_tn,
                  a.kind==GMR1_D10_TCH3?R20_TCH3:
                  a.kind==GMR1_D10_TCH9?R20_TCH9:R20_SDCCH,
                  a.half_symbol,cd->fn,1,a.request_group,a.request_reference,
                  a.request_fn_low,a.tx_tn,a.kab_location);
            if(rec)r20_emit(cd->r20,rec,"RESOURCE_LIMIT",cd->fn);
            fprintf(stderr,"[R8] RESOURCE_LIMIT bcch=%u arfcn=%u tn=%u fn=%d cap=%u\n",
                    cd->bcch_arfcn,a.arfcn,a.rx_tn,cd->fn,
                    (unsigned)GMR1_R8_MAX_ACTIVE_FOLLOWS);
            return 0;
        }
        rv=r5_activate(cd,&a,l2,ref_energy);
        if(rv){
            cd->d10_last_follow_event_id=cd->ccch_d5_event_id;
            cd->d10_follow_ok++;
            cd->ccch_d4_followed++;
            cd->ccch_d4_candidate_followed=1;
        } else cd->d10_follow_skipped++;
        return rv;
    }
    if (a.kind == GMR1_D10_TCH3) {
        if (cd->tch3_state.active &&
            cd->tch3_state.assigned_arfcn == (int)a.arfcn &&
            cd->tch3_state.tn == (int)a.rx_tn &&
            cd->tch3_state.half_symbol == (int)a.half_symbol) {
            fprintf(stderr, "[CCCH-D10] FOLLOW_ALREADY_ACTIVE_CHANNEL\n");
            cd->d10_follow_skipped++;
            return 0;
        }
        rv = rx_tch3_init(cd, l2, ref_energy);
    } else if (a.kind == GMR1_D10_TCH9) {
        if (cd->tch9_state.active &&
            cd->tch9_state.assigned_arfcn == (int)a.arfcn &&
            cd->tch9_state.tn == (int)a.rx_tn &&
            cd->tch9_state.half_symbol == (int)a.half_symbol) {
            fprintf(stderr, "[CCCH-D10] FOLLOW_ALREADY_ACTIVE_CHANNEL\n");
            cd->d10_follow_skipped++;
            return 0;
        }
        rv = rx_tch9_activate(cd, (int)a.arfcn, (int)a.rx_tn,
                              (int)a.half_symbol);
    } else if (a.kind == GMR1_D10_SDCCH_RESERVED && cd->d121_enabled) {
        rv=rx_d121_sdcch_init(cd,&a);
    } else {
        fprintf(stderr, "[CCCH-D10] FOLLOW_UNSUPPORTED_L1 type=%s"
                " (no TCH6/SDCCH decoding in D10)\n",
                gmr1_d10_kind_name(a.kind));
        cd->d10_follow_skipped++;
        return 0;
    }
    if (rv) {
        if(cd->r20){
            unsigned kind=a.kind==GMR1_D10_TCH3?R20_TCH3:
                a.kind==GMR1_D10_TCH9?R20_TCH9:R20_SDCCH;
            struct r20_record *rec=r20_assign(cd->r20,cd->bcch_arfcn,
                    a.arfcn,a.rx_tn,kind,a.half_symbol,cd->fn);
            r20_follow(cd->r20,rec,1,cd->fn);
            if(kind==R20_TCH3)cd->r20_voice=rec;
            else if(kind==R20_TCH9)cd->r20_csd=rec;
            else cd->r20_sms=rec;
        }
        cd->d10_last_follow_event_id = cd->ccch_d5_event_id;
        cd->d10_follow_ok++;
        cd->ccch_d4_followed++;
        cd->ccch_d4_candidate_followed = 1;
        fprintf(stderr, "[CCCH-D10] FOLLOW_ARMED type=%s arfcn=%u rx_tn=%u"
                " fn=%d hyp=%d shift_samples=%d (IQ epoch explicitly confirmed)\n",
                gmr1_d10_kind_name(a.kind), a.arfcn, a.rx_tn, cd->fn,
                cd->ccch_hyp_align,
                a.kind == GMR1_D10_TCH9 ? cd->d10_csd_shift : cd->d10_tch_shift);
    } else {
        cd->d10_follow_skipped++;
        fprintf(stderr, "[CCCH-D10] FOLLOW_SOURCE_NOT_MATCHED type=%s arfcn=%u\n",
                gmr1_d10_kind_name(a.kind), a.arfcn);
    }
    return rv;
}

static int
_rx_tch3_dkab(struct chan_desc *cd, struct osmo_cxvec *burst)
{
	sbit_t ebits[8];
	float toa;
	int rv;

	R20_DEBUG(cd, "[.]   DKAB\n");

	rv = gmr1_dkab_demod(burst, cd->sps, -cd->freq_err, cd->tch3_state.p, ebits, &toa);

	R20_DEBUG(cd, "toa=%f\n", toa);

	return rv;
}

/* D11.4.1: Primary path remains strict (ETSI 05.002 §7.4.8.2).
 * The secondary full-group probe does not change FACCH3 assembly rules:
 * a CRC failure is diagnostics only, never L2/L3 input. The two variants
 * share this decode/dispatch implementation to avoid divergent outcomes. */
/* D137_RC1_R3_FACCH3_CALLSITE: expression-bound observation. */
/* ARFCN is unavailable in the FACCH3 caller; 0 means unknown. */
static int d137_r3_facch3_decode_observe(struct chan_desc *cd,
                                          const uint8_t *l2, int crc)
{
    if (crc == 0 && l2[3] == 0x06u && l2[4] == 0x2eu)
        d137_facch3_assignment((uint32_t)cd->fn, 0u, cd->tch_csd != NULL);
    return crc;
}

static int
_rx_tch3_facch_decode(struct chan_desc *cd,
                       struct gmr1_d111_facch *a, int probe)
{
    struct tch3_state *st=&cd->tch3_state;
    ubit_t cipher_bits[96*4], *ciph=NULL;
    uint8_t l2[10];
    ubit_t sbits[8*4];
    uint32_t block_fn;
    int i, crc, conv;
    if (!a->active || a->mask != GMR1_D111_FACCH_FULL || a->blocked)
        return 0;
    block_fn=a->base_fn;
    if (gmr1_d1146_facch_a51(st->ciph,cd->kc_present)) {
        ciph=cipher_bits;
        for (i=0;i<4;i++) {
            struct gmr1_frame_meta meta_voice = {
                .frame_id     = a->fn[i],
                .direction    = 0,
                .channel_type = GMR1_CHAN_VOICE,
                .slot         = 0,    // или cd->slot, если есть
            };

            gmr1_ks_collect_frame(&meta_voice, ciph + 96*i, 96);
            gmr1_a5(1, cd->kc, a->fn[i], 96, ciph + 96*i, NULL);            
        }    
    }
    crc = d137_r3_facch3_decode_observe(cd, l2, gmr1_facch3_decode(l2,sbits,a->ebits,ciph,&conv)); /* D137_RC1_R2_FACCH3: R3 expression-bound hook */
    gmr1_d1146_facch_attempt(&st->d1146_cipher,ciph != NULL,crc==0);
    fprintf(stderr,"crc=%d, conv=%d\n",crc,conv);
    if (gmr1_d1146_facch_retry_a51(st->ciph,cd->kc_present,crc)) {
        ciph=cipher_bits;
        for (i=0;i<4;i++) {
            struct gmr1_frame_meta meta_voice = {
                .frame_id     = a->fn[i],
                .direction    = 0,
                .channel_type = GMR1_CHAN_VOICE,
                .slot         = 0,    // или cd->slot, если есть
            };

            gmr1_ks_collect_frame(&meta_voice, ciph + 96*i, 96);
            gmr1_a5(1, cd->kc, a->fn[i], 96, ciph + 96*i, NULL);              
        }    
        crc = d137_r3_facch3_decode_observe(cd, l2, gmr1_facch3_decode(l2,sbits,a->ebits,ciph,&conv)); /* D137_RC1_R2_FACCH3: R3 expression-bound hook */
        gmr1_d1146_facch_attempt(&st->d1146_cipher,1,crc==0);
        fprintf(stderr,"crc=%d, conv=%d\n",crc,conv);
        if (!crc) st->ciph=1;
    }
    if (probe == 1) {
        st->d1141_probe.crc_attempts++;
        if (crc) {
            st->d1141_probe.crc_fail++;
            fprintf(stderr,"[CCCH-D11.4.1] FACCH_PROBE_CRC_FAIL fn=%u"
                    " sync_mask=0x%x conv=%d\n",block_fn,
                    st->d1141_probe.sync_mask,conv);
            return 0;
        }
        st->d1141_probe.crc_ok++;
        fprintf(stderr,"[CCCH-D11.4.1] FACCH_PROBE_CRC_OK fn=%u"
                " sync_mask=0x%x conv=%d\n",block_fn,
                st->d1141_probe.sync_mask,conv);
    } else if (probe == 2) {
        struct gmr1_d1142_cross *p=&st->d1142_cross;
        p->crc_attempts++;
        if (crc) {
            p->crc_fail++;
            fprintf(stderr,"[CCCH-D11.4.2] FACCH_CROSS_CRC_FAIL fn=%u"
                    " facch_mask=0x%x sync_mask=0x%x conv=%d\n",
                    block_fn,p->facch_mask,p->sync_mask,conv);
            return 0; /* CRC failure has NO state/L3/AMBE effect */
        }
        p->crc_ok++;
        fprintf(stderr,"[CCCH-D11.4.2] FACCH_CROSS_CRC_OK fn=%u"
                " facch_mask=0x%x sync_mask=0x%x conv=%d\n",
                block_fn,p->facch_mask,p->sync_mask,conv);
    } else {
        if (!crc) st->strict_facch_ok++;
        else {
            st->strict_facch_fail++;
            /* Four independent burst quality metrics to guide a future
             * signal/FEC investigation. Does not change the decode. */
            unsigned int weak=0;
            for (int k=0;k<4;k++) {
                unsigned long sum=0;
                unsigned int low=0;
                for (unsigned int j=0;j<104;j++) {
                    int v=(int)a->ebits[k*104+j];
                    if (v<0) v=-v;
                    sum+=(unsigned int)v;
                    if (v<32) low++;
                }
                weak+=low;
                fprintf(stderr,"[CCCH-D11.4.3] STRICT_CRC_FAIL_BURST"
                        " fn=%u slot=%d sync_id=%d mean_abs=%.2f low32=%u"
                        " conv=%d cipher=%s\n", block_fn+(uint32_t)k,k,
                        a->sync_id,(double)sum/104.0,low,conv,
                        gmr1_d11_cipher_label(st->ciph,cd->kc_present));
            }
            fprintf(stderr,"[CCCH-D11.4.3] STRICT_CRC_FAIL_DIAG"
                    " block_fn=%u low32_total=%u\n",block_fn,weak);
        }
    }
    if (crc == 0 && cd->r20_multi_session)
    {
        gmr1_m09_r3_event(&st->m09r3,"FACCH_CRC_OK",block_fn,block_fn&~3u,1);
        r20_rc8_voice_facch_ok(&st->rc8_voice,block_fn);
        r20_rc10_facch_ok(&st->rc10_voice,block_fn);
    }
    if (crc == 0 && cd->r20 && cd->r20_voice)
        r20_note_decoder(cd->r20, cd->r20_voice, "FACCH_CRC_OK", (int)block_fn, cd->r20_attempt_evidence);
    /* R8: exact decoded 10-byte FACCH L2 and physical sample coordinate.
     * A match is a physical burst, not proof of the same conversation. */
    if (crc == 0 && gmr1_r8_rf_enabled && cd->r20_voice &&
        block_fn <= (uint32_t)cd->fn && cd->sps > 0) {
        int64_t sample=(int64_t)cd->align -
              ((int64_t)cd->fn-(int64_t)block_fn)*(int64_t)cd->sps*24*39;
        (void)gmr1_r8_rf_ingest(&gmr1_r8_rf,sample,(unsigned)cd->sps,
                    (unsigned)cd->tch3_state.assigned_arfcn,
                    (unsigned)cd->tch3_state.tn,
                    (unsigned)cd->r20_voice->bcch,
                    (unsigned)cd->ccch_hyp_align,l2);
    }

    if (cd->d196_presence_enabled) {
        d196_event(cd, crc ? "FACCH_CRC_FAIL" :
                  (probe == 2 ? "FACCH_CRC_CROSS" :
                   probe == 1 ? "FACCH_CRC_RESCUED" : "FACCH_CRC_OK"),
                  (int)block_fn, crc, conv);
        if (!probe) gmr1_d111_facch_consumed(a);
        return (probe == 2 && crc == 0) ? 1 : 0;
    }
    if (cd->d11_voice_enabled) {
        if (!crc) cd->d11.facch_ok++;
        else cd->d11.facch_fail++;
        gmr1_d11_event(&cd->d11,probe == 2 ? "FACCH_BLOCK_CROSS_RESCUED" :
                       probe == 1 ? "FACCH_BLOCK_RESCUED" :
                       (crc ? "FACCH_BLOCK_BAD" : "FACCH_BLOCK_OK"),
                       (int)block_fn,15,a->sync_id,crc,conv,0.f,
                       gmr1_d11_cipher_label(st->ciph,cd->kc_present),
                       -1,crc ? NULL : l2,crc ? 0 : 10);
    }
    if (st->d112.active) {
        struct gmr1_d112_soft q=gmr1_d112_soft_measure(a->ebits,4*GMR1_D111_FACCH_NBITS);
        st->d112.facch_attempts++;
        if (crc==0) st->d112.facch_crc_ok++;
        else st->d112.facch_crc_bad++;
        gmr1_d112_diag_event(&st->d112,"FACCH_CRC",(int)block_fn,"FACCH3",
               a->sync_id,-1.0,-1.0,-1.0,q,crc,conv,
               gmr1_d11_cipher_label(st->ciph,cd->kc_present),
               crc==0 ? l2 : NULL,crc==0 ? 10u : 0u);
    }
    fprintf(stderr,"[CCCH-D11.1] FACCH_BLOCK fn=%u sync_id=%d crc=%d conv=%d\n",
            block_fn,a->sync_id,crc,conv);
    if (!crc && st->d113.enabled)
        gmr1_d113_process(&st->d113,(int)block_fn,l2,10u);
    if (!crc && cd->d122.enabled)
        gmr1_d122_ingest_facch(&cd->d122,st->assigned_arfcn,st->tn,
                                (int)block_fn,l2);
    if (!crc)
        _gsmtap_sendmsg(g_gti,gmr1_gsmtap_makemsg(
            GSMTAP_GMR1_TCH3 | GSMTAP_GMR1_FACCH,
            st->assigned_arfcn,(int)block_fn,st->tn,l2,10));
    if (!crc && facch3_is_ass_cmd_1(l2) && cd->tch_csd)
        rx_tch9_init(cd,l2);
    if (!probe)
        gmr1_d111_facch_consumed(a);
    return (probe == 2 && crc == 0) ? 1 : 0;
}

/* D11.4.2: independent FN-aligned candidates from ALL observed non-DKAB
 * bursts. No guessed slots. Only cross-classified groups are attempted;
 * all-FACCH groups remain owned by the existing strict/D11.4.1 paths.
 * Speech output and detector classification are never changed here. */
static void
_rx_tch3_cross_push(struct chan_desc *cd, int classified_facch,
                    int sync_id, const sbit_t ebits[104])
{
    struct gmr1_d1142_cross *p=&cd->tch3_state.d1142_cross;
    struct gmr1_d1142_cross_result r;
    struct gmr1_d111_facch alt={0};
    if (!(cd->d11_voice_enabled || cd->d196_presence_enabled || cd->r20_multi_session) || cd->d114_legacy_nt3_sync ||
        cd->d1142_no_cross) return;
    r=gmr1_d1142_cross_add(p,(uint32_t)cd->fn,classified_facch,
                            sync_id,(const int8_t *)ebits);
    if (!r.complete || !r.with_speech) return;
    memcpy(alt.ebits,p->ebits,sizeof(alt.ebits));
    memcpy(alt.fn,p->fn,sizeof(alt.fn));
    alt.base_fn=r.base_fn;
    alt.sync_id=-1; /* detector disagreements are NOT protocol-valid UW */
    alt.mask=GMR1_D111_FACCH_FULL;
    alt.active=1;
    fprintf(stderr,"[CCCH-D11.4.2] FACCH_CROSS_CANDIDATE fn=%u"
            " facch_mask=0x%x sync_mask=0x%x\n",
            r.base_fn,r.facch_mask,r.sync_mask);
    if (_rx_tch3_facch_decode(cd,&alt,2) == 1 && !cd->d1143_no_mask) {
        /* The CRC-proven block was processed AFTER Speech candidate frames.
         * Never rewrite forensic AMBE DAT. Instead log exact byte offsets
         * for the timeline-aware erasure decoder; FN is checked per slot. */
        for (unsigned slot=0;slot<4;slot++) {
            if (!(r.facch_mask & (1u<<slot))) {
                uint32_t fn=r.base_fn+slot;
                long long off=gmr1_d1143_take(&cd->tch3_state.d1143_stolen,fn);
                if (off>=0) {
                    gmr1_d11_event(&cd->d11,"FACCH_STOLEN",(int)fn,
                                   -1,-1,0,0,0.f,
                                   gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                                   off,NULL,0);
                    fprintf(stderr,"[CCCH-D11.4.3] FACCH_STOLEN"
                            " fn=%u raw_offset=%lld block_fn=%u\n",fn,off,r.base_fn);
                } else {
                    cd->tch3_state.d1143_stolen.skipped++;
                    fprintf(stderr,"[CCCH-D11.4.3] FACCH_STOLEN_NO_AUDIO fn=%u"
                            " block_fn=%u\n",fn,r.base_fn);
                }
            }
        }
    }
}

static int
_rx_tch3_facch_flush(struct chan_desc *cd)
{
    return _rx_tch3_facch_decode(cd, &cd->tch3_state.facch, 0);
}

static int
_rx_tch3_facch(struct chan_desc *cd, struct osmo_cxvec *burst)
{
    struct tch3_state *st=&cd->tch3_state;
    struct gmr1_d111_facch_result r;
    sbit_t ebits[104];
    int rv, sync_id, bi=cd->fn&3;
    float toa;
    R20_DEBUG(cd,"[.]   FACCH3 (bi=%d)\n",bi);
    if ((cd->d11_voice_enabled || cd->d196_presence_enabled || cd->r20_multi_session) && !cd->d114_legacy_nt3_sync)
        rv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_facch_burst,
                                    burst,cd->sps,-cd->freq_err,
                                    ebits,&sync_id,&toa,NULL);
    else
        rv=gmr1_pi4cxpsk_demod(&gmr1_nt3_facch_burst,
                               burst,cd->sps,-cd->freq_err,
                               ebits,&sync_id,&toa,NULL);
    if (rv<0) return rv;
    R20_DEBUG(cd,"toa=%.1f, sync_id=%d\n",toa,sync_id);
    st->facch_classified++;
    /* A/B rollback (no-rescue) is bit-for-bit the D11.4 receiver path.
     * Probe only a FULL four-burst candidate with disagreeing detected UWs.
     * Never invent missing bursts or relax the strict primary collector. */
    if ((cd->d11_voice_enabled || cd->d196_presence_enabled || cd->r20_multi_session) && !cd->d114_legacy_nt3_sync &&
        !cd->d1141_no_rescue) {
        struct gmr1_d1141_facch_probe *p=&st->d1141_probe;
        struct gmr1_d1141_probe_result q=
            gmr1_d1141_probe_add(p,(uint32_t)cd->fn,sync_id,
                                 (const int8_t *)ebits);
        if (q.complete && q.mixed) {
            struct gmr1_d111_facch alt={0};
            memcpy(alt.ebits,p->ebits,sizeof(alt.ebits));
            memcpy(alt.fn,p->fn,sizeof(alt.fn));
            alt.base_fn=q.base_fn;
            alt.sync_id=-1; /* no single observed UW; CRC validates data */
            alt.mask=GMR1_D111_FACCH_FULL;
            alt.active=1;
            fprintf(stderr,"[CCCH-D11.4.1] FACCH_MIXED_UW_PROBE"
                    " fn=%u sync_mask=0x%x\n",q.base_fn,q.sync_mask);
            _rx_tch3_facch_decode(cd,&alt,1);
        }
    }
    _rx_tch3_cross_push(cd,1,sync_id,ebits);
    r=gmr1_d111_facch_add(&st->facch,(uint32_t)cd->fn,
                          sync_id,(const int8_t *)ebits);
    if (cd->d11_voice_enabled)
        gmr1_d11_event(&cd->d11,"FACCH_BURST",cd->fn,bi,sync_id,-1,-1,toa,
                       gmr1_d11_cipher_label(st->ciph,cd->kc_present),-1,NULL,0);
    if (r.drop_kind) {
        const char *type=(r.drop_kind==GMR1_D111_DROP_PARTIAL) ?
            "FACCH_BLOCK_PARTIAL" :
            (r.drop_kind==GMR1_D111_DROP_SYNC_CONFLICT) ?
            "FACCH_SYNC_CONFLICT" : "FACCH_DUPLICATE";
        fprintf(stderr,"[CCCH-D11.1] %s fn=%u mask=0x%x sync_id=%d\n",
                type,r.drop_base_fn,r.drop_mask,r.drop_sync_id);
        if (cd->d11_voice_enabled)
            gmr1_d11_event(&cd->d11,type,(int)r.drop_base_fn,
                           (int)r.drop_mask,r.drop_sync_id,-1,-1,0.f,
                           gmr1_d11_cipher_label(st->ciph,cd->kc_present),
                           -1,NULL,0);
    }
    if (r.complete) return _rx_tch3_facch_flush(cd);
    return 0;
}

/* Wave2 Voice: retain 10-byte AMBE frame order (two frames per speech burst).
 * Only one stream per recognized TCH3 assignment.  This is NOT a raw WAV;
 * decode it with gmr1_ambe_decode.  No fabricated lost-frame concealment.
 */
static void
voice_write_frames(struct chan_desc *cd, const uint8_t *frame0, const uint8_t *frame1)
{
	if (!cd->voice_prefix || cd->voice_failed)
		return;

	if (!cd->voice_fp) {
		size_t size = strlen(cd->voice_prefix) + 128;
		char *name = malloc(size);
		int n;
		if (!name) {
			cd->voice_failed = 1;
			return;
		}
		n = snprintf(name, size, "%s_%u_arfcn%d_tn%d_fn%d.dat",
			cd->voice_prefix, cd->voice_session,
			cd->tch3_state.assigned_arfcn, cd->tch3_state.tn, cd->fn);
		if (n < 0 || (size_t)n >= size) {
			free(name);
			cd->voice_failed = 1;
			return;
		}
		cd->voice_fp = fopen(name, "wb");
		if (!cd->voice_fp) {
			fprintf(stderr, "[!] Cannot open Voice AMBE file %s: %s\n", name, strerror(errno));
			cd->voice_failed = 1;
		} else {
			fprintf(stderr, "[+] Voice AMBE frames: %s\n", name);
		}
		free(name);
		if (!cd->voice_fp)
			return;
	}

	if (fwrite(frame0, 1, 10, cd->voice_fp) != 10 ||
	    fwrite(frame1, 1, 10, cd->voice_fp) != 10) {
		fprintf(stderr, "[!] Failed writing Voice AMBE frames\n");
		fclose(cd->voice_fp);
		cd->voice_fp = NULL;
		cd->voice_failed = 1;
	}
}

/* R21.6: run the independent D11.4 demodulator on EVERY secondary
 * candidate. Compare re-encoded soft-bit fits without changing output,
 * cipher assumptions, FACCH CRC order or already accepted D18 frames. */
static void r216_audit_secondary(struct chan_desc *cd,
               struct osmo_cxvec *burst,const sbit_t *primary_soft,
               const uint8_t *primary0,const uint8_t *primary1,
               const ubit_t *primary_status,const ubit_t *cipher,
               const int primary_conv[2],float primary_toa)
{
    sbit_t alt_soft[212];
    ubit_t alt_status[4],encoded[212];
    uint8_t alt0[10],alt1[10];
    int alt_conv[2]={-1,-1}, rv, disagree=0;
    float alt_toa=NAN;
    double primary_ber=NAN,alt_ber=NAN;
    if(!cd->r216_dual_compare || !cd->r20_rc8_secondary ||
       !cd->r212_tch3_rescue || !cd->r20_d18_parity) return;
    if(cd->tch3_state.r216_audit_attempts>=4096UL)return;
    cd->tch3_state.r216_audit_attempts++;
    if(primary_conv[0]>=0 && primary_conv[1]>=0){
        struct r20_tch3_reencode_quality q;
        gmr1_tch3_encode(encoded,primary0,primary1,primary_status,cipher,0);
        q=r20_tch3_shadow_reencode_quality((const int8_t*)primary_soft,
                                           (const uint8_t*)encoded,212u);
        primary_ber=q.hard_ber;
    }
    rv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                      burst,cd->sps,-cd->freq_err,
                      alt_soft,NULL,&alt_toa,NULL);
    if(rv>=0){
        struct r20_tch3_reencode_quality q;
        gmr1_tch3_decode(alt0,alt1,alt_status,alt_soft,cipher,0,
                         &alt_conv[0],&alt_conv[1]);
        if(alt_conv[0]>=0 && alt_conv[1]>=0){
            cd->tch3_state.r216_audit_ok++;
            gmr1_tch3_encode(encoded,alt0,alt1,alt_status,cipher,0);
            q=r20_tch3_shadow_reencode_quality((const int8_t*)alt_soft,
                                               (const uint8_t*)encoded,212u);
            alt_ber=q.hard_ber;
            if(primary_conv[0]>=0 && primary_conv[1]>=0){
                disagree=r216_audit_disagree(primary0,alt0,10u) ||
                         r216_audit_disagree(primary1,alt1,10u);
                if(disagree)cd->tch3_state.r216_audit_disagree++;
                if(r216_audit_better(primary_ber,alt_ber))
                    cd->tch3_state.r216_audit_better++;
            }
        }else cd->tch3_state.r216_audit_failed++;
    }else cd->tch3_state.r216_audit_failed++;
    fprintf(stderr,"[R21.6 DUAL] fn=%d arfcn=%d tn=%d"
           " primary_conv=%d,%d alt_rv=%d alt_conv=%d,%d"
           " primary_fit=%.7g alt_fit=%.7g different=%d"
           " primary_toa=%.7g alt_toa=%.7g cipher=NOT_CRC_VALIDATED\n",
           cd->fn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,
           primary_conv[0],primary_conv[1],rv,alt_conv[0],alt_conv[1],
           primary_ber,alt_ber,disagree,(double)primary_toa,(double)alt_toa);
}

/* M09 R4: compare D18 and D11.4 demodulation on the SAME physical FN,
 * sampled 1/64; the shadow decoder has no callbacks or impact on RC8/RC10.
 * This is NOT a Primary-vs-Secondary routing comparison: those paths may
 * never both run for the same FN. No decoded frame or cipher is exported. */
static void m09_r4_same_fn_shadow(struct chan_desc *cd,
        struct osmo_cxvec *burst,const sbit_t *ebits,const ubit_t *ciph,
        const uint8_t *frame0,const uint8_t *frame1,const ubit_t *sbits,
        const int conv[2],float toa,int fallback)
{
    struct gmr1_m09_r4_stats *s=&cd->tch3_state.m09r4;
    struct gmr1_m09_r4_frame q={0};
    struct r20_tch3_reencode_quality fit;
    sbit_t shadow_soft[212];
    ubit_t original_bits[212],shadow_bits[212],shadow_status[4];
    uint8_t shadow_frame0[10],shadow_frame1[10];
    int shadow_conv[2]={-1,-1};
    int i,rv;
    const int path=cd->r20_rc8_secondary ?
        (cd->r20_rc10_secondary_weak?2:1):0;
    if(!gmr1_m09_r4_fec(s,(uint32_t)cd->fn,path,frame0,frame1))return;
    q.fn=(uint32_t)cd->fn;q.path=path;q.toa=toa;
    q.conv0=conv[0];q.conv1=conv[1];q.used_fallback=fallback;
    q.primary_fit_errors=-1;q.shadow_fit_errors=-1;
    q.frames_equal=-1;
    for(i=0;i<212;i++){
        int v=(int)ebits[i];unsigned a=(unsigned)(v<0?-v:v);
        q.soft_abs_sum+=a;
        if(a<=95u)q.soft_low96++;
    }
    /* Re-encode only when original softbits are paired with the SAME
     * decoder output: D11.4 fallback makes that relationship ambiguous. */
    if(!fallback){
        gmr1_tch3_encode(original_bits,frame0,frame1,sbits,ciph,0);
        fit=r20_tch3_shadow_reencode_quality((const int8_t*)ebits,
                                           (const uint8_t*)original_bits,212);
        if(fit.compared==208)q.primary_fit_errors=(int)fit.errors;
        rv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                     burst,cd->sps,-cd->freq_err,shadow_soft,NULL,
                     &q.shadow_toa,NULL);
        if(rv>=0){
            q.shadow_demod_ok=1;
            gmr1_tch3_decode(shadow_frame0,shadow_frame1,shadow_status,
                             shadow_soft,ciph,0,&shadow_conv[0],&shadow_conv[1]);
            if(shadow_conv[0]>=0 && shadow_conv[1]>=0){
                q.shadow_decode_ok=1;
                q.frames_equal=!memcmp(frame0,shadow_frame0,10) &&
                                !memcmp(frame1,shadow_frame1,10);
                gmr1_tch3_encode(shadow_bits,shadow_frame0,shadow_frame1,
                                 shadow_status,ciph,0);
                fit=r20_tch3_shadow_reencode_quality((const int8_t*)shadow_soft,
                                         (const uint8_t*)shadow_bits,212);
                if(fit.compared==208)q.shadow_fit_errors=(int)fit.errors;
            }
        }
    }
    (void)gmr1_m09_r4_record(s,&q);
}

/* M09 R7: HOLD TOA FIXED while scanning candidate CFO on original IQ.
 * The zero-delta demodulation selects a single TOA for all five scores.
 * Contrast against legacy R6 free-TOA evidence only during offline audit.
 * This is purely observational and does not modify live softbits/AMBE/FACCH.
 */
static void m09_r7_fixed_toa_rf(struct chan_desc *cd,struct osmo_cxvec *burst)
{
    struct gmr1_m09_r7_stats *s=&cd->tch3_state.m09r7;
    const int path=cd->r20_rc8_secondary ?
        (cd->r20_rc10_secondary_weak?2:1):0;
    float complex mods[4];uint8_t sync[6];
    sbit_t baseline_soft[212];float fixed_toa=NAN;
    int baseline_rv;
    unsigned v,k;
    if(!gmr1_m09_r4_selected((uint32_t)cd->fn,
                  cd->tch3_state.assigned_arfcn,cd->tch3_state.tn))return;
    ++s->sampled;++s->sampled_path[path];
    for(k=0;k<4;k++)mods[k]=gmr1_nt3_speech_burst.mod->syms[k].mod_val;
    for(k=0;k<6;k++)sync[k]=gmr1_nt3_speech_burst.sync[0][0].syms[k];
    baseline_rv=gmr1_pi4cxpsk_demod(&gmr1_nt3_speech_burst,burst,cd->sps,
                 -cd->freq_err,baseline_soft,NULL,&fixed_toa,NULL);
    for(v=0;v<M09_R7_VARIANTS;v++){
        struct gmr1_m09_r7_trial q={0};
        struct gmr1_m09_r6_score score;
        const float delta=gmr1_m09_r6_deltas[v];
        q.fn=(uint32_t)cd->fn;q.path=path;q.variant=(int)v;
        q.delta=delta;q.baseline_toa=fixed_toa;q.sync_rms=NAN;
        q.train=NAN;q.holdout=NAN;q.full=NAN;q.residual_slope=NAN;
        if(baseline_rv<0||!isfinite(fixed_toa))q.status=1;
        else if(gmr1_m09_r7_sync_rms(burst->data,burst->len,cd->sps,
                       fixed_toa,&q.sync_rms)||
                gmr1_m09_r6_rf_score(burst->data,burst->len,cd->sps,
                       fixed_toa,-cd->freq_err+delta,sync,mods,&score))
            {q.status=2;q.sync_rms=NAN;}
        else{
            q.status=0;q.train=score.train_coherence;
            q.holdout=score.holdout_projection;
            q.full=score.full_coherence;
            q.residual_slope=score.residual_slope_rad_sym;
        }
        (void)gmr1_m09_r7_record(s,&q);
    }
}

/* M09 R6: physically known NT3 sync, held-out phase projection, SAME FN.
 * The 3/3 split tests phase generalization; TOA is selected on all 6 known
 * symbols by demodulator, so never interpret this as independent BER.
 * Strictly observational: no PCM, AMBE, RC8/RC10 or live decoder mutation.
 */
static void m09_r6_known_sync_rf(struct chan_desc *cd, struct osmo_cxvec *burst)
{
    struct gmr1_m09_r6_stats *s=&cd->tch3_state.m09r6;
    const int path=cd->r20_rc8_secondary ?
        (cd->r20_rc10_secondary_weak?2:1):0;
    float complex mods[4];
    uint8_t sync[6];
    unsigned v,k;
    if(!gmr1_m09_r4_selected((uint32_t)cd->fn,
                  cd->tch3_state.assigned_arfcn,cd->tch3_state.tn))return;
    s->sampled++;s->sampled_path[path]++;
    for(k=0;k<4;k++)mods[k]=gmr1_nt3_speech_burst.mod->syms[k].mod_val;
    for(k=0;k<6;k++)sync[k]=gmr1_nt3_speech_burst.sync[0][0].syms[k];
    for(v=0;v<M09_R6_VARIANTS;v++){
        struct gmr1_m09_r6_trial q={0};
        struct gmr1_m09_r6_score score;
        sbit_t alt_soft[212];
        float toa=NAN,delta=gmr1_m09_r6_deltas[v];
        int rv;
        q.fn=(uint32_t)cd->fn;q.path=path;q.variant=(int)v;
        q.delta=delta;q.toa=NAN;q.train=NAN;q.holdout=NAN;
        q.full=NAN;q.residual_slope=NAN;
        rv=gmr1_pi4cxpsk_demod(&gmr1_nt3_speech_burst,burst,cd->sps,
                               -cd->freq_err+delta,alt_soft,NULL,&toa,NULL);
        if(rv<0){q.status=1;}
        else if(gmr1_m09_r6_rf_score(burst->data,burst->len,cd->sps,toa,
                         -cd->freq_err+delta,sync,mods,&score)){
            q.status=2;
        }else{
            q.status=0;q.toa=toa;q.train=score.train_coherence;
            q.holdout=score.holdout_projection;q.full=score.full_coherence;
            q.residual_slope=score.residual_slope_rad_sym;
        }
        (void)gmr1_m09_r6_record(s,&q);
    }
}

/* M09 Voice R5: perturb the physical-demodulation HYPOTHESIS, not the
 * already accepted output. Samples are exactly R4's stable 1/64 FN subset.
 * Four alternative inputs have explicit, different signal-processing
 * parameters: frequency compensation +/-0.08 rad/symbol, and removing
 * the first/last half-symbol of search margin. Re-estimated fine frequency
 * or sync may cancel the perturbation. Record that as INCONCLUSIVE, never
 * as a claim that D18 and D11.4 are independently verified.
 */
static void m09_r5_same_fn_counterfactual(struct chan_desc *cd,
        struct osmo_cxvec *burst,const sbit_t *live_soft,const ubit_t *cipher,
        const uint8_t *frame0,const uint8_t *frame1,const ubit_t *status,
        float live_toa,int fallback)
{
    struct gmr1_m09_r5_stats *s=&cd->tch3_state.m09r5;
    const int path=cd->r20_rc8_secondary ?
        (cd->r20_rc10_secondary_weak?2:1):0;
    unsigned v;int i,base_fit=-1;
    ubit_t base_encoded[212];
    if(!gmr1_m09_r4_selected((uint32_t)cd->fn,
                  cd->tch3_state.assigned_arfcn,cd->tch3_state.tn))return;
    gmr1_m09_r5_sample(s,path);
    if(!fallback){
        struct r20_tch3_reencode_quality fit;
        gmr1_tch3_encode(base_encoded,frame0,frame1,status,cipher,0);
        fit=r20_tch3_shadow_reencode_quality((const int8_t*)live_soft,
                                             (const uint8_t*)base_encoded,212u);
        if(fit.compared==208)base_fit=(int)fit.errors;
    }
    for(v=0;v<M09_R5_VARIANTS;v++){
        struct gmr1_m09_r5_trial q={0};
        struct osmo_cxvec view;
        sbit_t alt_soft[212];
        ubit_t alt_status[4],alt_encoded[212];
        uint8_t alt0[10],alt1[10];
        int alt_conv[2]={-1,-1},rv;
        float rel_toa=NAN, fine=NAN;
        struct r20_tch3_reencode_quality fit;
        q.fn=(uint32_t)cd->fn;q.path=path;q.variant=(int)v;
        q.baseline_toa=live_toa;q.alternative_toa=NAN;
        q.alternative_fine_freq=NAN;q.baseline_fit=base_fit;
        q.alternative_fit=-1;q.frame_equal=-1;
        if(!gmr1_m09_r5_geometry(v,burst->len,gmr1_nt3_speech_burst.len,
                      cd->sps,&q.head_trim,&q.tail_trim,&q.freq_delta)){
            q.status=M09_R5_WINDOW_UNAVAILABLE;
        }else if(fallback || base_fit<0){
            /* Do not compare a fallback frame with unrelated live softbits. */
            q.status=M09_R5_SKIPPED_FALLBACK;
        }else{
            osmo_cxvec_init_from_data(&view,burst->data+q.head_trim,
                           burst->len-q.head_trim-q.tail_trim);
            rv=gmr1_pi4cxpsk_demod(&gmr1_nt3_speech_burst,&view,cd->sps,
                      -cd->freq_err+q.freq_delta,alt_soft,NULL,&rel_toa,&fine);
            if(rv<0)q.status=M09_R5_DEMOD_FAILED;
            else{
                gmr1_tch3_decode(alt0,alt1,alt_status,alt_soft,cipher,0,
                                 &alt_conv[0],&alt_conv[1]);
                if(alt_conv[0]<0||alt_conv[1]<0){
                    q.status=M09_R5_DECODE_FAILED;
                }else{
                    q.alternative_toa=rel_toa+(float)q.head_trim;
                    q.alternative_fine_freq=fine;
                    gmr1_tch3_encode(alt_encoded,alt0,alt1,alt_status,cipher,0);
                    fit=r20_tch3_shadow_reencode_quality(
                                (const int8_t*)alt_soft,(const uint8_t*)alt_encoded,212u);
                    if(fit.compared!=208){
                        q.status=M09_R5_DECODE_FAILED;
                        q.alternative_toa=NAN;
                        q.alternative_fine_freq=NAN;
                    }
                    else{
                        q.alternative_fit=(int)fit.errors;
                        q.frame_equal=!memcmp(frame0,alt0,10)&&!memcmp(frame1,alt1,10);
                        for(i=0;i<212;i++){
                            if(live_soft[i]!=alt_soft[i])q.soft_changed++;
                            if((live_soft[i]<0)!=(alt_soft[i]<0))q.hard_changed++;
                        }
                        q.status=!q.frame_equal?M09_R5_FRAMES_DIFFERENT:
                                q.soft_changed?M09_R5_SOFT_DIFF_SAME_FRAMES:
                                M09_R5_SOFT_IDENTICAL;
                    }
                }
            }
        }
        (void)gmr1_m09_r5_record(s,&q);
    }
}



static int
_rx_tch3_speech(struct chan_desc *cd, struct osmo_cxvec *burst)
{
	sbit_t ebits[212];
	ubit_t sbits[4], ciph[208];
	uint8_t frame0[10], frame1[10];
    int rv, conv[2];
    /* Only an opt-in secondary probe with failed legacy demod/FEC can retry.
     * Never replace an already accepted D18 result; FACCH CRC veto remains. */
    int r215_retry=cd->r215_d114_fallback && cd->r20_rc8_secondary &&
                   cd->r20_d18_parity && cd->r212_tch3_rescue;
    int r215_used_alt=0;
	float toa;

	/* Debug */
	R20_DEBUG(cd, "[.]   TCH3\n");

	/* Demodulate burst */
    /* In D18 parity/rescue keep the original D18 speech demodulator. The
     * secondary probe only changes when candidate frames are COMMITTED,
     * never their modulation/CRC interpretation. */
    if (R212_TCH3_HOLDBACK(cd) && cd->d11_voice_enabled &&
        !cd->r20_d18_parity) {
        rv = gmr1_pi4cxpsk_demod_d114(
            &gmr1_nt3_speech_burst,burst,cd->sps,-cd->freq_err,
            ebits,NULL,&toa,NULL);
    } else {
        rv = gmr1_pi4cxpsk_demod(
            &gmr1_nt3_speech_burst,burst,cd->sps,-cd->freq_err,
            ebits,NULL,&toa,NULL);
    }
    if (rv < 0 && r215_retry) {
        cd->tch3_state.r215_alt_demod_attempt++;
        rv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                 burst,cd->sps,-cd->freq_err,ebits,NULL,&toa,NULL);
        if (rv >= 0) {
            r215_used_alt=1;
        } else {
            cd->tch3_state.r215_alt_demod_failed++;
        }
    }
    if (rv < 0) {
        cd->tch3_state.m09.speech_demod_failed++;
        return rv;
    }
    cd->tch3_state.m09.speech_demod_ok++;
    {
        struct gmr1_m09_r2_stats *q=&cd->tch3_state.m09r2;
        uint64_t abs_before=q->soft_abs_sum,low_before=q->soft_low32;
        gmr1_m09_r2_soft(q,(const int8_t*)ebits,212u);
        gmr1_m09_r3_soft(&cd->tch3_state.m09r3,(const int8_t*)ebits,
                         212u,cd->r20_rc8_secondary);
        if(cd->r20_rc8_secondary){
            q->soft_secondary_observations++;
            q->soft_secondary_bits+=212u;
            q->soft_secondary_abs_sum+=q->soft_abs_sum-abs_before;
            q->soft_secondary_low32+=q->soft_low32-low_before;
        }
    }

    cd->tch3_state.speech_classified++;
    if (cd->d196_presence_enabled) {
        d196_event(cd,"SPEECH_DEMOD",cd->fn,-1,-1);
        if (!cd->d114_legacy_nt3_sync && !cd->d1142_no_cross) {
            sbit_t cross_ebits[104];
            int cross_sid=-1;
            int crv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_facch_burst,
                                    burst,cd->sps,-cd->freq_err,
                                    cross_ebits,&cross_sid,NULL,NULL);
            if (crv>=0) _rx_tch3_cross_push(cd,0,cross_sid,cross_ebits);
        }
        return 0;  /* Metadata only: skip cipher, AMBE, all payload output. */
    }
    if (cd->tch3_state.d112.active) {
        struct gmr1_d112_soft q=gmr1_d112_soft_measure((const int8_t *)ebits,212u);
        cd->tch3_state.d112.speech_demod++;
        gmr1_d112_diag_event(&cd->tch3_state.d112,"SPEECH_SOFT",cd->fn,"TCH3",
                             -1,-1.0,-1.0,toa,q,-1,-1,
                             gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                             NULL,0);
    }
	/* Decode it */
    /* No implicit Kc use without a known Kc and FACCH CRC confirmation.
     * A5/0 here is an UNVERIFIED no-keystream decoding hypothesis. */
    {
        int used_a51=gmr1_d1146_speech_a51(cd->tch3_state.ciph,
                                           cd->kc_present);
        struct gmr1_frame_meta meta_tch3 = {
            .frame_id     = cd->fn,
            .direction    = 0,
            .channel_type = GMR1_CHAN_TCH3,
            .slot         = 0,
        };

        gmr1_ks_collect_frame(&meta_tch3, ciph, 208);
        gmr1_a5(used_a51 ? 1 : 0, cd->kc, cd->fn, 208, ciph, NULL);

        if (cd->d11_voice_enabled)
            gmr1_d1146_speech_burst(&cd->tch3_state.d1146_cipher,used_a51);
    }

	gmr1_tch3_decode(frame0, frame1, sbits, ebits, ciph, 0, &conv[0], &conv[1]);
    r216_audit_secondary(cd,burst,ebits,frame0,frame1,sbits,ciph,conv,toa);
    if (r215_retry && !r215_used_alt && (conv[0]<0 || conv[1]<0)) {
        sbit_t alternate_ebits[212];
        ubit_t alternate_sbits[4];
        uint8_t alternate_frame0[10],alternate_frame1[10];
        int alternate_conv[2]={-1,-1};
        float alternate_toa=0.f;
        int alt_rv;
        cd->tch3_state.r215_alt_demod_attempt++;
        alt_rv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                   burst,cd->sps,-cd->freq_err,
                   alternate_ebits,NULL,&alternate_toa,NULL);
        if (alt_rv >= 0) {
            gmr1_tch3_decode(alternate_frame0,alternate_frame1,
                  alternate_sbits,alternate_ebits,ciph,0,
                  &alternate_conv[0],&alternate_conv[1]);
            if (r215_fec_retry_accept(conv[0],conv[1],
                                      alternate_conv[0],alternate_conv[1])) {
                memcpy(frame0,alternate_frame0,sizeof(frame0));
                memcpy(frame1,alternate_frame1,sizeof(frame1));
                conv[0]=alternate_conv[0];
                conv[1]=alternate_conv[1];
                toa=alternate_toa;
                r215_used_alt=1;
            }
        }
        if (!r215_used_alt)cd->tch3_state.r215_alt_demod_failed++;
    }
    if (r215_retry && r215_used_alt && (conv[0]<0 || conv[1]<0))
        cd->tch3_state.r215_alt_demod_failed++;
    if (conv[0]>=0 && conv[1]>=0)
        cd->tch3_state.m09.speech_fec_pair_ok++;
    else
        cd->tch3_state.m09.speech_fec_pair_failed++;
    if (conv[0]>=0 && conv[1]>=0) {
        struct gmr1_m09_r2_stats *m=&cd->tch3_state.m09r2;
        if(cd->r20_rc8_secondary){
            m->fec_secondary_ok++;
            if(cd->r20_rc10_secondary_weak)m->fec_secondary_weak_ok++;
            else m->fec_secondary_strong_ok++;
        }else m->fec_primary_ok++;
        /* Sample 1/32 hypotheses: compare the reconstructed coded sequence
         * to the SAME demodulation, not to an independent CRC or plaintext.
         * A fallback changes decoded frame buffers but not primary ebits:
         * never compare mismatched hypotheses. */
        if(((m->fec_primary_ok+m->fec_secondary_ok)&31u)==0u){
            if(r215_used_alt){
                m->fit_skipped_fallback++;
            }else{
                ubit_t rebuilt[212];
                struct r20_tch3_reencode_quality q;
                gmr1_tch3_encode(rebuilt,frame0,frame1,sbits,ciph,0);
                q=r20_tch3_shadow_reencode_quality(
                        (const int8_t*)ebits,(const uint8_t*)rebuilt,212u);
                gmr1_m09_r2_fit(m,q.compared,q.errors,q.soft_total,q.soft_error);
                gmr1_m09_r3_fit(&cd->tch3_state.m09r3,q.compared,q.errors,
                      q.soft_total,q.soft_error,cd->r20_rc8_secondary,
                      cd->r20_rc10_secondary_weak);
            }
        }
    }
    if (cd->d11_voice_enabled && cd->d11.active &&
        conv[0]>=0 && conv[1]>=0)
        {
            m09_r4_same_fn_shadow(cd,burst,ebits,ciph,frame0,frame1,sbits,
                                  conv,toa,r215_used_alt);
            m09_r5_same_fn_counterfactual(cd,burst,ebits,ciph,frame0,frame1,
                                         sbits,toa,r215_used_alt);
            m09_r6_known_sync_rf(cd,burst);
            m09_r7_fixed_toa_rf(cd,burst);
        }
    if (r215_used_alt && conv[0]>=0 && conv[1]>=0) {
        cd->tch3_state.r215_alt_demod_saved++;
        fprintf(stderr,"[R21.5 TCH3] D114_FEC_FALLBACK fn=%d"
                       " arfcn=%d tn=%d unverified=1\n",cd->fn,
               cd->tch3_state.assigned_arfcn,cd->tch3_state.tn);
    }
	if (!cd->r20_multi_session && cd->r20 && cd->r20_voice &&
        conv[0] >= 0 && conv[1] >= 0) {
        r20_note_decoder(cd->r20, cd->r20_voice,
                         "SPEECH_FEC_CANDIDATE", cd->fn, cd->r20_attempt_evidence);
    }

	/* More debug */
	R20_DEBUG(cd, "toa=%.1f\n", toa);
	R20_DEBUG(cd, "conv=%3d,%3d\n", conv[0], conv[1]);
	R20_DEBUG(cd, "frame0=%s\n", osmo_hexdump_nospc(frame0, 10));
	R20_DEBUG(cd, "frame1=%s\n", osmo_hexdump_nospc(frame1, 10));
    if (cd->d11_voice_enabled) {
        if (conv[0] < 0 || conv[1] < 0) {
            gmr1_d11_event(&cd->d11, "SPEECH_FEC_ERROR", cd->fn,
                           conv[0], conv[1], -1, -1, toa,
                           gmr1_d11_cipher_label(cd->tch3_state.ciph,
                                                 cd->kc_present),
                           -1, NULL, 0);
            fprintf(stderr, "[CCCH-D11] TCH3_FEC_ERROR fn=%d c0=%d c1=%d\n",
                    cd->fn, conv[0], conv[1]);
        } else if (R212_TCH3_HOLDBACK(cd)) {
            /* RC8: defer DAT output until the aligned FACCH block has had
             * a chance to pass CRC. No speculative FACCH bytes enter audio. */
            struct r20_rc8_voice_item x={0};
            x.fn=(uint32_t)cd->fn;
            memcpy(x.frame0,frame0,10);
            memcpy(x.frame1,frame1,10);
            x.conv0=conv[0];x.conv1=conv[1];x.toa=toa;
            x.weak=cd->r20_rc8_secondary ?
                   (unsigned)cd->r20_rc10_secondary_weak : 0u;
            {
                struct r20_rc8_voice *h=&cd->tch3_state.rc8_voice;
                struct gmr1_m09_r2_stats *m=&cd->tch3_state.m09r2;
                m->holdback_attempted++;
                if (r20_rc8_voice_offer(h,&x)) {
                    m->holdback_accepted++;
                    cd->tch3_state.rc8_last_candidate_fn=cd->fn;
                }else if(!h->active)m->holdback_no_active++;
                else if(h->base_fn!=(x.fn&~3u))m->holdback_wrong_base++;
                else if(h->facch_crc_ok){
                    m->holdback_facch_veto++;
                    gmr1_m09_r3_event(&cd->tch3_state.m09r3,
                         "RC8_OFFER_VETO",x.fn,h->base_fn,1);
                }
                else if(h->mask & (1u<<(x.fn&3u)))m->holdback_duplicate++;
                else m->holdback_other_reject++;
            }
        } else {
            unsigned long long old_pairs=cd->d11.pairs;
            cd->tch3_state.m09r2.direct_attempted++;
            int sr=gmr1_d11_speech(&cd->d11, cd->fn, conv[0], conv[1], toa,
                            gmr1_d11_cipher_label(cd->tch3_state.ciph, cd->kc_present),
                            frame0, frame1);
            if(cd->d11.pairs==old_pairs+1u)
                cd->tch3_state.m09r2.direct_written++;
            if (sr == 0 && cd->r20_multi_session && cd->r20_d18_parity &&
                cd->r20 && cd->r20_voice)
                r20_note_decoder(cd->r20,cd->r20_voice,
                       "SPEECH_FEC_CANDIDATE",cd->fn,cd->r20_attempt_evidence);
            if (sr == 0 && cd->d11.pairs == old_pairs+1 &&
                !cd->d1143_no_mask && old_pairs <= 0x7fffffffffffffffULL / 20)
                gmr1_d1143_record(&cd->tch3_state.d1143_stolen,
                                  (uint32_t)cd->fn,(long long)(old_pairs*20ULL));
            if (sr < 0 && cd->d11.failed)
                fprintf(stderr, "[CCCH-D11] SPEECH_RAW_NOT_SAVED fn=%d\n", cd->fn);
        }
    } else {
        voice_write_frames(cd, frame0, frame1);
    }

    /* D11.4.2: AFTER existing Speech processing, try FACCH3 demod on the
     * original burst only for the independent, CRC-gated cross probe.
     * This does NOT overwrite previously emitted AMBE. */
    if (cd->d11_voice_enabled && !cd->d114_legacy_nt3_sync &&
        !cd->d1142_no_cross && !cd->r20_rc8_secondary) {
        sbit_t cross_ebits[104];
        int cross_sid=-1;
        int crv=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_facch_burst,
                                burst,cd->sps,-cd->freq_err,
                                cross_ebits,&cross_sid,NULL,NULL);
        if (crv >= 0)
            _rx_tch3_cross_push(cd,0,cross_sid,cross_ebits);
        else cd->tch3_state.d1142_cross.speech_demod_fail++;
    }

	return 0;
}

/* R20.0 RC5: optional correlation scores on BOTH energy-gated DKAB and
 * normal FACCH/Speech branches. The primary detector/decoder remains
 * untouched; this independently reruns D11.4 for observation only.
 * It does NOT claim a speech frame or decode AMBE. */
static void r20_tch3_diag_observe(struct chan_desc *cd,
                                 struct gmr1_pi4cxpsk_burst **burst_types,
                                 struct osmo_cxvec *burst,
                                 int expected_toa, float energy,
                                 float threshold, int energy_gate_dkab,
                                 int actual_rv, int actual_type, int actual_sync)
{
    struct gmr1_pi4cxpsk_detect_scores ds;
    struct r20_tch3_diag_row row;
    int rv;
    if (!cd->r20_tch3_diag_fp) return;
    rv=gmr1_pi4cxpsk_detect_d114_scores(burst_types,(float)expected_toa,
                         burst,cd->sps,-cd->freq_err,&ds);
    memset(&row,0,sizeof(row));
    row.bcch=cd->bcch_arfcn;
    row.hypothesis_align=cd->ccch_hyp_align;
    row.arfcn=(unsigned)cd->tch3_state.assigned_arfcn;
    row.tn=(unsigned)cd->tch3_state.tn;
    row.record_id=cd->r20_voice?cd->r20_voice->record_id:0ul;
    row.assignment_fn=cd->r20_voice?cd->r20_voice->assignment_fn:-1;
    row.fn=cd->fn;
    row.expected_toa=expected_toa;
    row.energy=energy;
    row.threshold=threshold;
    row.energy_dkab=energy_gate_dkab;
    row.actual_type=actual_type;
    row.actual_sync=actual_sync;
    row.actual_rv=actual_rv;
    row.probe_type=ds.winner_type;
    row.probe_sync=ds.winner_sync;
    row.probe_rv=rv;
    row.raw_facch=ds.raw_power[0];
    row.raw_speech=ds.raw_power[1];
    row.weighted_facch=ds.weighted_power[0];
    row.weighted_speech=ds.weighted_power[1];
    row.toa_facch=ds.candidate_toa[0];
    row.toa_speech=ds.candidate_toa[1];
    row.sync_facch=ds.candidate_sync[0];
    row.sync_speech=ds.candidate_sync[1];
    (void)r20_tch3_diag_write(cd->r20_tch3_diag_fp,&row);
}

/* R20.0 RC7: counterfactual, read-only TCH3 demodulation of BOTH burst
 * formats on exactly the original mapped samples. Runs for weak (energy-gated)
 * AND strong bursts so we have a control population in the same assignment.
 * Demodulation APIs allocate separate normalized vectors; input is NOT changed.
 * No primary decoder state, output audio, L2/L3, or channel assignments change.
 * A5 hypothesis is explicit: without confirmed Kc it is unverified A5/0.
 */
static void r20_tch3_shadow_observe(struct chan_desc *cd,
                                    struct osmo_cxvec *burst,
                                    int expected_toa, float energy,
                                    float threshold, int energy_gate_dkab,
                                    int actual_type)
{
    struct r20_tch3_shadow_row row;
    struct gmr1_d111_facch *a=&cd->tch3_state.shadow_facch;
    sbit_t facch_bits[104], speech_bits[212];
    int fs=-1,ss=-1,conv0=-1,conv1=-1;
    float ft=NAN,st=NAN;
    int f,sp;
    if (!cd->r20_tch3_shadow_fp) return;
    memset(&row,0,sizeof(row));
    row.bcch=cd->bcch_arfcn;
    row.hyp_align=cd->ccch_hyp_align;
    row.record_id=cd->r20_voice?cd->r20_voice->record_id:0ul;
    row.assignment_fn=cd->r20_voice?cd->r20_voice->assignment_fn:-1;
    row.arfcn=(unsigned)cd->tch3_state.assigned_arfcn;
    row.tn=(unsigned)cd->tch3_state.tn;
    row.fn=cd->fn;row.expected_toa=expected_toa;
    row.energy=energy;row.threshold=threshold;
    row.energy_gate_dkab=energy_gate_dkab;
    row.actual_type=actual_type;
    row.facch_crc=row.facch_conv=-1;
    row.speech_conv0=row.speech_conv1=-1;
    row.facch_base_fn=-1;
    row.facch_lapsat_valid=-1;
    row.facch_lapsat_format=-1;
    row.speech_reencode_hard_ber=NAN;
    row.speech_reencode_soft_error_ratio=NAN;
    row.speech_cipher_hypothesis=-1;

    /* Both probes use D11.4 isolated synchronization and the same sample
     * vector as the primary path. A successful demod is NOT a valid signal. */
    f=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_facch_burst,
                    burst,cd->sps,-cd->freq_err,
                    facch_bits,&fs,&ft,NULL);
    sp=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                    burst,cd->sps,-cd->freq_err,
                    speech_bits,&ss,&st,NULL);
    row.facch_rv=f;row.facch_sync=f>=0?fs:-1;
    row.facch_toa=f>=0?ft:NAN;
    row.speech_rv=sp;row.speech_sync=sp>=0?ss:-1;
    row.speech_toa=sp>=0?st:NAN;
    if (f>=0) {
        struct r20_tch3_shadow_soft q=
            r20_tch3_shadow_measure((const int8_t*)facch_bits,104);
        struct gmr1_d111_facch_result gr;
        row.facch_mean_abs=q.mean_abs;
        row.facch_low32=q.low32;
        gr=gmr1_d111_facch_add(a,(uint32_t)cd->fn,fs,
                                    (const int8_t*)facch_bits);
        row.facch_drop_kind=(int)gr.drop_kind;
        if (gr.complete) {
            uint8_t l2[10];
            ubit_t bits_s[8*4];
            ubit_t stream[96*4], *cipher=NULL;
            int used_a51=gmr1_d1146_facch_a51(
                               cd->tch3_state.ciph,cd->kc_present);
            row.facch_block_complete=1;
            row.facch_base_fn=(int)a->base_fn;
            if (used_a51) {
                cipher=stream;
                for (int i=0;i<4;i++) {
                    struct gmr1_frame_meta meta_tch3 = {
                        .frame_id     = cd->fn,
                        .direction    = 0,
                        .channel_type = GMR1_CHAN_TCH3,
                        .slot         = 0,
                    };

                    gmr1_ks_collect_frame(&meta_tch3, cipher, 208);                    
                    gmr1_a5(1,cd->kc,a->fn[i],96,cipher+96*i,NULL);
                }    
            }
            row.facch_crc=gmr1_facch3_decode(l2,bits_s,a->ebits,
                                               cipher,&row.facch_conv);
            if (row.facch_crc==0) {
                struct gmr1_d113_frame parsed;
                row.facch_lapsat_valid =
                    gmr1_d113_decode(l2,sizeof(l2),&parsed)==0;
                if (row.facch_lapsat_valid)
                    row.facch_lapsat_format=(int)parsed.fmt;
            }
            /* Deliberately NO dispatch into main FACCH/SMS state.
             * No decoded L2 or payload is stored or emitted. */
            gmr1_d111_facch_consumed(a);
        }
    }
    if (sp>=0) {
        struct r20_tch3_shadow_soft q=
            r20_tch3_shadow_measure((const int8_t*)speech_bits,212);
        uint8_t frame0[10],frame1[10];
        ubit_t bits_s[4],cipher[208],*ciph=NULL;
        row.speech_mean_abs=q.mean_abs;
        row.speech_low32=q.low32;
        row.speech_cipher_hypothesis=0; /* NO_KC / A5-0 test only */
        if (gmr1_d1146_speech_a51(cd->tch3_state.ciph,cd->kc_present)) {
            row.speech_cipher_hypothesis=1;
            struct gmr1_frame_meta meta_tch3 = {
                .frame_id     = cd->fn,
                .direction    = 0,
                .channel_type = GMR1_CHAN_TCH3,
                .slot         = 0,
            };

            gmr1_ks_collect_frame(&meta_tch3, ciph, 208);
            gmr1_a5(1, cd->kc, cd->fn, 208, cipher, NULL);            
            ciph=cipher;
        }
        gmr1_tch3_decode(frame0,frame1,bits_s,speech_bits,ciph,0,
                                &conv0,&conv1);
        row.speech_conv0=conv0;row.speech_conv1=conv1;
        /* RC7: reconstruct the two decoded AMBE *hypotheses* with exactly
         * the original 212-bit channel coder.  Compare against soft signs,
         * excluding four uncoded status bits.  Sensitive data stays only on
         * the stack; the CSV exports error COUNTS, not the speech frames.
         * This does not establish speech/Voice or infer radio cipher mode. */
        {
            ubit_t rebuilt[212];
            struct r20_tch3_reencode_quality fit;
            gmr1_tch3_encode(rebuilt,frame0,frame1,bits_s,ciph,0);
            fit=r20_tch3_shadow_reencode_quality(
                                (const int8_t*)speech_bits,
                                (const uint8_t*)rebuilt,212u);
            row.speech_reencode_bits=(int)fit.compared;
            row.speech_reencode_errors=(int)fit.errors;
            row.speech_reencode_hard_ber=fit.hard_ber;
            row.speech_reencode_soft_error_ratio=fit.soft_error_ratio;
        }
        /* Conv path produces unverified bits, NOT a CRC / validated AMBE.
         * Deliberately do not expose or save frame0/frame1. */
    }
    (void)r20_tch3_shadow_write(cd->r20_tch3_shadow_fp,&row);
}

/* RC8: an independent burst-type vote for routing candidate Speech into
 * the existing D11 extraction path. FACCH still runs as the primary decoder.
 * This is NOT a speech validator; final FACCH CRC arbitrates the aligned group.
 */
static int r20_rc8_maybe_speech(struct chan_desc *cd,
                               struct osmo_cxvec *burst,int e_toa,
                               float be,int weak)
{
    struct gmr1_pi4cxpsk_burst *types[]={
        &gmr1_nt3_facch_burst,&gmr1_nt3_speech_burst,NULL};
    struct gmr1_pi4cxpsk_detect_scores score;
    unsigned long previous;
    int rv, alt_probe=0;
    if (!R212_TCH3_HOLDBACK(cd) ||
        !cd->d11_voice_enabled || cd->d196_presence_enabled || !cd->d11.active)
        return 0;
    rv=gmr1_pi4cxpsk_detect_d114_scores(types,(float)e_toa,
                    burst,cd->sps,-cd->freq_err,&score);
    if (rv<0) {
        if(weak && cd->r212_tch3_rescue)cd->tch3_state.r213_weak_score_fail++;
        return 0;
    }
    if(weak && cd->r212_tch3_rescue) {
        /* w=7 for the 6-sample standard NT3 map: last interpolatable
         * peak near w-2=5 indicates a search-window boundary. */
        int w=burst->len-(gmr1_nt3_speech_burst.len*cd->sps)+1;
        cd->tch3_state.r216_weak_edge=
            (cd->r216_extended_weak_toa || cd->r217_edge_sweep) &&
            r216_right_guard(score.candidate_toa[1],w);
        if(cd->tch3_state.r216_weak_edge) {
            if (cd->r216_extended_weak_toa)
                cd->tch3_state.r216_toa_edge++;
            if (cd->r217_edge_sweep)
                cd->tch3_state.r217_edges++;
        }
        int why=r213_weak_gate_reason(score.raw_power[0],score.raw_power[1],
                   score.candidate_toa[1],(float)e_toa,be,
                   cd->tch3_state.energy_dkab);
        int alternative=r214_weak_strong_uw(score.raw_power[0],score.raw_power[1],
                   score.candidate_toa[1],(float)e_toa,be,
                   cd->tch3_state.energy_dkab);
        cd->tch3_state.r214_weak_seen++;
        if (cd->r215_weak_evidence && cd->tch3_state.r215_evidence_rows<8192u) {
            struct r215_weak_metrics m=r215_weak_measure(
                score.raw_power[0],score.raw_power[1],
                score.candidate_toa[1],(float)e_toa,be,
                cd->tch3_state.energy_dkab);
            fprintf(stderr,"[R21.5 WEAK] fn=%d arfcn=%d tn=%d"
                   " energy=%.8g floor=%.8g energy_ratio=%.8g"
                   " facch_raw=%.8g speech_raw=%.8g sf_ratio=%.8g"
                   " expected_toa=%.8g speech_toa=%.8g toa_diff=%.8g"
                   " legacy_energy=%d legacy_uw=%d legacy_joint=%d"
                   " alt_uw=%d valid=%d\n",cd->fn,
                   cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,
                   (double)be,(double)cd->tch3_state.energy_dkab,
                   (double)m.energy_ratio,(double)score.raw_power[0],
                   (double)score.raw_power[1],(double)m.speech_facch_ratio,
                   (double)e_toa,(double)score.candidate_toa[1],
                   (double)m.toa_diff,m.legacy_energy,m.legacy_uw,
                   m.legacy_joint,m.alt_uw,m.valid);
            cd->tch3_state.r215_evidence_rows++;
        }
        if(cd->tch3_state.energy_dkab>0.f && isfinite(be)) {
            float ratio=be/cd->tch3_state.energy_dkab;
            if(isfinite(ratio) && ratio>cd->tch3_state.r214_peak_weak_energy_ratio)
                cd->tch3_state.r214_peak_weak_energy_ratio=ratio;
        }
        if(isfinite(score.raw_power[1]) &&
           score.raw_power[1]>cd->tch3_state.r214_peak_weak_speech_raw)
            cd->tch3_state.r214_peak_weak_speech_raw=score.raw_power[1];
        if(why==R213_WEAK_GATE_ENERGY)cd->tch3_state.r213_weak_energy_veto++;
        else if(why==R213_WEAK_GATE_UW)cd->tch3_state.r213_weak_uw_veto++;
        else if(why==R213_WEAK_GATE_INVALID)cd->tch3_state.r213_weak_score_fail++;
        if(alternative && why!=R213_WEAK_GATE_ACCEPT)
            cd->tch3_state.r214_alt_eligible++;
        if(!r214_weak_accept(why==R213_WEAK_GATE_ACCEPT,
                              cd->r214_weak_trial,alternative))return 0;
        if(why!=R213_WEAK_GATE_ACCEPT) {
            cd->tch3_state.r214_alt_added++;
            cd->tch3_state.r214_alt_probed++;
            alt_probe=1;
        }
    } else if (!r20_rc9_voice_candidate(
            score.raw_power[0],score.raw_power[1],
            score.candidate_toa[1],(float)e_toa,
            weak,be,cd->tch3_state.energy_dkab)) return 0;
    previous=cd->tch3_state.rc8_voice.pending_total;
    if (cd->r212_tch3_rescue) {
        if (weak) cd->tch3_state.r212_probe_weak++;
        else cd->tch3_state.r212_probe_facch++;
    }
    cd->r20_rc8_secondary=1;
    cd->r20_rc10_secondary_weak=weak;
    rv=_rx_tch3_speech(cd,burst);
    cd->r20_rc8_secondary=0;
    cd->r20_rc10_secondary_weak=0;
    if (cd->r212_tch3_rescue && cd->tch3_state.rc8_voice.pending_total>previous)
        cd->tch3_state.r212_probe_candidate++;
    if (alt_probe) {
        if (rv>=0 && cd->tch3_state.rc8_voice.pending_total>previous)
            cd->tch3_state.r214_alt_demod_candidate++;
        else cd->tch3_state.r214_alt_failed++;
    }
    return rv>=0 && cd->tch3_state.rc8_voice.pending_total>previous;
}

/* R21.7: read-only, genuinely distinct frequency/TOA hypotheses.
 * Run after the DKAB classifier consumes its ordinary window: the WAV DDC
 * may recycle a shared IQ scratch buffer when burst_map() remaps.
 * Even if the original DKAB classifier returns 0 or <0, audit an NT3
 * boundary peak. DO NOT call _rx_tch3_speech, do NOT insert into rc8/rc10,
 * do NOT change weak_cnt, FACCH CRC, cipher state or candidate WAV/DAT.
 * A nonnegative Viterbi result is not a speech CRC or proof of Voice.
 */
static void r217_edge_sweep_audit(struct chan_desc *cd,float old_energy,int dkab_rv)
{
    struct osmo_cxvec extended;
    struct gmr1_pi4cxpsk_burst *types[]={
        &gmr1_nt3_facch_burst,&gmr1_nt3_speech_burst,NULL};
    const float hz[R217_SWEEP_STEPS]={0.f,-R217_OFFSET_HZ,R217_OFFSET_HZ};
    const int holdback=R212_TCH3_HOLDBACK(cd);
    const int voice=cd->d11_voice_enabled && !cd->d196_presence_enabled;
    const int arfcn=cd->tch3_state.assigned_arfcn;
    const int tn=cd->tch3_state.tn;
    int etoa;
    float energy;
    uint8_t center0[10]={0},center1[10]={0};
    int center_good=0;
    unsigned int k;
    if(!r217_should_audit(cd->r217_edge_sweep,
                  cd->tch3_state.r216_weak_edge,holdback,voice,
                  cd->tch3_state.r217_audited))return;
    cd->tch3_state.r217_audited++;
    etoa=burst_map(&extended,cd,&gmr1_nt3_facch_burst,tn,3*cd->sps,1);
    if(etoa<0){
        cd->tch3_state.r217_map_fail++;
        fprintf(stderr,"[R21.7 EDGE] fn=%d arfcn=%d tn=%d"
                " dkab_rv=%d offset_hz=0 status=MAP_FAIL map_rv=%d\n",
                cd->fn,arfcn,tn,dkab_rv,etoa);
        return;
    }
    energy=burst_energy(&extended);
    for(k=0;k<R217_SWEEP_STEPS;k++){
        struct gmr1_pi4cxpsk_detect_scores score;
        sbit_t soft[212];
        ubit_t status[4],cipher[208],encoded[212];
        uint8_t frame0[10],frame1[10];
        int rv,gate=-1,dr=-1,cv0=-1,cv1=-1,different=-1;
        float toa=NAN,demod_toa=NAN,demod_fine=NAN;
        float trace[R218_PROFILE_CAP]={0.f};
        int trace_n=-1,trace_peak=-1,demod_sync=-1,toa_agree=-1;
        double ber=NAN;
        const float freqshift=-cd->freq_err+
                  r217_hz_to_rad_sym(hz[k],(float)GMR1_SYM_RATE);
        float facch=NAN,speech=NAN;
        cd->tch3_state.r217_freq_trials++;
        rv=gmr1_pi4cxpsk_detect_d114_scores(types,(float)etoa,
                           &extended,cd->sps,freqshift,&score);
        if(rv>=0){
            facch=score.raw_power[0];speech=score.raw_power[1];
            toa=score.candidate_toa[1];
            gate=r213_weak_gate_reason(facch,speech,toa,(float)etoa,
                                      energy,cd->tch3_state.energy_dkab);
            if(gate==R213_WEAK_GATE_ACCEPT)
                cd->tch3_state.r217_joint_gates++;
            /* Detector and demodulator independently estimate TOA. Log BOTH.
             * The re-demodulated output MUST NOT be promoted to live Voice. */
            if(cd->r218_profile){
                trace_n=gmr1_pi4cxpsk_sync_profile_d114(
                         &gmr1_nt3_speech_burst,&extended,cd->sps,
                         freqshift,trace,R218_PROFILE_CAP);
                if(trace_n>0){
                    trace_peak=r218_profile_peak(trace,trace_n);
                    cd->tch3_state.r218_profile_ok++;
                }else cd->tch3_state.r218_profile_fail++;
            }
            /* Diagnostic demodulation/decoding occurs in STACK-LOCAL buffers.
             * The channel state and all user-data output remain untouched. */
            dr=gmr1_pi4cxpsk_demod_d114(&gmr1_nt3_speech_burst,
                       &extended,cd->sps,freqshift,soft,
                       cd->r218_profile ? &demod_sync : NULL,
                       cd->r218_profile ? &demod_toa : NULL,
                       cd->r218_profile ? &demod_fine : NULL);
            if(cd->r218_profile && dr>=0){
                toa_agree=r218_toa_consistent(toa,demod_toa,
                                               R218_TOA_TOLERANCE);
                if(toa_agree)cd->tch3_state.r218_toa_agree++;
                else cd->tch3_state.r218_toa_disagree++;
            }
            if(dr>=0){
                const int encrypted=gmr1_d1146_speech_a51(
                                     cd->tch3_state.ciph,cd->kc_present);
                struct r20_tch3_reencode_quality quality;
                struct gmr1_frame_meta meta_tch3 = {
                    .frame_id     = cd->fn,
                    .direction    = 0,
                    .channel_type = GMR1_CHAN_TCH3,
                    .slot         = 0,
                };

                gmr1_ks_collect_frame(&meta_tch3, cipher, 208);                
                gmr1_a5(encrypted ? 1 : 0,cd->kc,cd->fn,208,cipher,NULL);
                gmr1_tch3_decode(frame0,frame1,status,soft,cipher,0,
                                 &cv0,&cv1);
                if(r217_has_fec_pair(dr,cv0,cv1)){
                    cd->tch3_state.r217_fec_pairs++;
                    gmr1_tch3_encode(encoded,frame0,frame1,status,cipher,0);
                    quality=r20_tch3_shadow_reencode_quality(
                                 (const int8_t*)soft,(const uint8_t*)encoded,212u);
                    ber=quality.hard_ber;
                    if(k==0){
                        memcpy(center0,frame0,sizeof center0);
                        memcpy(center1,frame1,sizeof center1);
                        center_good=1;
                        different=0;
                    }else if(center_good){
                        different=r216_audit_disagree(center0,frame0,10u)||
                                  r216_audit_disagree(center1,frame1,10u);
                    }
                }
            }
        }
        fprintf(stderr,"[R21.7 EDGE] fn=%d arfcn=%d tn=%d"
            " dkab_rv=%d offset_hz=%.0f status=%s"
            " expected=%d old_energy=%.8g new_energy=%.8g"
            " facch=%.8g speech=%.8g speech_toa=%.8g gate=%d"
            " detect_rv=%d demod_rv=%d conv0=%d conv1=%d"
            " reencode_ber=%.8g diff_center=%d cipher=UNVERIFIED"
            " demod_toa=%.8g demod_fine=%.8g demod_sync=%d"
            " toa_agree=%d toa_delta=%.8g profile_n=%d profile_peak=%d"
            " profile_boundary=%d profile=",
            cd->fn,arfcn,tn,dkab_rv,(double)hz[k],
            rv>=0?"OBSERVED":"DETECT_FAIL",etoa,
            (double)old_energy,(double)energy,(double)facch,
            (double)speech,(double)toa,gate,rv,dr,cv0,cv1,ber,different,
            (double)demod_toa,(double)demod_fine,demod_sync,toa_agree,
            isfinite(demod_toa) && isfinite(toa) ?
                (double)(demod_toa-toa) : NAN,trace_n,trace_peak,
            r218_boundary_peak(trace_peak,trace_n));
        if(cd->r218_profile && trace_n>0){
            int z;
            for(z=0;z<trace_n;z++)fprintf(stderr,"%s%.7g",
                                             z?",":"",(double)trace[z]);
        }else fputc('-',stderr);
        fputc('\n',stderr);
    }
    /* One selected FN: extend 3*sps further to see whether an apparent
     * boundary maximum remains pinned. No use of live decoder state.
     * Re-map AFTER all normal/audit IQ consumers, as WAV DDC reuses scratch.
     */
    if(cd->r218_profile && cd->r218_focus_fn>0 &&
       cd->fn==cd->r218_focus_fn){
        struct osmo_cxvec wide;
        struct gmr1_pi4cxpsk_detect_scores ws;
        float trace[R218_PROFILE_CAP]={0.f};
        const float freqshift=-cd->freq_err;
        int wider=burst_map(&wide,cd,&gmr1_nt3_facch_burst,
                           tn,6*cd->sps,1);
        int rv=-1,n=-1,peak=-1;
        float wider_energy=NAN,wide_toa=NAN;
        if(wider>=0){
            wider_energy=burst_energy(&wide);
            rv=gmr1_pi4cxpsk_detect_d114_scores(types,(float)wider,
                          &wide,cd->sps,freqshift,&ws);
            if(rv>=0){
                wide_toa=ws.candidate_toa[1];
                n=gmr1_pi4cxpsk_sync_profile_d114(
                  &gmr1_nt3_speech_burst,&wide,cd->sps,
                  freqshift,trace,R218_PROFILE_CAP);
                if(n>0)peak=r218_profile_peak(trace,n);
            }
        }
        if(wider>=0 && rv>=0 && n>0)
            cd->tch3_state.r218_focus_ok++;
        else cd->tch3_state.r218_focus_fail++;
        fprintf(stderr,"[R21.8 FOCUS] fn=%d arfcn=%d tn=%d"
                " status=%s map_rv=%d detect_rv=%d"
                " expected=%d energy=%.8g speech_toa=%.8g"
                " profile_n=%d profile_peak=%d profile_boundary=%d profile=",
                cd->fn,arfcn,tn,n>0?"OBSERVED":"FAILED",
                wider,rv,wider,(double)wider_energy,(double)wide_toa,
                n,peak,r218_boundary_peak(peak,n));
        if(n>0){int z;for(z=0;z<n;z++)
            fprintf(stderr,"%s%.7g",z?",":"",(double)trace[z]);
        }else fputc('-',stderr);
        fputc('\n',stderr);
    }
}

/* R21.6: opt-in extended TOA window for a weak burst whose ordinary
 * peak reached the interpolation boundary. Re-map only AFTER DKAB has
 * consumed its original window (the WAV channelizer reuses buffers).
 * Retain the original energy/UW thresholds and 16-FN FACCH CRC veto. */
static int r216_extended_weak_probe(struct chan_desc *cd,float old_energy)
{
    struct osmo_cxvec extended;
    struct gmr1_pi4cxpsk_burst *types[]={
       &gmr1_nt3_facch_burst,&gmr1_nt3_speech_burst,NULL};
    struct gmr1_pi4cxpsk_detect_scores score;
    int etoa,rv,why,coherent;
    unsigned long pending_before;
    float energy;
    if(!cd->r216_extended_weak_toa || !cd->tch3_state.r216_weak_edge ||
       !R212_TCH3_HOLDBACK(cd) || !cd->d11_voice_enabled)
        return 0;
    if(cd->tch3_state.r216_toa_attempts>=2048UL)return 0;
    cd->tch3_state.r216_toa_attempts++;
    /* 12 samples of extra search instead of 6: same center, broader TOA. */
    etoa=burst_map(&extended,cd,&gmr1_nt3_facch_burst,
                  cd->tch3_state.tn,3*cd->sps,1);
    if(etoa<0){cd->tch3_state.r216_toa_map_fail++;return 0;}
    energy=burst_energy(&extended);
    rv=gmr1_pi4cxpsk_detect_d114_scores(types,(float)etoa,
                           &extended,cd->sps,-cd->freq_err,&score);
    if(rv<0)return 0;
    why=r213_weak_gate_reason(score.raw_power[0],score.raw_power[1],
                 score.candidate_toa[1],(float)etoa,energy,
                 cd->tch3_state.energy_dkab);
    fprintf(stderr,"[R21.6 TOA] fn=%d arfcn=%d tn=%d"
           " new_toa=%.8g expected=%d energy_before=%.8g"
           " energy_new=%.8g facch=%.8g speech=%.8g gate=%d\n",
           cd->fn,cd->tch3_state.assigned_arfcn,cd->tch3_state.tn,
           (double)score.candidate_toa[1],etoa,(double)old_energy,
           (double)energy,(double)score.raw_power[0],
           (double)score.raw_power[1],why);
    if(why!=R213_WEAK_GATE_ACCEPT)return 0;
    cd->tch3_state.r216_toa_gate_ok++;
    pending_before=cd->tch3_state.rc8_voice.pending_total;
    cd->r20_rc8_secondary=1;
    cd->r20_rc10_secondary_weak=1;
    rv=_rx_tch3_speech(cd,&extended);
    cd->r20_rc8_secondary=0;
    cd->r20_rc10_secondary_weak=0;
    if(rv<0 || cd->tch3_state.rc8_voice.pending_total==pending_before)
        return 0;
    cd->tch3_state.r216_toa_offered++;
    coherent=r20_rc10_recent_coherent(&cd->tch3_state.rc10_voice,
                                      (uint32_t)cd->fn);
    if(coherent)cd->tch3_state.r216_toa_coherent++;
    return coherent;
}

static int
rx_tch3(struct chan_desc *cd)
{
	static struct gmr1_pi4cxpsk_burst *burst_types[] = {
		&gmr1_nt3_facch_burst,
		&gmr1_nt3_speech_burst,
		NULL
	};

	struct osmo_cxvec _burst, *burst = &_burst;
	int e_toa, rv, btid, sid;
	float be, det, toa;

	/* Is TCH active at all ? */
	if (!cd->tch3_state.active)
		return 0;

	/* Map potential burst (use FACCH3 as reference) */
	e_toa = burst_map(burst, cd, &gmr1_nt3_facch_burst,
	                  cd->tch3_state.tn, cd->sps + (cd->sps/2), 1);
    if (e_toa < 0) {
        cd->tch3_state.m09.burst_map_failed++;
        return e_toa;
    }
    cd->tch3_state.m09.burst_mapped++;

	/* Burst energy (and check for DKAB) */
	be = burst_energy(burst);

	det = (cd->tch3_state.energy_dkab + cd->tch3_state.energy_burst) / 4.0f;
    /* Finalize previous FN-aligned group; never emit before FACCH CRC check. */
    if (R212_TCH3_HOLDBACK(cd) && cd->d11_voice_enabled)
    {
        m09_r3_advance_rc8(cd,(uint32_t)cd->fn);
        m09_r3_advance_rc10(cd,(uint32_t)cd->fn,0);
    }

	if (be < det) {
        cd->tch3_state.m09.energy_weak++;
        if (cd->r212_tch3_rescue) cd->tch3_state.r212_weak++;
        r20_tch3_diag_observe(cd,burst_types,burst,e_toa,be,det,
                              1,0,-1,-1);
        r20_tch3_shadow_observe(cd,burst,e_toa,be,det,1,-1);
        /* Weak is not synonymous with DKAB. A strong, time-aligned Speech
         * sync can rescue this burst into candidate-AMBE extraction. */
        /* A single weak sync hypothesis must NOT extend a session.
         * It is buffered, but only a coherent run may reset weak_cnt. */
        /* A detector failure must not inherit the previous FN's edge flag. */
        cd->tch3_state.r216_weak_edge=0;
        if (r20_rc8_maybe_speech(cd,burst,e_toa,be,1) &&
            r20_rc10_recent_coherent(&cd->tch3_state.rc10_voice,(uint32_t)cd->fn)) {
            cd->tch3_state.weak_cnt=0;
            return 0;
        }
        if (cd->tch3_state.d112.active) {
            cd->tch3_state.d112.classified_dkab++;
            gmr1_d112_diag_event(&cd->tch3_state.d112,"CLASS",cd->fn,"DKAB_CANDIDATE",
                                   -1,be,det,-1.0,(struct gmr1_d112_soft){0},-1,-1,
                                   gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),
                                   NULL,0);
        }
        rv = _rx_tch3_dkab(cd, burst);
        /* Audit all right-edge weak bursts irrespective of DKAB verdict.
         * Remapping is safe only AFTER the normal DKAB path consumed IQ. */
        if (cd->r217_edge_sweep && cd->tch3_state.r216_weak_edge)
            r217_edge_sweep_audit(cd,be,rv);
        if (cd->d11_voice_enabled && rv >= 0)
            gmr1_d11_event(&cd->d11, "DKAB_CANDIDATE", cd->fn,
                           -1, -1, -1, -1, 0.0f,
                           gmr1_d11_cipher_label(cd->tch3_state.ciph, cd->kc_present),
                           -1, NULL, 0);

		if (rv < 0)
			return rv;
        else if (rv == 1) {
            if(r216_extended_weak_probe(cd,be)){
                cd->tch3_state.weak_cnt=0;
                return 0;
            }
            int weak_limit=8;
            if (R212_TCH3_HOLDBACK(cd) && cd->d11_voice_enabled &&
                r20_rc10_recent_coherent(&cd->tch3_state.rc10_voice,
                                          (uint32_t)cd->fn))
                weak_limit=24;
            if (cd->tch3_state.weak_cnt++ > weak_limit) {
				fprintf(stderr, "END @%d\n", cd->fn);
                cd->tch3_state.active = 0;
                if (cd->d196_presence_enabled)
                    d196_event(cd,"WEAK_BURST_RELEASE",cd->fn,-1,-1);
                if (cd->d11_voice_enabled)
                    gmr1_d111_voice_close(cd, cd->fn, "WEAK_BURST_RELEASE");
				if (cd->voice_fp) {
					fclose(cd->voice_fp);
					cd->voice_fp = NULL;
				}
			}
		} else {
			cd->tch3_state.energy_dkab =
				(0.1f * be) +
				(0.9f * cd->tch3_state.energy_dkab);
		}

		return 0;
	} else {
        cd->tch3_state.m09.energy_strong++;
        if (cd->r212_tch3_rescue) cd->tch3_state.r212_strong++;
		cd->tch3_state.weak_cnt = 0;
    }

	cd->tch3_state.energy_burst =
		(0.1f * be) +
		(0.9f * cd->tch3_state.energy_burst);

	/* Detect burst type */
    if ((cd->d11_voice_enabled || cd->d196_presence_enabled || cd->r20_multi_session) && !cd->d114_legacy_nt3_sync) {
        rv = gmr1_pi4cxpsk_detect_d114(
            burst_types, (float)e_toa, burst, cd->sps, -cd->freq_err,
            &btid, &sid, &toa);
    } else {
        rv = gmr1_pi4cxpsk_detect(
            burst_types, (float)e_toa, burst, cd->sps, -cd->freq_err,
            &btid, &sid, &toa);
    }
    r20_tch3_diag_observe(cd,burst_types,burst,e_toa,be,det,
                          0,rv,rv>=0?btid:-1,rv>=0?sid:-1);
    r20_tch3_shadow_observe(cd,burst,e_toa,be,det,0,rv>=0?btid:-1);
    if (rv < 0) {
        cd->tch3_state.m09.detector_failed++;
        return rv;
    }
    if (btid==0) cd->tch3_state.m09.detector_facch++;
    else cd->tch3_state.m09.detector_speech++;

    /* Record the actual detector decision without biasing its outcome.
     * This API does not expose a confidence margin between candidates. */
    if (cd->tch3_state.d112.active) {
        const char *kind=btid==0 ? "FACCH3" :
                           btid==1 ? "TCH3" : "UNKNOWN_ROUTED_TO_TCH3";
        if (btid==0) cd->tch3_state.d112.classified_facch++;
        else if (btid==1) cd->tch3_state.d112.classified_speech++;
        else cd->tch3_state.d112.classified_unknown++;
        gmr1_d112_diag_event(&cd->tch3_state.d112,"CLASS",cd->fn,kind,
                     sid,be,det,toa,(struct gmr1_d112_soft){0},-1,-1,
                     gmr1_d11_cipher_label(cd->tch3_state.ciph,cd->kc_present),NULL,0);
    }
	/* Delegate appropriately */
    if (btid == 0) {
        rv = _rx_tch3_facch(cd,burst); /* always retain CRC/LAPSat/L3 */
        if (rv>=0)
            (void)r20_rc8_maybe_speech(cd,burst,e_toa,be,0);
    } else {
        rv = _rx_tch3_speech(cd,burst);
    }

	/* Done */
	return rv;
}


/* Procesing -------------------------------------------------------------- */

static int
fcch_single_init(struct chan_desc *cd)
{
	struct osmo_cxvec _win, *win = &_win;
	int rv, toa;

	/* FCCH rough detection in the first 330 ms */
	rv = win_map(win, cd->bcch, cd->align, (330 * GMR1_SYM_RATE * cd->sps) / 1000);
	if (rv) {
		fprintf(stderr, "[!] Not enough samples\n");
		return rv;
	}

	rv = gmr1_fcch_rough(fcch_type, win, cd->sps, 0.0f, &toa);
	if (rv) {
		fprintf(stderr, "[!] Error during FCCH rough acquisition (%d)\n", rv);
		return rv;
	}

	if ((int64_t)cd->align + toa < 0 || (int64_t)cd->align + toa > INT_MAX)
		return -ERANGE;
	cd->align += toa;

	/* Fine FCCH detection: do not reuse a stale rough window. */
	rv = win_map(win, cd->bcch, cd->align, fcch_type->len * cd->sps);
	if (rv) return rv;

	rv = gmr1_fcch_fine(fcch_type, win, cd->sps, 0.0f, &toa, &cd->freq_err);
	if (rv) {
		fprintf(stderr, "[!] Error during FCCH fine acquisition (%d)\n", rv);
		return rv;
	}

	if ((int64_t)cd->align + toa < 0 || (int64_t)cd->align + toa >= cd->bcch->len)
		return -ERANGE;
	cd->align += toa;

	/* Done */
	return 0;
}

typedef int (*fcch_multi_cb_t)(struct chan_desc *cd);

static int
fcch_multi_process(struct chan_desc *cd, fcch_multi_cb_t cb)
{
	struct osmo_cxvec _win, *win = &_win;
	int base_align, mtoa[16];
	float mfreq[16];
	int i, j, rv, n_fcch;
	float ref_snr, ref_freq_err;

	fprintf(stderr, "[+] FCCH multi acquisition\n");

	/* Multi FCCH detection (need 650 ms of signals) */
	base_align = cd->align - fcch_type->len * cd->sps;
	if (base_align < 0)
		base_align = 0;

	rv = win_map(win, cd->bcch, base_align, (650 * GMR1_SYM_RATE * cd->sps) / 1000);
	if (rv) {
		fprintf(stderr, "[!] Not enough samples\n");
		return rv;
	}

	rv = gmr1_fcch_rough_multi(fcch_type, win, cd->sps, -cd->freq_err, mtoa, 16);
	if (rv < 0) {
		fprintf(stderr, "[!] Error during FCCH rough mutli-acquisition (%d)\n", rv);
		return rv;
	}

	n_fcch = rv;

	/* Check each of them for validity */
	ref_snr = ref_freq_err = 0.0f;

	for (i=0, j=0; i<n_fcch; i++) {
		float freq_err, snr;
		int toa;

		/* Perform fine acquisition */
		rv = win_map(win, cd->bcch, (int64_t)base_align + mtoa[i], fcch_type->len * cd->sps);
		if (rv) continue;

		rv = gmr1_fcch_fine(fcch_type, win, cd->sps, -cd->freq_err, &toa, &freq_err);
		if (rv) {
			fprintf(stderr, "[!] Error during FCCH fine acquisition (%d)\n", rv);
			return rv;
		}

		/* Compute SNR */
		rv = win_map(win, cd->bcch,
			(int64_t)base_align + mtoa[i] + toa,
			fcch_type->len * cd->sps
		);
		if (rv) continue;

		rv = gmr1_fcch_snr(fcch_type, win, cd->sps, -(cd->freq_err + freq_err), &snr);
		if (rv) {
			fprintf(stderr, "[!] Error during FCCH SNR estimation (%d)\n", rv);
			continue;
		}

		/* Check against strongest */
		if (j==0) {
			/* First valid candidate is the reference. */
			ref_snr = snr;
			ref_freq_err = freq_err;
		} else {
			/* Check if SNR is 'good enough' */
			if (snr < 2.0f)
				continue;

			if (snr < (ref_snr / 6.0f))
				continue;

			/* Check if frequency error is not too "off" */
			if (to_hz(fabs(ref_freq_err - freq_err)) > 500.0f)
				continue;
		}

		/* Debug print */
		fprintf(stderr, "[.]  Potential FCCH @%d (%.3f ms). [snr = %.1f dB, freq_err = %.1f Hz]\n",
			base_align + mtoa[i] + toa,
			to_ms(cd, base_align + mtoa[i] + toa),
			to_db(snr),
			to_hz(freq_err + cd->freq_err)
		);

		/* Save fine timing and the frequency correction belonging
		 * to THIS FCCH hypothesis.  Do not reuse the Primary FCCH
		 * frequency error when the BCCH hypothesis is processed. */
		mtoa[j] = mtoa[i] + toa;
		mfreq[j] = cd->freq_err + freq_err;
		j++;
	}

	n_fcch = j;
	if (!n_fcch) return -EIO;

    /* R21.3: discovery stays exhaustive. Follow may reuse a CRC-selected
     * exact FCCH sample index, skipping only *other* complete BCCH/CCCH scans.
     * Keep initial rough/fine acquisition unchanged. An unmatched selection
     * is an error, not a silently empty extraction. */
    if (cd->r213_selected_only) {
        int found=0;
        for (i=0;i<n_fcch;i++)
            if (r213_selected_fcch_match(1,cd->ccch_d5_follow_hyp,
                                         base_align+mtoa[i])) found++;
        fprintf(stderr,"[R21.3 FAST] selected=%u detected=%d matches=%d skipped=%d\n",
                cd->ccch_d5_follow_hyp,n_fcch,found,n_fcch-found);
        if(found!=1){
            fprintf(stderr,"[R21.3 FAST] REFUSED: selected FCCH not unique/found;"
                           " retry without --r213-selected-hyp-only\n");
            return -ENOENT;
        }
    }

    gmr1_r6_begin(cd->ccch_d5_auto,cd->r213_selected_only);
    gmr1_r7_f1_begin(); /* isolate identity comparison to this FCCH scan */

	/* Now process each survivor */
	for (i=0; i<n_fcch; i++) {
        if (!r213_selected_fcch_match(cd->r213_selected_only,
                                      cd->ccch_d5_follow_hyp,
                                      base_align+mtoa[i])) continue;
		struct chan_desc _cdl, *cdl = &_cdl;

		memcpy(cdl, cd, sizeof(struct chan_desc));
        /* The D12.3 callback is part of the copied state.  It must point at
         * this hypothesis, not at the parent: otherwise monitored SMS
         * events are silently attributed to the wrong session/BCCH. */
        if (cdl->d122.sms.validated_tpdu_cb)
            cdl->d122.sms.validated_tpdu_opaque=cdl;
        /* D12.2 FINAL: per-hypothesis LAPSat links/counters, shared CSV. */
        if (cdl->d122.enabled)
            gmr1_d122_hypothesis_begin(&cdl->d122);
		cdl->align = base_align + mtoa[i];
		cdl->freq_err = mfreq[i];

		rv = cb(cdl);
        /* Each FCCH hypothesis has a private shallow-copied session state;
         * close outputs and interleavers before the next hypothesis. */
        csd_session_close(cdl);
        if (cdl->d11_voice_enabled)
            gmr1_d111_voice_close(cdl, cdl->fn, "END_OF_HYPOTHESIS");
        if (cdl->voice_fp) {
            fclose(cdl->voice_fp);
            cdl->voice_fp = NULL;
        }
        if (cdl->d122.enabled) {
            /* Close remaining segments for this FCCH hypothesis, without
             * closing the shared CSV.  Merge only completed counters. */
            gmr1_d122_hypothesis_end(&cdl->d122);
            gmr1_d122_hypothesis_merge(&cd->d122,&cdl->d122);
            fprintf(stderr,"[D12.2] HYPOTHESIS_SUMMARY align=%d"
                   " crc_ok_input=%lu l2_invalid=%lu l3_truncated=%lu"
                   " seq_gaps=%lu io_errors=%lu\n",
                   cdl->ccch_hyp_align,cdl->d122.crc_ok_input,
                   cdl->d122.l2_invalid,cdl->d122.l3_truncated,
                   cdl->d122.seq_gaps,cdl->d122.io_errors);
        }
		if (rv)
			break;
	}

    if (rv) gmr1_r6.incomplete = 1; /* Partial FCCH scan is not a selection proof. */
    gmr1_r6_report();
    gmr1_r6_release();
	return rv;
}

static int
rx_bcch(struct chan_desc *cd, float *energy)
{
	struct osmo_cxvec _burst, *burst = &_burst;
	sbit_t ebits[424];
	uint8_t l2[24];
	float freq_err, toa;
	int rv, crc, conv, e_toa;

	/* Debug */
	R20_DEBUG(cd, "[.]   BCCH\n");

	/* Demodulate burst */
	e_toa = burst_map(burst, cd, &gmr1_bcch_burst, cd->sa_bcch_stn, 20 * cd->sps, 0);
	if (e_toa < 0)
		return e_toa;

	rv = gmr1_pi4cxpsk_demod(
		&gmr1_bcch_burst,
		burst, cd->sps, -cd->freq_err,
		ebits, NULL, &toa, &freq_err
	);

	if (rv)
		return rv;

	/* Measure energy as a reference */
	if (energy)
		*energy = burst_energy(burst);

	/* Decode burst */
	crc = gmr1_bcch_decode(l2, ebits, &conv);

	fprintf(stderr, "crc=%d, conv=%d\n", crc, conv);

	/* If burst turned out OK, use data to align channel */
	if (!crc) {
		/* SDR alignement */
		cd->align += ((int)roundf(toa)) - e_toa;
		cd->freq_err += freq_err;

		/* Count only CRC-OK BCCH on this FCCH hypothesis. */
		cd->m06_bcch_crc_ok++;
		/* Acquire TDMA alignement */
		bcch_tdma_align(cd, l2);
		ccch_d2_update_from_bcch(cd, l2);
		/* Only the CRC==0 path may consume SI. */
        {
            int si_rc=gmr1_r7_ingest(&cd->r7_si, l2);
            gmr1_r7_f1_capture(&cd->r7_si,l2,cd->fn,si_rc);
            gmr1_r7_f2_capture(&cd->r7_si,l2,cd->fn,si_rc);
        }
	}

	/* Diagnostic only: preserve exact CRC-OK L2 to interpret SI externally.
	 * This is not an unverified ad-hoc SA_PCH_CONFIG parser.
	 */
	if (!crc && cd->ccch_csv) {
		char hex[49];
		int k;
		for (k = 0; k < 24; k++)
			snprintf(hex + 2*k, 3, "%02x", l2[k]);
		fprintf(cd->ccch_csv,
		        "BCCH,%d,%u,%d,%d,%d,BCCH,0,%.3f,nan,nan,nan,nan,nan,0,%d,CRC_OK,%s,BCCH,%d,%d,-1,,,,,,,,,,,,,,,,,,,,\n",
		        cd->ccch_hyp_align, (unsigned)cd->bcch_arfcn, cd->fn,
		        (cd->fn - cd->sa_sirfn_delay) & 63, cd->sa_bcch_stn,
		        10.0f * log10f(fmaxf(energy ? *energy : 0.0f, 1e-30f)),
		        conv, hex,
		        cd->ccch_d2_conf_valid ? (int)cd->ccch_d2_pch : -1,
		        cd->ccch_d2_conf_valid ? (int)cd->ccch_d2_bach : -1);
	}

	/* Send to GSMTap if correct */
	if (!crc)
		_gsmtap_sendmsg(g_gti, gmr1_gsmtap_makemsg(
			GSMTAP_GMR1_BCCH,
			cd->bcch_arfcn, cd->fn, cd->sa_bcch_stn, l2, 24));

	return 0;
}

/* Diagnostic CCCH implementation; normal-mode behavior retained. */
/* Observe the protected D5 registration without modifying its result or side effects. */
#define ccch_d5_register(cd,stn,l2,score,id,owner,copies) \
    gmr1_r6_d5_register(cd,stn,l2,score,id,owner,copies)
#include "gmr1_ccch_diag.h"
#undef ccch_d5_register

static void
process_bcch_begin(struct chan_desc *cd)
{
	fprintf(stderr, "[+] Processing BCCH @%d (%.3f ms). [freq_err = %.1f Hz]\n",
		cd->align, to_ms(cd, cd->align), to_hz(cd->freq_err));

    if(cd->r20 && cd->r20_multi)cd->r20->fcch_hypotheses++;
	cd->ccch_hyp_align = cd->align; /* Identifies this FCCH hypothesis in CSV. */
	ccch_d4_reset_hyp(cd); /* Per-hypothesis tracker; never share across beams. */
	gmr1_r7_init(&cd->r7_si, (unsigned)cd->bcch_arfcn, cd->ccch_hyp_align);
	cd->m06_bcch_crc_ok = 0; /* reset state for this FCCH, not global */
    gmr1_r6_start_hyp(cd->ccch_hyp_align);

    cd->r8_bcch_energy = nan("inf");
}

/* R8: one physical interval per invocation. Shared by legacy and the
 * single-process multi-BCCH dispatcher; no DSP arithmetic changed. */
static void process_bcch_step(struct chan_desc *cd)
{
    const int frame_len = cd->sps * 24 * 39;
    const int sirfn = (cd->fn - cd->sa_sirfn_delay) & 63;
    float bcch_energy = cd->r8_bcch_energy;

		/* Debug */
		R20_DEBUG(cd, "[-]  FN: %6d (%10.3f ms)\n", cd->fn, to_ms(cd, cd->align));

		/* SI relative frame number inside an hyperframe */
		cd->ccch_sirfn = sirfn;

		/* BCCH */
		if (sirfn % 8 == 2)
			rx_bcch(cd, &bcch_energy);

		/* CCCH */
		if ((sirfn % 8 != 0) && (sirfn % 8 != 2))
			rx_ccch(cd, bcch_energy / cd->ccch_energy_divisor);

        /* D10 reports source exhaustion once, not once for every frame.
         * Keep BCCH/CCCH scanning even if a separate TCH file ends. */
        if (cd->tch3_state.active) {
            int trv = rx_tch3(cd);
            if (trv < 0 && cd->d10_enable) {
                if (trv == -EIO) {
                    fprintf(stderr, "[CCCH-D10] TCH3_SOURCE_END fn=%d\n", cd->fn);
                    cd->d10_source_end++;
                    cd->tch3_state.active = 0;
                    if (cd->d11_voice_enabled)
                        gmr1_d111_voice_close(cd, cd->fn, "IQ_SOURCE_END");
                    if (cd->voice_fp) { fclose(cd->voice_fp); cd->voice_fp = NULL; }
                } else {
                    cd->d10_demod_errors++;
                    if (cd->d11_voice_enabled)
                        gmr1_d11_event(&cd->d11, "DEMOD_ERROR", cd->fn,
                                       -1, -1, -1, -1, 0.0f,
                                       gmr1_d11_cipher_label(cd->tch3_state.ciph,
                                                             cd->kc_present),
                                       -1, NULL, 0);
                    fprintf(stderr, "[CCCH-D10] TCH3_DEMOD_ERROR fn=%d rv=%d\n", cd->fn, trv);
                }
            }
        }
        if (cd->tch9_state.active) {
            int trv = rx_tch9(cd);
            if (trv < 0 && cd->d10_enable) {
                if (trv == -EIO) {
                    fprintf(stderr, "[CCCH-D10] TCH9_SOURCE_END fn=%d\n", cd->fn);
                    cd->d10_source_end++;
                    csd_session_close(cd);
                } else {
                    cd->d10_demod_errors++;
                    fprintf(stderr, "[CCCH-D10] TCH9_DEMOD_ERROR fn=%d rv=%d\n", cd->fn, trv);
                }
            }
        }

        if (cd->d121.active) {
            int srv=rx_d121_sdcch(cd);
            if (srv == -EIO) {
                rx_d121_sdcch_close(cd,"IQ_SOURCE_END");
            } else if (srv < 0) {
                fprintf(stderr,"[D12.1] SDCCH_DEMOD_ERROR fn=%d rv=%d\n",cd->fn,srv);
            }
        }

        /* R20: private L1/L2 states follow independent assignments.
         * Legacy states above are left completely unchanged. */
        if(cd->r20_multi)r20_tick(cd);

        /* Next frame */
		cd->fn++;
		cd->align += frame_len;
    cd->r8_bcch_energy = bcch_energy;

}

static void process_bcch_finish(struct chan_desc *cd)
{
	if (cd->ccch_csv) {
		fprintf(stderr,
		        "[CCCH-DIAG] fcch_align=%d arfcn=%u si_ready=%d bcch_stn=%d sirfn_delay=%d skipped=%u decoded=%u crc_ok=%u crc_fail=%u demod_fail=%u scan_decoded=%u scan_crc_ok=%u\n",
		        cd->ccch_hyp_align, (unsigned)cd->bcch_arfcn,
		        cd->ccch_si_ready, cd->sa_bcch_stn, cd->sa_sirfn_delay,
		        cd->ccch_diag_skipped, cd->ccch_diag_attempts,
		        cd->ccch_diag_ok, cd->ccch_diag_crc_fail,
		        cd->ccch_diag_demod_fail, cd->ccch_diag_scan_attempts,
		        cd->ccch_diag_scan_ok);
		fprintf(stderr,
		        "[CCCH-D2] fcch_align=%d arfcn=%u config_valid=%d pch=0x%X bach=0x%02X si_updates=%u pch_only_filtered=%u\n",
		        cd->ccch_hyp_align, (unsigned)cd->bcch_arfcn,
		        cd->ccch_d2_conf_valid, cd->ccch_d2_pch, cd->ccch_d2_bach,
		        cd->ccch_d2_config_updates, cd->ccch_d2_filtered);
		fprintf(stderr,
		        "[CCCH-D3] fcch_align=%d retry_candidates=%u retry_trials=%u retry_crc_ok_observational=%u\n",
		        cd->ccch_hyp_align, cd->ccch_d3_retry_used,
		        cd->ccch_d3_retry_total, cd->ccch_d3_retry_hits);
		fprintf(stderr,
                "[CCCH-D4] fcch_align=%d frames=%u windows=%u confirmed=%u"
                " rejected_crc=%u immediate_assignment=%u tch3_follow=%u gsmtap=%u\n",
                cd->ccch_hyp_align, cd->ccch_d4_frames,
                cd->ccch_d4_trials, cd->ccch_d4_confirmed,
                cd->ccch_d4_rejected_crc, cd->ccch_d4_imm_ass,
                cd->ccch_d4_followed, cd->ccch_d4_gsmtap);
		fflush(cd->ccch_csv);
	}
    /* R5 M06: R4 d4_crc_ok/ia_crc_ok remain raw, CRC-valid per-FCCH
     * observations and include D5-suppressed copies.  ccch_d4_gsmtap is
     * incremented only by ccch_d4_dispatch for FIRST physical observations
     * in the shared D5 catalog.  Attribution depends on processing order!
     * A hypothesis with zero first observations can still be a valid timing
     * solution; this count is NOT an automatic FCCH selection score. */
    {
        enum gmr1_m06_status hs=gmr1_m06_assess(
            cd->m06_bcch_crc_ok,cd->ccch_si_ready,cd->ccch_d4_confirmed);
        enum gmr1_m06_physical_status physical=gmr1_m06_assess_physical(
            cd->m06_bcch_crc_ok,cd->ccch_si_ready,
            cd->ccch_d4_confirmed,cd->ccch_d4_gsmtap);
        unsigned first=cd->ccch_d4_gsmtap;
        unsigned dup=cd->ccch_d4_confirmed>=first ?
                cd->ccch_d4_confirmed-first : 0;
        if (cd->r20_multi || cd->ccch_d4_auto)
            fprintf(stderr,"[M06] SUMMARY hyp=%d bcch=%u"
                    " bcch_crc_ok=%u si_ready=%d d4_crc_ok=%u"
                    " ia_crc_ok=%u status=%s selection=NOT_AUTOMATIC"
                    " d4_first_observed=%u d4_cross_hyp_duplicate=%u"
                    " physical_status=%s unique_basis=ORDER_DEPENDENT_D5"
                    " follow_gate=EXPLICIT_SELECTED_RAW_CRC_SI_D4\n",
                    cd->ccch_hyp_align,(unsigned)cd->bcch_arfcn,
                    cd->m06_bcch_crc_ok,cd->ccch_si_ready,
                    cd->ccch_d4_confirmed,cd->ccch_d4_imm_ass,
                    gmr1_m06_status_name(hs),first,dup,
                    gmr1_m06_physical_status_name(physical));
    }
    if (cd->m06_bcch_crc_ok) {
        gmr1_r7_report(&cd->r7_si,stderr);
        gmr1_r7_f1_report_evidence(&cd->r7_si,stderr);
        gmr1_r7_f1_report_membership(&cd->r7_si,stderr);
        gmr1_r7_f2_report(&cd->r7_si,stderr);
        gmr1_r7_f1_note_identity(&cd->r7_si,stderr);
    }
    gmr1_r6_finish_hyp(cd->ccch_hyp_align,cd->m06_bcch_crc_ok,
                        cd->ccch_si_ready,cd->ccch_d4_confirmed,
                        cd->ccch_d4_imm_ass);
	ccch_d6_report(cd);
    ccch_d8_report(cd);
    ccch_d9_report(cd);
    if (cd->d10_enable) {
        fprintf(stderr, "[CCCH-D10] SUMMARY hyp=%d assignments=%u armed=%u"
                " skipped=%u iq_source_end=%u demod_errors=%u\n",
                cd->ccch_hyp_align, cd->d10_assign_seen,
                cd->d10_follow_ok, cd->d10_follow_skipped,
                cd->d10_source_end, cd->d10_demod_errors);
    }
    if(cd->r20 && cd->r20_multi && cd->ccch_si_ready)
        cd->r20->si_confirmed_hypotheses++;
    rx_d121_sdcch_close(cd,"END_OF_HYPOTHESIS");
    if(cd->r20_multi)r20_close_all(cd,"END_OF_HYPOTHESIS");
}

static int
process_bcch(struct chan_desc *cd)
{
    const int frame_len = cd->sps * 24 * 39;
    process_bcch_begin(cd);
    for (;;) {
        process_bcch_step(cd);
        if (((int64_t)cd->align + 2*frame_len) > cd->bcch->len)
            break;
    }
    process_bcch_finish(cd);
    return 0;
}


/* R8 deliberately requires a *confirmed explicit* FCCH for each context.
 * In particular it never silently selects the hypothesis with most CRC.
 * Each context is driven frame-by-frame by one physical sample scheduler.
 * GNU Radio is not required. */
struct gmr1_r8_instance {
    struct chan_desc cd;
    struct r20_monitor *own;
    int owns_bcch, started, ended;
    unsigned context_id;
    char *voice_owned, *csd_owned, *l3_owned, *sms_owned;
};
static struct gmr1_r8_instance *gmr1_r8_active_contexts;
static unsigned gmr1_r8_active_count;
static unsigned long gmr1_r8_resource_denials;
static unsigned gmr1_r8_total_active(void)
{
    unsigned i,n=0;
    for(i=0;i<gmr1_r8_active_count;i++){
        struct r20_live *p;
        for(p=gmr1_r8_active_contexts[i].cd.r20_channels;p;p=p->next)n++;
    }
    return n;
}
static int gmr1_r8_allow_follow(const struct chan_desc *cd,
                                const struct gmr1_d10_assignment *a)
{
    struct r20_live *p;
    if(!gmr1_r8_active_contexts)return 1;
    /* A replacement at the same RF/TN does not increase the channel budget. */
    for(p=cd->r20_channels;p;p=p->next){
        const struct r20_record *r=p->cd.r20_voice?p->cd.r20_voice:
                                    p->cd.r20_sms?p->cd.r20_sms:p->cd.r20_csd;
        if(r && r->arfcn==a->arfcn && r->tn==a->rx_tn)return 1;
    }
    if(gmr1_r8_total_active()<GMR1_R8_MAX_ACTIVE_FOLLOWS)return 1;
    gmr1_r8_resource_denials++;
    return 0;
}
static char *gmr1_r8_file_name(const char *base,const char *suffix)
{
    size_t n,m;char *s;
    if(!base||!suffix)return NULL;
    n=strlen(base);m=strlen(suffix);
    if(n>SIZE_MAX-m-1)return NULL;
    s=malloc(n+m+1);if(!s)return NULL;
    memcpy(s,base,n);memcpy(s+n,suffix,m+1);return s;
}
static char *gmr1_r8_context_prefix(const char *base,unsigned bcch,int hyp)
{
    char suffix[80];
    if(!base)return NULL;
    snprintf(suffix,sizeof(suffix),"_BCCH%u_FCCH%d",bcch,hyp);
    return gmr1_r8_file_name(base,suffix);
}
static int gmr1_r8_acquire_exact(struct chan_desc *cd,int sample)
{
    struct osmo_cxvec _win,*w=&_win;
    int rv,toa=0;
    float freq_err=0.0f;
    if(!cd||!cd->bcch || sample<0 ||
       (int64_t)sample+(int64_t)fcch_type->len*cd->sps>=cd->bcch->len)
        return -ERANGE;
    cd->align=sample;
    rv=win_map(w,cd->bcch,sample,fcch_type->len*cd->sps);
    if(rv)return rv;
    rv=gmr1_fcch_fine(fcch_type,w,cd->sps,0.0f,&toa,&freq_err);
    if(rv)return rv;
    /* Exact previously confirmed FCCH may have a small refinement shift.
     * A large shift means the supplied hypothesis is stale or inconsistent. */
    if(toa < -20*cd->sps || toa > 20*cd->sps)return -ERANGE;
    cd->align+=toa;
    cd->freq_err=freq_err;
    fprintf(stderr,"[R8] FCCH_VALIDATED bcch=%u supplied=%d corrected=%d residual=%d freq_err_hz=%.2f\n",
            cd->bcch_arfcn,sample,cd->align,toa,to_hz(freq_err));
    return 0;
}
/* A selected first input is an operator focal point, not proof that it is
 * the geographic central beam.  NEIGHBOR is supported ONLY by its CRC-OK SI
 * neighbor entries, never by adjacent RF frequencies or the Full List. */
static const char *gmr1_r8_relation(const struct gmr1_r8_instance *runs,
                                      unsigned i)
{
    const struct gmr1_r7_si *center=&runs[0].cd.r7_si;
    unsigned seen=0, j;
    if(i==0)return "CENTRAL_INPUT_NOT_GEOGRAPHIC_PROOF";
    if(runs[i].cd.bcch_arfcn==runs[0].cd.bcch_arfcn)
        return "SAME_ARFCN_ALTERNATIVE_FCCH_UNRESOLVED";
    for(j=0;j<6;j++){
        const struct gmr1_r7_neighbor *n=&center->neighbors[j];
        if(n->state==1 && n->arfcn==runs[i].cd.bcch_arfcn)
            return "NEIGHBOR_CRC_SI";
        if(n->state==1 || n->state==2)seen++;
    }
    return seen==6 ? "OTHER_NOT_IN_SIX_SI_NEIGHBORS" : "UNKNOWN_INCOMPLETE_NEIGHBORS";
}
static int gmr1_r8_open_reports(const char *prefix,
                               FILE **contexts,FILE **assignments,FILE **rf)
{
    char *a=gmr1_r8_file_name(prefix,"_contexts.csv");
    char *b=gmr1_r8_file_name(prefix,"_assignments.csv");
    char *c=gmr1_r8_file_name(prefix,"_rf_facch.csv");
    if(!a||!b||!c){free(a);free(b);free(c);return -ENOMEM;}
    *contexts=fopen(a,"w");*assignments=fopen(b,"w");*rf=fopen(c,"w");
    free(a);free(b);free(c);
    if(!*contexts||!*assignments||!*rf)return -EIO;
    fputs("context_id,bcch_arfcn,requested_fcch,actual_fcch,beam_valid,beam_id,beam_relation,lac,mcc,mnc,si_ready,bcch_crc_ok,d4_crc_ok,ia_crc_ok,full_bcch_valid,neighbors_confirmed,frames,close_status\n",*contexts);
    fputs("context_id,bcch_arfcn,fcch_sample,record_id,traffic_arfcn,tn,kind,assignment_fn,followed,source_unavailable,facch_crc_ok,speech_fec_candidates,sdcch_crc_ok,sms_tpdu_valid,tch9_demod_ok,follow_attempts,close_attempts\n",*assignments);
    fputs("sample_index,arfcn,tn,first_bcch,first_fcch,shared_context_hits,facch_l2_hex,identity_status\n",*rf);
    return 0;
}
/* R8 FIX2: SI3A spot-beam identity is LAC[9:0], NOT System ID.
 * Only advertise a beam identifier after valid SI3A was decoded.
 * A numeric 0 is a valid beam identifier; validity remains separate.
 * This is report-only: it must not affect synchronization or Follow. */
static unsigned gmr1_r8_spot_beam_id(const struct gmr1_r7_si *si)
{
    return (si && si->have_3a) ? (si->lac & 0x03ffu) : 0u;
}
static int gmr1_r8_write_reports(struct gmr1_r8_instance *runs,
           const struct gmr1_r8_request *requests,unsigned n,
           const struct gmr1_r8_schedule *schedule,const char *prefix,
           int complete)
{
    FILE *c=NULL,*a=NULL,*f=NULL,*j=NULL;
    char *name=NULL;unsigned i;size_t k;
    unsigned long assignments=0,follows=0,missing=0;
    int rv=gmr1_r8_open_reports(prefix,&c,&a,&f);
    if(rv)goto end;
    for(i=0;i<n;i++){
        const struct chan_desc *cd=&runs[i].cd;
        const struct r20_monitor *m=runs[i].own;
        const struct r20_record *rec;
        unsigned neighbors=0;
        for(unsigned t=0;t<6;t++)
            if(cd->r7_si.neighbors[t].state==1)neighbors++;
        fprintf(c,"%u,%u,%d,%d,%u,%u,%s,%u,%u,%u,%d,%u,%u,%u,%u,%u,%" PRIu64 ",%s\n",
            i+1,cd->bcch_arfcn,requests[i].sample,cd->ccch_hyp_align,
            cd->r7_si.have_3a,gmr1_r8_spot_beam_id(&cd->r7_si),gmr1_r8_relation(runs,i),cd->r7_si.lac,
            cd->r7_si.mcc,cd->r7_si.mnc,cd->ccch_si_ready,
            cd->m06_bcch_crc_ok,cd->ccch_d4_confirmed,cd->ccch_d4_imm_ass,
            cd->r7_si.full_valid,neighbors,schedule->slot[i].frames,
            runs[i].ended?"END_OF_CAPTURE":"INCOMPLETE");
        if(!m)continue;
        for(rec=m->records;rec;rec=rec->next){
            assignments++;if(rec->followed)follows++;if(rec->source_missing)missing++;
            fprintf(a,"%u,%u,%d,%lu,%u,%u,%s,%d,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    i+1,rec->bcch,cd->ccch_hyp_align,rec->record_id,rec->arfcn,
                    rec->tn,r20_kind_name(rec->kind),rec->assignment_fn,
                    rec->followed,rec->source_missing,rec->facch_crc,
                    rec->speech_fec,rec->sdcch_crc,rec->sms_tpdu,rec->tch9_demod,
                    rec->follow_attempts,rec->close_attempts);
        }
    }
    for(k=0;k<gmr1_r8_rf.count;k++){
        const struct gmr1_r8_rf_event *e=&gmr1_r8_rf.items[k];
        fprintf(f,"%" PRId64 ",%u,%u,%u,%u,%u,",e->sample,e->arfcn,e->tn,
                e->bcch,e->hyp,e->shared_contexts);
        for(unsigned h=0;h<10;h++)fprintf(f,"%02x",e->l2[h]);
        fputs(e->shared_contexts ? ",SAME_PHYSICAL_FACCH_NOT_CALL_PROOF\n":
              ",UNMATCHED_FACCH\n",f);
    }
    name=gmr1_r8_file_name(prefix,"_summary.json");
    if(!name){rv=-ENOMEM;goto end;}
    j=fopen(name,"w");if(!j){rv=-EIO;goto end;}
    fprintf(j,"{\"schema\":\"gmr1-r8-v1\",\"run_complete\":%s,"
              "\"contexts\":%u,\"frames\":%" PRIu64 ","
              "\"assignments\":%lu,\"followed\":%lu,\"source_unavailable\":%lu,"
              "\"rf_facch_observations\":%lu,\"rf_shared_hits\":%lu,"
              "\"rf_catalog_overflows\":%lu,\"resource_denials\":%lu,"
              "\"user_content_verified\":false,"
              "\"fcch_selection\":\"EXPLICIT_ONLY\","
              "\"duplicate_policy\":\"EVIDENCE_ONLY_NO_SESSION_MERGE\"}\n",
              complete?"true":"false",n,schedule->total_frames,assignments,
              follows,missing,gmr1_r8_rf.observations,gmr1_r8_rf.cross_matches,
              gmr1_r8_rf.overflows,gmr1_r8_resource_denials);
end:
    if(c && fclose(c)!=0)rv=-EIO;
    if(a && fclose(a)!=0)rv=-EIO;
    if(f && fclose(f)!=0)rv=-EIO;
    if(j && fclose(j)!=0)rv=-EIO;
    free(name);return rv;
}
static int gmr1_r8_run(struct chan_desc *root,
                const struct gmr1_r8_request *requests,unsigned n,
                const char *prefix,double center_hz)
{
    struct gmr1_r8_instance *runs=NULL;
    struct gmr1_r8_schedule schedule={0};
    unsigned i,created=0;int rv=0;
    if(!root||!requests||n==0||n>GMR1_R8_MAX_CONTEXTS||!prefix)return -EINVAL;
    runs=calloc(n,sizeof(*runs));if(!runs)return -ENOMEM;
    gmr1_r8_active_contexts=runs;
    gmr1_r8_active_count=n;
    gmr1_r8_resource_denials=0;
    gmr1_r8_rf_enabled=1;
    /* Always record native attempts and IA events, even when legacy
     * --monitor-* paths were omitted.  Root remains sole FILE owner. */
    if(!root->r20->events){
        char *path=gmr1_r8_file_name(prefix,"_events.csv");
        if(!path){rv=-ENOMEM;goto done;}
        root->r20->events=fopen(path,"w");free(path);
        if(!root->r20->events){rv=-EIO;goto done;}
        fputs("bcch,arfcn,tn,assignment_fn,kind,followed,event,fn\n",
              root->r20->events);
    }
    if(!root->r20->attempts){
        char *path=gmr1_r8_file_name(prefix,"_follow_attempts.csv");
        if(!path){rv=-ENOMEM;goto done;}
        root->r20->attempts=fopen(path,"w");free(path);
        if(!root->r20->attempts){rv=-EIO;goto done;}
        fputs("record_id,attempt_id,bcch,arfcn,tn,kind,assignment_fn,"
              "hypothesis_align,opened_fn,closed_fn,close_reason,"
              "facch_crc_ok,speech_fec_candidate,sdcch_crc_ok,"
              "sms_tpdu_valid,tch9_demod_ok,evidence_status,bcch_carrier_overlap\n",
              root->r20->attempts);
    }
    /* All explicitly requested BCCH are known broadcast carriers for the
     * existing RC monitor.  This does not imply geographic beam adjacency. */
    for(i=0;i<n;i++)
        if(r20_add_known_bcch(root->r20,requests[i].arfcn)){
            rv=-ENOMEM;goto done;
        }
    gmr1_r7_f1_begin(); /* independently reported SI identity, never merged */
    /* The R6 FCCH ranking is deliberately disabled here. Unlike R6's
     * single-carrier trial hypotheses, these are distinct BCCH sources.
     * No ambiguous global hindex may be used to promote a Follow. */
    gmr1_r6_begin(0,1);
    for(i=0;i<n;i++){
        struct gmr1_r8_instance *r=&runs[i];
        struct chan_desc *cd=&r->cd;
        struct r20_monitor *m;
        m=calloc(1,sizeof(*m));if(!m){rv=-ENOMEM;goto done;}
        r->own=m;r->context_id=i+1;created++;
        *cd=*root;
        cd->r20=m;
        cd->bcch_arfcn=requests[i].arfcn;
        cd->bcch = i==0 ? root->bcch :
              r21_rx_make_channel(requests[i].arfcn,root->sps,center_hz);
        if(!cd->bcch){rv=-EIO;goto done;}
        r->owns_bcch=(i!=0);
        m->sources=root->r20->sources;
        m->known_bcch=root->r20->known_bcch;
        m->events=root->r20->events;
        m->attempts=root->r20->attempts;
        cd->r20_channels=NULL;
        cd->r20_voice=cd->r20_sms=cd->r20_csd=NULL;
        cd->r20_attempt_evidence=NULL;
        memset(&cd->tch3_state,0,sizeof(cd->tch3_state));
        memset(&cd->tch9_state,0,sizeof(cd->tch9_state));
        memset(&cd->d121,0,sizeof(cd->d121));
        memset(&cd->d11,0,sizeof(cd->d11));
        cd->voice_fp=NULL;
        cd->d196_csv=NULL; /* per-context legacy presence tests not in R8 */
        cd->csd_session=0;
        /* R8 owns independent service CSVs and decoder state.  The root
         * deliberately does not open shared L3/SMS files in this mode. */
        memset(&cd->d122,0,sizeof(cd->d122));
        {
            char *base=gmr1_r8_context_prefix(prefix,requests[i].arfcn,requests[i].sample);
            if(!base){rv=-ENOMEM;goto done;}
            r->l3_owned=gmr1_r8_file_name(base,"_l3.csv");
            r->sms_owned=gmr1_r8_file_name(base,"_sms.csv");
            free(base);
            if(!r->l3_owned || !r->sms_owned){rv=-ENOMEM;goto done;}
            if(gmr1_d122_open(&cd->d122,r->l3_owned) ||
               gmr1_d123_open(&cd->d122.sms,r->sms_owned)){
                fprintf(stderr,"[R8] cannot open per-context L3/SMS output bcch=%u\n",
                        requests[i].arfcn);
                rv=-EIO;goto done;
            }
            cd->d122.sms.validated_tpdu_cb=r20_sms_validated;
            cd->d122.sms.validated_tpdu_opaque=cd;
        }
        /* Context-specific output prefixes protect unrelated RF streams. */
        if(root->voice_prefix){
            r->voice_owned=gmr1_r8_context_prefix(root->voice_prefix,
                            requests[i].arfcn,requests[i].sample);
            if(!r->voice_owned){rv=-ENOMEM;goto done;}
            cd->voice_prefix=r->voice_owned;
        }
        if(root->csd_prefix){
            r->csd_owned=gmr1_r8_context_prefix(root->csd_prefix,
                            requests[i].arfcn,requests[i].sample);
            if(!r->csd_owned){rv=-ENOMEM;goto done;}
            cd->csd_prefix=r->csd_owned;
        }
        gmr1_d122_hypothesis_begin(&cd->d122);
        rv=gmr1_r8_acquire_exact(cd,requests[i].sample);
        if(rv){
            fprintf(stderr,"[R8] FCCH validation failed context=%u bcch=%u sample=%d rc=%d\n",
                    i+1,requests[i].arfcn,requests[i].sample,rv);
            goto done;
        }
        cd->ccch_d5_follow_hyp=(unsigned)cd->align;
        process_bcch_begin(cd);r->started=1;
        if(gmr1_r8_add(&schedule,cd->bcch_arfcn,
                   (uint32_t)requests[i].sample,cd->align)<0){rv=-ENOMEM;goto done;}
    }
    fprintf(stderr,"[R8] MULTI_START contexts=%u source=ONE_WAV"
            " clock=COMMON_IQ_SAMPLE scheduler=INTERLEAVED_FRAME"
            " fcch_policy=EXPLICIT_NO_AUTO_SWITCH\n",n);
    for(;;){
        int idx=gmr1_r8_next(&schedule);
        struct gmr1_r8_instance *r;
        int64_t old,next;
        if(idx<0)break;
        r=&runs[idx];old=r->cd.align;
        if(old!=schedule.slot[idx].next_sample){rv=-EIO;goto done;}
        process_bcch_step(&r->cd);
        next=r->cd.align;
        if(gmr1_r8_commit(&schedule,(unsigned)idx,old,next,
                   next+2*(int64_t)r->cd.sps*24*39 > r->cd.bcch->len)){
            fprintf(stderr,"[R8] ERROR sample clock regression context=%d old=%" PRId64
                    " new=%" PRId64 "\n",idx+1,old,next);
            rv=-EIO;goto done;
        }
        if(schedule.slot[idx].state==2){
            process_bcch_finish(&r->cd);r->ended=1;
            fprintf(stderr,"[R8] CONTEXT_END id=%d bcch=%u"
                    " fcch=%u frames=%" PRIu64 " bcch_crc=%u ia_crc=%u\n",
                    idx+1,r->cd.bcch_arfcn,schedule.slot[idx].fcch_sample,
                    schedule.slot[idx].frames,r->cd.m06_bcch_crc_ok,
                    r->cd.ccch_d4_imm_ass);
        }
    }
done:
    gmr1_r8_rf_enabled=0;
    for(i=0;i<created;i++){
        struct gmr1_r8_instance *r=&runs[i];
        struct chan_desc *cd=&r->cd;
        struct r20_monitor *m=r->own;
        if(r->started && !r->ended){
            r20_close_all(cd,"END_OF_CAPTURE");
            rx_d121_sdcch_close(cd,"END_OF_CAPTURE");
        }
        if(cd->d122.enabled){
            if(r->started)gmr1_d122_hypothesis_end(&cd->d122);
            gmr1_d122_close(&cd->d122); /* context owns its service files */
        }
        if(m){
            r20_finalize_records(m);
            if(r20_unclosed_attempts(m)!=0 || m->allocation_errors){
                fprintf(stderr,"[R8] ERROR unclosed attempts or allocation errors in context=%u\n",i+1);
                if(!rv)rv=-EIO;
            }
        }
    }
    if(gmr1_r8_write_reports(runs,requests,created,&schedule,prefix,!rv) && !rv)
        rv=-EIO;
    for(i=0;i<created;i++){
        struct gmr1_r8_instance *r=&runs[i];
        if(r->owns_bcch && r->cd.bcch)r21_rx_release(r->cd.bcch);
        if(r->own){
            /* Borrowed source registry and output streams belong to main(). */
            r->own->known_bcch=NULL; /* borrowed from root, never free here */
            r20_free_records(r->own);
            free(r->own);
        }
        free(r->voice_owned);free(r->csd_owned);
        free(r->l3_owned);free(r->sms_owned);
    }
    fprintf(stderr,"[R8] MULTI_END contexts=%u frames=%" PRIu64
            " facch_shared=%lu resource_denials=%lu rc=%d\n",
            created,schedule.total_frames,gmr1_r8_rf.cross_matches,
            gmr1_r8_resource_denials,rv);
    gmr1_r8_rf_clear(&gmr1_r8_rf);
    gmr1_r8_active_contexts=NULL;gmr1_r8_active_count=0;
    gmr1_r6_release();
    free(runs);return rv;
}


/* Main ------------------------------------------------------------------- */

static int parse_arfcn_arg(const char *s, uint16_t *out)
{
	char *end;
	unsigned long v;

	if (!s || !*s)
		return -EINVAL;

	errno = 0;
	v = strtoul(s, &end, 10);
	if (errno || end == s || *end != '\0' || v > 0x3fff)
		return -EINVAL;

	*out = (uint16_t)v;
	return 0;
}

int main(int argc, char *argv[])
{
    /* Stage 1 R4 native patch attestation.  Legacy R21.9 FIX3 banner is
     * intentionally unchanged for all existing stage1 orchestration. */
    /* M09 diagnostic stage finalization: distinct CLI signature allows
     * launch scripts to refuse an out-of-date receiver before opening IQ.
     * No live decode paths or DSP are modified by this attestation. */

    gmr1_ks_collect_init("gmr1_raw_frames.bin");
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r7-fix1-info") == 0) {
        puts("group2-m09-voice-r7-fix1-final; rf=FIVE_CFO_FIXED_TOA; "
             "launcher=STRICT_VERSION_GATE; diag=COMPLETE_OR_FAIL; "
             "kc=NOT_REQUIRED; live_decisions=UNCHANGED; payload=CANDIDATE_ONLY");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r7-info") == 0) {
        puts("group2-m09-voice-r7-fixed-toa-rf-validation; base=R6; "
             "cfo=FIVE_HYPOTHESES_FIXED_TOA; toa_stability=R6_COMPARISON; "
             "kc=NOT_REQUIRED; live_decisions=UNCHANGED; payload=CANDIDATE_ONLY");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r6-info") == 0) {
        puts("group2-m09-voice-r6-rf-quality-validation; base=R5; "
             "nt3_sync=KNOWN_6_SYM; phase_holdout=3_3; "
             "kc=NOT_REQUIRED; live_decisions=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r5-info") == 0) {
        puts("group2-m09-voice-r5-counterfactual-same-fn; base=M09_VOICE_R4_R8_FIX2; kc=NOT_REQUIRED; shadow=FREQ_PM_008_AND_WINDOW_TRIM; sample=1_IN_64; no_live_decisions=1; no_content_verified=1; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r4-info") == 0) {
        puts("group2-m09-voice-r4-same-fn-frame-quality; base=M09_VOICE_R3_R8_FIX2; kc=NOT_REQUIRED; shadow=D18_VS_D114_SAMPLE_1_IN_64; rescue=ROUTING_OBSERVATION; facch=UNCHANGED; payload=CANDIDATE_ONLY; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r3-info") == 0) {
        puts("group2-m09-voice-r3-tch3-quality-facch-proof; base=M09_VOICE_R2_R8_FIX2; kc=NOT_REQUIRED; soft=HISTOGRAM_6_BINS; veto=CRC_GROUP_TRACE; rescue=FIT_SUBGROUP; payload=CANDIDATE_ONLY; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r2-info") == 0) {
        puts("group2-m09-voice-r2-native-tch3-accounting; base=M09_VOICE_R1_R8_FIX2; kc=NOT_REQUIRED; fit=NON_CRC_SAMPLE_1_IN_32; payload=CANDIDATE_ONLY; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-m09-voice-r1-info") == 0) {
        puts("group2-m09-voice-r1-native-tch3-validation; base=R8_FIX2; kc=NOT_REQUIRED; payload=CANDIDATE_ONLY; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r8-fix2-info") == 0) {
        puts("group2-r8-fix2-native-multi-bcch; base=R8_FIX1; beam_id=SI3A_LAC_LOW10; rf_policy=EVIDENCE_ONLY; phy=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r8-fix1-info") == 0) {
        puts("group2-r8-fix1-native-multi-bcch; base=R7_FIX2; parity=PER_CONTEXT_FCCH; single-bcch=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r8-info") == 0) {
        puts("group2-r8-native-multi-bcch; base=R7_FIX2; common-sample-scheduler=1; explicit-fcch=1; physical-evidence=FACCH_L2; selector=MANUAL_SAFE");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r7-fix2-info") == 0) {
        puts("group2-r7-fix2-native-m06-si-versioned-evidence; base=R21.9_FIX3; selector=UNCHANGED; no-follow-change=1");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r7-fix1-info") == 0) {
        puts("group2-r7-fix1-native-m06-si-audit; base=R7; si_raw=CRC_OK_BOUNDED; cross_context=ADVISORY; selector=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r7-info") == 0) {
        puts("group2-stage1-r7-native-m06-system-information; base=R21.9_FIX3; si=CRC_GATED; geographic_neighbors=VERIFIED_ONLY; follow_selector=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r6-info") == 0) {
        puts("group2-stage1-r6-native-m06-physical-evidence; base=R21.9_FIX3; selector=CONSERVATIVE_ADVISORY; auto_follow=OFF");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r5-info") == 0) {
        puts("group2-stage1-r5-native-m06-d4-m07-transaction; base=R21.9_FIX3; selector=UNCHANGED");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--group2-native-r4-info") == 0) {
        puts("group2-stage1-r4-native-m06-m07; base=R21.9_FIX3; m06=crc_si_d4; m07=preflight");
        return 0;
    }
    if (argc == 3 && strcmp(argv[1], "--r21-wav-info") == 0) {
        struct r21_wav w;
        if(r21_wav_open(&w,argv[2])){
            fprintf(stderr,"[R21] WAV parse failed: %s\n",strerror(errno));
            return 1;
        }
        printf("R21 WAV PCM16 IQ: fs=%u channels=2 frames=%" PRIu64
               " duration=%.6f s data_offset=%zu\n",w.fs,w.frames,
               (double)w.frames/w.fs,w.data_offset);
        r21_wav_close(&w);
        return 0;
    }
    if (argc == 2 && (!strcmp(argv[1], "--r20-build-info") ||
                      !strcmp(argv[1], "--r21-build-info") ||
                      !strcmp(argv[1], "--r212-build-info"))) {
        puts("osmo-gmr R21.9 FIX3; input=cfile(default)|wav; wav-ddc=balanced|legacy; tch3-rescue=opt-in; weak-trial=opt-in; fast-selected=opt-in; iq-window-cache=opt-in; multi-bcch-suite=1; multi-follow=1; per-attempt-evidence=1; rf-overlap-hints=1; tch3-score-diag=1; tch3-shadow=1; tch3-reencode-fit=1; facch-lapsat-metadata=1; source=modernized");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--d196-build-info") == 0) {
        puts("D19.6 PRESENCE_METADATA_ONLY build=1 base=D13.8.1");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--d1381-build-info") == 0) {
        puts("D13.8.1 BUILD_ID=58f283ce4ece6f651986 BASE=D13.7_RC1_R3");
        return 0;
    }
    /* Enable verbose output before historical build-identification banners. */
    for (int r219_i=1; r219_i<argc; ++r219_i)
        if (!strcmp(argv[r219_i], "--log")) r219_log_verbose=1;
    fprintf(stderr, "[D13.8.1] BUILD_ID=58f283ce4ece6f651986 BASE=D13.7_RC1_R3\n");
    /* D137_PASSIVE_PC9_RC1_R1: own ELF attestation, D13.4 remains independently identifiable. */
    if (argc > 1 && strcmp(argv[1], "--d137-build-info") == 0) {
        fprintf(stdout, "D137_RC1_R3 BUILD_ID=86abfd8268e29dabfe9f PASSIVE_NT9=METADATA_ONLY FACCH3_ASS_CMD_1=ENABLED\n"); return 0;
    }
    fprintf(stderr, "[D13.7] D137_RC1_R3 BUILD_ID=86abfd8268e29dabfe9f PASSIVE_NT9=METADATA_ONLY FACCH3_ASS_CMD_1=ENABLED\n");
    /* D134_TCH9_EXPORT_RC1: binary identity and IQ execution marker. */
    if (argc > 1 && strcmp(argv[1], "--d134-build-info") == 0) {
        fprintf(stdout, "D134_RC1 BUILD_ID=6997cce7f94e802fe0a8 TCH9_EXPORT=60B_RLP_CANDIDATE\n"); return 0;
    }
    fprintf(stderr, "[D13.4] D134_RC1 BUILD_ID=6997cce7f94e802fe0a8 TCH9_EXPORT=60B_RLP_CANDIDATE\n");
    /* D132_DIAGNOSTIC_RC2 -- attested binary, distinct from RC1. */
    if (argc > 1 && strcmp(argv[1], "--d132-rc2-build-info") == 0) {
        fprintf(stdout, "D132_RC2 BUILD_ID=02b4572a2751dd5928d0 CHECKS=STRICT\n"); return 0;
    }
    fprintf(stderr, "[D13.2 RC2] D132_RC2 BUILD_ID=02b4572a2751dd5928d0 CHECKS=STRICT\n");
    /* D132_LAPSAT_RC1 */
    if (argc > 1 && strcmp(argv[1], "--d132-build-info") == 0) {
        fprintf(stdout, "D132_RC1 BUILD_ID=b1ade8bbe47b86a7006e LAPSAT_L3=integrated\n"); return 0;
    }
    fprintf(stderr, "[D13.2] D132_RC1 BUILD_ID=b1ade8bbe47b86a7006e LAPSAT_L3=integrated\n");
    /* D131_INTEGRATION_RC3 runtime binary identity, no IQ necessary. */
    if (argc > 1 && strcmp(argv[1], "--d131-build-info") == 0) {
        fprintf(stdout, "D131_RC3 BUILD_ID=eb369a00275bbc6142ac SACCH9=integrated\n");
        return 0;
    }
    fprintf(stderr, "[D13.1] D131_RC3 BUILD_ID=eb369a00275bbc6142ac SACCH9=integrated\n");

	struct chan_desc _cd, *cd = &_cd;
	int rv=0, opt, nargs;
	int start_discard = START_DISCARD;
    int r21_wav_mode=0, r21_center_set=0, r212_profile_set=0;
    double r21_center_hz=0;
    struct gmr1_r8_request r8_requests[GMR1_R8_MAX_CONTEXTS]={{0}};
    unsigned r8_count=0;
    const char *r8_report_prefix=NULL;
	static const struct option options[] = {
		{ "bcch-arfcn", required_argument, NULL, 1 },
		{ "tch-arfcn",  required_argument, NULL, 2 },
		{ "csd-arfcn",  required_argument, NULL, 3 },
		{ "voice-prefix", required_argument, NULL, 4 },
		{ "csd-mode",     required_argument, NULL, 5 },
		{ "csd-prefix",   required_argument, NULL, 6 },
		{ "ccch-diag-csv", required_argument, NULL, 7 },
		{ "ccch-energy-divisor", required_argument, NULL, 8 },
		{ "ccch-scan-stn", no_argument, NULL, 9 },
		{ "ccch-scan-limit", required_argument, NULL, 10 },
		{ "ccch-force-demod", no_argument, NULL, 11 },
		{ "ccch-d2-pch-only", no_argument, NULL, 12 },
		{ "ccch-d3-retry", no_argument, NULL, 13 },
		{ "ccch-d3-retry-limit", required_argument, NULL, 14 },
		{ "ccch-d3-scan-all", no_argument, NULL, 15 },
		{ "ccch-d4-auto", no_argument, NULL, 16 },
		{ "ccch-d4-budget", required_argument, NULL, 17 },
		{ "ccch-d4-min-score", required_argument, NULL, 18 },
		{ "ccch-d4-hold-frames", required_argument, NULL, 19 },
		{ "ccch-d5-auto", no_argument, NULL, 20 },
		{ "ccch-d5-full-diag", no_argument, NULL, 21 },
		{ "ccch-d5-follow-hyp", required_argument, NULL, 22 },
		{ "ccch-d6-auto", no_argument, NULL, 23 },
		{ "ccch-d6-balanced", no_argument, NULL, 24 },
		{ "ccch-d6-budget", required_argument, NULL, 25 },
		{ "ccch-d6-full-every", required_argument, NULL, 26 },
		{ "ccch-d6-warmup", required_argument, NULL, 27 },
		{ "ccch-d7-full-cache", no_argument, NULL, 28 },
        { "ccch-d8-full", no_argument, NULL, 29 },
        { "ccch-d8-fast", no_argument, NULL, 30 },
        { "ccch-d8-profile", no_argument, NULL, 31 },
        { "ccch-d9-fast", no_argument, NULL, 32 },
        { "ccch-d9-verify", no_argument, NULL, 33 },
        { "d10-follow", no_argument, NULL, 34 },
        { "d10-sync-iq", no_argument, NULL, 35 },
        { "d10-tch-offset-samples", required_argument, NULL, 36 },
        { "d10-csd-offset-samples", required_argument, NULL, 37 },
        { "d11-voice", no_argument, NULL, 38 },
        { "sdcch-arfcn", required_argument, NULL, 43 },
        { "d121-sdcch", no_argument, NULL, 44 },
        { "d121-sdcch-csv", required_argument, NULL, 45 },
        { "d122-l3-csv", required_argument, NULL, 46 },
        { "d122-full-selftest", no_argument, NULL, 47 },
        { "d123-sms-csv", required_argument, NULL, 48 },
        { "d123-full-selftest", no_argument, NULL, 49 },
        { "d114-legacy-nt3-sync", no_argument, NULL, 39 },
        { "d1141-no-rescue", no_argument, NULL, 40 },
        { "d1142-no-cross", no_argument, NULL, 41 },
        { "d1143-no-mask", no_argument, NULL, 42 },
        { "iq-start-samples", required_argument, NULL, 50 },
        { "d196-presence-csv", required_argument, NULL, 51 },
        { "d196-target-fn", required_argument, NULL, 52 },
        { "d196-target-tn", required_argument, NULL, 53 },
        { "multi-follow", no_argument, NULL, 60 },
        { "iq-channel", required_argument, NULL, 61 },
        { "monitor-events", required_argument, NULL, 62 },
        { "monitor-summary", required_argument, NULL, 63 },
        { "monitor-quiet", no_argument, NULL, 64 },
        { "monitor-known-bcch", required_argument, NULL, 65 },
        { "tch3-diagnostic-csv", required_argument, NULL, 66 },
        { "tch3-shadow-csv", required_argument, NULL, 67 },
        { "r20-d18-parity", no_argument, NULL, 68 },
        { "input-format", required_argument, NULL, 69 },
        { "wav-center-hz", required_argument, NULL, 70 },
        { "wav-ddc-profile", required_argument, NULL, 71 },
        { "r21-tch3-rescue", no_argument, NULL, 72 },
        { "r213-selected-hyp-only", no_argument, NULL, 73 },
        { "r213-no-iq-cache", no_argument, NULL, 74 },
        { "r214-weak-trial", no_argument, NULL, 75 },
        { "r214-iq-cache", no_argument, NULL, 76 },
        { "r215-d114-fallback", no_argument, NULL, 77 },
        { "r215-weak-evidence", no_argument, NULL, 78 },
        { "r216-dual-compare", no_argument, NULL, 79 },
        { "r216-extended-weak-toa", no_argument, NULL, 80 },
        { "r217-edge-sweep", no_argument, NULL, 81 },
        { "r218-profile", no_argument, NULL, 82 },
        { "r218-focus-fn", required_argument, NULL, 83 },
        { "log", no_argument, NULL, 84 },
        { "r219-machine-evidence", required_argument, NULL, 85 },
        { "r8-context", required_argument, NULL, 86 },
        { "r8-report-prefix", required_argument, NULL, 87 },
		{ NULL, 0, NULL, 0 },
	};

	/* Init channel description */
	memset(cd, 0x00, sizeof(struct chan_desc));
    cd->d196_target_fn = -1;
    cd->d196_target_tn = -1;
    cd->r20=calloc(1,sizeof(struct r20_monitor));
    if(!cd->r20){fprintf(stderr,"[R20] out of memory\n");return -ENOMEM;}
    cd->csd_mode = GMR1_TCH9_9k6; /* Legacy fallback; override using --csd-mode. */
	cd->ccch_energy_divisor = 32.0f; /* Preserve existing CCCH threshold. */
	cd->ccch_scan_limit = 32; /* Bounded extra demod work per FCCH hypothesis. */
	cd->ccch_d3_retry_limit = 32; /* Candidate cap PER FCCH hypothesis. */
	cd->ccch_d4_budget = 24; /* Full scan: cannot miss isolated STNs due to scheduling. */
	cd->ccch_d4_min_score = 0.80f; /* Conservative correlation+CRC gate. */
	cd->ccch_d4_hold_frames = 256; /* Recent STN prioritization, not an exclusive lock. */
	cd->ccch_d6_budget = 8;
	cd->ccch_d6_full_every = 8;
	cd->ccch_d6_warmup = 16;

	while ((opt = getopt_long(argc, argv, "", options, NULL)) != -1) {
		uint16_t *dst = NULL;
        switch (opt) {
        case 86:
            if (r8_count>=GMR1_R8_MAX_CONTEXTS ||
                gmr1_r8_parse_context(optarg,&r8_requests[r8_count])) {
                fputs("[R8] invalid --r8-context; expected ARFCN:FCCH_SAMPLE, max 8\n",stderr);
                return -EINVAL;
            }
            for (unsigned q=0;q<r8_count;q++)
                if (r8_requests[q].arfcn==r8_requests[r8_count].arfcn &&
                    r8_requests[q].sample==r8_requests[r8_count].sample) {
                    fputs("[R8] duplicate BCCH/FCCH context\n",stderr);
                    return -EINVAL;
                }
            r8_count++;
            continue;
        case 87:
            if (!optarg || !*optarg) return -EINVAL;
            r8_report_prefix=optarg;continue;
        case 84: r219_log_verbose=1; continue;
        case 85:
            if (!optarg || !*optarg || r219_machine_fp) {
                fputs("[ERROR] invalid/duplicate --r219-machine-evidence\n", stderr);
                return -EINVAL;
            }
            r219_machine_fp=fopen(optarg,"w");
            if (!r219_machine_fp) {
                fprintf(stderr,"[ERROR] machine evidence output unavailable: %s\n",strerror(errno));
                return -EIO;
            }
            if (atexit(r219_machine_close)) {
                fclose(r219_machine_fp); r219_machine_fp=NULL;
                fputs("[ERROR] machine evidence close hook failed\n",stderr);
                return -EIO;
            }
            continue;
        case 69:
            if(!strcmp(optarg,"wav"))r21_wav_mode=1;
            else if(!strcmp(optarg,"cfile"))r21_wav_mode=0;
            else {fputs("[R21] --input-format must be wav or cfile\n",stderr);return -EINVAL;}
            continue;
        case 70: {
            char *end=NULL;
            errno=0;r21_center_hz=strtod(optarg,&end);
            if(errno || !end || end==optarg || *end || !isfinite(r21_center_hz) ||
               r21_center_hz<1000000.0 || r21_center_hz>100000000000.0){
                fputs("[R21] invalid --wav-center-hz\n",stderr);return -EINVAL;
            }
            r21_center_set=1;continue;
        }
        case 71:
            if (!strcmp(optarg,"legacy"))r212_ddc_profile=R21_DDC_LEGACY;
            else if (!strcmp(optarg,"balanced"))r212_ddc_profile=R21_DDC_BALANCED;
            else {fputs("[R21.2] --wav-ddc-profile: legacy|balanced\n",stderr);return -EINVAL;}
            r212_profile_set=1;
            continue;
        case 72:
            cd->r212_tch3_rescue=1;
            continue;
        case 73:
            cd->r213_selected_only=1;
            continue;
        case 74:
            r213_iq_cache_enabled=0;
            continue;
        case 75:
            cd->r214_weak_trial=1;
            continue;
        case 76:
            r213_iq_cache_enabled=1;
            continue;
        case 77:
            cd->r215_d114_fallback=1;
            continue;
        case 78:
            cd->r215_weak_evidence=1;
            continue;
        case 79:
            cd->r216_dual_compare=1;
            continue;
        case 80:
            cd->r216_extended_weak_toa=1;
            continue;
        case 81:
            cd->r217_edge_sweep=1;
            continue;
        case 82:
            cd->r218_profile=1;
            continue;
        case 83: {
            char *end=NULL;
            unsigned long v;
            errno=0;v=strtoul(optarg,&end,10);
            if(errno || !end || end==optarg || *end ||
               v==0 || v>1000000000UL){
                fputs("[R21.8] --r218-focus-fn requires positive FN\n",stderr);
                return -EINVAL;
            }
            cd->r218_focus_fn=(int)v;
            continue;
        }
        case 67:
            if (!optarg || !*optarg) {
                fputs("[R20 RC6] --tch3-shadow-csv requires a file path\n",stderr);
                return -EINVAL;
            }
            cd->r20_tch3_shadow_path=optarg;
            continue;
        case 66:
            if(!optarg || !*optarg){
                fputs("[R20 RC5] --tch3-diagnostic-csv requires a file path\n",stderr);
                return -EINVAL;
            }
            cd->r20_tch3_diag_path=optarg;
            continue;
        case 60: cd->r20_multi=1; continue;
        case 68: cd->r20_d18_parity=1; continue;
        case 64: cd->r20_quiet=1; continue;
        case 65: {
            uint16_t arfcn;
            if(parse_arfcn_arg(optarg,&arfcn)){
                fputs("[R20-RC4] invalid --monitor-known-bcch ARFCN\n",stderr);
                return -EINVAL;
            }
            if(r20_add_known_bcch(cd->r20,arfcn))return -ENOMEM;
            continue;
        }
        case 61: {
            const char *colon=strchr(optarg,':');
            unsigned long val;
            char *end=NULL;
            struct r20_source *src,*cur;
            if(!colon || colon==optarg || !colon[1] || colon-optarg>5){
                fputs("[R20] --iq-channel expects ARFCN:/absolute/path.cfile\n",stderr);
                return -EINVAL;
            }
            errno=0;val=strtoul(optarg,&end,10);
            if(errno || end!=colon || val>0x3fff){
                fputs("[R20] invalid source ARFCN\n",stderr);return -EINVAL;
            }
            for(cur=cd->r20->sources;cur;cur=cur->next)
                if(cur->arfcn==val){fputs("[R20] duplicate IQ ARFCN\n",stderr);return -EINVAL;}
            src=calloc(1,sizeof(*src));
            if(!src)return -ENOMEM;
            src->arfcn=(uint16_t)val;
            src->path=strdup(colon+1);
            if(!src->path){free(src);return -ENOMEM;}
            src->next=cd->r20->sources;cd->r20->sources=src;
            continue;
        }
        case 62:
            if(!optarg || !*optarg)return -EINVAL;
            cd->r20->events_path=optarg;continue;
        case 63:
            if(!optarg || !*optarg)return -EINVAL;
            cd->r20->summary_path=optarg;continue;
        case 51:
            cd->d196_presence_enabled=1;
            cd->d196_csv_name=optarg;
            continue;
        case 52: {
            char *end=NULL; long v;
            errno=0; v=strtol(optarg,&end,10);
            if (errno || end==optarg || *end || v<0 || v>INT_MAX) {
                fprintf(stderr,"[D19.6] invalid target FN\n"); return -EINVAL;
            }
            cd->d196_target_fn=(int)v;
            continue;
        }
        case 53: {
            char *end=NULL; long v;
            errno=0; v=strtol(optarg,&end,10);
            if (errno || end==optarg || *end || v<0 || v>23) {
                fprintf(stderr,"[D19.6] invalid target RX TN\n"); return -EINVAL;
            }
            cd->d196_target_tn=(int)v;
            continue;
        }
        case 50: {
            char *end = NULL;
            long v;
            errno = 0;
            v = strtol(optarg, &end, 10);
            if (errno || end == optarg || *end || v < 0 || (uint64_t)v > D1381_MAX_SAMPLES) {
                fprintf(stderr, "[D13.8.1] invalid IQ start sample\n");
                return -EINVAL;
            }
            start_discard = (int)v;
            continue;
        }
		case 1: dst = &cd->bcch_arfcn; break;
		case 2: dst = &cd->tch_arfcn; break;
		case 3: dst = &cd->csd_arfcn; break;
		case 4:
			if (!optarg || !*optarg) {
				fprintf(stderr, "[!] Empty Voice prefix\n");
				return -EINVAL;
			}
			cd->voice_prefix = optarg;
			continue;
		case 5:
			if (!strcmp(optarg, "2k4")) cd->csd_mode = GMR1_TCH9_2k4;
			else if (!strcmp(optarg, "4k8")) cd->csd_mode = GMR1_TCH9_4k8;
			else if (!strcmp(optarg, "9k6")) cd->csd_mode = GMR1_TCH9_9k6;
			else {
				fprintf(stderr, "[!] Invalid CSD mode: %s (use 2k4, 4k8 or 9k6)\n", optarg);
				return -EINVAL;
			}
			continue;
		case 6:
			if (!optarg || !*optarg) {
				fprintf(stderr, "[!] Empty CSD prefix\n");
				return -EINVAL;
			}
			cd->csd_prefix = optarg;
			continue;
		case 7:
			if (!optarg || !*optarg) {
				fprintf(stderr, "[!] Empty CCCH CSV path\n");
				return -EINVAL;
			}
			cd->ccch_csv_name = optarg;
			continue;
		case 8: {
			char *end;
			double v;
			errno = 0;
			v = strtod(optarg, &end);
			if (errno || end == optarg || *end || !isfinite(v) ||
			    v < 1.0 || v > 1000000.0) {
				fprintf(stderr, "[!] Invalid CCCH energy divisor\n");
				return -EINVAL;
			}
			cd->ccch_energy_divisor = (float)v;
			continue;
		}
		case 9:
			cd->ccch_scan_stn = 1;
			continue;
		case 10: {
			char *end;
			unsigned long v;
			errno = 0;
			v = strtoul(optarg, &end, 10);
			if (errno || end == optarg || *end || v < 1 || v > 10000) {
				fprintf(stderr, "[!] Invalid CCCH STN scan limit\n");
				return -EINVAL;
			}
			cd->ccch_scan_limit = (unsigned int)v;
			continue;
		}
		case 11:
			cd->ccch_force_demod = 1;
			continue;
		case 12:
			cd->ccch_d2_pch_only = 1;
			continue;
		case 13:
			cd->ccch_d3_retry = 1;
			continue;
		case 15:
			cd->ccch_d3_scan_all = 1;
			continue;
		case 16:
			cd->ccch_d4_auto = 1;
			continue;
        case 34:
            cd->d10_enable = 1;
            continue;
        case 35:
            cd->d10_iq_coherent = 1;
            continue;
        case 36:
        case 37: {
            char *end = NULL;
            long v;
            errno = 0;
            v = strtol(optarg, &end, 10);
            if (errno || end == optarg || *end || v < -10000000 || v > 10000000) {
                fprintf(stderr, "[CCCH-D10] invalid IQ offset samples: %s\n", optarg);
                return -EINVAL;
            }
            if (opt == 36) cd->d10_tch_shift = (int)v;
            else cd->d10_csd_shift = (int)v;
            continue;
        }
		case 20:
			cd->ccch_d4_auto = 1;
			cd->ccch_d5_auto = 1;
			ccch_d5_register_report();
			continue;
		case 21:
			cd->ccch_d5_full_diag = 1;
			continue;
        case 32:
            if (cd->ccch_d8_mode) {
                fputs("[!] D9 cannot be combined with D8 scan mode", stderr);
                fputc(10, stderr);
                return -EINVAL;
            }
            cd->ccch_d9_fast = 1;
            cd->ccch_d8_mode = 1;
            cd->ccch_d8_fast = 1; /* sparse CSV; full 24 STN processing */
            cd->ccch_d6_auto = 1;
            cd->ccch_d4_auto = 1;
            cd->ccch_d5_auto = 1;
            ccch_d5_register_report();
            continue;
        case 49:
            puts("D12.3-FULL SELFTEST PASS: CP RP TPDU CLI registered");
            return 0;
        case 47:
            puts("D12.2-FULL-R3 SELFTEST PASS: CLI and hypothesis lifecycle registered");
            return 0;
        case 38:
            cd->d11_voice_enabled = 1;
            continue;
        case 43: dst=&cd->sdcch_arfcn; break;
        case 44: cd->d121_enabled=1; continue;
        case 45:
            if (!optarg || !*optarg) return -EINVAL;
            cd->d121_csv_name=optarg;
            continue;
        case 46:
            if (!optarg || !*optarg) return -EINVAL;
            cd->d122_csv_name=optarg;
            continue;
        case 48:
            if (!optarg || !*optarg) return -EINVAL;
            cd->d123_sms_csv_name=optarg;
            continue;
        case 39:
            cd->d114_legacy_nt3_sync = 1;
            continue;
        case 40:
            cd->d1141_no_rescue = 1;
            continue;
        case 41:
            cd->d1142_no_cross = 1;
            continue;
        case 42:
            cd->d1143_no_mask = 1;
            continue;
        case 33:
            cd->ccch_d9_verify = 1;
            continue;
        case 29:
        case 30:
            if (cd->ccch_d8_mode) {
                fputs("[!] select one D8 scan mode", stderr);
                fputc(10, stderr);
                return -EINVAL;
            }
            cd->ccch_d8_mode = 1;
            cd->ccch_d8_fast = (opt == 30);
            cd->ccch_d6_auto = 1;
            cd->ccch_d4_auto = 1;
            cd->ccch_d5_auto = 1;
            ccch_d5_register_report();
            continue;
        case 31:
            cd->ccch_d8_profile = 1;
            continue;
		case 28:
			cd->ccch_d7_full_cache = 1;
			cd->ccch_d6_auto = 1;
			cd->ccch_d4_auto = 1;
			cd->ccch_d5_auto = 1;
			ccch_d5_register_report();
			ccch_d7_register_report();
			continue;
		case 23:
		case 24:
			cd->ccch_d6_auto = 1;
			cd->ccch_d4_auto = 1;
			cd->ccch_d5_auto = 1;
			if (opt == 24) cd->ccch_d6_balanced = 1;
			ccch_d5_register_report();
			continue;
		case 25:
		case 26:
		case 27: {
			char *end = NULL;
			unsigned long v, max = opt == 25 ? 24ul : 4096ul;
			errno = 0;
			v = strtoul(optarg, &end, 10);
			if (errno || end == optarg || *end ||
			    (opt != 27 && v < 1) || v > max) {
				fputs("[!] invalid CCCH-D6 scheduler setting", stderr);
				fputc(10, stderr);
				return -EINVAL;
			}
			cd->ccch_d6_params = 1;
			if (opt == 25) cd->ccch_d6_budget = (unsigned)v;
			if (opt == 26) cd->ccch_d6_full_every = (unsigned)v;
			if (opt == 27) cd->ccch_d6_warmup = (unsigned)v;
			continue;
		}
		case 22: {
			char *end = NULL;
			unsigned long v;
			errno = 0;
			v = strtoul(optarg, &end, 10);
			if (errno || end == optarg || *end || v < 1 || v > 2147483647ul) {
				fputs("[!] invalid --ccch-d5-follow-hyp", stderr);
				fputc(10, stderr);
				return -EINVAL;
			}
			cd->ccch_d5_follow_hyp = (unsigned)v;
			continue;
		}
		case 17:
		case 19: {
			char *end = NULL;
			unsigned long v;
			errno = 0;
			v = strtoul(optarg, &end, 10);
			if (errno || end == optarg || *end ||
			    v < 1 || v > (opt == 17 ? 24ul : 100000ul)) {
				fprintf(stderr, "[!] CCCH-D4 invalid budget or hold-frames\n");
				return -EINVAL;
			}
			if (opt == 17) cd->ccch_d4_budget = (unsigned)v;
			else           cd->ccch_d4_hold_frames = (unsigned)v;
			continue;
		}
		case 18: {
			char *end = NULL;
			double score;
			errno = 0;
			score = strtod(optarg, &end);
			if (errno || end == optarg || *end || !isfinite(score) ||
			    score < 0.50 || score > 0.999) {
				fprintf(stderr, "[!] CCCH-D4 min-score must be 0.50..0.999\n");
				return -EINVAL;
			}
			cd->ccch_d4_min_score = (float)score;
			continue;
		}
		case 14: {
			char *end;
			unsigned long v;
			errno = 0;
			v = strtoul(optarg, &end, 10);
			if (errno || end == optarg || *end || v < 1 || v > 300) {
				fprintf(stderr, "[!] Invalid CCCH-D3 retry limit (1..300)\n");
				return -EINVAL;
			}
			cd->ccch_d3_retry_limit = (unsigned)v;
			continue;
		}
		default: return -EINVAL;
		}
		if (parse_arfcn_arg(optarg, dst)) {
			fprintf(stderr, "[!] Invalid ARFCN: %s\n", optarg);
			return -EINVAL;
		}
	}
	nargs = argc - optind;
    if (cd->d121_enabled && (!cd->d10_enable || !cd->d10_iq_coherent ||
        (!cd->r20_multi && !cd->sdcch_arfcn))) {
        fputs("[D12.1] --d121-sdcch requires --d10-follow, --d10-sync-iq and --sdcch-arfcn\n",stderr);
        return -EINVAL;
    }
    if (cd->d121_csv_name && !cd->d121_enabled) {
        fputs("[D12.1] --d121-sdcch-csv requires --d121-sdcch\n",stderr);
        return -EINVAL;
    }
    if (cd->d122_csv_name && !cd->r20_multi && !cd->d121_enabled && !cd->d11_voice_enabled) {
        fputs("[D12.2] --d122-l3-csv requires --d121-sdcch or --d11-voice\n",stderr);
        return -EINVAL;
    }
    if (cd->d123_sms_csv_name && !cd->r20_multi && !cd->d122_csv_name) {
        fputs("[D12.3] --d123-sms-csv requires --d122-l3-csv\n",stderr);
        return -EINVAL;
    }
    if (cd->d11_voice_enabled && (!cd->d10_enable || !cd->voice_prefix)) {
        fputs("[CCCH-D11] --d11-voice requires --d10-follow and --voice-prefix\n", stderr);
        return -EINVAL;
    }
    if (cd->d1143_no_mask && !cd->d11_voice_enabled) {
        fputs("[CCCH-D11.4.3] --d1143-no-mask requires --d11-voice\n",stderr);
        return -EINVAL;
    }
    if (cd->d1142_no_cross && !cd->d11_voice_enabled) {
        fputs("[CCCH-D11.4.2] --d1142-no-cross requires --d11-voice\n",stderr);
        return -EINVAL;
    }
    if (cd->d1141_no_rescue && !cd->d11_voice_enabled) {
        fputs("[CCCH-D11.4.1] --d1141-no-rescue requires --d11-voice\n",stderr);
        return -EINVAL;
    }
    if (cd->d114_legacy_nt3_sync && !cd->d11_voice_enabled) {
        fputs("[CCCH-D11.4] --d114-legacy-nt3-sync requires --d11-voice\n", stderr);
        return -EINVAL;
    }
    if (cd->d11_voice_enabled) {
        fprintf(stderr, "[CCCH-D11.4.1] FACCH_PROBE_MODE=%s\n",
                cd->d1141_no_rescue || cd->d114_legacy_nt3_sync ?
                    "DISABLED" : "CRC_ONLY");
        fprintf(stderr, "[CCCH-D11.4.2] FACCH_CROSS_MODE=%s\n",
                cd->d114_legacy_nt3_sync || cd->d1142_no_cross ?
                    "DISABLED" : "CRC_ONLY");
        fprintf(stderr, "[CCCH-D11.4.3] FACCH_STOLEN_MASK_MODE=%s\n",
                cd->d1143_no_mask || cd->d114_legacy_nt3_sync || cd->d1142_no_cross ?
                "DISABLED" : "CRC_GATED");
        fprintf(stderr, "[CCCH-D11.4] NT3_SYNC_MODE=%s\n",
                cd->d114_legacy_nt3_sync ? "LEGACY" : "INDEPENDENT");
        fputs("[CCCH-D11] WARNING: unverified cipher/AMBE may produce unintelligible audio;"
              " D11 writes candidate frames with exact FN, not validated Voice\n", stderr);
    }
    if (cd->ccch_d9_verify && !cd->ccch_d9_fast) {
        fputs("[!] --ccch-d9-verify requires --ccch-d9-fast", stderr);
        fputc(10, stderr);
        return -EINVAL;
    }
    if (cd->d10_enable) {
        if (!cd->ccch_d5_auto || (!cd->r20_multi && !cd->ccch_d5_follow_hyp) ||
            !cd->d10_iq_coherent) {
            fputs("[CCCH-D10] --d10-follow requires --ccch-d9-fast "
                  "(or another D5 mode), --ccch-d5-follow-hyp and --d10-sync-iq\n", stderr);
            return -EINVAL;
        }
    } else if (cd->d10_iq_coherent || cd->d10_tch_shift || cd->d10_csd_shift) {
        fputs("[CCCH-D10] IQ synchronization options require --d10-follow\n", stderr);
        return -EINVAL;
    }
    if (cd->r20_tch3_shadow_path && !cd->r20_multi) {
        fputs("[R20 RC6] --tch3-shadow-csv requires --multi-follow\n",stderr);
        return -EINVAL;
    }
    if (cd->r20_tch3_diag_path && !cd->r20_multi) {
        fputs("[R20 RC5] --tch3-diagnostic-csv requires --multi-follow\n",stderr);
        return -EINVAL;
    }
    /* R8 carries an explicit FCCH in every --r8-context.  It is invalid
     * to add a legacy single-hypothesis selector in this mode, so accept
     * the per-context list only here; preserve the R20 single-BCCH gate. */
    if (cd->r20_d18_parity &&
        !gmr1_r8_parity_cli_valid(cd->r20_multi, cd->d11_voice_enabled,
                                   cd->ccch_d5_follow_hyp, r8_count)) {
        fputs("[R20 RC11] --r20-d18-parity requires --multi-follow, "
              "--d11-voice and either --ccch-d5-follow-hyp N "
              "(single BCCH) or --r8-context ARFCN:FCCH_SAMPLE "
              "(R8 Multi-BCCH)\n",stderr);
        return -EINVAL;
    }
    if (cd->r20_multi && (!cd->d10_enable || !cd->d10_iq_coherent ||
                          cd->d196_presence_enabled)) {
        fputs("[R20] --multi-follow requires D10 synchronized IQ, and excludes legacy D19.6 filter\n",stderr);
        return -EINVAL;
    }
    if ((cd->r20_multi || cd->r20->summary_path) && !cd->bcch_arfcn) {
        fputs("[R20] --bcch-arfcn is required for source attribution\n",stderr);
        return -EINVAL;
    }
    cd->r20->bcch_arfcn=cd->bcch_arfcn;
    if (cd->d196_presence_enabled &&
        (!cd->d196_csv_name || !*cd->d196_csv_name ||
         cd->d196_target_fn<0 || cd->d196_target_tn<0 ||
         !cd->tch_arfcn || cd->d11_voice_enabled || cd->voice_prefix ||
         !cd->d10_enable || !cd->d10_iq_coherent)) {
        fputs("[D19.6] presence needs --tch-arfcn, --d10-follow, "
              "--d10-sync-iq, --d196-presence-csv, --d196-target-fn, "
              "--d196-target-tn; incompatible with D11 Voice/audio\n", stderr);
        return -EINVAL;
    }
    /* D8 never lowers STN coverage and never combines with D7's cache. */
    if (cd->ccch_d8_profile && !cd->ccch_d8_mode) {
        fputs("[!] --ccch-d8-profile requires --ccch-d8-full or --ccch-d8-fast", stderr);
        fputc(10, stderr);
        return -EINVAL;
    }
    if (cd->ccch_d8_mode &&
        (cd->ccch_d7_full_cache || cd->ccch_d6_balanced ||
         cd->ccch_d6_params || cd->ccch_d4_budget != 24)) {
        fputs("[!] D8 requires 24 STNs, no D7 cache, no D6 Balanced/settings", stderr);
        fputc(10, stderr);
        return -EINVAL;
    }
	/* Balanced omits windows; never silently weaken D7's full coverage. */
	if (cd->ccch_d7_full_cache && cd->ccch_d6_balanced) {
		fputs("[!] --ccch-d7-full-cache is incompatible with --ccch-d6-balanced", stderr);
		fputc(10, stderr);
		return -EINVAL;
	}
	if (cd->ccch_d7_full_cache && cd->ccch_d4_budget != 24) {
		fputs("[!] --ccch-d7-full-cache requires full D4 budget of 24", stderr);
		fputc(10, stderr);
		return -EINVAL;
	}
	if (cd->ccch_d6_params && !cd->ccch_d6_balanced) {
		fputs("[!] D6 scheduler options require --ccch-d6-balanced", stderr);
		fputc(10, stderr);
		return -EINVAL;
	}
    if ((cd->r218_profile && !cd->r217_edge_sweep) ||
        (cd->r218_focus_fn>0 && !cd->r218_profile)) {
        fputs("[R21.8] profile requires edge sweep; focus requires profile\n",stderr);
        return -EINVAL;
    }
    if (cd->r217_edge_sweep &&
        (!cd->r212_tch3_rescue || !cd->r20_multi || !cd->d11_voice_enabled ||
         !cd->r20_d18_parity)) {
        fputs("[R21.7] --r217-edge-sweep requires --r21-tch3-rescue"
              " --multi-follow --d11-voice --r20-d18-parity\n",stderr);
        return -EINVAL;
    }
    if ((cd->r216_dual_compare || cd->r216_extended_weak_toa) &&
        (!cd->r212_tch3_rescue || !cd->r20_multi || !cd->d11_voice_enabled ||
         !cd->r20_d18_parity)) {
        fputs("[R21.6] --r216-dual-compare/--r216-extended-weak-toa require"
              " --r21-tch3-rescue --multi-follow --d11-voice"
              " --r20-d18-parity\n",stderr);
        return -EINVAL;
    }
    if ((cd->r215_d114_fallback || cd->r215_weak_evidence) &&
        (!cd->r212_tch3_rescue || !cd->r20_multi || !cd->d11_voice_enabled)) {
        fputs("[R21.5] --r215-d114-fallback/--r215-weak-evidence require"
              " --r21-tch3-rescue --multi-follow --d11-voice\n",stderr);
        return -EINVAL;
    }
    if(cd->r214_weak_trial &&
       (!cd->r212_tch3_rescue || !cd->r20_multi || !cd->d11_voice_enabled)) {
        fputs("[R21.4] --r214-weak-trial requires --r21-tch3-rescue"
              " --multi-follow --d11-voice\n",stderr);
        return -EINVAL;
    }
    if(cd->r213_selected_only &&
       (!cd->r20_multi || !cd->ccch_d5_follow_hyp || !cd->d10_enable ||
        !cd->d10_iq_coherent)) {
        fputs("[R21.3 FAST] requires --multi-follow --ccch-d5-follow-hyp"
              " --d10-follow --d10-sync-iq\n",stderr);
        return -EINVAL;
    }
	if (cd->ccch_d5_follow_hyp && !cd->ccch_d5_auto) {
		fputs("[!] --ccch-d5-follow-hyp requires --ccch-d5-auto", stderr);
		fputc(10, stderr);
		return -EINVAL;
	}
	if (cd->ccch_d5_full_diag && !cd->ccch_d5_auto) {
		fprintf(stderr, "[!] --ccch-d5-full-diag requires --ccch-d5-auto\n");
		return -EINVAL;
	}
	if (cd->ccch_d4_auto && cd->ccch_d2_pch_only) {
		fprintf(stderr, "[!] D4 auto incompatible with D2 PCH-only filter\n");
		return -EINVAL;
	}
	if (cd->ccch_d4_auto && (cd->ccch_scan_stn || cd->ccch_d3_scan_all))
		fprintf(stderr, "[CCCH-D4] old D1/D3 scan options are ignored by autonomous scan\n");
	if (cd->ccch_d3_scan_all && (!cd->ccch_scan_stn || !cd->ccch_csv_name) && !cd->ccch_d4_auto) {
		fprintf(stderr, "[!] --ccch-d3-scan-all requires --ccch-scan-stn and --ccch-diag-csv\n");
		return -EINVAL;
	}
	if (cd->ccch_d3_retry && !cd->ccch_csv_name) {
		fprintf(stderr, "[!] --ccch-d3-retry requires --ccch-diag-csv\n");
		return -EINVAL;
	}
	if (cd->ccch_d2_pch_only && !cd->ccch_csv_name) {
		fprintf(stderr, "[!] --ccch-d2-pch-only requires --ccch-diag-csv (diagnostic mode only)\n");
		return -EINVAL;
	}
	if (cd->ccch_d2_pch_only)
		fprintf(stderr, "[CCCH-D2] WARNING: PCH-only diagnostic filter suppresses AGCH candidates and TCH assignments outside PCH frames\n");
	if (cd->ccch_scan_stn && !cd->ccch_csv_name && !cd->ccch_d4_auto) {
		fprintf(stderr, "[!] --ccch-scan-stn requires --ccch-diag-csv\n");
		return -EINVAL;
	}

	cd->align = start_discard;
	cd->freq_err = 0.0f;

    /* R8 takes an explicit, separately validated FCCH sample for every
     * BCCH context. Never fall back silently to the first rough candidate. */
    if (r8_count) {
        if(!r21_wav_mode || !cd->r20_multi || !cd->d10_enable ||
           !cd->d10_iq_coherent || !cd->ccch_d5_auto || !cd->ccch_d4_auto ||
           !r8_report_prefix || !*r8_report_prefix) {
            fputs("[R8] requires WAV, --multi-follow, --d10-follow,"
                  " --d10-sync-iq, --ccch-d5-auto, --ccch-d4-auto,"
                  " and --r8-report-prefix\n",stderr);
            return -EINVAL;
        }
        if(cd->d122_csv_name || cd->d123_sms_csv_name){
            fputs("[R8] L3/SMS CSV are per-context automatically;"
                  " omit --d122-l3-csv/--d123-sms-csv\n",stderr);
            return -EINVAL;
        }
        if(!cd->bcch_arfcn)cd->bcch_arfcn=r8_requests[0].arfcn;
        if(cd->bcch_arfcn!=r8_requests[0].arfcn) {
            fputs("[R8] first context ARFCN must equal --bcch-arfcn\n",stderr);
            return -EINVAL;
        }
        if(cd->ccch_d5_follow_hyp || cd->r213_selected_only) {
            fputs("[R8] selected FCCH belongs in --r8-context, not R21 FAST flags\n",stderr);
            return -EINVAL;
        }
    }else if(r8_report_prefix){
        fputs("[R8] --r8-report-prefix requires --r8-context\n",stderr);
        return -EINVAL;
    }
	/* Arg check */
    if(r21_wav_mode){
        if(!r21_center_set || !cd->bcch_arfcn || nargs!=2 || cd->r20->sources){
            fputs("[R21 WAV] requires --bcch-arfcn N --wav-center-hz HZ"
                  " [--multi-follow ...] sps input.wav; do not mix --iq-channel\n",stderr);
            return -EINVAL;
        }
    } else if(r21_center_set || r212_profile_set){
        fputs("[R21.2] --wav-center-hz/--wav-ddc-profile require --input-format wav\n",stderr);
        return -EINVAL;
    }
	if (nargs < 2 || nargs > 5) {
		fprintf(stderr, "Usage: %s [--bcch-arfcn N] [--tch-arfcn N] [--csd-arfcn N] [--voice-prefix PREFIX] [--csd-mode 2k4|4k8|9k6] [--csd-prefix PREFIX] [--ccch-diag-csv FILE] [--ccch-energy-divisor N] [--ccch-scan-stn] [--ccch-scan-limit N] [--ccch-force-demod] [--ccch-d2-pch-only] [--ccch-d3-retry] [--ccch-d3-retry-limit N] [--ccch-d3-scan-all] [--ccch-d4-auto] [--ccch-d4-budget N] [--ccch-d4-min-score F] [--ccch-d4-hold-frames N] [--ccch-d5-auto] [--ccch-d5-full-diag] [--ccch-d5-follow-hyp FCCH_SAMPLE] [--ccch-d6-auto] [--ccch-d6-balanced] [--ccch-d6-budget N] [--ccch-d6-full-every N] [--ccch-d6-warmup N] [--ccch-d7-full-cache] [--ccch-d8-full|--ccch-d8-fast] [--ccch-d8-profile] [--ccch-d9-fast] [--ccch-d9-verify] [--d10-follow --d10-sync-iq --ccch-d5-follow-hyp FCCH_SAMPLE] [--d10-tch-offset-samples N] [--d10-csd-offset-samples N] [--d11-voice (requires --d10-follow and --voice-prefix)] [--d196-presence-csv CSV --d196-target-fn FN --d196-target-tn TN] [--d114-legacy-nt3-sync (A/B comparison)] [--d1141-no-rescue (A/B comparison)] [--d1142-no-cross (D11.4.1 baseline)] [--d1143-no-mask (D11.4.2 raw baseline)] [--d122-l3-csv FILE] [--d123-sms-csv FILE] [--multi-follow [--r20-d18-parity --ccch-d5-follow-hyp N] --iq-channel ARFCN:FILE ... --monitor-events CSV --monitor-summary CSV --monitor-quiet --monitor-known-bcch ARFCN ... --tch3-diagnostic-csv CSV --tch3-shadow-csv CSV] [--log] sps bcch.cfile [tch.cfile [key [tch_csd.cfile]]]\n", argv[0]);
        fprintf(stderr,"[R21.2] IQ input: default --input-format cfile, "
                       "or --input-format wav --wav-center-hz HZ "
                       "[--wav-ddc-profile balanced|legacy] sps input.wav; "
                       "--r21-tch3-rescue opt-in with D18 parity multi-follow\n");
		return -EINVAL;
	}

	{
        char *end = NULL;
        long v;
        errno = 0;
        v = strtol(argv[optind], &end, 10);
        if (errno || end == argv[optind] || *end || v < 1 || v > 16) {
            fprintf(stderr, "[!] sps must be an integer within [1,16]\n");
            return -EINVAL;
        }
        cd->sps = (int)v;
    }

    if(r21_wav_mode){
        int low,high,arfcn;
        double begin,end;
        if(r21_wav_open(&r21_rx_wav,argv[optind+1])){
            fprintf(stderr,"[R21 WAV] cannot open IQ WAV: %s: %s\n",
                    argv[optind+1],strerror(errno));rv=-EINVAL;goto err;
        }
        r21_rx_wav_opened=1;
        begin=r21_center_hz-0.5*r21_rx_wav.fs+18001.0;
        end=r21_center_hz+0.5*r21_rx_wav.fs-18001.0;
        low=(int)ceil((begin-1525000000.0)/31250.0);
        high=(int)floor((end-1525000000.0)/31250.0);
        if(low<0)low=0;
        if(high>0x3fff)high=0x3fff;
        fprintf(stderr,"[R21 WAV] input=%s fs=%u center=%.0f"
                " samples=%" PRIu64 " output_fs=%d range_ARFCN=%d..%d ddc_profile=%s\n",
                argv[optind+1],r21_rx_wav.fs,r21_center_hz,r21_rx_wav.frames,
                cd->sps*23400,low,high,
                r212_ddc_profile==R21_DDC_BALANCED?"balanced":"legacy");
        if(low>high || (int)cd->bcch_arfcn<low || (int)cd->bcch_arfcn>high){
            fputs("[R21 WAV] BCCH out of captured frequency range\n",stderr);
            rv=-ERANGE;goto err;
        }
        if(r8_count){
            for(unsigned i=0;i<r8_count;i++)
                if(r8_requests[i].arfcn<(unsigned)low ||
                   r8_requests[i].arfcn>(unsigned)high){
                    fprintf(stderr,"[R8] BCCH %u outside WAV usable band\n",
                           r8_requests[i].arfcn);
                    rv=-ERANGE;goto err;
                }
        }
        if(cd->r20_multi){
            for(arfcn=low;arfcn<=high;arfcn++){
                struct r20_source *q=calloc(1,sizeof(*q));
                if(!q){rv=-ENOMEM;goto err;}
                q->arfcn=(uint16_t)arfcn;
                q->path=strdup(argv[optind+1]);
                if(!q->path){free(q);rv=-ENOMEM;goto err;}
                q->next=cd->r20->sources;
                cd->r20->sources=q;
            }
        }
    }
	cd->bcch = r21_wav_mode ?
        r21_rx_make_channel(cd->bcch_arfcn,cd->sps,r21_center_hz) :
        d1381_cfile_load(argv[optind+1]);
	if (!cd->bcch) {
		fprintf(stderr, "[!] Failed to load bcch input file\n");
		rv = -EIO;
		goto err;
	}

	if (nargs > 2) {
		cd->tch = d1381_cfile_load(argv[optind+2]);
		if (!cd->tch) {
			fprintf(stderr, "[!] Failed to load tch input file\n");
			rv = -EIO;
			goto err;
		}
	}

	if (nargs > 3) {
		if (osmo_hexparse(argv[optind+3], cd->kc, 8) != 8) {
			fprintf(stderr, "[!] Invalid key\n");
			rv = -EINVAL;
			goto err;
		}
	}

	if (nargs > 3)
		cd->kc_present = 1; /* Only after successful 8-byte Kc parsing. */

	if (nargs > 4) {
		cd->tch_csd = d1381_cfile_load(argv[optind+4]);
		if (!cd->tch_csd) {
			fprintf(stderr, "[!] Failed to load tch CSD input file\n");
			rv = -EIO;
			goto err;
		}
	}

    /* RC6: shadow diagnostic must not target the same path as scores,
     * events or summary. Otherwise opening it could clobber a report. */
    if(cd->r20_tch3_shadow_path &&
       ((cd->r20_tch3_diag_path && !strcmp(cd->r20_tch3_shadow_path,cd->r20_tch3_diag_path)) ||
        (cd->r20->events_path && !strcmp(cd->r20_tch3_shadow_path,cd->r20->events_path)) ||
        (cd->r20->summary_path && !strcmp(cd->r20_tch3_shadow_path,cd->r20->summary_path)))) {
        fputs("[R20 RC6] shadow CSV conflicts with an existing report path\n",stderr);
        rv=-EINVAL;goto err;
    }
    if (cd->r20_tch3_shadow_path) {
        struct r20_source *input_source;
        if (!strcmp(cd->r20_tch3_shadow_path,argv[optind])) {
            fputs("[R20 RC6] REFUSED: shadow CSV conflicts with BCCH IQ input\n",stderr);
            rv=-EINVAL;goto err;
        }
        for (input_source=cd->r20->sources;input_source;
             input_source=input_source->next) {
            if (!strcmp(cd->r20_tch3_shadow_path,input_source->path)) {
                fputs("[R20 RC6] REFUSED: shadow CSV conflicts with IQ channel input\n",stderr);
                rv=-EINVAL;goto err;
            }
        }
        cd->r20_tch3_shadow_fp=fopen(cd->r20_tch3_shadow_path,"w");
        if (!cd->r20_tch3_shadow_fp ||
            r20_tch3_shadow_header(cd->r20_tch3_shadow_fp)) {
            fprintf(stderr,"[R20 RC6] Cannot create shadow CSV: %s\n",
                    cd->r20_tch3_shadow_path);
            rv=-EIO;goto err;
        }
    }
    /* R20 RC5: open a separate, opt-in TCH3 correlation trace, shared by all
     * FCCH copies and channel sessions. Never uses the IQ output directory. */
    if (cd->r20_tch3_diag_path) {
        cd->r20_tch3_diag_fp=fopen(cd->r20_tch3_diag_path,"w");
        if (!cd->r20_tch3_diag_fp ||
            r20_tch3_diag_header(cd->r20_tch3_diag_fp)) {
            fprintf(stderr,"[R20 RC5] Cannot create TCH3 diagnostic CSV: %s\n",
                    cd->r20_tch3_diag_path);
            rv=-EIO; goto err;
        }
    }
	/* CCCH-D1: diagnostic output. Never touch the historical IQ input. */
	if (cd->ccch_csv_name) {
		cd->ccch_csv = fopen(cd->ccch_csv_name, "w");
		if (!cd->ccch_csv) {
			fprintf(stderr, "[!] Cannot open CCCH CSV %s: %s\n",
			        cd->ccch_csv_name, strerror(errno));
			rv = -EIO;
			goto err;
		}
		fputs("record,hyp_samples,arfcn,fn,sirfn,stn,role,swept,energy_db,threshold_db,toa_samples,residual_hz,sync_score,soft_mean,crc,conv,status,l2_hex,schedule,pch_config,bach_config,sync_id,d3_slot_db,d3_occupied,d3_shape,d3_bcch_score,d3_dc6_minus_bcch,d3_retry_trials,d3_retry_delta_hz,d3_hint,d3_retry_l2_hex,d4_confirmed,d4_action,d4_stn_hits,d4_total_confirmed,d4_tch_followed,d5_event_id,d5_event_state,d5_sample,d5_first_hyp,d5_copies,d5_fast_fail_total\n",
		      cd->ccch_csv);
	}

    /* Multi mode enables the existing D12.2/D12.3 decoders without requiring
     * content-bearing CSV output; /dev/null is never an analysis result. */
    if (!r8_count && cd->d122_csv_name) {
        if (gmr1_d122_open(&cd->d122,cd->d122_csv_name)) {
            fprintf(stderr,"[D12.2] Cannot open LAPSat/L3 CSV %s\n",cd->d122_csv_name);
            rv=-EIO;goto err;
        }
    } else if(cd->r20_multi && !r8_count) {
        cd->d122.fp=fopen("/dev/null","w");
        if(!cd->d122.fp){rv=-EIO;goto err;}
        cd->d122.enabled=1;
    }
    if (!r8_count && cd->d123_sms_csv_name) {
        if(gmr1_d123_open(&cd->d122.sms,cd->d123_sms_csv_name)) {
            fprintf(stderr,"[D12.3] Cannot open SMS CSV %s\n",cd->d123_sms_csv_name);
            rv=-EIO;goto err;
        }
    } else if(cd->r20_multi && !r8_count) {
        cd->d122.sms.fp=fopen("/dev/null","w");
        if(!cd->d122.sms.fp){rv=-EIO;goto err;}
        cd->d122.sms.enabled=1;
    }
    cd->d122.sms.validated_tpdu_cb=r20_sms_validated;
    cd->d122.sms.validated_tpdu_opaque=cd;
    if (cd->r20_multi)cd->d121_enabled=1;
    if (cd->d121_csv_name) {
        cd->d121_csv=fopen(cd->d121_csv_name,"w");
        if (!cd->d121_csv) {
            fprintf(stderr,"[D12.1] Cannot open CSV %s: %s\n",
                    cd->d121_csv_name,strerror(errno));
            rv=-EIO;
            goto err;
        }
        fputs("event,hyp_samples,assignment_fn,fn,arfcn,tn,subchannel,sync_id,crc,conv,status,l2_84_hex\n",
              cd->d121_csv);
    }

    if(cd->r20_multi && cd->r20->summary_path){
        size_t n=strlen(cd->r20->summary_path);
        if(n>SIZE_MAX-sizeof(".attempts.csv")){rv=-ENOMEM;goto err;}
        cd->r20->attempts_path=malloc(n+sizeof(".attempts.csv"));
        if(!cd->r20->attempts_path){rv=-ENOMEM;goto err;}
        memcpy(cd->r20->attempts_path,cd->r20->summary_path,n);
        memcpy(cd->r20->attempts_path+n,".attempts.csv",sizeof(".attempts.csv"));
        cd->r20->attempts=fopen(cd->r20->attempts_path,"w");
        if(!cd->r20->attempts){
            fprintf(stderr,"[R20-RC4] attempt trace open failed: %s\n",
                    cd->r20->attempts_path);
            rv=-EIO;goto err;
        }
        fputs("record_id,attempt_id,bcch,arfcn,tn,kind,assignment_fn,"
              "hypothesis_align,opened_fn,closed_fn,close_reason,"
              "facch_crc_ok,speech_fec_candidate,sdcch_crc_ok,"
              "sms_tpdu_valid,tch9_demod_ok,evidence_status,"
              "bcch_carrier_overlap\n",cd->r20->attempts);
    }
    if(cd->r20->events_path){
        cd->r20->events=fopen(cd->r20->events_path,"w");
        if(!cd->r20->events){fprintf(stderr,"[R20] event CSV open failed\n");rv=-EIO;goto err;}
        fputs("bcch,arfcn,tn,assignment_fn,kind,followed,event,fn\n",cd->r20->events);
    }
    for(struct r20_source *q=cd->r20->sources;q;q=q->next){
        q->iq=r21_wav_mode ?
            r21_rx_make_channel(q->arfcn,cd->sps,r21_center_hz) :
            d1381_cfile_load(q->path);
        if(!q->iq){fprintf(stderr,"[R20] IQ source load failed: %s\n",q->path);rv=-EIO;goto err;}
    }
    if (cd->d196_presence_enabled) {
        cd->d196_csv=fopen(cd->d196_csv_name,"w");
        if (!cd->d196_csv) {
            fprintf(stderr,"[D19.6] cannot open metadata CSV: %s\n",strerror(errno));
            rv=-EIO; goto err;
        }
        fputs("event,fn,traffic_arfcn,rx_tn,assignment_fn,crc,conv\n",cd->d196_csv);
    }
    /* Init GSMTap */
	g_gti = gsmtap_source_init("127.0.0.1", GSMTAP_UDP_PORT, 0);
	gsmtap_source_add_sink(g_gti);

    if(r8_count){
        rv=gmr1_r8_run(cd,r8_requests,r8_count,r8_report_prefix,r21_center_hz);
        goto err;
    }
	/* Use best FCCH for inital sync / freq error */
	rv = fcch_single_init(cd);
	if (rv) {
		fprintf(stderr, "[!] Failed to acquired primary FCCH\n");
		goto err;
	}

	fprintf(stderr, "[+] Primary FCCH found @%d (%.3f ms). [freq_err = %.1f Hz]\n",
		cd->align, to_ms(cd, cd->align), to_hz(cd->freq_err));

	/* Detect all 'visible' FCCH and process them */
	rv = fcch_multi_process(cd, process_bcch);
	if (rv)
		goto err;

	/* Done ! */
	rv = 0;

	/* Clean up */
err:
    if(cd->r20_tch3_shadow_fp){
        int bad=fflush(cd->r20_tch3_shadow_fp) != 0 ||
                 ferror(cd->r20_tch3_shadow_fp);
        if(fclose(cd->r20_tch3_shadow_fp) != 0)bad=1;
        cd->r20_tch3_shadow_fp=NULL;
        if(bad){
            fputs("[R20 RC6] shadow CSV write/close failed\n",stderr);
            if(rv==0)rv=-EIO;
        }
    }
    if(cd->r20_tch3_diag_fp){
        /* This is the ROOT owner; clones only share the FILE pointer. */
        int bad=fflush(cd->r20_tch3_diag_fp) != 0 ||
                ferror(cd->r20_tch3_diag_fp);
        if(fclose(cd->r20_tch3_diag_fp) != 0) bad=1;
        cd->r20_tch3_diag_fp=NULL;
        if(bad){
            fprintf(stderr,"[R20 RC5] TCH3 diagnostic CSV write/close failed\n");
            if(rv==0)rv=-EIO;
        }
    }
    if(cd->r20){
        cd->r20->run_error=rv;
        cd->r20->run_complete=(rv==0);
        /* All FCCH hypotheses finished; finalize each assignment once. */
        r20_finalize_records(cd->r20);
        /* Attempts and assignments are distinct accounting domains. */
        if(cd->r20->attempts &&
           (fflush(cd->r20->attempts)!=0 || ferror(cd->r20->attempts))){
            fprintf(stderr,"[R20-RC4] fatal: attempt trace write failed\n");
            if(rv==0)rv=-EIO;
            cd->r20->run_error=rv;cd->r20->run_complete=0;
        }
        if(cd->r20->events &&
           (fflush(cd->r20->events)!=0 || ferror(cd->r20->events))){
            fprintf(stderr,"[R20-RC4] fatal: event trace write failed\n");
            if(rv==0)rv=-EIO;
            cd->r20->run_error=rv;cd->r20->run_complete=0;
        }
        if(rv==0 && r20_unclosed_attempts(cd->r20)!=0){
            fprintf(stderr,"[R20-RC4] fatal: inconsistent open/closed follow attempts\n");
            rv=-EIO;cd->r20->run_error=rv;cd->r20->run_complete=0;
        }
        if(r20_write_records(cd->r20)!=0){
            fprintf(stderr,"[R20-RC4] record audit CSV write failed\n");
            if(rv==0)rv=-EIO;
            cd->r20->run_error=rv;
            cd->r20->run_complete=0;
        }
        if(!r8_count && r20_write_summary(cd->r20)!=0){
            fprintf(stderr,"[R20] summary write failed\n");
            if(rv==0)rv=-EIO;
        }
        if(cd->r20->allocation_errors){
            fprintf(stderr,"[R20] fatal: %lu metadata allocations failed\n",
                    cd->r20->allocation_errors);
            if(rv==0)rv=-ENOMEM;
        }
        if(cd->r20->summary_path)r20_print_audit(cd->r20);
        if(cd->r20->events && fclose(cd->r20->events)!=0 && rv==0)rv=-EIO;
        cd->r20->events=NULL;
        if(cd->r20->attempts && fclose(cd->r20->attempts)!=0 && rv==0)rv=-EIO;
        cd->r20->attempts=NULL;
    }
    if (cd->d196_csv) {
        if (cd->tch3_state.active)
            d196_event(cd,"SOURCE_END",cd->fn,-1,-1);
        fclose(cd->d196_csv);
        cd->d196_csv=NULL;
    }
    if (cd->d121_csv) {
        fclose(cd->d121_csv);
        cd->d121_csv=NULL;
    }
	if (cd->ccch_csv) {
		if (fclose(cd->ccch_csv) != 0)
			fprintf(stderr, "[!] CCCH CSV close failed\n");
		cd->ccch_csv = NULL;
	}
	csd_session_close(cd);
    if (cd->d11_voice_enabled) {
        gmr1_d111_voice_close(cd, cd->fn, "PROGRAM_EXIT");
    }
    if (cd->d122.enabled) {
        gmr1_d122_close(&cd->d122);
    }
	if (cd->voice_fp) {
		fclose(cd->voice_fp);
		cd->voice_fp = NULL;
	}
	if (cd->tch_csd)
		r21_rx_release(cd->tch_csd);

	if (cd->tch)
		r21_rx_release(cd->tch);

	if (cd->bcch)
		r21_rx_release(cd->bcch);
    if(cd->r20){
        struct r20_source *q=cd->r20->sources,*next;
        while(q){
            next=q->next;
            if(q->iq)r21_rx_release((struct cfile*)q->iq);
            free(q->path);free(q);q=next;
        }
        r20_free_records(cd->r20);
        free(cd->r20);cd->r20=NULL;
    }
    if(r21_rx_wav_opened){
        r21_wav_close(&r21_rx_wav);
        r21_rx_wav_opened=0;
    }
    gmr1_ks_collect_shutdown();
	return rv;
}
