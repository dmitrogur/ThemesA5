/* M09 Voice R5: counterfactual same-physical-burst experiments, metadata only.
 * This observer never changes the live TCH3/FACCH/RC8/RC10/AMBE path.
 * A lower re-encode mismatch is NOT proof of speech, plaintext or true BER.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R5_H
#define GMR1_M09_VOICE_R5_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gmr1_m09_voice_r4.h"

#define M09_R5_VARIANTS 4u
#define M09_R5_FREQ_DELTA 0.08f /* radians/symbol; bounded counterfactual, NOT Hz */

enum gmr1_m09_r5_status {
    M09_R5_SKIPPED_FALLBACK=0, M09_R5_WINDOW_UNAVAILABLE=1,
    M09_R5_DEMOD_FAILED=2, M09_R5_DECODE_FAILED=3,
    M09_R5_SOFT_IDENTICAL=4, M09_R5_SOFT_DIFF_SAME_FRAMES=5,
    M09_R5_FRAMES_DIFFERENT=6,
    M09_R5_STATUS_COUNT=7
};
struct gmr1_m09_r5_stats {
    uint64_t sampled, sampled_path[3], trials, trial_path[3];
    uint64_t status[M09_R5_STATUS_COUNT], variant_rows[M09_R5_VARIANTS];
    uint64_t fit_baseline_lower, fit_alternative_lower, fit_equal;
    uint64_t soft_hard_disagreements, soft_changed_positions;
    uint64_t frame_rows, trace_rows;
    int trace_failed, invalid_rows, arfcn, tn;
    FILE *trace;
};
struct gmr1_m09_r5_trial {
    uint32_t fn;
    int path, variant, status, baseline_fit, alternative_fit;
    int head_trim, tail_trim;
    float freq_delta, baseline_toa, alternative_toa, alternative_fine_freq;
    unsigned soft_changed, hard_changed;
    int frame_equal; /* -1 unavailable, 0 different, 1 same */
};
static inline const char *gmr1_m09_r5_variant(unsigned v)
{
    static const char *const names[]={"FREQ_MINUS_008","FREQ_PLUS_008",
                                    "WINDOW_HEAD_TRIM","WINDOW_TAIL_TRIM"};
    return v<M09_R5_VARIANTS?names[v]:"INVALID";
}
static inline const char *gmr1_m09_r5_status_name(int v)
{
    static const char *const names[]={"SKIPPED_FALLBACK","WINDOW_UNAVAILABLE",
            "DEMOD_FAILED","DECODE_FAILED","SOFT_IDENTICAL",
            "SOFT_DIFF_SAME_FRAMES","FRAMES_DIFFERENT"};
    return v>=0&&v<M09_R5_STATUS_COUNT?names[v]:"INVALID";
}
/* A real counterfactual input: controlled frequency correction OR bounded
 * search-window geometry; never a renamed copy of D18 vs single-sync D11.4.
 * The original buffer is only viewed: the actual demodulator allocates its
 * own normalized copy. Head-trim TOA must be expressed in original samples.
 */
static inline int gmr1_m09_r5_geometry(unsigned v,int input_len,int burst_len,
                          int sps,int *head,int *tail,float *freq_delta)
{
    int shift;
    if(!head||!tail||!freq_delta||sps<=0||burst_len<=0||
       burst_len>INT32_MAX/sps||v>=M09_R5_VARIANTS)return 0;
    shift=sps/2;
    if(shift<1)shift=1;
    if(shift>3)shift=3;
    *head= v==2u?shift:0;
    *tail= v==3u?shift:0;
    *freq_delta=v==0u?-M09_R5_FREQ_DELTA:v==1u?M09_R5_FREQ_DELTA:0.0f;
    /* A minimally useful sync-search window contains >=3 positions. */
    return input_len-*head-*tail>=burst_len*sps+2;
}
static inline int gmr1_m09_r5_open(struct gmr1_m09_r5_stats *s,
                                    const char *stem,int arfcn,int tn)
{
    char *p;size_t n;
    if(!s||!stem)return -1;
    n=strlen(stem);
    if(!n||n>4096u)return s->trace_failed=1,-1;
    p=malloc(n+sizeof(".m09_frames_r5.tsv"));
    if(!p)return s->trace_failed=1,-1;
    memcpy(p,stem,n);
    memcpy(p+n,".m09_frames_r5.tsv",sizeof(".m09_frames_r5.tsv"));
    s->trace=fopen(p,"w");free(p);
    s->arfcn=arfcn;s->tn=tn;
    if(!s->trace)return s->trace_failed=1,-1;
    if(fputs("fn\ttraffic_arfcn\ttn\tpath\tvariant\tfreq_delta_rad_sym\t"
             "head_trim\ttail_trim\tbaseline_toa\talternative_toa\t"
             "alternative_fine_freq\tbaseline_fit_errors\t"
             "alternative_fit_errors\tsoft_changed\thard_changed\t"
             "frames_equal\tstatus\tfit_preference\t"
             "experimental_decision\tcipher_state\tcontent_verified\n",
             s->trace)<0)return s->trace_failed=1,-1;
    return 0;
}
static inline void gmr1_m09_r5_sample(struct gmr1_m09_r5_stats *s,int path)
{
    if(!s||path<0||path>2)return;
    s->sampled++;s->sampled_path[path]++;
}
static inline int gmr1_m09_r5_record(struct gmr1_m09_r5_stats *s,
                                   const struct gmr1_m09_r5_trial *q)
{
    const char *pref="UNAVAILABLE";
    if(!s||!q||q->path<0||q->path>2||q->variant<0||
       q->variant>=(int)M09_R5_VARIANTS||q->status<0||
       q->status>=M09_R5_STATUS_COUNT)return -1;
    if(!s->trace||q->head_trim<0||q->tail_trim<0||
       !isfinite(q->freq_delta)||!isfinite(q->baseline_toa)||
       q->baseline_fit<-1||q->baseline_fit>208||
       q->alternative_fit<-1||q->alternative_fit>208||
       q->soft_changed>212||q->hard_changed>212||
       q->hard_changed>q->soft_changed||
       (q->frame_equal!=-1&&q->frame_equal!=0&&q->frame_equal!=1)||
       ((q->status>=M09_R5_SOFT_IDENTICAL) &&
        (!isfinite(q->alternative_toa)||!isfinite(q->alternative_fine_freq)||
         q->baseline_fit<0||q->alternative_fit<0||q->frame_equal<0))||
       (q->status==M09_R5_SOFT_IDENTICAL &&
        (q->soft_changed!=0||q->hard_changed!=0||q->frame_equal!=1))||
       (q->status==M09_R5_SOFT_DIFF_SAME_FRAMES &&
        (q->soft_changed==0||q->frame_equal!=1))||
       (q->status==M09_R5_FRAMES_DIFFERENT && q->frame_equal!=0)||
       (q->status<M09_R5_SOFT_IDENTICAL &&
        (q->alternative_fit!=-1||q->frame_equal!=-1||
         q->soft_changed||q->hard_changed))) {
        if(s){s->invalid_rows++;s->trace_failed=1;}
        return -1;
    }
    if(q->status>=M09_R5_SOFT_IDENTICAL){
        s->frame_rows++;
        s->soft_hard_disagreements+=q->hard_changed;
        s->soft_changed_positions+=q->soft_changed;
        if(q->baseline_fit<q->alternative_fit){s->fit_baseline_lower++;pref="BASELINE_LOWER";}
        else if(q->baseline_fit>q->alternative_fit){s->fit_alternative_lower++;pref="ALTERNATIVE_LOWER";}
        else{s->fit_equal++;pref="EQUAL";}
    }
    s->trials++;s->trial_path[q->path]++;
    s->variant_rows[q->variant]++;s->status[q->status]++;
    if(fprintf(s->trace,"%u\t%d\t%d\t%s\t%s\t%.9g\t%d\t%d\t"
               "%.9g\t%.9g\t%.9g\t%d\t%d\t%u\t%u\t%d\t%s\t%s\t"
               "NO_TRUTH_NO_PROMOTION\tNO_KC_MODE_UNVERIFIED\t0\n",
       q->fn,s->arfcn,s->tn,gmr1_m09_r4_path(q->path),
       gmr1_m09_r5_variant((unsigned)q->variant),(double)q->freq_delta,
       q->head_trim,q->tail_trim,(double)q->baseline_toa,
       (double)q->alternative_toa,(double)q->alternative_fine_freq,
       q->baseline_fit,q->alternative_fit,q->soft_changed,q->hard_changed,
       q->frame_equal,gmr1_m09_r5_status_name(q->status),pref)<0){
        s->trace_failed=1;return -1;
    }
    s->trace_rows++;
    return 0;
}
static inline void gmr1_m09_r5_close_trace(struct gmr1_m09_r5_stats *s)
{
    if(!s)return;
    if(s->trace){if(fclose(s->trace))s->trace_failed=1;s->trace=NULL;}
}
static inline int gmr1_m09_r5_balance(const struct gmr1_m09_r5_stats *s,
                                     const struct gmr1_m09_r4_stats *r4)
{
    unsigned i;uint64_t status=0;
    if(!s||!r4||s->trace_failed||s->invalid_rows)return 0;
    for(i=0;i<M09_R5_STATUS_COUNT;i++)status+=s->status[i];
    if(s->sampled!=r4->sampled||s->sampled!=s->sampled_path[0]+
       s->sampled_path[1]+s->sampled_path[2]||
       s->sampled_path[0]!=r4->sampled_by_path[0]||
       s->sampled_path[1]!=r4->sampled_by_path[1]||
       s->sampled_path[2]!=r4->sampled_by_path[2]||
       s->trials!=s->trace_rows||s->trials!=s->sampled*M09_R5_VARIANTS||
       s->trials!=status||s->trials!=s->trial_path[0]+s->trial_path[1]+s->trial_path[2]||
       s->frame_rows!=s->fit_baseline_lower+s->fit_alternative_lower+s->fit_equal||
       s->frame_rows!=s->status[M09_R5_SOFT_IDENTICAL]+
               s->status[M09_R5_SOFT_DIFF_SAME_FRAMES]+
               s->status[M09_R5_FRAMES_DIFFERENT])return 0;
    for(i=0;i<M09_R5_VARIANTS;i++)if(s->variant_rows[i]!=s->sampled)return 0;
    return 1;
}
static inline int gmr1_m09_r5_write(const char *stem,int bcch,int arfcn,
         int tn,int last_fn,const struct gmr1_m09_r5_stats *s,
         const struct gmr1_m09_r4_stats *r4)
{
    char *p;size_t n;FILE *f;int bad=0;
    if(!s||!stem||!r4)return -1;
    n=strlen(stem);if(!n||n>4096u)return -1;
    p=malloc(n+sizeof(".m09_voice_r5.tsv"));
    if(!p)return -1;
    memcpy(p,stem,n);
    memcpy(p+n,".m09_voice_r5.tsv",sizeof(".m09_voice_r5.tsv"));
    f=fopen(p,"w");free(p);if(!f)return -1;
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\t"
             "sampled\tsampled_primary\tsampled_secondary_strong\t"
             "sampled_secondary_weak\ttrials\tfreq_minus\tfreq_plus\t"
             "head_trim\ttail_trim\tskipped_fallback\twindow_unavailable\t"
             "demod_failed\tdecode_failed\tsoft_identical\t"
             "soft_diff_same_frames\tframes_different\t"
             "fit_baseline_lower\tfit_alternative_lower\tfit_equal\t"
             "hard_disagreements\tsoft_changed_positions\tframe_rows\t"
             "trace_rows\ttrace_failed\tinvalid_rows\tquality_balanced\t"
             "native_decision_changes\tcipher_state\tcontent_verified\n",f)<0)bad=1;
#define R5U(v) (unsigned long long)(v)
    if(fprintf(f,"%d\t%d\t%d\t%d\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%d\t%d\t%d\t0\tNO_KC_MODE_UNVERIFIED\t0\n",
       bcch,arfcn,tn,last_fn,
       R5U(s->sampled),R5U(s->sampled_path[0]),R5U(s->sampled_path[1]),
       R5U(s->sampled_path[2]),R5U(s->trials),
       R5U(s->variant_rows[0]),R5U(s->variant_rows[1]),
       R5U(s->variant_rows[2]),R5U(s->variant_rows[3]),
       R5U(s->status[0]),R5U(s->status[1]),R5U(s->status[2]),R5U(s->status[3]),
       R5U(s->status[4]),R5U(s->status[5]),R5U(s->status[6]),
       R5U(s->fit_baseline_lower),R5U(s->fit_alternative_lower),
       R5U(s->fit_equal),R5U(s->soft_hard_disagreements),
       R5U(s->soft_changed_positions),R5U(s->frame_rows),
       R5U(s->trace_rows),s->trace_failed,s->invalid_rows,
       gmr1_m09_r5_balance(s,r4))<0)bad=1;
#undef R5U
    if(fclose(f))bad=1;
    return bad?-1:0;
}
#endif
