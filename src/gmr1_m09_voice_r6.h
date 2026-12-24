/* M09 Voice R6: observational six-known-symbol NT3 RF quality validation.
 * The first three training symbols estimate a nuisance carrier phase; the
 * last three test that phase. TOA is preselected using all six symbols, so
 * this is NOT a fully independent held-out classification / BER estimator.
 * No Kc or plaintext needed; never promote or alter the live decoder.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R6_H
#define GMR1_M09_VOICE_R6_H
#include <complex.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gmr1_m09_voice_r5.h"

#define M09_R6_VARIANTS 5u
#define M09_R6_NSYNC 6u
#define M09_R6_ROT 0.7853981633974483f
static const float gmr1_m09_r6_deltas[M09_R6_VARIANTS]={-0.012f,-0.004f,0.f,0.004f,0.012f};
static const char *const gmr1_m09_r6_names[M09_R6_VARIANTS]={
    "CFO_MINUS_012","CFO_MINUS_004","CFO_ZERO","CFO_PLUS_004","CFO_PLUS_012"};

struct gmr1_m09_r6_score {
    float train_coherence,holdout_projection,full_coherence;
    float residual_slope_rad_sym; /* shortest arc of (phase_test - phase_train)/3 */
};
/* Noninvasive score on ORIGINAL complex samples, at demodulator-estimated
 * TOA; reference is the official NT3 six-symbol sync, including pi/4
 * continuous rotation. No data/AMBE bits enter the score.
 * Linear interpolation is used only to sample the diagnostic waveform.
 */
static inline int gmr1_m09_r6_rf_score(
    const float complex *iq,int n,int sps,float toa,float applied_freq_shift,
    const uint8_t sync_syms[M09_R6_NSYNC],const float complex symbol_mod[4],
    struct gmr1_m09_r6_score *out)
{
    float complex train=0.0f,hold=0.0f;
    double p_train=0.,p_hold=0.;
    unsigned i;
    if(!iq||!out||!sync_syms||!symbol_mod||n<=0||sps<=0||
       !isfinite(toa)||!isfinite(applied_freq_shift))return -1;
    for(i=0;i<M09_R6_NSYNC;i++){
        float idx=toa+(28.f+(float)i)*(float)sps;
        int j;
        float frac;
        float complex raw,z;
        if(!isfinite(idx)||idx<0.f||idx>=(float)(n-1)||sync_syms[i]>3u)return -1;
        j=(int)floorf(idx);frac=idx-(float)j;
        raw=(1.f-frac)*iq[j]+frac*iq[j+1];
        if(!isfinite(crealf(raw))||!isfinite(cimagf(raw)))return -1;
        /* Remove both GMR-1 pi/4 rotation and candidate CFO correction. */
        z=raw*conjf(symbol_mod[sync_syms[i]])*
          cexpf(I*(applied_freq_shift-M09_R6_ROT)*(28.f+(float)i));
        if(i<3u){train+=z;p_train+=crealf(raw)*crealf(raw)+cimagf(raw)*cimagf(raw);}
        else{hold+=z;p_hold+=crealf(raw)*crealf(raw)+cimagf(raw)*cimagf(raw);}
    }
    if(p_train<1.e-14||p_hold<1.e-14||cabsf(train)<1.e-7f)return -1;
    out->train_coherence=cabsf(train)/sqrtf(3.f*(float)p_train);
    out->holdout_projection=crealf(hold*conjf(train))/
             (cabsf(train)*sqrtf(3.f*(float)p_hold));
    out->full_coherence=cabsf(train+hold)/sqrtf(6.f*(float)(p_train+p_hold));
    out->residual_slope_rad_sym=cargf(hold*conjf(train))/3.f;
    if(!isfinite(out->train_coherence)||!isfinite(out->holdout_projection)||
       !isfinite(out->full_coherence)||!isfinite(out->residual_slope_rad_sym)||
       out->train_coherence>1.0001f||out->full_coherence>1.0001f||
       fabsf(out->holdout_projection)>1.0001f)return -1;
    return 0;
}
struct gmr1_m09_r6_stats {
    uint64_t sampled,sampled_path[3],rows,status_ok,status_demod_failed,
             status_rf_unavailable,variant_rows[M09_R6_VARIANTS];
    int arfcn,tn,failed;
    FILE *trace;
};
struct gmr1_m09_r6_trial {
    uint32_t fn;
    int path,variant,status; /* status: 0 ok; 1 demod failed; 2 RF unavailable */
    float toa,delta,holdout,train,full,residual_slope;
};
static inline int gmr1_m09_r6_open(struct gmr1_m09_r6_stats *s,const char *stem,
                                   int arfcn,int tn)
{
    size_t n;char *p;
    if(!s||!stem||(n=strlen(stem))==0||n>4096u)return -1;
    p=malloc(n+sizeof(".m09_frames_r6.tsv"));if(!p)return -1;
    memcpy(p,stem,n);memcpy(p+n,".m09_frames_r6.tsv",sizeof(".m09_frames_r6.tsv"));
    s->trace=fopen(p,"w");free(p);s->arfcn=arfcn;s->tn=tn;
    if(!s->trace){s->failed=1;return -1;}
    if(fputs("fn\ttraffic_arfcn\ttn\tpath\tvariant\tfrequency_delta_rad_sym\t"
       "toa_samples\ttrain_coherence\tholdout_projection\tfull_coherence\t"
       "residual_slope_rad_sym\tstatus\tdecision\tcipher_state\tcontent_verified\n",
       s->trace)<0){s->failed=1;return -1;}
    return 0;
}
static inline int gmr1_m09_r6_record(struct gmr1_m09_r6_stats *s,
                                      const struct gmr1_m09_r6_trial *q)
{
    const char *state;
    if(!s||!q||!s->trace||q->path<0||q->path>2||q->variant<0||
       q->variant>=(int)M09_R6_VARIANTS||q->status<0||q->status>2||
       fabsf(q->delta-gmr1_m09_r6_deltas[q->variant])>1.e-6f)return -1;
    state=q->status==0?"OK":q->status==1?"DEMOD_FAILED":"RF_UNAVAILABLE";
    if((q->status==0&&(!isfinite(q->toa)||!isfinite(q->holdout)||
      !isfinite(q->train)||!isfinite(q->full)||!isfinite(q->residual_slope)||
      q->train<0||q->train>1.001f||q->full<0||q->full>1.001f||
      fabsf(q->holdout)>1.001f))||
      (q->status!=0&&(isfinite(q->holdout)||isfinite(q->train)||
        isfinite(q->full)||isfinite(q->residual_slope)))){s->failed=1;return -1;}
    s->rows++;s->variant_rows[q->variant]++;
    if(q->status==0)s->status_ok++;
    if(q->status==1)s->status_demod_failed++;
    if(q->status==2)s->status_rf_unavailable++;
    if(fprintf(s->trace,"%u\t%d\t%d\t%s\t%s\t%.9g\t%.9g\t%.9g\t"
       "%.9g\t%.9g\t%.9g\t%s\tNO_TRUTH_NO_PROMOTION\tNO_KC_MODE_UNVERIFIED\t0\n",
       q->fn,s->arfcn,s->tn,gmr1_m09_r4_path(q->path),
       gmr1_m09_r6_names[q->variant],(double)q->delta,(double)q->toa,
       (double)q->train,(double)q->holdout,(double)q->full,
       (double)q->residual_slope,state)<0){s->failed=1;return -1;}
    return 0;
}
static inline void gmr1_m09_r6_close(struct gmr1_m09_r6_stats *s)
{
    if(s&&s->trace){if(fclose(s->trace))s->failed=1;s->trace=NULL;}
}
static inline int gmr1_m09_r6_balance(const struct gmr1_m09_r6_stats *s,
                                       const struct gmr1_m09_r4_stats *r4)
{
    unsigned i;
    if(!s||!r4||s->failed||s->sampled!=r4->sampled||
       s->sampled!=s->sampled_path[0]+s->sampled_path[1]+s->sampled_path[2]||
       s->rows!=s->sampled*M09_R6_VARIANTS||
       s->rows!=s->status_ok+s->status_demod_failed+s->status_rf_unavailable)return 0;
    for(i=0;i<3;i++)if(s->sampled_path[i]!=r4->sampled_by_path[i])return 0;
    for(i=0;i<M09_R6_VARIANTS;i++)if(s->variant_rows[i]!=s->sampled)return 0;
    return 1;
}
static inline int gmr1_m09_r6_write(const char *stem,int bcch,int arfcn,int tn,
    int last_fn,const struct gmr1_m09_r6_stats *s,const struct gmr1_m09_r4_stats *r4)
{
    FILE *f;char *p;size_t n;int balanced;
    if(!s||!r4||!stem||(n=strlen(stem))==0||n>4096u)return -1;
    p=malloc(n+sizeof(".m09_voice_r6.tsv"));if(!p)return -1;
    memcpy(p,stem,n);memcpy(p+n,".m09_voice_r6.tsv",sizeof(".m09_voice_r6.tsv"));
    f=fopen(p,"w");free(p);if(!f)return -1;
    balanced=gmr1_m09_r6_balance(s,r4);
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\tsampled\t"
       "sampled_primary\tsampled_secondary_strong\tsampled_secondary_weak\t"
       "trials\tok\tdemod_failed\trf_unavailable\tquality_balanced\t"
       "native_decision_changes\tcipher_state\tcontent_verified\n",f)<0 ||
       fprintf(f,"%d\t%d\t%d\t%d\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%d\t0\tNO_KC_MODE_UNVERIFIED\t0\n",bcch,arfcn,
       tn,last_fn,(unsigned long long)s->sampled,
       (unsigned long long)s->sampled_path[0],
       (unsigned long long)s->sampled_path[1],
       (unsigned long long)s->sampled_path[2],
       (unsigned long long)s->rows,(unsigned long long)s->status_ok,
       (unsigned long long)s->status_demod_failed,
       (unsigned long long)s->status_rf_unavailable,balanced)<0){fclose(f);return -1;}
    return fclose(f)?-1:(balanced?0:-1);
}
#endif
