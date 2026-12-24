/* M09 Voice R7: fixed-TOA counterfactual RF quality observer.
 * All five CFO scores use the SAME six IQ sync samples at one TOA selected
 * ONCE using the zero-delta hypothesis. R6 free-TOA reports are retained and
 * reconciled externally to quantify timing jumps. No Kc or live promotions.
 * A six-symbol reference is not a speech BER or plaintext validator.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R7_H
#define GMR1_M09_VOICE_R7_H
#include "gmr1_m09_voice_r6.h"
#define M09_R7_VARIANTS M09_R6_VARIANTS
struct gmr1_m09_r7_trial {
    uint32_t fn;
    int path,variant,status; /* 0=OK, 1=BASE_TOA_FAILED, 2=RF_UNAVAILABLE */
    float baseline_toa,delta,sync_rms,train,holdout,full,residual_slope;
};
struct gmr1_m09_r7_stats {
    uint64_t sampled,sampled_path[3],rows,ok,base_failed,rf_unavailable;
    uint64_t variant_rows[M09_R7_VARIANTS];
    int arfcn,tn,failed;
    FILE *trace;
};
/* Unnormalized mean sync-sample magnitude: useful to flag TOA ambiguity,
 * but NOT calibrated SNR and not proof of speech-data correctness. */
static inline int gmr1_m09_r7_sync_rms(const float complex *iq,int n,
                                    int sps,float toa,float *out)
{
    double sum=0.;unsigned i;
    if(!iq||!out||n<=0||sps<=0||!isfinite(toa))return -1;
    for(i=0;i<M09_R6_NSYNC;i++){
        const float idx=toa+(28.f+(float)i)*sps;
        int j;float frac;
        float complex z;
        if(!isfinite(idx)||idx<0||idx>=(float)(n-2))return -1;
        j=(int)floorf(idx);
        frac=idx-(float)j;
        z=(1.f-frac)*iq[j]+frac*iq[j+1];
        if(!isfinite(crealf(z))||!isfinite(cimagf(z)))return -1;
        sum+=(double)crealf(z)*crealf(z)+(double)cimagf(z)*cimagf(z);
    }
    *out=sqrtf((float)(sum/6.));return isfinite(*out)?0:-1;
}
static inline int gmr1_m09_r7_open(struct gmr1_m09_r7_stats *s,
              const char *stem,int arfcn,int tn)
{
    size_t n;char *p;
    if(!s||!stem||(n=strlen(stem))==0||n>4096u)return -1;
    p=malloc(n+sizeof(".m09_frames_r7.tsv"));if(!p)return -1;
    memcpy(p,stem,n);memcpy(p+n,".m09_frames_r7.tsv",sizeof(".m09_frames_r7.tsv"));
    s->trace=fopen(p,"w");free(p);s->arfcn=arfcn;s->tn=tn;
    if(!s->trace){s->failed=1;return -1;}
    if(fputs("fn\ttraffic_arfcn\ttn\tpath\tvariant\tfrequency_delta_rad_sym\t"
      "fixed_toa_samples\tsync_rms\ttrain_coherence\tholdout_projection\tfull_coherence\t"
      "residual_slope_rad_sym\tstatus\tdecision\tcipher_state\tcontent_verified\n",
      s->trace)<0){s->failed=1;return -1;}
    return 0;
}
static inline int gmr1_m09_r7_record(struct gmr1_m09_r7_stats *s,
                                    const struct gmr1_m09_r7_trial *q)
{
    const char *status;
    if(!s||!q||!s->trace||q->path<0||q->path>2||
       q->variant<0||q->variant>=(int)M09_R7_VARIANTS||q->status<0||q->status>2||
       !isfinite(q->delta)||
       fabsf(q->delta-gmr1_m09_r6_deltas[q->variant])>1.e-6f)return -1;
    status=q->status==0?"OK":q->status==1?"BASE_TOA_FAILED":"RF_UNAVAILABLE";
    if((q->status==0&&(!isfinite(q->baseline_toa)||!isfinite(q->holdout)||
      !isfinite(q->train)||!isfinite(q->full)||!isfinite(q->residual_slope)||
      !isfinite(q->sync_rms)||q->sync_rms<0.f||
      q->train<0.f||q->train>1.001f||q->full<0.f||q->full>1.001f||
      fabsf(q->holdout)>1.001f))||
      (q->status!=0&&(isfinite(q->sync_rms)||isfinite(q->train)||isfinite(q->holdout)||
       isfinite(q->full)||isfinite(q->residual_slope)))){
        s->failed=1;return -1;
    }
    ++s->rows;++s->variant_rows[q->variant];
    if(q->status==0)++s->ok;
    else if(q->status==1)++s->base_failed;
    else ++s->rf_unavailable;
    if(fprintf(s->trace,"%u\t%d\t%d\t%s\t%s\t%.9g\t%.9g\t%.9g\t%.9g\t"
       "%.9g\t%.9g\t%.9g\t%s\tFIXED_TOA_RF_ONLY\tNO_KC_MODE_UNVERIFIED\t0\n",
       q->fn,s->arfcn,s->tn,gmr1_m09_r4_path(q->path),
       gmr1_m09_r6_names[q->variant],(double)q->delta,(double)q->baseline_toa,(double)q->sync_rms,
       (double)q->train,(double)q->holdout,(double)q->full,
       (double)q->residual_slope,status)<0){s->failed=1;return -1;}
    return 0;
}
static inline void gmr1_m09_r7_close(struct gmr1_m09_r7_stats *s)
{
    if(s&&s->trace){if(fclose(s->trace))s->failed=1;s->trace=NULL;}
}
static inline int gmr1_m09_r7_balance(const struct gmr1_m09_r7_stats *s,
                                    const struct gmr1_m09_r4_stats *r4)
{
    unsigned i;
    if(!s||!r4||s->failed||s->sampled!=r4->sampled||
       s->sampled!=s->sampled_path[0]+s->sampled_path[1]+s->sampled_path[2]||
       s->rows!=s->sampled*M09_R7_VARIANTS||
       s->rows!=s->ok+s->base_failed+s->rf_unavailable)return 0;
    for(i=0;i<3;i++)if(s->sampled_path[i]!=r4->sampled_by_path[i])return 0;
    for(i=0;i<M09_R7_VARIANTS;i++)if(s->variant_rows[i]!=s->sampled)return 0;
    return 1;
}
static inline int gmr1_m09_r7_write(const char *stem,int bcch,int arfcn,int tn,
    int last_fn,const struct gmr1_m09_r7_stats *s,const struct gmr1_m09_r4_stats *r4)
{
    FILE *f;char *p;size_t n;int balanced;
    if(!s||!r4||!stem||(n=strlen(stem))==0||n>4096u)return -1;
    p=malloc(n+sizeof(".m09_voice_r7.tsv"));if(!p)return -1;
    memcpy(p,stem,n);memcpy(p+n,".m09_voice_r7.tsv",sizeof(".m09_voice_r7.tsv"));
    f=fopen(p,"w");free(p);if(!f)return -1;
    balanced=gmr1_m09_r7_balance(s,r4);
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\tsampled\t"
      "sampled_primary\tsampled_secondary_strong\tsampled_secondary_weak\t"
      "trials\tok\tbase_toa_failed\trf_unavailable\tquality_balanced\t"
      "live_decoder_changes\tcipher_state\tcontent_verified\n",f)<0||
       fprintf(f,"%d\t%d\t%d\t%d\t%llu\t%llu\t%llu\t%llu\t%llu\t"
      "%llu\t%llu\t%llu\t%d\t0\tNO_KC_MODE_UNVERIFIED\t0\n",
      bcch,arfcn,tn,last_fn,(unsigned long long)s->sampled,
      (unsigned long long)s->sampled_path[0],
      (unsigned long long)s->sampled_path[1],
      (unsigned long long)s->sampled_path[2],(unsigned long long)s->rows,
      (unsigned long long)s->ok,(unsigned long long)s->base_failed,
      (unsigned long long)s->rf_unavailable,balanced)<0){fclose(f);return -1;}
    return fclose(f)?-1:(balanced?0:-1);
}
#endif
