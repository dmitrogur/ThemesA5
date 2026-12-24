/* M09 Voice R3: read-only quality bins and FACCH-veto provenance.
 * No cipher key, user payload, audio, PHY or DSP decision is recorded here.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R3_H
#define GMR1_M09_VOICE_R3_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gmr1_m09_voice_r2.h"

#define M09_R3_BINS 6
struct gmr1_m09_r3_stats {
    /* Signed-8 soft magnitude histogram: 0..63, 64..79, 80..95,
     * 96..111, 112..127, 128. Two paths: primary and secondary. */
    uint64_t hist[2][M09_R3_BINS];
    uint64_t soft_samples[2], soft_bits[2];
    uint64_t fit_samples[3], fit_bits[3], fit_errors[3];
    uint64_t fit_soft_total[3], fit_soft_error[3];
    uint64_t facch_crc_events, offer_veto, flush_veto, rc10_veto;
    uint64_t trace_rows;
    int trace_failed;
    int traffic_arfcn,tn;
    FILE *trace;
};
static inline unsigned gmr1_m09_r3_bin(unsigned magnitude)
{
    if(magnitude<=63u)return 0;
    if(magnitude<=79u)return 1;
    if(magnitude<=95u)return 2;
    if(magnitude<=111u)return 3;
    if(magnitude<=127u)return 4;
    return 5;
}
static inline void gmr1_m09_r3_soft(struct gmr1_m09_r3_stats *s,
                                    const int8_t *bits,unsigned n,int secondary)
{
    unsigned i,path=secondary?1u:0u;
    if(!s||!bits||!n)return;
    s->soft_samples[path]++;
    s->soft_bits[path]+=n;
    for(i=0;i<n;i++){
        int val=(int)bits[i];
        unsigned magnitude=(unsigned)(val<0?-val:val);
        s->hist[path][gmr1_m09_r3_bin(magnitude)]++;
    }
}
static inline void gmr1_m09_r3_fit(struct gmr1_m09_r3_stats *s,
               unsigned compared,unsigned errors,unsigned long long total,
               unsigned long long error,int secondary,int secondary_weak)
{
    unsigned path=secondary?(secondary_weak?2u:1u):0u;
    if(!s||compared!=208u||errors>compared||error>total)return;
    s->fit_samples[path]++;
    s->fit_bits[path]+=compared;
    s->fit_errors[path]+=errors;
    s->fit_soft_total[path]+=total;
    s->fit_soft_error[path]+=error;
}
/* Trace one and only one evidence event for each observed FACCH CRC or
 * vetoed candidate. The branch invoking this must already have verified
 * the CRC and the matching 4-FN group; this helper never changes that gate. */
static inline int gmr1_m09_r3_open(struct gmr1_m09_r3_stats *s,const char *stem,
                                     int traffic_arfcn,int tn)
{
    char *path;
    size_t n;
    if(!s||!stem)return -1;
    n=strlen(stem);
    if(!n||n>4096u)return s->trace_failed=1,-1;
    path=malloc(n+sizeof(".m09_veto_r3.tsv"));
    if(!path)return s->trace_failed=1,-1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_veto_r3.tsv",sizeof(".m09_veto_r3.tsv"));
    s->traffic_arfcn=traffic_arfcn;s->tn=tn;
    s->trace=fopen(path,"w");
    free(path);
    if(!s->trace)return s->trace_failed=1,-1;
    if(fputs("stage\tfn\tbase_fn\ttraffic_arfcn\ttn\tcrc_provenance\n",s->trace)<0)
        return s->trace_failed=1,-1;
    return 0;
}
static inline void gmr1_m09_r3_event(struct gmr1_m09_r3_stats *s,
                                      const char *stage,uint32_t fn,
                                      uint32_t base,int crc_proven)
{
    if(!s||!stage)return;
    if(!strcmp(stage,"FACCH_CRC_OK"))s->facch_crc_events++;
    else if(!strcmp(stage,"RC8_OFFER_VETO"))s->offer_veto++;
    else if(!strcmp(stage,"RC8_FLUSH_VETO"))s->flush_veto++;
    else if(!strcmp(stage,"RC10_HOLDBACK_VETO"))s->rc10_veto++;
    else {s->trace_failed=1;return;}
    if(!crc_proven || (fn&~3u)!=base){s->trace_failed=1;return;}
    if(!s->trace){s->trace_failed=1;return;}
    if(fprintf(s->trace,"%s\t%u\t%u\t%d\t%d\tCRC_OK_SAME_FN_GROUP\n",
             stage,fn,base,s->traffic_arfcn,s->tn)<0)s->trace_failed=1;
    else s->trace_rows++;
}
static inline void gmr1_m09_r3_close_trace(struct gmr1_m09_r3_stats *s)
{
    if(!s)return;
    if(s->trace){if(fclose(s->trace))s->trace_failed=1;s->trace=NULL;}
}
static inline int gmr1_m09_r3_balance(const struct gmr1_m09_r3_stats *s,
           const struct gmr1_m09_r2_stats *r2,const struct gmr1_m09_r2_route *route)
{
    uint64_t soft_p=0,soft_s=0,fit_n=0,fit_bits=0,fit_err=0,fit_total=0,fit_soft_err=0;
    unsigned i;
    if(!s||!r2||!route||s->trace_failed)return 0;
    for(i=0;i<M09_R3_BINS;i++){
        soft_p+=s->hist[0][i];soft_s+=s->hist[1][i];
    }
    for(i=0;i<3;i++){
        fit_n+=s->fit_samples[i];fit_bits+=s->fit_bits[i];
        fit_err+=s->fit_errors[i];fit_total+=s->fit_soft_total[i];
        fit_soft_err+=s->fit_soft_error[i];
    }
    return soft_p==s->soft_bits[0] && soft_s==s->soft_bits[1] &&
      s->soft_samples[0]+s->soft_samples[1]==r2->soft_observations &&
      s->soft_bits[0]+s->soft_bits[1]==r2->soft_bits &&
      s->soft_samples[1]==r2->soft_secondary_observations &&
      s->soft_bits[1]==r2->soft_secondary_bits &&
      fit_n==r2->fit_samples && fit_bits==r2->fit_bits &&
      fit_err==r2->fit_errors && fit_total==r2->fit_soft_total &&
      fit_soft_err==r2->fit_soft_error &&
      s->offer_veto==r2->holdback_facch_veto &&
      s->flush_veto==route->rc8_facch_blocked &&
      s->rc10_veto==route->rc10_crc_suppressed &&
      s->trace_rows==s->facch_crc_events+s->offer_veto+
                      s->flush_veto+s->rc10_veto;
}
static inline int gmr1_m09_r3_write(const char *stem,int bcch,int arfcn,
     int tn,int final_fn,const struct gmr1_m09_r3_stats *s,
     const struct gmr1_m09_r2_stats *r2,const struct gmr1_m09_r2_route *route)
{
    FILE *f;
    char *path;
    size_t n;
    int err=0,good;
    unsigned k,i;
    if(!stem||!s||!r2||!route)return -1;
    n=strlen(stem);
    if(!n||n>4096u)return -1;
    path=malloc(n+sizeof(".m09_voice_r3.tsv"));
    if(!path)return -1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_voice_r3.tsv",sizeof(".m09_voice_r3.tsv"));
    f=fopen(path,"w");free(path);
    if(!f)return -1;
    good=gmr1_m09_r3_balance(s,r2,route);
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\t",f)<0)err=1;
    for(k=0;k<2;k++)for(i=0;i<M09_R3_BINS;i++)
        if(fprintf(f,"soft_%s_bin%u\t",k?"secondary":"primary",i)<0)err=1;
    for(k=0;k<3;k++){
        const char *name=k==0?"primary":k==1?"secondary_strong":"secondary_weak";
        if(fprintf(f,"fit_%s_samples\tfit_%s_bits\tfit_%s_errors\t"
                 "fit_%s_weight_total\tfit_%s_weight_error\t",
                 name,name,name,name,name)<0)err=1;
    }
    if(fputs("facch_crc_events\trc8_offer_veto\trc8_flush_veto\t"
             "rc10_holdback_veto\ttrace_rows\ttrace_failed\t"
             "quality_balanced\tcipher_state\tcontent_verified\n",f)<0)err=1;
    if(fprintf(f,"%d\t%d\t%d\t%d\t",bcch,arfcn,tn,final_fn)<0)err=1;
    for(k=0;k<2;k++)for(i=0;i<M09_R3_BINS;i++)
        if(fprintf(f,"%llu\t",(unsigned long long)s->hist[k][i])<0)err=1;
    for(k=0;k<3;k++)
        if(fprintf(f,"%llu\t%llu\t%llu\t%llu\t%llu\t",
                   (unsigned long long)s->fit_samples[k],
                   (unsigned long long)s->fit_bits[k],
                   (unsigned long long)s->fit_errors[k],
                   (unsigned long long)s->fit_soft_total[k],
                   (unsigned long long)s->fit_soft_error[k])<0)err=1;
    if(fprintf(f,"%llu\t%llu\t%llu\t%llu\t%llu\t%d\t%d\t"
                 "NO_KC_MODE_UNVERIFIED\t0\n",
           (unsigned long long)s->facch_crc_events,
           (unsigned long long)s->offer_veto,
           (unsigned long long)s->flush_veto,
           (unsigned long long)s->rc10_veto,
           (unsigned long long)s->trace_rows,s->trace_failed,good)<0)err=1;
    if(fclose(f))err=1;
    return err?-1:0;
}
#endif
