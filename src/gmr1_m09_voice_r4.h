/* M09 Voice R4: bounded per-FN, read-only TCH3 hypothesis quality evidence.
 * No key search, speech export, altered decoding/commit decisions or BER claim.
 * Every recorded alternative is sampled from the SAME physical burst/FN.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R4_H
#define GMR1_M09_VOICE_R4_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gmr1_m09_voice_r2.h"

#define M09_R4_PATHS 3u
#define M09_R4_FN_RING 64u
#define M09_R4_SAMPLE_MASK 63u /* 1/64 deterministic, stable per RF channel */

struct gmr1_m09_r4_slot {
    uint32_t fn, hash;
    unsigned char present, path;
};
struct gmr1_m09_r4_stats {
    uint64_t fec_by_path[3], sampled_by_path[3];
    uint64_t fn_cross_path, fn_cross_equal, fn_same_path_revisit;
    uint64_t sampled, shadow_demod_ok, shadow_decode_ok;
    uint64_t shadow_different, primary_lower_fit, shadow_lower_fit, equal_fit;
    uint64_t fallback_skips, shadow_demod_failed, shadow_decode_negative;
    uint64_t trace_rows, quality_bad_rows;
    int trace_failed, traffic_arfcn, tn;
    FILE *trace;
    struct gmr1_m09_r4_slot fn_slots[M09_R4_FN_RING];
};
struct gmr1_m09_r4_frame {
    uint32_t fn;
    int path, conv0, conv1, used_fallback;
    float toa, shadow_toa;
    unsigned soft_abs_sum, soft_low96;
    int primary_fit_errors, shadow_fit_errors;
    int shadow_demod_ok, shadow_decode_ok, frames_equal;
};
static inline const char *gmr1_m09_r4_path(int path)
{
    return path==0?"PRIMARY":path==1?"SECONDARY_STRONG":"SECONDARY_WEAK";
}
static inline unsigned gmr1_m09_r4_fingerprint(const uint8_t *a,const uint8_t *b)
{
    uint32_t v=2166136261u;
    unsigned i;
    if(!a||!b)return 0;
    for(i=0;i<20;i++) {v^=i<10?a[i]:b[i-10];v*=16777619u;}
    return v;
}
static inline int gmr1_m09_r4_selected(uint32_t fn,int arfcn,int tn)
{
    uint32_t x=fn*2654435761u ^ (uint32_t)arfcn*2246822519u ^ (uint32_t)tn*3266489917u;
    x^=x>>16;
    return (x & M09_R4_SAMPLE_MASK)==0u;
}
/* Track every FEC hypothesis in the same FN domain. A Primary and Secondary
 * route are ordinarily mutually exclusive for a physical burst; reporting
 * zero cross-path pairs is evidence about the ROUTER, not signal quality. */
static inline int gmr1_m09_r4_fec(struct gmr1_m09_r4_stats *s,uint32_t fn,
            int path,const uint8_t *f0,const uint8_t *f1)
{
    struct gmr1_m09_r4_slot *slot;
    uint32_t hash;
    if(!s || path<0 || path>2 || !f0 || !f1)return 0;
    s->fec_by_path[path]++;
    hash=gmr1_m09_r4_fingerprint(f0,f1);
    slot=&s->fn_slots[fn & (M09_R4_FN_RING-1u)];
    if(slot->present && slot->fn==fn){
        if(slot->path!=(unsigned)path){
            s->fn_cross_path++;
            if(slot->hash==hash)s->fn_cross_equal++;
        }else s->fn_same_path_revisit++;
    }
    slot->present=1;slot->fn=fn;slot->hash=hash;slot->path=(unsigned char)path;
    return gmr1_m09_r4_selected(fn,s->traffic_arfcn,s->tn);
}
static inline int gmr1_m09_r4_open(struct gmr1_m09_r4_stats *s,const char *stem,
                                    int arfcn,int tn)
{
    char *path;size_t n;
    if(!s||!stem)return -1;
    n=strlen(stem);
    if(!n||n>4096u)return s->trace_failed=1,-1;
    path=malloc(n+sizeof(".m09_frames_r4.tsv"));
    if(!path)return s->trace_failed=1,-1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_frames_r4.tsv",sizeof(".m09_frames_r4.tsv"));
    s->trace=fopen(path,"w");free(path);
    s->traffic_arfcn=arfcn;s->tn=tn;
    if(!s->trace)return s->trace_failed=1,-1;
    if(fputs("fn\ttraffic_arfcn\ttn\tpath\tprimary_conv0\tprimary_conv1\t"
             "primary_toa\tsoft_abs_mean\tsoft_le95\tprimary_fit_errors\t"
             "shadow_demod_ok\tshadow_decode_nonnegative\tshadow_toa\t"
             "shadow_fit_errors\tframes_equal\tfit_preference\t"
             "comparison_status\tcipher_state\tcontent_verified\n",s->trace)<0)
        return s->trace_failed=1,-1;
    return 0;
}
static inline int gmr1_m09_r4_record(struct gmr1_m09_r4_stats *s,
                                     const struct gmr1_m09_r4_frame *q)
{
    const char *pref="UNAVAILABLE",*state="SHADOW_DEMOD_FAILED";
    if(!s||!q||q->path<0||q->path>2)return -1;
    s->sampled++;s->sampled_by_path[q->path]++;
    if(q->used_fallback){s->fallback_skips++;state="SKIPPED_FALLBACK";}
    else if(!q->shadow_demod_ok){s->shadow_demod_failed++;}
    else {
        s->shadow_demod_ok++;
        if(!q->shadow_decode_ok){s->shadow_decode_negative++;state="SHADOW_DECODE_NEGATIVE";}
        else {
            s->shadow_decode_ok++;
            if(q->frames_equal==0)s->shadow_different++;
            if(q->shadow_fit_errors<q->primary_fit_errors){
                s->shadow_lower_fit++;pref="SHADOW_LOWER";
            }else if(q->shadow_fit_errors>q->primary_fit_errors){
                s->primary_lower_fit++;pref="PRIMARY_LOWER";
            }else{s->equal_fit++;pref="EQUAL";}
            state="SAME_FN_ALTERNATE_DEMOD";
        }
    }
    if(!s->trace){s->trace_failed=1;return -1;}
    if(q->soft_abs_sum>212u*128u || q->soft_low96>212u ||
       (q->primary_fit_errors>=0 && q->primary_fit_errors>208) ||
       (q->shadow_fit_errors>=0 && q->shadow_fit_errors>208) ||
       !isfinite(q->toa) ||
       (q->shadow_demod_ok && !isfinite(q->shadow_toa))){
        s->quality_bad_rows++;s->trace_failed=1;return -1;
    }
    if(fprintf(s->trace,"%u\t%d\t%d\t%s\t%d\t%d\t%.6g\t%.6g\t%u\t%d\t"
               "%d\t%d\t%.6g\t%d\t%d\t%s\t%s\tNO_KC_MODE_UNVERIFIED\t0\n",
             q->fn,s->traffic_arfcn,s->tn,gmr1_m09_r4_path(q->path),
             q->conv0,q->conv1,(double)q->toa,
             (double)q->soft_abs_sum/212.0,q->soft_low96,q->primary_fit_errors,
             q->shadow_demod_ok,q->shadow_decode_ok,(double)q->shadow_toa,
             q->shadow_fit_errors,q->frames_equal,pref,state)<0){
        s->trace_failed=1;return -1;
    }
    s->trace_rows++;
    return 0;
}
static inline void gmr1_m09_r4_close_trace(struct gmr1_m09_r4_stats *s)
{
    if(!s)return;
    if(s->trace){if(fclose(s->trace))s->trace_failed=1;s->trace=NULL;}
}
static inline int gmr1_m09_r4_balance(const struct gmr1_m09_r4_stats *s,
                                      const struct gmr1_m09_r2_stats *r2)
{
    if(!s||!r2||s->trace_failed||s->quality_bad_rows)return 0;
    return s->fec_by_path[0]==r2->fec_primary_ok &&
       s->fec_by_path[1]==r2->fec_secondary_strong_ok &&
       s->fec_by_path[2]==r2->fec_secondary_weak_ok &&
       s->sampled==s->trace_rows &&
       s->sampled==s->sampled_by_path[0]+s->sampled_by_path[1]+s->sampled_by_path[2] &&
       s->sampled==s->fallback_skips+s->shadow_demod_failed+s->shadow_demod_ok &&
       s->shadow_demod_ok==s->shadow_decode_negative+s->shadow_decode_ok &&
       s->shadow_decode_ok==s->primary_lower_fit+s->shadow_lower_fit+s->equal_fit &&
       s->shadow_different<=s->shadow_decode_ok &&
       s->fn_cross_equal<=s->fn_cross_path;
}
static inline int gmr1_m09_r4_write(const char *stem,int bcch,int arfcn,int tn,
              int final_fn,const struct gmr1_m09_r4_stats *s,
              const struct gmr1_m09_r2_stats *r2)
{
    char *path;size_t n;FILE *f;int bad=0;
    if(!s||!stem||!r2)return -1;
    n=strlen(stem);
    if(!n||n>4096u)return -1;
    path=malloc(n+sizeof(".m09_voice_r4.tsv"));
    if(!path)return -1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_voice_r4.tsv",sizeof(".m09_voice_r4.tsv"));
    f=fopen(path,"w");free(path);
    if(!f)return -1;
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\t"
       "fec_primary\tfec_secondary_strong\tfec_secondary_weak\t"
       "same_fn_cross_path\tsame_fn_equal\tsame_fn_same_path\t"
       "sampled_primary\tsampled_secondary_strong\tsampled_secondary_weak\t"
       "sampled\tshadow_demod_ok\tshadow_decode_nonnegative\t"
       "shadow_frames_different\tprimary_lower_fit\tshadow_lower_fit\tequal_fit\t"
       "fallback_skips\tshadow_demod_failed\tshadow_decode_negative\t"
       "trace_rows\tquality_bad_rows\ttrace_failed\tquality_balanced\t"
       "cipher_state\tcontent_verified\n",f)<0)bad=1;
#define R4U(v) (unsigned long long)(v)
    if(fprintf(f,"%d\t%d\t%d\t%d\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
       "%llu\t%llu\t%d\t%d\tNO_KC_MODE_UNVERIFIED\t0\n",
       bcch,arfcn,tn,final_fn,
       R4U(s->fec_by_path[0]),R4U(s->fec_by_path[1]),R4U(s->fec_by_path[2]),
       R4U(s->fn_cross_path),R4U(s->fn_cross_equal),R4U(s->fn_same_path_revisit),
       R4U(s->sampled_by_path[0]),R4U(s->sampled_by_path[1]),R4U(s->sampled_by_path[2]),
       R4U(s->sampled),R4U(s->shadow_demod_ok),R4U(s->shadow_decode_ok),
       R4U(s->shadow_different),R4U(s->primary_lower_fit),R4U(s->shadow_lower_fit),
       R4U(s->equal_fit),R4U(s->fallback_skips),R4U(s->shadow_demod_failed),
       R4U(s->shadow_decode_negative),R4U(s->trace_rows),R4U(s->quality_bad_rows),
       s->trace_failed,gmr1_m09_r4_balance(s,r2))<0)bad=1;
#undef R4U
    if(fclose(f))bad=1;
    return bad?-1:0;
}
#endif
