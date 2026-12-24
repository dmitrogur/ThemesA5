/* M09 Voice R2: bounded observational TCH3 evidence and loss accounting.
 * This header contains no demodulator, AMBE, key material or cryptographic
 * logic. All exported values are metadata, never proof of clear speech.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_R2_H
#define GMR1_M09_VOICE_R2_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct gmr1_m09_r2_stats {
    uint64_t fec_primary_ok, fec_secondary_ok;
    uint64_t fec_secondary_weak_ok, fec_secondary_strong_ok;
    uint64_t holdback_attempted, holdback_accepted;
    uint64_t holdback_no_active, holdback_wrong_base, holdback_facch_veto;
    uint64_t holdback_duplicate, holdback_other_reject;
    uint64_t direct_attempted, direct_written;
    uint64_t callback_attempted, callback_written, callback_failed;
    uint64_t soft_observations, soft_bits, soft_abs_sum, soft_low32;
    uint64_t soft_secondary_observations, soft_secondary_bits;
    uint64_t soft_secondary_abs_sum, soft_secondary_low32;
    uint64_t fit_samples, fit_bits, fit_errors, fit_soft_total, fit_soft_error;
    uint64_t fit_skipped_fallback, fit_errors_le8, fit_errors_9_24, fit_errors_gt24;
};
struct gmr1_m09_r2_route {
    uint64_t rc8_accepted, rc8_forwarded, rc8_facch_blocked, rc8_duplicate;
    uint64_t rc10_offered, rc10_emitted, rc10_crc_suppressed;
    uint64_t rc10_rejected, rc10_overflow;
    uint64_t d11_pairs;
};

/* Statistical soft-bit strength only.  <32 is an engineering cutoff, not BER.
 * The D18 soft representation is signed int8, with magnitudes up to 128. */
static inline void gmr1_m09_r2_soft(struct gmr1_m09_r2_stats *s,
                                     const int8_t *bits,unsigned n)
{
    unsigned i;
    if(!s||!bits||!n)return;
    s->soft_observations++;
    s->soft_bits+=n;
    for(i=0;i<n;i++){
        int x=(int)bits[i];
        unsigned a=(unsigned)(x<0 ? -x : x);
        s->soft_abs_sum+=a;
        if(a<32u)s->soft_low32++;
    }
}
/* Re-encoded best-path agreement, not independent speech FEC/CRC evidence.
 * The four uncoded status bits are excluded by the existing R20 function. */
static inline void gmr1_m09_r2_fit(struct gmr1_m09_r2_stats *s,
                                   unsigned bits,unsigned errors,
                                   unsigned long long soft_total,
                                   unsigned long long soft_error)
{
    if(!s||bits!=208u||errors>bits||soft_error>soft_total)return;
    s->fit_samples++;
    s->fit_bits+=bits;
    s->fit_errors+=errors;
    s->fit_soft_total+=soft_total;
    s->fit_soft_error+=soft_error;
    if(errors<=8u)s->fit_errors_le8++;
    else if(errors<=24u)s->fit_errors_9_24++;
    else s->fit_errors_gt24++;
}
static inline uint64_t gmr1_m09_r2_offer_rejected(const struct gmr1_m09_r2_stats *s)
{
    return s->holdback_no_active+s->holdback_wrong_base+
           s->holdback_facch_veto+s->holdback_duplicate+
           s->holdback_other_reject;
}
/* Applies to the native R8 holdback route; other legacy routing is recorded
 * separately and must not be silently interpreted as R8-equivalent. */
static inline int gmr1_m09_r2_balance(const struct gmr1_m09_r2_stats *s,
                                      const struct gmr1_m09_r2_route *r)
{
    if(!s||!r)return 0;
    if(s->fec_primary_ok+s->fec_secondary_ok !=
       s->holdback_attempted+s->direct_attempted)return 0;
    if(s->holdback_attempted!=s->holdback_accepted+
       gmr1_m09_r2_offer_rejected(s))return 0;
    if(s->holdback_accepted!=r->rc8_accepted)return 0;
    if(r->rc8_accepted!=r->rc8_forwarded+r->rc8_facch_blocked)return 0;
    if(r->rc8_forwarded!=r->rc10_offered)return 0;
    if(r->rc10_offered!=r->rc10_emitted+r->rc10_crc_suppressed+
       r->rc10_rejected)return 0;
    if(s->callback_attempted!=r->rc10_emitted ||
       s->callback_written> s->callback_attempted ||
       s->callback_failed> s->callback_attempted)return 0;
    if(s->callback_written+s->direct_written!=r->d11_pairs)return 0;
    if(s->fit_samples!=s->fit_errors_le8+s->fit_errors_9_24+
       s->fit_errors_gt24 || s->fit_errors> s->fit_bits ||
       s->fit_soft_error>s->fit_soft_total)return 0;
    if(s->soft_low32>s->soft_bits ||
       s->fec_secondary_weak_ok+s->fec_secondary_strong_ok !=s->fec_secondary_ok ||
       s->soft_secondary_observations>s->soft_observations ||
       s->soft_secondary_bits>s->soft_bits ||
       s->soft_secondary_abs_sum>s->soft_abs_sum ||
       s->soft_secondary_low32>s->soft_low32)return 0;
    return 1;
}
static inline const char *gmr1_m09_r2_status(uint64_t pairs,int output_failed)
{
    if(output_failed)return "OUTPUT_ERROR";
    return pairs ? "CANDIDATE_ONLY_NO_KC" : "NO_AMBE_CANDIDATE_NO_KC";
}
static inline int gmr1_m09_r2_write(const char *stem,int bcch,int arfcn,
        int tn,int final_fn,const char *why,
        const struct gmr1_m09_r2_stats *s,
        const struct gmr1_m09_r2_route *r,int output_failed)
{
    FILE *f;
    char *path;
    size_t n;
    int bad=0,balanced;
    if(!stem||!why||!s||!r)return -1;
    n=strlen(stem);
    if(!n||n>4096u || n>(size_t)-1-32)return -1;
    path=malloc(n+32);
    if(!path)return -1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_voice_r2.tsv",sizeof(".m09_voice_r2.tsv"));
    f=fopen(path,"w");
    free(path);
    if(!f)return -1;
    balanced=gmr1_m09_r2_balance(s,r);
    if(fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\tclose_reason\t"
      "fec_primary_ok\tfec_secondary_ok\tholdback_attempted\tholdback_accepted\t"
      "holdback_no_active\tholdback_wrong_base\tholdback_facch_veto\t"
      "holdback_duplicate\tholdback_other_reject\tdirect_attempted\tdirect_written\t"
      "rc8_accepted\trc8_forwarded\trc8_facch_blocked\trc8_duplicate\t"
      "rc10_offered\trc10_emitted\trc10_crc_suppressed\trc10_rejected\trc10_overflow\t"
      "callback_attempted\tcallback_written\tcallback_failed\td11_pairs\t"
      "soft_observations\tsoft_bits\tsoft_abs_sum\tsoft_low32\t"
      "fit_samples\tfit_bits\tfit_errors\tfit_soft_total\tfit_soft_error\t"
      "fit_skipped_fallback\tfit_errors_le8\tfit_errors_9_24\tfit_errors_gt24\t"
      "fec_secondary_weak_ok\tfec_secondary_strong_ok\t"
      "soft_secondary_observations\tsoft_secondary_bits\t"
      "soft_secondary_abs_sum\tsoft_secondary_low32\t"
      "pipeline_balanced\toutput_failed\tcipher_state\tcontent_verified\tresult_status\n",f)<0)bad=1;
#define M09_R2_U(x) (unsigned long long)(x)
    if(!bad && fprintf(f,"%d\t%d\t%d\t%d\t%s\t",bcch,arfcn,tn,final_fn,why)<0)bad=1;
    if(!bad && fprintf(f,
      "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t",
      M09_R2_U(s->fec_primary_ok),M09_R2_U(s->fec_secondary_ok),
      M09_R2_U(s->holdback_attempted),M09_R2_U(s->holdback_accepted),
      M09_R2_U(s->holdback_no_active),M09_R2_U(s->holdback_wrong_base),
      M09_R2_U(s->holdback_facch_veto),M09_R2_U(s->holdback_duplicate),
      M09_R2_U(s->holdback_other_reject),M09_R2_U(s->direct_attempted),
      M09_R2_U(s->direct_written))<0)bad=1;
    if(!bad && fprintf(f,
      "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
      "%llu\t%llu\t%llu\t%llu\t",
      M09_R2_U(r->rc8_accepted),M09_R2_U(r->rc8_forwarded),
      M09_R2_U(r->rc8_facch_blocked),M09_R2_U(r->rc8_duplicate),
      M09_R2_U(r->rc10_offered),M09_R2_U(r->rc10_emitted),
      M09_R2_U(r->rc10_crc_suppressed),M09_R2_U(r->rc10_rejected),
      M09_R2_U(r->rc10_overflow),M09_R2_U(s->callback_attempted),
      M09_R2_U(s->callback_written),M09_R2_U(s->callback_failed),
      M09_R2_U(r->d11_pairs))<0)bad=1;
    if(!bad && fprintf(f,
      "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t",
      M09_R2_U(s->soft_observations),M09_R2_U(s->soft_bits),
      M09_R2_U(s->soft_abs_sum),M09_R2_U(s->soft_low32),
      M09_R2_U(s->fit_samples),M09_R2_U(s->fit_bits),
      M09_R2_U(s->fit_errors),M09_R2_U(s->fit_soft_total),
      M09_R2_U(s->fit_soft_error),M09_R2_U(s->fit_skipped_fallback),
      M09_R2_U(s->fit_errors_le8),M09_R2_U(s->fit_errors_9_24),
      M09_R2_U(s->fit_errors_gt24))<0)bad=1;
    if(!bad && fprintf(f,"%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%d\t%d\t",
      M09_R2_U(s->fec_secondary_weak_ok),
      M09_R2_U(s->fec_secondary_strong_ok),
      M09_R2_U(s->soft_secondary_observations),
      M09_R2_U(s->soft_secondary_bits),
      M09_R2_U(s->soft_secondary_abs_sum),
      M09_R2_U(s->soft_secondary_low32),balanced,output_failed)<0)bad=1;
    if(!bad && fprintf(f,"NO_KC_MODE_UNVERIFIED\t0\t%s\n",
            gmr1_m09_r2_status(r->d11_pairs,output_failed))<0)bad=1;
#undef M09_R2_U
    if(fclose(f))bad=1;
    return bad ? -1 : 0;
}
#endif
