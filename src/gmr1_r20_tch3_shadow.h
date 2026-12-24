/* R20.0 RC7: read-only TCH3 counterfactual demod/FEC evidence.
 * No payload, AMBE, cipher keys or subscriber identifiers in this trace.
 * These measurements are NOT proof of speech or an actual voice call.
 * GNU AGPL-3.0-or-later. */
#ifndef GMR1_R20_TCH3_SHADOW_H
#define GMR1_R20_TCH3_SHADOW_H
#include <stdio.h>
#include <stdint.h>
#include <math.h>

struct r20_tch3_shadow_soft {
    double mean_abs;
    unsigned low32;
};
static inline struct r20_tch3_shadow_soft
r20_tch3_shadow_measure(const int8_t *ebits, unsigned n)
{
    struct r20_tch3_shadow_soft q={0};
    unsigned long total=0;
    unsigned i;
    if (!ebits || !n) return q;
    for(i=0;i<n;i++) {
        int v=(int)ebits[i];
        if (v<0) v=-v; /* valid for -128 as well */
        total+=(unsigned)v;
        if (v<32) q.low32++;
    }
    q.mean_abs=(double)total/(double)n;
    return q;
}
/* Compare a decoder's 212-bit re-encoded hypothesis with the ORIGINAL
 * demodulated softbits; the 4 status bits carry no speech redundancy.
 * This is a goodness-of-fit measurement, NOT an independent CRC.  A
 * random burst will always have a Viterbi best-path and must not be
 * identified as speech from this statistic alone.  Caller must encode
 * with the SAME mode and cipher hypothesis that it used for decoding.
 */
struct r20_tch3_reencode_quality {
    unsigned compared, errors;
    unsigned long long soft_total, soft_error;
    double hard_ber, soft_error_ratio;
};
static inline struct r20_tch3_reencode_quality
r20_tch3_shadow_reencode_quality(const int8_t *soft,
                                 const uint8_t *encoded, unsigned n)
{
    struct r20_tch3_reencode_quality q={0};
    unsigned i;
    q.hard_ber=q.soft_error_ratio=NAN;
    if (!soft || !encoded || n != 212u) return q;
    for (i=0; i<n; i++) {
        unsigned strength;
        unsigned decoded_bit;
        if (i >= 52u && i < 56u) continue; /* 4 uncoded status bits */
        strength=soft[i]<0 ? (unsigned)(-(int)soft[i]) : (unsigned)soft[i];
        decoded_bit=soft[i]<0;
        q.compared++;
        q.soft_total+=strength;
        if (decoded_bit!=(unsigned)(encoded[i]&1u)) {
            q.errors++;
            q.soft_error+=strength;
        }
    }
    q.hard_ber=(double)q.errors/(double)q.compared;
    if (q.soft_total)
        q.soft_error_ratio=(double)q.soft_error/(double)q.soft_total;
    return q;
}

struct r20_tch3_shadow_row {
    unsigned bcch, arfcn, tn;
    int hyp_align, assignment_fn, fn, expected_toa;
    unsigned long record_id;
    double energy, threshold;
    int energy_gate_dkab, actual_type;
    int facch_rv, facch_sync;
    double facch_toa, facch_mean_abs;
    unsigned facch_low32;
    int speech_rv, speech_sync;
    double speech_toa, speech_mean_abs;
    unsigned speech_low32;
    int speech_conv0, speech_conv1; /* unvalidated A5/0 hypothesis */
    int facch_block_complete, facch_crc, facch_conv;
    int facch_drop_kind;
    /* RC7 extra metadata: no user content or AMBE frames are exported. */
    int facch_base_fn, facch_lapsat_valid, facch_lapsat_format;
    int speech_reencode_bits, speech_reencode_errors;
    double speech_reencode_hard_ber, speech_reencode_soft_error_ratio;
    int speech_cipher_hypothesis; /* 0=no keystream (unverified), 1=known Kc A5 */
};
/* RC7 extends the RC6 29-column CSV by 8 append-only evidence columns.
 * A FACCH CRC applies only to a COMPLETE group
 * of 4 independent demodulated FN-aligned bursts; -1=not attempted.
 * Nonnegative speech conv results are NOT a CRC or speech proof. */
static inline int r20_tch3_shadow_header(FILE *fp)
{
    return !fp || fputs(
      "bcch,hyp_align,record_id,assignment_fn,arfcn,tn,fn,expected_toa,"
      "energy,threshold,energy_gate_dkab,actual_type,"
      "facch_rv,facch_sync,facch_toa,facch_mean_abs,facch_low32,"
      "speech_rv,speech_sync,speech_toa,speech_mean_abs,speech_low32,"
      "speech_conv0,speech_conv1,facch_block_complete,facch_crc,"
      "facch_conv,facch_drop_kind,energy_ratio,"
      "facch_base_fn,facch_lapsat_valid,facch_lapsat_format,"
      "speech_reencode_bits,speech_reencode_errors,"
      "speech_reencode_hard_ber,speech_reencode_soft_error_ratio,"
      "speech_cipher_hypothesis\n",fp)==EOF ? -1 : 0;
}
static inline int r20_tch3_shadow_write(FILE *fp,
                                         const struct r20_tch3_shadow_row *r)
{
    if (!fp || !r) return -1;
    return fprintf(fp,
      "%u,%d,%lu,%d,%u,%u,%d,%d,%.9g,%.9g,%d,%d,"
      "%d,%d,%.9g,%.9g,%u,%d,%d,%.9g,%.9g,%u,"
      "%d,%d,%d,%d,%d,%d,%.9g,"
      "%d,%d,%d,%d,%d,%.9g,%.9g,%d\n",
      r->bcch,r->hyp_align,r->record_id,r->assignment_fn,r->arfcn,
      r->tn,r->fn,r->expected_toa,r->energy,r->threshold,
      r->energy_gate_dkab,r->actual_type,
      r->facch_rv,r->facch_sync,r->facch_toa,r->facch_mean_abs,
      r->facch_low32,r->speech_rv,r->speech_sync,
      r->speech_toa,r->speech_mean_abs,r->speech_low32,
      r->speech_conv0,r->speech_conv1,
      r->facch_block_complete,r->facch_crc,r->facch_conv,
      r->facch_drop_kind,r->threshold>0 ? r->energy/r->threshold : NAN,
      r->facch_base_fn,r->facch_lapsat_valid,r->facch_lapsat_format,
      r->speech_reencode_bits,r->speech_reencode_errors,
      r->speech_reencode_hard_ber,r->speech_reencode_soft_error_ratio,
      r->speech_cipher_hypothesis
    ) < 0 ? -1 : 0;
}
#endif
