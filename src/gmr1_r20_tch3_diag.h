/* R20 RC5: diagnostic CSV semantics only. The detector score calculation
 * remains in its original DSP implementation and is observation-only. */
#ifndef GMR1_R20_TCH3_DIAG_H
#define GMR1_R20_TCH3_DIAG_H
#include <math.h>
#include <stdio.h>
#include <stdint.h>

struct r20_tch3_diag_row {
    unsigned bcch, arfcn, tn;
    unsigned long record_id;
    int assignment_fn, hypothesis_align, fn, expected_toa;
    float energy, threshold;
    int energy_dkab; /* branch actually executed (before detector) */
    int actual_type, actual_sync, actual_rv;
    int probe_type, probe_sync, probe_rv;
    float raw_facch, raw_speech, weighted_facch, weighted_speech;
    float toa_facch, toa_speech;
    int sync_facch, sync_speech;
};

/* A raw margin is the signed Speech minus FACCH correlation metric.
 * A ratio or score is NOT a calibrated confidence or proof of Voice. */
static inline int r20_tch3_diag_write(FILE *fp,
                                     const struct r20_tch3_diag_row *r)
{
    const char *decision;
    int mismatch;
    if (!fp || !r) return -1;
    decision = r->energy_dkab ? "ENERGY_DKAB" :
        r->actual_rv < 0 ? "DETECT_ERROR" :
        r->actual_type == 0 ? "FACCH" :
        r->actual_type == 1 ? "SPEECH" : "OTHER";
    mismatch = !r->energy_dkab && r->actual_rv >= 0 &&
        (r->probe_rv != r->actual_rv ||
         (r->probe_rv >= 0 &&
          (r->actual_type != r->probe_type ||
           r->actual_sync != r->probe_sync)));
    return fprintf(fp,
        "%u,%d,%lu,%d,%u,%u,%d,%d,%.9g,%.9g,%d,%s,"
        "%d,%d,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,"
        "%.9g,%.9g,%d,%d,%.9g,%.9g,%d\n",
        r->bcch,r->hypothesis_align,r->record_id,r->assignment_fn,
        r->arfcn,r->tn,r->fn,r->expected_toa,
        r->energy,r->threshold,r->energy_dkab,decision,
        r->actual_type,r->actual_sync,r->actual_rv,
        r->probe_type,r->probe_sync,r->probe_rv,
        r->raw_facch,r->raw_speech,r->weighted_facch,r->weighted_speech,
        r->toa_facch,r->toa_speech,r->sync_facch,r->sync_speech,
        r->raw_speech-r->raw_facch,
        r->weighted_speech-r->weighted_facch,mismatch) < 0 ? -1 : 0;
}
static inline int r20_tch3_diag_header(FILE *fp)
{
    if (!fp) return -1;
    return fputs("bcch,hyp_align,record_id,assignment_fn,arfcn,tn,fn,"
                "expected_toa,energy,threshold,energy_gate_dkab,decision,"
                "actual_type,actual_sync,actual_rv,probe_type,probe_sync,"
                "probe_rv,facch_raw,speech_raw,facch_weighted,"
                "speech_weighted,facch_toa,speech_toa,facch_sync,"
                "speech_sync,raw_speech_minus_facch,"
                "weighted_speech_minus_facch,detector_mismatch\n",fp) == EOF ? -1 : 0;
}
#endif
