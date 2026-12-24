/* Thuraya / CCCH-D9: fast DC6 synchronization with opt-in bit-exact verifier.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 * Included once by gmr1_rx.c after chan_desc, D8 profile helper, before
 * gmr1_ccch_diag.h.  Not used for FCCH, BCCH, TCH or legacy CCCH modes.
 */
#ifndef THURAYA_GMR1_CCCH_FAST_D9_H
#define THURAYA_GMR1_CCCH_FAST_D9_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

extern int gmr1_pi4cxpsk_demod_dc6_fast(
    struct gmr1_pi4cxpsk_burst *, struct osmo_cxvec *, int, float,
    sbit_t *, int *, float *, float *);

/* A failed verification uses ORIGINAL demod output, never unchecked fast
 * bits.  The verifier is intentionally expensive; run it for regression. */
static int
ccch_d9_demod(struct chan_desc *cd, struct osmo_cxvec *burst,
              sbit_t *bits, int *sync_id, float *toa, float *residual)
{
    int rv;
    if (!cd->ccch_d9_fast)
        return gmr1_pi4cxpsk_demod(&gmr1_dc6_burst, burst, cd->sps,
                                    -cd->freq_err, bits, sync_id, toa, residual);
    cd->ccch_d9_fast_calls++;
    /* The fast library function falls back internally for unexpected
     * windows or multi-training-sequence burst formats. */
    if (burst->len - gmr1_dc6_burst.len * cd->sps + 1 > 64 ||
        burst->len - gmr1_dc6_burst.len * cd->sps + 1 < 1 ||
        gmr1_dc6_burst.sync[1] != NULL)
        cd->ccch_d9_fallback_windows++;
    rv = gmr1_pi4cxpsk_demod_dc6_fast(&gmr1_dc6_burst, burst, cd->sps,
                                       -cd->freq_err, bits, sync_id, toa,
                                       residual);
    if (cd->ccch_d9_verify) {
        sbit_t reference[432];
        int sid_ref = -1, rv_ref;
        float toa_ref = NAN, residual_ref = NAN;
        int differs;
        rv_ref = gmr1_pi4cxpsk_demod(&gmr1_dc6_burst, burst, cd->sps,
                                      -cd->freq_err, reference, &sid_ref,
                                      &toa_ref, &residual_ref);
        cd->ccch_d9_verified++;
        differs = rv != rv_ref;
        if (!differs && rv == 0) {
            differs = (*sync_id != sid_ref ||
                       memcmp(bits, reference, sizeof(reference)) != 0 ||
                       memcmp(toa, &toa_ref, sizeof(toa_ref)) != 0 ||
                       memcmp(residual, &residual_ref,
                              sizeof(residual_ref)) != 0);
        }
        if (differs) {
            cd->ccch_d9_mismatches++;
            fprintf(stderr,
                "[CCCH-D9] DEMOD_MISMATCH fcch_align=%d fn=%d stn=%d"
                " fast_rv=%d ref_rv=%d; using reference result\n",
                cd->ccch_hyp_align, cd->fn, cd->ccch_d9_current_stn,
                rv, rv_ref);
            if (!rv_ref) {
                memcpy(bits, reference, sizeof(reference));
                *sync_id = sid_ref;
                *toa = toa_ref;
                *residual = residual_ref;
            }
            return rv_ref;
        }
    }
    return rv;
}

static void
ccch_d9_report(const struct chan_desc *cd)
{
    if (!cd->ccch_d9_fast)
        return;
    fprintf(stderr,
        "[CCCH-D9] fcch_align=%d mode=%s scan=24 fast_demod_calls=%llu"
        " stack_fallback_windows=%llu verified=%llu mismatches=%llu\n",
        cd->ccch_hyp_align,
        cd->ccch_d9_verify ? "FAST_VERIFIED" : "FAST",
        cd->ccch_d9_fast_calls, cd->ccch_d9_fallback_windows,
        cd->ccch_d9_verified, cd->ccch_d9_mismatches);
}
#endif
