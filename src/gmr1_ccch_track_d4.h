/* Thuraya CCCH-D4: bounded autonomous STN discovery / tracking.
 * Opt-in via --ccch-d4-auto. Each chan_desc (FCCH hypothesis) owns its
 * state. Do not interpret a schedule opportunity as proof of transmission.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef THURAYA_CCCH_TRACK_D4_H
#define THURAYA_CCCH_TRACK_D4_H
#include <math.h>
#include <string.h>

#define CCCH_D4_STNS 24

/* A CRC by itself can occur on noise in a long multi-STN search. Require
 * physical evidence for automatic actions (not for diagnostic CSV rows).
 * This is a confidence policy, not a GMR-1 normative decoding rule. */
static int
ccch_d4_confirm(int crc, float dc6_score, float bcch_score, int occupied,
                float min_score)
{
    if (crc != 0 || !isfinite(dc6_score) || dc6_score < min_score)
        return 0;
    if (occupied < 5)
        return 0;
    if (isfinite(bcch_score) && dc6_score < bcch_score + 0.10f)
        return 0;
    return 1;
}

/* Scan budget per eligible frame, 1..24. Recent CRC-confirmed STNs get up to
 * two priority slots, but ALWAYS reserve room for round-robin discovery.
 * Budget 24 covers all 24 STNs on EVERY eligible frame. A smaller budget
 * can miss one-shot assignments; it trades completeness for CPU time.
 * 0 means no valid plan (e.g. configuration not yet decoded). */
static int
ccch_d4_make_plan(struct chan_desc *cd, int out[CCCH_D4_STNS])
{
    int chosen[CCCH_D4_STNS] = {0};
    int i, n = 0, best, hot_cap, taken_hot = 0;
    int budget = (int)cd->ccch_d4_budget;
    unsigned now = (unsigned)cd->fn;

    if (!cd->ccch_d4_auto || !cd->ccch_d2_conf_valid ||
        !cd->ccch_si_ready || budget < 1 || budget > CCCH_D4_STNS)
        return 0;

    /* At budget==1, alternate confirmed STN with discovery: no starvation. */
    hot_cap = budget > 1 ? (budget - 1 < 2 ? budget - 1 : 2)
                         : ((cd->ccch_d4_frames & 1u) ? 1 : 0);
    while (taken_hot < hot_cap) {
        best = -1;
        for (i = 0; i < CCCH_D4_STNS; i++) {
            unsigned age;
            if (chosen[i] || !cd->ccch_d4_hits[i]) continue;
            if (now < cd->ccch_d4_last_fn[i]) continue;
            age = now - cd->ccch_d4_last_fn[i];
            if (age > cd->ccch_d4_hold_frames) continue;
            if (best < 0 ||
                cd->ccch_d4_hits[i] > cd->ccch_d4_hits[best] ||
                (cd->ccch_d4_hits[i] == cd->ccch_d4_hits[best] &&
                 cd->ccch_d4_last_fn[i] > cd->ccch_d4_last_fn[best]))
                best = i;
        }
        if (best < 0) break;
        out[n++] = best;
        chosen[best] = 1;
        taken_hot++;
    }

    /* Round-robin remaining slots. Cursor advances past last VISITED STN,
     * not by absolute frame count, so high priority cannot starve others. */
    i = 0;
    while (n < budget && i < CCCH_D4_STNS) {
        unsigned stn = (cd->ccch_d4_cursor + (unsigned)i) % CCCH_D4_STNS;
        i++;
        if (chosen[stn]) continue;
        out[n++] = (int)stn;
        chosen[stn] = 1;
    }
    cd->ccch_d4_cursor = (cd->ccch_d4_cursor + (unsigned)i) % CCCH_D4_STNS;
    return n;
}

/* Allow full state reset only at the beginning of a FCCH hypothesis;
 * the receiver's per-hypothesis chan_desc is already independently copied. */
static void
ccch_d4_reset_hyp(struct chan_desc *cd)
{
    memset(cd->ccch_d4_hits, 0, sizeof(cd->ccch_d4_hits));
    memset(cd->ccch_d4_last_fn, 0, sizeof(cd->ccch_d4_last_fn));
    cd->ccch_d4_cursor = 0;
    cd->ccch_d4_frames = 0;
    cd->ccch_d4_trials = 0;
    cd->ccch_d4_confirmed = 0;
    cd->ccch_d4_rejected_crc = 0;
    cd->ccch_d4_imm_ass = 0;
    cd->ccch_d4_followed = 0;
    cd->ccch_d4_gsmtap = 0;
}

#endif /* THURAYA_CCCH_TRACK_D4_H */
