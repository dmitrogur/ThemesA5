/* CCCH-D8: optional sampling profiler, opt-in full STN reception modes.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 * Uses D6 monotonic clock; never changes the demodulated bits or FEC.
 * Stage totals are for the sampled windows ONLY, not total elapsed time.
 */
#ifndef THURAYA_CCCH_PROFILE_D8_H
#define THURAYA_CCCH_PROFILE_D8_H

#include <stdint.h>
#include <stdio.h>

#define CCCH_D8_STAGE_MAP    0
#define CCCH_D8_STAGE_ENERGY 1
#define CCCH_D8_STAGE_DEMOD  2
#define CCCH_D8_STAGE_FEC    3
#define CCCH_D8_STAGE_REPORT 4
#define CCCH_D8_STAGES       5
#define CCCH_D8_STRIDE       97u /* coprime with 24 STNs */

struct ccch_d8_tick {
    uint64_t prev;
    int active;
};

static struct ccch_d8_tick
ccch_d8_start(struct chan_desc *cd)
{
    struct ccch_d8_tick tick = {0, 0};
    if (!cd->ccch_d8_profile)
        return tick;
    cd->ccch_d8_prof_windows++;
    if ((cd->ccch_d8_prof_windows % CCCH_D8_STRIDE) == 0) {
        tick.prev = ccch_d6_clock_ns(CLOCK_MONOTONIC);
        tick.active = tick.prev != 0;
        if (tick.active)
            cd->ccch_d8_prof_samples++;
    }
    return tick;
}

static void
ccch_d8_mark(struct chan_desc *cd, struct ccch_d8_tick *tick, unsigned stage)
{
    uint64_t now;
    if (!tick->active || stage >= CCCH_D8_STAGES)
        return;
    now = ccch_d6_clock_ns(CLOCK_MONOTONIC);
    if (now && now >= tick->prev) {
        cd->ccch_d8_prof_ns[stage] += now - tick->prev;
        cd->ccch_d8_prof_calls[stage]++;
    }
    tick->prev = now;
    if (!now)
        tick->active = 0;
}

static void
ccch_d8_report(const struct chan_desc *cd)
{
    static const char *stages[] = {"map", "energy", "demod", "fec", "diag_csv"};
    unsigned i;
    if (!cd->ccch_d8_mode)
        return;
    fprintf(stderr,
        "[CCCH-D8] fcch_align=%d mode=%s scan=24 cache=OFF"
        " profiled_windows=%llu sampled_windows=%llu sample_stride=%u"
        " csv_rows_suppressed=%llu\n",
        cd->ccch_hyp_align, cd->ccch_d8_fast ? "FAST_SPARSE_CSV" : "FULL_CSV",
        cd->ccch_d8_prof_windows, cd->ccch_d8_prof_samples,
        CCCH_D8_STRIDE, cd->ccch_d8_csv_suppressed);
    if (!cd->ccch_d8_profile)
        return;
    for (i = 0; i < CCCH_D8_STAGES; i++) {
        double us = cd->ccch_d8_prof_calls[i]
            ? (double)cd->ccch_d8_prof_ns[i] / (1000.0 * (double)cd->ccch_d8_prof_calls[i])
            : 0.0;
        fprintf(stderr, "[CCCH-D8-PROFILE] fcch_align=%d stage=%s"
            " measured_calls=%llu sampled_total_ms=%.6f mean_us=%.3f\n",
            cd->ccch_hyp_align, stages[i], cd->ccch_d8_prof_calls[i],
            (double)cd->ccch_d8_prof_ns[i] / 1000000.0, us);
    }
}

#endif
