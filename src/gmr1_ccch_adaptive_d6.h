/* Thuraya GMR-1 CCCH-D6: opt-in balanced STN scheduler and measured runtime.
 * AGPL-3.0-or-later. Included once after chan_desc in gmr1_rx.c.
 * Keeps D4's 24-STN exhaustive behavior unless ccch_d6_balanced is enabled.
 * A reduced budget cannot guarantee reception of an isolated assignment.
 */
#ifndef THURAYA_CCCH_ADAPTIVE_D6_H
#define THURAYA_CCCH_ADAPTIVE_D6_H

#include <stdint.h>
#include <time.h>
#include <stdio.h>

/* Returns 0 if the OS clock is unavailable; never use the timing result
 * to select/discard bursts. clock_gettime is not on the signal path. */
static uint64_t
ccch_d6_clock_ns(clockid_t id)
{
    struct timespec ts;
    if (clock_gettime(id, &ts) != 0 || ts.tv_sec < 0)
        return 0;
    return (uint64_t)ts.tv_sec * UINT64_C(1000000000) + (uint64_t)ts.tv_nsec;
}

static uint64_t
ccch_d6_elapsed(uint64_t start, uint64_t end)
{
    return start && end >= start ? end - start : 0;
}

/* D4 counts frames AFTER the plan is built. Warmup covers exactly the
 * first N eligible frames. Followed by a full sweep every M eligible frames.
 * Default balanced profile: 16 warmup, 8-STN partial, every 8th full.
 * Round-robin and hot-STN priority are delegated to tested D4 planner.
 * All state remains local to the FCCH hypothesis.
 */
static int
ccch_d6_make_plan(struct chan_desc *cd, int out[CCCH_D4_STNS])
{
    unsigned frame, old_budget;
    int full, n;
    if (!cd->ccch_d6_auto)
        return ccch_d4_make_plan(cd, out);
    frame = cd->ccch_d4_frames;
    full = !cd->ccch_d6_balanced ||
        frame < cd->ccch_d6_warmup ||
        ((frame - cd->ccch_d6_warmup) % cd->ccch_d6_full_every) == 0;
    old_budget = cd->ccch_d4_budget;
    cd->ccch_d4_budget = full ? CCCH_D4_STNS : cd->ccch_d6_budget;
    n = ccch_d4_make_plan(cd, out);
    cd->ccch_d4_budget = old_budget;
    if (n > 0) {
        cd->ccch_d6_eligible_frames++;
        if (full) cd->ccch_d6_full_frames++;
        else cd->ccch_d6_partial_frames++;
        cd->ccch_d6_scheduled += (unsigned)n;
        cd->ccch_d6_unchecked += (unsigned)(CCCH_D4_STNS - n);
    }
    return n;
}

static void
ccch_d6_report(const struct chan_desc *cd)
{
    if (!cd->ccch_d6_auto) return;
    fprintf(stderr,
        "[CCCH-D6] fcch_align=%d mode=%s frames=%u full=%u partial=%u"
        " planned_windows=%llu unscheduled_opportunities=%llu"
        " elapsed_ccch_wall_ms=%.3f elapsed_ccch_cpu_ms=%.3f"
        " cfg_budget=%u cfg_full_every=%u cfg_warmup=%u"
        " raw_crc_ok=%u physical_confirmed=%u\n",
        cd->ccch_hyp_align,
        cd->ccch_d6_balanced ? "BALANCED" : "EXHAUSTIVE",
        cd->ccch_d6_eligible_frames,
        cd->ccch_d6_full_frames, cd->ccch_d6_partial_frames,
        cd->ccch_d6_scheduled, cd->ccch_d6_unchecked,
        (double)cd->ccch_d6_wall_ns / 1000000.0,
        (double)cd->ccch_d6_cpu_ns / 1000000.0,
        cd->ccch_d6_budget, cd->ccch_d6_full_every,
        cd->ccch_d6_warmup, cd->ccch_diag_scan_ok,
        cd->ccch_d4_confirmed);
}

#endif /* THURAYA_CCCH_ADAPTIVE_D6_H */
