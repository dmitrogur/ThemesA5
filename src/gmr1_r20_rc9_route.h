/* R20.0 RC9 - candidate Speech routing for R20 multi-follow only.
 * The normal D18 Speech selection and existing AMBE encoder are untouched.
 * Sync-power values are normalised by the SDR correlation function; no
 * direct comparison with FACCH CRC or a Speech CRC is implied here.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_R20_RC9_ROUTE_H
#define GMR1_R20_RC9_ROUTE_H
#include <math.h>

/* A candidate is an attempt to extract AMBE, NOT evidence of Voice.
 * Do not use an arbitrary |speech_toa-expected_toa| <=1.25 hard veto:
 * on IQ05 two independent sync peak hypotheses can have different TOA.
 * Bounds and finite checks are still required to reject corrupt scores.
 * The decoders separately verify their own demodulation and keep FACCH CRC
 * priority in the 4-FN buffering stage.
 */
static inline int r20_rc9_voice_candidate(float facch_raw, float speech_raw,
                                          float speech_toa, float expected_toa,
                                          int weak, float energy, float dkab_floor)
{
    if (!isfinite(facch_raw) || !isfinite(speech_raw) ||
        !isfinite(speech_toa) || !isfinite(expected_toa) ||
        !isfinite(energy) || !isfinite(dkab_floor)) return 0;
    if (facch_raw < 0.f || speech_raw < 0.f || energy <= 0.f ||
        dkab_floor < 0.f) return 0;
    /* Independent sync peaks are searched in an IQ window. The score
     * provider's returned 0..search-window TOA need not equal the FACCH
     * reference TOA, so do not impose a fixed offset coincidence here.
     * This intentionally conservative correlation floor is heuristic.
     */
    if (weak) {
        /* DKAB still dominates weak energy. Rescue only a compelling
         * Speech UW and sufficient SNR relative to the tracked floor. */
        if (energy < dkab_floor * 2.5f) return 0;
        return speech_raw >= 0.30f && speech_raw >= 1.4f * facch_raw;
    }
    /* The normal classifier already handles clear Speech. For a burst
     * classified as FACCH, admit a second non-authoritative Speech path
     * if its raw UW correlation is plausible.  FACCH CRC later vetoes it. */
    return speech_raw >= 0.20f && speech_raw >= 0.60f * facch_raw;
}
#endif
