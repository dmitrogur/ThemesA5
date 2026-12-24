/* R21.3: selected-FCCH gating and pure diagnostic of the existing weak
 * Speech admission rule. AGPL-3.0-or-later. No RF heuristics relaxed. */
#ifndef GMR1_R213_FAST_H
#define GMR1_R213_FAST_H
#include <math.h>
static inline int r213_selected_fcch_match(int selected_only,
                                           unsigned selected, int sample)
{
    return !selected_only || (selected && sample>=0 && (unsigned)sample==selected);
}
enum r213_weak_gate {
    R213_WEAK_GATE_ACCEPT=0,
    R213_WEAK_GATE_INVALID=1,
    R213_WEAK_GATE_ENERGY=2,
    R213_WEAK_GATE_UW=3
};
/* Mirrors RC9 weak gate exactly; distinguishes why zero weak probes passed.
 * Scores are only hypotheses, not verified speech. */
static inline int r213_weak_gate_reason(float facch_raw,float speech_raw,
                  float speech_toa,float expected_toa,float energy,float floor)
{
    if(!isfinite(facch_raw)||!isfinite(speech_raw)||!isfinite(speech_toa)||
       !isfinite(expected_toa)||!isfinite(energy)||!isfinite(floor)||
       facch_raw<0.f||speech_raw<0.f||energy<=0.f||floor<0.f)
        return R213_WEAK_GATE_INVALID;
    if(energy<floor*2.5f)return R213_WEAK_GATE_ENERGY;
    if(speech_raw<0.30f||speech_raw<1.4f*facch_raw)
        return R213_WEAK_GATE_UW;
    return R213_WEAK_GATE_ACCEPT;
}
#endif
