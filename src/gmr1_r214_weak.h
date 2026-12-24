/* R21.4: optional, bounded experimental weak-burst *candidate* gate.
 * GNU AGPLv3-or-later. This does NOT validate Voice or suppress FACCH CRC.
 * Current weak rule from R21.3 remains the default and reference baseline.
 */
#ifndef GMR1_R214_WEAK_H
#define GMR1_R214_WEAK_H
#include <math.h>
/* A stronger Speech UW may justify testing below the legacy 2.5x DKAB
 * energy threshold. The floor is still required to limit noise admissions.
 * No TOA offset veto: independent peaks can differ in the real decoder.
 * This is experimental; an accepted probe still needs D18 demod and 16-FN
 * FACCH-CRC veto. A candidate can never be called verified speech here. */
static inline int r214_weak_strong_uw(float facch_raw,float speech_raw,
                                      float speech_toa,float expected_toa,
                                      float energy,float dkab_floor)
{
    if(!isfinite(facch_raw)||!isfinite(speech_raw)||
       !isfinite(speech_toa)||!isfinite(expected_toa)||
       !isfinite(energy)||!isfinite(dkab_floor)||
       facch_raw<0.f||speech_raw<0.f||energy<=0.f||dkab_floor<0.f)
        return 0;
    if(energy < dkab_floor * 1.5f)return 0;
    if(speech_raw < 0.55f)return 0;
    if(speech_raw < 2.0f * facch_raw)return 0;
    return 1;
}
/* Preserve the complete legacy acceptance set; never reject an R21.3
 * candidate when experimental mode is enabled. */
static inline int r214_weak_accept(int legacy_accept,int experimental,
                                    int high_confidence)
{
    return !!legacy_accept || (!!experimental && !!high_confidence);
}
#endif
