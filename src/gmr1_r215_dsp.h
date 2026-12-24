/* R21.5 weak-burst independent metrics and strict decoder fallback predicate.
 * No assumptions that candidate AMBE is confirmed speech. AGPLv3+.
 */
#ifndef GMR1_R215_DSP_H
#define GMR1_R215_DSP_H
#include <math.h>
struct r215_weak_metrics {
    float energy_ratio, speech_facch_ratio, toa_diff;
    int valid, legacy_energy, legacy_uw, legacy_joint, alt_uw;
};
static inline struct r215_weak_metrics r215_weak_measure(float facch,
       float speech,float toa,float expected,float energy,float floor)
{
    struct r215_weak_metrics m={0};
    m.energy_ratio=m.speech_facch_ratio=m.toa_diff=NAN;
    if (!isfinite(facch)||!isfinite(speech)||!isfinite(toa)||
        !isfinite(expected)||!isfinite(energy)||!isfinite(floor)||
        facch<0.f||speech<0.f||energy<=0.f||floor<0.f)return m;
    m.valid=1;
    m.energy_ratio=floor>0.f ? energy/floor : INFINITY;
    m.speech_facch_ratio=facch>0.f ? speech/facch : INFINITY;
    m.toa_diff=fabsf(toa-expected);
    m.legacy_energy=energy>=floor*2.5f;
    m.legacy_uw=speech>=.30f && speech>=1.4f*facch;
    m.legacy_joint=m.legacy_energy && m.legacy_uw;
    m.alt_uw=energy>=floor*1.5f && speech>=.55f && speech>=2.f*facch;
    return m;
}
/* Only allow additional FEC-backed extraction after failed primary D18.
 * A successful legacy candidate must not be replaced by an alternative. */
static inline int r215_fec_retry_accept(int prior0,int prior1,int alt0,int alt1)
{
    return (prior0<0 || prior1<0) && alt0>=0 && alt1>=0;
}
#endif
