/* R21.7: observational frequency/TOA hypotheses for weak NT3 bursts.
 * The hypotheses are NEVER passed into the live FACCH/AMBE state. AGPLv3+.
 */
#ifndef GMR1_R217_DSP_H
#define GMR1_R217_DSP_H
#include <math.h>
#include <stdint.h>
#define R217_SWEEP_LIMIT 2048UL
#define R217_SWEEP_STEPS 3
#define R217_OFFSET_HZ 30.f
static inline float r217_hz_to_rad_sym(float hz,float symbol_rate)
{
    return isfinite(hz) && isfinite(symbol_rate) && symbol_rate>0.f ?
           (6.2831853071795864769f * hz / symbol_rate) : NAN;
}
static inline int r217_should_audit(int enabled,int edge,int holdback,int voice,
                                     unsigned long already)
{
    return enabled && edge && holdback && voice && already<R217_SWEEP_LIMIT;
}
static inline int r217_has_fec_pair(int demod_rv,int cv0,int cv1)
{
    return demod_rv>=0 && cv0>=0 && cv1>=0;
}
#endif
