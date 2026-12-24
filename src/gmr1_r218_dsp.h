/* R21.8 observer-only correlation/TOA consistency controls, AGPLv3+.
 * These metrics never authorize decoded Voice; they only help research L1.
 */
#ifndef GMR1_R218_DSP_H
#define GMR1_R218_DSP_H
#include <math.h>
#include <stddef.h>
#define R218_PROFILE_CAP 32
#define R218_TOA_TOLERANCE 0.25f
static inline int r218_toa_consistent(float detector,float demod,float tol)
{
    return isfinite(detector) && isfinite(demod) && isfinite(tol) &&
           tol>=0.f && fabsf(detector-demod)<=tol;
}
static inline int r218_profile_peak(const float *v,int n)
{
    int i,best=0;
    if(!v || n<=0 || n>R218_PROFILE_CAP)return -1;
    for(i=0;i<n;i++) {
        if(!isfinite(v[i]) || v[i]<0.f)return -1;
        if(v[i]>v[best])best=i;
    }
    return best;
}
static inline int r218_boundary_peak(int peak,int n)
{
    return peak>=0 && n>=4 && peak>=n-2;
}
#endif
