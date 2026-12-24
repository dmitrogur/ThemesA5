/* R21.6: bounded TOA boundary-reacquisition and independent demod quality audit.
 * A convolutional best path is NOT a speech CRC. AGPLv3+.
 */
#ifndef GMR1_R216_DSP_H
#define GMR1_R216_DSP_H
#include <math.h>
#include <stdint.h>
/* The early/late interpolator needs one sample either side of the peak.
 * Therefore the last well-supported peak is w-2, NOT w-1.
 */
static inline int r216_right_guard(float toa,int window_positions)
{
    return window_positions>=4 && isfinite(toa) &&
           toa>=(float)(window_positions-2)-0.25f &&
           toa<=(float)(window_positions-2)+0.25f;
}
static inline int r216_audit_better(double primary_ber,double alternate_ber)
{
    return isfinite(primary_ber) && isfinite(alternate_ber) &&
           primary_ber>=0.0 && alternate_ber>=0.0 &&
           alternate_ber+0.02<primary_ber;
}
/* An alternative best-path is not proof of a real speech frame. */
static inline int r216_audit_disagree(const uint8_t *a,const uint8_t *b,
                                     unsigned n)
{
    unsigned i; if(!a||!b)return 0;
    for(i=0;i<n;i++)if(a[i]!=b[i])return 1;
    return 0;
}
#endif
