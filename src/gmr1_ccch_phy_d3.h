/* Thuraya CCCH-D3: bounded, observational slot-energy discriminator.
 * This is NOT a BACH 6PSK demodulator and NOT proof of burst type.
 * Included ONCE, after chan_desc, before gmr1_ccch_diag.h.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef THURAYA_CCCH_PHY_D3_H
#define THURAYA_CCCH_PHY_D3_H

#include <math.h>
#include <complex.h>
#include <stdio.h>

#define CCCH_D3_SLOT_COUNT 6
#define CCCH_D3_SLOT_SYMS 39

struct ccch_d3_envelope {
    float slot_db[CCCH_D3_SLOT_COUNT];
    int occupied;
    float max_to_min_db;
    int valid;
};

static void
ccch_d3_envelope(const struct osmo_cxvec *win, int sps, float toa,
                 struct ccch_d3_envelope *out)
{
    int k, s;
    float power[CCCH_D3_SLOT_COUNT] = {0.0f};
    float maximum = 0.0f, minimum = INFINITY;
    int origin;

    for (k=0; k<CCCH_D3_SLOT_COUNT; k++) out->slot_db[k]=NAN;
    out->occupied=0; out->valid=0; out->max_to_min_db=NAN;
    if (!win || !win->data || sps <= 0 || sps > 16 || !isfinite(toa)) return;
    origin=(int)lroundf(toa);
    /* Compare six 39-symbol intervals. Skip first and last two symbols
     * so that pulse-shaping and slot transitions don't dominate. */
    for(k=0; k<CCCH_D3_SLOT_COUNT; k++) {
        double sum=0.0;
        int count=0;
        for(s=2*sps; s<37*sps; s++) {
            int idx=origin+(CCCH_D3_SLOT_SYMS*k*sps)+s;
            float complex z;
            if(idx<0 || idx>=win->len) return;
            z=win->data[idx];
            sum+=(double)crealf(z)*crealf(z)+(double)cimagf(z)*cimagf(z);
            count++;
        }
        power[k]=(float)(sum/(double)count);
        if(!isfinite(power[k]) || power[k]<0.0f) return;
        if(power[k]>maximum) maximum=power[k];
        if(power[k]<minimum) minimum=power[k];
    }
    if(!(maximum>0.0f)) return;
    for(k=0;k<CCCH_D3_SLOT_COUNT;k++) {
        out->slot_db[k]=10.0f*log10f(fmaxf(power[k],1e-30f));
        /* Relative 6-slot occupancy; not an absolute RF/noise detection. */
        if(power[k]>=maximum*0.35f) out->occupied++;
    }
    out->max_to_min_db=10.0f*log10f(maximum/fmaxf(minimum,1e-30f));
    out->valid=1;
}

static const char *
ccch_d3_shape(const struct ccch_d3_envelope *e)
{
    if(!e->valid) return "ENVELOPE_UNKNOWN";
    if(e->occupied<=2) return "SHORT_2SLOT_LIKE";
    if(e->occupied>=5) return "SIX_SLOT_LIKE";
    return "MIXED_LENGTH";
}

static void
ccch_d3_slot_csv(char *dst, size_t size, const struct ccch_d3_envelope *e)
{
    int k;
    size_t used=0;
    if (!size) return;
    dst[0]='\0';
    if(!e->valid) return;
    for(k=0;k<CCCH_D3_SLOT_COUNT;k++) {
        int r=snprintf(dst+used,size-used,k?":%.2f":"%.2f", e->slot_db[k]);
        if(r<0 || (size_t)r>=size-used) {dst[size-1]='\0';return;}
        used+=(size_t)r;
    }
}
#endif /* THURAYA_CCCH_PHY_D3_H */
