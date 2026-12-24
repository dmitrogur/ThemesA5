/* D12.1 GMR-1 downlink SDCCH/4: FN-pair collector, independent by UW.
 * AGPL-3.0-or-later, same as osmo-gmr.  No synthetic RF frame repair.
 * GMR-1 05.002 8.5.4: DL subchannel is UW type, NOT (FN/2)%4.
 */
#ifndef GMR1_D121_SDCCH_PAIR_H
#define GMR1_D121_SDCCH_PAIR_H
#include <stdint.h>
#include <string.h>

#define GMR1_D121_SDCCH_BURST_BITS 208
#define GMR1_D121_SDCCH_SUBCHANNELS 4

struct gmr1_d121_pair_slot {
    int present;
    uint32_t fn;
    int8_t bits[GMR1_D121_SDCCH_BURST_BITS];
};
struct gmr1_d121_sdcch_pairs {
    struct gmr1_d121_pair_slot slot[GMR1_D121_SDCCH_SUBCHANNELS];
    unsigned long starts, complete, missing_first, discarded_partial, bad_sid;
};
/* 1: out complete 416 softbits; 0: pending/ignored; -1: invalid input.
 * Only even FN can be block 0, only immediately following odd FN block 1.
 * Two bursts must carry the same UW-derived subchannel (sid). */
static inline int gmr1_d121_pair_feed(struct gmr1_d121_sdcch_pairs *s,
    int sid, uint32_t fn, const int8_t bits[GMR1_D121_SDCCH_BURST_BITS],
    int8_t out[2 * GMR1_D121_SDCCH_BURST_BITS], uint32_t *base_fn)
{
    struct gmr1_d121_pair_slot *p;
    if (!s || !bits || !out || !base_fn) return -1;
    if (sid < 0 || sid >= GMR1_D121_SDCCH_SUBCHANNELS) {
        s->bad_sid++;
        return -1;
    }
    p=&s->slot[sid];
    if ((fn & 1u) == 0u) {
        if (p->present) s->discarded_partial++;
        memcpy(p->bits, bits, GMR1_D121_SDCCH_BURST_BITS);
        p->fn=fn;
        p->present=1;
        s->starts++;
        return 0;
    }
    if (!p->present || p->fn + 1u != fn) {
        if (p->present) {
            p->present=0;
            s->discarded_partial++;
        }
        s->missing_first++;
        return 0;
    }
    memcpy(out, p->bits, GMR1_D121_SDCCH_BURST_BITS);
    memcpy(out+GMR1_D121_SDCCH_BURST_BITS, bits, GMR1_D121_SDCCH_BURST_BITS);
    *base_fn=p->fn;
    p->present=0;
    s->complete++;
    return 1;
}
static inline void gmr1_d121_pair_flush(struct gmr1_d121_sdcch_pairs *s)
{
    unsigned i;
    if (!s) return;
    for (i=0;i<GMR1_D121_SDCCH_SUBCHANNELS;i++) {
        if (s->slot[i].present) {
            s->discarded_partial++;
            s->slot[i].present=0;
        }
    }
}
#endif
