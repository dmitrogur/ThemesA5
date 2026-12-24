/* D11.4.2: FN-aligned CRC-only FACCH3 cross-classification candidate collector.
 * One 104-softbit candidate per observed high-energy burst, never pad missing
 * slots.  The caller alone performs the real FACCH3 FEC+CRC and dispatches
 * only successful blocks; it never reclassifies a speech frame as FACCH.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_D1142_FACCH_CROSS_H
#define GMR1_D1142_FACCH_CROSS_H
#include <stdint.h>
#include <string.h>
#define GMR1_D1142_BITS_PER_BURST 104u
#define GMR1_D1142_FULL 15u
struct gmr1_d1142_cross_result {
    uint32_t base_fn;
    unsigned facch_mask;
    unsigned sync_mask;
    unsigned complete:1;
    unsigned with_speech:1;
};
struct gmr1_d1142_cross {
    int8_t ebits[4*GMR1_D1142_BITS_PER_BURST];
    uint32_t fn[4];
    uint32_t base_fn;
    unsigned mask, facch_mask, sync_mask;
    unsigned active:1;
    unsigned long full_with_speech, full_all_facch, full_all_speech;
    unsigned long partial, duplicates, speech_demod_fail;
    unsigned long crc_attempts, crc_ok, crc_fail;
};
static inline struct gmr1_d1142_cross_result
 gmr1_d1142_cross_add(struct gmr1_d1142_cross *p, uint32_t fn,
                      int classified_facch, int sync_id,
                      const int8_t ebits[GMR1_D1142_BITS_PER_BURST])
{
    struct gmr1_d1142_cross_result r={0};
    const uint32_t base=fn & ~3u;
    const unsigned slot=fn & 3u, bit=1u<<slot;
    if (!p || !ebits || (sync_id != 0 && sync_id != 1) ||
        (classified_facch != 0 && classified_facch != 1)) return r;
    if (!p->active || base != p->base_fn) {
        if (p->active && p->mask && p->mask != GMR1_D1142_FULL)
            p->partial++;
        p->active=1; p->base_fn=base;
        p->mask=0; p->facch_mask=0; p->sync_mask=0;
    }
    if (p->mask & bit) {p->duplicates++;return r;}
    memcpy(p->ebits+slot*GMR1_D1142_BITS_PER_BURST,
           ebits, GMR1_D1142_BITS_PER_BURST);
    p->fn[slot]=fn;
    p->mask |= bit;
    if (classified_facch) p->facch_mask |= bit;
    p->sync_mask |= 1u << (unsigned)sync_id;
    if (p->mask == GMR1_D1142_FULL) {
        r.complete=1;
        r.with_speech=p->facch_mask != GMR1_D1142_FULL;
        r.base_fn=p->base_fn;
        r.facch_mask=p->facch_mask;
        r.sync_mask=p->sync_mask;
        if (r.with_speech) {
            p->full_with_speech++;
            if (!p->facch_mask) p->full_all_speech++;
        } else p->full_all_facch++;
        p->active=0;
    }
    return r;
}
static inline void gmr1_d1142_cross_finish(struct gmr1_d1142_cross *p)
{
    if (p->active && p->mask && p->mask != GMR1_D1142_FULL)
        p->partial++;
    p->active=0;
    p->mask=0;
}
#endif
