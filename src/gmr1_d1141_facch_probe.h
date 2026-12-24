/* D11.4.1: bounded 4-FN diagnostic rescue for conflicting detector UW IDs.
 * GMR-1 05.002 section 7.4.8.2 REQUIRES all four transmitted UWs to match.
 * A mixed detector result is therefore NOT an accepted on-air FACCH group.
 * Caller may TRY the already demodulated bits, but MUST require valid FACCH
 * CRC before any L2/L3 dispatch. No changes to strict D11.1 assembly.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_D1141_FACCH_PROBE_H
#define GMR1_D1141_FACCH_PROBE_H
#include <stdint.h>
#include <string.h>
#define GMR1_D1141_NBITS 104u
#define GMR1_D1141_FULL 15u

struct gmr1_d1141_probe_result {
    uint32_t base_fn;
    unsigned sync_mask;
    unsigned complete:1;
    unsigned mixed:1;
};
struct gmr1_d1141_facch_probe {
    int8_t ebits[4 * GMR1_D1141_NBITS];
    uint32_t fn[4];
    uint32_t base_fn;
    unsigned mask;
    unsigned sync_mask;
    unsigned active:1;
    unsigned long full_mixed;
    unsigned long partial;
    unsigned long duplicates;
    unsigned long crc_attempts;
    unsigned long crc_ok;
    unsigned long crc_fail;
};
static inline struct gmr1_d1141_probe_result
gmr1_d1141_probe_add(struct gmr1_d1141_facch_probe *p,
                       uint32_t fn,int sync_id,const int8_t ebits[104])
{
    struct gmr1_d1141_probe_result r={0};
    const uint32_t base=fn & ~3u;
    const unsigned slot=fn & 3u;
    const unsigned bit=1u << slot;
    if (sync_id!=0 && sync_id!=1)
        return r;
    if (!p->active || p->base_fn!=base) {
        if (p->active && p->mask && p->mask!=GMR1_D1141_FULL)
            p->partial++;
        p->active=1;
        p->base_fn=base;
        p->mask=0;
        p->sync_mask=0;
    }
    if (p->mask & bit) {
        p->duplicates++;
        return r;
    }
    memcpy(p->ebits + slot*GMR1_D1141_NBITS,ebits,GMR1_D1141_NBITS);
    p->fn[slot]=fn;
    p->mask|=bit;
    p->sync_mask|=1u << (unsigned)sync_id;
    if (p->mask==GMR1_D1141_FULL) {
        r.complete=1;
        r.base_fn=base;
        r.sync_mask=p->sync_mask;
        r.mixed=(p->sync_mask==3);
        if (r.mixed) p->full_mixed++;
        p->active=0; /* emit at most once; next group starts fresh */
    }
    return r;
}
static inline void
gmr1_d1141_probe_finish(struct gmr1_d1141_facch_probe *p)
{
    if (p->active && p->mask && p->mask!=GMR1_D1141_FULL)
        p->partial++;
    p->active=0;
    p->mask=0;
}
#endif
