/* CCCH-D11.1: FN-aligned FACCH3 assembly; GNU AGPLv3-or-later.
 * Pure bounded-size collector: can be compiled/tested independently of SDR.
 * All four burst positions belong to [base_fn, base_fn+3] and share sync_id.
 * Complete candidate does NOT imply CRC-valid FACCH, nor valid voice.
 */
#ifndef GMR1_D111_FACCH_H
#define GMR1_D111_FACCH_H
#include <stdint.h>
#include <string.h>
#define GMR1_D111_FACCH_NBITS 104
#define GMR1_D111_FACCH_FULL 15u

enum gmr1_d111_drop_kind {
    GMR1_D111_DROP_NONE = 0,
    GMR1_D111_DROP_PARTIAL = 1,
    GMR1_D111_DROP_SYNC_CONFLICT = 2,
    GMR1_D111_DROP_DUPLICATE = 3
};
struct gmr1_d111_facch_result {
    enum gmr1_d111_drop_kind drop_kind;
    uint32_t drop_base_fn;
    unsigned drop_mask;
    int drop_sync_id;
    int complete;
};
struct gmr1_d111_facch {
    int8_t ebits[4 * GMR1_D111_FACCH_NBITS];
    uint32_t fn[4];
    uint32_t base_fn;
    unsigned mask;
    int sync_id;
    unsigned active:1;
    unsigned blocked:1;
    unsigned long burst_count;
    unsigned long block_attempts;
    unsigned long partial_drops;
    unsigned long sync_conflicts;
    unsigned long duplicates;
};
static inline void gmr1_d111_facch_reset(struct gmr1_d111_facch *a)
{
    a->active=0;
    a->blocked=0;
    a->mask=0;
}
static inline struct gmr1_d111_facch_result
gmr1_d111_facch_finish(struct gmr1_d111_facch *a)
{
    struct gmr1_d111_facch_result r={0};
    if (a->active && a->mask && !a->blocked) {
        r.drop_kind=GMR1_D111_DROP_PARTIAL;
        r.drop_base_fn=a->base_fn;
        r.drop_mask=a->mask;
        r.drop_sync_id=a->sync_id;
        a->partial_drops++;
    }
    gmr1_d111_facch_reset(a);
    return r;
}
static inline struct gmr1_d111_facch_result
gmr1_d111_facch_add(struct gmr1_d111_facch *a,
                       uint32_t fn, int sync_id, const int8_t ebits[104])
{
    uint32_t base=fn & ~3u;
    unsigned slot=fn & 3u, bit=1u<<slot;
    struct gmr1_d111_facch_result r={0};
    a->burst_count++;
    if (!a->active || base!=a->base_fn) {
        if (a->active) r=gmr1_d111_facch_finish(a);
        a->active=1;
        a->base_fn=base;
        a->sync_id=sync_id;
        a->mask=0;
        a->blocked=0;
    }
    /* A block with contradictory sync bits is not a four-burst candidate.
       Quarantine it until the next FN-aligned block. Count it once. */
    if (a->blocked) return r;
    if (a->mask && sync_id!=a->sync_id) {
        r.drop_kind=GMR1_D111_DROP_SYNC_CONFLICT;
        r.drop_base_fn=a->base_fn;
        r.drop_mask=a->mask;
        r.drop_sync_id=a->sync_id;
        a->sync_conflicts++;
        a->blocked=1;
        return r;
    }
    if (a->mask & bit) {
        r.drop_kind=GMR1_D111_DROP_DUPLICATE;
        r.drop_base_fn=base;
        r.drop_mask=a->mask;
        r.drop_sync_id=sync_id;
        a->duplicates++;
        return r;
    }
    memcpy(a->ebits + slot*GMR1_D111_FACCH_NBITS, ebits,
           GMR1_D111_FACCH_NBITS*sizeof(int8_t));
    a->fn[slot]=fn;
    a->mask|=bit;
    if (a->mask == GMR1_D111_FACCH_FULL) r.complete=1;
    return r;
}
static inline void gmr1_d111_facch_consumed(struct gmr1_d111_facch *a)
{
    a->block_attempts++;
    gmr1_d111_facch_reset(a);
}
#endif
