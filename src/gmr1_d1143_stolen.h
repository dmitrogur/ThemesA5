/* D11.4.3: track CRC-proven FACCH bursts erroneously written as candidate
 * AMBE. Retain the forensic DAT and emit an erasure mask referencing byte
 * offsets; playback decoder will skip AMBE decode on masked slots.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_D1143_STOLEN_H
#define GMR1_D1143_STOLEN_H
#include <stdint.h>
#include <limits.h>
struct gmr1_d1143_stolen {
    uint32_t fn[4];
    long long raw_offset[4];
    unsigned valid_mask;
    unsigned long flagged, skipped, duplicates;
};
static inline void
 gmr1_d1143_record(struct gmr1_d1143_stolen *m, uint32_t fn, long long off)
{
    unsigned slot=fn&3u;
    if (!m || off<0 || off%20!=0) return;
    m->fn[slot]=fn;
    m->raw_offset[slot]=off;
    m->valid_mask|=1u<<slot;
}
static inline long long
 gmr1_d1143_take(struct gmr1_d1143_stolen *m, uint32_t fn)
{
    unsigned slot=fn&3u;
    if (!m || !(m->valid_mask & (1u<<slot)) || m->fn[slot]!=fn)
        return -1;
    m->valid_mask&=~(1u<<slot);
    m->flagged++;
    return m->raw_offset[slot];
}
#endif
