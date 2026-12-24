/* R20.0 RC8: bounded, delayed candidate-AMBE routing for a single TCH3.
 * FACCH CRC-OK takes precedence over tentative Speech on the same FN group.
 * Isolation: only used for R20 multi-follow, never legacy D18 single-follow.
 * GNU AGPLv3-or-later.  Candidate AMBE is not proven intelligible speech.
 */
#ifndef GMR1_R20_RC8_VOICE_H
#define GMR1_R20_RC8_VOICE_H
#include <stdint.h>
#include <math.h>
#include <string.h>

struct r20_rc8_voice_item {
    uint32_t fn;
    uint8_t frame0[10], frame1[10];
    int conv0, conv1;
    float toa;
    unsigned weak; /* 1 if primary energy detector voted DKAB */
};
struct r20_rc8_voice {
    uint32_t base_fn;
    unsigned mask;
    int active, facch_crc_ok;
    unsigned long pending_total, emitted_total, facch_blocked, duplicates;
    struct r20_rc8_voice_item items[4];
};

typedef void (*r20_rc8_voice_emit_cb)(void *opaque, const struct r20_rc8_voice_item *item);

static inline void r20_rc8_voice_flush(struct r20_rc8_voice *s,
                                     r20_rc8_voice_emit_cb cb, void *opaque)
{
    unsigned i;
    if (!s || !s->active) return;
    for (i=0; i<4; i++) {
        if (!(s->mask & (1u<<i))) continue;
        if (s->facch_crc_ok) s->facch_blocked++;
        else if (cb) {
            cb(opaque, &s->items[i]);
            s->emitted_total++;
        }
    }
    s->active=0;
    s->mask=0;
    s->facch_crc_ok=0;
}

static inline void r20_rc8_voice_advance(struct r20_rc8_voice *s,
                                      uint32_t fn, r20_rc8_voice_emit_cb cb,
                                      void *opaque)
{
    uint32_t base=fn&~3u;
    if (!s) return;
    if (s->active && base!=s->base_fn)
        r20_rc8_voice_flush(s,cb,opaque);
    if (!s->active) {
        s->active=1;
        s->base_fn=base;
        s->mask=0;
        s->facch_crc_ok=0;
    }
}

static inline void r20_rc8_voice_facch_ok(struct r20_rc8_voice *s, uint32_t fn)
{
    if (s && s->active && s->base_fn==(fn&~3u)) s->facch_crc_ok=1;
}

static inline int r20_rc8_voice_offer(struct r20_rc8_voice *s,
                                    const struct r20_rc8_voice_item *v)
{
    unsigned bit,slot;
    if (!s || !v || !s->active || s->base_fn!=(v->fn&~3u)) return 0;
    if (s->facch_crc_ok) return 0;
    slot=v->fn&3u;
    bit=1u<<slot;
    if (s->mask&bit) {s->duplicates++; return 0;}
    s->items[slot]=*v;
    s->mask|=bit;
    s->pending_total++;
    return 1;
}

/* Only return a tentative *candidate*, not speech confidence or FEC proof.
 * Raw reference-sync power must compete with FACCH and agree with expected
 * timing. Avoid weighted score alone (singularity at expected TOA).
 * For low-energy candidates demand a wider UW margin and a stronger power.
 * Calibrate these heuristic constants against capture-specific controls.
 */
static inline int r20_rc8_voice_candidate(float facch_raw, float speech_raw,
                                         float speech_toa, float expected_toa,
                                         int weak, float energy,
                                         float noise_floor)
{
    if (!isfinite(facch_raw) || !isfinite(speech_raw) ||
        !isfinite(speech_toa) || !isfinite(expected_toa) ||
        !isfinite(energy) || !isfinite(noise_floor)) return 0;
    if (facch_raw<0.f || speech_raw<0.f || energy<=0.f) return 0;
    if (fabsf(speech_toa-expected_toa)>1.25f) return 0;
    if (weak) {
        if (energy < noise_floor*2.5f) return 0;
        return speech_raw>=0.35f && speech_raw>facch_raw*1.5f;
    }
    return speech_raw>=0.25f && speech_raw>facch_raw*0.70f;
}
#endif
