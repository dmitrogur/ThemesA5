/* R20.0 RC10: bounded, evidence-gated speech extraction for MULTI-FOLLOW.
 * Reuses D18's gmr1_tch3_decode() and gmr1_d11_speech().  Does not establish
 * plaintext or a valid speech CRC; all output remains candidate AMBE.
 * FACCH CRCs can arrive after the original 4-FN group has left RC8's ring:
 * keep 16 FNs of holdback, remove CRC-matching candidates before release.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_R20_RC10_VOICE_H
#define GMR1_R20_RC10_VOICE_H
#include <stdint.h>
#include <string.h>
#include "gmr1_r20_rc8_voice.h"
#define R20_RC10_QMAX 64u
#define R20_RC10_FACCH_MAX 48u
#define R20_RC10_WINDOW_FN 12u
#define R20_RC10_HOLDBACK_FN 16u
struct r20_rc10_qitem {
    struct r20_rc8_voice_item x;
    unsigned accepted, blocked;
};
struct r20_rc10_voice {
    struct r20_rc10_qitem q[R20_RC10_QMAX];
    unsigned used;
    uint32_t facch_bases[R20_RC10_FACCH_MAX];
    unsigned facch_count;
    uint32_t newest_candidate, last_coherent_fn;
    int coherent;
    unsigned long offered, emitted, coherent_emitted, tentative_emitted, rejected, crc_suppressed, overflow;
};
static inline int r20_rc10_seen_facch(const struct r20_rc10_voice *s,uint32_t fn)
{
    unsigned i;
    for(i=0;i<s->facch_count;i++)
        if(s->facch_bases[i]==(fn&~3u))return 1;
    return 0;
}
/* Recompute when a late FACCH CRC arrives: an old 5-burst Speech vote
 * cannot remain valid if four of its bursts were later proven FACCH.
 * The bounded window is at most 64 frames and is safe for offline IQ runs.
 */
static inline void r20_rc10_recompute(struct r20_rc10_voice *s)
{
    unsigned i,j,n,strong;
    uint32_t last=0;
    int coherent=0;
    for(i=0;i<s->used;i++)s->q[i].accepted=0;
    for(i=0;i<s->used;i++) {
        uint32_t fn=s->q[i].x.fn;
        if(s->q[i].blocked)continue;
        if(coherent && fn-last>R20_RC10_WINDOW_FN)coherent=0;
        n=0;strong=0;
        for(j=0;j<=i;j++) {
            if(s->q[j].blocked || fn-s->q[j].x.fn>R20_RC10_WINDOW_FN)
                continue;
            n++;
            if(!s->q[j].x.weak)strong++;
        }
        if((n>=5 && strong>=2) || n>=7) {
            coherent=1;last=fn;
            for(j=0;j<=i;j++)
                if(!s->q[j].blocked && fn-s->q[j].x.fn<=R20_RC10_WINDOW_FN)
                    s->q[j].accepted=1;
        } else if(coherent && fn-last<=4u) {
            s->q[i].accepted=1;last=fn;
        }
    }
    s->coherent=coherent;
    s->last_coherent_fn=last;
}
static inline void r20_rc10_facch_ok(struct r20_rc10_voice *s,uint32_t base)
{
    unsigned i;
    base &= ~3u;
    if(!r20_rc10_seen_facch(s,base)) {
        if(s->facch_count == R20_RC10_FACCH_MAX) {
            memmove(&s->facch_bases[0],&s->facch_bases[1],
                    (R20_RC10_FACCH_MAX-1)*sizeof(s->facch_bases[0]));
            s->facch_count--;
        }
        s->facch_bases[s->facch_count++]=base;
    }
    for(i=0;i<s->used;i++)
        if((s->q[i].x.fn&~3u)==base)s->q[i].blocked=1;
    r20_rc10_recompute(s);
}
/* A burst alone, or only a couple of noise bursts, is NOT a speech run.
 * Acquire on >=5 candidates/12 FNs with >=2 non-DKAB-energy candidates,
 * or >=7 candidates/12 FNs when all are weak. Retain earlier frames from
 * the same temporal run. Holdback gives FACCH CRC a chance to veto them.
 * Parameters are provisional engineering gates, not protocol CRCs.
 */
static inline void r20_rc10_offer(struct r20_rc10_voice *s,
                                  const struct r20_rc8_voice_item *x)
{
    uint32_t fn;
    if(!s||!x)return;
    s->offered++;
    if(s->used==R20_RC10_QMAX) {s->overflow++;s->rejected++;return;}
    fn=x->fn;
    if(s->used && fn<=s->q[s->used-1].x.fn){s->rejected++;return;}
    s->q[s->used].x=*x;
    s->q[s->used].accepted=0;
    s->q[s->used].blocked=r20_rc10_seen_facch(s,fn);
    s->used++;
    s->newest_candidate=fn;
    r20_rc10_recompute(s);
}
static inline int r20_rc10_recent_coherent(const struct r20_rc10_voice *s,
                                            uint32_t fn)
{
    return s && s->coherent && fn>=s->last_coherent_fn &&
           fn-s->last_coherent_fn<=8u;
}
static inline void r20_rc10_advance(struct r20_rc10_voice *s,uint32_t now,
                                    int final,r20_rc8_voice_emit_cb cb,
                                    void *ctx)
{
    unsigned i=0;
    if(!s)return;
    while(i<s->used) {
        struct r20_rc10_qitem *z=&s->q[i];
        int matured=final ||
           (now>=z->x.fn && now-z->x.fn>=R20_RC10_HOLDBACK_FN);
        if(!matured){i++;continue;}
        if(z->blocked || r20_rc10_seen_facch(s,z->x.fn))s->crc_suppressed++;
        else if(cb){
            /* Candidate capture is independent from Voice verification.
             * Requiring a coherent run for *recording* discarded all RC9
             * candidate AMBE on IQ05.  CRC-veto still applies before commit.
             * Temporal coherence remains evidence only; neither result
             * proves cleartext or valid speech without Kc/protocol checks. */
            cb(ctx,&z->x);
            s->emitted++;
            if(z->accepted) s->coherent_emitted++;
            else s->tentative_emitted++;
        } else s->rejected++;
        memmove(z,z+1,(s->used-i-1)*sizeof(*z));
        s->used--;
    }
}
#endif
