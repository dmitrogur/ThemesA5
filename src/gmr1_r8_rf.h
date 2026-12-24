/* R8: CRC-gated cross-context physical FACCH evidence.  Never interprets a
 * matching physical burst as proof of a unique call, subscriber or plaintext.
 * Common input epoch + ARFCN/TN + 10-byte decoded L2 + <=3 symbol tolerance.
 * This table observes the *successful* FACCH path; no decoder outputs change.
 * AGPL-3.0-or-later.
 */
#ifndef GMR1_R8_RF_H
#define GMR1_R8_RF_H
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#define GMR1_R8_RF_CAP 16384u
struct gmr1_r8_rf_event {
    int64_t sample;
    unsigned arfcn,tn,bcch,hyp,kind;
    uint8_t l2[10];
    unsigned shared_contexts;
};
struct gmr1_r8_rf_state {
    struct gmr1_r8_rf_event *items;
    size_t count, capacity;
    unsigned long observations, cross_matches, overflows;
};
static inline int gmr1_r8_rf_ingest(struct gmr1_r8_rf_state *s,
                int64_t sample,unsigned sps,unsigned arfcn,unsigned tn,
                unsigned bcch,unsigned hyp,const uint8_t l2[10])
{
    size_t i;
    struct gmr1_r8_rf_event *p;
    if(!s||!l2||sps<1||sps>16||sample<0)return -1;
    s->observations++;
    for(i=0;i<s->count;i++){
        int64_t delta;
        p=&s->items[i];
        if(p->arfcn!=arfcn||p->tn!=tn||memcmp(p->l2,l2,10))continue;
        delta=p->sample-sample;
        if(delta<-(int64_t)3*sps||delta>(int64_t)3*sps)continue;
        if(p->bcch==bcch && p->hyp==hyp)return 0; /* repeat in one context */
        p->shared_contexts++;
        s->cross_matches++;
        return 1;
    }
    if(s->count>=GMR1_R8_RF_CAP){s->overflows++;return -2;}
    if(s->count==s->capacity){
        size_t n=s->capacity?s->capacity*2u:256u;
        struct gmr1_r8_rf_event *q;
        if(n>GMR1_R8_RF_CAP)n=GMR1_R8_RF_CAP;
        q=realloc(s->items,n*sizeof(*q));
        if(!q){s->overflows++;return -2;}
        s->items=q;s->capacity=n;
    }
    p=&s->items[s->count++];
    p->sample=sample;p->arfcn=arfcn;p->tn=tn;
    p->bcch=bcch;p->hyp=hyp;p->kind=1;
    p->shared_contexts=0;memcpy(p->l2,l2,10);
    return 0;
}
static inline void gmr1_r8_rf_clear(struct gmr1_r8_rf_state *s)
{
    if(s){free(s->items);memset(s,0,sizeof(*s));}
}
#endif
