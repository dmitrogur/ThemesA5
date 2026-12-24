/* R8: bounded single-thread multi-context scheduler on a common IQ epoch.
 * Independent of Osmocom and suitable for deterministic unit testing.
 * Scheduling uses physical sample positions, NOT local hyperframe/FN.
 * AGPL-3.0-or-later.
 */
#ifndef GMR1_R8_SCHEDULER_H
#define GMR1_R8_SCHEDULER_H
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
#include <errno.h>
#include <stdlib.h>
#define GMR1_R8_MAX_CONTEXTS 8u
struct gmr1_r8_request { uint16_t arfcn; int sample; };
static inline int gmr1_r8_parse_context(const char *s,struct gmr1_r8_request *out)
{
    char *end=NULL; unsigned long arfcn, sample;
    if(!s||!out)return -1;
    errno=0;arfcn=strtoul(s,&end,10);
    if(errno||end==s||*end!=':'||arfcn>1087 || !end[1])return -1;
    s=end+1;errno=0;sample=strtoul(s,&end,10);
    if(errno||end==s||*end||sample>INT_MAX||sample==0)return -1;
    out->arfcn=(uint16_t)arfcn;out->sample=(int)sample;
    return 0;
}

struct gmr1_r8_slot {
    uint16_t arfcn;
    uint32_t fcch_sample;
    int64_t next_sample;
    int64_t last_sample;
    uint64_t frames;
    unsigned state; /* 0 inactive, 1 running, 2 ended, 3 failed */
};
struct gmr1_r8_schedule {
    struct gmr1_r8_slot slot[GMR1_R8_MAX_CONTEXTS];
    unsigned count;
    uint64_t total_frames;
    int64_t last_dispatched;
    unsigned global_epoch_violations;
};
static inline int gmr1_r8_add(struct gmr1_r8_schedule *s,
                               uint16_t arfcn,uint32_t fcch,int64_t sample)
{
    struct gmr1_r8_slot *v;
    if(!s || s->count>=GMR1_R8_MAX_CONTEXTS || sample<0) return -1;
    v=&s->slot[s->count++];
    v->arfcn=arfcn;v->fcch_sample=fcch;v->next_sample=sample;
    v->last_sample=-1;v->frames=0;v->state=1;
    return (int)(s->count-1);
}
/* Earliest physical sample wins; deterministic tie = lower context index.
 * Distinct local FN values never become a synthetic shared FN.
 */
static inline int gmr1_r8_next(const struct gmr1_r8_schedule *s)
{
    unsigned i;int best=-1;
    if(!s)return -1;
    for(i=0;i<s->count;i++) {
        if(s->slot[i].state!=1)continue;
        if(best<0 || s->slot[i].next_sample < s->slot[best].next_sample)
            best=(int)i;
    }
    return best;
}
/* A true physical sample clock must not rewind.  A decoder can retime its
 * own context; if retiming exceeds the emitted watermark it is a hard fault,
 * never an excuse to silently reprocess earlier samples.
 */
static inline int gmr1_r8_commit(struct gmr1_r8_schedule *s,unsigned index,
                                  int64_t previous,int64_t next,int ended)
{
    struct gmr1_r8_slot *v;
    if(!s||index>=s->count || (v=&s->slot[index])->state!=1 ||
       previous!=v->next_sample || next<=previous)return -1;
    if(s->total_frames && previous<s->last_dispatched){
        s->global_epoch_violations++;
        return -2;
    }
    v->last_sample=previous;v->next_sample=next;v->frames++;
    s->last_dispatched=previous;s->total_frames++;
    if(ended)v->state=2;
    return 0;
}
#endif
