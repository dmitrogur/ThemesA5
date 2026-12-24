/* Native monitoring metadata for modernized osmo-gmr.
 * No payload, keys or personal identifiers are stored.  AGPL-3.0-or-later.
 * Designed to be independent from Osmocom for deterministic unit testing.
 */
#ifndef GMR1_R20_MONITOR_H
#define GMR1_R20_MONITOR_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

/* RC4: one RF hypothesis/attempt has its OWN evidence. Aggregation over
 * hypotheses is useful for search but must not imply same-attempt support. */
struct r20_attempt_evidence {
    unsigned long facch_crc, speech_fec, sdcch_crc, sms_tpdu, tch9_demod;
    int last_facch_fn, last_speech_fn, last_sdcch_fn, last_sms_fn, last_csd_fn;
};
static inline void r20_attempt_evidence_init(struct r20_attempt_evidence *e)
{
    if (!e) return;
    memset(e,0,sizeof(*e));
    e->last_facch_fn=e->last_speech_fn=e->last_sdcch_fn=-1;
    e->last_sms_fn=e->last_csd_fn=-1;
}
struct r20_known_bcch {
    uint16_t arfcn;
    struct r20_known_bcch *next;
};
struct r20_source {
    uint16_t arfcn;
    char *path;
    void *iq;              /* managed by receiver's IQ loader */
    struct r20_source *next;
};

enum r20_kind { R20_TCH3=1, R20_SDCCH=2, R20_TCH9=3 };
struct r20_record {
    unsigned bcch, arfcn, tn, kind, half_symbol;
    int assignment_fn;
    unsigned long facch_crc, speech_fec, sdcch_crc, sms_tpdu, tch9_demod;
    int last_facch_fn, last_speech_fn, last_sdcch_fn, last_sms_fn, last_csd_fn;
    unsigned followed, source_missing, closed;
    /* IA retransmission identity is an observation, never a subscriber ID. */
    unsigned request_valid, request_group, request_reference, request_fn_low;
    unsigned tx_tn, kab_location, ia_repeats;
    unsigned reassigned, closed_at_hypothesis_end, closed_at_source_end;
    /* RC3: An assignment record can be observed by several FCCH hypotheses.
     * Attempt counts are NOT distinct services or conversations. */
    unsigned long record_id, follow_attempts, close_attempts;
    unsigned long reassigned_attempts, hypothesis_end_attempts;
    unsigned long source_end_attempts, session_end_attempts;
    int last_close_fn;
    /* Diagnostic only: BCCH cochannel is not automatically invalid traffic. */
    unsigned rf_bcch_overlap;
    unsigned long same_attempt_facch_speech, instrumented_attempts;
    struct r20_record *next;
};
struct r20_seen {
    const struct r20_record *record;
    struct r20_seen *next;
    int fn;
    unsigned kind;
};
#define R20_SEEN_BUCKETS 4096u /* hash size, NOT a channel/session limit */
struct r20_monitor {
    struct r20_seen *seen[R20_SEEN_BUCKETS];
    struct r20_source *sources;
    struct r20_known_bcch *known_bcch;
    struct r20_record *records;
    unsigned bcch_arfcn; /* Allows an explicit UNKNOWN even with no IA. */
    FILE *events, *attempts;
    const char *summary_path, *events_path;
    char *attempts_path; /* owned, derived from summary file */
    unsigned long attempt_serial, follow_attempts, close_attempts;
    unsigned long unique_assignments, follow_ok, follow_missing, allocation_errors;
    unsigned long repeated_ia, reassigned_channels, suppressed_duplicate_follows;
    unsigned long fcch_hypotheses, si_confirmed_hypotheses;
    unsigned session_serial;
    int run_complete, run_error; /* Explicitly separate empty scan from input failure. */
};
static inline int r20_bcch_known(const struct r20_monitor *m,unsigned arfcn)
{
    const struct r20_known_bcch *p;
    if(!m)return 0;
    for(p=m->known_bcch;p;p=p->next)if(p->arfcn==arfcn)return 1;
    return 0;
}
static inline int r20_add_known_bcch(struct r20_monitor *m, uint16_t arfcn)
{
    struct r20_known_bcch *p;
    if(!m)return -1;
    if(r20_bcch_known(m,arfcn))return 0;
    p=calloc(1,sizeof(*p));
    if(!p){++m->allocation_errors;return -1;}
    p->arfcn=arfcn;p->next=m->known_bcch;m->known_bcch=p;
    return 0;
}
static inline const char *r20_kind_name(unsigned kind)
{
    switch(kind) {
    case R20_TCH3:return "VOICE_TCH3";
    case R20_SDCCH:return "SMS_SDCCH";
    case R20_TCH9:return "DATA_TCH9";
    default:return "UNKNOWN";
    }
}
static inline void r20_emit(struct r20_monitor *m, const struct r20_record *r,
                            const char *event, int fn)
{
    if (!m || !r || !m->events) return;
    fprintf(m->events, "%u,%u,%u,%d,%s,%u,%s,%d\n", r->bcch, r->arfcn,
            r->tn, r->assignment_fn, r20_kind_name(r->kind),
            r->followed, event, fn);
}
/* Adjacent valid IA messages with identical channel and request references may
 * repeat the same assignment.  FN distance is only a conservative correlation
 * aid: the log labels this a repeat candidate, never a proven call identity.
 * No event is silently lost; every candidate increments ia_repeats.
 */
static inline struct r20_record *r20_assign_request(struct r20_monitor *m,
                unsigned bcch, unsigned arfcn, unsigned tn, unsigned kind,
                unsigned half, int fn, int request_valid, unsigned group,
                unsigned reference, unsigned fn_low, unsigned tx_tn,
                unsigned kab_location)
{
    struct r20_record *r;
    if (!m) return NULL;
    for (r=m->records; r; r=r->next) {
        if (r->bcch!=bcch || r->arfcn!=arfcn || r->tn!=tn ||
            r->kind!=kind || r->half_symbol!=half) continue;
        if ((r->assignment_fn==fn &&
             (!request_valid || !r->request_valid ||
              (r->request_group==group && r->request_reference==reference &&
               r->request_fn_low==fn_low && r->tx_tn==tx_tn &&
               r->kab_location==kab_location))) ||
            (request_valid && r->request_valid &&
             r->request_group==group && r->request_reference==reference &&
             r->request_fn_low==fn_low && r->tx_tn==tx_tn &&
             r->kab_location==kab_location &&
             (int64_t)fn-(int64_t)r->assignment_fn >= -8 &&
             (int64_t)fn-(int64_t)r->assignment_fn <= 8)) {
            ++r->ia_repeats;
            ++m->repeated_ia;
            r20_emit(m,r,"IA_REPEAT_CANDIDATE",fn);
            return r;
        }
    }
    r=calloc(1,sizeof(*r));
    if (!r) {m->allocation_errors++;return NULL;}
    r->bcch=bcch;r->arfcn=arfcn;r->tn=tn;r->kind=kind;
    r->half_symbol=half;r->assignment_fn=fn;
    r->request_valid=request_valid ? 1u : 0u;
    r->request_group=group;r->request_reference=reference;
    r->request_fn_low=fn_low;r->tx_tn=tx_tn;r->kab_location=kab_location;
    r->last_facch_fn=r->last_speech_fn=r->last_sdcch_fn=-1;
    r->last_sms_fn=r->last_csd_fn=-1;
    r->rf_bcch_overlap=(arfcn==bcch || r20_bcch_known(m,arfcn)) ? 1u : 0u;
    r->next=m->records;m->records=r;
    r->record_id=++m->unique_assignments;
    r->last_close_fn=-1;
    r20_emit(m,r,"ASSIGNMENT",fn);
    return r;
}
/* Compatibility with pre-RC2 in-tree tests and external metadata callers. */
static inline struct r20_record *r20_assign(struct r20_monitor *m,
                unsigned bcch, unsigned arfcn, unsigned tn, unsigned kind,
                unsigned half, int fn)
{
    return r20_assign_request(m,bcch,arfcn,tn,kind,half,fn,0,0,0,0,0,0);
}
static inline void r20_follow(struct r20_monitor *m, struct r20_record *r, int ok, int fn)
{
    if (!m || !r) return;
    if (ok) {if (!r->followed){r->followed=1;m->follow_ok++;r20_emit(m,r,"FOLLOW",fn);}}
    else {if(!r->source_missing){r->source_missing=1;m->follow_missing++;r20_emit(m,r,"SOURCE_UNAVAILABLE",fn);}}
}
static inline void r20_note(struct r20_monitor *m, struct r20_record *r,
                            const char *event, int fn)
{
    unsigned long *counter=NULL;
    unsigned kind=0,hash;
    struct r20_seen *seen,*node;
    if (!m || !r || !event) return;
    if (!strcmp(event,"FACCH_CRC_OK")){counter=&r->facch_crc;kind=1;}
    else if (!strcmp(event,"SPEECH_FEC_CANDIDATE")){counter=&r->speech_fec;kind=2;}
    else if (!strcmp(event,"SDCCH_CRC_OK")){counter=&r->sdcch_crc;kind=3;}
    else if (!strcmp(event,"SMS_TPDU_VALID")){counter=&r->sms_tpdu;kind=4;}
    else if (!strcmp(event,"TCH9_DEMOD_OK")){counter=&r->tch9_demod;kind=5;}
    else if (!strcmp(event,"CLOSE")){
        /* A record is shared by multiple FCCH hypothesis attempts. Emit a
         * single assignment-level CLOSE, not one per hypothesis clone. */
        if (!r->closed) {r->closed=1;r20_emit(m,r,event,fn);}
        return;
    }
    else return;
    /* Hash prevents duplicate accounting across alternate FCCH hypotheses,
     * strict/rescued attempts and replayed assignments. No fixed event cap. */
    hash=(unsigned)(((uintptr_t)r >> 4) ^ ((uint32_t)fn*2654435761u) ^
                   (kind*2246822519u)) % R20_SEEN_BUCKETS;
    for(seen=m->seen[hash];seen;seen=seen->next)
        if(seen->record==r && seen->fn==fn && seen->kind==kind)return;
    node=malloc(sizeof(*node));
    if(!node){m->allocation_errors++;return;}
    node->record=r;node->fn=fn;node->kind=kind;
    node->next=m->seen[hash];m->seen[hash]=node;
    ++*counter;
    r20_emit(m,r,event,fn);
}
/* RC4: preserve the per-record globally deduplicated evidence counters,
 * AND accumulate per-attempt evidence without merging distinct FCCH hypotheses.
 * A decoder emits at most one event of each kind per FN within one attempt;
 * last-FN checks also guard re-entrant duplicate observations.
 * REVIEW_RC4: if a future RF decoder sends events out of FN order, replace
 * last-FN suppression with a per-attempt (event,FN) set. This changes no L1.
 */
static inline void r20_note_decoder(struct r20_monitor *m,
            struct r20_record *r, const char *event, int fn,
            struct r20_attempt_evidence *e)
{
    unsigned long *count=NULL;
    int *last=NULL;
    if(e && event){
        if(!strcmp(event,"FACCH_CRC_OK")){
            count=&e->facch_crc;last=&e->last_facch_fn;
        } else if(!strcmp(event,"SPEECH_FEC_CANDIDATE")){
            count=&e->speech_fec;last=&e->last_speech_fn;
        } else if(!strcmp(event,"SDCCH_CRC_OK")){
            count=&e->sdcch_crc;last=&e->last_sdcch_fn;
        } else if(!strcmp(event,"SMS_TPDU_VALID")){
            count=&e->sms_tpdu;last=&e->last_sms_fn;
        } else if(!strcmp(event,"TCH9_DEMOD_OK")){
            count=&e->tch9_demod;last=&e->last_csd_fn;
        }
        if(count && *last!=fn){++*count;*last=fn;}
    }
    r20_note(m,r,event,fn);
}
/* RC3: attempt-level accounting.  A retry on an alternate FCCH hypothesis
 * adds an attempt, not a new physical IA or service.  Retain every closure
 * reason in the separate attempt trace while keeping the original event CSV
 * and assignment-level summary backward compatible. */
static inline unsigned long r20_begin_attempt(struct r20_monitor *m,
                                               struct r20_record *r)
{
    if(!m || !r)return 0;
    ++m->follow_attempts;
    ++r->follow_attempts;
    return ++m->attempt_serial;
}
static inline void r20_end_attempt_evidence(struct r20_monitor *m,
        struct r20_record *r, unsigned long attempt_id,int hyp_align,
        int opened_fn,int closed_fn,const char *why,
        const struct r20_attempt_evidence *ev)
{
    if(!m || !r)return;
    ++m->close_attempts;
    ++r->close_attempts;
    r->last_close_fn=closed_fn;
    if(ev){
        ++r->instrumented_attempts;
        if(ev->facch_crc && ev->speech_fec)
            ++r->same_attempt_facch_speech;
    }
    if(!strcmp(why,"REASSIGNED")){
        ++r->reassigned_attempts;
        if(!r->reassigned){
            r->reassigned=1;
            ++m->reassigned_channels;
            r20_emit(m,r,"REASSIGNED_CLOSE",closed_fn);
        }
    } else if(!strcmp(why,"END_OF_HYPOTHESIS")){
        ++r->hypothesis_end_attempts;
        r->closed_at_hypothesis_end=1;
    } else if(!strcmp(why,"IQ_SOURCE_END")){
        ++r->source_end_attempts;
        r->closed_at_source_end=1;
    } else {
        ++r->session_end_attempts;
    }
    if(m->attempts){
        const char *evidence= !ev ? "NOT_INSTRUMENTED" :
            ev->facch_crc && ev->speech_fec ?
               "FACCH_AND_SPEECH_SAME_ATTEMPT_UNVERIFIED" :
            ev->facch_crc ? "FACCH_ONLY_NOT_VOICE_PROOF" :
            ev->speech_fec ? "SPEECH_FEC_ONLY_UNVERIFIED" :
            ev->sms_tpdu ? "SMS_TPDU_VALID" :
            ev->sdcch_crc ? "SDCCH_CRC_ONLY" :
            ev->tch9_demod ? "TCH9_DEMOD_NOT_RLP_PROOF" :
            "NO_L1_EVIDENCE";
        fprintf(m->attempts,"%lu,%lu,%u,%u,%u,%s,%d,%d,%d,%d,%s,"
                            "%lu,%lu,%lu,%lu,%lu,%s,%u\n",
            r->record_id,attempt_id,r->bcch,r->arfcn,r->tn,
            r20_kind_name(r->kind),r->assignment_fn,hyp_align,
            opened_fn,closed_fn,why,
            ev ? ev->facch_crc : 0ul,ev ? ev->speech_fec : 0ul,
            ev ? ev->sdcch_crc : 0ul,ev ? ev->sms_tpdu : 0ul,
            ev ? ev->tch9_demod : 0ul,evidence,r->rf_bcch_overlap);
    }
    /* Do NOT emit a record-level CLOSE yet: another FCCH hypothesis may
     * follow this same IA later in the acquisition loop. */
}
/* Compatibility entry point for existing RC3 and external metadata tests. */
static inline void r20_end_attempt(struct r20_monitor *m,struct r20_record *r,
        unsigned long attempt_id,int hyp_align,int opened_fn,
        int closed_fn,const char *why)
{
    r20_end_attempt_evidence(m,r,attempt_id,hyp_align,opened_fn,closed_fn,
                             why,NULL);
}
/* A complete analysis must close every successful follow attempt, even when
 * several attempts reference one assignment. */
static inline unsigned long r20_unclosed_attempts(const struct r20_monitor *m)
{
    const struct r20_record *r;
    unsigned long n=0;
    if(!m)return 0;
    for(r=m->records;r;r=r->next){
        if(r->close_attempts>r->follow_attempts)return ULONG_MAX;
        n+=r->follow_attempts-r->close_attempts;
    }
    return n;
}
/* Called exactly once after the last FCCH hypothesis.  A canonical
 * assignment CLOSE is only emitted once all its follow attempts ended. */
static inline void r20_finalize_records(struct r20_monitor *m)
{
    struct r20_record *r;
    if(!m)return;
    for(r=m->records;r;r=r->next){
        if(r->follow_attempts && r->close_attempts==r->follow_attempts)
            r20_note(m,r,"CLOSE",r->last_close_fn);
    }
}
static inline int r20_write_records(const struct r20_monitor *m)
{
    const struct r20_record *r;
    size_t n;
    char *path;
    FILE *f;
    int rv=0;
    if(!m || !m->summary_path)return 0;
    n=strlen(m->summary_path);
    if(n>SIZE_MAX-sizeof(".records.csv"))return -1;
    path=malloc(n+sizeof(".records.csv"));
    if(!path)return -1;
    memcpy(path,m->summary_path,n);
    memcpy(path+n,".records.csv",sizeof(".records.csv"));
    f=fopen(path,"w");free(path);
    if(!f)return -1;
    fputs("record_id,bcch,arfcn,tn,kind,assignment_fn,ia_repeat_candidates,"
          "followed,source_unavailable,facch_crc_ok,speech_fec_candidate,"
          "sdcch_crc_ok,sms_tpdu_valid,tch9_demod_ok,"
          "follow_attempts,close_attempts,reassigned_attempts,"
          "hypothesis_end_attempts,source_end_attempts,session_end_attempts,"
          "evidence_status,bcch_carrier_overlap,same_attempt_facch_speech,"
          "instrumented_attempts\n",f);
    for(r=m->records;r;r=r->next){
        const char *e;
        if(r->source_missing)e="SOURCE_UNAVAILABLE";
        else if(!r->followed)e="NOT_FOLLOWED";
        else if(r->kind==R20_TCH3)
            e=r->facch_crc&&r->speech_fec?
                  (r->same_attempt_facch_speech ?
                  (r->rf_bcch_overlap ? "SAME_ATTEMPT_BCCH_OVERLAP_UNVERIFIED" :
                   "SAME_ATTEMPT_FACCH_SPEECH_UNVERIFIED") :
                   (r->follow_attempts &&
                    r->instrumented_attempts==r->follow_attempts ?
                       "CROSS_ATTEMPT_ONLY_UNVERIFIED" :
                       "ATTEMPT_EVIDENCE_UNAVAILABLE")) :
              r->facch_crc?"FACCH_ONLY_NOT_VOICE_PROOF":
              r->speech_fec?"SPEECH_FEC_ONLY_UNVERIFIED":"NO_L1_EVIDENCE";
        else if(r->kind==R20_SDCCH)
            e=r->sms_tpdu?"SMS_TPDU_VALID":
              r->sdcch_crc?"SDCCH_CRC_ONLY":"NO_L1_EVIDENCE";
        else e=r->tch9_demod?"TCH9_DEMOD_NOT_RLP_PROOF":"NO_L1_EVIDENCE";
        fprintf(f,"%lu,%u,%u,%u,%s,%d,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,"
                  "%lu,%lu,%lu,%lu,%lu,%lu,%s,%u,%lu,%lu\n",
            r->record_id,r->bcch,r->arfcn,r->tn,r20_kind_name(r->kind),
            r->assignment_fn,r->ia_repeats,r->followed,r->source_missing,
            r->facch_crc,r->speech_fec,r->sdcch_crc,r->sms_tpdu,
            r->tch9_demod,r->follow_attempts,r->close_attempts,
            r->reassigned_attempts,r->hypothesis_end_attempts,
            r->source_end_attempts,r->session_end_attempts,e,
            r->rf_bcch_overlap,r->same_attempt_facch_speech,
            r->instrumented_attempts);
    }
    if(fclose(f)!=0)rv=-1;
    return rv;
}
static inline int r20_write_summary(const struct r20_monitor *m)
{
    const struct r20_record *r,*p;
    FILE *f;
    unsigned kind;
    if (!m || !m->summary_path) return 0;
    f=fopen(m->summary_path,"w");
    if(!f) return -1;
    fputs("bcch,service,assignments,followed,source_unavailable,l1_evidence,protocol_events,confirmed_sessions,status,ia_repeat_candidates,reassigned,closed_at_hypothesis_end,closed_at_source_end,facch_and_speech_candidates,follow_attempts,close_attempts,reassigned_attempts,hypothesis_end_attempts,source_end_attempts,session_end_attempts,same_attempt_facch_speech,bcch_carrier_overlap_assignments\n",f);
    if(!m->records && m->bcch_arfcn){
        const char *status=m->run_error ? "RUN_FAILED_INPUT_OR_PROCESSING" :
                   m->allocation_errors ? "INCOMPLETE_ALLOCATION_ERROR" :
                   !m->run_complete ? "RUN_NOT_COMPLETED" :
                   !m->si_confirmed_hypotheses ? "NO_CONFIRMED_BCCH_SI" :
                   "NO_ASSIGNMENTS_OBSERVED";
        fprintf(f,"%u,VOICE,0,0,0,0,0,UNKNOWN,%s,0,0,0,0,0,0,0,0,0,0,0,0,0\n",m->bcch_arfcn,status);
        fprintf(f,"%u,SMS,0,0,0,0,0,UNKNOWN,%s,0,0,0,0,0,0,0,0,0,0,0,0,0\n",m->bcch_arfcn,status);
        fprintf(f,"%u,DATA_CSD,0,0,0,0,0,UNKNOWN,%s,0,0,0,0,0,0,0,0,0,0,0,0,0\n",m->bcch_arfcn,status);
    }
    for (r=m->records; r; r=r->next) {
        int first=1;
        for(p=m->records;p!=r;p=p->next)
            if(p->bcch==r->bcch){first=0;break;}
        if(!first) continue;
        for(kind=R20_TCH3;kind<=R20_TCH9;kind++){
            unsigned long assignments=0,followed=0,missing=0,l1=0,proto=0;
            unsigned long repeats=0,reassign=0,hyp_end=0,src_end=0,joint=0;
            unsigned long follows=0,closes=0,ra=0,ha=0,sa=0,ea=0;
            unsigned long same_attempt=0,bcch_overlap=0;
            for(p=m->records;p;p=p->next){
                if(p->bcch!=r->bcch)continue;
                if(p->kind==kind){
                    assignments++;followed+=p->followed;missing+=p->source_missing;
                    repeats+=p->ia_repeats;
                    same_attempt+=p->same_attempt_facch_speech;
                    bcch_overlap+=p->rf_bcch_overlap;
                    follows+=p->follow_attempts;
                    closes+=p->close_attempts;
                    ra+=p->reassigned_attempts;
                    ha+=p->hypothesis_end_attempts;
                    sa+=p->source_end_attempts;
                    ea+=p->session_end_attempts;
                    reassign+=p->reassigned;
                    hyp_end+=p->closed_at_hypothesis_end;
                    src_end+=p->closed_at_source_end;
                    if(kind==R20_TCH3){
                        l1+=p->speech_fec;proto+=p->facch_crc;
                        if(p->facch_crc && p->speech_fec)joint++;
                    }
                    else if(kind==R20_SDCCH)l1+=p->sdcch_crc;
                    else l1+=p->tch9_demod;
                }
                if(kind==R20_SDCCH && p->kind==R20_SDCCH)
                    proto+=p->sms_tpdu;
            }
            /* A valid TPDU establishes an SMS event, not the number of
             * conversations. All partial/error statuses override "normal". */
            const char *run_status = m->run_error ? "RUN_FAILED_INPUT_OR_PROCESSING" :
               m->allocation_errors ? "INCOMPLETE_ALLOCATION_ERROR" :
               !m->run_complete ? "RUN_NOT_COMPLETED" : NULL;
            if(kind==R20_SDCCH)
                fprintf(f,"%u,SMS,%lu,%lu,%lu,%lu,%lu,UNKNOWN,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    r->bcch,assignments,followed,missing,l1,proto,
                    run_status ? run_status :
                    !assignments?"NO_SDCCH_ASSIGNMENTS_OBSERVED":
                    missing?"PARTIAL_SOURCE_TPDU_EVENTS":"TPDU_EVENTS_ONLY",
                    repeats,reassign,hyp_end,src_end,joint,follows,closes,ra,ha,sa,ea,
                    same_attempt,bcch_overlap);
            else if(kind==R20_TCH3)
                fprintf(f,"%u,VOICE,%lu,%lu,%lu,%lu,%lu,UNKNOWN,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    r->bcch,assignments,followed,missing,l1,proto,
                    run_status ? run_status :
                    !assignments?"NO_TCH3_ASSIGNMENTS_OBSERVED":
                    missing?"PARTIAL_SOURCE_SPEECH_CANDIDATES":"SPEECH_FEC_NOT_CALL_PROOF",
                    repeats,reassign,hyp_end,src_end,joint,follows,closes,ra,ha,sa,ea,
                    same_attempt,bcch_overlap);
            else
                fprintf(f,"%u,DATA_CSD,%lu,%lu,%lu,%lu,%lu,UNKNOWN,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    r->bcch,assignments,followed,missing,l1,proto,
                    run_status ? run_status :
                    !assignments?"NO_TCH9_ASSIGNMENTS_OBSERVED":
                    missing?"PARTIAL_SOURCE_TCH9":"TCH9_L1_NOT_RLP_PROOF",
                    repeats,reassign,hyp_end,src_end,joint,follows,closes,ra,ha,sa,ea,
                    same_attempt,bcch_overlap);
        }
    }
    if(fclose(f)!=0)return -1;
    return 0;
}
static inline void r20_print_audit(const struct r20_monitor *m)
{
    if(!m)return;
    fprintf(stderr,"[R20-RC4] AUDIT ia_unique=%lu ia_repeat_candidates=%lu "
        "reassignments=%lu follow_ok=%lu no_source=%lu "
        "duplicate_follow_suppressed=%lu alloc_errors=%lu "
        "fcch_hypotheses=%lu si_confirmed_hypotheses=%lu "
        "run_complete=%d run_error=%d follow_attempts=%lu close_attempts=%lu unclosed=%lu\n",
        m->unique_assignments,m->repeated_ia,m->reassigned_channels,
        m->follow_ok,m->follow_missing,m->suppressed_duplicate_follows,
        m->allocation_errors,m->fcch_hypotheses,m->si_confirmed_hypotheses,
        m->run_complete,m->run_error,m->follow_attempts,m->close_attempts,
        r20_unclosed_attempts(m));
}
static inline void r20_free_records(struct r20_monitor *m)
{
    struct r20_record *r,*next;
    unsigned i;
    if(!m)return;
    for(i=0;i<R20_SEEN_BUCKETS;i++){
        struct r20_seen *s=m->seen[i],*sn;
        while(s){sn=s->next;free(s);s=sn;}
        m->seen[i]=NULL;
    }
    for(r=m->records;r;r=next){next=r->next;free(r);}
    m->records=NULL;
    {
        struct r20_known_bcch *p=m->known_bcch,*nextp;
        while(p){nextp=p->next;free(p);p=nextp;}
        m->known_bcch=NULL;
    }
    free(m->attempts_path);m->attempts_path=NULL;
}
#endif
