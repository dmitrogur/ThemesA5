/* R20 native multi-follow: dynamic, isolated receive state for every matched IA.
 * Deliberately does not modify TCH3, SDCCH or TCH9 DSP/codec implementations.
 * Every registered IQ source must contain aligned 32-bit complex samples at
 * the same rate and common capture epoch as the BCCH source.
 */
#ifndef GMR1_R20_MULTIFOLLOW_H
#define GMR1_R20_MULTIFOLLOW_H

struct r20_live {
    struct chan_desc cd;           /* independent L1, L2, cipher and output state */
    unsigned kind;
    unsigned long attempt_id;
    struct r20_attempt_evidence evidence;
    int hypothesis_align, opened_fn;
    struct r20_live *next;
};

static void r20_sms_validated(void *opaque, int arfcn, int tn, int fn)
{
    struct chan_desc *cd=opaque;
    struct r20_record *r=cd ?
       (cd->r20_sms ? cd->r20_sms : cd->r20_voice) : NULL;
    if (!cd || !cd->r20 || !r) return;
    if(r->arfcn==(unsigned)arfcn && r->tn==(unsigned)tn)
        r20_note_decoder(cd->r20,r,"SMS_TPDU_VALID",fn,
                         cd->r20_attempt_evidence);
}

static struct cfile *r20_iq_for(struct chan_desc *cd, unsigned kind,
                                unsigned arfcn)
{
    struct r20_source *src;
    if(!cd || !cd->r20)return NULL;
    for(src=cd->r20->sources;src;src=src->next)
        if(src->arfcn==arfcn)return (struct cfile*)src->iq;
    if(kind==R20_TCH9)
        return cd->tch_csd && cd->csd_arfcn==arfcn ? cd->tch_csd : NULL;
    if(kind==R20_SDCCH && cd->tch && cd->sdcch_arfcn==arfcn)
        return cd->tch;
    if(kind==R20_TCH3 && cd->tch && cd->tch_arfcn==arfcn)
        return cd->tch;
    return NULL;
}

static void r20_close_node(struct chan_desc *root, struct r20_live *n,
                           const char *why)
{
    struct chan_desc *cd=&n->cd;
    if(n->kind==R20_TCH3){
        if(cd->d11_voice_enabled)
            gmr1_d111_voice_close(cd,cd->fn,why);
        if(cd->voice_fp){fclose(cd->voice_fp);cd->voice_fp=NULL;}
        cd->tch3_state.active=0;
    } else if(n->kind==R20_TCH9) {
        csd_session_close(cd);
    } else {
        rx_d121_sdcch_close(cd,why);
    }
    if(cd->d122.enabled){
        gmr1_d122_hypothesis_end(&cd->d122);
        gmr1_d122_hypothesis_merge(&root->d122,&cd->d122);
    }
    if(cd->r20){
        struct r20_record *r=n->kind==R20_TCH3?cd->r20_voice:
                  n->kind==R20_TCH9?cd->r20_csd:cd->r20_sms;
        if(r){
            r20_end_attempt_evidence(cd->r20,r,n->attempt_id,
                    n->hypothesis_align,n->opened_fn,cd->fn,why,
                    &n->evidence);
        }
    }
    free(n);
}

static int r20_activate(struct chan_desc *root,
                        const struct gmr1_d10_assignment *a,
                        const uint8_t l2[24], float ref_energy)
{
    struct r20_live *cur,*n;
    struct cfile *src;
    struct r20_record *record;
    unsigned kind;
    int ok=0;
    if (!root || !root->r20 || !a) return 0;
    if (a->kind==GMR1_D10_TCH3)kind=R20_TCH3;
    else if(a->kind==GMR1_D10_TCH9)kind=R20_TCH9;
    else if(a->kind==GMR1_D10_SDCCH_RESERVED)kind=R20_SDCCH;
    else return 0; /* TCH6 is not implemented: never relabel as another service. */
    /* Create the evidence record BEFORE deciding whether an existing physical
     * channel stays active. This prevents a different IA from disappearing just
     * because its ARFCN/TN are occupied. Retransmitted IA is kept as a trace. */
    record=r20_assign_request(root->r20,root->bcch_arfcn,a->arfcn,a->rx_tn,
                      kind,a->half_symbol,root->fn,1,a->request_group,
                      a->request_reference,a->request_fn_low,a->tx_tn,
                      a->kab_location);
    if(!record)return 0;
    /* Retry the same assignment in a different FCCH hypothesis: the first
     * hypothesis is not necessarily the best.  RF evidence is deduplicated
     * by (record,FN,event). Only suppress a truly duplicate live channel
     * within THIS hypothesis, or a source known to be unavailable. */
    if(record->source_missing){
        root->r20->suppressed_duplicate_follows++;
        return 0;
    }
    {
        struct r20_live **link=&root->r20_channels;
        while(*link){
            cur=*link;
            const struct r20_record *old=cur->cd.r20_voice?cur->cd.r20_voice:
                         cur->cd.r20_sms?cur->cd.r20_sms:cur->cd.r20_csd;
            if(old && old->arfcn==a->arfcn && old->tn==a->rx_tn){
                /* A physical slot cannot simultaneously belong to two
                 * different sessions or kinds. Different TNs are independent. */
                if(old==record){
                    root->r20->suppressed_duplicate_follows++;
                    return 0;
                }
                *link=cur->next;
                r20_close_node(root,cur,"REASSIGNED");
                continue;
            }
            link=&cur->next;
        }
    }
    src=r20_iq_for(root,kind,a->arfcn);
    if(!src){
        r20_follow(root->r20,record,0,root->fn);
        fprintf(stderr,"[R20] NO_MATCHING_IQ: kind=%s arfcn=%u tn=%u fn=%d\n",
                r20_kind_name(kind),a->arfcn,a->rx_tn,root->fn);
        /* RC12: preserve the exact CRC-gated IA bytes when its IQ source is
         * missing. ARFCN 200 is *not* a placeholder for another channel.
         * Raw IA is signalling metadata, never speech/SMS content. */
        if (l2) {
            unsigned k;
            fprintf(stderr,"[R20 RC12] UNAVAILABLE_IA_L2 bcch=%u arfcn=%u fn=%d data=",
                    (unsigned)root->bcch_arfcn,a->arfcn,root->fn);
            for (k=0;k<24;k++) fprintf(stderr,"%02x",l2[k]);
            fputc('\n',stderr);
        }
        return 0;
    }
    n=calloc(1,sizeof(*n));
    if(!n){root->r20->allocation_errors++;return 0;}
    memcpy(&n->cd,root,sizeof(n->cd));
    /* Root has no active legacy sessions in multi mode, but clean inherited
     * output and L1 state explicitly to avoid future extensions regressing. */
    memset(&n->cd.tch3_state,0,sizeof(n->cd.tch3_state));
    memset(&n->cd.tch9_state,0,sizeof(n->cd.tch9_state));
    memset(&n->cd.d121,0,sizeof(n->cd.d121));
    memset(&n->cd.d11,0,sizeof(n->cd.d11));
    n->cd.voice_fp=NULL;
    n->cd.r20_channels=NULL;
    r20_attempt_evidence_init(&n->evidence);
    n->cd.r20_attempt_evidence=&n->evidence;
    n->cd.r20_voice=n->cd.r20_sms=n->cd.r20_csd=NULL;
    n->cd.r20_multi=0; /* clone runs one ordinary decoder instance */
    n->cd.r20_multi_session=1; /* opt-in enhanced D11.4 receiver logic */
    n->cd.d196_presence_enabled=0;
    n->cd.d196_csv=NULL;
    n->cd.voice_session=++root->r20->session_serial;
    /* Distinct output-session IDs even when the same ARFCN/TN is reused. */
    n->cd.csd_session=++root->r20->session_serial;
    if(n->cd.d122.enabled){
        gmr1_d122_hypothesis_begin(&n->cd.d122);
        n->cd.d122.sms.validated_tpdu_cb=r20_sms_validated;
        n->cd.d122.sms.validated_tpdu_opaque=&n->cd;
    }
    if(kind==R20_TCH3){
        n->cd.tch=src;
        n->cd.tch_arfcn=a->arfcn;
        n->cd.r20_voice=record;
        ok=rx_tch3_init(&n->cd,l2,ref_energy);
    } else if(kind==R20_TCH9){
        n->cd.tch_csd=src;
        n->cd.csd_arfcn=a->arfcn;
        n->cd.r20_csd=record;
        ok=rx_tch9_activate(&n->cd,(int)a->arfcn,(int)a->rx_tn,
                            (int)a->half_symbol);
    } else {
        n->cd.tch=src;
        n->cd.sdcch_arfcn=a->arfcn;
        n->cd.d121_enabled=1;
        n->cd.r20_sms=record;
        ok=rx_d121_sdcch_init(&n->cd,a);
    }
    if(!ok){
        r20_emit(root->r20,record,"FOLLOW_INITIALIZATION_FAILED",root->fn);
        if(kind==R20_TCH9)csd_session_close(&n->cd);
        free(n);return 0;
    }
    n->kind=kind;
    n->opened_fn=root->fn;
    n->hypothesis_align=root->ccch_hyp_align;
    n->attempt_id=r20_begin_attempt(root->r20,record);
    n->next=root->r20_channels;
    root->r20_channels=n;
    r20_follow(root->r20,record,1,root->fn);
    fprintf(stderr,"[R20] FOLLOW_ACTIVE: kind=%s arfcn=%u tn=%u fn=%d\n",
            r20_kind_name(kind),a->arfcn,a->rx_tn,root->fn);
    return 1;
}

static void r20_tick(struct chan_desc *root)
{
    struct r20_live **link=&root->r20_channels;
    while(*link){
        struct r20_live *n=*link;
        struct chan_desc *cd=&n->cd;
        int rc=0,closed=0;
        /* Each active source has the same capture epoch.  Synchronization
         * reference comes from the current BCCH hypothesis per frame. */
        cd->align=root->align;
        cd->fn=root->fn;
        cd->freq_err=root->freq_err;
        if(n->kind==R20_TCH3){
            rc=rx_tch3(cd);
            closed=!cd->tch3_state.active;
        } else if(n->kind==R20_TCH9){
            rc=rx_tch9(cd);
            closed=!cd->tch9_state.active;
        } else {
            rc=rx_d121_sdcch(cd);
            closed=!cd->d121.active;
        }
        if(rc==-EIO){
            root->d10_source_end++;
            fprintf(stderr,"[R20] CHANNEL_SOURCE_END kind=%s arfcn=%u fn=%d\n",
                    r20_kind_name(n->kind),
                    n->kind==R20_TCH9?cd->tch9_state.assigned_arfcn:
                    n->kind==R20_TCH3?cd->tch3_state.assigned_arfcn:
                                             cd->d121.assigned_arfcn,cd->fn);
            closed=1;
        } else if(rc<0){
            root->d10_demod_errors++;
        }
        if(closed){
            *link=n->next;
            /* A decoder becoming inactive is NOT proof of a phone call
             * ending. For TCH3 this branch follows DKAB/weak-burst release. */
            r20_close_node(root,n,rc==-EIO?"IQ_SOURCE_END":
                n->kind==R20_TCH3?"WEAK_BURST_RELEASE":"DECODER_INACTIVE");
        } else link=&n->next;
    }
}

static void r20_close_all(struct chan_desc *root,const char *why)
{
    struct r20_live *n=root->r20_channels,*next;
    root->r20_channels=NULL;
    while(n){next=n->next;r20_close_node(root,n,why);n=next;}
}
#endif
