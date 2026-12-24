/* Stage 1 R5 native M07: isolated transactional replacement overlay.
 * The 101-file R21.9 FIX3 freeze includes gmr1_r20_multifollow.h, which is
 * intentionally left byte-for-byte untouched. This is a narrow native
 * replacement for r20_activate only; legacy R20 function remains available
 * to its historical unit tests.  AGPL-3.0-or-later.
 *
 * PREPARE: register IA, check duplicates, locate source, allocate/initialize
 * the new decoder with independent state.  A failure has no effect on the
 * previous active channel. COMMIT: close old RF/TN owner and install prepared
 * decoder. This protects decoder initialization, not all possible OS I/O
 * failures or higher-layer call identity; avoid claiming perfect atomicity.
 * TECH_DEBT: consolidate with the protected R20 header only after an
 * explicitly approved baseline/manifest migration; do not duplicate again.
 */
#ifndef GMR1_R5_MULTIFOLLOW_H
#define GMR1_R5_MULTIFOLLOW_H
static int r5_activate(struct chan_desc *root,
                        const struct gmr1_d10_assignment *a,
                        const uint8_t l2[24], float ref_energy)
{
    struct r20_live *cur,*n;
    struct cfile *src;
    struct r20_record *record;
    unsigned kind;
    int ok=0;
    /* Uncontended allocations use the exact frozen R20 implementation.
     * Only an active owner of this ARFCN/TN needs transactional replacement.
     * This limits the compatibility surface and keeps the legacy function
     * actively referenced by the linked receiver. */
    if (!root || !root->r20 || !a) return 0;
    for (cur=root->r20_channels;cur;cur=cur->next) {
        const struct r20_record *old=cur->cd.r20_voice?cur->cd.r20_voice:
                    cur->cd.r20_sms?cur->cd.r20_sms:cur->cd.r20_csd;
        if (old && old->arfcn==a->arfcn && old->tn==a->rx_tn)
            break;
    }
    if (!cur) return r20_activate(root,a,l2,ref_energy);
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
    /* R5 prepare: identify same-record repeats but keep other active
     * channels untouched until the replacement decoder actually initializes.
     * No old voice output, CSD interleaver or attempt is closed here. */
    for(cur=root->r20_channels;cur;cur=cur->next){
        const struct r20_record *old=cur->cd.r20_voice?cur->cd.r20_voice:
                     cur->cd.r20_sms?cur->cd.r20_sms:cur->cd.r20_csd;
        if(old && old->arfcn==a->arfcn && old->tn==a->rx_tn && old==record){
            root->r20->suppressed_duplicate_follows++;
            return 0;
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
        fprintf(stderr,"[M07] FOLLOW_SWITCH_ABORTED fn=%d arfcn=%u tn=%u"
                " reason=INIT_FAILED (active channel untouched)\n",
                root->fn,a->arfcn,a->rx_tn);
        if(kind==R20_TCH9)csd_session_close(&n->cd);
        free(n);return 0;
    }
    /* R5 commit boundary: a ready decoder now exists.  Only here evict
     * owners of the same physical ARFCN/TN; other slots remain unaffected.
     * The prepared node is detached from root's list until this succeeds. */
    {
        struct r20_live **link=&root->r20_channels;
        unsigned replaced=0;
        while(*link){
            cur=*link;
            const struct r20_record *old=cur->cd.r20_voice?cur->cd.r20_voice:
                         cur->cd.r20_sms?cur->cd.r20_sms:cur->cd.r20_csd;
            if(old && old->arfcn==a->arfcn && old->tn==a->rx_tn){
                *link=cur->next;
                r20_close_node(root,cur,"REASSIGNED");
                replaced++;
                continue;
            }
            link=&cur->next;
        }
        if(replaced)
            fprintf(stderr,"[M07] FOLLOW_SWITCH_COMMITTED fn=%d arfcn=%u tn=%u"
                    " replaced=%u (replacement initialized)\n",
                    root->fn,a->arfcn,a->rx_tn,replaced);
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

#endif /* GMR1_R5_MULTIFOLLOW_H */
