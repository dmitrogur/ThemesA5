/* Thuraya GMR-1, Group 2 Stage 1 R6 — native M06 evidence reconciliation.
 * AGPL-3.0-or-later. No changes to R21.9 FIX3 frozen PHY/L1 files.
 *
 * This ledger observes the EXISTING D5 registration call, including CRC-valid
 * copies suppressed by D5. It does not change D5, GSMTAP, IA, Follow or DSP.
 * Its physical-event equivalence is: same (ARFCN, STN, 24-byte L2), with
 * burst starting samples no further than three symbols from the earliest
 * member. Sort-before-group makes ownership independent of FCCH scan order.
 * This is evidence of the same observed burst, NOT a call or beam identity.
 *
 * For safety, evidence selection is CONSERVATIVE and ADVISORY. In particular
 * a hypothesis with valid CRC+SI is not discarded because its D4 was already
 * observed in another hypothesis, nor is any session migrated automatically.
 */
#ifndef GMR1_R6_M06_EVIDENCE_H
#define GMR1_R6_M06_EVIDENCE_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <limits.h>

#define GMR1_R6_MAX_HYP 16u
#define GMR1_R6_MAX_OBSERVATIONS 250000u

struct gmr1_r6_d4_obs {
    int64_t sample;
    unsigned arfcn, stn, sps;
    uint16_t hindex;
    uint8_t l2[24];
};
struct gmr1_r6_hyp {
    int align;
    unsigned bcch_crc, si_ready, raw_d4, raw_ia;
    unsigned physical, exclusive, shared;
    int done;
};
struct gmr1_r6_state {
    struct gmr1_r6_hyp hyp[GMR1_R6_MAX_HYP];
    unsigned nhyp, input_enabled, incomplete, selected_only;
    unsigned obs_dropped;
    struct gmr1_r6_d4_obs *obs;
    size_t nobs, cap;
    unsigned pair[GMR1_R6_MAX_HYP][GMR1_R6_MAX_HYP];
    unsigned physical_total;
};
static struct gmr1_r6_state gmr1_r6;

static void gmr1_r6_begin(int d5_enabled, int selected_only)
{
    free(gmr1_r6.obs);
    memset(&gmr1_r6, 0, sizeof(gmr1_r6));
    gmr1_r6.input_enabled = (unsigned)!!d5_enabled;
    gmr1_r6.selected_only = (unsigned)!!selected_only;
}
static int gmr1_r6_hyp_index(int align)
{
    unsigned i;
    for (i = 0; i < gmr1_r6.nhyp; i++)
        if (gmr1_r6.hyp[i].align == align) return (int)i;
    return -1;
}
static void gmr1_r6_start_hyp(int align)
{
    if (!gmr1_r6.input_enabled) return;
    if (gmr1_r6_hyp_index(align) >= 0 || gmr1_r6.nhyp >= GMR1_R6_MAX_HYP) {
        gmr1_r6.incomplete = 1;
        return;
    }
    gmr1_r6.hyp[gmr1_r6.nhyp++].align = align;
}
static void gmr1_r6_finish_hyp(int align, unsigned bcch_crc,
                                int si_ready, unsigned d4, unsigned ia)
{
    int index;
    if (!gmr1_r6.input_enabled) return;
    index = gmr1_r6_hyp_index(align);
    if (index < 0) { gmr1_r6.incomplete = 1; return; }
    gmr1_r6.hyp[index].bcch_crc = bcch_crc;
    gmr1_r6.hyp[index].si_ready = (unsigned)!!si_ready;
    gmr1_r6.hyp[index].raw_d4 = d4;
    gmr1_r6.hyp[index].raw_ia = ia;
    gmr1_r6.hyp[index].done = 1;
}
static void gmr1_r6_observe(const struct chan_desc *cd, int stn,
                             const uint8_t l2[24])
{
    int h;
    struct gmr1_r6_d4_obs *o;
    if (!gmr1_r6.input_enabled) return;
    h = gmr1_r6_hyp_index(cd->ccch_hyp_align);
    if (h < 0 || stn < 0 || stn >= 24 || cd->sps < 1 || cd->sps > 16) {
        gmr1_r6.incomplete = 1;
        return;
    }
    if (gmr1_r6.nobs >= GMR1_R6_MAX_OBSERVATIONS) {
        gmr1_r6.incomplete = 1;
        gmr1_r6.obs_dropped++;
        return;
    }
    if (gmr1_r6.nobs == gmr1_r6.cap) {
        size_t next = gmr1_r6.cap ? gmr1_r6.cap * 2u : 256u;
        struct gmr1_r6_d4_obs *p;
        if (next > GMR1_R6_MAX_OBSERVATIONS)
            next = GMR1_R6_MAX_OBSERVATIONS;
        p = realloc(gmr1_r6.obs, next * sizeof(*p));
        if (!p) {
            gmr1_r6.incomplete = 1;
            gmr1_r6.obs_dropped++;
            return;
        }
        gmr1_r6.obs = p;
        gmr1_r6.cap = next;
    }
    o = &gmr1_r6.obs[gmr1_r6.nobs++];
    o->sample = ccch_d5_sample_pos(cd, stn);
    o->arfcn = cd->bcch_arfcn;
    o->stn = (unsigned)stn;
    o->sps = (unsigned)cd->sps;
    o->hindex = (uint16_t)h;
    memcpy(o->l2, l2, 24);
}
/* The wrapper is invoked only from the diagnostic D5 registration call.
 * The original result and all side effects are returned UNMODIFIED.
 */
static int gmr1_r6_d5_register(const struct chan_desc *cd, int stn,
                              const uint8_t l2[24], float score,
                              unsigned *event_id, unsigned *first_hyp,
                              unsigned *copies)
{
    int result = ccch_d5_register(cd, stn, l2, score,
                                  event_id, first_hyp, copies);
    if (result >= 0) gmr1_r6_observe(cd, stn, l2);
    else if (gmr1_r6.input_enabled) gmr1_r6.incomplete = 1;
    return result;
}
static int gmr1_r6_obs_cmp(const void *a, const void *b)
{
    const struct gmr1_r6_d4_obs *x = a, *y = b;
    int c;
    if (x->arfcn != y->arfcn) return x->arfcn < y->arfcn ? -1 : 1;
    if (x->stn != y->stn) return x->stn < y->stn ? -1 : 1;
    c = memcmp(x->l2, y->l2, 24);
    if (c) return c;
    if (x->sample != y->sample) return x->sample < y->sample ? -1 : 1;
    if (x->sps != y->sps) return x->sps < y->sps ? -1 : 1;
    return (int)x->hindex - (int)y->hindex;
}
static int gmr1_r6_same_key(const struct gmr1_r6_d4_obs *a,
                             const struct gmr1_r6_d4_obs *b)
{
    return a->arfcn == b->arfcn && a->stn == b->stn &&
           a->sps == b->sps && !memcmp(a->l2,b->l2,24);
}
static void gmr1_r6_account_mask(uint16_t mask)
{
    unsigned i,j,members=0;
    for (i=0;i<gmr1_r6.nhyp;i++) if (mask & (1u<<i)) members++;
    if (!members) return;
    gmr1_r6.physical_total++;
    for (i=0;i<gmr1_r6.nhyp;i++) {
        if (!(mask & (1u<<i))) continue;
        gmr1_r6.hyp[i].physical++;
        if (members==1) gmr1_r6.hyp[i].exclusive++;
        else gmr1_r6.hyp[i].shared++;
        for (j=i+1;j<gmr1_r6.nhyp;j++)
            if (mask & (1u<<j)) gmr1_r6.pair[i][j]++;
    }
}
/* Can be called with emit=0 from a C test or to inspect native state.
 * Sorting modifies ONLY the independent R6 evidence ledger.
 */
static void gmr1_r6_reconcile(void)
{
    size_t i;
    const struct gmr1_r6_d4_obs *anchor=NULL;
    uint16_t mask=0;
    if (!gmr1_r6.input_enabled) return;
    for (i=0;i<gmr1_r6.nhyp;i++) {
        gmr1_r6.hyp[i].physical=0;
        gmr1_r6.hyp[i].exclusive=0;
        gmr1_r6.hyp[i].shared=0;
        if (!gmr1_r6.hyp[i].done) gmr1_r6.incomplete=1;
    }
    memset(gmr1_r6.pair,0,sizeof(gmr1_r6.pair));
    gmr1_r6.physical_total=0;
    if (gmr1_r6.nobs > 1)
        qsort(gmr1_r6.obs, gmr1_r6.nobs, sizeof(*gmr1_r6.obs), gmr1_r6_obs_cmp);
    for (i=0;i<gmr1_r6.nobs;i++) {
        const struct gmr1_r6_d4_obs *o=&gmr1_r6.obs[i];
        if (!anchor || !gmr1_r6_same_key(anchor,o) ||
            o->sample-anchor->sample > 3*(int64_t)o->sps) {
            gmr1_r6_account_mask(mask);
            anchor=o;
            mask=0;
        }
        mask |= (uint16_t)(1u<<o->hindex);
    }
    gmr1_r6_account_mask(mask);
}
static void gmr1_r6_report(void)
{
    unsigned i,j,si_candidates=0,confirmed=0,chosen=0;
    const char *decision, *reacquire;
    if (!gmr1_r6.input_enabled) return;
    gmr1_r6_reconcile();
    for (i=0;i<gmr1_r6.nhyp;i++) {
        const struct gmr1_r6_hyp *h=&gmr1_r6.hyp[i];
        if (h->bcch_crc && h->si_ready) si_candidates++;
        if (h->bcch_crc && h->si_ready && h->raw_d4 && h->physical) {
            confirmed++;
            chosen=(unsigned)h->align;
        }
        fprintf(stderr,"[M06 R6] HYP hyp=%d bcch_crc_ok=%u si_ready=%u"
                " d4_crc_ok=%u ia_crc_ok=%u d4_physical=%u"
                " d4_exclusive=%u d4_shared=%u complete=%d\n",
                h->align,h->bcch_crc,h->si_ready,h->raw_d4,h->raw_ia,
                h->physical,h->exclusive,h->shared,h->done);
    }
    for (i=0;i<gmr1_r6.nhyp;i++) for (j=i+1;j<gmr1_r6.nhyp;j++)
        if (gmr1_r6.pair[i][j])
            fprintf(stderr,"[M06 R6] PAIR hyp_a=%d hyp_b=%d shared_physical_d4=%u\n",
                    gmr1_r6.hyp[i].align,gmr1_r6.hyp[j].align,
                    gmr1_r6.pair[i][j]);
    if (gmr1_r6.incomplete) {
        decision="INCOMPLETE_EVIDENCE"; reacquire="RECHECK_SOURCE"; chosen=0;
    } else if (gmr1_r6.selected_only) {
        decision=confirmed ? "EXPLICIT_SELECTED_VALIDATED" : "SELECTED_UNCONFIRMED";
        reacquire=confirmed ? "NOT_REQUIRED" : "REQUIRED_FULL_DISCOVERY";
        chosen=0; /* Selected-only did not compare every visible hypothesis. */
    } else if (si_candidates==1 && confirmed==1) {
        decision="SINGLE_CONFIRMED_CANDIDATE";
        reacquire="NOT_REQUIRED";
    } else if (si_candidates>1) {
        decision="AMBIGUOUS_SI_CANDIDATES";
        reacquire="MANUAL_REVIEW";
        chosen=0;
    } else {
        decision="NO_UNIQUE_CONFIRMED_CANDIDATE";
        reacquire="REQUIRED_FULL_DISCOVERY";
        chosen=0;
    }
    fprintf(stderr,"[M06 R6] DECISION state=%s candidate=%u"
            " si_candidates=%u confirmed=%u physical_events=%u"
            " observations=%zu dropped=%u evidence_complete=%u"
            " scope=%s selection=ADVISORY_ONLY reacquire=%s"
            " equivalence=ARFCN_STN_L2_SAMPLE_3SYM\n",
            decision,chosen,si_candidates,confirmed,gmr1_r6.physical_total,
            gmr1_r6.nobs,gmr1_r6.obs_dropped,!gmr1_r6.incomplete,
            gmr1_r6.selected_only?"SELECTED_ONLY":"FULL_FCCH_SCAN",reacquire);
}
static void gmr1_r6_release(void)
{
    free(gmr1_r6.obs);
    memset(&gmr1_r6,0,sizeof(gmr1_r6));
}
#endif /* GMR1_R6_M06_EVIDENCE_H */
