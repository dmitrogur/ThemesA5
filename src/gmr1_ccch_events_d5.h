/* Thuraya CCCH-D5: physical-event de-duplication across FCCH hypotheses.
 * AGPL-3.0-or-later.  Include once after struct chan_desc, before diag.
 *
 * All FCCH hypotheses in this run process the SAME BCCH IQ buffer. The
 * physical sample coordinate therefore disambiguates one burst observed
 * under multiple timing hypotheses. It is NOT a beam identifier.
 * Separate on-air repetitions in adjacent frames are retained.
 */
#ifndef THURAYA_CCCH_EVENTS_D5_H
#define THURAYA_CCCH_EVENTS_D5_H

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>

#define CCCH_D5_MAX_EVENTS 100000u

struct ccch_d5_event {
    int64_t sample_pos;
    unsigned arfcn, stn;
    unsigned first_hyp, best_hyp;
    unsigned copies;
    float best_score;
    uint8_t l2[24];
};

static struct ccch_d5_event *ccch_d5_events;
static size_t ccch_d5_events_count, ccch_d5_events_capacity;
static unsigned long ccch_d5_raw_confirmations;
static unsigned long ccch_d5_suppressed;
static unsigned long ccch_d5_skipped_metrics;
static unsigned long ccch_d5_capacity_errors;
static int ccch_d5_report_registered;

static int64_t
ccch_d5_sample_pos(const struct chan_desc *cd, int stn)
{
    return (int64_t)cd->align + (int64_t)cd->sps * 39 * stn;
}

struct ccch_d5_payload_key {
    unsigned arfcn;
    uint8_t l2[24];
};

static int
ccch_d5_payload_cmp(const void *av, const void *bv)
{
    const struct ccch_d5_payload_key *a = av, *b = bv;
    if (a->arfcn < b->arfcn) return -1;
    if (a->arfcn > b->arfcn) return 1;
    return memcmp(a->l2,b->l2,24);
}

/* O(N log N), so closing a long IQ capture is not quadratic. */
static unsigned
ccch_d5_semantic_count(void)
{
    struct ccch_d5_payload_key *keys;
    size_t i;
    unsigned count = 0;
    if (!ccch_d5_events_count) return 0;
    keys = malloc(ccch_d5_events_count * sizeof(*keys));
    if (!keys) return 0; /* See summary's '?' on allocation failure. */
    for (i = 0; i < ccch_d5_events_count; i++) {
        keys[i].arfcn = ccch_d5_events[i].arfcn;
        memcpy(keys[i].l2, ccch_d5_events[i].l2, 24);
    }
    qsort(keys,ccch_d5_events_count,sizeof(*keys),ccch_d5_payload_cmp);
    for (i = 0; i < ccch_d5_events_count; i++)
        if (!i || ccch_d5_payload_cmp(&keys[i],&keys[i-1])) count++;
    free(keys);
    return count;
}

static void
ccch_d5_summary(void)
{
    size_t i;
    unsigned ambiguous = 0;
    for (i = 0; i < ccch_d5_events_count; i++)
        if (ccch_d5_events[i].copies > 1u) ambiguous++;
    fprintf(stderr,
        "[CCCH-D5] raw_confirmed=%lu physical_events=%zu"
        " cross_hyp_duplicates=%lu ambiguous_hyp_events=%u"
        " unique_l2=%u fast_crc_fail_metrics_skipped=%lu"
        " event_catalog_errors=%lu\n",
        ccch_d5_raw_confirmations, ccch_d5_events_count,
        ccch_d5_suppressed, ambiguous, ccch_d5_semantic_count(),
        ccch_d5_skipped_metrics, ccch_d5_capacity_errors);
    /* first_hyp/best_hyp are processing/detection hypotheses, NOT beams. */
    for (i = 0; i < ccch_d5_events_count; i++) {
        const struct ccch_d5_event *e = &ccch_d5_events[i];
        fprintf(stderr,
            "[CCCH-D5] EVENT id=%zu sample=%lld stn=%u arfcn=%u"
            " copies=%u first_hyp=%u best_score_hyp=%u"
            " attribution=%s\n",
            i+1, (long long)e->sample_pos, e->stn, e->arfcn,
            e->copies, e->first_hyp, e->best_hyp,
            e->copies > 1u ? "FCCH_AMBIGUOUS" : "SINGLE_HYP_UNVERIFIED");
    }
    free(ccch_d5_events);
    ccch_d5_events = NULL;
    ccch_d5_events_count = ccch_d5_events_capacity = 0;
}

static void
ccch_d5_register_report(void)
{
    if (!ccch_d5_report_registered) {
        ccch_d5_report_registered = 1;
        (void)atexit(ccch_d5_summary);
    }
}

/* Returns: 1=first accepted physical instance, 0=previous physical event,
 * -1=catalog allocation/bounds failure; the -1 case MUST NOT dispatch.
 * Event matching demands the SAME BCCH IQ buffer (the processing topology),
 * ARFCN, STN, 24-byte L2 and nominal burst start within three symbols.
 * A repeated L2 in a DIFFERENT frame is NEVER collapsed.
 */
static int
ccch_d5_register(const struct chan_desc *cd, int stn,
                 const uint8_t l2[24], float score,
                 unsigned *event_id, unsigned *first_hyp,
                 unsigned *copies)
{
    const int64_t sample_pos = ccch_d5_sample_pos(cd, stn);
    const int64_t tolerance = (int64_t)3 * cd->sps;
    size_t i;
    struct ccch_d5_event *e;
    if (cd->sps < 1 || cd->sps > 16 || stn < 0 || stn >= 24)
        return -1;
    ccch_d5_raw_confirmations++;
    for (i = 0; i < ccch_d5_events_count; i++) {
        int64_t diff;
        e = &ccch_d5_events[i];
        if (e->arfcn != cd->bcch_arfcn || e->stn != (unsigned)stn ||
            memcmp(e->l2, l2, 24)) continue;
        diff = sample_pos - e->sample_pos;
        if (diff < -tolerance || diff > tolerance) continue;
        e->copies++;
        if (isfinite(score) && (!isfinite(e->best_score) || score > e->best_score)) {
            e->best_score = score;
            e->best_hyp = (unsigned)cd->ccch_hyp_align;
        }
        ccch_d5_suppressed++;
        if (event_id) *event_id = (unsigned)(i+1);
        if (first_hyp) *first_hyp = e->first_hyp;
        if (copies) *copies = e->copies;
        return 0;
    }
    if (ccch_d5_events_count >= CCCH_D5_MAX_EVENTS) {
        ccch_d5_capacity_errors++;
        return -1;
    }
    if (ccch_d5_events_count == ccch_d5_events_capacity) {
        size_t next = ccch_d5_events_capacity ? ccch_d5_events_capacity*2u : 64u;
        struct ccch_d5_event *grow;
        if (next > CCCH_D5_MAX_EVENTS) next = CCCH_D5_MAX_EVENTS;
        grow = realloc(ccch_d5_events, next*sizeof(*grow));
        if (!grow) {
            ccch_d5_capacity_errors++;
            return -1;
        }
        ccch_d5_events = grow;
        ccch_d5_events_capacity = next;
    }
    i = ccch_d5_events_count++;
    e = &ccch_d5_events[i];
    memset(e, 0, sizeof(*e));
    e->sample_pos = sample_pos;
    e->arfcn = cd->bcch_arfcn;
    e->stn = (unsigned)stn;
    e->first_hyp = (unsigned)cd->ccch_hyp_align;
    e->best_hyp = e->first_hyp;
    e->best_score = score;
    e->copies = 1u;
    memcpy(e->l2, l2, 24);
    if (event_id) *event_id = (unsigned)(i+1);
    if (first_hyp) *first_hyp = e->first_hyp;
    if (copies) *copies = 1u;
    return 1;
}

/* D4's STN tracking must learn even from duplicate hypotheses; do not send
 * a second GSMTAP packet or start a second TCH session for that event. */
static void
ccch_d5_note_duplicate(struct chan_desc *cd, int stn, const uint8_t l2[24])
{
    cd->ccch_d4_hits[stn]++;
    cd->ccch_d4_last_fn[stn] = (unsigned)cd->fn;
    cd->ccch_d4_confirmed++;
    if (l2[1] == 0x06 && l2[2] == 0x3f)
        cd->ccch_d4_imm_ass++;
}

#endif /* THURAYA_CCCH_EVENTS_D5_H */
