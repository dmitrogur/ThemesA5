#include "d131_sacch9.h"

#include <inttypes.h>
#include <limits.h>
#include <string.h>

#define D131_MASK_ALL ((1u << 20) - 1u)
#define D131_TRELLIS_STEPS 96

/* ETSI GMR-1 05.003 V1.2.1, §§4.3, 4.4.1.1 and 6.8. */
static int d131_output0(unsigned prev, unsigned bit)
{
    return (int)((bit ^ (prev >> 2) ^ (prev >> 3)) & 1u);
}
static int d131_output1(unsigned prev, unsigned bit)
{
    return (int)((bit ^ prev ^ (prev >> 1) ^ (prev >> 3)) & 1u);
}
static int d131_crc16_etsi_valid(const uint8_t data92[92])
{
    unsigned r = 0;
    unsigned i;
    for (i = 0; i < 92; i++) {
        unsigned top = (r >> 15) & 1u;
        r = ((r << 1) & 0xffffu) | (data92[i] & 1u);
        if (top)
            r ^= 0x1021u;
    }
    return r == 0;
}

int d131_sacch9_decode20(const int8_t fragments[20][10],
                          uint8_t info_bits[76], int *cost)
{
    int8_t coded[192];
    int metric[16], next[16];
    uint8_t predecessor[D131_TRELLIS_STEPS][16];
    uint8_t recovered[D131_TRELLIS_STEPS];
    unsigned k, state, bit;
    if (!fragments || !info_bits)
        return -1;
    /* j = (9 * k) modulo 20, i = floor(k/20), pad k=192..199. */
    for (k = 0; k < 192; ++k)
        coded[k] = fragments[(9u * k) % 20u][k / 20u];

    for (state = 0; state < 16; ++state)
        metric[state] = state == 0 ? 0 : INT_MAX / 4;
    memset(predecessor, 0, sizeof(predecessor));
    for (k = 0; k < D131_TRELLIS_STEPS; ++k) {
        for (state = 0; state < 16; ++state)
            next[state] = INT_MAX / 4;
        for (state = 0; state < 16; ++state) {
            if (metric[state] >= INT_MAX / 8)
                continue;
            for (bit = 0; bit < 2; ++bit) {
                unsigned dest;
                int v, a, b;
                if (k >= 92 && bit) /* 4 zero-valued termination symbols */
                    continue;
                dest = ((state << 1) | bit) & 15u;
                a = d131_output0(state, bit);
                b = d131_output1(state, bit);
                v = metric[state]
                    + (a ? coded[2*k] : -coded[2*k])
                    + (b ? coded[2*k+1] : -coded[2*k+1]);
                if (v < next[dest]) {
                    next[dest] = v;
                    predecessor[k][dest] = (uint8_t)state;
                }
            }
        }
        memcpy(metric, next, sizeof(metric));
    }
    if (metric[0] >= INT_MAX / 8)
        return -1;
    if (cost)
        *cost = metric[0];
    state = 0;
    for (k = D131_TRELLIS_STEPS; k > 0; --k) {
        recovered[k - 1] = (uint8_t)(state & 1u);
        state = predecessor[k-1][state];
    }
    if (!d131_crc16_etsi_valid(recovered))
        return 1;
    memcpy(info_bits, recovered, 76);
    return 0;
}

static void d131_prepare(struct d131_sacch9_result *out,
                    const struct d131_sacch9_session *s, uint32_t fn)
{
    memset(out, 0, sizeof(*out));
    out->fn = fn;
    out->sapi = 255;
    out->arfcn = s->arfcn;
    out->tn = s->tn;
    out->start_fn = s->first_fn;
    out->end_fn = s->have_last ? s->last_fn : fn;
    out->seen_mask = s->seen_mask;
    out->duplicates = s->duplicate_count;
    out->out_of_order = s->ordering_count;
    out->fragments = (unsigned)__builtin_popcount(s->seen_mask);
}
static void d131_clear_period(struct d131_sacch9_session *s)
{
    s->seen_mask = 0;
    s->duplicate_count = 0;
    s->ordering_count = 0;
    s->have_last = 0;
    memset(s->soft, 0, sizeof(s->soft));
    memset(s->fn_positions, 0, sizeof(s->fn_positions));
}
void d131_sacch9_begin(struct d131_sacch9_session *s, uint64_t session_id,
                       uint16_t arfcn, uint8_t tn, uint32_t fn_modulus,
                       enum d131_cipher_state cipher)
{
    if (!s)
        return;
    memset(s, 0, sizeof(*s));
    s->session_id = session_id;
    s->arfcn = arfcn;
    s->tn = tn;
    s->fn_modulus = fn_modulus;
    s->cipher = cipher;
}

/* Monotonic FN test only within one 20-frame period. Ordering is diagnosed,
 * but an out-of-order position is still accepted once for reconstruction. */
static int d131_advanced(uint32_t old_fn, uint32_t fn, uint32_t modulus)
{
    if (!modulus)
        return fn > old_fn;
    if (fn >= modulus || old_fn >= modulus)
        return 0;
    return ((fn + modulus - old_fn) % modulus) < (modulus / 2u) && fn != old_fn;
}

int d131_sacch9_feed(struct d131_sacch9_session *s, uint64_t session_id,
                     uint16_t arfcn, uint8_t tn, uint32_t fn,
                     const int8_t soft10[10], int demod_valid,
                     struct d131_sacch9_result *out)
{
    uint32_t p, j, mask;
    int rc, disorder = 0;
    if (!s || !out)
        return -1;
    d131_prepare(out, s, fn);
    if (!soft10 || session_id != s->session_id || arfcn != s->arfcn ||
        tn != s->tn || (s->fn_modulus && (fn >= s->fn_modulus ||
        s->fn_modulus % 20u != 0u))) {
        out->event = D131_EVT_INVALID;
        return -1;
    }
    if (!demod_valid) {
        out->event = D131_EVT_DEMOD_REJECTED;
        return 0;
    }
    j = fn % 20u;
    p = fn / 20u;
    mask = 1u << j;
    if (s->seen_mask && p != s->period) {
        /* Cannot emit two events in one feed; retain explicit failure rather
         * than silently mixing different logical periods. Caller may finish
         * the old period and feed this fragment again. */
        out->event = D131_EVT_PERIOD_CHANGE_PARTIAL;
        return 1;
    }
    if (!s->seen_mask && s->have_last_closed) {
        /* After a complete frame period, never re-accept that period. */
        uint32_t period_mod = s->fn_modulus ? s->fn_modulus / 20u : 0;
        uint32_t delta = period_mod ?
            (p + period_mod - s->last_closed_period) % period_mod :
            (p >= s->last_closed_period ? p - s->last_closed_period : 0);
        if (delta == 0u || (period_mod && delta > period_mod / 2u) ||
            (!period_mod && p < s->last_closed_period)) {
            out->event = D131_EVT_STALE;
            return 0;
        }
    }
    if (!s->seen_mask) {
        s->period = p;
        s->first_fn = fn;
    }
    if (s->seen_mask & mask) {
        s->duplicate_count++;
        d131_prepare(out, s, fn);
        out->event = s->fn_positions[j] == fn &&
             memcmp(s->soft[j], soft10, 10) == 0 ?
             D131_EVT_DUPLICATE : D131_EVT_CONFLICT;
        return 0;
    }
    if (s->have_last && !d131_advanced(s->last_fn, fn, s->fn_modulus)) {
        disorder = 1;
        s->ordering_count++;
    }
    memcpy(s->soft[j], soft10, 10);
    s->fn_positions[j] = fn;
    s->seen_mask |= mask;
    s->have_last = 1;
    s->last_fn = fn;
    d131_prepare(out, s, fn);
    if (s->seen_mask != D131_MASK_ALL) {
        out->event = disorder ? D131_EVT_OUT_OF_ORDER : D131_EVT_PARTIAL;
        return 0;
    }
    s->last_closed_period = s->period;
    s->have_last_closed = 1;
    if (s->cipher == D131_CIPHER_UNKNOWN) {
        out->event = D131_EVT_CIPHER_UNKNOWN;
        d131_clear_period(s);
        return 2;
    }
    rc = d131_sacch9_decode20((const int8_t (*)[10])s->soft,
                                out->l2_bits, &out->viterbi_cost);
    out->event = rc == 0 ? D131_EVT_COMPLETE_CRC_OK : D131_EVT_COMPLETE_CRC_FAIL;
    d131_clear_period(s);
    return rc < 0 ? -1 : 2;
}

int d131_sacch9_flush_period(struct d131_sacch9_session *s,
                              struct d131_sacch9_result *out)
{
    if (!s || !out)
        return -1;
    d131_prepare(out, s, s->have_last ? s->last_fn : 0);
    out->event = s->seen_mask ? D131_EVT_PERIOD_END_PARTIAL : D131_EVT_PARTIAL;
    if (s->seen_mask) {
        s->have_last_closed = 1;
        s->last_closed_period = s->period;
    }
    d131_clear_period(s);
    return 0;
}

int d131_sacch9_finish(struct d131_sacch9_session *s,
                        struct d131_sacch9_result *out)
{
    if (!s || !out)
        return -1;
    d131_prepare(out, s, s->last_fn);
    out->event = s->seen_mask ? D131_EVT_SESSION_END_PARTIAL : D131_EVT_PARTIAL;
    if (s->seen_mask) {
        s->have_last_closed = 1;
        s->last_closed_period = s->period;
    }
    d131_clear_period(s);
    return 0;
}

const char *d131_sacch9_event_name(enum d131_sacch9_event event)
{
    switch (event) {
    case D131_EVT_PARTIAL: return "PARTIAL";
    case D131_EVT_COMPLETE_CRC_OK: return "CRC_OK";
    case D131_EVT_COMPLETE_CRC_FAIL: return "CRC_FAIL";
    case D131_EVT_DUPLICATE: return "DUPLICATE";
    case D131_EVT_CONFLICT: return "CONFLICT";
    case D131_EVT_STALE: return "STALE";
    case D131_EVT_OUT_OF_ORDER: return "OUT_OF_ORDER";
    case D131_EVT_DEMOD_REJECTED: return "DEMOD_REJECTED";
    case D131_EVT_CIPHER_UNKNOWN: return "CIPHER_UNKNOWN";
    case D131_EVT_SESSION_END_PARTIAL: return "SESSION_END_PARTIAL";
    case D131_EVT_PERIOD_CHANGE_PARTIAL: return "PERIOD_CHANGE_PARTIAL";
    case D131_EVT_PERIOD_END_PARTIAL: return "PERIOD_END_PARTIAL";
    default: return "INVALID";
    }
}
void d131_sacch9_csv_header(FILE *f)
{
    if (f)
        fputs("session_id,event,arfcn,tn,fn,start_fn,end_fn,fragments,seen_mask,duplicates,out_of_order,viterbi_cost,sapi\n", f);
}
void d131_sacch9_csv_event(FILE *f, uint64_t session_id,
                           const struct d131_sacch9_result *event)
{
    if (f && event)
        fprintf(f, "%" PRIu64 ",%s,%u,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,0x%05x,%u,%u,%d,%u\n",
                session_id, d131_sacch9_event_name(event->event),
                (unsigned)event->arfcn, (unsigned)event->tn, event->fn,
                event->start_fn, event->end_fn, event->fragments,
                event->seen_mask, event->duplicates, event->out_of_order,
                event->viterbi_cost, (unsigned)event->sapi);
}
