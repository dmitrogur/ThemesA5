#include "d131_rx_hook.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static FILE *g_sacch, *g_l2, *g_csd, *g_d132;
static int g_opened, g_error_reported;
#define D131_HOOK_MAGIC UINT64_C(0x4431333153414339)

/* Byte-wise comparison avoids treating a newly appended, not yet initialized
 * field of a legacy structure as a trustworthy C integer. */
int d131_rx_hook_is_live(const struct d131_rx_hook *h)
{
    uint64_t expected = D131_HOOK_MAGIC;
    if (!h || memcmp(&h->magic, &expected, sizeof(expected)) != 0)
        return 0;
    return h->initialized == 1 && h->session_id != 0 &&
           h->sacch.session_id == h->session_id;
}

static FILE *d131_hook_open_csv(const char *dir, const char *file, const char *header)
{
    char path[4096];
    FILE *f;
    long n;
    if (snprintf(path, sizeof(path), "%s/%s", dir, file) >= (int)sizeof(path))
        return NULL;
    f = fopen(path, "a+");
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    n = ftell(f);
    if (n == 0) {
        fputs(header, f);
        fflush(f);
    }
    return f;
}
static void d131_hook_close_csv(void)
{
    if (g_sacch) fclose(g_sacch);
    if (g_l2) fclose(g_l2);
    if (g_csd) fclose(g_csd);
    if (g_d132) fclose(g_d132);
    g_sacch = g_l2 = g_csd = g_d132 = NULL;
}
static void d131_hook_ensure_csv(void)
{
    const char *dir;
    if (g_opened)
        return;
    g_opened = 1;
    dir = getenv("D131_OUTPUT_DIR");
    if (!dir || !*dir) {
        /* No hidden writes into D12.x result files. */
        if (!g_error_reported++)
            fprintf(stderr, "[D13.1] D131_OUTPUT_DIR unset; diagnostics to stderr only\n");
        return;
    }
    g_sacch = d131_hook_open_csv(dir, "d131_sacch9.csv",
        "session_id,event,arfcn,tn,fn,start_fn,end_fn,fragments,seen_mask,duplicates,out_of_order,viterbi_cost,sapi\n");
    g_l2 = d131_hook_open_csv(dir, "d131_sacch9_l2.csv",
        "session_id,arfcn,tn,start_fn,end_fn,cipher,sapi,header_status,valid_l3,raw_l2_hex\n");
    g_csd = d131_hook_open_csv(dir, "d131_csd9.csv",
        "session_id,arfcn,tn,fn,mode_bps,cipher_confirmed,channel_block_bytes,classification\n");
    g_d132 = d131_hook_open_csv(dir, "d132_l3.csv",
        "session,arfcn,tn,start_fn,end_fn,sapi,event,ns,nr,l3_len,l3_hex,status\n");
    if (!g_sacch || !g_l2 || !g_csd || !g_d132) {
        if (!g_error_reported++)
            fprintf(stderr, "[D13.1] CSV open error: %s\n", dir);
    }
    atexit(d131_hook_close_csv);
}

void d131_rx_hook_begin(struct d131_rx_hook *h, uint64_t sid,
                       uint16_t arfcn, uint8_t tn)
{
    const char *mode;
    if (!h)
        return;
    memset(h, 0, sizeof(*h));
    h->session_id = sid;
    h->arfcn = arfcn;
    h->tn = tn;
    h->cipher = D131_CIPHER_UNKNOWN;
    mode = getenv("D131_CSD9_CIPHER");
    if (mode && strcmp(mode, "clear-confirmed") == 0)
        h->cipher = D131_CIPHER_CLEAR_CONFIRMED;
    else if (mode && strcmp(mode, "a5-key-confirmed") == 0 &&
             getenv("D131_CSD9_KC_CONFIRMED") &&
             strcmp(getenv("D131_CSD9_KC_CONFIRMED"), "YES") == 0)
        h->cipher = D131_CIPHER_KC_CONFIRMED_AND_APPLIED;
    d131_sacch9_begin(&h->sacch, sid, arfcn, tn, 0, h->cipher);
    d132_begin(&h->d132, sid, arfcn, tn);
    h->initialized = 1;
    h->magic = D131_HOOK_MAGIC;
    d131_hook_ensure_csv();
}

enum d131_cipher_state d131_rx_hook_cipher(const struct d131_rx_hook *h)
{
    return d131_rx_hook_is_live(h) ? h->cipher : D131_CIPHER_UNKNOWN;
}

static void d131_hook_log_result(const struct d131_rx_hook *h,
                       const struct d131_sacch9_result *r)
{
    if (g_sacch && h && r) {
        d131_sacch9_csv_event(g_sacch, h->session_id, r);
        fflush(g_sacch);
    }
}
/* LAPSat GMR-1 04.006 section 6.2: first octet bit 1=SST,
 * bits 3-4=SAPI, bits 6-7=LPD. 76 bits include four pad bits.
 * NOTE: HEADER_ONLY is not the same as L2 reassembly or recovered SMS. */
static void d131_hook_log_l2_header(struct d131_rx_hook *h,
                          const struct d131_sacch9_result *r)
{
    uint8_t bytes[10] = {0};
    unsigned sapi, lpd, sst, i;
    char hex[21];
    const char *status;
    for (i = 0; i < 76; i++)
        bytes[i / 8] |= (uint8_t)((r->l2_bits[i] & 1u) << (7u - (i % 8)));
    sst = bytes[0] & 1u;
    sapi = (bytes[0] >> 2) & 3u;
    lpd = (bytes[0] >> 5) & 3u;
    /* No attempt to decode L3 or to share state with FACCH/SDCCH. */
    if (lpd != 0 || sapi == 1 || sst == 0)
        status = "HEADER_REJECTED";
    else if (sapi == 0) {
        status = "SAPI0_HEADER_ONLY";
        h->sapi_0_crc_ok++;
    } else if (sapi == 3) {
        status = "SAPI3_HEADER_ONLY";
        h->sapi_3_crc_ok++;
    } else
        status = "SAPI2_TTT_HEADER_ONLY";
    for (i = 0; i < 10; i++)
        snprintf(hex + (i * 2), sizeof(hex) - (i * 2), "%02x", bytes[i]);
    if (g_l2) {
        fprintf(g_l2, "%" PRIu64 ",%u,%u,%" PRIu32 ",%" PRIu32 ",%u,%u,%s,0,%s\n",
                h->session_id, (unsigned)h->arfcn, (unsigned)h->tn,
                r->start_fn, r->end_fn, (unsigned)h->cipher,
                sapi, status, hex);
        fflush(g_l2);
    }
}

void d131_rx_hook_burst(struct d131_rx_hook *h, uint32_t fn,
                       const int8_t demod_662[662],
                       const uint8_t cipher_658[658], int demod_valid)
{
    int8_t bits[10];
    struct d131_sacch9_result r;
    int rc, i;
    if (!d131_rx_hook_is_live(h) || !demod_662)
        return;
    /* 658 cipherable bits: positions 0..51 followed by 10 SACCH bits.
     * Physical positions 52..55 are 4 unciphered status bits; SACCH is
     * physical 56..65. See Osmocom tch9.c/facch9.c and GMR-1 05.003 7.1. */
    for (i = 0; i < 10; ++i) {
        int v = demod_662[56+i];
        if (h->cipher == D131_CIPHER_KC_CONFIRMED_AND_APPLIED &&
            cipher_658 && (cipher_658[52+i] & 1))
            v = -v;
        if (v < -127) v = -127;
        if (v > 127) v = 127;
        bits[i] = (int8_t)v;
    }
    if (h->cipher == D131_CIPHER_KC_CONFIRMED_AND_APPLIED && !cipher_658)
        demod_valid = 0;
    rc = d131_sacch9_feed(&h->sacch, h->session_id, h->arfcn,
                           h->tn, fn, bits, demod_valid, &r);
    if (rc == 1 && r.event == D131_EVT_PERIOD_CHANGE_PARTIAL) {
        /* Log closure of the old period, then retry the new one exactly once. */
        d131_sacch9_flush_period(&h->sacch, &r);
        d131_hook_log_result(h, &r);
        rc = d131_sacch9_feed(&h->sacch, h->session_id, h->arfcn,
                               h->tn, fn, bits, demod_valid, &r);
    }
    d131_hook_log_result(h, &r);
    if (rc == 2 && r.event == D131_EVT_COMPLETE_CRC_OK) {
        struct d132_result l3;
        d131_hook_log_l2_header(h, &r);
        if (d132_feed(&h->d132, r.l2_bits, r.end_fn, &l3) >= 0)
            d132_write_csv(g_d132, &h->d132, &l3);
    }
}

void d131_rx_hook_csd(struct d131_rx_hook *h, uint32_t fn,
                      size_t nbytes, enum d131_csd_mode mode)
{
    struct d131_csd9_record r;
    if (!d131_rx_hook_is_live(h))
        return;
    memset(&r, 0, sizeof(r));
    r.session_id = h->session_id;
    r.fn = fn;
    r.arfcn = h->arfcn;
    r.tn = h->tn;
    r.mode = mode;
    r.cipher = h->cipher;
    r.channel_block_bytes = (unsigned)nbytes;
    r.raw_channel_block_only = 1;
    if (g_csd) {
        d131_csd9_record_candidate(g_csd, &r);
        fflush(g_csd);
    }
}
void d131_rx_hook_end(struct d131_rx_hook *h)
{
    struct d131_sacch9_result r;
    if (!d131_rx_hook_is_live(h))
        return;
    if (h->sacch.seen_mask) {
        d131_sacch9_finish(&h->sacch, &r);
        d131_hook_log_result(h, &r);
    }
    for (unsigned sapi = 0; sapi <= 3; ++sapi) {
        struct d132_result l3;
        if (d132_finish(&h->d132, (uint8_t)sapi, &l3) == 1)
            d132_write_csv(g_d132, &h->d132, &l3);
    }
    h->initialized = 0;
    h->magic = 0;
}
