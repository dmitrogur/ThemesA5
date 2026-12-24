/* Thuraya CCCH-D7: bounded, exact-softbit memoization for stateless CCCH FEC.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Only enabled with --ccch-d7-full-cache, which always schedules ALL STNs.
 * Caching happens AFTER real IQ mapping, power gate, and demodulation.
 * The stateless gmr1_ccch_decode() operates on 432 soft bits only: no FN,
 * STN, ARFCN, or beam-dependent context. Hash is just an index hint: exact
 * memcmp of all 432 sbit_t bytes is mandatory before reusing CRC/L2/conv.
 * Global table is process-local; gmr1_rx is a single-threaded offline tool.
 * NOT safe for concurrent readers/writers without synchronization.
 * Memory is bounded; replacement affects speed only, never correctness.
 */
#ifndef THURAYA_CCCH_CACHE_D7_H
#define THURAYA_CCCH_CACHE_D7_H

#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define CCCH_D7_BITS 432u
#define CCCH_D7_CACHE_SLOTS 32768u

struct ccch_d7_cache_entry {
    uint64_t hash;
    unsigned valid;
    sbit_t bits[CCCH_D7_BITS];
    uint8_t l2[24];
    int crc, conv;
};

static struct ccch_d7_cache_entry *ccch_d7_table;
static int ccch_d7_alloc_attempted, ccch_d7_report_registered;
static unsigned long long ccch_d7_requests, ccch_d7_hits;
static unsigned long long ccch_d7_fec_calls, ccch_d7_replacements;
static unsigned long long ccch_d7_nonempty, ccch_d7_alloc_failures;

static uint64_t
ccch_d7_soft_hash(const sbit_t bits[CCCH_D7_BITS])
{
    uint64_t hash = UINT64_C(14695981039346656037);
    unsigned i;
    const unsigned char *buf = (const unsigned char *)bits;
    for (i = 0; i < sizeof(sbit_t) * CCCH_D7_BITS; i++) {
        hash ^= buf[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

/* Never changes CRC, convolution return value, or L2 relative to the
 * original decoder: every hit is verified byte-for-byte. */
static int
ccch_d7_decode(uint8_t l2[24], const sbit_t ebits[CCCH_D7_BITS], int *conv)
{
    struct ccch_d7_cache_entry *e = NULL;
    uint64_t hash;
    int rv, local_conv = 0;

    ccch_d7_requests++;
    if (!ccch_d7_alloc_attempted) {
        ccch_d7_alloc_attempted = 1;
        ccch_d7_table = calloc(CCCH_D7_CACHE_SLOTS, sizeof(*ccch_d7_table));
        if (!ccch_d7_table) ccch_d7_alloc_failures++;
    }
    if (ccch_d7_table) {
        hash = ccch_d7_soft_hash(ebits);
        e = &ccch_d7_table[(unsigned)(hash & (CCCH_D7_CACHE_SLOTS - 1u))];
        if (e->valid && e->hash == hash &&
            memcmp(e->bits, ebits, sizeof(e->bits)) == 0) {
            ccch_d7_hits++;
            memcpy(l2, e->l2, sizeof(e->l2));
            if (conv) *conv = e->conv;
            return e->crc;
        }
    }

    ccch_d7_fec_calls++;
    rv = gmr1_ccch_decode(l2, ebits, &local_conv);
    if (conv) *conv = local_conv;
    if (e) {
        if (e->valid) ccch_d7_replacements++;
        else ccch_d7_nonempty++;
        e->hash = hash;
        memcpy(e->bits, ebits, sizeof(e->bits));
        memcpy(e->l2, l2, sizeof(e->l2));
        e->crc = rv;
        e->conv = local_conv;
        e->valid = 1u;
    }
    return rv;
}

static void
ccch_d7_summary(void)
{
    fprintf(stderr,
        "[CCCH-D7] mode=FULL_EXACT_SOFTBIT_CACHE slots=%u"
        " requests=%llu fec_calls=%llu cache_hits=%llu"
        " hit_rate=%.2f%% occupied=%llu replacements=%llu"
        " alloc_failures=%llu completeness=ALL_24_STN\n",
        CCCH_D7_CACHE_SLOTS, ccch_d7_requests, ccch_d7_fec_calls,
        ccch_d7_hits,
        ccch_d7_requests ? 100.0 * (double)ccch_d7_hits /
                           (double)ccch_d7_requests : 0.0,
        ccch_d7_nonempty, ccch_d7_replacements, ccch_d7_alloc_failures);
    free(ccch_d7_table);
    ccch_d7_table = NULL;
}

static void
ccch_d7_register_report(void)
{
    if (!ccch_d7_report_registered) {
        ccch_d7_report_registered = 1;
        (void)atexit(ccch_d7_summary);
    }
}

#endif /* THURAYA_CCCH_CACHE_D7_H */
