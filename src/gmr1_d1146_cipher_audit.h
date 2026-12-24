/* GMR-1 D11.4.6: audit the actual A5-GMR-1 Kc branch without inferring
 * the over-the-air cipher mode from a cleartext CRC hypothesis.
 * GNU AGPLv3-or-later (same as osmo-gmr).
 */
#ifndef GMR1_D1146_CIPHER_AUDIT_H
#define GMR1_D1146_CIPHER_AUDIT_H
#include <stdio.h>
#include <stdint.h>

struct gmr1_d1146_cipher_audit {
    unsigned long facch_no_keystream_attempts;
    unsigned long facch_a51_attempts;
    unsigned long facch_a51_crc_ok;
    unsigned long speech_no_keystream_bursts;
    unsigned long speech_a51_bursts;
};

/* These policy helpers must remain the single truth for the A5 branch.
 * ciph_confirmed is set by known-Kc CRC-OK FACCH only.  A missing Kc
 * NEVER becomes a guessed all-zero Kc. */
static inline int gmr1_d1146_facch_a51(int ciph_confirmed, int kc_present)
{
    return !!ciph_confirmed && !!kc_present;
}
static inline int gmr1_d1146_facch_retry_a51(int ciph_confirmed,
                                              int kc_present, int crc_failed)
{
    return !ciph_confirmed && !!kc_present && !!crc_failed;
}
static inline int gmr1_d1146_speech_a51(int ciph_confirmed, int kc_present)
{
    return !!ciph_confirmed && !!kc_present;
}
static inline void gmr1_d1146_facch_attempt(struct gmr1_d1146_cipher_audit *a,
                                              int used_a51, int crc_ok)
{
    if (used_a51) {
        a->facch_a51_attempts++;
        if (crc_ok) a->facch_a51_crc_ok++;
    } else a->facch_no_keystream_attempts++;
}
static inline void gmr1_d1146_speech_burst(struct gmr1_d1146_cipher_audit *a,
                                            int used_a51)
{
    if (used_a51) a->speech_a51_bursts++;
    else a->speech_no_keystream_bursts++;
}
/* Audit reports what the PROGRAM actually did, not what the radio used.
 * The latter stays UNKNOWN unless validated L3 ciphering evidence exists. */
static inline void gmr1_d1146_summary(FILE *f,
                        const struct gmr1_d1146_cipher_audit *a,
                        int kc_present, int ciph_confirmed, const char *reason)
{
    fprintf(f,"[CCCH-D11.4.6] CIPHER_AUDIT reason=%s"
            " kc_supplied=%d ciph_confirmed=%d"
            " facch_no_keystream=%lu facch_a51_attempts=%lu"
            " facch_a51_crc_ok=%lu speech_no_keystream=%lu"
            " speech_a51=%lu kc_used_in_run=%d air_cipher=UNKNOWN\n",
            reason ? reason : "UNSPECIFIED",!!kc_present,!!ciph_confirmed,
            a->facch_no_keystream_attempts,a->facch_a51_attempts,
            a->facch_a51_crc_ok,a->speech_no_keystream_bursts,
            a->speech_a51_bursts,
            a->facch_a51_attempts > 0 || a->speech_a51_bursts > 0);
}
#endif
