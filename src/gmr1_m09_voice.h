/* M09 Voice R1: observational TCH3 validation, no known Kc.
 * No modifications to AMBE, crypto, PHY, or existing D11 outputs.
 * Per-session TSV is evidence of RF/FEC/candidate emission, NOT speech.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_M09_VOICE_H
#define GMR1_M09_VOICE_H
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

struct gmr1_m09_voice_stats {
    uint64_t burst_mapped, burst_map_failed, energy_weak, energy_strong;
    uint64_t detector_failed, detector_facch, detector_speech;
    uint64_t speech_demod_ok, speech_demod_failed;
    uint64_t speech_fec_pair_ok, speech_fec_pair_failed;
};

/* Emitted pairs are counted by D11 after the deferred FACCH veto is flushed.
 * A successful FEC decode is only a candidate: unknown cipher mode and no
 * known Kc mean zero verified user audio in this release. */
static const char *gmr1_m09_voice_status(unsigned long long emitted_pairs,
                                         int output_failed)
{
    if (output_failed) return "OUTPUT_ERROR";
    return emitted_pairs ? "CANDIDATE_ONLY_NO_KC" : "NO_AMBE_CANDIDATE_NO_KC";
}

/* Write an independent, bounded record after the D11 holdback is flushed.
 * Only metadata. Never copy AMBE bytes, FACCH L2, or decrypted guesses.
 * Return 0 only when a complete record was stored and closed. */
static int gmr1_m09_voice_write(const char *stem, int bcch, int arfcn,
        int tn, int final_fn, const char *close_reason,
        const struct gmr1_m09_voice_stats *s,
        unsigned long facch_crc_ok, unsigned long facch_crc_fail,
        unsigned long long emitted_pairs,
        unsigned long holdback_crc_veto, unsigned long holdback_coherent,
        unsigned long holdback_tentative, int source_end_observed,
        int output_failed)
{
    FILE *f;
    char *path;
    size_t n;
    int rv=0;
    if (!stem || !s || !close_reason) return -1;
    n=strlen(stem);
    if (n>4096 || n>(size_t)-1-32) return -1;
    path=malloc(n+32);
    if (!path) return -1;
    memcpy(path,stem,n);
    memcpy(path+n,".m09_voice.tsv",sizeof(".m09_voice.tsv"));
    f=fopen(path,"w");
    free(path);
    if (!f) return -1;
    if (fputs("bcch_arfcn\ttraffic_arfcn\ttn\tlast_fn\tclose_reason\t"
              "mapped\tmap_failed\tweak_energy\tstrong_energy\t"
              "detect_failed\tdetected_facch\tdetected_speech\t"
              "speech_demod_ok\tspeech_demod_failed\t"
              "speech_fec_pairs_ok\tspeech_fec_pairs_failed\t"
              "facch_crc_ok\tfacch_crc_failed\t"
              "holdback_facch_veto\tholdback_coherent\tholdback_tentative\t"
              "emitted_ambe_pairs\temitted_ambe_frames\tsource_end_observed\t"
              "output_failed\tcipher_state\tcontent_verified\tresult_status\n",f)<0) rv=-1;
    if (!rv && fprintf(f,
             "%d\t%d\t%d\t%d\t%s\t"
             "%llu\t%llu\t%llu\t%llu\t"
             "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t"
             "%lu\t%lu\t%lu\t%lu\t%lu\t%llu\t%llu\t%d\t%d\t"
             "NO_KC_MODE_UNVERIFIED\t0\t%s\n",
             bcch,arfcn,tn,final_fn,close_reason,
             (unsigned long long)s->burst_mapped,
             (unsigned long long)s->burst_map_failed,
             (unsigned long long)s->energy_weak,
             (unsigned long long)s->energy_strong,
             (unsigned long long)s->detector_failed,
             (unsigned long long)s->detector_facch,
             (unsigned long long)s->detector_speech,
             (unsigned long long)s->speech_demod_ok,
             (unsigned long long)s->speech_demod_failed,
             (unsigned long long)s->speech_fec_pair_ok,
             (unsigned long long)s->speech_fec_pair_failed,
             facch_crc_ok,facch_crc_fail,holdback_crc_veto,
             holdback_coherent,holdback_tentative,emitted_pairs,
             2ULL*emitted_pairs,source_end_observed,output_failed,
             gmr1_m09_voice_status(emitted_pairs,output_failed))<0)rv=-1;
    if (fclose(f)) rv=-1;
    return rv;
}
#endif
