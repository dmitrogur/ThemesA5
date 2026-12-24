/* CCCH-D11.2: evidence-only TCH3/FACCH3 classification and L2 trace.
 * GNU AGPLv3-or-later. Does not change burst selection, decryption,
 * FACCH FEC/CRC, TCH3 frames or IQ timing.
 * Soft-bit values are demodulator confidence proxies, NOT SNR/BER.
 */
#ifndef GMR1_D112_DIAG_H
#define GMR1_D112_DIAG_H
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

struct gmr1_d112_diag {
    FILE *fp;
    unsigned long classified_facch, classified_speech, classified_dkab, classified_unknown;
    unsigned long facch_attempts, facch_crc_ok, facch_crc_bad;
    unsigned long speech_demod, io_fail;
    int active;
};
struct gmr1_d112_soft {
    double mean_abs;
    double near_zero_fraction;
};
static inline struct gmr1_d112_soft
 gmr1_d112_soft_measure(const int8_t *bits, unsigned n)
{
    struct gmr1_d112_soft r={0.0,0.0};
    unsigned i, weak=0;
    unsigned long long total=0;
    if (!bits || !n) return r;
    for (i=0;i<n;i++) {
        int v=(int)bits[i];
        unsigned ab=(unsigned)(v<0 ? -v : v);
        total+=ab;
        if (ab<=8u) weak++;
    }
    r.mean_abs=(double)total/n;
    r.near_zero_fraction=(double)weak/n;
    return r;
}
/* Only a legacy pattern used by the receiver's pre-existing Assignment Command
 * test is exposed. This is NOT a general LAPSat/L3 protocol decoder. */
static inline const char *gmr1_d112_l2_hint(const uint8_t *l2, int valid)
{
    if (!valid || !l2) return "NOT_DECODED";
    if (l2[3]==0x06 && l2[4]==0x2e) return "RR_ASSIGNMENT_CMD1_PATTERN";
    return "LAPSAT_UNPARSED";
}
static inline int gmr1_d112_diag_open(struct gmr1_d112_diag *d, const char *stem)
{
    char *name;
    size_t n;
    if (!d || !stem) return -1;
    memset(d,0,sizeof(*d));
    if (strlen(stem) > (size_t)-1-16) return -1;
    n=strlen(stem)+16;
    name=malloc(n);
    if (!name) return -1;
    if (snprintf(name,n,"%s.d112.csv",stem)<0) { free(name); return -1; }
    d->fp=fopen(name,"w");
    free(name);
    if (!d->fp) return -1;
    if (fputs("event,fn,selected,sync_id,energy,dkab_threshold,toa,soft_mean_abs,soft_weak_fraction,crc,conv,cipher,l2_hint,l2_hex\n",d->fp)==EOF) {
        fclose(d->fp); d->fp=NULL; return -1;
    }
    d->active=1;
    return 0;
}
static inline void gmr1_d112_diag_event(struct gmr1_d112_diag *d,
    const char *event, int fn, const char *selected, int sid,
    double energy, double threshold, double toa,
    struct gmr1_d112_soft soft, int crc, int conv,
    const char *cipher, const uint8_t *l2, unsigned l2_len)
{
    unsigned i;
    if (!d || !d->active || !d->fp || d->io_fail) return;
    if (fprintf(d->fp,"%s,%d,%s,%d,%.6f,%.6f,%.3f,%.3f,%.5f,%d,%d,%s,%s,",
          event,fn,selected,sid,energy,threshold,toa,soft.mean_abs,
          soft.near_zero_fraction,crc,conv,cipher,
          gmr1_d112_l2_hint(l2, l2_len==10)) < 0) { d->io_fail++; return; }
    if (l2 && l2_len) {
        for (i=0;i<l2_len;i++)
            if (fprintf(d->fp,"%02x",l2[i])<0) { d->io_fail++; return; }
    }
    if (fputc('\n',d->fp)==EOF) d->io_fail++;
}
static inline void gmr1_d112_diag_close(struct gmr1_d112_diag *d, const char *why)
{
    if (!d || !d->active) return;
    fprintf(stderr,"[CCCH-D11.2] SUMMARY reason=%s classified_facch=%lu"
       " classified_speech=%lu classified_dkab=%lu classified_unknown=%lu facch_attempts=%lu"
       " facch_crc_ok=%lu facch_crc_fail=%lu speech_demod=%lu io_errors=%lu\n",
       why,d->classified_facch,d->classified_speech,d->classified_dkab,d->classified_unknown,
       d->facch_attempts,d->facch_crc_ok,d->facch_crc_bad,
       d->speech_demod,d->io_fail);
    if (d->fp && fclose(d->fp)) d->io_fail++;
    d->fp=NULL;
    d->active=0;
}
#endif
