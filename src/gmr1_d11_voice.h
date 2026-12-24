/* CCCH-D11: per-session TCH3 evidence writer. GNU AGPLv3-or-later.
 * No dependency on Osmocom; also compiled by isolated regression tests.
 * Candidate AMBE is NOT evidence of valid intelligible speech.
 */
#ifndef GMR1_D11_VOICE_H
#define GMR1_D11_VOICE_H
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

struct gmr1_d11_voice {
    FILE *raw;
    FILE *csv;
    char *stem;
    unsigned long long pairs;
    unsigned facch_ok, facch_fail, events;
    int last_fn, active, failed;
};

static const char *gmr1_d11_cipher_label(int ciph, int have_kc)
{
    if (ciph && have_kc) return "A5_1_FACCH_CRC";
    if (have_kc) return "KC_PRESENT_MODE_UNVERIFIED";
    return "NO_KC_MODE_UNVERIFIED";
}

static void gmr1_d11_event(struct gmr1_d11_voice *v, const char *type,
                           int fn, int conv0, int conv1, int crc, int facch_conv,
                           float toa, const char *cipher, long long offset,
                           const uint8_t *l2, unsigned l2_size)
{
    unsigned i;
    if (!v->active || !v->csv || v->failed) return;
    if (fprintf(v->csv, "%s,%d,%d,%d,%d,%d,%.3f,%s,%lld,",
                type, fn, conv0, conv1, crc, facch_conv,
                (double)toa, cipher, offset) < 0) {
        v->failed = 1; return;
    }
    if (l2 && l2_size) {
        for (i=0; i<l2_size; i++)
            if (fprintf(v->csv, "%02x", l2[i]) < 0) { v->failed=1; return; }
    }
    if (fputc('\n', v->csv) == EOF) v->failed=1;
    v->last_fn=fn;
    v->events++;
}

static int gmr1_d11_begin(struct gmr1_d11_voice *v, const char *prefix,
                           unsigned session, int arfcn, int tn, int assignment_fn,
                           const char *cipher)
{
    size_t n;
    char *path;
    int used;
    memset(v, 0, sizeof(*v));
    if (!prefix || !*prefix) return -1;
    if (strlen(prefix) > (size_t)-1 - 128) return -1;
    n=strlen(prefix)+128;
    v->stem=malloc(n);
    path=malloc(n+16);
    if (!v->stem || !path) goto fail;
    used=snprintf(v->stem,n,"%s_%u_arfcn%d_tn%d_fn%d",
                  prefix,session,arfcn,tn,assignment_fn);
    if (used<0 || (size_t)used>=n) goto fail;
    snprintf(path,n+16,"%s.dat",v->stem);
    v->raw=fopen(path,"wb");
    if (!v->raw) goto fail;
    snprintf(path,n+16,"%s.d11.csv",v->stem);
    v->csv=fopen(path,"w");
    if (!v->csv) goto fail;
    if (fputs("event,fn,conv0,conv1,facch_crc,facch_conv,toa,cipher_status,raw_offset,l2_hex\n", v->csv)==EOF)
        goto fail;
    v->active=1;
    v->last_fn=assignment_fn;
    gmr1_d11_event(v,"ASSIGN",assignment_fn,-1,-1,-1,-1,0.0f,cipher,-1,NULL,0);
    fprintf(stderr,"[CCCH-D11] SESSION_START stem=%s (candidate AMBE, not verified speech)\n",v->stem);
    free(path);
    return v->failed ? -1 : 0;
fail:
    fprintf(stderr,"[CCCH-D11] OUTPUT_ERROR: %s\n",strerror(errno));
    if (v->raw) fclose(v->raw);
    if (v->csv) fclose(v->csv);
    free(v->stem); free(path);
    memset(v,0,sizeof(*v));
    v->failed=1;
    return -1;
}

static int gmr1_d11_speech(struct gmr1_d11_voice *v, int fn,
                            int conv0, int conv1, float toa,
                            const char *cipher,
                            const uint8_t frame0[10], const uint8_t frame1[10])
{
    long long off;
    if (!v->active || !v->raw || v->failed) return -1;
    if (v->pairs > (unsigned long long)0x7fffffffffffffffULL / 20) return -1;
    off=(long long)(v->pairs*20ULL);
    if (fwrite(frame0,1,10,v->raw)!=10 || fwrite(frame1,1,10,v->raw)!=10) {
        v->failed=1;
        fprintf(stderr,"[CCCH-D11] OUTPUT_ERROR raw write fn=%d\n",fn);
        return -1;
    }
    v->pairs++;
    gmr1_d11_event(v,"SPEECH",fn,conv0,conv1,-1,-1,toa,cipher,off,NULL,0);
    return v->failed ? -1 : 0;
}

static void gmr1_d11_close(struct gmr1_d11_voice *v, int fn, const char *why)
{
    if (!v->active && !v->stem) return;
    if (v->active) {
        gmr1_d11_event(v,"END",fn,-1,-1,-1,-1,0.0f,"NOT_APPLICABLE",-1,NULL,0);
        fprintf(stderr,"[CCCH-D11] SESSION_END reason=%s speech_bursts=%llu"
                " ambe_frames=%llu facch_crc_ok=%u facch_crc_fail=%u io_failed=%d\n",
                why, v->pairs, 2ULL*v->pairs, v->facch_ok, v->facch_fail, v->failed);
    }
    if (v->csv && fclose(v->csv)) fprintf(stderr,"[CCCH-D11] CSV_CLOSE_ERROR\n");
    if (v->raw && fclose(v->raw)) fprintf(stderr,"[CCCH-D11] RAW_CLOSE_ERROR\n");
    free(v->stem);
    memset(v,0,sizeof(*v));
}
#endif
