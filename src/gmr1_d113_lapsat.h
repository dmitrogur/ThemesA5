/* CCCH-D11.3.1: conservative GMR-1 LAPSat Type-A FACCH3 receive-only analyzer.
 * Source: ETSI TS 101 376-4-6 V1.2.1 §§5, 6, 8.8.3, 10.
 * FACCH3 exposes 76 bits, packed into 10 bytes by osmo-gmr. The LAST
 * nibble is carried in bits 3..0 of l2[9] (facch3.c uses packed bits).
 * This code NEVER changes radio cipher state or receiver routing.
 * Copyright (C) 2026; GNU AGPLv3-or-later.
 */
#ifndef GMR1_D113_LAPSAT_H
#define GMR1_D113_LAPSAT_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GMR1_D113_FACCH_BITS 76u
#define GMR1_D113_N201 7u
#define GMR1_D113_L3_MAX 251u

enum gmr1_d113_format { GMR1_D113_I, GMR1_D113_S, GMR1_D113_U };
struct gmr1_d113_frame {
    unsigned sst, cr, sapi, si, lpd, lfi, control, pf, ns, nr;
    enum gmr1_d113_format fmt;
    const char *subtype;
    uint8_t info[GMR1_D113_N201];
    unsigned info_len;
    int valid;
    const char *error;
};
static inline unsigned gmr1_d113_bit(const uint8_t *b, unsigned pos) {
    if (pos >= 72u) return (unsigned)((b[9] >> (75u-pos)) & 1u);
    return (unsigned)((b[pos/8] >> (7u-(pos%8u))) & 1u);
}
static inline unsigned gmr1_d113_bits(const uint8_t *b, unsigned pos, unsigned n) {
    unsigned x=0, i;
    for (i=0;i<n;i++) x=(x<<1)|gmr1_d113_bit(b,pos+i);
    return x;
}
static inline const char *gmr1_d113_format_name(enum gmr1_d113_format f) {
    return f==GMR1_D113_I ? "I" : f==GMR1_D113_S ? "S" : "U";
}
static inline int gmr1_d113_decode(const uint8_t *l2, unsigned n, struct gmr1_d113_frame *f) {
    unsigned a, ctl, low_ctl, length, info_pos, i;
    if (!f) return -1;
    memset(f,0,sizeof(*f));
    f->error="MALFORMED"; f->subtype="UNKNOWN";
    if (!l2 || n<10) { f->error="SHORT_L1"; return -1; }
    a=l2[0];
    f->sst=a&1u; f->cr=(a>>1)&1u; f->sapi=(a>>2)&3u;
    f->si=(a>>4)&1u; f->lpd=(a>>5)&3u; f->lfi=(a>>7)&1u;
    ctl=gmr1_d113_bits(l2,8u,12u);
    f->control=ctl;
    f->pf=(ctl>>6)&1u;
    if (!(ctl&1u)) {
        f->fmt=GMR1_D113_I; f->subtype="I";
        f->ns=(ctl>>1)&31u; f->nr=(ctl>>7)&31u;
    } else if (!(ctl&2u)) {
        f->fmt=GMR1_D113_S;
        f->nr=(ctl>>7)&31u;
        switch ((ctl>>2)&3u) {
          case 0u: f->subtype="RR"; break;
          case 2u: f->subtype="GREJ"; break;
          default: f->subtype="S_RESERVED"; break;
        }
    } else {
        f->fmt=GMR1_D113_U;
        low_ctl=ctl & ~0x40u; /* poll/final is variable */
        if (low_ctl==0x003u) f->subtype="UI";
        else if (low_ctl==0x183u) f->subtype="UA";
        else if (low_ctl==0x00fu) f->subtype="DM";
        else if (low_ctl==0x103u) f->subtype="DISC";
        else if ((low_ctl & ~0x200u)==0x08fu) f->subtype="SABM";
        else f->subtype="U_RESERVED";
    }
    if (f->lpd!=0u) { f->error="LPD_UNSUPPORTED"; return -1; }
    if (f->sapi==1u) { f->error="SAPI_RESERVED"; return -1; }
    if (f->fmt != GMR1_D113_I && f->si) { f->error="SI_NON_I"; return -1; }
    if (f->fmt==GMR1_D113_S && !strcmp(f->subtype,"S_RESERVED")) {
        f->error="S_RESERVED";return -1;
    }
    if (f->fmt==GMR1_D113_U && !strcmp(f->subtype,"U_RESERVED")) {
        f->error="U_RESERVED";return -1;
    }
    info_pos=20u;
    if (f->lfi) {
        length=gmr1_d113_bits(l2, info_pos, 8u);
        info_pos+=8u;
        if (length>6u) { f->error="LFI_LENGTH_OVER_CAPACITY";return -1; }
    } else length=GMR1_D113_N201;
    if (info_pos+length*8u >GMR1_D113_FACCH_BITS) {
        f->error="LENGTH_EXCEEDS_FRAME";return -1;
    }
    /* ETSI GMR-1 04.006 Annex B.4.3: an I-frame must carry at
     * least one information octet. LFI=0 implies N201=7 octets. */
    if (f->fmt==GMR1_D113_I && length==0u) {
        f->error="I_LENGTH_ZERO";return -1;
    }
    if (f->fmt==GMR1_D113_I && f->si && f->lfi) {
        f->error="I_SI_WITH_LFI";return -1;
    }
    /* The 76-bit FACCH3 Type-A container includes every information
     * bit, followed by zero fill when LFI is set. Only the LOW nibble
     * of the last octet belongs to the 76-bit L2 block; the HIGH nibble
     * is not transmitted and must not be tested here. (ETSI 5.2.) */
    for (i=info_pos+length*8u;i<GMR1_D113_FACCH_BITS;i++) {
        if (gmr1_d113_bit(l2,i)) { f->error="NONZERO_FILL";return -1; }
    }
    f->info_len=length;
    for (i=0;i<length;i++) f->info[i]=(uint8_t)gmr1_d113_bits(l2,info_pos+8u*i,8u);
    if (f->fmt==GMR1_D113_S) {
        if (!strcmp(f->subtype,"GREJ")) {
            if (length!=2u) { f->error="GREJ_LENGTH";return -1; }
        } else if (length!=0u) { f->error="S_WITH_INFO";return -1; }
    }
    /* U frames without LFI can carry uninterpreted payload. This is
     * structurally valid but NOT proof of an L3 message. */
    f->valid=1; f->error="OK";
    return 0;
}
struct gmr1_d113_link {
    unsigned have_expected, expected_ns, active, partial_n;
    uint8_t partial[GMR1_D113_L3_MAX];
    /* Metadata for a reliable EOF truncation event. */
    int partial_last_fn;
    struct gmr1_d113_frame partial_last_frame;
};
struct gmr1_d113_state {
    FILE *fp;
    struct gmr1_d113_link links[8];
    unsigned long frames, invalid, i_frames, s_frames, u_frames, l3_completed;
    unsigned long segments, gaps, truncated, io_errors;
    int enabled;
};
static inline void gmr1_d113_hex(const uint8_t *b, unsigned n, char *s) {
    static const char h[]="0123456789abcdef"; unsigned i;
    for(i=0;i<n;i++) { s[2*i]=h[b[i]>>4]; s[2*i+1]=h[b[i]&15u]; }
    s[2*n]='\0';
}
static inline int gmr1_d113_open(struct gmr1_d113_state *s,const char *stem) {
    char *path; size_t n;
    if (!s||!stem || strlen(stem)>((size_t)-1)-16u) return -1;
    memset(s,0,sizeof(*s)); n=strlen(stem)+16;
    path=malloc(n); if(!path) return -1;
    if (snprintf(path,n,"%s.d113.csv",stem)<0) { free(path);return -1; }
    s->fp=fopen(path,"w");free(path);
    if (!s->fp) return -1;
    if (fputs("event,fn,sapi,sst,format,subtype,cr,si,lfi,ns,nr,pf,info_len,info_hex,detail,l3_pd,l3_type\n",s->fp)==EOF) {
        fclose(s->fp);s->fp=NULL;return -1;
    }
    s->enabled=1;return 0;
}
static inline void gmr1_d113_emit(struct gmr1_d113_state *s,const char *event,
        int fn,const struct gmr1_d113_frame *f,const char *detail,
        const uint8_t *info,unsigned n) {
    char hexb[2*GMR1_D113_L3_MAX+1];
    char *pd="NONE"; int mt=-1;
    if(!s||!s->enabled||!s->fp||s->io_errors) return;
    if(n>GMR1_D113_L3_MAX) { s->io_errors++;return; }
    gmr1_d113_hex(info,n,hexb);
    if (!strcmp(event,"L3_COMPLETE") && n) {
        unsigned v=info[0]&0x0fu;
        if(v==6u) pd="RR";
        else if(v==5u) pd="MM";
        else if(v==3u) pd="CC";
        else if(v==9u) pd="SMS";
        else pd="OTHER";
        if(n>=2u) mt=info[1]; /* only a raw candidate, not a validated RR command */
    }
    if (fprintf(s->fp,"%s,%d,%u,%u,%s,%s,%u,%u,%u,%u,%u,%u,%u,%s,%s,%s,",
        event,fn,f->sapi,f->sst,gmr1_d113_format_name(f->fmt),f->subtype,
        f->cr,f->si,f->lfi,f->ns,f->nr,f->pf,n,hexb,detail,pd)<0 ||
        (mt>=0 ? fprintf(s->fp,"%02x\n",(unsigned)mt) : fputs("NA\n",s->fp))<0)
        s->io_errors++;
}
static inline void gmr1_d113_process(struct gmr1_d113_state *s,int fn,const uint8_t *l2,unsigned n) {
    struct gmr1_d113_frame f;
    struct gmr1_d113_link *link;
    unsigned idx;
    int gap=0, lost_active=0;
    if(!s || !s->enabled) return;
    s->frames++;
    if(gmr1_d113_decode(l2,n,&f)) {
        s->invalid++;
        gmr1_d113_emit(s,"L2_INVALID",fn,&f,f.error,NULL,0);
        return;
    }
    idx=(f.sapi<<1)|f.sst;
    link=&s->links[idx];
    if(f.fmt==GMR1_D113_S) s->s_frames++;
    if(f.fmt==GMR1_D113_U) s->u_frames++;
    if(f.fmt==GMR1_D113_I) s->i_frames++;
    gmr1_d113_emit(s,"L2_FRAME",fn,&f,"CRC_OK",f.info,f.info_len);
    if(f.fmt!=GMR1_D113_I) {
        if(f.fmt==GMR1_D113_U && !strcmp(f.subtype,"UI") && f.info_len) {
            /* UI is unacknowledged unsegmented data; do not force it into I sequence. */
            gmr1_d113_emit(s,"L3_COMPLETE",fn,&f,"UI_UNACKNOWLEDGED",f.info,f.info_len);
            s->l3_completed++;
        }
        if (!strcmp(f.subtype,"SABM") || !strcmp(f.subtype,"DISC") || !strcmp(f.subtype,"DM")) {
            if(link->active) { s->truncated++;gmr1_d113_emit(s,"L3_TRUNCATED",fn,&f,"LINK_CONTROL",NULL,0); }
            memset(link,0,sizeof(*link));
        }
        return;
    }
    if(link->have_expected && f.ns!=link->expected_ns) {
        s->gaps++;gap=1;
        gmr1_d113_emit(s,"SEQ_GAP",fn,&f,"NS_DISCONTINUITY",NULL,0);
        if(link->active) {
            lost_active=1;
            s->truncated++;
            gmr1_d113_emit(s,"L3_TRUNCATED",fn,&f,"MISSING_SEGMENT",NULL,0);
            link->active=0;link->partial_n=0;
        }
    }
    link->have_expected=1;link->expected_ns=(f.ns+1u)&31u;
    if(f.si) {
        if(link->partial_n+f.info_len > GMR1_D113_L3_MAX) {
            s->truncated++;
            gmr1_d113_emit(s,"L3_TRUNCATED",fn,&f,"MAX_251",NULL,0);
            link->active=0;link->partial_n=0;return;
        }
        memcpy(link->partial+link->partial_n,f.info,f.info_len);
        link->partial_n+=f.info_len;link->active=1;s->segments++;
        link->partial_last_fn=fn;
        link->partial_last_frame=f;
        gmr1_d113_emit(s,"L3_SEGMENT",fn,&f,"MORE",f.info,f.info_len);
        return;
    }
    if(link->active) {
        if(link->partial_n+f.info_len>GMR1_D113_L3_MAX) {
            s->truncated++;
            gmr1_d113_emit(s,"L3_TRUNCATED",fn,&f,"MAX_251",NULL,0);
            link->active=0;link->partial_n=0;return;
        }
        memcpy(link->partial+link->partial_n,f.info,f.info_len);
        link->partial_n+=f.info_len;
        gmr1_d113_emit(s,"L3_COMPLETE",fn,&f,"REASSEMBLED",link->partial,link->partial_n);
        link->active=0;link->partial_n=0;s->l3_completed++;
    } else if (lost_active) {
        /* Missing segment from the same link: do not present a tail as L3. */
        gmr1_d113_emit(s,"L3_ORPHAN",fn,&f,"SEGMENT_TAIL_AFTER_GAP",f.info,f.info_len);
    } else if (f.info_len) {
        gmr1_d113_emit(s,"L3_COMPLETE",fn,&f,gap?"SINGLE_AFTER_GAP":"SINGLE",f.info,f.info_len);
        s->l3_completed++;
    } else {
        gmr1_d113_emit(s,"L3_EMPTY",fn,&f,"ZERO_LENGTH_I",NULL,0);
    }
}
static inline void gmr1_d113_close(struct gmr1_d113_state *s,const char *why) {
    unsigned i;
    if(!s||!s->enabled) return;
    for(i=0;i<8;i++) {
        struct gmr1_d113_link *link=&s->links[i];
        if (!link->active) continue;
        s->truncated++;
        /* Prior D11.3 incremented the summary count without a matching
         * CSV event. Preserve the last segment's frame/SAPI/FN and the
         * uncompleted bytes, but NEVER emit L3_COMPLETE at shutdown. */
        gmr1_d113_emit(s,"L3_TRUNCATED",link->partial_last_fn,
            &link->partial_last_frame,"SESSION_END_UNFINISHED",
            link->partial,link->partial_n);
        link->active=0;
        link->partial_n=0;
    }
    if (s->fp) {
        if (fflush(s->fp)==EOF) s->io_errors++;
        if (fclose(s->fp)!=0) s->io_errors++;
    }
    s->fp=NULL;s->enabled=0;
    fprintf(stderr,"[CCCH-D11.3.1] SUMMARY reason=%s l2_crc_ok=%lu l2_invalid=%lu"
        " i=%lu s=%lu u=%lu l3_complete=%lu segments=%lu seq_gaps=%lu"
        " l3_truncated=%lu io_errors=%lu cipher_state=UNVERIFIED\n",
        why?why:"UNKNOWN",s->frames,s->invalid,s->i_frames,s->s_frames,s->u_frames,
        s->l3_completed,s->segments,s->gaps,s->truncated,s->io_errors);
}
#endif
