/* D12.2: receive-only, CRC-gated LAPSat / L3 diagnostic on SDCCH and FACCH3.
 * ETSI GMR-1 04.006 (LAPSat) and 04.008 (RR/MM message identification).
 * Does NOT change cipher state, route traffic, or assume a deciphered message.
 * GNU AGPLv3-or-later, 2026.
 */
#ifndef GMR1_D122_LAPSAT_H
#define GMR1_D122_LAPSAT_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gmr1_d113_lapsat.h"
#include "gmr1_d123_sms.h"

#define GMR1_D122_L3_MAX 251u
#define GMR1_D122_CHANNELS 5u /* SDCCH UW 0..3 and FACCH3 index 4 */
#define GMR1_D122_FACCH_CHANNEL 4u

struct gmr1_d122_frame {
    unsigned sapi, sst, cr, si, lfi, lpd, ns, nr, pf;
    enum gmr1_d113_format fmt;
    const char *subtype;
    const char *error;
    unsigned info_len;
    uint8_t info[8];
};
struct gmr1_d122_link {
    unsigned have_expected, expected_ns, have_last_ns, last_ns;
    unsigned last_info_len, active, partial_len, orphan_wait;
    uint8_t last_info[8];
    uint8_t partial[GMR1_D122_L3_MAX];
    int last_fn, last_arfcn, last_tn;
};
struct gmr1_d122_state {
    FILE *fp;
    struct gmr1_d122_link link[GMR1_D122_CHANNELS][4][2];
    unsigned session[GMR1_D122_CHANNELS];
    unsigned long crc_ok_input, l2_invalid, l3_complete, l3_truncated;
    unsigned long seq_gaps, retransmissions, cipher_commands, io_errors;
    int enabled;
    struct gmr1_d123_sms_state sms;
    unsigned hypothesis_finalized, hypothesis_merged; /* copy-only bookkeeping */
};
/* osmo_ubit2pbit_ext(..., lsb_mode=1) stores bit i at bit (i%8).
 * Convert the 84 significant bits to the on-air octet MSB convention
 * before interpreting LAPSat address / 12-bit control / fields. */
static inline void gmr1_d122_lsb_to_msb_84(const uint8_t in[11],uint8_t out[11])
{
    unsigned i;
    memset(out,0,11);
    for (i=0;i<84;i++)
        if ((in[i/8]>>(i%8))&1u)
            out[i/8] |= (uint8_t)(0x80u>>(i%8));
}
static inline unsigned gmr1_d122_bits(const uint8_t *b,unsigned pos,unsigned count)
{
    unsigned j,v=0;
    for (j=0;j<count;j++) v=(v<<1)|((b[(pos+j)/8]>>(7-((pos+j)%8)))&1u);
    return v;
}
static inline int gmr1_d122_decode_sdcch(const uint8_t pbit_lsb[11],
                                           struct gmr1_d122_frame *f)
{
    uint8_t b[11];
    unsigned ctl, length, info_pos, i, low_ctl;
    if (!pbit_lsb || !f) return -1;
    memset(f,0,sizeof(*f));
    f->subtype="UNKNOWN";f->error="INVALID";
    gmr1_d122_lsb_to_msb_84(pbit_lsb,b);
    f->sst=b[0]&1u; f->cr=(b[0]>>1)&1u;f->sapi=(b[0]>>2)&3u;
    f->si=(b[0]>>4)&1u;f->lpd=(b[0]>>5)&3u;f->lfi=(b[0]>>7)&1u;
    ctl=gmr1_d122_bits(b,8,12);
    f->pf=(ctl>>6)&1u;
    if (!(ctl&1u)) {
        f->fmt=GMR1_D113_I;f->subtype="I";
        f->ns=(ctl>>1)&31u;f->nr=(ctl>>7)&31u;
    } else if (!(ctl&2u)) {
        f->fmt=GMR1_D113_S;f->nr=(ctl>>7)&31u;
        switch ((ctl>>2)&3u) {
        case 0:f->subtype="RR";break;
        case 2:f->subtype="GREJ";break;
        default:f->subtype="S_RESERVED";break;
        }
    } else {
        f->fmt=GMR1_D113_U;
        low_ctl=ctl&~0x40u;
        if (low_ctl==0x003u)f->subtype="UI";
        else if (low_ctl==0x183u)f->subtype="UA";
        else if (low_ctl==0x00fu)f->subtype="DM";
        else if (low_ctl==0x103u)f->subtype="DISC";
        else if ((low_ctl&~0x200u)==0x08fu)f->subtype="SABM";
        else f->subtype="U_RESERVED";
    }
    if (f->lpd) {f->error="LPD_UNSUPPORTED";return -1;}
    if (f->sapi==1u) {f->error="SAPI_RESERVED";return -1;}
    if (f->fmt!=GMR1_D113_I && f->si) {f->error="SI_NON_I";return -1;}
    if (f->fmt==GMR1_D113_S && !strcmp(f->subtype,"S_RESERVED")) {
        f->error="S_RESERVED";return -1;
    }
    if (f->fmt==GMR1_D113_U && !strcmp(f->subtype,"U_RESERVED")) {
        f->error="U_RESERVED";return -1;
    }
    info_pos=20;
    if (f->lfi) {
        length=gmr1_d122_bits(b,20,8);
        info_pos+=8;
        if (length>7u) {f->error="LFI_LENGTH_OVER_CAPACITY";return -1;}
    } else length=8u; /* SDCCH 84 bits: 20-bit header + 8 octets */
    if (info_pos+8*length>84u) {f->error="LENGTH_EXCEEDS_FRAME";return -1;}
    if (f->fmt==GMR1_D113_I && length==0u) {
        f->error="I_LENGTH_ZERO";return -1;
    }
    if (f->fmt==GMR1_D113_I && f->si && f->lfi) {
        f->error="I_SI_WITH_LFI";return -1;
    }
    for (i=info_pos+8*length;i<84;i++)
        if (gmr1_d122_bits(b,i,1)) {f->error="NONZERO_FILL";return -1;}
    f->info_len=length;
    for (i=0;i<length;i++) f->info[i]=(uint8_t)gmr1_d122_bits(b,info_pos+8*i,8);
    if (f->fmt==GMR1_D113_S) {
        if (!strcmp(f->subtype,"GREJ")) {
            if (length!=2u) {f->error="GREJ_LENGTH";return -1;}
        } else if (length!=0u) {f->error="S_WITH_INFO";return -1;}
    }
    f->error="OK";
    return 0;
}
static inline int gmr1_d122_decode_facch(const uint8_t pbit[10],
                                           struct gmr1_d122_frame *f)
{
    struct gmr1_d113_frame old;
    int rv;
    if (!f) return -1;
    memset(f,0,sizeof(*f)); f->error="INVALID"; f->subtype="UNKNOWN";
    rv=gmr1_d113_decode(pbit,10,&old);
    f->sapi=old.sapi;f->sst=old.sst;f->cr=old.cr;f->si=old.si;
    f->lpd=old.lpd;f->lfi=old.lfi;f->ns=old.ns;f->nr=old.nr;
    f->pf=old.pf;f->fmt=old.fmt;f->subtype=old.subtype;f->error=old.error;
    f->info_len=old.info_len;
    memcpy(f->info,old.info,old.info_len);
    return rv;
}
static inline const char *gmr1_d122_pd_name(const uint8_t *l3,unsigned n)
{
    if (!n)return "NONE";
    switch (l3[0]&15u) {
    case 6:return "RR";case 5:return "MM";case 3:return "CC";
    case 9:return "SMS";default:return "OTHER";
    }
}
static inline const char *gmr1_d122_l3_name(const uint8_t *l3,unsigned n)
{
    unsigned mt;
    if (n<2)return "INCOMPLETE_HEADER";
    mt=l3[1]&0x3fu;
    switch (l3[0]&15u) {
    case 6:
        switch(mt) {
        case 0x35:return "CIPHERING_MODE_COMMAND";
        case 0x32:return "CIPHERING_MODE_COMPLETE";
        case 0x2e:return "ASSIGNMENT_COMMAND_1";
        case 0x29:return "ASSIGNMENT_COMPLETE";
        case 0x0d:return "CHANNEL_RELEASE";
        case 0x10:return "CHANNEL_MODE_MODIFY";
        case 0x12:return "RR_STATUS";
        default:return "RR_OTHER";
        }
    case 5:
        switch(mt) {
        case 0x08:return "LOCATION_UPDATING_REQUEST";
        case 0x02:return "LOCATION_UPDATING_ACCEPT";
        case 0x12:return "AUTHENTICATION_REQUEST";
        case 0x14:return "AUTHENTICATION_RESPONSE";
        case 0x18:return "IDENTITY_REQUEST";
        case 0x19:return "IDENTITY_RESPONSE";
        default:return "MM_OTHER";
        }
    case 9:return "SMS_LAYER3_UNPARSED";
    default:return "UNCLASSIFIED";
    }
}
static inline void gmr1_d122_hex(const uint8_t *b,unsigned n,char *out)
{
    static const char hex[]="0123456789abcdef";
    unsigned i;
    for(i=0;i<n;i++){out[2*i]=hex[b[i]>>4];out[2*i+1]=hex[b[i]&15u];}
    out[2*n]=0;
}
static inline int gmr1_d122_open(struct gmr1_d122_state *s,const char *path)
{
    if (!s || !path || !*path)return -1;
    memset(s,0,sizeof(*s));
    s->fp=fopen(path,"w");if(!s->fp)return -1;
    if(fputs("event,source,session,arfcn,tn,subch,fn,sapi,sst,format,subtype,ns,nr,info_len,hex,pd,l3_type,l3_name,cipher_mode,detail\n",s->fp)==EOF){
        fclose(s->fp);s->fp=NULL;return -1;
    }
    s->enabled=1;
    return 0;
}
static inline void gmr1_d122_event(struct gmr1_d122_state *s,
  const char *event,unsigned channel,int arfcn,int tn,int fn,
  const struct gmr1_d122_frame *f,const uint8_t *data,unsigned len,
  const char *detail)
{
    char hb[2*GMR1_D122_L3_MAX+1];
    const char *pd="NONE", *name="NONE", *cipher="UNKNOWN";
    unsigned mt=0;
    if (!s || !s->enabled || !s->fp)return;
    if (len>GMR1_D122_L3_MAX) {s->io_errors++;return;}
    gmr1_d122_hex(data,len,hb);
    if (!strcmp(event,"L3_COMPLETE") && len>=2) {
        pd=gmr1_d122_pd_name(data,len);
        name=gmr1_d122_l3_name(data,len);
        mt=data[1];
        if (!strcmp(name,"CIPHERING_MODE_COMMAND") && f && f->sapi==0u && len>=3u) {
            /* A received command is NOT proof of effective radio ciphering. */
            cipher="COMMAND_SEEN_AIR_UNVERIFIED";
        }
    }
    if(fprintf(s->fp,"%s,%s,%u,%d,%d,%d,%d,%u,%u,%s,%s,%u,%u,%u,%s,%s,",
       event,channel==GMR1_D122_FACCH_CHANNEL?"FACCH3":"SDCCH",
       s->session[channel],arfcn,tn,
       channel==GMR1_D122_FACCH_CHANNEL?-1:(int)channel,fn,
       f?f->sapi:0u,f?f->sst:0u,
       f?gmr1_d113_format_name(f->fmt):"NA",f?f->subtype:"NA",
       f?f->ns:0u,f?f->nr:0u,len,hb,pd)<0 ||
       (len>=2 && !strcmp(event,"L3_COMPLETE") ?
            fprintf(s->fp,"%02x",mt):fputs("NA",s->fp))<0 ||
       fprintf(s->fp,",%s,%s,%s\n",name,cipher,detail?detail:"")<0)
       s->io_errors++;
}
static inline void gmr1_d122_truncate_link(struct gmr1_d122_state *s,
  unsigned c,unsigned sapi,unsigned sst,int arfcn,int tn,int fn,
  const char *why)
{
    struct gmr1_d122_link *l=&s->link[c][sapi][sst];
    struct gmr1_d122_frame f={0};
    if (!l->active)return;
    f.sapi=sapi;f.sst=sst;f.fmt=GMR1_D113_I;f.subtype="I";
    gmr1_d122_event(s,"L3_TRUNCATED",c,arfcn,tn,fn,&f,l->partial,l->partial_len,why);
    s->l3_truncated++;l->active=0;l->partial_len=0;
}
static inline void gmr1_d122_reset_channel(struct gmr1_d122_state *s,
  unsigned from,unsigned to,int arfcn,int tn,int fn,const char *why)
{
    unsigned c,sp,st;
    if (!s || !s->enabled || from>to || to>=GMR1_D122_CHANNELS)return;
    for(c=from;c<=to;c++) {
        for(sp=0;sp<4;sp++)for(st=0;st<2;st++) {
            gmr1_d122_truncate_link(s,c,sp,st,arfcn,tn,fn,why);
            memset(&s->link[c][sp][st],0,sizeof(s->link[c][sp][st]));
        }
        s->session[c]++;
    }
}
static inline void gmr1_d122_l3_complete(struct gmr1_d122_state *s,
  unsigned c,int arfcn,int tn,int fn,const struct gmr1_d122_frame *f,
  const uint8_t *data,unsigned len,const char *how)
{
    if(!len)return;
    gmr1_d122_event(s,"L3_COMPLETE",c,arfcn,tn,fn,f,data,len,how);
    s->l3_complete++;
    gmr1_d123_on_l3(&s->sms,c,s->session[c],arfcn,tn,fn,
                     f->sapi,f->sst,data,len);
    if(f->sapi==0 && len>=3 && (data[0]&15u)==6u && (data[1]&0x3fu)==0x35u) {
        s->cipher_commands++;
        fprintf(stderr,"[D12.2] CIPHERING_MODE_COMMAND_SEEN fn=%d source=%s"
                " raw_setting_response=0x%02x air_cipher=UNKNOWN\n",
                fn,c==GMR1_D122_FACCH_CHANNEL?"FACCH3":"SDCCH",data[2]);
    }
}
static inline void gmr1_d122_ingest(struct gmr1_d122_state *s,
  unsigned c,int arfcn,int tn,int fn,const struct gmr1_d122_frame *f,int valid)
{
    struct gmr1_d122_link *l;
    int lost_active=0;
    if(!s || !s->enabled || !f || c>=GMR1_D122_CHANNELS)return;
    s->crc_ok_input++;
    if (!valid) {
        s->l2_invalid++;
        gmr1_d122_event(s,"L2_INVALID",c,arfcn,tn,fn,f,NULL,0,f->error);
        return;
    }
    l=&s->link[c][f->sapi][f->sst];
    gmr1_d122_event(s,"L2_FRAME",c,arfcn,tn,fn,f,f->info,f->info_len,"CRC_OK_L2_VALID");
    if(f->fmt!=GMR1_D113_I) {
        if(f->fmt==GMR1_D113_U && !strcmp(f->subtype,"UI"))
            gmr1_d122_l3_complete(s,c,arfcn,tn,fn,f,f->info,f->info_len,"UI");
        if(f->fmt==GMR1_D113_U &&
            (!strcmp(f->subtype,"SABM") || !strcmp(f->subtype,"DISC") ||
             !strcmp(f->subtype,"DM"))) {
            gmr1_d122_truncate_link(s,c,f->sapi,f->sst,arfcn,tn,fn,"LINK_CONTROL");
            memset(l,0,sizeof(*l));
        }
        return;
    }
    if(l->have_last_ns && f->ns==l->last_ns) {
        s->retransmissions++;
        gmr1_d122_event(s,
           l->last_info_len==f->info_len && !memcmp(l->last_info,f->info,f->info_len)?
           "RETRANSMISSION":"REPEAT_DIFFERENT",
           c,arfcn,tn,fn,f,f->info,f->info_len,"NO_L3_ADVANCE");
        return;
    }
    if(l->have_expected && f->ns!=l->expected_ns) {
        s->seq_gaps++;
        lost_active=(int)l->active;
        if (lost_active) l->orphan_wait=1;
        gmr1_d122_event(s,"SEQ_GAP",c,arfcn,tn,fn,f,NULL,0,"NS_DISCONTINUITY");
        gmr1_d122_truncate_link(s,c,f->sapi,f->sst,arfcn,tn,fn,"MISSING_SEGMENT");
    }
    l->have_expected=1;l->expected_ns=(f->ns+1u)&31u;
    l->have_last_ns=1;l->last_ns=f->ns;
    l->last_info_len=f->info_len;
    memcpy(l->last_info,f->info,f->info_len);
    if(f->si) {
        l->orphan_wait=0; /* new, independently bounded message */
        if(l->partial_len+f->info_len>GMR1_D122_L3_MAX) {
            gmr1_d122_truncate_link(s,c,f->sapi,f->sst,arfcn,tn,fn,"L3_MAX");
            return;
        }
        memcpy(l->partial+l->partial_len,f->info,f->info_len);
        l->partial_len+=f->info_len;l->active=1;l->last_fn=fn;
        l->last_arfcn=arfcn;l->last_tn=tn;
        gmr1_d122_event(s,"L3_SEGMENT",c,arfcn,tn,fn,f,f->info,f->info_len,"MORE");
    } else if(l->active) {
        if(l->partial_len+f->info_len>GMR1_D122_L3_MAX) {
            gmr1_d122_truncate_link(s,c,f->sapi,f->sst,arfcn,tn,fn,"L3_MAX");
            return;
        }
        memcpy(l->partial+l->partial_len,f->info,f->info_len);
        l->partial_len+=f->info_len;
        gmr1_d122_l3_complete(s,c,arfcn,tn,fn,f,l->partial,l->partial_len,"REASSEMBLED");
        l->active=0;l->partial_len=0;
    } else if(lost_active || l->orphan_wait) {
        l->orphan_wait=0;
        gmr1_d122_event(s,"L3_ORPHAN",c,arfcn,tn,fn,f,f->info,f->info_len,"AFTER_GAP");
    } else {
        gmr1_d122_l3_complete(s,c,arfcn,tn,fn,f,f->info,f->info_len,"SINGLE");
    }
}
static inline void gmr1_d122_ingest_sdcch(struct gmr1_d122_state *s,
 unsigned subch,int arfcn,int tn,int fn,const uint8_t l2[11])
{
    struct gmr1_d122_frame f;
    int rv;
    if(!s || !s->enabled || subch>=4)return;
    rv=gmr1_d122_decode_sdcch(l2,&f);
    gmr1_d122_ingest(s,subch,arfcn,tn,fn,&f,rv==0);
}
static inline void gmr1_d122_ingest_facch(struct gmr1_d122_state *s,
 int arfcn,int tn,int fn,const uint8_t l2[10])
{
    struct gmr1_d122_frame f;
    int rv;
    if(!s || !s->enabled)return;
    rv=gmr1_d122_decode_facch(l2,&f);
    gmr1_d122_ingest(s,GMR1_D122_FACCH_CHANNEL,arfcn,tn,fn,&f,rv==0);
}
/* Each FCCH candidate is decoded in a shallow copy of chan_desc.
 * The CSV FILE* is owned by the parent.  Hypotheses must NOT fclose it.
 * Keep the parent counters independent of the candidate-local L2/L3 state.
 */
static inline void gmr1_d122_hypothesis_begin(struct gmr1_d122_state *s)
{
    if (!s || !s->enabled) return;
    memset(s->link,0,sizeof(s->link));
    s->crc_ok_input=0;
    s->l2_invalid=0;
    s->l3_complete=0;
    s->l3_truncated=0;
    s->seq_gaps=0;
    s->retransmissions=0;
    s->cipher_commands=0;
    s->io_errors=0;
    s->hypothesis_finalized=0;
    s->hypothesis_merged=0;
    if(s->sms.enabled)gmr1_d123_hypothesis_begin(&s->sms);
    /* Session counters are inherited from the parent, so identifiers in
     * a shared CSV do not restart for each FCCH candidate. */
}
static inline void gmr1_d122_hypothesis_end(struct gmr1_d122_state *s)
{
    unsigned c,sp,st;
    if (!s || !s->enabled || s->hypothesis_finalized) return;
    for(c=0;c<GMR1_D122_CHANNELS;c++)
        for(sp=0;sp<4;sp++)
            for(st=0;st<2;st++) {
                struct gmr1_d122_link *l=&s->link[c][sp][st];
                if (l->active)
                    gmr1_d122_truncate_link(s,c,sp,st,l->last_arfcn,l->last_tn,l->last_fn,
                                              "SESSION_END_UNFINISHED");
                /* This state belongs to this hypothesis only. */
                memset(l,0,sizeof(*l));
            }
    if (fflush(s->fp)==EOF) s->io_errors++;
    if(s->sms.enabled)gmr1_d123_hypothesis_end(&s->sms);
    s->hypothesis_finalized=1;
    /* Do not fclose shared CSV; only gmr1_d122_close(parent) owns it. */
}
static inline void gmr1_d122_hypothesis_merge(struct gmr1_d122_state *parent,
                                               struct gmr1_d122_state *hyp)
{
    unsigned c;
    if (!parent || !hyp || !parent->enabled || !hyp->enabled ||
        parent==hyp || parent->fp!=hyp->fp || !hyp->hypothesis_finalized ||
        hyp->hypothesis_merged) return;
    parent->crc_ok_input+=hyp->crc_ok_input;
    parent->l2_invalid+=hyp->l2_invalid;
    parent->l3_complete+=hyp->l3_complete;
    parent->l3_truncated+=hyp->l3_truncated;
    parent->seq_gaps+=hyp->seq_gaps;
    parent->retransmissions+=hyp->retransmissions;
    parent->cipher_commands+=hyp->cipher_commands;
    parent->io_errors+=hyp->io_errors;
    for(c=0;c<GMR1_D122_CHANNELS;c++)
        if(parent->session[c]<hyp->session[c])
            parent->session[c]=hyp->session[c];
    if(parent->sms.enabled)gmr1_d123_hypothesis_merge(&parent->sms,&hyp->sms);
    hyp->hypothesis_merged=1;
}
static inline void gmr1_d122_close(struct gmr1_d122_state *s)
{
    unsigned c,sp,st;
    if(!s || !s->enabled)return;
    for(c=0;c<GMR1_D122_CHANNELS;c++)for(sp=0;sp<4;sp++)for(st=0;st<2;st++) {
        struct gmr1_d122_link *l=&s->link[c][sp][st];
        if(l->active)gmr1_d122_truncate_link(s,c,sp,st,l->last_arfcn,l->last_tn,l->last_fn,"SESSION_END_UNFINISHED");
    }
    if(fflush(s->fp)==EOF)s->io_errors++;
    if(fclose(s->fp)!=0)s->io_errors++;
    s->fp=NULL;s->enabled=0;
    if(s->sms.enabled)gmr1_d123_close(&s->sms);
    fprintf(stderr,"[D12.2] SUMMARY crc_ok_input=%lu l2_invalid=%lu l3_complete=%lu"
      " l3_truncated=%lu seq_gaps=%lu retransmissions=%lu cipher_commands=%lu"
      " io_errors=%lu air_cipher=UNKNOWN\n",s->crc_ok_input,s->l2_invalid,
      s->l3_complete,s->l3_truncated,s->seq_gaps,s->retransmissions,
      s->cipher_commands,s->io_errors);
}
#endif
