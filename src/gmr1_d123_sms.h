/* Thuraya/osmo-gmr D12.3: receive-only SMS CP/RP/TPDU evidence parser.
 * GSM 04.11/03.40 compatible framing as an explicitly checked profile;
 * GMR-1-specific variants are NOT silently treated as successfully decoded.
 * No decrypt, key recovery, or claim of recovered text without validated bytes.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef GMR1_D123_SMS_H
#define GMR1_D123_SMS_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GMR1_D123_MAX_L3 251u
#define GMR1_D123_MAX_TEXT 768u

struct gmr1_d123_message {
    unsigned detected, cp_valid, rp_valid, tpdu_valid, text_valid;
    unsigned cp_type, transaction_id, rp_type, rp_ref, tpdu_type;
    unsigned pid, dcs, udhi, concat_ref, concat_total, concat_seq;
    unsigned ud_len, udh_len;
    const char *alphabet, *error;
    char origin[64], scts[40], text[GMR1_D123_MAX_TEXT];
    uint8_t ud[140];
};
struct gmr1_d123_sms_state {
    FILE *fp;
    unsigned long detected, cp_valid, rp_valid, tpdu_valid, text_recovered, invalid, io_errors;
    unsigned hypothesis_finalized, hypothesis_merged;
    int enabled;
    void (*validated_tpdu_cb)(void *opaque, int arfcn, int tn, int fn);
    void *validated_tpdu_opaque;
};
static inline int gmr1_d123_utf8(char *dst,unsigned cap,unsigned *used,uint32_t cp)
{
    unsigned n=cp<0x80u?1u:cp<0x800u?2u:cp<0x10000u?3u:4u;
    unsigned i;
    if(cp>0x10ffffu || (cp>=0xd800u && cp<=0xdfffu) || *used+n>=cap)return -1;
    for(i=0;i<n;i++){
        unsigned idx=n-1u-i;
        dst[*used+idx]=(char)(i==n-1u ?
          (n==1u?cp:((0xf0u << (4u-n)) | (cp>>(6u*(n-1u))))) :
          (0x80u | ((cp>>(6u*i))&0x3fu)));
    }
    *used+=n;dst[*used]=0;return 0;
}
static inline int gmr1_d123_gsm7_code(unsigned v,int ext,uint32_t *cp)
{
    static const uint16_t special[32]={
      0x0040,0x00a3,0x0024,0x00a5,0x00e8,0x00e9,0x00f9,0x00ec,
      0x00f2,0x00c7,0x000a,0x00d8,0x00f8,0x000d,0x00c5,0x00e5,
      0x0394,0x005f,0x03a6,0x0393,0x039b,0x03a9,0x03a0,0x03a8,
      0x03a3,0x0398,0x039e,0,0x00c6,0x00e6,0x00df,0x00c9};
    if(ext){
        switch(v){case 10:*cp=12;return 0;case 20:*cp='^';return 0;
        case 40:*cp='{';return 0;case 41:*cp='}';return 0;
        case 47:*cp='\\';return 0;case 60:*cp='[';return 0;
        case 61:*cp='~';return 0;case 62:*cp=']';return 0;
        case 64:*cp='|';return 0;case 101:*cp=0x20ac;return 0;
        default:return -1;}
    }
    if(v<32u){if(v==27u)return -1;*cp=special[v];return 0;}
    switch(v){case 0x24:*cp=0x00a4;return 0;case 0x40:*cp=0x00a1;return 0;
    case 0x5b:*cp=0x00c4;return 0;case 0x5c:*cp=0x00d6;return 0;
    case 0x5d:*cp=0x00d1;return 0;case 0x5e:*cp=0x00dc;return 0;
    case 0x5f:*cp=0x00a7;return 0;case 0x60:*cp=0x00bf;return 0;
    case 0x7b:*cp=0x00e4;return 0;case 0x7c:*cp=0x00f6;return 0;
    case 0x7d:*cp=0x00f1;return 0;case 0x7e:*cp=0x00fc;return 0;
    case 0x7f:*cp=0x00e0;return 0;default:*cp=v;return 0;}
}
static inline unsigned gmr1_d123_get7(const uint8_t *b,unsigned bit)
{
    unsigned i,v=0;
    for(i=0;i<7;i++) if((b[(bit+i)>>3] >> ((bit+i)&7u))&1u) v|=1u<<i;
    return v;
}
static inline int gmr1_d123_decode_7(const uint8_t *b,unsigned size,
  unsigned start_bit,unsigned count,char *out,unsigned cap)
{
    unsigned i,used=0;int escape=0;uint32_t cp;
    if((size_t)start_bit+(size_t)count*7u>(size_t)size*8u)return -1;
    out[0]=0;
    for(i=0;i<count;i++){
        unsigned ch=gmr1_d123_get7(b,start_bit+7u*i);
        if(ch==27u && !escape){escape=1;continue;}
        if(gmr1_d123_gsm7_code(ch,escape,&cp) ||
           gmr1_d123_utf8(out,cap,&used,cp))return -1;
        escape=0;
    }
    return escape?-1:0;
}
static inline int gmr1_d123_decode_ucs2(const uint8_t *b,unsigned count,
 char *out,unsigned cap)
{
    unsigned i,used=0;out[0]=0;
    if(count&1u)return -1;
    for(i=0;i<count;i+=2){
        uint32_t cp=((uint32_t)b[i]<<8)|b[i+1];
        if(gmr1_d123_utf8(out,cap,&used,cp))return -1;
    }
    return 0;
}
static inline int gmr1_d123_bcd(unsigned x)
{
    return (x&15u)<=9u && ((x>>4)&15u)<=9u?
      (int)((x&15u)*10u+((x>>4)&15u)):-1;
}
static inline int gmr1_d123_address(const uint8_t *b,unsigned count,
 unsigned digit_count,char *out,unsigned cap)
{
    unsigned i,pos=0;
    if(count<1u || digit_count+2u>=cap)return -1;
    if(!(b[0]&0x80u))return -1;
    if((b[0]&0x70u)==0x50u){
        if(count-1u!=(digit_count*7u+7u)/8u)return -1;
        return gmr1_d123_decode_7(b+1u,count-1u,0u,digit_count,out,cap);
    }
    if((digit_count+1u)/2u!=count-1u)return -1;
    if((b[0]&0x70u)==0x10u)out[pos++]='+';
    for(i=0;i<digit_count;i++){
        unsigned digit=(b[1+i/2]>>(4u*(i&1u)))&15u;
        if(digit<10u)out[pos++]=(char)('0'+digit);
        else if(digit==10u)out[pos++]='*';
        else if(digit==11u)out[pos++]='#';
        else return -1;
    }
    if((digit_count&1u) && (b[count-1]>>4)!=15u)return -1;
    out[pos]=0;return 0;
}
static inline const char *gmr1_d123_cp_name(unsigned v)
{return v==1u?"CP_DATA":v==4u?"CP_ACK":v==16u?"CP_ERROR":"CP_UNKNOWN";}
static inline const char *gmr1_d123_rp_name(unsigned v)
{return v<2u?"RP_DATA":v<4u?"RP_ACK":v<6u?"RP_ERROR":v==6u?"RP_SMMA":"RP_UNKNOWN";}
static inline int gmr1_d123_decode_tpdu(const uint8_t *b,unsigned n,
 struct gmr1_d123_message *r)
{
    unsigned p=0,digits,octets,udl,alph,available,hs=0,ud_septets,bitstart;
    const uint8_t *ud;
    if(n<2u){r->error="TPDU_SHORT";return -1;}
    r->tpdu_type=b[p]&3u;r->udhi=(b[p]&0x40u)!=0;p++;
    if(r->tpdu_type!=0u){r->error="TPDU_NOT_DELIVER";return -1;}
    digits=b[p++];
    if(p>=n){r->error="TP_OA_MISSING_TOA";return -1;}
    octets=1u+(((b[p]&0x70u)==0x50u)?(digits*7u+7u)/8u:(digits+1u)/2u);
    if(digits>40u || octets>n-p || gmr1_d123_address(b+p,octets,digits,
        r->origin,sizeof(r->origin))){r->error="TP_OA_INVALID";return -1;}
    p+=octets;
    if(n-p<10u){r->error="TPDU_MISSING_PID_DCS_SCTS_UDL";return -1;}
    r->pid=b[p++];r->dcs=b[p++];
    for(octets=0;octets<6u;octets++){
        if(gmr1_d123_bcd(b[p+octets])<0){r->error="SCTS_BCD_INVALID";return -1;}
    }
    snprintf(r->scts,sizeof(r->scts),"%02d-%02d-%02d %02d:%02d:%02d TZraw=%02x",
      gmr1_d123_bcd(b[p]),gmr1_d123_bcd(b[p+1]),gmr1_d123_bcd(b[p+2]),
      gmr1_d123_bcd(b[p+3]),gmr1_d123_bcd(b[p+4]),gmr1_d123_bcd(b[p+5]),b[p+6]);
    p+=7u;udl=b[p++];ud=b+p;available=n-p;
    if((r->dcs&0xc0u)==0u){
        alph=(r->dcs>>2u)&3u;if(alph==3u){r->error="DCS_RESERVED";return -1;}
    }else if((r->dcs&0xf0u)==0xf0u){alph=(r->dcs&4u)?1u:0u;}
    else if((r->dcs&0xf0u)==0xc0u || (r->dcs&0xf0u)==0xd0u)alph=0u;
    else if((r->dcs&0xf0u)==0xe0u)alph=2u;
    else{r->error="DCS_UNSUPPORTED";return -1;}
    r->alphabet=alph==0u?"GSM7":alph==1u?"BINARY8":"UCS2";
    octets=alph==0u?(udl*7u+7u)/8u:udl;
    if(octets>140u || octets!=available || udl>(alph==0u?160u:140u)){
        r->error="UDL_LENGTH_MISMATCH";return -1;}
    r->ud_len=octets;memcpy(r->ud,ud,octets);
    if(r->udhi){
        unsigned i=1u,total;
        if(!octets || (unsigned)ud[0]+1u>octets){r->error="UDH_LENGTH";return -1;}
        hs=1u+ud[0];r->udh_len=hs;total=hs;
        while(i<total){
            unsigned ie,il;
            if(i+2u>total){r->error="UDH_IE_HEADER";return -1;}
            ie=ud[i++];il=ud[i++];
            if(i+il>total){r->error="UDH_IE_LENGTH";return -1;}
            if(ie==0u && il==3u){
                r->concat_ref=ud[i];r->concat_total=ud[i+1];r->concat_seq=ud[i+2];
            }else if(ie==8u && il==4u){
                r->concat_ref=((unsigned)ud[i]<<8)|ud[i+1];
                r->concat_total=ud[i+2];r->concat_seq=ud[i+3];
            }
            i+=il;
        }
        if(r->concat_total && (!r->concat_seq || r->concat_seq>r->concat_total)){
            r->error="CONCAT_SEQUENCE";return -1;}
    }
    if(alph==0u){
        hs=(hs*8u+6u)/7u;
        if(udl<hs){r->error="UDH_SEPTET_LENGTH";return -1;}
        ud_septets=udl-hs;bitstart=hs*7u;
        if(bitstart+ud_septets*7u>octets*8u ||
           gmr1_d123_decode_7(ud,octets,bitstart,ud_septets,r->text,
             sizeof(r->text))){r->error="GSM7_DECODE";return -1;}
        r->text_valid=1;
    }else if(alph==2u){
        if(gmr1_d123_decode_ucs2(ud+hs,octets-hs,r->text,sizeof(r->text))){
            r->error="UCS2_DECODE";return -1;}
        r->text_valid=1;
    }
    r->tpdu_valid=1;r->error="OK";return 0;
}
static inline int gmr1_d123_decode(const uint8_t *l3,unsigned n,
 struct gmr1_d123_message *r)
{
    unsigned p=2u,cl,rp_len,oa,da,tl;
    const uint8_t *rp;
    if(!r)return -1;
    memset(r,0,sizeof(*r));r->alphabet="NONE";r->error="NOT_SMS";
    if(!l3 || !n || (l3[0]&15u)!=9u)return 0;
    r->detected=1;r->error="CP_SHORT";
    if(n<2u)return -1;
    r->transaction_id=(l3[0]>>4u)&15u;r->cp_type=l3[1];
    if(r->cp_type==4u){
        if(n!=2u){r->error="CP_ACK_LENGTH";return -1;}
        r->cp_valid=1;r->error="OK";return 1;
    }
    if(r->cp_type==16u){
        if(n!=3u){r->error="CP_ERROR_LENGTH";return -1;}
        r->cp_valid=1;r->error="CP_ERROR_CAUSE";return 1;
    }
    if(r->cp_type!=1u){r->error="CP_UNKNOWN_TYPE";return -1;}
    if(n<3u){r->error="CP_DATA_MISSING_LV";return -1;}
    cl=l3[p++];
    if(cl<2u || cl!=n-p){r->error="CP_LV_LENGTH";return -1;}
    rp=l3+p;rp_len=cl;r->cp_valid=1;
    r->rp_type=rp[0]&7u;r->rp_ref=rp[1];
    if((rp[0]&0xf8u)!=0u || r->rp_type==7u){r->error="RP_TYPE_INVALID";return -1;}
    if(r->rp_type==2u || r->rp_type==3u){
        /* RP ACK may contain an optional RP-User Data TLV. */
        if(rp_len!=2u && !(rp_len>=4u && rp[2]==0x41u && rp[3]==rp_len-4u)){
            r->error="RP_ACK_LENGTH";return -1;}
        r->rp_valid=1;r->error="OK";return 1;
    }
    if(r->rp_type==4u || r->rp_type==5u){
        if(rp_len<4u || rp[2]==0u || rp[2]+3u>rp_len){r->error="RP_ERROR_CAUSE";return -1;}
        r->rp_valid=1;r->error="OK";return 1;
    }
    if(r->rp_type==6u){
        if(rp_len!=2u){r->error="RP_SMMA_LENGTH";return -1;}
        r->rp_valid=1;r->error="OK";return 1;
    }
    p=2u;
    if(p>=rp_len){r->error="RP_ORIGIN_LV";return -1;}
    oa=rp[p++];if(oa>rp_len-p){r->error="RP_ORIGIN_LENGTH";return -1;}p+=oa;
    if(p>=rp_len){r->error="RP_DEST_LV";return -1;}
    da=rp[p++];if(da>rp_len-p){r->error="RP_DEST_LENGTH";return -1;}p+=da;
    if(p>=rp_len){r->error="RP_USER_LV";return -1;}
    tl=rp[p++];if(!tl || tl!=rp_len-p){r->error="RP_USER_LENGTH";return -1;}
    /* For downlink, only a network->MS RP-DATA is labelled MT SMS. */
    r->rp_valid=1;
    if(r->rp_type!=1u){r->error="RP_DATA_MO_TPDU_UNSUPPORTED";return 1;}
    (void)gmr1_d123_decode_tpdu(rp+p,tl,r);
    return 1;
}
static inline int gmr1_d123_open(struct gmr1_d123_sms_state *s,const char *path)
{
    if(!s || !path || !*path)return -1;
    memset(s,0,sizeof(*s));s->fp=fopen(path,"w");
    if(!s->fp)return -1;
    if(fputs("event,source,session,arfcn,tn,subch,fn,sapi,sst,cp_type,ti,rp_type,rp_ref,tpdu_type,origin,pid,dcs,scts,udhi,alphabet,udh_len,concat_ref,concat_total,concat_seq,cp_valid,rp_valid,tpdu_valid,text_recovered,text_utf8_hex,ud_hex,error,cipher\n",s->fp)==EOF){
       fclose(s->fp);s->fp=NULL;return -1;
    }
    s->enabled=1;return 0;
}
static inline void gmr1_d123_hex(const uint8_t *b,unsigned n,char *out)
{
    static const char h[]="0123456789abcdef";unsigned i;
    for(i=0;i<n;i++){out[2*i]=h[b[i]>>4u];out[2*i+1]=h[b[i]&15u];}
    out[2*n]=0;
}
static inline void gmr1_d123_on_l3(struct gmr1_d123_sms_state *s,
 unsigned channel,unsigned session,int arfcn,int tn,int fn,
 unsigned sapi,unsigned sst,const uint8_t *l3,unsigned n)
{
    struct gmr1_d123_message r;
    char body[281],texthex[2*GMR1_D123_MAX_TEXT+1];
    int rc;
    if(!s || !s->enabled || !s->fp || sapi!=3u || !l3 || n<1u ||
       (l3[0]&15u)!=9u)return;
    rc=gmr1_d123_decode(l3,n,&r);
    if(rc==0)return;
    s->detected++;
    if(r.cp_valid)s->cp_valid++;
    if(r.rp_valid)s->rp_valid++;
    if(r.tpdu_valid)s->tpdu_valid++;
    if(r.text_valid)s->text_recovered++;
    if(r.tpdu_valid && s->validated_tpdu_cb)
        s->validated_tpdu_cb(s->validated_tpdu_opaque,arfcn,tn,fn);
    if(rc<0 || (r.cp_type==1u && r.rp_type==1u && !r.tpdu_valid))s->invalid++;
    gmr1_d123_hex(r.ud,r.ud_len,body);
    gmr1_d123_hex((const uint8_t*)r.text,(unsigned)strlen(r.text),texthex);
    /* CSV contains UTF-8 text encoded as hex, so embedded commas, CR and LF
     * cannot corrupt event boundaries. The clear text is held in memory only. */
    if(fprintf(s->fp,"%s,%s,%u,%d,%d,%d,%d,%u,%u,%s,%u,%s,%u,%s,%s,%u,%u,%s,%u,%s,%u,%u,%u,%u,%u,%u,%u,%u,%s,%s,%s,UNKNOWN\n",
      r.tpdu_valid?"TPDU_VALID":rc<0?"SMS_INVALID":"SMS_CONTROL",
      channel==4u?"FACCH3":"SDCCH",session,arfcn,tn,
      channel==4u?-1:(int)channel,fn,sapi,sst,gmr1_d123_cp_name(r.cp_type),
      r.transaction_id,gmr1_d123_rp_name(r.rp_type),r.rp_ref,
      r.tpdu_valid?"SMS_DELIVER":"NA",r.origin,r.pid,r.dcs,r.scts,r.udhi,
      r.alphabet,r.udh_len,r.concat_ref,r.concat_total,r.concat_seq,
      r.cp_valid,r.rp_valid,r.tpdu_valid,r.text_valid,texthex,body,r.error)<0)
      s->io_errors++;
    /* No SMS output for non-SAPI3 or non-SMS PD. */
}
static inline void gmr1_d123_hypothesis_begin(struct gmr1_d123_sms_state *s)
{
    if(!s || !s->enabled)return;
    s->detected=0;s->cp_valid=0;s->rp_valid=0;s->tpdu_valid=0;
    s->text_recovered=0;s->invalid=0;s->io_errors=0;
    s->hypothesis_finalized=0;s->hypothesis_merged=0;
}
static inline void gmr1_d123_hypothesis_end(struct gmr1_d123_sms_state *s)
{
    if(!s || !s->enabled || s->hypothesis_finalized)return;
    if(fflush(s->fp)==EOF)s->io_errors++;
    s->hypothesis_finalized=1;
}
static inline void gmr1_d123_hypothesis_merge(struct gmr1_d123_sms_state *p,
 struct gmr1_d123_sms_state *h)
{
    if(!p || !h || p==h || !p->enabled || !h->enabled || p->fp!=h->fp ||
       !h->hypothesis_finalized || h->hypothesis_merged)return;
    p->detected+=h->detected;p->cp_valid+=h->cp_valid;
    p->rp_valid+=h->rp_valid;p->tpdu_valid+=h->tpdu_valid;
    p->text_recovered+=h->text_recovered;p->invalid+=h->invalid;
    p->io_errors+=h->io_errors;h->hypothesis_merged=1;
}
static inline void gmr1_d123_close(struct gmr1_d123_sms_state *s)
{
    if(!s || !s->enabled)return;
    if(fflush(s->fp)==EOF)s->io_errors++;
    if(fclose(s->fp)!=0)s->io_errors++;
    s->fp=NULL;s->enabled=0;
    fprintf(stderr,"[D12.3] SUMMARY detected=%lu cp_valid=%lu rp_valid=%lu"
      " tpdu_valid=%lu text_recovered=%lu invalid=%lu io_errors=%lu"
      " air_cipher=UNKNOWN\n",s->detected,s->cp_valid,s->rp_valid,
      s->tpdu_valid,s->text_recovered,s->invalid,s->io_errors);
}
#endif
