/* GMR-1 04.006 §§6,8.8.3,10: SACCH9 LAPSat I/UI, in-session L3 reassembly.
 * Input is only CRC-OK, cipher-confirmed 76 bits from D13.1. We do not
 * interpret raw 76 bits as an octet-aligned LAPDm frame. */
#include "d132_lapsat.h"
#include <string.h>
#include <inttypes.h>
static unsigned field(const uint8_t *b,unsigned start,unsigned n){
 unsigned v=0,i; for(i=0;i<n;i++)v=(v<<1)|(b[start+i]&1u);return v;
}
int d132_parse(const uint8_t bits[76],struct d132_frame *out){
 unsigned a,c,j,off,n;
 if(!bits||!out)return -1;
 memset(out,0,sizeof(*out));
 a=field(bits,0,8); c=field(bits,8,12);
 out->sst=a&1u; out->sapi=(a>>2)&3u;
 out->si=(a>>4)&1u; out->lpd=(a>>5)&3u;
 out->lfi=(a>>7)&1u; out->command=(a>>1)&1u;
 if(out->sst!=1||out->lpd!=0||out->sapi==1)return -1;
 if((c&1u)==0){
  out->kind=D132_I;out->ns=(c>>1)&31u;out->nr=(c>>7)&31u;
 } else if((c&3u)==1u){
  out->kind=D132_S;
  if(out->si) return -1;
  return 0;
 } else if((c&3u)==3u){
  out->kind=D132_U;
  if(out->si)return -1;
  /* UI = U-code all zeros except two low type bits; P/F bit ignored */
  if((c & ~(1u<<6))!=3u)return 0;
 }else return -1;
 off=20;
 if(out->lfi){
  n=field(bits,off,8);off+=8;
  if(n>6u)return -1;
 } else n=7;
 if(out->kind==D132_I && out->si && (out->lfi||n!=7u))return -1;
 if(n>7 || off+8u*n>76)return -1;
 out->len=n;
 for(j=0;j<n;j++)out->data[j]=(uint8_t)field(bits,off+8u*j,8);
 if(out->kind==D132_U && out->len==0)return -1;
 return 0;
}
static void init_result(struct d132_result *r,uint8_t sapi,uint32_t fn){
 memset(r,0,sizeof(*r));r->sapi=sapi;r->first_fn=fn;r->end_fn=fn;
}
void d132_begin(struct d132_reassembler *s,uint64_t sid,uint16_t arfcn,uint8_t tn){
 if(!s) return;
 memset(s,0,sizeof(*s));
 s->session_id=sid;s->arfcn=arfcn;s->tn=tn;s->ready=1;
}
int d132_feed(struct d132_reassembler *s,const uint8_t bits[76],uint32_t fn,struct d132_result *r){
 struct d132_frame f;struct d132_link *l;
 int parse_rv;
 if(!s||!r||!s->ready||!bits)return -1;
 init_result(r,255,fn);
 parse_rv=d132_parse(bits,&f);
 if(parse_rv){r->event=D132_HEADER_INVALID; r->status="BAD_HEADER";return 0;}
 r->sapi=f.sapi;r->ns=f.ns;r->nr=f.nr;
 l=&s->links[f.sapi];
 if(f.kind==D132_S){r->event=D132_CONTROL_ONLY;r->status="S";return 0;}
 if(f.kind==D132_U){
  /* Only unsegmented UI can carry L3. Other U frames are diagnostics. */
  if((field(bits,8,12)& ~(1u<<6))!=3u){
   r->event=D132_UNSUPPORTED_U;r->status="U_NO_L3";return 0;
  }
  if(l->pending_len){l->pending_len=0;r->event=D132_RESTART_UNFINISHED;r->status="UI_ABORTED_PENDING";return 0;}
  r->event=D132_L3_COMPLETE;r->l3_len=f.len;
  memcpy(r->l3,f.data,f.len);r->status="UI_COMPLETE";return 1;
 }
 /* After any missing I frame, discard the entire ambiguous segmented
  * sequence through its terminating SI=0 frame. A new L3 must start only
  * after the next I-frame boundary, never in the middle of a message. */
 if (l->desync) {
   r->event=D132_ORPHAN_LAST;
   r->status=f.si?"DESYNC_DISCARD_SEGMENT":"DESYNC_DISCARD_TERMINATOR";
   if (!f.si) {
     l->desync=0;l->have_last=1;l->last_ns=f.ns;
     l->next_ns=(uint8_t)((f.ns+1u)&31u);
   }
   return 0;
 }
 /* Duplicate/conflicting retransmissions cannot append the same fragment. */
 if(l->have_last&&f.ns==l->last_ns){
  int same=(l->last_len==f.len && l->last_si==f.si &&
            memcmp(l->last_data,f.data,f.len)==0);
  if(!same)l->pending_len=0;
  r->event=same?D132_DUPLICATE:D132_CONFLICT;
  r->status=same?"RETRANSMISSION":"CONFLICT";return 0;
 }
 if(l->have_last&&f.ns!=l->next_ns){
  l->pending_len=0;l->have_last=0;l->desync=1;
  /* No silent L3 joining across missing I frames. A new fragmented
     message can only restart when a new seq boundary is established. */
  r->event=D132_SEQ_GAP;r->status="GAP_DISCARDED";return 0;
 }
 l->last_ns=f.ns;l->next_ns=(uint8_t)((f.ns+1u)&31u);
 l->last_len=f.len;l->last_si=f.si;l->have_last=1;
 memcpy(l->last_data,f.data,f.len);
 if(f.si){
  if(l->pending_len==0)l->first_fn=fn;
  if(l->pending_len+f.len>D132_MAX_L3){
   l->pending_len=0;r->event=D132_OVERFLOW;r->status="L3_OVERFLOW";return 0;
  }
  memcpy(l->pending+l->pending_len,f.data,f.len);l->pending_len+=f.len;
  r->event=D132_FRAGMENT;r->first_fn=l->first_fn;r->status="I_SEGMENT";return 0;
 }
 if(l->pending_len+f.len>D132_MAX_L3){
  l->pending_len=0;r->event=D132_OVERFLOW;r->status="L3_OVERFLOW";return 0;
 }
 r->first_fn=l->pending_len?l->first_fn:fn;
 r->l3_len=l->pending_len+f.len;
 memcpy(r->l3,l->pending,l->pending_len);
 memcpy(r->l3+l->pending_len,f.data,f.len);
 l->pending_len=0;r->event=D132_L3_COMPLETE;r->status="I_COMPLETE";
 return 1;
}
int d132_finish(struct d132_reassembler *s,uint8_t sapi,struct d132_result *r){
 struct d132_link *l;
 if(!s||!r||!s->ready||sapi>3)return -1;
 l=&s->links[sapi];init_result(r,sapi,0);
 if(!l->pending_len)return 0;
 r->event=D132_SESSION_END_UNFINISHED;r->first_fn=l->first_fn;
 r->l3_len=0;r->status="SESSION_END_UNFINISHED";
 l->pending_len=0;return 1;
}
const char *d132_event_name(enum d132_event event){
 switch(event){
 case D132_HEADER_INVALID:return "L2_INVALID";
 case D132_CONTROL_ONLY:return "L2_CONTROL";
 case D132_FRAGMENT:return "L3_SEGMENT";
 case D132_L3_COMPLETE:return "L3_COMPLETE";
 case D132_DUPLICATE:return "L2_DUPLICATE";
 case D132_SEQ_GAP:return "SEQ_GAP";
 case D132_CONFLICT:return "L2_CONFLICT";
 case D132_ORPHAN_LAST:return "L3_ORPHAN_LAST";
 case D132_OVERFLOW:return "L3_OVERFLOW";
 case D132_SESSION_END_UNFINISHED:return "L3_TRUNCATED";
 case D132_RESTART_UNFINISHED:return "L3_RESTART_UNFINISHED";
 case D132_UNSUPPORTED_U:return "L2_U_CONTROL";
 default:return "INVALID";
 }
}
void d132_write_csv(FILE *f,const struct d132_reassembler *s,const struct d132_result *r){
 size_t i;
 if(!f||!s||!r)return;
 fprintf(f,"%" PRIu64 ",%u,%u,%" PRIu32 ",%" PRIu32 ",%u,%s,%u,%u,%zu,",
 s->session_id,(unsigned)s->arfcn,(unsigned)s->tn,r->first_fn,r->end_fn,
 (unsigned)r->sapi,d132_event_name(r->event),(unsigned)r->ns,(unsigned)r->nr,r->l3_len);
 for(i=0;i<r->l3_len;i++)fprintf(f,"%02x",r->l3[i]);
 fprintf(f,",%s\n",r->status?r->status:"");fflush(f);
}
