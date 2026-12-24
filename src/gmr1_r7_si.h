/* R7 M06 — CRC-gated GMR-1 System Information, independent per FCCH.
 * ETSI TS 101 376-4-8 V1.3.1, 4.2.2.1.4 and 11.5.2.66-90.
 * This parser consumes DECODED 24-byte CRC-OK BCCH L2 only. It never
 * changes synchronization, FCCH selection, D4, assignment or follow.
 * No unverified neighbour/BCCH-full-list entries may be promoted to facts.
 * Copyright (C) 2026; AGPL-3.0-or-later as the receiver.
 */
#ifndef GMR1_R7_SI_H
#define GMR1_R7_SI_H
#include <stdint.h>
#include <string.h>
#include <stdio.h>

struct gmr1_r7_neighbor {
    unsigned arfcn, stn, relative_fn;
    unsigned state; /* 0 unknown, 1 valid, 2 explicit missing, 3 invalid */
};
/* R7 FIX1: bounded copies of the ORIGINAL CRC-OK BCCH L2 for SI audit. */
#define GMR1_R7_F1_EVIDENCE_MAX 96
struct gmr1_r7_f1_evidence {
    uint8_t l2[24];
    int rx_fn; /* decoded receiver FN in this hypothesis; NOT cross-hypothesis time */
    signed char parse_result; /* 1 accepted, -1 structurally rejected */
    unsigned char si1, cls, seg;
};
/* R7 FIX2: bounded, version-keyed SI evidence snapshots.
 * FIRST + LATEST observations for each segment/version key, not a complete
 * message history. Evictions and intra-version payload changes are reported.
 * Version 4 in 4B/4D/4E/4F is INFERRED from the most recent 2A(bis), not
 * carried in the individual Class 4 segment: do not overstate coherence.
 */
#define GMR1_R7_F2_KEY_MAX 64
struct gmr1_r7_f2_key {
    uint8_t first_l2[24], last_l2[24];
    int first_fn, last_fn;
    int v2, v3, v4;
    unsigned first_order, last_order, observations, payload_changes;
    unsigned char si1, cls, seg, last_parse;
    unsigned char in_use;
};
struct gmr1_r7_si {
    unsigned bcch_arfcn;
    int hypothesis;
    unsigned seen_crc, recognized, bad_fields, changes, conflicts;
    int v2, v3, v4; /* -1 means unavailable */
    int variant; /* 0 unknown, 1 SI1 bis, 2 SI2 classic */
    unsigned have_2a, have_2b, have_3a, have_3j;
    struct gmr1_r7_neighbor neighbors[6];
    unsigned lac, mcc, mnc, sat_id, system_id;
    int beam_lat_deci; /* 2's complement 11-bit */
    unsigned beam_lon_west_deci;
    int neighbour_lat_offset_deci[6], neighbour_lon_offset_deci[6];
    unsigned have_full[4], full_count, full_valid;
    uint8_t full_parts[4][60];
    unsigned full_arfcns[32], full_decoded;
    unsigned full_conflict;
    /* Evidence only: NEVER used for selection, signal processing or Follow. */
    struct gmr1_r7_f1_evidence f1_evidence[GMR1_R7_F1_EVIDENCE_MAX];
    unsigned f1_count, f1_duplicate, f1_overflow;
    struct gmr1_r7_f2_key f2_keys[GMR1_R7_F2_KEY_MAX];
    unsigned f2_count, f2_evicted, f2_observed, f2_sequence, f2_changed;
};

/* MSB-first CSN.1; all field positions are bounded by the 192-bit block. */
static unsigned gmr1_r7_bits(const uint8_t *b, unsigned p, unsigned n)
{
    unsigned v=0,i;
    for (i=0;i<n;i++) v=(v<<1) | ((b[(p+i)/8]>>(7-((p+i)&7)))&1u);
    return v;
}
static int gmr1_r7_signed(unsigned value, unsigned bits)
{
    return (value & (1u<<(bits-1))) ? (int)value-(int)(1u<<bits) : (int)value;
}
static void gmr1_r7_init(struct gmr1_r7_si *s, unsigned arfcn, int hyp)
{
    memset(s,0,sizeof(*s)); s->bcch_arfcn=arfcn; s->hypothesis=hyp;
    s->v2=s->v3=s->v4=-1;
}
static void gmr1_r7_clear_2(struct gmr1_r7_si *s)
{
    memset(s->neighbors,0,sizeof(s->neighbors));
    s->have_2a=s->have_2b=0;
}
static void gmr1_r7_clear_3(struct gmr1_r7_si *s)
{
    s->have_3a=s->have_3j=0;
    s->lac=s->mcc=s->mnc=s->sat_id=s->system_id=0;
    memset(s->neighbour_lat_offset_deci,0,sizeof(s->neighbour_lat_offset_deci));
    memset(s->neighbour_lon_offset_deci,0,sizeof(s->neighbour_lon_offset_deci));
}
static void gmr1_r7_clear_4(struct gmr1_r7_si *s)
{
    memset(s->have_full,0,sizeof(s->have_full));
    memset(s->full_parts,0,sizeof(s->full_parts));
    s->full_count=s->full_decoded=s->full_valid=s->full_conflict=0;
}
static unsigned gmr1_r7_neighbor_equal(const struct gmr1_r7_neighbor *a,
                                         const struct gmr1_r7_neighbor *b)
{
    return a->arfcn==b->arfcn && a->stn==b->stn &&
           a->relative_fn==b->relative_fn && a->state==b->state;
}
static struct gmr1_r7_neighbor gmr1_r7_decode_neighbor(const uint8_t *l2, unsigned p)
{
    struct gmr1_r7_neighbor n;
    n.arfcn=gmr1_r7_bits(l2,p,11);
    n.stn=gmr1_r7_bits(l2,p+11,5);
    n.relative_fn=gmr1_r7_bits(l2,p+16,3);
    n.state=(n.arfcn==2047 && n.stn==31 && n.relative_fn==7)?2:
            ((n.arfcn>1087 || n.stn>=24)?3:1);
    return n;
}
static unsigned gmr1_r7_set_neighbors(struct gmr1_r7_si *s,
                                      const uint8_t *l2, unsigned begin,
                                      unsigned first, unsigned count)
{
    unsigned i,changed=0;
    for (i=0;i<count;i++) {
        struct gmr1_r7_neighbor n=gmr1_r7_decode_neighbor(l2,begin+19*i);
        if (!gmr1_r7_neighbor_equal(&n,&s->neighbors[first+i])) {
            s->neighbors[first+i]=n;changed++;
        }
        if(n.state==3)s->bad_fields++;
    }
    return changed;
}
/* Differential list as specified in 4.2.2.1.4.1, Table 4.3.
 * 00:1..16, 01:17..48, 10:49..112, 110:113..240, 111:241..1087.
 * Reject incomplete prefixes and non-monotonic/out-of-range values.
 */
static int gmr1_r7_decode_full(struct gmr1_r7_si *s)
{
    uint8_t bits[240];unsigned i,j,total=0,bit=0,arfcn=0,n=0;
    s->full_valid=0;s->full_decoded=0;
    if(!s->have_full[0] || !s->full_count || s->full_conflict)return 0;
    for(i=0;i<4 && s->have_full[i];i++) {
        for(j=0;j<60;j++)bits[total+j]=s->full_parts[i][j];
        total+=60;
    }
    while(n<s->full_count) {
        unsigned base,extra,k,value=0;
        if(bit+2>total) return 0;
        if(bits[bit]==0) {
            base=bits[bit+1]?17:1;
            extra=bits[bit+1]?5:4;bit+=2;
        } else if(bits[bit+1]==0) {base=49;extra=6;bit+=2;}
        else {
            if(bit+3>total)return 0;
            base=bits[bit+2]?241:113;
            extra=bits[bit+2]?10:7;bit+=3;
        }
        if(bit+extra>total)return 0;
        for(k=0;k<extra;k++)value=(value<<1)|bits[bit+k];
        bit+=extra;
        if ((base==241 && value>846) || (base==113 && value>127))
            return -1;
        if(base+value>1087-arfcn)return -1;
        arfcn+=base+value;
        s->full_arfcns[n++]=arfcn;
    }
    s->full_decoded=n;s->full_valid=1;
    return 1;
}
static void gmr1_r7_store_full(struct gmr1_r7_si *s,
                                const uint8_t *l2,unsigned part,unsigned start)
{
    uint8_t tmp[60];unsigned i;
    for(i=0;i<60;i++)tmp[i]=(uint8_t)gmr1_r7_bits(l2,start+i,1);
    if(s->have_full[part] && memcmp(s->full_parts[part],tmp,60)!=0) {
        s->conflicts++;s->full_conflict=1; s->full_valid=0;
        return; /* Do not merge different contents under the same version. */
    }
    if(!s->have_full[part]) {
        memcpy(s->full_parts[part],tmp,60);
        s->have_full[part]=1;
        s->changes++;
    }
}
/* Called only after gmr1_bcch_decode CRC=0. Returns 1 if a known
 * segment was structurally handled, 0 if unsupported, negative if invalid.
 * SI1 2Abis/2Bbis and SI2 2A/2B are different layouts: never mix them.
 */
static int gmr1_r7_ingest(struct gmr1_r7_si *s,const uint8_t l2[24])
{
    int si1,variant,cls,seg,version2,version3,base;
    unsigned i,changed=0;
    if(!s||!l2)return -1;
    s->seen_crc++;
    if(gmr1_r7_bits(l2,0,4)!=0)return 0; /* Unknown protocol version. */
    si1=(int)gmr1_r7_bits(l2,4,1);
    base=si1?72:8;
    /* Class is a PREFIX, not a fixed 2-bit field: 0 / 10 / 110. */
    if(gmr1_r7_bits(l2,base,1)==0) cls=0;
    else if(gmr1_r7_bits(l2,base,2)==2) cls=2;
    else if(gmr1_r7_bits(l2,base,3)==6) cls=3;
    else cls=-1;
    if(cls==2){
        seg=(int)gmr1_r7_bits(l2,base+2,4);
        if(seg>1)return 0;
        variant=si1?1:2;
        if(si1){
            version2=(int)gmr1_r7_bits(l2,8,3);
            version3=(int)gmr1_r7_bits(l2,11,4);
            if(s->v3>=0 && s->v3!=version3){gmr1_r7_clear_3(s);s->changes++;}
            s->v3=version3;
            if(s->v2>=0 && s->v2!=version2){gmr1_r7_clear_2(s);s->changes++;}
            s->v2=version2;
        }
        if(s->variant && s->variant!=variant){gmr1_r7_clear_2(s);s->changes++;}
        s->variant=variant;
        if(seg==0){
            /* 2Abis contains 1 neighbour; original 2A contains 3. */
            unsigned ver4=gmr1_r7_bits(l2,base+6,3);
            unsigned count=si1?1:3;
            if(s->v4>=0 && s->v4!=(int)ver4){gmr1_r7_clear_4(s);s->changes++;}
            s->v4=(int)ver4;
            changed=gmr1_r7_set_neighbors(s,l2,base+63,0,count);
            s->have_2a=1;
        }else{
            unsigned count=si1?5:3;
            unsigned first=si1?1:3;
            changed=gmr1_r7_set_neighbors(s,l2,base+6,first,count);
            s->have_2b=1;
        }
        s->changes+=changed;s->recognized++;return 1;
    }
    if(!si1 && cls!=0)return 0;
    if(si1 && cls==0) {
        seg=(int)gmr1_r7_bits(l2,base+1,4);
        version3=(int)gmr1_r7_bits(l2,11,4);
        version2=(int)gmr1_r7_bits(l2,8,3);
        if(s->v2>=0 && s->v2!=version2){gmr1_r7_clear_2(s);s->changes++;}
        if(s->v3>=0 && s->v3!=version3){gmr1_r7_clear_3(s);s->changes++;}
        s->v2=version2;s->v3=version3;
    }else if(!si1 && cls==0) seg=(int)gmr1_r7_bits(l2,base+1,4);
    else seg=-1;
    if(cls==0 && seg==0 && si1) {
        unsigned lai=base+5;
        unsigned c[5],sys;
        for(i=0;i<5;i++)c[i]=gmr1_r7_bits(l2,lai+8*i,8);
        sys=lai+40;
        /* Reject invalid CRC-OK field values without overwriting a
         * previously accepted centre position from this SI version. */
        {
            int lat=gmr1_r7_signed(gmr1_r7_bits(l2,sys+42,11),11);
            unsigned lon=gmr1_r7_bits(l2,sys+53,12);
            if(lat < -900 || lat > 900 || lon > 3600){
                s->bad_fields++;return -1;
            }
            s->mcc=(c[0]&15)*100+((c[0]>>4)&15)*10+(c[1]&15);
            s->mnc=(c[2]&15)*10+((c[2]>>4)&15);
            s->lac=(c[3]<<8)|c[4];
            s->sat_id=gmr1_r7_bits(l2,sys,2);
            s->system_id=gmr1_r7_bits(l2,sys+2,4);
            s->beam_lat_deci=lat;
            s->beam_lon_west_deci=lon;
            s->have_3a=1;s->recognized++;return 1;
        }
    }
    if(cls==0 && seg==10){
        unsigned pos=base+5;
        for(i=0;i<6;i++) {
            s->neighbour_lat_offset_deci[i]=gmr1_r7_signed(
                gmr1_r7_bits(l2,pos+18*i,9),9);
            s->neighbour_lon_offset_deci[i]=gmr1_r7_signed(
                gmr1_r7_bits(l2,pos+18*i+9,9),9);
        }
        s->have_3j=1;s->recognized++;return 1;
    }
    if(si1 && cls==3){
        unsigned subtype=gmr1_r7_bits(l2,base+3,4);
        int part=-1;
        if(subtype==1)part=0;
        if(subtype==3)part=1;
        if(subtype==4)part=2;
        if(subtype==5)part=3;
        if(part<0 || s->v4<0)return 0; /* No version evidence: unsafe to join */
        if(part==0){
            unsigned count=gmr1_r7_bits(l2,base+7,6);
            if(count<1 || count>32){s->bad_fields++;return -1;}
            if(s->have_full[0] && s->full_count!=count){
                s->full_conflict=1;s->conflicts++;return -1;
            }
            s->full_count=count;
        }
        gmr1_r7_store_full(s,l2,(unsigned)part,base+(part==0?13:7));
        if(gmr1_r7_decode_full(s)<0){s->full_conflict=1;s->bad_fields++;}
        s->recognized++;return 1;
    }
    return 0;
}
/* Preserve the FIRST actual CRC-OK L2 bytes of every distinct decoded SI
 * payload.  These are the full 24 decoder bytes, not synthetic re-encodings.
 * A fixed cap prevents log/memory amplification; overflow is explicitly reported.
 * Ignore unrelated or unsupported SI (parse_rc==0), but retain rejected SI.
 */
static inline void gmr1_r7_f1_capture(struct gmr1_r7_si *s,
                                const uint8_t l2[24], int rx_fn, int parse_rc)
{
    unsigned i,base,cls=255,seg=255;
    struct gmr1_r7_f1_evidence *e;
    if (!s || !l2 || parse_rc==0) return;
    for (i=0;i<s->f1_count;i++) {
        if (!memcmp(s->f1_evidence[i].l2,l2,24)) {
            s->f1_duplicate++;
            return;
        }
    }
    if (s->f1_count==GMR1_R7_F1_EVIDENCE_MAX) {
        s->f1_overflow++;
        return;
    }
    e=&s->f1_evidence[s->f1_count++];
    memcpy(e->l2,l2,24);
    e->rx_fn=rx_fn;e->parse_result=(signed char)parse_rc;
    e->si1=(unsigned char)gmr1_r7_bits(l2,4,1);
    base=e->si1?72:8;
    if(gmr1_r7_bits(l2,base,1)==0) {
        cls=0;seg=gmr1_r7_bits(l2,base+1,4);
    } else if(gmr1_r7_bits(l2,base,2)==2) {
        cls=2;seg=gmr1_r7_bits(l2,base+2,4);
    } else if(gmr1_r7_bits(l2,base,3)==6) {
        cls=3;seg=gmr1_r7_bits(l2,base+3,4);
    }
    e->cls=(unsigned char)cls;e->seg=(unsigned char)seg;
}
static inline void gmr1_r7_f1_report_evidence(const struct gmr1_r7_si *s,FILE *fp)
{
    unsigned i,j;
    if (!s || !fp) return;
    fprintf(fp,"[M06 R7F1] EVIDENCE_SUMMARY bcch=%u hyp=%d"
            " unique=%u repeated=%u overflow=%u cap=%u"
            " source=CRC_OK_BCCH_L2 scope=HYPOTHESIS_LOCAL_FN\n",
            s->bcch_arfcn,s->hypothesis,s->f1_count,s->f1_duplicate,
            s->f1_overflow,(unsigned)GMR1_R7_F1_EVIDENCE_MAX);
    for(i=0;i<s->f1_count;i++) {
        const struct gmr1_r7_f1_evidence *e=&s->f1_evidence[i];
        char hex[49];
        for(j=0;j<24;j++)
            snprintf(hex+2*j,3,"%02x",(unsigned)e->l2[j]);
        /* Single fprintf: R21.9 QUIET keeps the entire evidence line. */
        fprintf(fp,"[M06 R7F1] EVIDENCE bcch=%u hyp=%d rx_fn=%d"
                " si=%u class=%u seg=%u parser=%s raw24=%s\n",
                s->bcch_arfcn,s->hypothesis,e->rx_fn,
                (unsigned)e->si1,(unsigned)e->cls,(unsigned)e->seg,
                e->parse_result>0?"HANDLED":"REJECTED",hex);
    }
}
/* A neighbour list and the network-wide full BCCH list are NOT synonymous.
 * Absence is flagged for review, never treated as an invalid neighbour, and
 * must never change candidate selection or Follow.
 */
static inline void gmr1_r7_f1_report_membership(const struct gmr1_r7_si *s,FILE *fp)
{
    unsigned i,j,valid=0,in=0,out=0,self=0;
    const char *status;
    if (!s || !fp) return;
    for (i=0;i<6;i++)if(s->neighbors[i].state==1) {
        int match=0;valid++;
        if(!s->full_valid)continue;
        for(j=0;j<s->full_decoded;j++)
            if(s->full_arfcns[j]==s->neighbors[i].arfcn){match=1;break;}
        if(match)in++; else out++;
    }
    if(s->full_valid)for(j=0;j<s->full_decoded;j++)
        if(s->full_arfcns[j]==s->bcch_arfcn){self=1;break;}
    status=(!s->full_valid || !s->have_2a || !s->have_2b)?
           "INSUFFICIENT_SEGMENTS": out?"REVIEW_SCOPE_DIFFERENCE":
           "MEMBERSHIP_COMPATIBLE";
    fprintf(fp,"[M06 R7F1] CROSS_LIST bcch=%u hyp=%d status=%s"
            " full_valid=%u neighbors_complete=%u neighbors_present=%u"
            " neighbors_in_full=%u neighbors_not_in_full=%u central_in_full=%u"
            " rule=ADVISORY_NOT_A_DECODE_FAILURE\n",
            s->bcch_arfcn,s->hypothesis,status,s->full_valid,
            s->have_2a&&s->have_2b,valid,in,out,self);
}
/* Per-process Discovery cross-hypothesis identity registry; only SI3A CRC
 * observations are compared. Different Beam IDs are never collapsed.
 * Same Beam ID with different positions is a reviewable conflict, not a
 * selector action. Keep memory fixed and reset at the beginning of a scan.
 */
#define GMR1_R7_F1_HYP_MAX 16
struct gmr1_r7_f1_identity {
    unsigned bcch, lac, mcc,mnc,sat_id,system_id;
    int hyp,lat;
    unsigned lon;
    int valid;
};
static struct {
    struct gmr1_r7_f1_identity entries[GMR1_R7_F1_HYP_MAX];
    unsigned count,overflow;
} gmr1_r7_f1_registry;
static inline void gmr1_r7_f1_begin(void)
{
    memset(&gmr1_r7_f1_registry,0,sizeof(gmr1_r7_f1_registry));
}
static inline void gmr1_r7_f1_note_identity(const struct gmr1_r7_si *s,FILE *fp)
{
    struct gmr1_r7_f1_identity n;unsigned i;
    if(!s||!fp)return;
    memset(&n,0,sizeof(n));
    n.bcch=s->bcch_arfcn;n.hyp=s->hypothesis;n.valid=s->have_3a;
    n.lac=s->lac;n.mcc=s->mcc;n.mnc=s->mnc;
    n.sat_id=s->sat_id;n.system_id=s->system_id;
    n.lat=s->beam_lat_deci;n.lon=s->beam_lon_west_deci;
    for(i=0;i<gmr1_r7_f1_registry.count;i++) {
        const struct gmr1_r7_f1_identity *p=&gmr1_r7_f1_registry.entries[i];
        int same_id=n.valid&&p->valid&&n.lac==p->lac &&
            n.mcc==p->mcc&&n.mnc==p->mnc&&
            n.sat_id==p->sat_id&&n.system_id==p->system_id;
        const char *status=(!n.valid||!p->valid)?"INCOMPLETE_SI3A":
            !same_id?"DISTINCT_BEAM_IDENTITY":
            (n.lat==p->lat&&n.lon==p->lon)?"SAME_ID_SAME_POSITION":
            "SAME_ID_POSITION_CONFLICT";
        if(p->bcch!=n.bcch)continue;
        fprintf(fp,"[M06 R7F1] HYP_PAIR bcch=%u hyp_a=%d hyp_b=%d"
                " beam_a=%u beam_b=%u status=%s policy=KEEP_SEPARATE\n",
                n.bcch,p->hyp,n.hyp,p->lac&1023,n.lac&1023,status);
    }
    if(gmr1_r7_f1_registry.count<GMR1_R7_F1_HYP_MAX)
        gmr1_r7_f1_registry.entries[gmr1_r7_f1_registry.count++]=n;
    else {
        gmr1_r7_f1_registry.overflow++;
        fprintf(fp,"[M06 R7F1] HYP_CAP reached=%u dropped=%u\n",
                (unsigned)GMR1_R7_F1_HYP_MAX,gmr1_r7_f1_registry.overflow);
    }
}

/* R7 FIX2: evidence is advisory. Record *current* parsed state separately
 * from original raw24, and retain both the first and latest payload for each
 * recognised SI segment/version combination. This does NOT select FCCH or
 * change the accumulated SI in the receiver. A bounded LRU prevents a large
 * long-running IQ capture from accumulating unbounded evidence.
 */
static inline void gmr1_r7_f2_capture(struct gmr1_r7_si *s,
                                      const uint8_t l2[24], int rx_fn, int rc)
{
    unsigned i, idx=GMR1_R7_F2_KEY_MAX, oldest=0, min_order=~0u;
    unsigned base, cls, seg, si1;
    int v2, v3, v4;
    struct gmr1_r7_f2_key *k;
    if (!s || !l2 || rc==0) return;
    si1=gmr1_r7_bits(l2,4,1);base=si1?72:8;
    if (!gmr1_r7_bits(l2,base,1)) {
        cls=0;seg=gmr1_r7_bits(l2,base+1,4);
        if (seg!=0 && seg!=10)return;
    } else if (gmr1_r7_bits(l2,base,2)==2) {
        cls=2;seg=gmr1_r7_bits(l2,base+2,4);
        if (seg>1)return;
    } else if (gmr1_r7_bits(l2,base,3)==6) {
        cls=3;seg=gmr1_r7_bits(l2,base+3,4);
        if(seg!=1 && seg!=3 && seg!=4 && seg!=5)return;
    } else return;
    /* Explicit SI1 1A versions; SI2 has no Class 1 version header. */
    v2=si1?(int)gmr1_r7_bits(l2,8,3):-1;
    v3=si1?(int)gmr1_r7_bits(l2,11,4):-1;
    /* Class 4 inherits its VERSION from the latest 2A(bis) observation. */
    v4=(si1&&cls==2&&seg==0)?(int)gmr1_r7_bits(l2,base+6,3):s->v4;
    s->f2_observed++;s->f2_sequence++;
    for(i=0;i<GMR1_R7_F2_KEY_MAX;i++) {
        k=&s->f2_keys[i];
        if(!k->in_use) {
            if(idx==GMR1_R7_F2_KEY_MAX)idx=i;
            continue;
        }
        if(k->si1==si1 && k->cls==cls && k->seg==seg &&
           k->v2==v2 && k->v3==v3 && k->v4==v4) {
            idx=i;break;
        }
        if(k->last_order<min_order){min_order=k->last_order;oldest=i;}
    }
    if(i==GMR1_R7_F2_KEY_MAX) {
        if (idx==GMR1_R7_F2_KEY_MAX) {
            idx=oldest;s->f2_evicted++;
        } else s->f2_count++;
        k=&s->f2_keys[idx];memset(k,0,sizeof(*k));
        k->in_use=1;k->si1=(unsigned char)si1;
        k->cls=(unsigned char)cls;k->seg=(unsigned char)seg;
        k->v2=v2;k->v3=v3;k->v4=v4;
        k->first_order=s->f2_sequence;k->first_fn=rx_fn;
        memcpy(k->first_l2,l2,24);
    } else k=&s->f2_keys[idx];
    if(k->observations && memcmp(k->last_l2,l2,24)) {
        k->payload_changes++;s->f2_changed++;
    }
    k->observations++;k->last_fn=rx_fn;
    k->last_order=s->f2_sequence;
    k->last_parse=(unsigned char)(rc>0?1:2);
    memcpy(k->last_l2,l2,24);
}
static inline void gmr1_r7_f2_report(const struct gmr1_r7_si *s,FILE *fp)
{
    unsigned i,j,n=0;
    if(!s||!fp)return;
    fprintf(fp,"[M06 R7F2] EVIDENCE_SUMMARY bcch=%u hyp=%d groups=%u"
            " observed=%u payload_changes=%u evicted=%u cap=%u"
            " retention=FIRST_AND_LATEST_PER_VERSION"
            " version4_basis=INFERRED_FROM_2A"
            " history_complete=%u\n",
            s->bcch_arfcn,s->hypothesis,s->f2_count,s->f2_observed,
            s->f2_changed,s->f2_evicted,(unsigned)GMR1_R7_F2_KEY_MAX,
            (s->f2_evicted==0 && s->f2_changed==0));
    for(i=0;i<GMR1_R7_F2_KEY_MAX;i++) {
        const struct gmr1_r7_f2_key *k=&s->f2_keys[i];
        char first[49],last[49];
        if(!k->in_use)continue;
        n++;
        for(j=0;j<24;j++) {
            snprintf(first+2*j,3,"%02x",(unsigned)k->first_l2[j]);
            snprintf(last+2*j,3,"%02x",(unsigned)k->last_l2[j]);
        }
        /* One fprintf per line; QUIET must not truncate the payload. */
        fprintf(fp,"[M06 R7F2] SNAPSHOT bcch=%u hyp=%d role=FIRST"
                " si=%u class=%u seg=%u v2=%d v3=%d v4=%d"
                " fn=%d seq=%u seen=%u changes=%u parser=HANDLED_OR_REJECTED"
                " raw24=%s\n",
                s->bcch_arfcn,s->hypothesis,(unsigned)k->si1,
                (unsigned)k->cls,(unsigned)k->seg,
                k->v2,k->v3,k->v4,k->first_fn,k->first_order,
                k->observations,k->payload_changes,first);
        fprintf(fp,"[M06 R7F2] SNAPSHOT bcch=%u hyp=%d role=LATEST"
                " si=%u class=%u seg=%u v2=%d v3=%d v4=%d"
                " fn=%d seq=%u seen=%u changes=%u parser=%s"
                " raw24=%s\n",
                s->bcch_arfcn,s->hypothesis,(unsigned)k->si1,
                (unsigned)k->cls,(unsigned)k->seg,
                k->v2,k->v3,k->v4,k->last_fn,k->last_order,
                k->observations,k->payload_changes,
                k->last_parse==1?"HANDLED":"REJECTED",last);
    }
    /* Consistency warning, not a code-path gate: v4 is derived from 2A
     * and cannot be independently observed in the four Class 4 fragments. */
    fprintf(fp,"[M06 R7F2] VERSION_SCOPE bcch=%u hyp=%d v2=%d v3=%d"
            " v4=%d neighbors_2a=%u neighbors_2b=%u"
            " full_parts=%u%u%u%u full_valid=%u full_conflict=%u"
            " status=%s list_membership=ADVISORY"
            " version4_basis=INFERRED_FROM_2A"
            " snapshot_groups=%u\n",
            s->bcch_arfcn,s->hypothesis,s->v2,s->v3,s->v4,
            s->have_2a,s->have_2b,s->have_full[0],s->have_full[1],
            s->have_full[2],s->have_full[3],s->full_valid,s->full_conflict,
            s->full_conflict?"FULL_CONFLICT":
            s->v4<0?"FULL_VERSION_UNKNOWN":
            !s->have_2a||!s->have_2b?"NEIGHBOR_INCOMPLETE":
            !s->full_valid?"FULL_INCOMPLETE":"VERSION_SCOPE_REVIEWABLE",n);
}

static unsigned gmr1_r7_neighbors_complete(const struct gmr1_r7_si *s)
{
    unsigned i;
    if(!s->have_2a || !s->have_2b)return 0;
    for(i=0;i<6;i++)if(s->neighbors[i].state==0 || s->neighbors[i].state==3)return 0;
    return 1;
}
static unsigned gmr1_r7_is_neighbor(const struct gmr1_r7_si *s,unsigned arfcn)
{
    unsigned i;
    for(i=0;i<6;i++)if(s->neighbors[i].state==1 && s->neighbors[i].arfcn==arfcn)return 1;
    return 0;
}
/* Fixed-size summary, no per-burst log storm. All 'UNKNOWN' states are explicit.
 * R7 never invents six geographically adjacent ARFCNs from RF raster.
 */
static void gmr1_r7_report(const struct gmr1_r7_si *s,FILE *fp)
{
    unsigned i,missing=0,valid=0;
    for(i=0;i<6;i++){
        valid+=(s->neighbors[i].state==1);
        missing+=(s->neighbors[i].state==2);
    }
    fprintf(fp,"[M06 R7] SUMMARY bcch=%u hyp=%d crc_seen=%u recognized=%u v2=%d v3=%d v4=%d variants=%s neighbors_complete=%u neighbors_valid=%u neighbors_missing=%u full=%s full_count=%u full_decoded=%u bad_fields=%u conflicts=%u\n",
            s->bcch_arfcn,s->hypothesis,s->seen_crc,s->recognized,
            s->v2,s->v3,s->v4,s->variant==1?"BIS":(s->variant==2?"CLASSIC":"UNKNOWN"),
            gmr1_r7_neighbors_complete(s),valid,missing,
            s->full_valid?"CONFIRMED":(s->full_conflict?"CONFLICT":"INCOMPLETE"),
            s->full_count,s->full_decoded,s->bad_fields,s->conflicts);
    if(s->have_3a)
        fprintf(fp,"[M06 R7] CENTER bcch=%u hyp=%d lac=%u spot_beam_id=%u msc_id=%u mcc=%u mnc=%u sat_id=%u system_id=%u beam_lat_deci=%d beam_lon_west_deci=%u source=CRC_SI3A\n",
                s->bcch_arfcn,s->hypothesis,s->lac,s->lac&1023,s->lac>>10,
                s->mcc,s->mnc,s->sat_id,s->system_id,
                s->beam_lat_deci,s->beam_lon_west_deci);
    else fprintf(fp,"[M06 R7] CENTER bcch=%u hyp=%d identity=UNKNOWN source=SI3A_NOT_SEEN\n",s->bcch_arfcn,s->hypothesis);
    for(i=0;i<6;i++){
        const struct gmr1_r7_neighbor *n=&s->neighbors[i];
        if(n->state==1) {
            if(s->have_3a && s->have_3j) {
                int lat=s->beam_lat_deci+s->neighbour_lat_offset_deci[i];
                int lon=(int)s->beam_lon_west_deci+s->neighbour_lon_offset_deci[i];
                lon=(lon%3600+3600)%3600;
                fprintf(fp,"[M06 R7] NEIGHBOR bcch=%u hyp=%d slot=%u arfcn=%u stn=%u relative_fn=%u lat_deci=%d lon_west_deci=%d source=CRC_SI2A_2B_3A_3J position=%s\n",
                        s->bcch_arfcn,s->hypothesis,i+1,n->arfcn,n->stn,n->relative_fn,
                        lat,lon,(lat>=-900&&lat<=900)?"VALID":"INVALID");
            } else fprintf(fp,"[M06 R7] NEIGHBOR bcch=%u hyp=%d slot=%u arfcn=%u stn=%u relative_fn=%u source=CRC_SI2A_2B position=UNKNOWN\n",
                    s->bcch_arfcn,s->hypothesis,i+1,n->arfcn,n->stn,n->relative_fn);
        } else fprintf(fp,"[M06 R7] NEIGHBOR bcch=%u hyp=%d slot=%u status=%s\n",
                s->bcch_arfcn,s->hypothesis,i+1,
                n->state==2?"NOT_PRESENT":(n->state==3?"INVALID":"UNKNOWN"));
    }
    if(s->full_valid)for(i=0;i<s->full_decoded;i++){
        unsigned a=s->full_arfcns[i];
        fprintf(fp,"[M06 R7] FULL bcch=%u hyp=%d index=%u arfcn=%u category=%s source=CRC_SI4_LIST\n",
                s->bcch_arfcn,s->hypothesis,i+1,a,
                a==s->bcch_arfcn?"CENTRAL":(gmr1_r7_is_neighbor(s,a)?"NEIGHBOR":"OTHER"));
    }
}
#endif
