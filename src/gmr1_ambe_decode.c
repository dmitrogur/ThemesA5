/* GMR-1 Codec decoder tool */

/* (C) 2011-2019 by Sylvain Munaut <tnt@246tNt.com>
 * All Rights Reserved
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>
#include <string.h>

#include <osmocom/gmr1/codec/codec.h>


/* D11.4.3: mask exact candidate-AMBE offsets confirmed as stolen by a
 * CRC-valid FACCH3 cross rescue. Must not decode stolen frames: replacing
 * samples after decoding would contaminate the speech codec's state. */
#include <stdlib.h>
#include <errno.h>
#include <stdint.h>
#include <limits.h>
#include <inttypes.h>
#include <sys/types.h>
struct d1143_mask {
    unsigned long long *v;
    size_t len, cap;
};
static int d1143_u64_cmp(const void *aa,const void *bb)
{
    unsigned long long a=*(const unsigned long long *)aa;
    unsigned long long b=*(const unsigned long long *)bb;
    return (a>b)-(a<b);
}
static int d1143_load_masks(const char *path,struct d1143_mask *m)
{
    FILE *f=fopen(path,"r");
    char line[4096];
    if (!f) {fprintf(stderr,"[D11.4.3] cannot open event CSV: %s\n",path);return -1;}
    while (fgets(line,sizeof(line),f)) {
        char *p=line,*e;
        unsigned long long off;
        int k;
        if (strncmp(line,"FACCH_STOLEN,",13)) continue;
        if (!strchr(line,'\n') && !feof(f)) goto bad;
        for (k=0;k<8;k++) {
            p=strchr(p,',');
            if (!p) goto bad;
            p++;
        }
        errno=0;
        off=strtoull(p,&e,10);
        if (errno || p==e || *e!=',' || (off%20)!=0 || off>ULLONG_MAX-10)
            goto bad;
        if (m->len >= 1000000) goto bad;
        if (m->len == m->cap) {
            size_t newcap=m->cap ? m->cap*2 : 32;
            void *np=realloc(m->v,newcap*sizeof(*m->v));
            if (!np) goto bad;
            m->v=np;m->cap=newcap;
        }
        m->v[m->len++]=off;
    }
    if (ferror(f)) goto bad;
    if (fclose(f)) return -1;
    qsort(m->v,m->len,sizeof(*m->v),d1143_u64_cmp);
    for(size_t i=1;i<m->len;i++) if (m->v[i]==m->v[i-1]) {
        fprintf(stderr,"[D11.4.3] duplicate FACCH_STOLEN raw offset\n");return -1;
    }
    return 0;
bad:
    fprintf(stderr,"[D11.4.3] invalid FACCH_STOLEN row / too many masks\n");
    fclose(f);
    return -1;
}

static const uint8_t wav_hdr[] = {
	/* WAV header */
	'R', 'I', 'F', 'F',		/* ChunkID   */
	0x00, 0x00, 0x00, 0x00,		/* ChunkSize */
	'W', 'A', 'V', 'E',		/* Format    */

	/* Sub chunk: format */
	'f', 'm', 't', ' ',		/* Subchunk1ID         */
	0x10, 0x00, 0x00, 0x00,		/* Subchunk1Size       */
	0x01, 0x00,			/* AudioFormat: PCM    */
	0x01, 0x00,			/* NumChannels: Mono   */
	0x40, 0x1f, 0x00, 0x00,		/* SampleRate: 8000 Hz */
	0x80, 0x3e, 0x00, 0x00,		/* ByteRate: 16k/s     */
	0x02, 0x00,			/* BlockAlign: 2 bytes */
	0x10, 0x00,			/* BitsPerSample: 16   */

	/* Sub chunk: data */
	'd', 'a', 't', 'a',		/* Subchunk2ID   */
	0x00, 0x00, 0x00, 0x00,		/* Subchunk2Size */
};

static uint32_t
le32(uint32_t v)
{
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	return v;
#else
	return ((v & 0x000000ff) << 24) |
	       ((v & 0x0000ff00) <<  8) |
	       ((v & 0x00ff0000) >>  8) |
	       ((v & 0xff000000) >> 24);
#endif
}

static uint16_t
le16(uint16_t v)
{
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	return v;
#else
	return ((v & 0x00ff) << 8) |
	       ((v & 0xff00) >> 8);
#endif
}


/* D11.4.4: non-destructive, FN-aligned diagnostic audio rendering.
 * This does NOT establish voice intelligibility or decryption success.
 * One physical GMR-1 frame per 40 ms, containing two 20-ms AMBE frames.
 * Strictly validate mapping between D11 CSV and DAT; do not guess frames.
 */
struct d1144_slot {
    unsigned int fn;
    unsigned long long offset;
    int stolen;
};
struct d1144_slots {
    struct d1144_slot *v;
    size_t n,cap;
};
static int d1144_parse_u64(const char *s, unsigned long long *v)
{
    char *end;
    if (!s || !*s || *s=='-' || *s=='+' || *s==' ') return -1;
    errno=0;
    *v=strtoull(s,&end,10);
    if (errno || end==s || *end) return -1;
    return 0;
}
static int d1144_slot_cmp(const void *aa,const void *bb)
{
    const struct d1144_slot *a=aa,*b=bb;
    return (a->fn>b->fn)-(a->fn<b->fn);
}
static int d1144_add(struct d1144_slots *s, unsigned int fn,
                      unsigned long long off, int stolen)
{
    if(s->n>=1000000) return -1;
    if(s->n==s->cap){
        size_t nc=s->cap?s->cap*2:128;
        void *p=realloc(s->v,nc*sizeof(*s->v));
        if(!p)return -1;
        s->v=p;s->cap=nc;
    }
    s->v[s->n].fn=fn;
    s->v[s->n].offset=off;
    s->v[s->n].stolen=stolen;
    s->n++;
    return 0;
}
/* D11 CSV has fixed columns. CSV values used here are scalar fields;
 * unlike strtok, strsep preserves empty columns. Quoted fields are not
 * supported, so malformed input is rejected before output is opened. */
static int d1144_load(const char *path,unsigned long long bytes,
                       struct d1144_slots *slots)
{
    FILE *f=NULL;
    struct d1144_slots stolen={0};
    char line[4096];
    unsigned char *used=NULL;
    size_t nbytes=(size_t)(bytes/20ULL);
    int rc=-1,header=0;
    if(bytes%20ULL || bytes/20ULL>1000000ULL) goto done;
    f=fopen(path,"rb");
    if(!f) goto done;
    while(fgets(line,sizeof(line),f)){
        char *part[11]={0},*p=line,*end;
        unsigned long long fn,off;
        int count=0,is_speech,is_stolen;
        size_t len=strlen(line);
        if(!len || (line[len-1]!='\n' && !feof(f))) goto done;
        while(len && (line[len-1]=='\n'||line[len-1]=='\r'))line[--len]='\0';
        if(!header){
            if(strcmp(line,"event,fn,conv0,conv1,facch_crc,facch_conv,toa,cipher_status,raw_offset,l2_hex"))goto done;
            header=1;continue;
        }
        /* Split exactly 10 fields, with empty final l2_hex allowed. */
        while(count<11 && (end=strsep(&p,","))!=NULL)part[count++]=end;
        if(count!=10)goto done;
        is_speech=!strcmp(part[0],"SPEECH");
        is_stolen=!strcmp(part[0],"FACCH_STOLEN");
        if(!is_speech && !is_stolen)continue;
        if(d1144_parse_u64(part[1],&fn) || fn>UINT_MAX ||
           d1144_parse_u64(part[8],&off) || off%20ULL ||
           off>bytes || bytes-off<20ULL) goto done;
        if(d1144_add(is_speech?slots:&stolen,(unsigned int)fn,off,is_stolen))goto done;
    }
    if(ferror(f)||!header || slots->n!=nbytes || !slots->n)goto done;
    used=calloc(nbytes,1);
    if(!used)goto done;
    for(size_t k=0;k<slots->n;k++){
        size_t index=(size_t)(slots->v[k].offset/20ULL);
        if(index>=nbytes||used[index])goto done;
        used[index]=1;
    }
    qsort(slots->v,slots->n,sizeof(*slots->v),d1144_slot_cmp);
    for(size_t k=1;k<slots->n;k++) if(slots->v[k-1].fn>=slots->v[k].fn)goto done;
    if((unsigned long long)slots->v[slots->n-1].fn-slots->v[0].fn+1>200000ULL)goto done;
    for(size_t k=0;k<stolen.n;k++){
        size_t low=0,high=slots->n;
        while(low<high){
            size_t mid=low+(high-low)/2;
            if(slots->v[mid].fn<stolen.v[k].fn)low=mid+1;
            else high=mid;
        }
        if(low>=slots->n || slots->v[low].fn!=stolen.v[k].fn ||
           slots->v[low].offset!=stolen.v[k].offset ||
           slots->v[low].stolen)goto done;
        slots->v[low].stolen=1;
    }
    rc=0;
done:
    if(f)fclose(f);
    free(used);
    free(stolen.v);
    if(rc)fprintf(stderr,"[D11.4.4] invalid D11 CSV / DAT mapping or frame limits: %s\n",path);
    return rc;
}
static int d1144_write_audio(FILE *out, int16_t *audio,size_t nsamp)
{
    for(size_t j=0;j<nsamp;j++)audio[j]=le16((uint16_t)audio[j]);
    if(fwrite(audio,sizeof(int16_t),nsamp,out)!=nsamp)return -1;
    return 0;
}
static int d1144_reset_codec(struct gmr1_codec **codec)
{
    if(*codec)gmr1_codec_release(*codec);
    *codec=gmr1_codec_alloc();
    return *codec?0:-1;
}
static int d1144_timeline(const char *csv,const char *dat,const char *wav)
{
    struct d1144_slots slots={0};
    struct gmr1_codec *codec=NULL;
    FILE *in=NULL,*out=NULL;
    unsigned long long bytes;
    unsigned int start,end;
    size_t next=0;
    unsigned long long gaps=0,stolen=0,bad=0,resets=0,events=0;
    uint64_t samples=0;
    int need_reset=1,rc=2;
    uint8_t frame[20];
    int16_t audio[320];
    if(!strcmp(csv,dat)||!strcmp(csv,wav)||!strcmp(dat,wav)){
        fprintf(stderr,"[D11.4.4] input/output paths must differ\n");return 2;
    }
    in=fopen(dat,"rb");
    if(!in){perror(dat);goto done;}
    if(fseek(in,0,SEEK_END))goto done;
    long fsize=ftell(in);
    if(fsize<0)goto done;
    bytes=(unsigned long long)fsize;
    if(fseek(in,0,SEEK_SET))goto done;
    if(d1144_load(csv,bytes,&slots))goto done;
    start=slots.v[0].fn;
    end=slots.v[slots.n-1].fn;
    uint64_t count=(uint64_t)end-start+1;
    if(count>UINT32_MAX/(320U*2U))goto done;
    out=fopen(wav,"wb");
    if(!out){perror(wav);goto done;}
    if(fwrite(wav_hdr,sizeof(wav_hdr),1,out)!=1)goto done;
    for(uint64_t x=start;x<=(uint64_t)end;x++){
        unsigned int fn=(unsigned int)x;
        if(next>=slots.n || slots.v[next].fn!=fn){
            memset(audio,0,sizeof(audio));
            gaps++;
            /* Silence is only a placement decision. Decoder state is retained;
             * restarting AMBE on arbitrary candidate frames is not validated. */
        }else{
            struct d1144_slot *v=&slots.v[next++];
            if(v->stolen){
                memset(audio,0,sizeof(audio));
                stolen++;
                /* Do not restart codec on stolen frame: no safe predictor
                 * reconstruction is possible without valid speech. */
            }else{
                if(need_reset){
                    if(d1144_reset_codec(&codec))goto done;
                    resets++;need_reset=0;
                }
                if(v->offset>LONG_MAX || fseek(in,(long)v->offset,SEEK_SET))goto done;
                if(fread(frame,1,20,in)!=20)goto done;
                for(int k=0;k<2;k++){
                    int rv=gmr1_codec_decode_frame(codec,audio+160*k,160,frame+10*k,0);
                    if(rv){
                        memset(audio+160*k,0,160*sizeof(int16_t));
                        bad++;
                        fprintf(stderr,"[D11.4.4] CODEC_ERROR fn=%u subframe=%d raw_offset=%llu\n",
                                fn,k,v->offset+(unsigned long long)(10*k));
                        if(d1144_reset_codec(&codec))goto done;
                        resets++;
                    }
                }
            }
            events++;
        }
        if(d1144_write_audio(out,audio,320))goto done;
        samples+=320;
    }
    if(next!=slots.n)goto done;
    {
        uint32_t v=le32((uint32_t)(samples*2U));
        if(fseek(out,40,SEEK_SET)||fwrite(&v,4,1,out)!=1)goto done;
        v=le32((uint32_t)(samples*2U+36U));
        if(fseek(out,4,SEEK_SET)||fwrite(&v,4,1,out)!=1)goto done;
    }
    if(fflush(out))goto done;
    fprintf(stderr,"[D11.4.4] TIMELINE_SUMMARY start_fn=%u end_fn=%u"
            " slots=%llu candidate_bursts=%llu missing_fn=%llu"
            " stolen_bursts=%llu codec_error_frames=%llu decoder_resets=%llu"
            " pcm_samples=%llu cipher=UNVERIFIED\n",
            start,end,(unsigned long long)count,events,gaps,stolen,bad,resets,
            (unsigned long long)samples);
    rc=0;
done:
    if(codec)gmr1_codec_release(codec);
    if(out && fclose(out))rc=2;
    if(in)fclose(in);
    if(rc && out)remove(wav); /* Do not leave misleading partial WAV */
    free(slots.v);
    return rc;
}


/* D11.4.5: both representations MUST come from the SAME codec invocation.
 * Independent AMBE decoder instances can yield small differences on the
 * same input, so only a single pass can certify per-FN PCM equivalence.
 * Receiver, FEC, original AMBE DAT and legacy decode paths remain unchanged.
 */
static int d1145_close_wav(FILE *out, uint64_t samples)
{
    uint32_t v;
    if (samples > (UINT32_MAX - 36U)/2U) return -1;
    v=le32((uint32_t)(samples*2U));
    if (fseek(out,40,SEEK_SET) || fwrite(&v,4,1,out)!=1) return -1;
    v=le32((uint32_t)(samples*2U+36U));
    if (fseek(out,4,SEEK_SET) || fwrite(&v,4,1,out)!=1) return -1;
    return fflush(out) ? -1 : 0;
}

static int d1145_dual(const char *events,const char *dat,
                      const char *candidate,const char *timeline)
{
    const char *paths[4]={events,dat,candidate,timeline};
    struct d1144_slots slots={0};
    struct d1144_slot **by_offset=NULL;
    struct gmr1_codec *codec=NULL;
    FILE *in=NULL,*cand=NULL,*timef=NULL;
    uint64_t bytes=0,n=0,span=0;
    uint64_t bad=0,resets=0,stolen=0;
    int need_reset=1,rc=2,opened_c=0,opened_t=0;
    int16_t pcm[320],zeros[320]={0};
    uint8_t frame[20];
    unsigned int first=0,last=0;
    for(int i=0;i<4;i++) for(int j=i+1;j<4;j++)
        if(!strcmp(paths[i],paths[j])) {
            fprintf(stderr,"[D11.4.5] all four paths must be distinct\n");
            return 2;
        }
    /* Refuse overwrites: a failed replay must not destroy prior evidence.
     * Run scripts use new, unique output paths rather than mktemp-created
     * existing files. */
    { FILE *f=fopen(candidate,"rb");
      if(f){fclose(f);fprintf(stderr,"[D11.4.5] candidate output already exists\n");return 2;}
      f=fopen(timeline,"rb");
      if(f){fclose(f);fprintf(stderr,"[D11.4.5] timeline output already exists\n");return 2;}
    }
    in=fopen(dat,"rb");
    if(!in){perror(dat);goto done;}
    if(fseek(in,0,SEEK_END)) goto done;
    long sz=ftell(in);
    if(sz<0 || fseek(in,0,SEEK_SET)) goto done;
    bytes=(uint64_t)sz;
    if(d1144_load(events,bytes,&slots)) goto done;
    n=slots.n;
    first=slots.v[0].fn;last=slots.v[n-1].fn;
    span=(uint64_t)last-first+1;
    if(n>SIZE_MAX/sizeof(*by_offset) || span>(UINT32_MAX-36U)/(320U*2U)) goto done;
    by_offset=calloc((size_t)n,sizeof(*by_offset));
    if(!by_offset)goto done;
    for(size_t i=0;i<slots.n;i++){
        size_t j=(size_t)(slots.v[i].offset/20U);
        if(j>=n || by_offset[j])goto done;
        by_offset[j]=&slots.v[i];
    }
    cand=fopen(candidate,"wbx");if(!cand){perror(candidate);goto done;} opened_c=1;
    timef=fopen(timeline,"wbx");if(!timef){perror(timeline);goto done;} opened_t=1;
    if(fwrite(wav_hdr,sizeof(wav_hdr),1,cand)!=1 ||
       fwrite(wav_hdr,sizeof(wav_hdr),1,timef)!=1)goto done;
    /* Prefill every 40ms position with silence; only validated speech
     * candidates receive PCM at their original FN offsets. */
    for(uint64_t i=0;i<span;i++)
        if(fwrite(zeros,sizeof(zeros),1,timef)!=1)goto done;
    for(uint64_t i=0;i<n;i++){
        const struct d1144_slot *s=by_offset[i];
        if(!s)goto done;
        if(s->stolen){memset(pcm,0,sizeof(pcm));stolen++;}
        else {
            if(need_reset){if(d1144_reset_codec(&codec))goto done;need_reset=0;resets++;}
            if(i>LONG_MAX/20U || fseek(in,(long)(i*20U),SEEK_SET))goto done;
            if(fread(frame,1,20,in)!=20)goto done;
            for(int k=0;k<2;k++){
                int r=gmr1_codec_decode_frame(codec,pcm+160*k,160,frame+10*k,0);
                if(r){
                    memset(pcm+160*k,0,160*sizeof(int16_t));bad++;
                    fprintf(stderr,"[D11.4.5] CODEC_ERROR fn=%u subframe=%d raw_offset=%llu\n",
                            s->fn,k,(unsigned long long)(i*20U+10U*(unsigned)k));
                    if(d1144_reset_codec(&codec))goto done;
                    resets++;
                }
            }
        }
        /* Byte-order normalization is done ONCE; the exact same PCM bytes
         * are then used for both files, not separately re-decoded. */
        if(d1144_write_audio(cand,pcm,320))goto done;
        uint64_t at=44U+((uint64_t)s->fn-first)*320U*2U;
        if(at>LONG_MAX || fseek(timef,(long)at,SEEK_SET) ||
           fwrite(pcm,sizeof(pcm),1,timef)!=1)goto done;
    }
    if(d1145_close_wav(cand,n*320U) || d1145_close_wav(timef,span*320U))goto done;
    fprintf(stderr,"[D11.4.5] DUAL_SUMMARY start_fn=%u end_fn=%u"
            " slots=%llu candidate_bursts=%llu missing_fn=%llu"
            " stolen_bursts=%llu codec_error_frames=%llu decoder_resets=%llu"
            " candidate_pcm_samples=%llu timeline_pcm_samples=%llu"
            " cipher=UNVERIFIED\n",first,last,
            (unsigned long long)span,(unsigned long long)n,
            (unsigned long long)(span-n),(unsigned long long)stolen,
            (unsigned long long)bad,(unsigned long long)resets,
            (unsigned long long)(n*320U),(unsigned long long)(span*320U));
    rc=0;
done:
    if(codec)gmr1_codec_release(codec);
    if(cand && fclose(cand))rc=2;
    if(timef && fclose(timef))rc=2;
    if(in)fclose(in);
    if(rc){
        if(opened_c)remove(candidate);
        if(opened_t)remove(timeline);
    }
    free(by_offset);free(slots.v);
    return rc;
}

int main(int argc, char *argv[])
{
    if(argc>1 && !strcmp(argv[1],"--d1145-dual")){
        if(argc!=6){
            fprintf(stderr,"Usage: %s --d1145-dual D11_CSV in.dat candidate.wav timeline.wav\n",argv[0]);
            return 2;
        }
        return d1145_dual(argv[2],argv[3],argv[4],argv[5]);
    }
    if(argc>1 && !strcmp(argv[1],"--d1144-timeline")){
        if(argc!=5){
            fprintf(stderr,"Usage: %s --d1144-timeline D11_CSV in.dat out.wav\n",argv[0]);
            return 2;
        }
        return d1144_timeline(argv[2],argv[3],argv[4]);
    }
	struct gmr1_codec *codec = NULL;
	FILE *fin=NULL, *fout=NULL;
    int is_wave = 0, l, rv;
    const char *mask_csv=NULL;
    struct d1143_mask masks={0};
    size_t next_mask=0;
    unsigned long long byte_offset=0;
    unsigned long masked_frames=0;
    unsigned long codec_error_frames=0;
    int pos=1;
    int status=0;

        /* Arguments */
    if (argc > 1 && !strcmp(argv[1],"--d1143-events")) {
        if (argc != 5) {
            fprintf(stderr,"Usage: %s --d1143-events EVENT_CSV in.dat out.wav\n",argv[0]);
            return 2;
        }
        mask_csv=argv[2];pos=3;
        if (d1143_load_masks(mask_csv,&masks)) {free(masks.v);return 2;}
    } else if (argc > 3) {
        fprintf(stderr, "Usage: %s [in_file [out_file]]\n", argv[0]);
        return 2;
    }

    if ((argc < pos+1) || !strcmp(argv[pos], "-"))
		fin = stdin;
	else {
        fin = fopen(argv[pos], "rb");
		if (!fin) {
			fprintf(stderr, "[!] Unable to open input file\n");
			return -1;
		}
	}

    if ((argc < pos+2) || !strcmp(argv[pos+1], "-"))
		fout = stdout;
	else {
        fout = fopen(argv[pos+1], "wb");
		if (!fout) {
			fprintf(stderr, "[!] Unable to open output file\n");
			return -1;
		}

        l = strlen(argv[pos+1]);

        if ((l > 4) && (!strcmp(".wav", &argv[pos+1][l-4])))
			is_wave = 1;
	}

	/* Write inital wave header */
	if (is_wave) {
		rv = fwrite(wav_hdr, sizeof(wav_hdr), 1, fout);
		if (rv != 1) {
			fprintf(stderr, "[!] Failed to write WAV header\n");
			goto exit;
		}
	}

	/* Init decoder */
	codec = gmr1_codec_alloc();
    if (!codec) {status=2;goto exit;}

        /* Process all frames */
	l = 0;

	while (!feof(fin))
	{
		uint8_t frame[10];
		int16_t audio[160];
		int rv, i;

		/* Read input frame */
		rv = fread(frame, 1, 10, fin);
		if (rv != 10)
			break;

        /* Every mask refers to a 20-byte (two AMBE frames) Speech
         * candidate. Preserve 160 PCM samples per erased frame. */
        if (next_mask < masks.len &&
            (byte_offset == masks.v[next_mask] ||
             byte_offset == masks.v[next_mask]+10ULL)) {
            memset(audio,0,sizeof(audio));
            masked_frames++;
            if (byte_offset == masks.v[next_mask]+10ULL) next_mask++;
        } else {
            if (next_mask < masks.len && byte_offset > masks.v[next_mask]+10ULL) {
                fprintf(stderr,"[D11.4.3] missed mask offset\n");status=2;goto exit;
            }
            rv = gmr1_codec_decode_frame(codec, audio, 160, frame, 0);
            if (rv) {
                /* Candidate AMBE is not verified speech (Kc may be unknown).
                 * Keep PCM timing intact and avoid decoding another frame using
                 * potentially corrupted codec predictor state. This is NOT a
                 * successful voice decode, and is counted independently from
                 * CRC-confirmed FACCH_STOLEN erasures. */
                memset(audio, 0, sizeof(audio));
                codec_error_frames++;
                gmr1_codec_release(codec);
                codec = gmr1_codec_alloc();
                if (!codec) {
                    fprintf(stderr, "[D11.4.3-testfix] codec reinitialization failed\n");
                    status=2;goto exit;
                }
            }
        }
        byte_offset += 10;

		/* Write audio output */
		for (i=0; i<160; i++)
			audio[i] = le16(audio[i]);

		rv = fwrite(audio, 2, 160, fout);
		if (rv != 160) {
			fprintf(stderr, "[!] short write\n");
			break;
		}

		/* Keep track of number of samples */
		l += 160;
	}

    fprintf(stderr,"[D11.4.3-testfix] DECODE_SUMMARY ambe_frames=%llu"
            " codec_error_frames=%lu facch_stolen_frames=%lu"
            " pcm_samples=%d\n",byte_offset/10ULL,codec_error_frames,
            masked_frames,l);

    /* Release decoder */
    gmr1_codec_release(codec);
    codec=NULL;
    if (mask_csv) {
        if (next_mask != masks.len) {
            fprintf(stderr,"[D11.4.3] unmatched FACCH_STOLEN offset\n");
            status=2;goto exit;
        }
        fprintf(stderr,"[D11.4.3] MASK_SUMMARY masked_bursts=%zu"
                " masked_frames=%lu pcm_samples=%d\n",masks.len,masked_frames,l);
    }

	/* Fix wave header */
	if (is_wave)
	{
		uint32_t v;

		/* Fixup Subchunk2Size */
		v = le32(l * 2);

		rv = fseek(fout, 40, SEEK_SET);
        if (rv != 0) {status=2;goto exit;}

		rv = fwrite(&v, 4, 1, fout);
        if (rv != 1) {status=2;goto exit;}

		/* Fixup ChunkSize */
		v = le32(l * 2 + 36);

		rv = fseek(fout, 4, SEEK_SET);
        if (rv != 0) {status=2;goto exit;}

		rv = fwrite(&v, 4, 1, fout);
        if (rv != 1) {status=2;goto exit;}
	}

exit:
    /* I/O error paths remain explicit for masked mode. */
    if (codec) gmr1_codec_release(codec);
    if (fout && fout!=stdout && fclose(fout)) status=2;
    if (fin && fin!=stdin && fclose(fin)) status=2;
    free(masks.v);
    return status;
}
