/* R21 native, read-only IQ WAV channelizer. AGPL-3.0-or-later.
 * Input: PCM16 stereo WAV with channel 0=I, channel 1=Q, little endian.
 * Output: deterministic, co-timed complex float windows at sps*23400 Hz.
 * No intermediate CF32 files and no dependency on GNU Radio.
 * IMPORTANT: RF parity with a historical, undocumented preprocessing chain
 * is NOT assumed. Compare the new DDC numerically on identical raw input.
 */
#ifndef GMR1_R21_WAV_H
#define GMR1_R21_WAV_H
#include <complex.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#define R21_PI 3.1415926535897932384626433832795
/* R21.2: maintain the exact R21.1 filter as a comparison profile, while
 * improving the default wideband IQ conditioning. At 1.024 Msps:
 * legacy: 129 taps, 18 kHz cutoff (~-3.35 dB at 15 kHz)
 * balanced: 161 taps, 21 kHz cutoff (~-0.9 dB at 15 kHz and
 *           ~-51 dB against a 31.25 kHz neighboring carrier).
 * These are measured FILTER responses, NOT evidence of RF/Voice success.
 * Note: full RF/CFILE parity needs real IQ validation on the user's host. */
#define R21_DDC_LEGACY 0
#define R21_DDC_BALANCED 1
#define R21_MAX_HALF_TAPS 80
#define R21_PHASES 512
#define R21_SLOTS 4

struct r21_wav {
    int fd;
    const uint8_t *map;
    size_t mapping_size;
    size_t data_offset;
    uint64_t frames;
    uint32_t fs;
};
struct r21_channel {
    struct r21_wav *wav;
    double target_hz, center_hz, fs_out;
    uint64_t length;
    float complex *kernels; /* phase count * taps */
    int taps, half_taps, profile;
    double cutoff;
    /* Four existing rotating slots double as exact-window reuse entries.
     * No new unbounded storage; return-slot order remains identical. */
    struct {float complex *samples; size_t capacity;
            uint64_t begin; size_t count; int valid;} slot[R21_SLOTS];
    unsigned next_slot;
    int reuse_enabled; /* default enabled by native WAV channel factory */
    uint64_t requests, produced, cache_hits, cache_misses;
};

static uint16_t r21_u16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1]<<8); }
static uint32_t r21_u32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24; }
static uint64_t r21_u64(const uint8_t *p)
{ return (uint64_t)r21_u32(p) | (uint64_t)r21_u32(p+4)<<32; }
static int r21_tag(const uint8_t *p, const char *name)
{ return !memcmp(p,name,4); }
/* WAV parser does not trust RIFF's overall size (some SDR tools truncate it).
 * It uses the actual fstat size, validates data and supports RF64 ds64 sizes. */
static int r21_wav_open(struct r21_wav *w, const char *path)
{
    struct stat st;
    size_t at=12;
    uint64_t rf64_data=0;
    int fmt_ok=0, found_data=0;
    if (!w || !path){errno=EINVAL;return -1;}
    memset(w,0,sizeof(*w));w->fd=-1;
    w->fd=open(path,O_RDONLY|O_CLOEXEC);
    if(w->fd<0)return -1;
    if(fstat(w->fd,&st)!=0 || !S_ISREG(st.st_mode) || st.st_size<44 ||
       (uintmax_t)st.st_size > SIZE_MAX){errno=EINVAL;goto fail;}
    w->mapping_size=(size_t)st.st_size;
    w->map=mmap(NULL,w->mapping_size,PROT_READ,MAP_PRIVATE,w->fd,0);
    if(w->map==MAP_FAILED){w->map=NULL;goto fail;}
    if(!(r21_tag(w->map,"RIFF") || r21_tag(w->map,"RF64")) ||
       !r21_tag(w->map+8,"WAVE")){errno=EINVAL;goto fail;}
    while(at+8<=w->mapping_size){
        const uint8_t *h=w->map+at;
        uint64_t declared=r21_u32(h+4), avail;
        size_t payload=at+8;
        if(r21_tag(h,"ds64")){
            if(declared<28 || declared>w->mapping_size-payload){errno=EINVAL;goto fail;}
            rf64_data=r21_u64(w->map+payload+8);
        } else if(r21_tag(h,"fmt ")){
            uint16_t form,ch,bits,align;
            uint32_t rate,bytes_per_sec;
            if(declared<16 || declared>w->mapping_size-payload){errno=EINVAL;goto fail;}
            form=r21_u16(w->map+payload);
            ch=r21_u16(w->map+payload+2);
            rate=r21_u32(w->map+payload+4);
            bytes_per_sec=r21_u32(w->map+payload+8);
            align=r21_u16(w->map+payload+12);
            bits=r21_u16(w->map+payload+14);
            /* No silent acceptance of float PCM, mono, or extensible layouts. */
            if(form!=1 || ch!=2 || bits!=16 || align!=4 ||
               !rate || (uint64_t)rate*4!=bytes_per_sec){errno=ENOTSUP;goto fail;}
            w->fs=rate;fmt_ok=1;
        } else if(r21_tag(h,"data")){
            if(declared==UINT32_MAX && rf64_data)declared=rf64_data;
            avail=(uint64_t)(w->mapping_size-payload);
            if(declared>avail){errno=EINVAL;goto fail;}
            w->data_offset=payload;w->frames=declared/4;
            if(declared%4)fprintf(stderr,"[R21 WAV] WARNING: ignoring %" PRIu64 " trailing bytes\n",declared%4);
            found_data=1;
            break;
        }
        if(declared>(uint64_t)(w->mapping_size-payload)){errno=EINVAL;goto fail;}
        if(declared>SIZE_MAX-1 || (size_t)declared+payload+((size_t)declared&1)<payload){errno=EOVERFLOW;goto fail;}
        at=payload+(size_t)declared+((size_t)declared&1);
    }
    if(!found_data || !fmt_ok || !w->frames){errno=EINVAL;goto fail;}
    if(w->frames>(uint64_t)INT64_MAX){errno=EFBIG;goto fail;}
    return 0;
fail: {
    int saved=errno;
    if(w->map)munmap((void*)w->map,w->mapping_size);
    if(w->fd>=0)close(w->fd);
    memset(w,0,sizeof(*w));w->fd=-1;errno=saved;
    return -1;
}}
static void r21_wav_close(struct r21_wav *w)
{
    if(!w)return;
    if(w->map)munmap((void*)w->map,w->mapping_size);
    if(w->fd>=0)close(w->fd);
    memset(w,0,sizeof(*w));w->fd=-1;
}
/* Phase table: time-invariant LPF centered on the target carrier. */
static int r21_channel_init_ex(struct r21_channel *ch,struct r21_wav *w,
                                double center,double carrier,double fs_out,
                                int profile)
{
    const double delta=carrier-center;
    const double cutoff=profile==R21_DDC_LEGACY ? 18000.0 : 21000.0;
    const int half=profile==R21_DDC_LEGACY ? 64 : 80;
    const int taps=2*half+1;
    int p,j;
    double Fs;
    if((profile!=R21_DDC_LEGACY && profile!=R21_DDC_BALANCED) ||
       !ch || !w || !w->map || fs_out<=0 ||
       fabs(delta)+cutoff >= (double)w->fs*0.5 ||
       fs_out<=cutoff*2 || !isfinite(center) || !isfinite(carrier)){
        errno=ERANGE;return -1;
    }
    memset(ch,0,sizeof(*ch));
    ch->wav=w;ch->center_hz=center;ch->target_hz=carrier;ch->fs_out=fs_out;
    ch->half_taps=half;ch->taps=taps;ch->cutoff=cutoff;ch->profile=profile;
    ch->length=(uint64_t)floor((long double)w->frames*fs_out/w->fs);
    if(!ch->length || ch->length>(uint64_t)INT_MAX-1048576){errno=EFBIG;return -1;}
    if ((size_t)R21_PHASES*taps > SIZE_MAX/sizeof(float complex)){
        errno=EOVERFLOW;return -1;}
    ch->kernels=malloc((size_t)R21_PHASES*taps*sizeof(float complex));
    if(!ch->kernels)return -1;
    Fs=w->fs;
    for(p=0;p<R21_PHASES;p++){
        double frac=(double)p/R21_PHASES,sum=0;
        for(j=-half;j<=half;j++){
            double d=(double)j-frac;
            double x=2*cutoff*d/Fs;
            double sinc=fabs(x)<1e-12 ? 1 : sin(R21_PI*x)/(R21_PI*x);
            double win=fabs(d)<(half+1) ?
                0.5+0.5*cos(R21_PI*d/(half+1)) : 0;
            double value=2*cutoff/Fs*sinc*win;
            double theta=-2*R21_PI*delta*d/Fs;
            ch->kernels[(size_t)p*taps+(j+half)] =
                 (float)value * ((float)cos(theta)+I*(float)sin(theta));
            sum+=value;
        }
        if(sum<1e-9){errno=EDOM;free(ch->kernels);ch->kernels=NULL;return -1;}
        for(j=0;j<taps;j++)ch->kernels[(size_t)p*taps+j] /=(float)sum;
    }
    return 0;
}
/* The original public helper keeps its old signature for standalone users. */
static inline int r21_channel_init(struct r21_channel *ch,struct r21_wav *w,
                             double center,double carrier,double fs_out)
{ return r21_channel_init_ex(ch,w,center,carrier,fs_out,R21_DDC_BALANCED); }

static void r21_channel_close(struct r21_channel *ch)
{
    unsigned i;
    if(!ch)return;
    for(i=0;i<R21_SLOTS;i++)free(ch->slot[i].samples);
    free(ch->kernels);
    memset(ch,0,sizeof(*ch));
}
static float complex r21_wav_sample(const struct r21_wav *w,uint64_t index)
{
    const uint8_t *p=w->map+w->data_offset+4*index;
    const int16_t re=(int16_t)r21_u16(p);
    const int16_t im=(int16_t)r21_u16(p+2);
    return (float)re/32768.0f + I*((float)im/32768.0f);
}
/* Caller owns no buffer: slot remains usable through its immediate synchronous
 * demodulator call. R21 uses 4 rotating slots so a nested short map cannot
 * clobber an older output. All receiver mapping occurs on one thread. */
static float complex *r21_channel_window(struct r21_channel *ch,uint64_t begin,size_t count)
{
    unsigned slot, hit=R21_SLOTS, i;
    float complex *dest;
    size_t n;
    double freq,step,ang;
    double Fs;
    if(!ch || !ch->kernels || !count || begin>ch->length || count>ch->length-begin){
        errno=ERANGE;return NULL;
    }
    /* Exact coordinate+length hit only. A cache hit copies into the same
     * rotating output slot as the legacy path, preserving caller lifetime
     * and guaranteeing byte-for-byte identical complex float results. */
    if(ch->reuse_enabled){
        for(i=0;i<R21_SLOTS;i++){
            if(ch->slot[i].valid && ch->slot[i].begin==begin &&
               ch->slot[i].count==count){hit=i;break;}
        }
    }
    slot=ch->next_slot++%R21_SLOTS;
    if(count>ch->slot[slot].capacity){
        float complex *tmp;
        if(count>SIZE_MAX/sizeof(float complex)){errno=EOVERFLOW;return NULL;}
        tmp=realloc(ch->slot[slot].samples,count*sizeof(float complex));
        if(!tmp)return NULL;
        ch->slot[slot].samples=tmp;ch->slot[slot].capacity=count;
    }
    dest=ch->slot[slot].samples;
    if(hit<R21_SLOTS){
        if(hit!=slot)
            memcpy(dest,ch->slot[hit].samples,count*sizeof(float complex));
        ch->slot[slot].begin=begin;
        ch->slot[slot].count=count;
        ch->slot[slot].valid=1;
        ch->cache_hits++;
        ch->requests++;ch->produced+=count;
        return dest;
    }
    ch->cache_misses++;
    ch->slot[slot].valid=0;
    Fs=ch->wav->fs;
    freq=ch->target_hz-ch->center_hz;
    step=-2.0*R21_PI*freq/ch->fs_out;
    ang=remainder(step*(double)begin,2.0*R21_PI);
    for(n=0;n<count;n++){
        double t=(double)(begin+n)*Fs/ch->fs_out;
        uint64_t base=(uint64_t)floor(t);
        double frac=t-(double)base;
        unsigned phase=(unsigned)floor(frac*R21_PHASES+0.5);
        float complex acc=0;
        int j;
        const float complex *kernel;
        if(phase==R21_PHASES){phase=0;base++;}
        kernel=ch->kernels+(size_t)phase*ch->taps;
        for(j=-ch->half_taps;j<=ch->half_taps;j++){
            int64_t idx=(int64_t)base+j;
            if(idx<0 || (uint64_t)idx>=ch->wav->frames)continue;
            acc+=r21_wav_sample(ch->wav,(uint64_t)idx)*kernel[j+ch->half_taps];
        }
        dest[n]=acc*((float)cos(ang)+I*(float)sin(ang));
        ang+=step;
        if(ang>R21_PI)ang-=2*R21_PI;
        else if(ang< -R21_PI)ang+=2*R21_PI;
    }
    ch->slot[slot].begin=begin;
    ch->slot[slot].count=count;
    ch->slot[slot].valid=1;
    ch->requests++;ch->produced+=count;
    return dest;
}
#endif
