#include "d131_csd9.h"
#include <inttypes.h>
/* Deliberately no RLP decoder and no claim to recovered user payload. */
void d131_csd9_csv_header(FILE *f)
{
    if (f)
        fputs("session_id,arfcn,tn,fn,mode_bps,cipher_confirmed,channel_block_bytes,classification\n", f);
}
int d131_csd9_record_candidate(FILE *f, const struct d131_csd9_record *r)
{
    unsigned mode;
    if (!f || !r || !r->raw_channel_block_only)
        return -1;
    switch (r->mode) {
    case D131_CSD_MODE_2400: mode = 2400; break;
    case D131_CSD_MODE_4800: mode = 4800; break;
    case D131_CSD_MODE_9600: mode = 9600; break;
    default: mode = 0; break;
    }
    if (fprintf(f, "%" PRIu64 ",%u,%u,%" PRIu32 ",%u,%u,%u,RAW_CHANNEL_BLOCK_NOT_RLP\n",
                r->session_id, (unsigned)r->arfcn, (unsigned)r->tn, r->fn,
                mode, (unsigned)(r->cipher != D131_CIPHER_UNKNOWN),
                r->channel_block_bytes) < 0)
        return -1;
    return 0;
}
