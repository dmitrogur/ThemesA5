/* gmr1_ks_collect.c
 *
 * Логгер сырых зашифрованных кадров GMR-1.
 * Пишет в gmr1_raw_frames.bin:
 *   struct gmr1_frame_meta
 *   uint16_t n_bits
 *   packed bits[]
 */

#include <stdio.h>
#include <string.h>

#include <osmocom/core/bits.h>
#include "gmr1_ks_collect.h"

struct gmr1_ks_collect_ctx {
    FILE *fp;
};

static struct gmr1_ks_collect_ctx g_ks_ctx;

int gmr1_ks_collect_init(const char *fname)
{
    memset(&g_ks_ctx, 0, sizeof(g_ks_ctx));
    g_ks_ctx.fp = fopen(fname, "ab");
    return g_ks_ctx.fp ? 0 : -1;
}

void gmr1_ks_collect_shutdown(void)
{
    if (g_ks_ctx.fp)
        fclose(g_ks_ctx.fp);
}

/* упаковка битов ubit_t -> bytes */
static void pack_bits(const ubit_t *bits_in, size_t n_bits, uint8_t *bytes_out)
{
    memset(bytes_out, 0, (n_bits + 7) / 8);
    for (size_t i = 0; i < n_bits; i++) {
        if (bits_in[i] & 1)
            bytes_out[i >> 3] |= (1 << (7 - (i & 7)));
    }
}

/* запись одного сырого кадра в лог */
void gmr1_ks_collect_frame(const struct gmr1_frame_meta *meta,
                           const ubit_t *cipher_bits, size_t n_bits)
{
    if (!g_ks_ctx.fp)
        return;

    uint16_t nb = (uint16_t)n_bits;
    uint8_t buf[1024]; /* хватает для 658/208/96 бит */

    pack_bits(cipher_bits, n_bits, buf);

    fwrite(meta, sizeof(*meta), 1, g_ks_ctx.fp);
    fwrite(&nb, sizeof(nb), 1, g_ks_ctx.fp);
    fwrite(buf, (n_bits + 7) / 8, 1, g_ks_ctx.fp);
}
