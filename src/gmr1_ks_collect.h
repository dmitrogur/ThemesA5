#pragma once

#include <stdint.h>
#include <osmocom/core/bits.h>

enum gmr1_chan_type {
    GMR1_CHAN_SIG = 0,
    GMR1_CHAN_VOICE,
    GMR1_CHAN_TCH3,
    // при необходимости добавишь другие
};

struct gmr1_frame_meta {
    uint32_t frame_id;     /* FN */
    uint8_t  direction;    /* 0 = DL, 1 = UL */
    uint8_t  channel_type; /* enum gmr1_chan_type */
    uint8_t  slot;         /* TDMA-слот (если есть), иначе 0 */
};

int  gmr1_ks_collect_init(const char *fname);
void gmr1_ks_collect_shutdown(void);
void gmr1_ks_collect_frame(const struct gmr1_frame_meta *meta,
                           const ubit_t *cipher_bits, size_t n_bits);

