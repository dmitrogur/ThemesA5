// a5_obs.h
#pragma once
#include <stdint.h>
#include "ks_frag.h"

struct a5_obs {
    uint32_t fn;
    uint8_t  direction;
    uint8_t  channel_type;
    uint8_t  slot;
    uint16_t bit_off;
    uint16_t len_bits;
    uint8_t  ks_bits[64];   /* max 64 бит; подгони под свои диапазоны */
};

/* Читает весь ks_frags.bin в память.
 * Возвращает 0 при успехе, <0 при ошибке.
 * *out_arr нужно освободить через free() после использования.
 */
int a5_obs_load(const char *fname,
                struct a5_obs **out_arr,
                size_t *out_count);
