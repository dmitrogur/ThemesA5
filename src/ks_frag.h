#pragma once
#include <stdint.h>

/* Метаданные одного фрагмента keystream'а */
struct gmr1_ks_frag_meta {
    uint32_t frame_id;
    uint8_t  direction;
    uint8_t  channel_type;
    uint8_t  slot;
    uint16_t bit_offset;
    uint16_t len_bits;
};

