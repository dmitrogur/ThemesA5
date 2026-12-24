#pragma once
#include <stdint.h>

struct gmr1_ks_frag_meta {
    uint32_t frame_id;
    uint8_t  direction;
    uint8_t  channel_type;
    uint8_t  slot;
    uint16_t bit_offset;   // позиция внутри кадра, откуда начинается фрагмент
    uint16_t len_bits;     // длина фрагмента
};

struct gmr1_ks_fragment {
    struct gmr1_ks_frag_meta meta;
    // За простоту: упакуем биты maskstream в байты, как и hertext
    uint8_t bits[];  // длиной ceil(len_bits/8)
};
