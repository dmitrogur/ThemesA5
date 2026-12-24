#pragma once
#include <stdint.h>

/* Описание одного известного поля (known-plaintext) */
struct gmr1_known_field {
    uint16_t bit_offset;
    uint16_t len_bits;
    uint8_t  bits[32];  /* до 256 бит упаковано */
    float    confidence;
};

