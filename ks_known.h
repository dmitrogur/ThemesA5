// ks_known.h
#pragma once
#include <stdint.h>

struct gmr1_known_field {
    uint16_t bit_offset;   // позиция в кадре (0..n_bits-1)
    uint16_t len_bits;     // длина поля
    uint8_t  bits[32];     // максимум 256 бит, упаковано (хватит для большинства полей)
    float    confidence;   // 1.0 для жёстко известных, <1.0 для вероятностных
};
