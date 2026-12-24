// gmr1_known_voice.c
#include <string.h>
#include "ks_known.h"
#include "gmr1_r20_tch3.h"   // или твой gmr1_d11_voice.h / r212_tch3.h и т.п.
#include "gmr1_d11_voice.h"

int gmr1_tch3_known_fields(uint16_t n_bits,
                           struct gmr1_known_field *out,
                           int max_out)
{
    int n = 0;
    if (n_bits != 208)   // пример: TCH3 кадр
        return 0;

    // Пример 1: допустим, в gmr1_d11_voice.h сказано,
    // что первый байт (биты 0..7) — заголовок, из которых, например,
    // 3 старших бита всегда "001" для данного типа кадра.

    if (n < max_out) {
        struct gmr1_known_field *kf = &out[n++];
        memset(kf, 0, sizeof(*kf));

        kf->bit_offset = 0;
        kf->len_bits   = 3;
        kf->confidence = 1.0f;    // считаем, что это всегда верно

        // bits = 0 0 1
        // старший бит пойдёт в bit 0
        // упакуем как "001xxxxx" (остальное нули)
        // Упаковка как в остальном коде: bit0 -> старший бит первого байта
        kf->bits[0] = 0;
        // bit0=0, bit1=0, bit2=1:
        // byte = 0010 0000 = 0x20
        kf->bits[0] |= (1 << (7 - 2)); // установить только 3-й
    }

    // Пример 2: допустим, в середине кадра есть 4 резервных бита
    // (bit_offset = 100..103) и они всегда = 0.
    if (n < max_out) {
        struct gmr1_known_field *kf = &out[n++];
        memset(kf, 0, sizeof(*kf));

        kf->bit_offset = 100;
        kf->len_bits   = 4;
        kf->confidence = 1.0f;

        // все plaintext биты = 0, bits[] уже обнулен
    }

    // Пример 3: если в gmr1_d11_voice.h есть CRC 5 бит,
    // который для SID/тишины известен (например, отдельный паттерн),
    // его тоже можно внести.

    return n;
}
