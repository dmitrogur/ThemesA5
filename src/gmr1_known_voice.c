#include <string.h>
#include "ks_known.h"
#include "gmr1_d11_voice.h"    /* или "gmr1_r212_tch3.h", если хочешь, но он у тебя есть */
#include "gmr1_known_voice.h"

#include <string.h>
#include "ks_known.h"
#include "gmr1_d11_voice.h"
#include "gmr1_known_voice.h"

int gmr1_tch3_known_fields(uint16_t n_bits,
                           struct gmr1_known_field *out,
                           int max_out)
{
    int n = 0;

    if (n_bits != 208)
        return 0;

    /* 1) Frame type, допустим bits 0..2 = 0b001 */
    if (max_out > n) {
        struct gmr1_known_field *kf = &out[n++];
        memset(kf, 0, sizeof(*kf));

        kf->bit_offset = 0;    // позиция поля в кадре
        kf->len_bits   = 3;    // длина поля
        kf->confidence = 1.0f;

        // plaintext bits = 0 0 1
        // bit 0 -> старший бит первого байта
        kf->bits[0] |= (1 << (7 - 2));  // устанавливаем только 3-й бит
    }

    /* 2) Reserved bits, допустим bits 3..7 = 00000 */
    if (max_out > n) {
        struct gmr1_known_field *kf = &out[n++];
        memset(kf, 0, sizeof(*kf));

        kf->bit_offset = 3;    // начиная с 3-го бита
        kf->len_bits   = 5;    // пять резервных бит
        kf->confidence = 1.0f;

        // все plaintext биты = 0, поэтому bits[] оставляем нулевыми
    }

    return n;
}


