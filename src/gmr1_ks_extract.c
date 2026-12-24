#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <osmocom/core/bits.h> // для удобства битовых макросов, но можно и свои

#include "gmr1_ks_collect.h"  // для struct gmr1_frame_meta
#include "ks_flag.h"          // для struct gmr1_ks_fragment и метаданных
#include "gmr1_d11_voice.h"   // твои заголовки с описанием форматов кадров
// #include "gmr1_ccch_*"        // и т.п.

#include "ks_known.h"
#include "gmr1_known_voice.h"  // прототип gmr1_tch3_known_fields()

static void unpack_bits(const uint8_t *bytes_in, size_t n_bits, ubit_t *bits_out)
{
    for (size_t i = 0; i < n_bits; i++) {
        uint8_t b = bytes_in[i >> 3];
        bits_out[i] = (b >> (7 - (i & 7))) & 1;
    }
}

static uint8_t get_bit(const ubit_t *bits, size_t i)
{
    return bits[i] & 1;
}

static void set_bit(uint8_t *bytes, size_t i, uint8_t v)
{
    if (v & 1)
        bytes[i >> 3] |= (1 << (7 - (i & 7)));
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "Usage: %s gmr1_raw_frames.bin ks_frags.bin\n", argv[0]);
        return 1;
    }

    const char *in_fname  = argv[1];
    const char *out_fname = argv[2];

    FILE *fin  = fopen(in_fname, "rb");
    FILE *fout = fopen(out_fname, "wb");
    if (!fin || !fout) {
        perror("fopen");
        return 1;
    }

    while (1) {
        struct gmr1_frame_meta meta;
        uint16_t n_bits;
        uint8_t  packed[1024];    // хватает для 658/208/96 бит
        ubit_t  cipher_bits[1024];

        // читаем meta
        if (fread(&meta, sizeof(meta), 1, fin) != 1)
            break; // EOF

        // читаем n_bits
        if (fread(&n_bits, sizeof(n_bits), 1, fin) != 1)
            break;

        size_t n_bytes = (n_bits + 7) / 8;
        if (n_bytes > sizeof(packed)) {
            fprintf(stderr, "Frame too large: %u bits\n", n_bits);
            fseek(fin, n_bytes, SEEK_CUR); // пропустить
            continue;
        }

        if (fread(packed, n_bytes, 1, fin) != 1)
            break;

        unpack_bits(packed, n_bits, cipher_bits);

        // Теперь cipher_bits - это один кодированый логический кадр

        // 1) В зависимости от meta.channel_type выбираем парсер / известные поля
        // Например:
        if (meta.channel_type == GMR1_CHAN_TCH3) {
            // Выделяем известные биты из голоса TCH3
            // (ниже — просто пример работы с одним известным полем)
            // pseudo:
            //   gmr1_tch3_known_fields(&meta, cipher_bits, n_bits, ...);
        } else if (meta.channel_type == GMR1_CHAN_SIG) {
            // Анализ сигнального / CSD кадра (658 бит)
            // pseudo:
            //   gmr1_csd_known_fields(&meta, cipher_bits, n_bits, ...);
        }

        // В реальном коде:
        //   - gmr1_*_known_fields() вернёт список структур:
        //       bit_offset, len_bits, ожидаемый plaintext_bits[]
        //   - Для упрощения покажу обработку одного известного фрагмента:
        //
        // struct known_field kf = { .bit_offset = 0, .len_bits = 8, .plaintext_bits = { ... } };

        // Пример «заглушки»: считаем, что первые 8 бит = 0 (known plaintext),
        // если это сигнальный кадр 658 бит.
        if (meta.channel_type == GMR1_CHAN_SIG && n_bits == 658) {
            uint16_t bit_offset = 0;
            uint16_t len_bits   = 8;

            // формируем KeystreamFragment
            struct gmr1_ks_frag_meta fmeta = {
                .frame_id     = meta.frame_id,
                .direction    = meta.direction,
                .channel_type = meta.channel_type,
                .slot         = meta.slot,
                .bit_offset   = bit_offset,
                .len_bits     = len_bits,
            };

            uint8_t ks_packed[(8 + 7) / 8];
            memset(ks_packed, 0, sizeof(ks_packed));

            for (int i = 0; i < len_bits; i++) {
                uint8_t plain_bit = 0; // допустим, знаем, что это 0
                uint8_t ciph_bit  = get_bit(cipher_bits, bit_offset + i);
                uint8_t ks_bit    = plain_bit ^ ciph_bit;
                set_bit(ks_packed, i, ks_bit);
            }

            // пишем один фрагмент: мета + биты
            fwrite(&fmeta, sizeof(fmeta), 1, fout);
            fwrite(ks_packed, (len_bits + 7) / 8, 1, fout);
        }

        // Аналогично добавишь обработку для других типов каналов и полей.
    }

    fclose(fin);
    fclose(fout);
    return 0;
}
