/* gmr1_ks_extract.c
 *
 * Offline extractor: читает gmr1_raw_frames.bin (лог сырых зашифрованных
 * кадров из gmr1_rx + gmr1_ks_collect), выделяет известный plaintext для
 * TCH3 (по gmr1_tch3_known_fields), вычисляет maskstream и сохраняет
 * фрагменты в ks_frags.bin.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <osmocom/core/bits.h>

#include "gmr1_ks_collect.h"   /* struct gmr1_frame_meta, enum gmr1_chan_type */
#include "ks_known.h"          /* struct gmr1_known_field */
#include "ks_frag.h"           /* struct gmr1_ks_frag_meta */
#include "gmr1_known_voice.h"  /* int gmr1_tch3_known_fields(uint16_t, struct gmr1_known_field*, int) */

/* Распаковка упакованных байтов в массив ubit_t */
static void unpack_bits(const uint8_t *bytes_in, size_t n_bits, ubit_t *bits_out)
{
    for (size_t i = 0; i < n_bits; i++) {
        uint8_t b = bytes_in[i >> 3];
        bits_out[i] = (b >> (7 - (i & 7))) & 1;
    }
}

/* Получить бит из массива ubit_t (0/1) */
static inline uint8_t get_bit_ubit(const ubit_t *bits, size_t i)
{
    return bits[i] & 1;
}

/* Получить бит из упакованного массива (как в known_field.bits) */
static inline uint8_t get_bit_packed(const uint8_t *bytes, size_t i)
{
    return (bytes[i >> 3] >> (7 - (i & 7))) & 1;
}

/* Установить бит в упакованном массиве (для keystream) */
static inline void set_bit_packed(uint8_t *bytes, size_t i, uint8_t v)
{
    if (v & 1)
        bytes[i >> 3] |= (1 << (7 - (i & 7)));
}

/* Основная утилита:
 *   argv[1] = входной файл gmr1_raw_frames.bin
 *   argv[2] = выходной файл ks_frags.bin
 */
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
        if (fin)  fclose(fin);
        if (fout) fclose(fout);
        return 1;
    }

    while (1) {
        struct gmr1_frame_meta meta;
        uint16_t n_bits;
        uint8_t  packed[1024];     /* достаточно для 658/208/96 бит */
        ubit_t   cipher_bits[1024];

        /* Читаем meta */
        if (fread(&meta, sizeof(meta), 1, fin) != 1) {
            /* EOF или ошибка */
            break;
        }

        /* Читаем n_bits */
        if (fread(&n_bits, sizeof(n_bits), 1, fin) != 1) {
            fprintf(stderr, "Unexpected EOF while reading n_bits\n");
            break;
        }

        size_t n_bytes = (n_bits + 7) / 8;
        if (n_bytes > sizeof(packed)) {
            fprintf(stderr, "Frame too large: %u bits, skipping\n", n_bits);
            /* Пропускаем содержимое кадра и идём дальше */
            fseek(fin, n_bytes, SEEK_CUR);
            continue;
        }

        if (fread(packed, n_bytes, 1, fin) != 1) {
            fprintf(stderr, "Unexpected EOF while reading frame bits\n");
            break;
        }

        /* Распаковываем в ubit_t */
        unpack_bits(packed, n_bits, cipher_bits);

        /* Здесь cipher_bits — зашифрованный кадр после FEC для данного meta */

        /* Пример: обрабатываем только TCH3 кадры (208 бит, GMR1_CHAN_TCH3).
         * Для других типов (SIG, VOICE96 и т.п.) можно добавить свои блоки.
         */
        if (meta.channel_type == GMR1_CHAN_TCH3 && n_bits == 208) {
            struct gmr1_known_field fields[16];
            int nf = gmr1_tch3_known_fields(n_bits, fields, 16);

            for (int f = 0; f < nf; f++) {
                struct gmr1_known_field *kf = &fields[f];

                /* Описание одного фрагмента maskstream */
                struct gmr1_ks_frag_meta fmeta;
                memset(&fmeta, 0, sizeof(fmeta));

                fmeta.frame_id     = meta.frame_id;
                fmeta.direction    = meta.direction;
                fmeta.channel_type = meta.channel_type;
                fmeta.slot         = meta.slot;
                fmeta.bit_offset   = kf->bit_offset;
                fmeta.len_bits     = kf->len_bits;

                /* Упакованный maskstream */
                uint8_t ks_packed[32]; /* хватит для 256 бит */
                memset(ks_packed, 0, sizeof(ks_packed));

                for (int i = 0; i < kf->len_bits; i++) {
                    uint8_t plain_bit = get_bit_packed(kf->bits, i);                    /* ожидаемый plaintext */
                    uint8_t ciph_bit  = get_bit_ubit(cipher_bits, kf->bit_offset + i); /* зашифрованный бит */
                    uint8_t ks_bit    = plain_bit ^ ciph_bit;                          /* maskstream = C XOR P */

                    set_bit_packed(ks_packed, i, ks_bit);
                }

                /* Записываем фрагмент: метаданные + упакованный keystream */
                if (fwrite(&fmeta, sizeof(fmeta), 1, fout) != 1) {
                    perror("fwrite fmeta");
                    fclose(fin);
                    fclose(fout);
                    return 1;
                }
                size_t ks_bytes = (kf->len_bits + 7) / 8;
                if (fwrite(ks_packed, ks_bytes, 1, fout) != 1) {
                    perror("fwrite ks_packed");
                    fclose(fin);
                    fclose(fout);
                    return 1;
                }
            }
        }

        /* Аналогичные блоки можно добавить для:
         * - GMR1_CHAN_SIG,  n_bits == 658  → gmr1_csd_known_fields()
         * - GMR1_CHAN_VOICE,n_bits == 96   → gmr1_voice96_known_fields()
         * и т.п.
         */
    }

    fclose(fin);
    fclose(fout);
    return 0;
}