/* a5_attack.c
 *
 * Тестовая утилита для проверки кандидата Kc по наблюдениям keystream'а
 * из ks_frags.bin. Использует gmr1_a5_1() для генерации ключевого потока.
 *
 * Пока: не делает реальный поиск Kc, только проверяет один заданный ключ.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <osmocom/core/bits.h>
#include <osmocom/gmr1/l1/a5.h>   /* gmr1_a5_1 */

#include "a5_obs.h"               /* a5_obs_load(), struct a5_obs */

/* Сгенерировать фрагмент keystream для DL при заданных:
 *   kc[8]    - 64-битный ключ
 *   fn       - номер кадра
 *   bit_off  - смещение внутри шифруемого блока (в битах)
 *   len_bits - длина нужного фрагмента keystream
 *
 * keystream_out[i] = ks[bit_off + i]
 */
static void a5_generate_keystream_segment(const uint8_t kc[8],
                                          uint32_t fn,
                                          uint16_t bit_off,
                                          uint16_t len_bits,
                                          uint8_t *keystream_out /* len_bits элементов 0/1 */)
{
    int nbits = bit_off + len_bits;
    if (nbits <= 0)
        return;

    /* Для TCH3 208 бит достаточно буфера 256 */
    if (nbits > 256)
        nbits = 256;

    ubit_t dl[256];
    memset(dl, 0, sizeof(dl));

    /* gmr1_a5_1 генерирует nbits keystream и XOR'ит с dl.
     * Поскольку dl изначально 0, на выходе dl[i] = keystream_bit[i].
     */
    gmr1_a5_1((uint8_t *)kc, fn, nbits, dl, NULL);

    for (int i = 0; i < len_bits; i++) {
        int t = bit_off + i;
        if (t >= nbits)
            break;
        keystream_out[i] = dl[t] & 1;
    }
}

/* Оценка кандидата Kc по наблюдениям obs[].
 * Возвращает число несовпадающих битов (чем меньше - тем лучше).
 * Если нет подходящих наблюдений, возвращает -1.
 */
static int check_kc_candidate(const uint8_t kc[8],
                              const struct a5_obs *obs, size_t n_obs)
{
    int mismatches = 0;
    int total_bits = 0;

    for (size_t j = 0; j < n_obs; j++) {
        const struct a5_obs *o = &obs[j];

        /* Ограничимся TCH3 downlink (chan=GMR1_CHAN_TCH3, direction=0) */
        if (o->channel_type != GMR1_CHAN_TCH3 || o->direction != 0)
            continue;

        if (o->len_bits == 0 || o->len_bits > 64)
            continue;

        uint8_t ks_gen[64];
        memset(ks_gen, 0, sizeof(ks_gen));

        a5_generate_keystream_segment(kc, o->fn, o->bit_off, o->len_bits, ks_gen);

        for (int i = 0; i < o->len_bits; i++) {
            uint8_t ks_expected = o->ks_bits[i] & 1;
            uint8_t ks_actual   = ks_gen[i] & 1;

            total_bits++;
            if (ks_expected != ks_actual)
                mismatches++;
        }
    }

    if (total_bits == 0)
        return -1;  /* нет данных для оценки */

    printf("Kc candidate: mismatches=%d over %d bits\n", mismatches, total_bits);
    return mismatches;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "Usage: %s ks_frags.bin\n", argv[0]);
        return 1;
    }

    const char *ks_fname = argv[1];

    struct a5_obs *obs = NULL;
    size_t n_obs = 0;

    if (a5_obs_load(ks_fname, &obs, &n_obs) != 0) {
        fprintf(stderr, "Error: failed to load %s\n", ks_fname);
        return 1;
    }

    if (n_obs == 0) {
        fprintf(stderr, "No observations in %s\n", ks_fname);
        free(obs);
        return 1;
    }

    printf("Loaded %zu keystream observations from %s\n", n_obs, ks_fname);

    /* Тестовый Kc.
     * Для реального сигнала Thuraya он, скорее всего, не совпадёт.
     * Для синтетического теста можешь сгенерировать данные с этим Kc.
     */
    const uint8_t test_kc[8] = { 0x11, 0x22, 0x33, 0x44,
                                 0x55, 0x66, 0x77, 0x88 };

    int score = check_kc_candidate(test_kc, obs, n_obs);
    if (score >= 0)
        printf("Test Kc score: %d mismatches\n", score);
    else
        printf("Test Kc: not enough data for evaluation\n");

    /* Здесь позже можно:
     *  - реализовать перебор по части пространства Kc;
     *  - при хорошем score записывать ключ в kc_guess.bin:
     *
     *  if (best_score << (total_bits * 0.5)) {
     *      FILE *f = fopen("kc_guess.bin", "wb");
     *      fwrite(best_kc, 1, 8, f);
     *      fclose(f);
     *  }
     */

    free(obs);
    return 0;
}
