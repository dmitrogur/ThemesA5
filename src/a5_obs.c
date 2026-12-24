// a5_obs.c
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ks_frag.h"
#include "a5_obs.h"

int a5_obs_load(const char *fname,
                struct a5_obs **out_arr,
                size_t *out_count)
{
    FILE *f = fopen(fname, "rb");
    if (!f)
        return -1;

    struct a5_obs *arr = NULL;
    size_t cap = 0, n = 0;

    while (1) {
        struct gmr1_ks_frag_meta m;
        if (fread(&m, sizeof(m), 1, f) != 1)
            break;  // EOF or error

        size_t ks_bytes = (m.len_bits + 7) / 8;
        if (ks_bytes == 0 || m.len_bits == 0) {
            // странный фрагмент, пропустим
            fseek(f, ks_bytes, SEEK_CUR);
            continue;
        }
        if (m.len_bits > 64) {
            // для простоты сейчас ограничимся max 64 бит
            fseek(f, ks_bytes, SEEK_CUR);
            continue;
        }

        uint8_t buf[16];
        if (ks_bytes > sizeof(buf)) {
            // не ожидаем >16 байт (128 бит); скорректируй при надобности
            fseek(f, ks_bytes, SEEK_CUR);
            continue;
        }

        if (fread(buf, ks_bytes, 1, f) != 1)
            break;

        if (n >= cap) {
            size_t new_cap = cap ? cap * 2 : 64;
            struct a5_obs *tmp = realloc(arr, new_cap * sizeof(*arr));
            if (!tmp) {
                free(arr);
                fclose(f);
                return -2;
            }
            arr = tmp;
            cap = new_cap;
        }

        struct a5_obs *o = &arr[n++];
        memset(o, 0, sizeof(*o));

        o->fn         = m.frame_id;
        o->direction  = m.direction;
        o->channel_type = m.channel_type;
        o->slot       = m.slot;
        o->bit_off    = m.bit_offset;
        o->len_bits   = m.len_bits;

        // распаковать байты в ks_bits[]
        for (int i = 0; i < m.len_bits; i++) {
            uint8_t v = (buf[i >> 3] >> (7 - (i & 7))) & 1;
            o->ks_bits[i] = v;
        }
    }

    fclose(f);
    *out_arr   = arr;
    *out_count = n;
    return 0;
}
