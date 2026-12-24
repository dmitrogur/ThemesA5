#ifndef D131_CSD9_H
#define D131_CSD9_H
#include "d131_sacch9.h"
#include <stdint.h>
#include <stdio.h>

enum d131_csd_mode {
    D131_CSD_MODE_UNKNOWN,
    D131_CSD_MODE_2400,
    D131_CSD_MODE_4800,
    D131_CSD_MODE_9600
};
struct d131_csd9_record {
    uint64_t session_id;
    uint32_t fn;
    uint16_t arfcn;
    uint8_t tn;
    enum d131_csd_mode mode;
    enum d131_cipher_state cipher;
    unsigned channel_block_bytes;
    int raw_channel_block_only;
};
void d131_csd9_csv_header(FILE *f);
int d131_csd9_record_candidate(FILE *f, const struct d131_csd9_record *r);
#endif
