#ifndef D131_RX_HOOK_H
#define D131_RX_HOOK_H
#include <stdint.h>
#include <stddef.h>
#include "d131_sacch9.h"
#include "d131_csd9.h"
#include "d132_lapsat.h"

/* PC9/NT9 diagnostic hook. The integration layer blocks unverified NT9
 * L1 outputs when cipher status is UNKNOWN; no RLP decoding is claimed. */
struct d131_rx_hook {
    struct d132_reassembler d132;
    struct d131_sacch9_session sacch;
    uint64_t session_id;
    uint16_t arfcn;
    uint8_t tn;
    enum d131_cipher_state cipher;
    int initialized;
    uint64_t magic; /* lifecycle guard: appended to legacy channel state */
    uint32_t sapi_0_crc_ok;
    uint32_t sapi_3_crc_ok;
};

int d131_rx_hook_is_live(const struct d131_rx_hook *h);
void d131_rx_hook_begin(struct d131_rx_hook *h, uint64_t sid,
                       uint16_t arfcn, uint8_t tn);
void d131_rx_hook_burst(struct d131_rx_hook *h, uint32_t fn,
                       const int8_t demod_662[662],
                       const uint8_t cipher_658[658], int demod_valid);
void d131_rx_hook_csd(struct d131_rx_hook *h, uint32_t fn,
                      size_t nbytes, enum d131_csd_mode mode);
void d131_rx_hook_end(struct d131_rx_hook *h);
/* Only explicit operator confirmation sets these modes; default UNKNOWN. */
enum d131_cipher_state d131_rx_hook_cipher(const struct d131_rx_hook *h);
#endif
