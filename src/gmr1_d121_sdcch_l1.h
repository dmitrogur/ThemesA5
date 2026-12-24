/* D12.1 GMR-1 SDCCH L1, 84-bit information / 16-bit CRC / K5 rate 1/4
 * + 4 termination bits => 416 encoded bits, 2 x 208-bit bursts.
 * GMR-1 05.003 V1.2.1 sections 6.7.1-6.7.3. AGPL-3.0-or-later.
 * NO deciphering without a known session Kc and confirmed mode.
 */
#ifndef GMR1_D121_SDCCH_L1_H
#define GMR1_D121_SDCCH_L1_H
#include <stdint.h>
#include <string.h>
#include <osmocom/core/bits.h>
#include <osmocom/core/conv.h>
#include <osmocom/core/crc16gen.h>
#include <osmocom/gmr1/l1/conv.h>
#include <osmocom/gmr1/l1/crc.h>
#include <osmocom/gmr1/l1/interleave.h>
#include <osmocom/gmr1/l1/scramb.h>

#define GMR1_D121_L2_BITS 84
#define GMR1_D121_L2_BYTES 11
#define GMR1_D121_SDCCH_CODED_BITS 416

static inline struct osmo_conv_code gmr1_d121_conv_code(void)
{
    struct osmo_conv_code code=gmr1_conv_k5_14;
    code.len=100;
    code.term=CONV_TERM_FLUSH;
    return code;
}
/* Encode 84 meaningful packed bits in l2[11], lower four bits of the last byte.
 * Upper four bits are ignored (lsb_mode=1). Outputs two 208-hardbit bursts. */
static inline void gmr1_d121_sdcch_encode(ubit_t out[416],
                                          const uint8_t l2[11])
{
    ubit_t u[100], coded[416], inter[416];
    struct osmo_conv_code code=gmr1_d121_conv_code();
    osmo_pbit2ubit_ext(u,0,l2,0,84,1);
    osmo_crc16gen_set_bits(&gmr1_crc16,u,84,u+84);
    osmo_conv_encode(&code,u,coded);
    gmr1_interleave_intra(inter,coded,52);
    gmr1_scramble_ubit(out,inter,208);
    gmr1_scramble_ubit(out+208,inter+208,208);
}
/* Return 0 only on CRC OK. conv_rv is informational, not a CRC substitute. */
static inline int gmr1_d121_sdcch_decode(uint8_t l2[11],
                  const sbit_t in[416], int *conv_rv)
{
    sbit_t inter[416], coded[416];
    ubit_t u[100];
    struct osmo_conv_code code=gmr1_d121_conv_code();
    int conv, crc;
    gmr1_scramble_sbit(inter,in,208);
    gmr1_scramble_sbit(inter+208,in+208,208);
    gmr1_deinterleave_intra(coded,inter,52);
    conv=osmo_conv_decode(&code,coded,u);
    if (conv_rv) *conv_rv=conv;
    if (conv < 0) { memset(l2,0,11); return conv; }
    crc=osmo_crc16gen_check_bits(&gmr1_crc16,u,84,u+84);
    memset(l2,0,11);
    osmo_ubit2pbit_ext(l2,0,u,0,84,1);
    return crc;
}
#endif
