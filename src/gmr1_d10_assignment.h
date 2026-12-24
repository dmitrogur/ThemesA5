/* Thuraya CCCH-D10: checked GMR-1 Immediate Assignment channel description.
 * GMR-1 04.008 / ETSI TS 101 376-4-8, 10.1.18.1 and 11.5.2.5.
 * AGPL-3.0-or-later; pure header, no Osmocom dependencies.
 */
#ifndef THURAYA_GMR1_D10_ASSIGNMENT_H
#define THURAYA_GMR1_D10_ASSIGNMENT_H

#include <stdint.h>
#include <stddef.h>

enum gmr1_d10_kind {
    GMR1_D10_INVALID = 0,
    GMR1_D10_TCH3,
    GMR1_D10_TCH6,
    GMR1_D10_TCH9,
    GMR1_D10_SDCCH_RESERVED,
    GMR1_D10_UNSUPPORTED
};

struct gmr1_d10_assignment {
    unsigned arfcn;
    unsigned rx_tn, tx_tn;
    unsigned kab_location;
    unsigned channel_type;
    unsigned half_symbol;
    unsigned request_group;
    unsigned request_reference;
    unsigned request_fn_low;
    unsigned pseudo_length;
    unsigned cd_offset;
    enum gmr1_d10_kind kind;
};

static inline const char *
gmr1_d10_kind_name(enum gmr1_d10_kind kind)
{
    switch (kind) {
    case GMR1_D10_TCH3: return "TCH3";
    case GMR1_D10_TCH6: return "TCH6";
    case GMR1_D10_TCH9: return "TCH9";
    case GMR1_D10_SDCCH_RESERVED: return "SDCCH_RESERVED";
    case GMR1_D10_UNSUPPORTED: return "RESERVED_OR_UNKNOWN";
    default: return "INVALID";
    }
}

/* Return 0 on valid GMR-1 channel-description IE; negative for malformed,
 * absent (MES1 pause) or non-Immediate Assignment.
 * Note: pseudo-length is an L2 *message* boundary, not an RF frame length.
 * The second octet of the Channel Description is at index 8 when the
 * 2-byte GPS discriminator is present, or index 6 for MES1 extended access.
 * A channel may still be unsupported by the current receiver; use .kind.
 */
static inline int
gmr1_d10_parse_imm_ass(const uint8_t l2[24], struct gmr1_d10_assignment *a)
{
    unsigned pos, flags, type, end;
    if (!l2 || !a || l2[1] != 0x06 || l2[2] != 0x3f)
        return -1;
    flags = l2[3] & 3u;
    if (flags == 3u) /* Pause Timer indication, no Channel Description */
        return -2;
    pos = flags == 2u ? 6u : 8u;
    end = 1u + (l2[0] >> 2); /* 1-byte pseudo length header. */
    if (end > 24u || end < pos + 4u)
        return -3;

    a->arfcn = ((unsigned)(l2[pos+1] & 0x1f) << 6) | (l2[pos+2] >> 2);
    a->rx_tn = ((unsigned)(l2[pos] & 0x03) << 3) | (l2[pos+1] >> 5);
    a->tx_tn = ((unsigned)(l2[pos+2] & 0x03) << 3) | (l2[pos+3] >> 5);
    a->kab_location = l2[pos] >> 2;
    type = l2[pos+3] & 0x1f;
    a->channel_type = type;
    a->half_symbol = (type == 0x03 || type == 0x07 || type == 0x05);
    a->request_group = l2[4] >> 5;
    a->request_reference = l2[4] & 0x1f;
    a->request_fn_low = l2[5];
    a->pseudo_length = l2[0] >> 2;
    a->cd_offset = pos;
    switch (type) {
    case 0x01: case 0x03: a->kind = GMR1_D10_TCH3; break;
    case 0x06: case 0x07: a->kind = GMR1_D10_TCH6; break;
    case 0x04: case 0x05: a->kind = GMR1_D10_TCH9; break;
    case 0x0d: case 0x0e: case 0x0f: case 0x10:
        a->kind = GMR1_D10_SDCCH_RESERVED; break;
    default: a->kind = GMR1_D10_UNSUPPORTED; break;
    }
    if (a->arfcn < 1u || a->arfcn > 1087u ||
        a->rx_tn > 23u || a->tx_tn > 23u)
        return -4;
    if (a->kind == GMR1_D10_TCH3 &&
        !((a->kab_location >= 1u && a->kab_location <= 21u) ||
          (a->kab_location >= 32u && a->kab_location <= 47u)))
        return -5;
    return 0;
}

#endif
