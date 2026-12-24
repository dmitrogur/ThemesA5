/* Group 2 Stage 1 R4 — native M07 preflight before attempting to replace
 * an active multi-follow channel.  Keep deterministic initialization
 * failures from closing a valid active slot.  Does NOT prove call identity.
 * AGPL-3.0-or-later.
 * Requires gmr1_d10_assignment.h before inclusion.
 */
#ifndef GMR1_M07_PREFLIGHT_H
#define GMR1_M07_PREFLIGHT_H

enum gmr1_m07_preflight_status {
    GMR1_M07_PREFLIGHT_OK = 0,
    GMR1_M07_UNSUPPORTED_KIND,
    GMR1_M07_INVALID_SPS,
    GMR1_M07_HALF_SYMBOL_NEEDS_EVEN_SPS,
    GMR1_M07_PC6_TN_CROSSES_FRAME
};

static inline enum gmr1_m07_preflight_status
 gmr1_m07_preflight(const struct gmr1_d10_assignment *a, int sps)
{
    if (!a) return GMR1_M07_UNSUPPORTED_KIND;
    if (sps < 1 || sps > 16) return GMR1_M07_INVALID_SPS;
    switch (a->kind) {
    case GMR1_D10_TCH3:
    case GMR1_D10_TCH9:
        if (a->half_symbol && (sps & 1))
            return GMR1_M07_HALF_SYMBOL_NEEDS_EVEN_SPS;
        return GMR1_M07_PREFLIGHT_OK;
    case GMR1_D10_SDCCH_RESERVED:
        if (a->rx_tn > 18u) return GMR1_M07_PC6_TN_CROSSES_FRAME;
        return GMR1_M07_PREFLIGHT_OK;
    default:
        return GMR1_M07_UNSUPPORTED_KIND;
    }
}

static inline const char *
 gmr1_m07_preflight_name(enum gmr1_m07_preflight_status s)
{
    switch(s) {
    case GMR1_M07_PREFLIGHT_OK: return "OK";
    case GMR1_M07_UNSUPPORTED_KIND: return "UNSUPPORTED_KIND";
    case GMR1_M07_INVALID_SPS: return "INVALID_SPS";
    case GMR1_M07_HALF_SYMBOL_NEEDS_EVEN_SPS: return "HALF_SYMBOL_NEEDS_EVEN_SPS";
    case GMR1_M07_PC6_TN_CROSSES_FRAME: return "PC6_TN_CROSSES_FRAME";
    default: return "UNKNOWN";
    }
}
#endif
