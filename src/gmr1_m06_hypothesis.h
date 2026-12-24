/* Group 2 Stage 1 R4 — native M06 evidence boundary.
 * A BCCH CRC, decoded SI and a physically confirmed CCCH/D4 are distinct
 * observations.  This local per-FCCH state must not be used to infer a beam,
 * a call, or a globally optimal FCCH hypothesis.  AGPL-3.0-or-later.
 */
#ifndef GMR1_M06_HYPOTHESIS_H
#define GMR1_M06_HYPOTHESIS_H

enum gmr1_m06_status {
    GMR1_M06_NO_BCCH_CRC = 0,
    GMR1_M06_BCCH_CRC_ONLY,
    GMR1_M06_BCCH_SI_NO_D4,
    GMR1_M06_BCCH_SI_D4_CONFIRMED
};

static inline enum gmr1_m06_status
 gmr1_m06_assess(unsigned bcch_crc_ok, int si_ready,
                 unsigned ccch_d4_confirmed)
{
    if (!bcch_crc_ok) return GMR1_M06_NO_BCCH_CRC;
    if (!si_ready) return GMR1_M06_BCCH_CRC_ONLY;
    if (!ccch_d4_confirmed) return GMR1_M06_BCCH_SI_NO_D4;
    return GMR1_M06_BCCH_SI_D4_CONFIRMED;
}

static inline const char *
 gmr1_m06_status_name(enum gmr1_m06_status status)
{
    switch (status) {
    case GMR1_M06_NO_BCCH_CRC: return "NO_BCCH_CRC";
    case GMR1_M06_BCCH_CRC_ONLY: return "BCCH_CRC_ONLY";
    case GMR1_M06_BCCH_SI_NO_D4: return "BCCH_SI_NO_D4";
    case GMR1_M06_BCCH_SI_D4_CONFIRMED: return "BCCH_SI_D4_CONFIRMED";
    default: return "UNKNOWN";
    }
}

/* R5: D5's ccch_d4_confirmed counts all CRC-valid observations in
 * each FCCH context, INCLUDING catalogued copies of another hypothesis.
 * ccch_d4_gsmtap counts first-observed PHYSICAL events in this processing
 * order, since D5 does not dispatch suppressed copies.  This is NOT a
 * ranking of FCCH quality: a later hypothesis may have zero first-observed
 * events while still decoding the same valid frames.  It is an attribution
 * metric, not an independent truth/source or beam identity metric.
 */
enum gmr1_m06_physical_status {
    GMR1_M06_PHYS_NO_BCCH_CRC=0,
    GMR1_M06_PHYS_BCCH_CRC_ONLY,
    GMR1_M06_PHYS_BCCH_SI_NO_D4,
    GMR1_M06_PHYS_BCCH_SI_D4_DUPLICATE_ONLY,
    GMR1_M06_PHYS_BCCH_SI_D4_FIRST_OBSERVED
};
static inline enum gmr1_m06_physical_status
 gmr1_m06_assess_physical(unsigned bcch_crc_ok, int si_ready,
                         unsigned d4_raw, unsigned d4_first_observed)
{
    if (!bcch_crc_ok) return GMR1_M06_PHYS_NO_BCCH_CRC;
    if (!si_ready) return GMR1_M06_PHYS_BCCH_CRC_ONLY;
    if (!d4_raw) return GMR1_M06_PHYS_BCCH_SI_NO_D4;
    if (!d4_first_observed) return GMR1_M06_PHYS_BCCH_SI_D4_DUPLICATE_ONLY;
    return GMR1_M06_PHYS_BCCH_SI_D4_FIRST_OBSERVED;
}
static inline const char *
 gmr1_m06_physical_status_name(enum gmr1_m06_physical_status s)
{
    switch (s) {
    case GMR1_M06_PHYS_NO_BCCH_CRC: return "NO_BCCH_CRC";
    case GMR1_M06_PHYS_BCCH_CRC_ONLY: return "BCCH_CRC_ONLY";
    case GMR1_M06_PHYS_BCCH_SI_NO_D4: return "BCCH_SI_NO_D4";
    case GMR1_M06_PHYS_BCCH_SI_D4_DUPLICATE_ONLY: return "BCCH_SI_D4_DUPLICATE_ONLY";
    case GMR1_M06_PHYS_BCCH_SI_D4_FIRST_OBSERVED: return "BCCH_SI_D4_FIRST_OBSERVED";
    default: return "UNKNOWN";
    }
}

/* This is a safety gate for starting dedicated Follow, not an automatic
 * FCCH ranking rule.  A genuine BCCH may have zero D4 events on this IQ.
 */
static inline int
 gmr1_m06_can_follow(enum gmr1_m06_status status)
{
    return status == GMR1_M06_BCCH_SI_D4_CONFIRMED;
}
#endif
