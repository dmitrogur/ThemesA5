/* R21.2: opt-in TCH3 hypothesis arbitration. GNU AGPLv3-or-later.
 * Standalone algorithmic helper, no Osmocom dependencies.
 * With D18 parity and no rescue the legacy direct path is preserved.
 * Rescue uses the existing 4-FN FACCH CRC veto and 16-FN holdback.
 * This can yield more *candidate* AMBE, NOT verified speech. */
#ifndef GMR1_R212_TCH3_H
#define GMR1_R212_TCH3_H
static inline int r212_tch3_holdback(int multi_session, int d18_parity, int rescue)
{
    return !!multi_session && (!d18_parity || !!rescue);
}
#endif
