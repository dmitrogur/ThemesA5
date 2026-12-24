/* R20 RC11: selected D18-compatible voice path for multi-follow clones.
 * In parity mode: identical strong-burst classifier to D18, legacy Speech
 * demod, direct D11 AMBE output, no extra RC8/RC9/RC10 candidate staging.
 * No change to TCH9/CSD or SDCCH/SMS paths. Candidate data is not
 * verified cleartext when Kc or cipher state is unknown.
 * GNU AGPLv3-or-later.
 */
#ifndef GMR1_R20_RC11_PARITY_H
#define GMR1_R20_RC11_PARITY_H
static inline int r20_rc11_use_experimental_queue(int multi_session,
                                                   int d18_parity)
{
    return multi_session && !d18_parity;
}
static inline int r20_rc11_accept_selected_hypothesis(int multi_follow,
                                                       int d18_parity,
                                                       unsigned selected,
                                                       unsigned actual)
{
    return !multi_follow || !d18_parity ||
        (selected && selected == actual);
}
#endif
