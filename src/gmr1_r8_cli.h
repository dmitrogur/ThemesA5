/* R8 CLI compatibility: explicit per-context FCCH replaces the legacy
 * single selected --ccch-d5-follow-hyp only for native R8 Multi-BCCH.
 * Existing single-BCCH R20 parity requirements remain unchanged.
 * AGPL-3.0-or-later.
 */
#ifndef GMR1_R8_CLI_H
#define GMR1_R8_CLI_H
static inline int gmr1_r8_parity_cli_valid(int multi_follow,
                                           int d11_voice,
                                           unsigned legacy_selected_fcch,
                                           unsigned r8_context_count)
{
    return multi_follow && d11_voice &&
           (legacy_selected_fcch != 0 || r8_context_count != 0);
}
#endif
