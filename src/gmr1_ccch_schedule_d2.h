/* Thuraya CCCH-D2: standards-based SI1 Segment 2A bis decoding and scheduling.
 * Copyright (C) 2026. Diagnostic additions to osmo-gmr (AGPL-3.0-or-later).
 *
 * Include AFTER struct chan_desc is fully defined, BEFORE rx_bcch().
 * See ETSI TS 101 376-5-2 V1.2.1, 8.6.1--8.6.3, tables 8.7--8.11;
 * SI1 CSN.1 layout cross-checked against Wireshark packet-gmr1_bcch.c.
 *
 * Only CRC-confirmed SI1 is accepted. We DO NOT treat reserved PCH/BACH
 * as proof of an actual burst. AGCH is allowed even in reserved resources
 * when there is no PCH/BACH message (ETSI 8.6.3).
 */
#ifndef THURAYA_GMR1_CCCH_SCHEDULE_D2_H
#define THURAYA_GMR1_CCCH_SCHEDULE_D2_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

struct ccch_d2_si_config {
	unsigned pch_config;
	unsigned bach_config;
	unsigned sirfn_delay;
	unsigned bcch_stn;
};

/* CSN.1 is MSB-first. No dependency on any external CSN.1 library. */
static unsigned
ccch_d2_bits(const uint8_t *b, unsigned start, unsigned length)
{
	unsigned v = 0, k;
	for (k = 0; k < length; k++)
		v = (v << 1) | ((b[(start+k) / 8] >> (7-((start+k) % 8))) & 1);
	return v;
}

/* SI1 Block Header: 8 bits; Segment1A: 64 bits; Segment2Abis: 2+4+3
 * label/version bits followed by 25 SyncInfo, 5 SelectionCriterion,
 * 4 MiscInfo and 20 LAInfo bits.
 * Bit positions: SA_SIRFN_DELAY=81, SA_BCCH_STN=85,
 * SA_PCH_CONFIG=115, SA_BACH_CONFIG=117.
 * Return 1 on valid SI1 Segment2Abis, 0 on other segments, -1 for
 * a malformed/unsupported configuration. Caller MUST verify BCCH CRC=0.
 */
static int
ccch_d2_parse_si1_seg2abis(const uint8_t l2[24],
                           struct ccch_d2_si_config *cfg)
{
	if ((l2[0] & 0xf8) != 0x08 || (l2[9] & 0xfc) != 0x80)
		return 0;
	/* Explicitly check class 2, segment A; the low 2 bits of l2[9]
	 * belong to the 3-bit Class_4_version value. */
	if (ccch_d2_bits(l2, 72, 2) != 2 || ccch_d2_bits(l2, 74, 4) != 0)
		return -1;
	cfg->sirfn_delay = ccch_d2_bits(l2, 81, 4);
	cfg->bcch_stn    = ccch_d2_bits(l2, 85, 5);
	cfg->pch_config  = ccch_d2_bits(l2, 115, 2);
	cfg->bach_config = ccch_d2_bits(l2, 117, 8);
	if (cfg->pch_config == 0 || cfg->bcch_stn >= 24)
		return -1;
	return 1;
}

/* Table 8.11, indexed by SIRFN 0--63; -1 means not a BACH opportunity.
 * Group 5 is unreserved when SA_BACH_CONFIG bit5 is clear. */
static const signed char ccch_d2_bach_group[64] = {
	/*  0..15 */ -1, 0,-1, 4,-1, 0, 1, 5,-1, 2,-1, 6,-1, 7, 3, 4,
	/* 16..31 */ -1, 0,-1, 4,-1, 1, 1, 5,-1, 2,-1, 6,-1, 7, 3, 5,
	/* 32..47 */ -1, 0,-1, 4,-1, 2, 1, 5,-1, 2,-1, 6,-1, 7, 3, 6,
	/* 48..63 */ -1, 0,-1, 4,-1, 3, 1, 5,-1, 2,-1, 6,-1, 7, 3, 7,
};

/* Fixed channels, reserved groups, and otherwise available AGCH resources.
 * The label is a scheduling prediction, NOT a decoded burst type.
 */
static const char *
ccch_d2_schedule_name(int sirfn, int config_valid,
                      unsigned pch, unsigned bach,
                      char *buffer, size_t size)
{
	int group;
	if (!config_valid)
		return "SI_CONFIG_UNKNOWN";
	if ((sirfn & 7) == 0)
		return "FIXED_FCCH_CICH";
	if ((sirfn & 7) == 2)
		return "FIXED_BCCH";
	if ((sirfn & 15) == 4)
		return (pch & 1) ? "PCH0_OR_AGCH_OR_IDLE" : "AGCH_OR_IDLE";
	if ((sirfn & 15) == 12)
		return (pch & 2) ? "PCH1_OR_AGCH_OR_IDLE" : "AGCH_OR_IDLE";
	group = ccch_d2_bach_group[sirfn & 63];
	if (group >= 0) {
		snprintf(buffer, size, "BACH%d_%s", group,
		         (bach & (1u << group)) ? "OR_AGCH_OR_IDLE" : "UNRESERVED_AGCH_OR_IDLE");
		return buffer;
	}
	return "AGCH_OR_IDLE";
}

static int
ccch_d2_is_reserved_pch(int sirfn, int config_valid, unsigned pch)
{
	if (!config_valid)
		return 0;
	if ((sirfn & 15) == 4)
		return (pch & 1) != 0;
	if ((sirfn & 15) == 12)
		return (pch & 2) != 0;
	return 0;
}

/* Update only from a confirmed CRC-OK SI1/2Abis. */
static void
ccch_d2_update_from_bcch(struct chan_desc *cd, const uint8_t l2[24])
{
	struct ccch_d2_si_config cfg;
	int rc = ccch_d2_parse_si1_seg2abis(l2, &cfg);
	if (rc == 0)
		return;
	if (rc < 0) {
		fprintf(stderr, "[CCCH-D2] malformed SI1 Segment2Abis ignored (CRC_OK)\n");
		return;
	}
	if (!cd->ccch_d2_conf_valid ||
	    cd->ccch_d2_pch != cfg.pch_config ||
	    cd->ccch_d2_bach != cfg.bach_config ||
	    cd->ccch_d2_si_stn != cfg.bcch_stn ||
	    cd->ccch_d2_si_delay != cfg.sirfn_delay) {
		if (cd->ccch_csv) fprintf(stderr,
		        "[CCCH-D2] SI1_2Abis fcch_align=%d fn=%d pch=0x%X bach=0x%02X stn=%u sirfn_delay=%u%s\n",
		        cd->ccch_hyp_align, cd->fn, cfg.pch_config, cfg.bach_config,
		        cfg.bcch_stn, cfg.sirfn_delay,
		        cd->ccch_d2_conf_valid ? " CONFIG_CHANGED" : "");
		cd->ccch_d2_config_updates++;
	}
	cd->ccch_d2_conf_valid = 1;
	cd->ccch_d2_pch = cfg.pch_config;
	cd->ccch_d2_bach = cfg.bach_config;
	cd->ccch_d2_si_stn = cfg.bcch_stn;
	cd->ccch_d2_si_delay = cfg.sirfn_delay;
}

#endif /* THURAYA_GMR1_CCCH_SCHEDULE_D2_H */
