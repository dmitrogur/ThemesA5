/* Thuraya GMR-1 CCCH diagnostic module, revision CCCH-D6 (on D5).
 * Included ONCE from gmr1_rx.c after rx_bcch().
 * The normal receive path and its accepted channel/assignment behavior remain
 * unchanged without --ccch-diag-csv/--ccch-scan-stn/--ccch-force-demod.
 * ETSI TS 101 376-5-2 (GMR-1 05.002), 8.6.2.1: PCH candidate positions.
 */

static const char *
ccch_diag_role(int sirfn, int si_ready)
{
	/* These are OPPORTUNITIES, not proof that a PCH burst exists. */
	if (!si_ready)
		return "SI_UNKNOWN";
	if ((sirfn & 15) == 4)
		return "PCH0_OPTION";
	if ((sirfn & 15) == 12)
		return "PCH1_OPTION";
	return "AGCH_BACH_IDLE";
}

/* Diagnostic only.  Coherently correlate each DC6 training chunk, then
 * combine the three chunk magnitudes.  The per-chunk magnitude avoids
 * assuming a single unknown carrier phase across all chunks.  The result is
 * a NORMALIZED training resemblance [0..1], NOT calibrated SNR and NOT a
 * standalone proof that DC6 is present.  Never use it as a hard gate.
 *
 * gmr1_pi4cxpsk_demod() pre-rotates by -(freq_err + mod.rotation)/sps;
 * this calculation matches that convention.  TOA is in input samples.
 */
static float
ccch_diag_sync_score_for(const struct chan_desc *cd,
                            const struct osmo_cxvec *win, float toa,
                            int sync_id, const struct gmr1_pi4cxpsk_burst *bt)
{
	const struct gmr1_pi4cxpsk_sync *chunk;
	float weighted = 0.0f;
	int total = 0;
	int ofs;

	if (!isfinite(toa) || sync_id < 0 || sync_id >= GMR1_MAX_SYNC || !bt->sync[sync_id])
		return NAN;
	ofs = (int)lroundf(toa);

	for (chunk = bt->sync[sync_id]; chunk && chunk->pos >= 0; chunk++) {
		float complex acc = 0.0f;
		float energy = 0.0f;
		int i;
		for (i = 0; i < chunk->len; i++) {
			int sym = chunk->pos + i;
			int idx = ofs + sym * cd->sps;
			float angle;
			float complex z, ref;
			if (idx < 0 || idx >= win->len)
				return NAN;
			angle = -(cd->freq_err + bt->mod->rotation) * (float)sym;
			z = win->data[idx] * (cosf(angle) + I * sinf(angle));
			ref = bt->mod->syms[chunk->syms[i]].mod_val;
			acc += z * conjf(ref);
			energy += crealf(z * conjf(z));
		}
		if (energy > 0.0f) {
			weighted += (cabsf(acc) / sqrtf(energy * (float)chunk->len)) *
			            (float)chunk->len;
			total += chunk->len;
		}
	}
	return total ? fminf(weighted / (float)total, 1.0f) : NAN;
}


/* D3 physical diagnostics are observational.  A 2-slot-like power envelope
 * is not proof of a BACH 6PSK signal; an apparent DC6 training sequence
 * is not proof until the CCCH decoder returns CRC=0. */
static void
ccch_d3_reset(struct chan_desc *cd)
{
    cd->ccch_d3_slot_csv[0]='\0';
    cd->ccch_d3_occupied=-1;
    cd->ccch_d3_shape="ENVELOPE_UNKNOWN";
    cd->ccch_d3_bcch_score=NAN;
    cd->ccch_d3_sync_delta=NAN;
    cd->ccch_d3_retry_trials=0;
    cd->ccch_d3_retry_delta_hz=NAN;
    cd->ccch_d3_hint="NO_MEASUREMENT";
    cd->ccch_d3_retry_payload[0]='\0';
    cd->ccch_d4_action="OFF";
    cd->ccch_d4_match=0;
    cd->ccch_d4_candidate_followed=0;
    cd->ccch_d5_event_id=0;
    cd->ccch_d5_event_state="OFF";
    cd->ccch_d5_sample=-1;
    cd->ccch_d5_first_hyp=-1;
    cd->ccch_d5_copies=0;
}

/* Bounded alternative carrier hypotheses: after a failed NORMAL DC6 CRC,
 * never change a TCH assignment or emit GSMTAP on the strength of a retry.
 * A CRC-OK alternative is retained as a DIAGNOSTIC CANDIDATE ONLY. */
static int
ccch_d3_retry_dc6(struct chan_desc *cd, struct osmo_cxvec *burst,
                  float score, float bcch_score, int shape_ok)
{
    static const float offsets_hz[] = {100.f,-100.f,300.f,-300.f,600.f,-600.f};
    const float pi=3.14159265358979323846f;
    unsigned j;
    sbit_t bits[432];
    uint8_t l2[24];
    int conv, rv, sync_id;
    float toa, residual;

    if (!cd->ccch_d3_retry || !cd->ccch_csv || !shape_ok ||
        !isfinite(score) || score < 0.72f ||
        (isfinite(bcch_score) && bcch_score > score + 0.05f) ||
        cd->ccch_d3_retry_used >= cd->ccch_d3_retry_limit)
        return 0;

    cd->ccch_d3_retry_used++;
    for (j=0;j<sizeof(offsets_hz)/sizeof(offsets_hz[0]);j++) {
        float offset_rad = (2.f*pi*offsets_hz[j])/GMR1_SYM_RATE;
        rv=gmr1_pi4cxpsk_demod(&gmr1_dc6_burst,burst,cd->sps,
                               -cd->freq_err + offset_rad,
                               bits,&sync_id,&toa,&residual);
        cd->ccch_d3_retry_trials++;
        cd->ccch_d3_retry_total++;
        if(rv) continue;
        conv=0;
        if (gmr1_ccch_decode(l2,bits,&conv)==0) {
            int k;
            for(k=0;k<24;k++)
                snprintf(cd->ccch_d3_retry_payload+2*k,3,"%02x",l2[k]);
            cd->ccch_d3_retry_delta_hz=offsets_hz[j];
            cd->ccch_d3_retry_hits++;
            return 1;
        }
    }
    return 0;
}

static const char *
ccch_d3_physical_hint(float dc6, float bcch,
                      const struct ccch_d3_envelope *env, int crc_ok)
{
    if(crc_ok) return "DC6_CRC_OK";
    if(!env->valid) return "UNKNOWN_WINDOW";
    if(env->occupied<=2) return "SHORT_2SLOT_LIKE_NOT_BACH_PROOF";
    if(isfinite(bcch) && isfinite(dc6) && bcch>dc6+0.12f)
        return "BCCH_TRAINING_LIKE_NOT_PROOF";
    if(env->occupied>=5 && isfinite(dc6) && dc6>=0.75f &&
       (!isfinite(bcch) || dc6>=bcch))
        return "DC6_TRAINING_LIKE_CRC_FAILED";
    return "UNCONFIRMED_BURST_TYPE";
}

/* D4: Only CRC-confirmed and physically plausible DC6 may produce an
 * automatic GSMTAP message or TCH3 transition. The message is sent from
 * this per-FCCH context, never from the global primary FCCH context.
 * No session follows unless the explicit --tch-arfcn matches the ARFCN
 * encoded in Immediate Assignment AND a TCH IQ source was supplied.
 * Wave1's rx_tch3_init() provides a second independent RF guard. */
static void
ccch_d4_dispatch(struct chan_desc *cd, int stn, const uint8_t l2[24],
                 float energy_reference)
{
    int assigned_arfcn;
    if (stn < 0 || stn >= CCCH_D4_STNS) return;
    cd->ccch_d4_hits[stn]++;
    cd->ccch_d4_last_fn[stn] = (unsigned)cd->fn;
    cd->ccch_d4_confirmed++;
    cd->ccch_d4_action = "CRC_OK_CONFIRMED_GSMTAP";

    _gsmtap_sendmsg(g_gti, gmr1_gsmtap_makemsg(
        GSMTAP_GMR1_CCCH, cd->bcch_arfcn, cd->fn, stn, l2, 24));
    cd->ccch_d4_gsmtap++;
    fprintf(stderr,
        "[CCCH-D4] CONFIRMED fcch_align=%d fn=%d sirfn=%d stn=%d hits=%u\n",
        cd->ccch_hyp_align, cd->fn, cd->ccch_sirfn, stn,
        cd->ccch_d4_hits[stn]);
    if (!ccch_is_imm_ass(l2)) return;

    cd->ccch_d4_imm_ass++;
    if (cd->d10_enable) {
        if (ccch_d10_follow_assignment(cd, stn, l2, energy_reference))
            cd->ccch_d4_action = "D10_DEDICATED_CHANNEL_ARMED";
        else
            cd->ccch_d4_action = "D10_FOLLOW_SKIPPED";
        return;
    }
    /* Legacy D4/D9 mode, now with checked channel type to avoid routing
     * TCH9, TCH6 or reserved SDCCH assignments through the TCH3 decoder. */
    assigned_arfcn = ((l2[9] & 0x1f) << 6) | (l2[10] >> 2);
    if (!cd->tch || !cd->tch_arfcn ||
        (unsigned)assigned_arfcn != (unsigned)cd->tch_arfcn) {
        cd->ccch_d4_action = "IMM_ASS_RECORDED_TCH_IQ_UNMATCHED";
        fprintf(stderr,
            "[CCCH-D4] IMM_ASS fn=%d stn=%d assigned_arfcn=%d"
            " TCH_IQ_NOT_MATCHED (no automatic TCH)\n",
            cd->fn, stn, assigned_arfcn);
        return;
    }
    if (cd->ccch_d5_auto &&
        (!cd->ccch_d5_follow_hyp ||
         cd->ccch_d5_follow_hyp != (unsigned)cd->ccch_hyp_align)) {
        cd->ccch_d4_action="IMM_ASS_D5_FCCH_NOT_SELECTED_NO_TCH";
        fprintf(stderr,
            "[CCCH-D5] IMM_ASS fn=%d stn=%d: TCH_FOLLOW_BLOCKED"
            " (select --ccch-d5-follow-hyp %d if IQ source confirmed)\n",
            cd->fn, stn, cd->ccch_hyp_align);
        return;
    }
    if (!rx_tch3_init(cd, l2, energy_reference)) {
        cd->ccch_d4_action="IMM_ASS_NOT_TCH3_OR_INVALID";
        return;
    }
    cd->ccch_d4_followed++;
    cd->ccch_d4_candidate_followed = 1;
    cd->ccch_d4_action = "IMM_ASS_TCH3_FOLLOW";
    fprintf(stderr,
        "[CCCH-D4] TCH3_FOLLOW fcch_align=%d fn=%d stn=%d arfcn=%d\n",
        cd->ccch_hyp_align, cd->fn, stn, assigned_arfcn);
}

/* D5: de-duplicate one PHYSICAL burst across competing FCCH timing hypotheses.
 * Keep all separate transmissions, even when their L2 payloads are equal.
 * Never call TCH/GSMap twice for the same physical burst. */
static void
ccch_d5_dispatch(struct chan_desc *cd, int stn, const uint8_t l2[24],
                 float score, float energy_reference)
{
    unsigned id=0, owner=0, copies=0;
    int result;
    if (!cd->ccch_d5_auto) {
        ccch_d4_dispatch(cd, stn, l2, energy_reference);
        return;
    }
    result=ccch_d5_register(cd, stn, l2, score, &id, &owner, &copies);
    cd->ccch_d5_event_id=id;
    cd->ccch_d5_first_hyp= result < 0 ? -1 : (int)owner;
    cd->ccch_d5_copies=copies;
    if (result == 1) {
        cd->ccch_d5_event_state="UNIQUE_PHYSICAL";
        ccch_d4_dispatch(cd, stn, l2, energy_reference);
        fprintf(stderr,
            "[CCCH-D5] NEW id=%u sample=%lld fn=%d stn=%d first_hyp=%d\n",
            id, cd->ccch_d5_sample, cd->fn, stn, cd->ccch_hyp_align);
    } else if (result == 0) {
        cd->ccch_d5_event_state="CROSS_HYP_DUPLICATE";
        cd->ccch_d4_action="D5_DUPLICATE_SUPPRESSED";
        ccch_d5_note_duplicate(cd, stn, l2);
        /* The event was first observed on another FCCH hypothesis. Only
         * the explicitly selected hypothesis may start a dedicated session;
         * do NOT retransmit a duplicate GSMTAP CCCH packet. */
        if (cd->d10_enable && ccch_is_imm_ass(l2) &&
            cd->ccch_d5_follow_hyp == (unsigned)cd->ccch_hyp_align &&
            ccch_d10_follow_assignment(cd, stn, l2, energy_reference)) {
            cd->ccch_d4_action = "D10_SELECTED_HYP_DUPLICATE_ARMED";
            fprintf(stderr,
                "[CCCH-D10] SELECTED_DUPLICATE_ARMED id=%u fn=%d hyp=%d\n",
                id, cd->fn, cd->ccch_hyp_align);
        }
        fprintf(stderr,
            "[CCCH-D5] DUPLICATE id=%u sample=%lld fn=%d stn=%d"
            " current_hyp=%d first_hyp=%u copies=%u (NO_GSMTAP_NO_TCH)\n",
            id, cd->ccch_d5_sample, cd->fn, stn,
            cd->ccch_hyp_align, owner, copies);
    } else {
        cd->ccch_d5_event_state="CATALOG_ERROR_OBSERVATIONAL";
        cd->ccch_d4_action="D5_CATALOG_ERROR_NO_AUTO_ACTION";
        fprintf(stderr,
            "[CCCH-D5] CATALOG_ERROR fn=%d stn=%d:"
            " no automatic side effects\n", cd->fn, stn);
    }
}

static void
ccch_diag_csv_row(struct chan_desc *cd, int stn, int swept,
                  float energy_db, float threshold_db, float toa,
                  float residual_hz, float sync_score, float soft_mean,
                  int crc, int conv, const char *status, const uint8_t *l2)
{
	char hex[49] = "";
	char d2_role[64];
	const char *schedule;
	unsigned i;
	if (!cd->ccch_csv)
		return;
    /* D8 fast mode suppresses only uninformative diagnostic rows.
     * Never suppress CRC_OK, WINDOW_OOB, or DEMOD_ERROR. */
    if (cd->ccch_d8_fast &&
        (!strcmp(status, "BELOW_ENERGY") || !strcmp(status, "CRC_FAIL"))) {
        cd->ccch_d8_csv_suppressed++;
        return;
    }
	if (l2) {
		for (i = 0; i < 24; i++)
			snprintf(hex + 2*i, 3, "%02x", l2[i]);
	}
	schedule = ccch_d2_schedule_name(cd->ccch_sirfn, cd->ccch_d2_conf_valid,
	                                 cd->ccch_d2_pch, cd->ccch_d2_bach,
	                                 d2_role, sizeof(d2_role));
	fprintf(cd->ccch_csv,
	        "DC6,%d,%u,%d,%d,%d,%s,%d,%.3f,%.3f,%.3f,%.3f,%.5f,%.3f,%d,%d,%s,%s,%s,%d,%d,%d,%s,%d,%s,%.5f,%.5f,%u,%.1f,%s,%s,%d,%s,%u,%u,%d,%u,%s,%lld,%d,%u,%u\n",
	        cd->ccch_hyp_align, (unsigned)cd->bcch_arfcn,
	        cd->fn, cd->ccch_sirfn, stn, ccch_diag_role(cd->ccch_sirfn, cd->ccch_si_ready),
	        swept, energy_db, threshold_db, toa, residual_hz,
	        sync_score, soft_mean, crc, conv, status, hex, schedule,
	        cd->ccch_d2_conf_valid ? (int)cd->ccch_d2_pch : -1,
	        cd->ccch_d2_conf_valid ? (int)cd->ccch_d2_bach : -1,
	        cd->ccch_d2_sync_id,
	        cd->ccch_d3_slot_csv, cd->ccch_d3_occupied,
	        cd->ccch_d3_shape, cd->ccch_d3_bcch_score,
	        cd->ccch_d3_sync_delta, cd->ccch_d3_retry_trials,
	        cd->ccch_d3_retry_delta_hz, cd->ccch_d3_hint,
	        cd->ccch_d3_retry_payload,
                cd->ccch_d4_match, cd->ccch_d4_action,
                stn >= 0 && stn < CCCH_D4_STNS ? cd->ccch_d4_hits[stn] : 0u,
                cd->ccch_d4_confirmed, cd->ccch_d4_candidate_followed,
                cd->ccch_d5_event_id, cd->ccch_d5_event_state,
                cd->ccch_d5_sample, cd->ccch_d5_first_hyp,
                cd->ccch_d5_copies, cd->ccch_d5_fast_fail);
}

/* D1-D3 sweeps are observational. Only D4 auto may dispatch a swept
 * CRC-OK block after physical validation and RF-source checks. */
static int
ccch_diag_rx_at_stn(struct chan_desc *cd, float min_energy,
                     int stn, int swept)
{
	struct osmo_cxvec _burst, *burst = &_burst;
	sbit_t ebits[432];
	uint8_t l2[24];
	int rv, crc, conv, e_toa, sync_id = -1;
	float toa = NAN, residual = NAN;
	float energy, energy_db, threshold_db;
	float sync_score = NAN, soft_mean = NAN;
	unsigned int i;
    struct ccch_d3_envelope env;
    float bcch_score=NAN;
    int retry_found=0;
    struct ccch_d8_tick d8_tick = ccch_d8_start(cd);

    ccch_d3_reset(cd);
    if (cd->ccch_d5_auto) {
        cd->ccch_d5_sample=(long long)ccch_d5_sample_pos(cd,stn);
    }
	cd->ccch_d2_sync_id = -1;
	e_toa = burst_map(burst, cd, &gmr1_dc6_burst, stn,
	                  10 * cd->sps, 0);
    ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_MAP);
	if (e_toa < 0) {
		ccch_diag_csv_row(cd, stn, swept, NAN, NAN, NAN,
		                  NAN, NAN, NAN, -1, -1, "WINDOW_OOB", NULL);
        ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_REPORT);
		return swept ? 0 : e_toa;
	}

	energy = burst_energy(burst);
    if (cd->ccch_d4_auto && swept) {
        cd->ccch_d4_trials++;
    }
    /* Full CSV must retain exact D7 floating-point formatting. In FAST
     * mode, calculate dB only for retained CRC_OK or DEMOD_ERROR rows. */
    energy_db = threshold_db = NAN;
    if (!cd->ccch_d8_fast) {
        energy_db = 10.0f * log10f(fmaxf(energy, 1.0e-30f));
        threshold_db = 10.0f * log10f(fmaxf(min_energy, 1.0e-30f));
    }
    ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_ENERGY);
	if (energy < min_energy && !cd->ccch_force_demod) {
		if (!swept)
			cd->ccch_diag_skipped++;
		cd->ccch_d3_hint = "BELOW_ENERGY";
		ccch_diag_csv_row(cd, stn, swept, energy_db, threshold_db,
		                  NAN, NAN, NAN, NAN, -1, -1, "BELOW_ENERGY", NULL);
        ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_REPORT);
		return 0;
	}

	if (!swept)
		fprintf(stderr, "[.]   CCCH\n");
    cd->ccch_d9_current_stn = stn;
    rv = ccch_d9_demod(cd, burst, ebits, &sync_id, &toa, &residual);
    ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_DEMOD);
	if (rv) {
		if (!swept)
			cd->ccch_diag_demod_fail++;
        if (cd->ccch_d8_fast && cd->ccch_csv) {
            energy_db = 10.0f * log10f(fmaxf(energy, 1.0e-30f));
            threshold_db = 10.0f * log10f(fmaxf(min_energy, 1.0e-30f));
        }
		ccch_diag_csv_row(cd, stn, swept, energy_db, threshold_db,
		                  toa, NAN, NAN, NAN, -1, -1, "DEMOD_ERROR", NULL);
        ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_REPORT);
		return swept ? 0 : rv;
	}

	cd->ccch_d2_sync_id = sync_id;
    /* The demodulator and CRC run on EVERY D4-eligible window. D5 only
     * postpones expensive *diagnostic* metrics until CRC passes. Thus
     * it cannot suppress a single-shot DC6 based on an energy envelope.
     * Full D3 behavior returns with --ccch-d5-full-diag or D3 retries. */
    /* D7: exact-softbit cache. Unlike D6 Balanced, this leaves all 24
     * STNs eligible on every frame. Each cache hit returns exactly the
     * original stateless FEC/CRC result, not an approximate hypothesis. */
    crc = cd->ccch_d7_full_cache
        ? ccch_d7_decode(l2, ebits, &conv)
        : gmr1_ccch_decode(l2, ebits, &conv);
    ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_FEC);
    if (cd->ccch_csv || cd->ccch_d4_auto) {
        if (!cd->ccch_d5_auto || cd->ccch_d5_full_diag ||
            cd->ccch_d3_retry || !crc) {
            float sum_abs = 0.0f;
            for (i = 0; i < sizeof(ebits) / sizeof(ebits[0]); i++)
                sum_abs += (float)abs((int)ebits[i]);
            soft_mean = sum_abs / (float)(sizeof(ebits)/sizeof(ebits[0]));
            sync_score=ccch_diag_sync_score_for(cd,burst,toa,sync_id,
                                                 &gmr1_dc6_burst);
            bcch_score=ccch_diag_sync_score_for(cd,burst,toa,0,
                                                 &gmr1_bcch_burst);
            ccch_d3_envelope(burst,cd->sps,toa,&env);
            cd->ccch_d3_occupied=env.valid ? env.occupied : -1;
            cd->ccch_d3_shape=ccch_d3_shape(&env);
            ccch_d3_slot_csv(cd->ccch_d3_slot_csv,
                             sizeof(cd->ccch_d3_slot_csv),&env);
            cd->ccch_d3_bcch_score=bcch_score;
            cd->ccch_d3_sync_delta=sync_score-bcch_score;
            cd->ccch_d3_hint=ccch_d3_physical_hint(sync_score,bcch_score,
                                                   &env,crc==0);
            if (crc) {
                retry_found=ccch_d3_retry_dc6(cd,burst,sync_score,bcch_score,
                                               env.valid && env.occupied>=5);
                if (retry_found) {
                    cd->ccch_d3_hint="RETRY_CRC_OK_OBSERVATIONAL_ONLY";
                    fprintf(stderr,
                      "[CCCH-D3] RETRY_CRC_OK_OBSERVATIONAL fn=%d sirfn=%d stn=%d swept=%d delta_hz=%.0f (NO_ASSIGNMENT)\n",
                      cd->fn,cd->ccch_sirfn,stn,swept,cd->ccch_d3_retry_delta_hz);
                }
            }
        } else {
            cd->ccch_d5_fast_fail++;
            ccch_d5_skipped_metrics++;
            cd->ccch_d3_hint="D5_FAST_CRC_FAIL_NO_EXTRA_METRICS";
            cd->ccch_d5_event_state="CRC_FAIL_FAST";
        }
    }
	if (!swept)
		fprintf(stderr, "crc=%d, conv=%d\n", crc, conv);
	if (swept) {
		cd->ccch_diag_scan_attempts++;
		if (!crc) {
			cd->ccch_diag_scan_ok++;
			fprintf(stderr,
			        "[CCCH-DIAG] SWEEP_CRC_OK fn=%d sirfn=%d stn=%d (%s)\n",
			        cd->fn, cd->ccch_sirfn, stn,
                        cd->ccch_d4_auto ? "D4 validation follows" : "no session switch");
		}
	} else {
		cd->ccch_diag_attempts++;
		if (!crc) cd->ccch_diag_ok++;
		else      cd->ccch_diag_crc_fail++;
	}
    if (cd->ccch_d4_auto && swept && !crc) {
        cd->ccch_d4_match = ccch_d4_confirm(crc, sync_score,
            bcch_score, cd->ccch_d3_occupied, cd->ccch_d4_min_score);
        if (cd->ccch_d4_match)
            ccch_d5_dispatch(cd, stn, l2, sync_score, min_energy);
        else {
            cd->ccch_d4_rejected_crc++;
            cd->ccch_d4_action = "CRC_OK_UNCONFIRMED_PHY";
            fprintf(stderr,
                "[CCCH-D4] CRC_OK_UNCONFIRMED fcch_align=%d fn=%d stn=%d score=%.3f shape=%s\n",
                cd->ccch_hyp_align, cd->fn, stn, sync_score, cd->ccch_d3_shape);
        }
    }
    if (cd->ccch_d8_fast && !crc && cd->ccch_csv) {
        energy_db = 10.0f * log10f(fmaxf(energy, 1.0e-30f));
        threshold_db = 10.0f * log10f(fmaxf(min_energy, 1.0e-30f));
    }
	ccch_diag_csv_row(cd, stn, swept, energy_db, threshold_db,
	                  toa, to_hz(residual), sync_score, soft_mean,
	                  crc, conv, crc ? "CRC_FAIL" : "CRC_OK",
	                  crc ? NULL : l2);
    ccch_d8_mark(cd, &d8_tick, CCCH_D8_STAGE_REPORT);

	/* Legacy path is the only path that may trigger a TCH3 assignment. */
	if (!crc && !swept) {
		if (ccch_is_imm_ass(l2))
			rx_tch3_init(cd, l2, min_energy);
		_gsmtap_sendmsg(g_gti, gmr1_gsmtap_makemsg(
			GSMTAP_GMR1_CCCH, cd->bcch_arfcn,
			cd->fn, cd->sa_bcch_stn, l2, 24));
	}
	return swept ? 0 : rv;
}

static int
rx_ccch(struct chan_desc *cd, float min_energy)
{
	int rv, stn;
	int pch_pos = ccch_d2_is_reserved_pch(cd->ccch_sirfn,
	                                      cd->ccch_d2_conf_valid,
	                                      cd->ccch_d2_pch);

    /* Autonomous D4: ALL CCCH-eligible frames, from actual decoded SI,
     * not a bounded prefix.  The baseline sweep and D3 scan are bypassed
     * to prevent twice visiting the same STN in this frame. */
    if (cd->ccch_d4_auto) {
        int plan[CCCH_D4_STNS];
        int count = cd->ccch_d6_auto ? ccch_d6_make_plan(cd, plan)
                                     : ccch_d4_make_plan(cd, plan);
        int k, rc;
        uint64_t wall_start = 0, cpu_start = 0;
        /* Never accept a guessed legacy-STN assignment without SI. */
        if (!cd->ccch_si_ready || !cd->ccch_d2_conf_valid)
            return 0;
        cd->ccch_d4_frames++;
        if (cd->ccch_d6_auto) {
            wall_start = ccch_d6_clock_ns(CLOCK_MONOTONIC);
            cpu_start = ccch_d6_clock_ns(CLOCK_PROCESS_CPUTIME_ID);
        }
        for (k = 0; k < count; k++) {
            rc = ccch_diag_rx_at_stn(cd, min_energy, plan[k], 1);
            if (rc < 0) {
                if (cd->ccch_d6_auto) {
                    cd->ccch_d6_wall_ns += ccch_d6_elapsed(
                        wall_start, ccch_d6_clock_ns(CLOCK_MONOTONIC));
                    cd->ccch_d6_cpu_ns += ccch_d6_elapsed(
                        cpu_start, ccch_d6_clock_ns(CLOCK_PROCESS_CPUTIME_ID));
                }
                return rc;
            }
        }
        if (cd->ccch_d6_auto) {
            cd->ccch_d6_wall_ns += ccch_d6_elapsed(
                wall_start, ccch_d6_clock_ns(CLOCK_MONOTONIC));
            cd->ccch_d6_cpu_ns += ccch_d6_elapsed(
                cpu_start, ccch_d6_clock_ns(CLOCK_PROCESS_CPUTIME_ID));
        }
        return 0;
    }

	/* PCH-only is an explicit diagnostic filter.  Default keeps AGCH
	 * attempts because AGCH may fill unused PCH/BACH resources. */
	if (cd->ccch_d2_pch_only && !pch_pos) {
		cd->ccch_d2_filtered++;
		return 0;
	}
	rv = ccch_diag_rx_at_stn(cd, min_energy, cd->sa_bcch_stn, 0);
	/* In diagnostic mode, sample OTHER candidate positions only on known
	 * PCH opportunities (PCH0/PCH1), and at most scan_limit frames per
	 * FCCH hypothesis.  This does NOT enable automatic channel assignment.
	 */
	if (cd->ccch_scan_stn && cd->ccch_csv &&
	    cd->ccch_si_ready && (pch_pos || cd->ccch_d3_scan_all) &&
	    cd->ccch_scan_used < cd->ccch_scan_limit) {
		cd->ccch_scan_used++;
		for (stn = 0; stn <= 23; stn++) {
			if (stn == cd->sa_bcch_stn)
				continue;
			ccch_diag_rx_at_stn(cd, min_energy, stn, 1);
		}
	}
	return rv;
}
