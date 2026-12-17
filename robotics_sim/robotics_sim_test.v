module robotics_sim

import base.clock
import base.context as bctx
import base.errors
import codec
import kernels.random
import kernels.units
import math
import simulation

fn valid_gap(max_dt_s f64) SimToRealGap {
	return SimToRealGap{
		contact_model:           .none_kinematic
		actuation_model:         .ideal_instant
		sensor_noise_model:      .noiseless
		max_dt_s:                max_dt_s
		known_unmodeled_effects: 'friction, backlash'
	}
}

fn zero_ctrl_info(self voidptr) ProviderInfo {
	_ = self
	return ProviderInfo{
		provider_name:          'zero_ctrl_test'
		provider_version:       '0.1.0'
		provider_config_digest: [32]u8{}
		state_dim:              1
		control_dim:            0
		deterministic:          true
		sim_to_real_gap:        SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                1.0
			known_unmodeled_effects: 'none'
		}
	}
}

fn zero_ctrl_reset(self voidptr, seed u64, algo random.Algorithm, initial_state []f64) ! {
	_ = seed
	_ = algo
	mut st := unsafe { &f64(self) }
	unsafe {
		*st = initial_state[0]
	}
}

fn zero_ctrl_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = step_index
	if control.len != 0 {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'expected empty control')
	}
	mut st := unsafe { &f64(self) }
	unsafe {
		*st = *st + dt_s
		out_state[0] = *st
	}
}

fn custom_fail_info(self voidptr) ProviderInfo {
	_ = self
	return ProviderInfo{
		provider_name:          'failing_test'
		provider_version:       '0.1.0'
		provider_config_digest: [32]u8{}
		state_dim:              1
		control_dim:            0
		deterministic:          true
		sim_to_real_gap:        SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                1.0
			known_unmodeled_effects: 'none'
		}
	}
}

fn custom_fail_reset(self voidptr, seed u64, algo random.Algorithm, initial_state []f64) ! {
	_ = self
	_ = seed
	_ = algo
	_ = initial_state
}

fn custom_nan_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = step_index
	_ = dt_s
	_ = control
	out_state[0] = math.nan()
}

fn custom_err_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = step_index
	_ = dt_s
	_ = control
	_ = out_state
	return errors.new_literal(err_provider_failed, .unavailable, 'injected provider failure')
}

fn test_zero_value_and_unset_policies_fail_closed() ! {
	mut sc := Scenario{}
	assert !sc.is_initialized()
	if _ := sc.digest() {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	sc.destroy()
	sc.destroy()

	mut rcpt := Receipt{}
	assert !rcpt.is_initialized()
	if _ := rcpt.verify() {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	rcpt.destroy()
	rcpt.destroy()

	mut run := SimulationRun{}
	assert !run.is_initialized()
	run.destroy()
	run.destroy()

	mut pm := PointMassProvider{}
	assert !pm.is_initialized()
	if _ := pm.as_provider_ref() {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	pm.destroy()
	pm.destroy()

	mut dd := DiffDriveProvider{}
	assert !dd.is_initialized()
	dd.destroy()
	dd.destroy()

	if _ := (RunOptions{}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	if _ := new_provider_ref(unsafe { nil }, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_provider
		errors.destroy_error(err)
	}
}

fn test_units_scaling_and_validation() ! {
	// Scaled mass: 1000 g == 1 kg, scaled length: 500 mm == 0.5 m.
	mut pm_g := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1000.0, units.unit_gram())!
		stiffness: 4.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		pm_g.destroy()
	}
	mut dd_mm := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(500.0, units.unit_millimeter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.0
	})!
	defer {
		dd_mm.destroy()
	}

	// Zero mass & zero wheelbase rejected.
	if mut bad_pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(0.0, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	}) {
		bad_pm.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if mut bad_dd := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.0, units.unit_meter())!
		max_wheel_speed_mps: 1.0
		max_dt_s:            0.05
		noise_sigma:         0.0
	}) {
		bad_dd.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// Non-mass / non-length units rejected with err_unit_mismatch.
	if mut bad_pm_u := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_meter())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	}) {
		bad_pm_u.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}
	if mut bad_dd_u := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(1.0, units.unit_second())!
		max_wheel_speed_mps: 1.0
		max_dt_s:            0.05
		noise_sigma:         0.0
	}) {
		bad_dd_u.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	// Damped Verlet rejected.
	if mut bad_damp := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.25
		max_dt_s:  0.05
		method:    .velocity_verlet
	}) {
		bad_damp.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_control_dim_zero_both_modes_and_bounds() ! {
	init := [1.0]
	empty_ctrl := []f64{}
	defer {
		unsafe { init.free() }
	}
	for mode in [InputMode.constant_per_step, InputMode.per_step_trajectory]! {
		mut sc := new_scenario(ScenarioConfig{
			scenario_id:     'zero-ctrl'
			model_name:      'drift'
			model_version:   '1.0.0'
			seed:            1
			rng_algorithm:   .pcg32_v1
			dt:              units.new_quantity(0.1, units.unit_second())!
			step_count:      3
			initial_state:   init
			control_dim:     0
			input_mode:      mode
			control_inputs:  empty_ctrl
			sim_to_real_gap: valid_gap(1.0)
		})!
		mut st := 0.0
		pref := new_provider_ref(voidptr(&st), zero_ctrl_info, zero_ctrl_reset, zero_ctrl_step)!
		mut ctx := bctx.background()
		mut run := run_scenario(mut ctx, pref, &sc, RunOptions{
			max_steps:      10
			max_state_dim:  4
			max_state_norm: 100.0
			trace_mode:     .final_only
		})!
		assert math.abs(run.final_state_view()[0] - 1.3) < 1e-12
		mut dummy := []f64{}
		if _ := sc.copy_control_for_step_into(3, mut dummy) {
			assert false
		} else {
			assert errors.code_of(err) == err_invalid_scenario
			errors.destroy_error(err)
		}
		run.destroy()
		sc.destroy()
		ctx.destroy()
	}
}

fn test_aba_provider_reuse_and_cloned_receipt_lifetime() ! {
	mut dd := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.05
	})!
	defer {
		dd.destroy()
	}
	pref := dd.as_provider_ref()!
	init := [0.0, 0.0, 0.0]
	ctrl_a := [1.0, 1.0]
	ctrl_b := [0.5, -0.5]
	defer {
		unsafe {
			init.free()
			ctrl_a.free()
			ctrl_b.free()
		}
	}
	mut sc_a := new_scenario(ScenarioConfig{
		scenario_id:     'dd-a'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            19
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      20
		initial_state:   init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  ctrl_a
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer {
		sc_a.destroy()
	}
	mut sc_b := new_scenario(ScenarioConfig{
		scenario_id:     'dd-b'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            99
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      10
		initial_state:   init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  ctrl_b
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer {
		sc_b.destroy()
	}
	opts := RunOptions{
		max_steps:      50
		max_state_dim:  8
		max_state_norm: 100.0
		trace_mode:     .final_only
	}
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	mut run_a1 := run_scenario(mut ctx, pref, &sc_a, opts)!
	mut rcpt_a1 := run_a1.clone_receipt()!
	run_a1.destroy()
	defer {
		rcpt_a1.destroy()
	}

	mut run_b := run_scenario(mut ctx, pref, &sc_b, opts)!
	run_b.destroy()

	mut run_a2 := run_scenario(mut ctx, pref, &sc_a, opts)!
	mut rcpt_a2 := run_a2.clone_receipt()!
	run_a2.destroy()
	defer {
		rcpt_a2.destroy()
	}

	// Cloned receipts survive SimulationRun.destroy() and match identically across A/B/A reuse.
	rcpt_a1.verify()!
	rcpt_a2.verify()!
	verify_replay_match(&rcpt_a1, &rcpt_a2)!
}

fn test_receipt_codec_bounds_and_tamper() ! {
	mut pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 4.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		pm.destroy()
	}
	init := [1.0, 0.0]
	ctrl := [0.0]
	defer {
		unsafe {
			init.free()
			ctrl.free()
		}
	}
	mut sc := new_scenario(ScenarioConfig{
		scenario_id:     'codec-1'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            33
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      10
		initial_state:   init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer {
		sc.destroy()
	}
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	mut run := run_scenario(mut ctx, pm.as_provider_ref()!, &sc, RunOptions{
		max_steps:      20
		max_state_dim:  8
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	mut rcpt := run.clone_receipt()!
	run.destroy()
	defer {
		rcpt.destroy()
	}

	need := rcpt.encoded_size_bytes(.crc32c)!
	mut short_buf := []u8{len: need - 1, cap: need - 1, init: u8(0xaa)}
	defer {
		unsafe { short_buf.free() }
	}
	if _ := rcpt.encode_into(mut short_buf, .crc32c) {
		assert false
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert short_buf[0] == 0xaa

	mut exact_buf := []u8{len: need, cap: need}
	defer {
		unsafe { exact_buf.free() }
	}
	written := rcpt.encode_into(mut exact_buf, .crc32c)!
	assert written == need

	mut decoded := decode_receipt(exact_buf, .crc32c, u64(need))!
	defer {
		decoded.destroy()
	}
	decoded.verify()!
	verify_replay_match(&rcpt, &decoded)!

	// Trailing byte rejected.
	mut trailing := []u8{len: need + 1, cap: need + 1}
	defer {
		unsafe { trailing.free() }
	}
	for i in 0 .. need {
		trailing[i] = exact_buf[i]
	}
	if mut bad := decode_receipt(trailing, .crc32c, u64(need + 4)) {
		bad.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}

	// Single-bit tamper rejected.
	exact_buf[codec.frame_header_bytes + 8] ^= 0x01
	if mut tampered := decode_receipt(exact_buf, .crc32c, u64(need)) {
		tampered.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}
}

fn test_provider_errors_stability_and_context_cancel() ! {
	init := [1.0]
	empty_ctrl := []f64{}
	defer {
		unsafe { init.free() }
	}
	mut sc := new_scenario(ScenarioConfig{
		scenario_id:     'err-sc'
		model_name:      'custom'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.1, units.unit_second())!
		step_count:      5
		initial_state:   init
		control_dim:     0
		input_mode:      .constant_per_step
		control_inputs:  empty_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer {
		sc.destroy()
	}
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	opts := RunOptions{
		max_steps:      10
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}

	nan_ref := new_provider_ref(unsafe { nil }, custom_fail_info, custom_fail_reset, custom_nan_step)!
	if mut r_nan := run_scenario(mut ctx, nan_ref, &sc, opts) {
		r_nan.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}

	err_ref := new_provider_ref(unsafe { nil }, custom_fail_info, custom_fail_reset, custom_err_step)!
	if mut r_err := run_scenario(mut ctx, err_ref, &sc, opts) {
		r_err.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_provider_failed
		errors.destroy_error(err)
	}

	// Step limit vs stability norm distinct error codes.
	mut pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 4.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	defer {
		pm.destroy()
	}
	pm_init := [10.0, 0.0]
	pm_ctrl := [0.0]
	defer {
		unsafe {
			pm_init.free()
			pm_ctrl.free()
		}
	}
	mut sc_pm := new_scenario(ScenarioConfig{
		scenario_id:     'pm-lim'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      5
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer {
		sc_pm.destroy()
	}
	pm_ref := pm.as_provider_ref()!
	if mut r_lim := run_scenario(mut ctx, pm_ref, &sc_pm, RunOptions{
		max_steps:      3
		max_state_dim:  4
		max_state_norm: 1000.0
		trace_mode:     .final_only
	}) {
		r_lim.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	if mut r_stab := run_scenario(mut ctx, pm_ref, &sc_pm, RunOptions{
		max_steps:      10
		max_state_dim:  4
		max_state_norm: 5.0
		trace_mode:     .final_only
	}) {
		r_stab.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_stability_exceeded
		errors.destroy_error(err)
	}

	// Context cancel & virtual deadline.
	mut c_ctx, mut cancel := bctx.with_cancel_bounded(mut ctx, 4, 4)!
	defer {
		cancel.close()
		c_ctx.destroy()
	}
	cancel.cancel()
	if mut r_can := run_scenario(mut c_ctx, pm_ref, &sc_pm, opts) {
		r_can.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_canceled
		errors.destroy_error(err)
	}

	mut vclk := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
		initial_mono_ns:  1_000
		max_advance_ns:   1_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!
	defer {
		vclk.destroy()
	}
	mut clk_ctx := bctx.background_with_clock(vclk.monotonic_source()!)!
	defer {
		clk_ctx.destroy()
	}
	mut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut clk_ctx, 1_500, 4, 4)!
	defer {
		dl_cancel.close()
		dl_ctx.destroy()
	}
	_ = vclk.advance_ns(600)!
	if mut r_dl := run_scenario(mut dl_ctx, pm_ref, &sc_pm, opts) {
		r_dl.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_deadline_exceeded
		errors.destroy_error(err)
	}
}

fn mid_fail_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = control
	if step_index == 3 {
		return errors.new_literal(err_provider_failed, .unavailable, 'mid-run provider fault')
	}
	out_state[0] = f64(step_index + 1) * dt_s
}

fn alt_gap_info(self voidptr) ProviderInfo {
	_ = self
	return ProviderInfo{
		provider_name:          'custom_fail'
		provider_version:       '0.1.0'
		provider_config_digest: [32]u8{}
		state_dim:              1
		control_dim:            0
		deterministic:          true
		sim_to_real_gap:        SimToRealGap{
			contact_model:           .penalty_spring
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                1.0
			known_unmodeled_effects: 'different provider gap note'
		}
	}
}

fn ok_const_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = control
	out_state[0] = 1.0 + f64(step_index + 1) * dt_s
}

fn test_full_trajectory_mid_loop_failure_provider_name_bounds_and_gap_replay_mismatch() ! {
	// 1. 257-byte provider name rejected at ProviderInfo.validate() so verified receipts always round-trip.
	mut long_bytes := []u8{len: 257, init: u8(`a`)}
	defer {
		unsafe { long_bytes.free() }
	}
	long_name := long_bytes.bytestr()
	defer {
		unsafe { long_name.free() }
	}
	bad_pinfo := ProviderInfo{
		provider_name:    long_name
		provider_version: '0.1.0'
		state_dim:        1
		control_dim:      0
		deterministic:    true
		sim_to_real_gap:  valid_gap(1.0)
	}
	if _ := bad_pinfo.validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_provider
		errors.destroy_error(err)
	}

	// 2. .full_trajectory run succeeding 3 steps then failing at step 4 frees all buffers cleanly under LSan.
	init := [1.0]
	empty_ctrl := []f64{}
	defer {
		unsafe { init.free() }
	}
	mut sc := new_scenario(ScenarioConfig{
		scenario_id:     'mid-fail'
		model_name:      'custom'
		model_version:   '1.0.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.1, units.unit_second())!
		step_count:      6
		initial_state:   init
		control_dim:     0
		input_mode:      .constant_per_step
		control_inputs:  empty_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer { sc.destroy() }
	mut ctx := bctx.background()
	defer { ctx.destroy() }
	mid_ref := new_provider_ref(unsafe { nil }, custom_fail_info, custom_fail_reset, mid_fail_step)!
	if mut r := run_scenario(mut ctx, mid_ref, &sc, RunOptions{
		max_steps:      10
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .full_trajectory
	}) {
		r.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_provider_failed
		errors.destroy_error(err)
	}

	// 3. Two valid receipts differing ONLY in provider_gap must fail verify_replay_match!
	ref_a := new_provider_ref(unsafe { nil }, custom_fail_info, custom_fail_reset, ok_const_step)!
	ref_b := new_provider_ref(unsafe { nil }, alt_gap_info, custom_fail_reset, ok_const_step)!
	opts := RunOptions{
		max_steps:      10
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}
	mut run_a := run_scenario(mut ctx, ref_a, &sc, opts)!
	defer { run_a.destroy() }
	mut run_b := run_scenario(mut ctx, ref_b, &sc, opts)!
	defer { run_b.destroy() }
	mut ra := run_a.clone_receipt()!
	defer { ra.destroy() }
	mut rb := run_b.clone_receipt()!
	defer { rb.destroy() }
	if _ := verify_replay_match(&ra, &rb) {
		assert false
	} else {
		assert errors.code_of(err) == err_replay_mismatch
		errors.destroy_error(err)
	}
}

fn test_per_step_trajectory_varying_controls_and_run() ! {
	init := [0.0, 0.0]
	ctrls := [1.0, 5.0, -3.0]
	const_ctrl := [1.0]
	defer {
		unsafe {
			init.free()
			ctrls.free()
			const_ctrl.free()
		}
	}
	mut sc_traj := new_scenario(ScenarioConfig{
		scenario_id:     'traj-varying'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      3
		initial_state:   init
		control_dim:     1
		input_mode:      .per_step_trajectory
		control_inputs:  ctrls
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc_traj.destroy() }
	mut sc_const := new_scenario(ScenarioConfig{
		scenario_id:     'traj-const'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      3
		initial_state:   init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  const_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc_const.destroy() }

	mut dst := [0.0]
	defer { unsafe { dst.free() } }
	_ = sc_traj.copy_control_for_step_into(0, mut dst)!
	assert dst[0] == 1.0
	_ = sc_traj.copy_control_for_step_into(1, mut dst)!
	assert dst[0] == 5.0
	_ = sc_traj.copy_control_for_step_into(2, mut dst)!
	assert dst[0] == -3.0

	mut pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 0.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	defer { pm.destroy() }
	mut ctx := bctx.background()
	defer { ctx.destroy() }
	opts := RunOptions{
		max_steps:      10
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}
	pref := pm.as_provider_ref()!
	mut r_traj := run_scenario(mut ctx, pref, &sc_traj, opts)!
	defer { r_traj.destroy() }
	mut r_const := run_scenario(mut ctx, pref, &sc_const, opts)!
	defer { r_const.destroy() }
	// With m=1, k=0, c=0, dt=0.02: v_const = 3*0.02 = 0.06, v_traj = (1+5-3)*0.02 = 0.06,
	// while positions differ because step 1 force is 5 vs 1!
	assert math.abs(r_traj.final_state_view()[1] - 0.06) < 1e-12
	assert r_traj.final_state_view()[0] > r_const.final_state_view()[0] + 1e-4
}

fn encode_forged_receipt_for_test(r Receipt) ![]u8 {
	inner_len := r.payload_size()!
	total := codec.frame_header_bytes + inner_len + codec.frame_checksum_bytes
	mut payload := []u8{len: inner_len, cap: inner_len}
	defer {
		unsafe { payload.free() }
	}
	r.write_inner_into(mut payload, receipt_codec_limits(u64(inner_len)))!
	mut out := []u8{len: total, cap: total}
	mut ok := false
	defer {
		if !ok {
			unsafe { out.free() }
		}
	}
	_ = codec.encode_frame_into(mut out, payload, .crc32c, receipt_codec_limits(u64(total)))!
	ok = true
	return out
}

fn test_hardening_utf8_receipt_dt_gap_and_provider_finite_invariants() ! {
	// B1: Invalid UTF-8 in SimToRealGap, ScenarioConfig, and ProviderInfo must fail closed at validate().
	bad_utf8 := '\xff\xfe'
	mut bad_gap := valid_gap(0.05)
	bad_gap = SimToRealGap{
		contact_model:           .none_kinematic
		actuation_model:         .ideal_instant
		sensor_noise_model:      .noiseless
		max_dt_s:                0.05
		known_unmodeled_effects: bad_utf8
	}
	if _ := bad_gap.validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_gap
		errors.destroy_error(err)
	}
	init2 := [1.0, 0.0]
	ctrl1 := [0.0]
	defer {
		unsafe {
			init2.free()
			ctrl1.free()
		}
	}
	if _ := (ScenarioConfig{
		scenario_id:     bad_utf8
		model_name:      'm'
		model_version:   '1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   init2
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl1
		sim_to_real_gap: valid_gap(0.05)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_scenario
		errors.destroy_error(err)
	}
	if _ := (ProviderInfo{
		provider_name:          bad_utf8
		provider_version:       '1.0'
		provider_config_digest: [32]u8{}
		state_dim:              2
		control_dim:            1
		deterministic:          true
		sim_to_real_gap:        valid_gap(0.05)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_provider
		errors.destroy_error(err)
	}

	// B2: Forged CRC32C+SHA-256 valid receipt with dt_s > scenario_gap.max_dt_s or provider_gap.max_dt_s
	// must be rejected by decode_receipt() and Receipt.verify() with err_invalid_receipt (242011).
	z_dig := [32]u8{}
	s_gap_small := valid_gap(0.05)
	p_gap_big := valid_gap(1.0)
	forged_dig := compute_receipt_digest('sc', 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .pcg32_v1,
		0.5, 1, z_dig, z_dig, z_dig, .succeeded, s_gap_small, p_gap_big, .no_safety_claim)!
	forged_r := Receipt{
		seed_val:        1
		rng_algo:        .pcg32_v1
		dt_sec:          0.5
		steps_done:      1
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(forged_dig)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         'sc'
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        s_gap_small
		prov_gap:        p_gap_big
	}
	forged_frame := encode_forged_receipt_for_test(forged_r)!
	defer {
		unsafe { forged_frame.free() }
	}
	if mut dec_bad := decode_receipt(forged_frame, .crc32c, u64(forged_frame.len) + 64) {
		dec_bad.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		assert errors.category_of(err) == .corrupt
		errors.destroy_error(err)
	}

	// Same check when dt_s > provider_gap.max_dt_s.
	forged_dig2 := compute_receipt_digest('sc', 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .pcg32_v1,
		0.5, 1, z_dig, z_dig, z_dig, .succeeded, p_gap_big, s_gap_small, .no_safety_claim)!
	forged_r2 := Receipt{
		seed_val:        1
		rng_algo:        .pcg32_v1
		dt_sec:          0.5
		steps_done:      1
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(forged_dig2)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         'sc'
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        p_gap_big
		prov_gap:        s_gap_small
	}
	forged_frame2 := encode_forged_receipt_for_test(forged_r2)!
	defer {
		unsafe { forged_frame2.free() }
	}
	if mut dec_bad2 := decode_receipt(forged_frame2, .crc32c, u64(forged_frame2.len) + 64) {
		dec_bad2.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		assert errors.category_of(err) == .corrupt
		errors.destroy_error(err)
	}

	// B3a: DiffDriveProvider must fail closed with err_nan_or_inf on +/-Inf wheel control or
	// overflowing noise perturbation (never silently clamping Inf to max_wheel_speed_mps!).
	mut dd_noisy := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         1e308
	})!
	defer { dd_noisy.destroy() }
	dd_init := [0.0, 0.0, 0.0]
	dd_huge_ctrl := [1e308, 1e308]
	defer {
		unsafe {
			dd_init.free()
			dd_huge_ctrl.free()
		}
	}
	mut sc_ov := new_scenario(ScenarioConfig{
		scenario_id:     'dd-noise-ov'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            7
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      20
		initial_state:   dd_init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  dd_huge_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc_ov.destroy() }
	mut ctx := bctx.background()
	defer { ctx.destroy() }
	if mut run_ov := run_scenario(mut ctx, dd_noisy.as_provider_ref()!, &sc_ov, RunOptions{
		max_steps:      32
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}) {
		run_ov.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}

	// Direct ProviderRef.step_fn with +Inf control must also fail with err_nan_or_inf.
	mut dd := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.1
	})!
	defer { dd.destroy() }
	dd_ref := dd.as_provider_ref()!
	dd_ref.reset_fn(dd_ref.self, 99, .pcg32_v1, dd_init)!
	inf_ctrl := [math.inf(1), 0.0]
	mut out3 := [0.0, 0.0, 0.0]
	defer {
		unsafe {
			inf_ctrl.free()
			out3.free()
		}
	}
	if _ := dd_ref.step_fn(dd_ref.self, 0, 0.01, inf_ctrl, mut out3) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}

	// B3c: Invalid dt_s on noisy DiffDriveProvider must NOT advance its internal RNG (error-atomic).
	mut dd_ref_a := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.25
	})!
	mut dd_ref_b := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.25
	})!
	defer {
		dd_ref_a.destroy()
		dd_ref_b.destroy()
	}
	pa := dd_ref_a.as_provider_ref()!
	pb := dd_ref_b.as_provider_ref()!
	pa.reset_fn(pa.self, 123, .pcg32_v1, dd_init)!
	pb.reset_fn(pb.self, 123, .pcg32_v1, dd_init)!
	ok_ctrl := [1.0, 1.0]
	mut out_a := [0.0, 0.0, 0.0]
	mut out_b := [0.0, 0.0, 0.0]
	defer {
		unsafe {
			ok_ctrl.free()
			out_a.free()
			out_b.free()
		}
	}
	if _ := pa.step_fn(pa.self, 0, 0.0, ok_ctrl, mut out_a) {
		assert false
	} else {
		errors.destroy_error(err)
	}
	pa.step_fn(pa.self, 0, 0.01, ok_ctrl, mut out_a)!
	pb.step_fn(pb.self, 0, 0.01, ok_ctrl, mut out_b)!
	assert out_a[0] == out_b[0] && out_a[1] == out_b[1] && out_a[2] == out_b[2]

	// Direct reset_fn with NaN/Inf initial_state must fail with err_nan_or_inf.
	nan_init3 := [math.nan(), 0.0, 0.0]
	defer { unsafe { nan_init3.free() } }
	if _ := pa.reset_fn(pa.self, 1, .pcg32_v1, nan_init3) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}

	mut pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	defer { pm.destroy() }
	pm_ref := pm.as_provider_ref()!
	nan_init2 := [math.inf(1), 0.0]
	defer { unsafe { nan_init2.free() } }
	if _ := pm_ref.reset_fn(pm_ref.self, 1, .pcg32_v1, nan_init2) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}
	if _ := pm_ref.reset_fn(pm_ref.self, 1, .unset, init2) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_scenario
		errors.destroy_error(err)
	}

	// B3b: DiffDriveProvider with large finite equal wheel speeds (1e308) and tiny dt (1e-308)
	// must compute v = 0.5*vl + 0.5*vr = 1e308 without spurious vl + vr overflow!
	mut dd_scale := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(1.0, units.unit_meter())!
		max_wheel_speed_mps: 1e308
		max_dt_s:            1.0
		noise_sigma:         0.0
	})!
	defer { dd_scale.destroy() }
	mut sc_scale := new_scenario(ScenarioConfig{
		scenario_id:     'dd-scale'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(1e-308, units.unit_second())!
		step_count:      1
		initial_state:   dd_init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  dd_huge_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer { sc_scale.destroy() }
	mut r_scale := run_scenario(mut ctx, dd_scale.as_provider_ref()!, &sc_scale, RunOptions{
		max_steps:      4
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	defer { r_scale.destroy() }
	assert math.abs(r_scale.final_state_view()[0] - 1.0) < 1e-12
}

fn test_hardening_r2_robotics_rng_rollback_subnormal_pointmass_and_duration() ! {
	// Rev M1 / Adv: Prove post-draw RNG rollback in DiffDriveProvider when st.ig.step_into fails
	// (stability_exceeded triggered AFTER noise draws) -> next valid step matches untouched twin bit-for-bit!
	mut dd_a := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.25
	})!
	mut dd_b := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.25
	})!
	defer {
		dd_a.destroy()
		dd_b.destroy()
	}
	pa := dd_a.as_provider_ref()!
	pb := dd_b.as_provider_ref()!
	huge_init := [1e13, 0.0, 0.0]
	zero_init := [0.0, 0.0, 0.0]
	ctrl := [1.0, 1.0]
	mut out_a := [0.0, 0.0, 0.0]
	mut out_b := [0.0, 0.0, 0.0]
	defer {
		unsafe {
			huge_init.free()
			zero_init.free()
			ctrl.free()
			out_a.free()
			out_b.free()
		}
	}
	// Trigger post-draw stability rejection on dd_a (cur_state norm 1e13 > internal integrator max_state_norm 1e12).
	pa.reset_fn(pa.self, 777, .pcg32_v1, huge_init)!
	pb.reset_fn(pb.self, 777, .pcg32_v1, zero_init)!
	if _ := pa.step_fn(pa.self, 0, 0.01, ctrl, mut out_a) {
		assert false
	} else {
		assert errors.code_of(err) == err_stability_exceeded
		errors.destroy_error(err)
	}
	// Now set dd_a's cur_state to zero_init WITHOUT resetting RNG, so RNG equality with untouched dd_b is directly proved!
	dd_a.state.cur_state[0] = 0.0
	pa.step_fn(pa.self, 0, 0.01, ctrl, mut out_a)!
	pb.step_fn(pb.self, 0, 0.01, ctrl, mut out_b)!
	assert math.f64_bits(out_a[0]) == math.f64_bits(out_b[0])
	assert math.f64_bits(out_a[1]) == math.f64_bits(out_b[1])
	assert math.f64_bits(out_a[2]) == math.f64_bits(out_b[2])

	// Adv M1: DiffDrive equal subnormal wheel speeds 2^-1074 with dt=2^1023 must NOT underflow to 0!
	mut dd_sub := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(1.0, units.unit_meter())!
		max_wheel_speed_mps: 10.0
		max_dt_s:            math.ldexp(1.0, 1023)
		noise_sigma:         0.0
	})!
	defer { dd_sub.destroy() }
	sub_s := math.ldexp(1.0, -1074)
	sub_ctrl := [sub_s, sub_s]
	defer { unsafe { sub_ctrl.free() } }
	mut sc_sub := new_scenario(ScenarioConfig{
		scenario_id:     'dd-sub'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(math.ldexp(1.0, 1023), units.unit_second())!
		step_count:      1
		initial_state:   zero_init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  sub_ctrl
		sim_to_real_gap: valid_gap(math.ldexp(1.0, 1023))
	})!
	defer { sc_sub.destroy() }
	mut ctx := bctx.background()
	defer { ctx.destroy() }
	mut r_sub := run_scenario(mut ctx, dd_sub.as_provider_ref()!, &sc_sub, RunOptions{
		max_steps:      2
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	defer { r_sub.destroy() }
	expected_sub := math.ldexp(1.0, -51)
	assert r_sub.final_state_view()[0] > 0.0
		&& math.abs(r_sub.final_state_view()[0] - expected_sub) <= expected_sub * 1e-15

	// Rev M2 / Adv M1: DiffDrive opposite extreme wheel speeds (-1e308, +1e308) with wheel_base=1e308
	// exercises the overflow-safe omega branch (omega = 2.0 rad/s, v = 0.0).
	mut dd_opp := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(1e308, units.unit_meter())!
		max_wheel_speed_mps: 1e308
		max_dt_s:            1.0
		noise_sigma:         0.0
	})!
	defer { dd_opp.destroy() }
	opp_ctrl := [-1e308, 1e308]
	defer { unsafe { opp_ctrl.free() } }
	mut sc_opp := new_scenario(ScenarioConfig{
		scenario_id:     'dd-opp'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.5, units.unit_second())!
		step_count:      1
		initial_state:   zero_init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  opp_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer { sc_opp.destroy() }
	mut r_opp := run_scenario(mut ctx, dd_opp.as_provider_ref()!, &sc_opp, RunOptions{
		max_steps:      2
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	defer { r_opp.destroy() }
	assert r_opp.final_state_view()[0] == 0.0 && math.abs(r_opp.final_state_view()[2] - 1.0) < 1e-12

	// Adv M3: PointMass with mass=stiffness=1e308, q=2.0, v=0.0 must yield accel=-2.0 (not Inf)
	// through BOTH RK4 and Velocity Verlet!
	pm_init := [2.0, 0.0]
	pm_ctrl := [0.0]
	defer {
		unsafe {
			pm_init.free()
			pm_ctrl.free()
		}
	}
	mut sc_pm_hi := new_scenario(ScenarioConfig{
		scenario_id:     'pm-hi'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc_pm_hi.destroy() }
	mut pm_rk4 := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1e308, units.unit_kilogram())!
		stiffness: 1e308
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	mut pm_vv := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1e308, units.unit_kilogram())!
		stiffness: 1e308
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		pm_rk4.destroy()
		pm_vv.destroy()
	}
	mut r_pm_rk4 := run_scenario(mut ctx, pm_rk4.as_provider_ref()!, &sc_pm_hi, RunOptions{
		max_steps:      4
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	mut r_pm_vv := run_scenario(mut ctx, pm_vv.as_provider_ref()!, &sc_pm_hi, RunOptions{
		max_steps:      4
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	defer {
		r_pm_rk4.destroy()
		r_pm_vv.destroy()
	}
	assert math.abs(r_pm_rk4.final_state_view()[1] - (-0.02)) < 1e-5
	assert math.abs(r_pm_vv.final_state_view()[1] - (-0.02)) < 1e-5

	// Adv M7: Total scenario duration f64(step_count) * dt_s overflowing f64 must be rejected in
	// ScenarioConfig.validate() AND Receipt.verify() (prevents sample_at().time_s == +Inf!).
	if _ := (ScenarioConfig{
		scenario_id:     'dur-ov'
		model_name:      'm'
		model_version:   '1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(1e308, units.unit_second())!
		step_count:      2
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(1e308)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_scenario
		errors.destroy_error(err)
	}

	// Rev M2 / Adv: Direct Receipt.verify() coverage for .unset rng_algo, invalid UTF-8 string,
	// overflowing steps*dt_s, AND equality-at-limit positive control (dt_s == max_dt_s),
	// plus remaining B1 UTF-8 fields (model_name, model_version, provider_version).
	bad_utf8 := '\xff\xfe'
	if _ := (ScenarioConfig{
		scenario_id:     'ok'
		model_name:      bad_utf8
		model_version:   '1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(0.05)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_scenario
		errors.destroy_error(err)
	}
	if _ := (ScenarioConfig{
		scenario_id:     'ok'
		model_name:      'ok'
		model_version:   bad_utf8
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(0.05)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_scenario
		errors.destroy_error(err)
	}
	if _ := (ProviderInfo{
		provider_name:          'ok'
		provider_version:       bad_utf8
		provider_config_digest: [32]u8{}
		state_dim:              2
		control_dim:            1
		deterministic:          true
		sim_to_real_gap:        valid_gap(0.05)
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_provider
		errors.destroy_error(err)
	}

	z_dig := [32]u8{}
	eq_gap := valid_gap(0.05)
	// Positive control: dt_sec == max_dt_s must PASS verify().
	ok_eq_dig := compute_receipt_digest('sc', 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .pcg32_v1,
		0.05, 1, z_dig, z_dig, z_dig, .succeeded, eq_gap, eq_gap, .no_safety_claim)!
	ok_eq_r := Receipt{
		seed_val:        1
		rng_algo:        .pcg32_v1
		dt_sec:          0.05
		steps_done:      1
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(ok_eq_dig)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         'sc'
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        eq_gap
		prov_gap:        eq_gap
	}
	ok_eq_r.verify()!

	// Direct verify() rejects .unset rng_algo even with matching digest.
	unset_dig := compute_receipt_digest('sc', 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .unset, 0.05,
		1, z_dig, z_dig, z_dig, .succeeded, eq_gap, eq_gap, .no_safety_claim)!
	unset_r := Receipt{
		seed_val:        1
		rng_algo:        .unset
		dt_sec:          0.05
		steps_done:      1
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(unset_dig)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         'sc'
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        eq_gap
		prov_gap:        eq_gap
	}
	if _ := unset_r.verify() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}

	// Direct verify() rejects invalid UTF-8 string even with matching digest.
	utf_dig := compute_receipt_digest(bad_utf8, 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .pcg32_v1,
		0.05, 1, z_dig, z_dig, z_dig, .succeeded, eq_gap, eq_gap, .no_safety_claim)!
	utf_r := Receipt{
		seed_val:        1
		rng_algo:        .pcg32_v1
		dt_sec:          0.05
		steps_done:      1
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(utf_dig)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         bad_utf8
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        eq_gap
		prov_gap:        eq_gap
	}
	if _ := utf_r.verify() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}

	// Direct verify() rejects overflowing total duration (steps * dt_s == Inf).
	big_gap := valid_gap(1e308)
	dur_dig := compute_receipt_digest('sc', 'mdl', '1.0', 'prov', '1.0', z_dig, 1, .pcg32_v1, 1e308,
		2, z_dig, z_dig, z_dig, .succeeded, big_gap, big_gap, .no_safety_claim)!
	dur_r := Receipt{
		seed_val:        1
		rng_algo:        .pcg32_v1
		dt_sec:          1e308
		steps_done:      2
		prov_cfg_digest: digest_to_words(z_dig)
		scen_digest:     digest_to_words(z_dig)
		traj_digest:     digest_to_words(z_dig)
		final_digest:    digest_to_words(z_dig)
		rcpt_digest:     digest_to_words(dur_dig)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         'sc'
		mdl_name:        'mdl'
		mdl_ver:         '1.0'
		prov_name:       'prov'
		prov_ver:        '1.0'
		scen_gap:        big_gap
		prov_gap:        big_gap
	}
	if _ := dur_r.verify() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}
}

fn test_hardening_r3_pointmass_subnormal_stiffness_mass_scaling() ! {
	// Adv R2 M3: PointMass with mass = stiffness = 2^-1074, q = 0.5, v = 0, force = 0
	// must compute accel = -0.5 (not 0.0 from stiffness*q underflow) through both RK4 and Velocity Verlet!
	sub_val := math.ldexp(1.0, -1074)
	pm_init := [0.5, 0.0]
	pm_ctrl := [0.0]
	defer {
		unsafe {
			pm_init.free()
			pm_ctrl.free()
		}
	}
	mut sc := new_scenario(ScenarioConfig{
		scenario_id:     'pm-sub-scale'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc.destroy() }
	mut pm_rk4 := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(sub_val, units.unit_kilogram())!
		stiffness: sub_val
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	mut pm_vv := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(sub_val, units.unit_kilogram())!
		stiffness: sub_val
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		pm_rk4.destroy()
		pm_vv.destroy()
	}
	mut ctx := bctx.background()
	defer { ctx.destroy() }
	opts := RunOptions{
		max_steps:      4
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}
	mut r_rk4 := run_scenario(mut ctx, pm_rk4.as_provider_ref()!, &sc, opts)!
	mut r_vv := run_scenario(mut ctx, pm_vv.as_provider_ref()!, &sc, opts)!
	defer {
		r_rk4.destroy()
		r_vv.destroy()
	}
	// With accel = -0.5 and dt = 0.01, v after 1 step is approx -0.005 (NOT 0.0!).
	assert math.abs(r_rk4.final_state_view()[1] - (-0.005)) < 1e-6
	assert math.abs(r_vv.final_state_view()[1] - (-0.005)) < 1e-6

	// Adv R3 M1: PointMass exact equilibrium with mass = q = force = 2^-1074, stiffness = 1.0
	// must NOT overflow stiffness/mass to +Inf; acceleration must remain 0.0 through RK4 and Verlet!
	eq_init := [sub_val, 0.0]
	eq_ctrl := [sub_val]
	defer {
		unsafe {
			eq_init.free()
			eq_ctrl.free()
		}
	}
	mut sc_eq := new_scenario(ScenarioConfig{
		scenario_id:     'pm-sub-eq'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      1
		initial_state:   eq_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  eq_ctrl
		sim_to_real_gap: valid_gap(0.05)
	})!
	defer { sc_eq.destroy() }
	mut pm_eq_rk4 := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(sub_val, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
	})!
	mut pm_eq_vv := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(sub_val, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		pm_eq_rk4.destroy()
		pm_eq_vv.destroy()
	}
	mut r_eq_rk4 := run_scenario(mut ctx, pm_eq_rk4.as_provider_ref()!, &sc_eq, opts)!
	mut r_eq_vv := run_scenario(mut ctx, pm_eq_vv.as_provider_ref()!, &sc_eq, opts)!
	defer {
		r_eq_rk4.destroy()
		r_eq_vv.destroy()
	}
	assert r_eq_rk4.final_state_view()[0] == sub_val && r_eq_rk4.final_state_view()[1] == 0.0
	assert r_eq_vv.final_state_view()[0] == sub_val && r_eq_vv.final_state_view()[1] == 0.0

	// Adv R4 M1: PointMass with mass = 1.0, force = 2^-1074, stiffness = damping = 0, dt = 2^537
	// must NOT discard force via ldexp(force, -1); exact pos = 0.5, vel = 2^-537 through RK4 and Verlet!
	zero_init2 := [0.0, 0.0]
	defer { unsafe { zero_init2.free() } }
	dt_pow537 := math.ldexp(1.0, 537)
	mut sc_fsub := new_scenario(ScenarioConfig{
		scenario_id:     'pm-sub-force'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(dt_pow537, units.unit_second())!
		step_count:      1
		initial_state:   zero_init2
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  eq_ctrl
		sim_to_real_gap: valid_gap(dt_pow537)
	})!
	defer { sc_fsub.destroy() }
	mut pm_f_rk4 := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 0.0
		damping:   0.0
		max_dt_s:  dt_pow537
		method:    .rk4
	})!
	mut pm_f_vv := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 0.0
		damping:   0.0
		max_dt_s:  dt_pow537
		method:    .velocity_verlet
	})!
	defer {
		pm_f_rk4.destroy()
		pm_f_vv.destroy()
	}
	mut r_f_rk4 := run_scenario(mut ctx, pm_f_rk4.as_provider_ref()!, &sc_fsub, opts)!
	mut r_f_vv := run_scenario(mut ctx, pm_f_vv.as_provider_ref()!, &sc_fsub, opts)!
	defer {
		r_f_rk4.destroy()
		r_f_vv.destroy()
	}
	exp_v_sub := math.ldexp(1.0, -537)
	assert math.abs(r_f_rk4.final_state_view()[0] - 0.5) < 1e-12
		&& math.abs(r_f_rk4.final_state_view()[1] - exp_v_sub) <= exp_v_sub * 1e-12
	assert math.abs(r_f_vv.final_state_view()[0] - 0.5) < 1e-12
		&& math.abs(r_f_vv.final_state_view()[1] - exp_v_sub) <= exp_v_sub * 1e-12

	// Adv R5 M1: Exact cancellation of large force and spring terms (2^60) must NOT scale away
	// tiny damping (2^-1023) before dividing by mass (2^-1022); test both F-Kq and symmetric F-Cv!
	min_norm := math.ldexp(1.0, -1022)
	big_2_60 := math.ldexp(1.0, 60)
	canc_init := [1.0, 0.5]
	canc_ctrl := [big_2_60]
	defer {
		unsafe {
			canc_init.free()
			canc_ctrl.free()
		}
	}
	mut sc_canc := new_scenario(ScenarioConfig{
		scenario_id:     'pm-canc-damp'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(1.0, units.unit_second())!
		step_count:      1
		initial_state:   canc_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  canc_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer { sc_canc.destroy() }
	mut pm_canc_fk := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(min_norm, units.unit_kilogram())!
		stiffness: big_2_60
		damping:   min_norm
		max_dt_s:  1.0
		method:    .euler
	})!
	defer { pm_canc_fk.destroy() }
	mut r_canc_fk := run_scenario(mut ctx, pm_canc_fk.as_provider_ref()!, &sc_canc, opts)!
	defer { r_canc_fk.destroy() }
	// accel = -0.5, dt = 1 -> v_next = 0.5 + 1*(-0.5) = 0.0!
	assert r_canc_fk.final_state_view()[1] == 0.0

	// Symmetric cancellation: force = damping = 2^60, v = 1.0, stiffness = mass = 2^-1022, q = 0.5 -> accel = -0.5.
	sym_init := [0.5, 1.0]
	defer { unsafe { sym_init.free() } }
	mut sc_sym := new_scenario(ScenarioConfig{
		scenario_id:     'pm-canc-spring'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(1.0, units.unit_second())!
		step_count:      1
		initial_state:   sym_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  canc_ctrl
		sim_to_real_gap: valid_gap(1.0)
	})!
	defer { sc_sym.destroy() }
	mut pm_canc_fc := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(min_norm, units.unit_kilogram())!
		stiffness: min_norm
		damping:   big_2_60
		max_dt_s:  1.0
		method:    .euler
	})!
	defer { pm_canc_fc.destroy() }
	mut r_canc_fc := run_scenario(mut ctx, pm_canc_fc.as_provider_ref()!, &sc_sym, opts)!
	defer { r_canc_fc.destroy() }
	// accel = -0.5, dt = 1 -> v_next = 1.0 + 1*(-0.5) = 0.5!
	assert r_canc_fc.final_state_view()[1] == 0.5
}
