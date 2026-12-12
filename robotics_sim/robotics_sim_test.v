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
