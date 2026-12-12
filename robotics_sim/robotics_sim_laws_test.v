module robotics_sim

import base.context as bctx
import base.errors
import codec
import kernels.units
import math
import simulation

fn law_gap(max_dt_s f64) SimToRealGap {
	return SimToRealGap{
		contact_model:           .none_kinematic
		actuation_model:         .ideal_instant
		sensor_noise_model:      .noiseless
		max_dt_s:                max_dt_s
		known_unmodeled_effects: 'friction, backlash'
	}
}

fn test_law_point_mass_analytical_cosine_and_trace_mode_invariance() ! {
	// m = 1 kg, k = 4 N/m => omega = 2 rad/s, q0 = 1.0, v0 = 0.0, T = 0.5 s => q(0.5) = cos(1.0).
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
		scenario_id:     'law-pm-cos'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            7
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      50
		initial_state:   init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl
		sim_to_real_gap: law_gap(0.05)
	})!
	defer {
		sc.destroy()
	}
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	pref := pm.as_provider_ref()!

	mut run_final := run_scenario(mut ctx, pref, &sc, RunOptions{
		max_steps:      100
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	defer {
		run_final.destroy()
	}
	mut run_full := run_scenario(mut ctx, pref, &sc, RunOptions{
		max_steps:      100
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .full_trajectory
	})!
	defer {
		run_full.destroy()
	}

	assert run_final.sample_count() == 0
	assert run_full.sample_count() == 50

	// Law: .final_only and .full_trajectory yield identical trajectory_digest & final_state_digest.
	v_final := run_final.receipt_view()
	v_full := run_full.receipt_view()
	assert simulation.digest_equals(v_final.trajectory_digest, v_full.trajectory_digest)
	assert simulation.digest_equals(v_final.final_state_digest, v_full.final_state_digest)

	// Law: .no_safety_claim structural invariant.
	assert v_final.safety_claim == .no_safety_claim
	assert v_full.safety_claim == .no_safety_claim

	// Analytical oracle: q(0.5) = cos(2.0 * 0.5) = cos(1.0).
	expected_q := math.cos(1.0)
	actual_q := run_final.final_state_view()[0]
	assert math.abs(actual_q - expected_q) < 1e-4

	// Sample 0 is post-step 1 at t = 0.01 s.
	s0 := run_full.sample_at(0)!
	assert s0.step_index == 0
	assert math.abs(s0.time_s - 0.01) < 1e-12
}

fn test_law_diff_drive_analytical_straight_and_rotate_oracles() ! {
	mut dd := new_diff_drive_provider(DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.0
	})!
	defer {
		dd.destroy()
	}
	pref := dd.as_provider_ref()!
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	opts := RunOptions{
		max_steps:      100
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	}

	// Straight-line oracle: v_L = v_R = 1.5 m/s, theta0 = 0.25 rad, T = 0.8 s (40 * 0.02 s).
	theta0 := 0.25
	init_s := [0.5, -0.2, theta0]
	ctrl_s := [1.5, 1.5]
	defer {
		unsafe {
			init_s.free()
			ctrl_s.free()
		}
	}
	mut sc_s := new_scenario(ScenarioConfig{
		scenario_id:     'law-dd-straight'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            1
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      40
		initial_state:   init_s
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  ctrl_s
		sim_to_real_gap: law_gap(0.05)
	})!
	defer {
		sc_s.destroy()
	}
	mut run_s := run_scenario(mut ctx, pref, &sc_s, opts)!
	defer {
		run_s.destroy()
	}
	fs := run_s.final_state_view()
	t_total := 0.8
	assert math.abs(fs[0] - (0.5 + 1.5 * t_total * math.cos(theta0))) < 1e-10
	assert math.abs(fs[1] - (-0.2 + 1.5 * t_total * math.sin(theta0))) < 1e-10
	assert math.abs(fs[2] - theta0) < 1e-10

	// In-place rotation oracle: v_L = -1.0, v_R = +1.0, L = 0.5 => omega = 4.0 rad/s.
	init_r := [1.0, 2.0, 0.0]
	ctrl_r := [-1.0, 1.0]
	defer {
		unsafe {
			init_r.free()
			ctrl_r.free()
		}
	}
	mut sc_r := new_scenario(ScenarioConfig{
		scenario_id:     'law-dd-rot'
		model_name:      'diff_drive_2d'
		model_version:   '0.1.0'
		seed:            2
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      25
		initial_state:   init_r
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  ctrl_r
		sim_to_real_gap: law_gap(0.05)
	})!
	defer {
		sc_r.destroy()
	}
	mut run_r := run_scenario(mut ctx, pref, &sc_r, opts)!
	defer {
		run_r.destroy()
	}
	fr := run_r.final_state_view()
	assert math.abs(fr[0] - 1.0) < 1e-10
	assert math.abs(fr[1] - 2.0) < 1e-10
	assert math.abs(fr[2] - (4.0 * 0.5)) < 1e-10
}

fn test_law_receipt_roundtrip_and_tamper_invalidation() ! {
	mut pm := new_point_mass_provider(PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 1.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .rk4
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
		scenario_id:     'law-rcpt'
		model_name:      'point_mass_1d'
		model_version:   '0.1.0'
		seed:            11
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      10
		initial_state:   init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl
		sim_to_real_gap: law_gap(0.05)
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
		max_state_dim:  4
		max_state_norm: 100.0
		trace_mode:     .final_only
	})!
	mut rcpt := run.clone_receipt()!
	run.destroy()
	defer {
		rcpt.destroy()
	}

	sz := rcpt.encoded_size_bytes(.crc32c)!
	mut buf := []u8{len: sz, cap: sz}
	defer {
		unsafe { buf.free() }
	}
	_ = rcpt.encode_into(mut buf, .crc32c)!
	mut dec := decode_receipt(buf, .crc32c, u64(sz))!
	defer {
		dec.destroy()
	}
	dec.verify()!
	assert dec.safety_claim() == .no_safety_claim
	verify_replay_match(&rcpt, &dec)!

	// Flip last CRC byte -> decode_receipt fails with err_invalid_receipt.
	buf[sz - 1] ^= 0x80
	if mut bad := decode_receipt(buf, .crc32c, u64(sz)) {
		bad.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}
	buf[sz - 1] ^= 0x80

	// Valid outer CRC32C frame with mutated inner payload byte -> exercises full string decode,
	// inner SHA-256 verify() rejection, and clean 0-leak teardown under LSan!
	clim := codec.Limits{
		max_frame_bytes:   u64(sz)
		max_nesting_depth: 4
		max_elements:      64
		max_string_bytes:  512
	}
	frame, _ := codec.decode_frame(buf, .crc32c, clim)!
	mut inner_tampered := []u8{len: frame.payload.len, cap: frame.payload.len}
	defer {
		unsafe { inner_tampered.free() }
	}
	for i in 0 .. frame.payload.len {
		inner_tampered[i] = frame.payload[i]
	}
	// Flip a byte inside the inner payload's string/digest region while re-computing valid outer CRC32C.
	inner_tampered[inner_tampered.len - 1] ^= 0x01
	mut re_framed := []u8{len: sz, cap: sz}
	defer {
		unsafe { re_framed.free() }
	}
	_ = codec.encode_frame_into(mut re_framed, inner_tampered, .crc32c, clim)!
	if mut bad_inner := decode_receipt(re_framed, .crc32c, u64(sz)) {
		bad_inner.destroy()
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_receipt
		errors.destroy_error(err)
	}
}
