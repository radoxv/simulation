module main

import base.clock
import base.context as bctx
import base.errors
import codec
import drift_v
import kernels.random
import kernels.units
import math
import simulation
import simulation.robotics_sim
import x.json2

fn drift_gap(max_dt_s f64) robotics_sim.SimToRealGap {
	return robotics_sim.SimToRealGap{
		contact_model:           .none_kinematic
		actuation_model:         .ideal_instant
		sensor_noise_model:      .noiseless
		max_dt_s:                max_dt_s
		known_unmodeled_effects: 'friction, backlash'
	}
}

fn drift_fail_info(self voidptr) robotics_sim.ProviderInfo {
	_ = self
	return robotics_sim.ProviderInfo{
		provider_name:          'drift_fail_provider'
		provider_version:       '0.1.0'
		provider_config_digest: [32]u8{}
		state_dim:              1
		control_dim:            0
		deterministic:          true
		sim_to_real_gap:        drift_gap(1.0)
	}
}

fn drift_fail_reset(self voidptr, seed u64, algo random.Algorithm, initial_state []f64) ! {
	_ = self
	_ = seed
	_ = algo
	_ = initial_state
}

fn drift_nan_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = step_index
	_ = dt_s
	_ = control
	out_state[0] = math.nan()
}

fn drift_err_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = self
	_ = step_index
	_ = dt_s
	_ = control
	_ = out_state
	return errors.new_literal(robotics_sim.err_provider_failed, .unavailable, 'drift provider failure')
}

fn run_simulation_robotics_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := false
	mut err_code := ''
	mut category := ''
	mut category_sec := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut bool_out := false
	mut bool_sec := false

	match op {
		'point_mass_run_receipt' {
			seed_in := u64(ctx.when_int(case_id, 'int_input')!)
			steps_in := u32(ctx.when_int(case_id, 'int_arg')!)
			mut pm := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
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
			mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'drift-pm'
				model_name:      'point_mass_1d'
				model_version:   '0.1.0'
				seed:            seed_in
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      steps_in
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			mut run := robotics_sim.run_scenario(mut b_ctx, pm.as_provider_ref()!, &sc,
				robotics_sim.RunOptions{
					max_steps:      100
					max_state_dim:  4
					max_state_norm: 100.0
					trace_mode:     .final_only
				})!
			defer {
				run.destroy()
			}
			mut rcpt := run.clone_receipt()!
			defer {
				rcpt.destroy()
			}
			rcpt.verify()!
			rv := rcpt.view()
			rv.scenario_gap.validate()!
			rv.provider_gap.validate()!
			ok = true
			int_out = i64(rcpt.steps_completed())
			bool_out = rcpt.safety_claim() == .no_safety_claim
			bool_sec = math.abs(run.final_state_view()[0] - math.cos(2.0 * 0.5)) < 1e-4
		}
		'diff_drive_replay' {
			seed_in := u64(ctx.when_int(case_id, 'int_input')!)
			steps_in := u32(ctx.when_int(case_id, 'int_arg')!)
			mut dd := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
				wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
				max_wheel_speed_mps: 5.0
				max_dt_s:            0.05
				noise_sigma:         0.0
			})!
			defer {
				dd.destroy()
			}
			init := [0.0, 0.0, 0.0]
			ctrl := [1.0, 1.0]
			ctrl_b := [0.5, -0.5]
			defer {
				unsafe {
					init.free()
					ctrl.free()
					ctrl_b.free()
				}
			}
			mut sc1 := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'drift-dd-1'
				model_name:      'diff_drive_2d'
				model_version:   '0.1.0'
				seed:            seed_in
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.02, units.unit_second())!
				step_count:      steps_in
				initial_state:   init
				control_dim:     2
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc1.destroy()
			}
			mut sc_b := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'drift-dd-b'
				model_name:      'diff_drive_2d'
				model_version:   '0.1.0'
				seed:            seed_in + 1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.02, units.unit_second())!
				step_count:      10
				initial_state:   init
				control_dim:     2
				input_mode:      .constant_per_step
				control_inputs:  ctrl_b
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc_b.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			opts := robotics_sim.RunOptions{
				max_steps:      100
				max_state_dim:  4
				max_state_norm: 100.0
				trace_mode:     .final_only
			}
			pref := dd.as_provider_ref()!
			mut r1 := robotics_sim.run_scenario(mut b_ctx, pref, &sc1, opts)!
			mut rc1 := r1.clone_receipt()!
			int_out = i64(r1.steps_completed())
			bool_sec = math.abs(r1.final_state_view()[0] - (f64(steps_in) * 0.02)) < 1e-10
			r1.destroy()
			defer {
				rc1.destroy()
			}
			mut rb := robotics_sim.run_scenario(mut b_ctx, pref, &sc_b, opts)!
			rb.destroy()
			mut r2 := robotics_sim.run_scenario(mut b_ctx, pref, &sc1, opts)!
			mut rc2 := r2.clone_receipt()!
			r2.destroy()
			defer {
				rc2.destroy()
			}
			robotics_sim.verify_replay_match(&rc1, &rc2)!
			bool_out = true

			// Different seed with noise -> err_replay_mismatch (242010).
			mut dd_n := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
				wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
				max_wheel_speed_mps: 5.0
				max_dt_s:            0.05
				noise_sigma:         0.1
			})!
			defer {
				dd_n.destroy()
			}
			mut sc_n2 := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'drift-dd-1'
				model_name:      'diff_drive_2d'
				model_version:   '0.1.0'
				seed:            seed_in + 99
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.02, units.unit_second())!
				step_count:      steps_in
				initial_state:   init
				control_dim:     2
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc_n2.destroy()
			}
			mut rn1 := robotics_sim.run_scenario(mut b_ctx, dd_n.as_provider_ref()!, &sc1,
				opts)!
			mut rcn1 := rn1.clone_receipt()!
			rn1.destroy()
			defer {
				rcn1.destroy()
			}
			mut rn2 := robotics_sim.run_scenario(mut b_ctx, dd_n.as_provider_ref()!, &sc_n2,
				opts)!
			mut rcn2 := rn2.clone_receipt()!
			rn2.destroy()
			defer {
				rcn2.destroy()
			}
			if _ := robotics_sim.verify_replay_match(&rcn1, &rcn2) {
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
		}
		'receipt_roundtrip_tamper' {
			seed_in := u64(ctx.when_int(case_id, 'int_input')!)
			mut pm := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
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
			mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'drift-rcpt'
				model_name:      'point_mass_1d'
				model_version:   '0.1.0'
				seed:            seed_in
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      10
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			mut run := robotics_sim.run_scenario(mut b_ctx, pm.as_provider_ref()!, &sc,
				robotics_sim.RunOptions{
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
			mut short_buf := []u8{len: sz - 1, cap: sz - 1, init: u8(0x55)}
			defer {
				unsafe { short_buf.free() }
			}
			if _ := rcpt.encode_into(mut short_buf, .crc32c) {
			} else {
				bool_sec = errors.code_of(err) == robotics_sim.err_buffer_too_small
					&& short_buf[0] == 0x55
				errors.destroy_error(err)
			}
			mut buf := []u8{len: sz, cap: sz}
			defer {
				unsafe { buf.free() }
			}
			_ = rcpt.encode_into(mut buf, .crc32c)!
			mut dec := robotics_sim.decode_receipt(buf, .crc32c, u64(sz))!
			defer {
				dec.destroy()
			}
			robotics_sim.verify_replay_match(&rcpt, &dec)!
			bool_out = true
			buf[codec.frame_header_bytes + 4] ^= 0x01
			if mut bad := robotics_sim.decode_receipt(buf, .crc32c, u64(sz)) {
				bad.destroy()
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
		}
		'gap_mandatory_fail_closed' {
			init := [1.0, 0.0]
			ctrl := [0.0]
			defer {
				unsafe {
					init.free()
					ctrl.free()
				}
			}
			if mut sc_empty := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'bad-gap'
				model_name:      'm'
				model_version:   '1'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: robotics_sim.SimToRealGap{}
			}) {
				sc_empty.destroy()
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			if mut sc_dt := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'bad-dt'
				model_name:      'm'
				model_version:   '1'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.1, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			}) {
				sc_dt.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			mut zero_mass_ok := false
			if mut p_m := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
				mass_kg:   units.new_quantity(0.0, units.unit_kilogram())!
				stiffness: 1.0
				damping:   0.0
				max_dt_s:  0.05
				method:    .rk4
			}) {
				p_m.destroy()
			} else {
				zero_mass_ok = errors.code_of(err) == robotics_sim.err_invalid_config
				errors.destroy_error(err)
			}
			mut zero_wb_ok := false
			if mut p_d := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
				wheel_base_m:        units.new_quantity(0.0, units.unit_meter())!
				max_wheel_speed_mps: 1.0
				max_dt_s:            0.05
				noise_sigma:         0.0
			}) {
				p_d.destroy()
			} else {
				zero_wb_ok = errors.code_of(err) == robotics_sim.err_invalid_config
				errors.destroy_error(err)
			}
			bool_out = zero_mass_ok && zero_wb_ok
			if mut p_dv := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
				mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
				stiffness: 1.0
				damping:   0.5
				max_dt_s:  0.05
				method:    .velocity_verlet
			}) {
				p_dv.destroy()
			} else {
				bool_sec = errors.code_of(err) == robotics_sim.err_invalid_config
				errors.destroy_error(err)
			}
		}
		'scenario_units_and_dims' {
			init := [1.0, 0.0]
			ctrl := [0.0]
			defer {
				unsafe {
					init.free()
					ctrl.free()
				}
			}
			if mut sc_u := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'bad-unit'
				model_name:      'm'
				model_version:   '1'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_meter())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			}) {
				sc_u.destroy()
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			// Dimension mismatch between 2D scenario and 3D diff drive provider.
			mut dd := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
				wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
				max_wheel_speed_mps: 5.0
				max_dt_s:            0.05
				noise_sigma:         0.0
			})!
			defer {
				dd.destroy()
			}
			mut sc_dim := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'dim-mismatch'
				model_name:      'm'
				model_version:   '1'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc_dim.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			if mut r_dim := robotics_sim.run_scenario(mut b_ctx, dd.as_provider_ref()!, &sc_dim,
				robotics_sim.RunOptions{
					max_steps:      10
					max_state_dim:  8
					max_state_norm: 100.0
					trace_mode:     .final_only
				}) {
				r_dim.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			if mut p_u := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
				mass_kg:   units.new_quantity(1.0, units.unit_meter())!
				stiffness: 1.0
				damping:   0.0
				max_dt_s:  0.05
				method:    .rk4
			}) {
				p_u.destroy()
			} else {
				bool_out = errors.code_of(err) == robotics_sim.err_unit_mismatch
				errors.destroy_error(err)
			}
			if mut d_u := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
				wheel_base_m:        units.new_quantity(1.0, units.unit_second())!
				max_wheel_speed_mps: 1.0
				max_dt_s:            0.05
				noise_sigma:         0.0
			}) {
				d_u.destroy()
			} else {
				bool_sec = errors.code_of(err) == robotics_sim.err_unit_mismatch
				errors.destroy_error(err)
			}
		}
		'provider_failure_and_nan' {
			init := [1.0]
			empty_ctrl := []f64{}
			defer {
				unsafe { init.free() }
			}
			mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'fail-sc'
				model_name:      'm'
				model_version:   '1'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     0
				input_mode:      .constant_per_step
				control_inputs:  empty_ctrl
				sim_to_real_gap: drift_gap(1.0)
			})!
			defer {
				sc.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			opts := robotics_sim.RunOptions{
				max_steps:      10
				max_state_dim:  4
				max_state_norm: 100.0
				trace_mode:     .full_trajectory
			}
			mut nan_rejected := false
			mut err_rejected := false
			nan_ref := robotics_sim.new_provider_ref(unsafe { nil }, drift_fail_info,
				drift_fail_reset, drift_nan_step)!
			if mut r_nan := robotics_sim.run_scenario(mut b_ctx, nan_ref, &sc, opts) {
				r_nan.destroy()
			} else {
				nan_rejected = true
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			err_ref := robotics_sim.new_provider_ref(unsafe { nil }, drift_fail_info,
				drift_fail_reset, drift_err_step)!
			if mut r_err := robotics_sim.run_scenario(mut b_ctx, err_ref, &sc, opts) {
				r_err.destroy()
			} else {
				err_rejected = true
				int_out = i64(errors.code_of(err))
				category_sec = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			bool_out = nan_rejected && err_rejected && sc.is_initialized()
		}
		'stability_and_step_limit' {
			mut pm := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
				mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
				stiffness: 4.0
				damping:   0.0
				max_dt_s:  0.05
				method:    .rk4
			})!
			defer {
				pm.destroy()
			}
			init := [10.0, 0.0]
			ctrl := [0.0]
			defer {
				unsafe {
					init.free()
					ctrl.free()
				}
			}
			mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'stab-lim'
				model_name:      'point_mass_1d'
				model_version:   '0.1.0'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc.destroy()
			}
			mut b_ctx := bctx.background()
			defer {
				b_ctx.destroy()
			}
			pref := pm.as_provider_ref()!
			if mut r_stab := robotics_sim.run_scenario(mut b_ctx, pref, &sc, robotics_sim.RunOptions{
				max_steps:      10
				max_state_dim:  4
				max_state_norm: 5.0
				trace_mode:     .final_only
			}) {
				r_stab.destroy()
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			if mut r_lim := robotics_sim.run_scenario(mut b_ctx, pref, &sc, robotics_sim.RunOptions{
				max_steps:      3
				max_state_dim:  4
				max_state_norm: 1000.0
				trace_mode:     .final_only
			}) {
				r_lim.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				category_sec = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			bool_out = err_code != '${int_out}'
		}
		'robosim_context_cancel' {
			mut pm := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
				mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
				stiffness: 4.0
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
			mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
				scenario_id:     'ctx-sc'
				model_name:      'point_mass_1d'
				model_version:   '0.1.0'
				seed:            1
				rng_algorithm:   .pcg32_v1
				dt:              units.new_quantity(0.01, units.unit_second())!
				step_count:      5
				initial_state:   init
				control_dim:     1
				input_mode:      .constant_per_step
				control_inputs:  ctrl
				sim_to_real_gap: drift_gap(0.05)
			})!
			defer {
				sc.destroy()
			}
			mut root_ctx := bctx.background()
			defer {
				root_ctx.destroy()
			}
			mut c_ctx, mut cancel := bctx.with_cancel_bounded(mut root_ctx, 4, 4)!
			defer {
				cancel.close()
				c_ctx.destroy()
			}
			cancel.cancel()
			opts := robotics_sim.RunOptions{
				max_steps:      10
				max_state_dim:  4
				max_state_norm: 100.0
				trace_mode:     .final_only
			}
			pref := pm.as_provider_ref()!
			if mut r_can := robotics_sim.run_scenario(mut c_ctx, pref, &sc, opts) {
				r_can.destroy()
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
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
			if mut r_dl := robotics_sim.run_scenario(mut dl_ctx, pref, &sc, opts) {
				r_dl.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				category_sec = errors.category_of(err).str()
				errors.destroy_error(err)
			}
		}
		'robosim_zero_and_unset' {
			if _ := robotics_sim.new_provider_ref(unsafe { nil }, unsafe { nil }, unsafe { nil },
				unsafe { nil })
			{
			} else {
				err_code = '${errors.code_of(err)}'
				category = errors.category_of(err).str()
				errors.destroy_error(err)
			}
			if _ := (robotics_sim.RunOptions{}).validate() {
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			sc_zero := robotics_sim.Scenario{}
			if _ := sc_zero.digest() {
			} else {
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
		}
		else {
			return error('unsupported operation: ${op}')
		}
	}

	mut obs_map := map[string]json2.Any{}
	obs_map['ok'] = json2.Any(ok)
	obs_map['error_code'] = json2.Any(err_code)
	obs_map['category'] = json2.Any(category)
	obs_map['category_secondary'] = json2.Any(category_sec)
	obs_map['int_output'] = json2.Any(int_out)
	obs_map['int_secondary'] = json2.Any(int_sec)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, []string{})
	}
}

fn test_simulation_robotics_contract() ! {
	cases := [
		'robosim-point-mass-deterministic-run-and-receipt',
		'robosim-diff-drive-kinematics-and-replay-match',
		'robosim-receipt-codec-roundtrip-and-tamper-rejected',
		'robosim-sim-to-real-gap-mandatory-fail-closed',
		'robosim-scenario-units-and-dimension-mismatch-rejected',
		'robosim-provider-failure-and-nan-state-rejected',
		'robosim-stability-norm-and-step-limit-rejected',
		'robosim-context-cancellation-halts-run',
		'robosim-zero-value-and-unset-policy-rejected',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'simulation-robotics'
		test:     'tools.drift.tests.simulation_robotics_drift_test#test_simulation_robotics_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_simulation_robotics_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
