module main

import base.clock
import base.context as bctx
import base.errors
import kernels
import kernels.units
import memory
import simulation
import simulation.engine
import simulation.robotics_sim
import tasks.schedule

fn wheel_job_cb(mut ctx bctx.Context, user_data voidptr) ! {
	_ = ctx
	unsafe {
		mut hits := &int(user_data)
		*hits = *hits + 1
	}
}

fn sim_harness_step(mut sim simulation.Sim, step_idx u64, user_data voidptr) !simulation.StepControl {
	_ = user_data
	if step_idx == 0 {
		mut msg := [u8(`p`), `i`, `n`, `g`]
		defer {
			unsafe { msg.free() }
		}
		_ = sim.net_send(0, 1, msg)!
		mut sec0 := []u8{len: 64, cap: 64, init: u8(0x41)}
		defer {
			unsafe { sec0.free() }
		}
		_ = sim.disk_write_sector(0, sec0)!
		_ = sim.disk_fsync()!
	} else if step_idx == 1 {
		mut sec1 := []u8{len: 64, cap: 64, init: u8(0x42)}
		defer {
			unsafe { sec1.free() }
		}
		_ = sim.disk_write_sector(1, sec1)!
	}
	mut pkt, st := sim.net_try_deliver()!
	defer {
		pkt.destroy()
	}
	_ = st
	if step_idx >= 3 {
		return simulation.StepControl.stop_reached
	}
	return simulation.StepControl.continue_sim
}

fn sim_safety_ok(sim &simulation.Sim, user_data voidptr) ! {
	_ = sim
	_ = user_data
}

fn sim_liveness_done(sim &simulation.Sim, user_data voidptr) bool {
	_ = user_data
	return sim.now_ns() >= 300
}

fn example_des_step(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {
	unsafe {
		mut count := &int(self)
		*count = *count + 1
	}
	assert ev.time_ns == sim.now_ns()
}

fn oscillator_accel(t f64, q []f64, mut a []f64, user_data voidptr) ! {
	_ = t
	_ = user_data
	// d^2q/dt^2 = -omega^2 * q with omega = 2.0
	a[0] = -4.0 * q[0]
}

fn run_clock_and_scheduler() ! {
	mut vclk := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
		initial_mono_ns:  1_000
		max_advance_ns:   1_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!
	defer {
		vclk.destroy()
	}
	msrc := vclk.monotonic_source()!
	mut ctx := bctx.background_with_clock(msrc)!
	defer {
		ctx.destroy()
	}
	mut sched := schedule.new_wheel_scheduler(schedule.WheelSchedulerConfig{
		max_jobs:    8
		wheel_slots: 16
		tick_ns:     100
		max_catchup: 4
		clock:       msrc
	})!
	defer {
		sched.destroy()
	}
	mut fired := 0
	_ = sched.after(250, wheel_job_cb, voidptr(&fired))!
	_ = vclk.advance_ns(300)!
	rep := sched.tick(mut ctx)!
	assert rep.fired == 1 && fired == 1
	sched.close()
}

fn run_sim_harness_showcase() ! {
	cfg := simulation.SimConfig{
		build_tag:               'example-v1'
		seed:                    42
		rng_algorithm:           .pcg32_v1
		clock:                   simulation.VirtualClockConfig{
			initial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
			initial_mono_ns:  0
			max_advance_ns:   1_000_000
			wall_skew_policy: .forbid_wall_jumps
		}
		faults:                  simulation.FaultInjectorConfig{
			max_rules:         8
			max_custom_points: 4
			max_tag_bytes:     64
		}
		trace_checksum:          .crc32c
		max_trace_entries:       64
		max_trace_payload_bytes: 256
		max_tag_bytes:           64
		net_mode:                .enabled
		net:                     simulation.NetConfig{
			node_count:        2
			max_in_flight:     8
			max_payload_bytes: 128
			base_latency_ns:   50
			max_jitter_ns:     0
			delivery_order:    .timestamp_stable
		}
		disk_mode:               .enabled
		disk:                    simulation.DiskConfig{
			sector_size:        64
			sector_count:       4
			max_pending_writes: 4
			crash_policy:       .drop_all_unflushed
		}
	}
	mut s1 := simulation.new_sim(cfg)!
	defer {
		s1.destroy()
	}
	s1.declare_fault_point('custom-hook')!
	s1.inject_fault(simulation.FaultRule{
		rule_id:         1
		point:           .custom
		point_tag:       'custom-hook'
		kind:            .fail_error
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	})!
	dec := s1.evaluate_fault(.custom, 'custom-hook')!
	assert dec.triggered
	s1.net_partition(0, 1)!
	assert s1.net_is_partitioned(0, 1)
	s1.net_heal(0, 1)!
	mut root_ctx := bctx.background()
	defer {
		root_ctx.destroy()
	}
	r1 := s1.run(mut root_ctx, simulation.SimRunOptions{
		max_steps:           10
		max_virtual_time_ns: 1_000
		step_advance_ns:     100
		safety_policy:       .check_every_step
		liveness_policy:     .require_before_end
	}, sim_harness_step, sim_safety_ok, sim_liveness_done, unsafe { nil })!
	assert r1.liveness_satisfied
	crash := s1.disk_simulate_crash()!
	_ = crash
	t_size := s1.encoded_trace_size_bytes()!
	mut t_buf := []u8{len: t_size, cap: t_size}
	defer {
		unsafe { t_buf.free() }
	}
	_ = s1.encode_trace_into(mut t_buf)!
	mut decoded := simulation.decode_trace(t_buf, .crc32c, simulation.TraceDecodeLimits{
		max_frame_bytes:   u64(t_size) + 64
		max_entries:       64
		max_payload_bytes: 256
		max_tag_bytes:     64
	})!
	defer {
		decoded.destroy()
	}
	rep := s1.replay_verify(&decoded, .exact_strict)!
	assert rep.matched

	v2_opts := simulation.TraceV2Options{
		checkpoint_interval: 4
	}
	v2_size := s1.trace_view().encoded_v2_size_bytes(v2_opts)!
	mut v2_buf := []u8{len: v2_size, cap: v2_size}
	defer {
		unsafe { v2_buf.free() }
	}
	_ = s1.trace_view().encode_v2_into(mut v2_buf, v2_opts)!
	v2_limits := simulation.TraceDecodeLimits{
		max_frame_bytes:   u64(v2_size) + 64
		max_entries:       64
		max_payload_bytes: 256
		max_tag_bytes:     64
	}
	mut decoded_v2 := simulation.decode_trace(v2_buf, .crc32c, v2_limits)!
	defer {
		decoded_v2.destroy()
	}
	rep_v2 := s1.replay_verify(&decoded_v2, .exact_strict)!
	assert rep_v2.matched
	v2_idx := simulation.open_trace_v2_index(v2_buf, .crc32c, v2_limits)!
	seek_res := v2_idx.seek_time_ns(0)!
	assert seek_res.found && seek_res.index == 0
}

fn run_engine_and_integrator() ! {
	mut des := engine.new_simulation(engine.EngineConfig{
		seed:              42
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        16
		max_payload_bytes: 64
		tie_break_policy:  .priority_then_fifo
	})!
	defer {
		des.destroy()
	}
	empty_p := []u8{}
	_ = des.schedule(engine.EventSpec{
		time_ns:   100
		priority:  1
		kind:      1
		target_id: 1
		payload:   empty_p
	})!
	mut dispatched := 0
	model := engine.new_model_ref(voidptr(&dispatched), example_des_step)!
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	_ = des.advance(mut ctx, 200, 16, model)!
	assert dispatched == 1

	mut ig := engine.new_integrator(engine.IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     kernels.NanPolicy.reject
		alias_policy:   memory.AliasPolicy.forbid_overlap
		max_dt:         0.1
		max_state_norm: 100.0
	})!
	defer {
		ig.destroy()
	}
	mut y := [1.0, 0.0]
	mut y_next := [0.0, 0.0]
	defer {
		unsafe {
			y.free()
			y_next.free()
		}
	}
	diag := ig.step_hamiltonian_into(y, 0.0, 0.01, mut y_next, oscillator_accel, unsafe { nil })!
	assert diag.evals_count > 0
}

fn run_robotics_providers() ! {
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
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
	pm_init := [1.0, 0.0]
	pm_ctrl := [0.0]
	defer {
		unsafe {
			pm_init.free()
			pm_ctrl.free()
		}
	}
	mut sc_pm := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
		scenario_id:     'example-osc'
		model_name:      'point_mass_1d'
		model_version:   '1.0.0'
		seed:            7
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      50
		initial_state:   pm_init
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  pm_ctrl
		sim_to_real_gap: robotics_sim.SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                0.05
			known_unmodeled_effects: 'friction, backlash, actuator latency'
		}
	})!
	defer {
		sc_pm.destroy()
	}
	mut pm_run := robotics_sim.run_scenario(mut ctx, pm.as_provider_ref()!, &sc_pm, robotics_sim.RunOptions{
		max_steps:      100
		max_state_dim:  8
		max_state_norm: 1000.0
		trace_mode:     .final_only
	})!
	mut pm_rcpt := pm_run.clone_receipt()!
	pm_run.destroy()
	defer {
		pm_rcpt.destroy()
	}
	pm_rcpt.verify()!

	mut dd := robotics_sim.new_diff_drive_provider(robotics_sim.DiffDriveConfig{
		wheel_base_m:        units.new_quantity(0.5, units.unit_meter())!
		max_wheel_speed_mps: 5.0
		max_dt_s:            0.05
		noise_sigma:         0.0
	})!
	defer {
		dd.destroy()
	}
	dd_init := [0.0, 0.0, 0.0]
	dd_ctrl := [1.0, 1.0]
	defer {
		unsafe {
			dd_init.free()
			dd_ctrl.free()
		}
	}
	mut sc_dd := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
		scenario_id:     'example-dd'
		model_name:      'diff_drive_2d'
		model_version:   '1.0.0'
		seed:            19
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.02, units.unit_second())!
		step_count:      25
		initial_state:   dd_init
		control_dim:     2
		input_mode:      .constant_per_step
		control_inputs:  dd_ctrl
		sim_to_real_gap: robotics_sim.SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .saturated_torque
			sensor_noise_model:      .noiseless
			max_dt_s:                0.05
			known_unmodeled_effects: 'wheel slip, tire compliance'
		}
	})!
	defer {
		sc_dd.destroy()
	}
	mut dd_run := robotics_sim.run_scenario(mut ctx, dd.as_provider_ref()!, &sc_dd, robotics_sim.RunOptions{
		max_steps:      100
		max_state_dim:  8
		max_state_norm: 1000.0
		trace_mode:     .full_trajectory
	})!
	mut dd_rcpt := dd_run.clone_receipt()!
	dd_run.destroy()
	defer {
		dd_rcpt.destroy()
	}
	dd_rcpt.verify()!
	assert dd_rcpt.safety_claim() == .no_safety_claim
}

fn run_example() ! {
	assert simulation.version == '0.2.1'
	run_clock_and_scheduler()!
	run_sim_harness_showcase()!
	run_engine_and_integrator()!
	run_robotics_providers()!
}

fn main() {
	run_example() or {
		errors.destroy_error(err)
		eprintln('simulation example failed')
		exit(1)
	}
}
