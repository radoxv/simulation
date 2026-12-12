module main

import base.clock
import base.context as bctx
import base.errors
import kernels.units
import simulation
import simulation.engine
import simulation.robotics_sim

fn example_des_step(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {
	unsafe {
		mut count := &int(self)
		*count = *count + 1
	}
	assert ev.time_ns == sim.now_ns()
}

fn run_example() ! {
	assert simulation.version == '0.1.0'
	mut vclk := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
		initial_mono_ns:  1_000
		max_advance_ns:   1_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!
	defer {
		vclk.destroy()
	}
	_ = vclk.advance_ns(500)!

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
	_ = des.advance(mut ctx, 200, 16, model)!

	mut prov := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 4.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		prov.destroy()
	}
	init_state := [1.0, 0.0]
	defer {
		unsafe { init_state.free() }
	}
	ctrl := [0.0]
	defer {
		unsafe { ctrl.free() }
	}
	mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
		scenario_id:     'example-osc'
		model_name:      'point_mass_1d'
		model_version:   '1.0.0'
		seed:            7
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      50
		initial_state:   init_state
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl
		sim_to_real_gap: robotics_sim.SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                0.05
			known_unmodeled_effects: 'friction, backlash, actuator latency'
		}
	})!
	defer {
		sc.destroy()
	}
	pref := prov.as_provider_ref()!
	mut sim_run := robotics_sim.run_scenario(mut ctx, pref, &sc, robotics_sim.RunOptions{
		max_steps:      100
		max_state_dim:  8
		max_state_norm: 1000.0
		trace_mode:     .final_only
	})!
	defer {
		sim_run.destroy()
	}
	mut rcpt := sim_run.clone_receipt()!
	defer {
		rcpt.destroy()
	}
	rcpt.verify()!
}

fn main() {
	run_example() or {
		errors.destroy_error(err)
		eprintln('simulation example failed')
		exit(1)
	}
}
