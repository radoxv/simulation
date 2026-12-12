module engine

import base.context as bctx
import base.errors
import kernels.units
import math
import simulation

struct TestDispatchLog {
mut:
	tags      []string
	reentrant int
	self_h    EventHandle
	self_res  bool
}

fn log_dispatch_cb(self voidptr, mut sim Simulation, ev EventView) ! {
	unsafe {
		mut log := &TestDispatchLog(self)
		log.tags << ev.payload.bytestr()
		_ = sim.now_ns()
	}
}

fn self_sched_cb(self voidptr, mut sim Simulation, ev EventView) ! {
	unsafe {
		mut log := &TestDispatchLog(self)
		log.tags << ev.payload.bytestr()
		mut bg := bctx.background()
		if _ := sim.step(mut bg, ModelRef{}) {
		} else {
			log.reentrant = errors.code_of(err)
			errors.destroy_error(err)
		}
		if res := sim.cancel(log.self_h) {
			log.self_res = res
		} else {
			errors.destroy_error(err)
		}
		if sim.revision().value() < 4 {
			ms := units.new_quantity(5.0, units.unit_millisecond())!
			empty_p := []u8{}
			_ = sim.schedule_after_quantity(ms, 0, 1, 1, empty_p)!
		}
	}
}

fn decay_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	for i in 0 .. y.len {
		dy[i] = -y[i]
	}
}

fn nan_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	_ = y
	dy[0] = math.nan()
	if dy.len > 1 {
		dy[1] = 0.0
	}
}

fn blowup_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	for i in 0 .. y.len {
		dy[i] = 1000.0 * (y[i] + 1.0)
	}
}

fn test_engine_config_and_zero_values() ! {
	if _ := new_simulation(EngineConfig{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if _ := new_model_ref(unsafe { nil }, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_model
		errors.destroy_error(err)
	}
	mut zero_sim := Simulation{}
	assert !zero_sim.is_initialized()
	assert zero_sim.pending_count() == 0
	assert zero_sim.next_event_ns() == none
	empty_p := []u8{}
	if _ := zero_sim.schedule(EventSpec{ time_ns: 10, payload: empty_p }) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	if _ := zero_sim.cancel(EventHandle{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	mut bg := bctx.background()
	mdl := new_model_ref(unsafe { nil }, log_dispatch_cb)!
	if _ := zero_sim.step(mut bg, mdl) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	zero_sim.destroy()
	zero_sim.destroy()
}

fn expect_cancel(mut s Simulation, h EventHandle, expected bool) ! {
	got := s.cancel(h)!
	assert got == expected
}

fn test_des_tie_break_priority_and_fifo() ! {
	mut sim := new_simulation(EngineConfig{
		seed:              1
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        8
		max_payload_bytes: 32
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }

	p2s1 := 'p2-s1'.bytes()
	p1s2 := 'p1-s2'.bytes()
	p2s3 := 'p2-s3'.bytes()
	defer {
		unsafe {
			p2s1.free()
			p1s2.free()
			p2s3.free()
		}
	}
	_ = sim.schedule(EventSpec{ time_ns: 100, priority: 2, payload: p2s1 })!
	_ = sim.schedule(EventSpec{ time_ns: 100, priority: 1, payload: p1s2 })!
	_ = sim.schedule(EventSpec{ time_ns: 100, priority: 2, payload: p2s3 })!
	assert sim.next_event_ns() or { u64(0) } == 100

	mut log := TestDispatchLog{
		tags: []string{cap: 3}
	}
	defer {
		unsafe {
			log.tags.free()
		}
	}
	mdl := new_model_ref(voidptr(&log), log_dispatch_cb)!
	mut bg := bctx.background()
	rep := sim.advance(mut bg, 100, 10, mdl)!
	assert rep.events_dispatched == 3
	assert !rep.hit_event_limit
	assert log.tags.len == 3 && log.tags[0] == 'p1-s2' && log.tags[1] == 'p2-s1'
		&& log.tags[2] == 'p2-s3'
	assert sim.next_event_ns() == none

	mut sim_fifo := new_simulation(EngineConfig{
		seed:              1
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        8
		max_payload_bytes: 32
		tie_break_policy:  .fifo_only
	})!
	defer { sim_fifo.destroy() }
	_ = sim_fifo.schedule(EventSpec{ time_ns: 100, priority: 2, payload: p2s1 })!
	_ = sim_fifo.schedule(EventSpec{ time_ns: 100, priority: 1, payload: p1s2 })!
	_ = sim_fifo.schedule(EventSpec{ time_ns: 100, priority: 2, payload: p2s3 })!

	mut log2 := TestDispatchLog{
		tags: []string{cap: 3}
	}
	defer {
		unsafe {
			log2.tags.free()
		}
	}
	mdl2 := new_model_ref(voidptr(&log2), log_dispatch_cb)!
	_ = sim_fifo.advance(mut bg, 100, 10, mdl2)!
	assert log2.tags.len == 3 && log2.tags[0] == 'p2-s1' && log2.tags[1] == 'p1-s2'
		&& log2.tags[2] == 'p2-s3'
}

fn test_des_cancel_cross_engine_and_compaction() ! {
	mut sim := new_simulation(EngineConfig{
		seed:              7
		rng_algorithm:     .xoshiro256ss_v1
		initial_time_ns:   0
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }
	mut other := new_simulation(EngineConfig{
		seed:              8
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .fifo_only
	})!
	defer { other.destroy() }

	empty_p := []u8{}
	// Keep an earlier anchor at top of heap so canceled later entries remain as
	// non-top tombstones and exercise automatic compact_heap().
	anchor := sim.schedule(EventSpec{ time_ns: 50, payload: empty_p })!
	for i in 0 .. 20 {
		h := sim.schedule(EventSpec{ time_ns: u64(100 + i), payload: empty_p })!
		expect_cancel(mut sim, h, true)!
		expect_cancel(mut sim, h, false)!
		assert sim.next_event_ns() or { u64(0) } == 50
	}
	expect_cancel(mut sim, anchor, true)!
	assert sim.next_event_ns() == none
	for i in 0 .. 4 {
		_ = sim.schedule(EventSpec{ time_ns: u64(200 + i), payload: empty_p })!
	}
	assert sim.pending_count() == 4
	assert sim.stats().compactions > 0

	if _ := sim.schedule(EventSpec{ time_ns: 300, payload: empty_p }) {
		assert false
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	foreign_h := other.schedule(EventSpec{ time_ns: 50, payload: empty_p })!
	if _ := sim.cancel(foreign_h) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_event
		errors.destroy_error(err)
	}
}

fn test_des_self_schedule_max_events_1_and_units() ! {
	mut sim := new_simulation(EngineConfig{
		seed:              42
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        1
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }

	mut log := TestDispatchLog{
		tags: []string{cap: 4}
	}
	defer {
		unsafe {
			log.tags.free()
		}
	}
	root_p := 'root'.bytes()
	defer {
		unsafe {
			root_p.free()
		}
	}
	log.self_h = sim.schedule(EventSpec{ time_ns: 1_000_000, payload: root_p })!
	mdl := new_model_ref(voidptr(&log), self_sched_cb)!
	mut bg := bctx.background()
	rep := sim.advance(mut bg, 25_000_000, 10, mdl)!
	assert rep.events_dispatched == 4
	assert sim.revision().value() == 4
	assert log.reentrant == err_reentrant_call
	assert !log.self_res
	assert sim.step(mut bg, mdl)! == .idle

	empty_p := []u8{}
	bad_q := units.new_quantity(1.0, units.unit_meter())!
	if _ := sim.schedule_after_quantity(bad_q, 0, 1, 1, empty_p) {
		assert false
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}
}

fn test_des_advance_traced_and_context_deadline() ! {
	mut sim := new_simulation(EngineConfig{
		seed:              11
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   100
		max_events:        8
		max_payload_bytes: 32
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }

	empty_p := []u8{}
	_ = sim.schedule(EventSpec{ time_ns: 150, target_id: 1, kind: 10, payload: empty_p })!
	_ = sim.schedule(EventSpec{ time_ns: 200, target_id: 2, kind: 20, payload: empty_p })!
	_ = sim.schedule(EventSpec{ time_ns: 300, target_id: 3, kind: 30, payload: empty_p })!

	mut trace := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'test'
		seed:              11
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       4
		max_payload_bytes: 32
		max_tag_bytes:     32
	})!
	defer { trace.destroy() }

	mut log := TestDispatchLog{
		tags: []string{cap: 4}
	}
	defer {
		unsafe {
			log.tags.free()
		}
	}
	mdl := new_model_ref(voidptr(&log), log_dispatch_cb)!
	mut bg := bctx.background()
	rep := sim.advance_traced(mut bg, 500, 2, mdl, mut trace)!
	assert rep.events_dispatched == 2
	assert rep.hit_event_limit
	assert trace.len() == 2

	msrc := sim.clock_monotonic_source()!
	mut root_ctx := bctx.background_with_clock(msrc)!
	defer { root_ctx.destroy() }
	mut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut root_ctx, 250, 2, 2)!
	defer {
		dl_cancel.close()
		dl_ctx.destroy()
	}
	if _ := sim.advance(mut dl_ctx, 400, 4, mdl) {
		assert false
	} else {
		assert errors.code_of(err) == err_deadline_exceeded
		errors.destroy_error(err)
	}
}

fn test_integrator_config_zero_and_method_mismatch() ! {
	if _ := new_integrator(IntegratorConfig{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if _ := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            3
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.1
		max_state_norm: 100.0
	}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	mut zero_ig := Integrator{}
	assert !zero_ig.is_initialized()
	mut s1 := [1.0]
	mut dst := [0.0]
	defer {
		unsafe {
			s1.free()
			dst.free()
		}
	}
	if _ := zero_ig.step_into(s1, 0.0, 0.1, mut dst, decay_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	zero_ig.destroy()

	mut ig_rk4 := new_integrator(IntegratorConfig{
		method:         .rk4
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.5
		max_state_norm: 100.0
	})!
	defer { ig_rk4.destroy() }
	mut s2 := [1.0, 0.0]
	mut d2 := [0.0, 0.0]
	defer {
		unsafe {
			s2.free()
			d2.free()
		}
	}
	if _ := ig_rk4.step_hamiltonian_into(s2, 0.0, 0.1, mut d2, fn (_ f64, q []f64, mut a []f64, _ voidptr) ! {
		a[0] = -q[0]
	}, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_integrator_overlap_underflow_nan_stability_atomic() ! {
	mut ig := new_integrator(IntegratorConfig{
		method:         .rk4
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.5
		max_state_norm: 10.0
	})!
	defer { ig.destroy() }

	mut buf := [1.0, 2.0, 3.0]
	defer {
		unsafe {
			buf.free()
		}
	}
	if _ := ig.step_into(buf[0..2], 0.0, 0.1, mut buf[1..3], decay_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_overlap_denied
		errors.destroy_error(err)
	}
	assert buf[1] == 2.0 && buf[2] == 3.0

	mut ig_alias := new_integrator(IntegratorConfig{
		method:         .euler
		dim:            2
		nan_policy:     .reject
		alias_policy:   .allow_overlap
		max_dt:         0.5
		max_state_norm: 10.0
	})!
	defer { ig_alias.destroy() }
	mut aliased := [1.0, 2.0]
	defer {
		unsafe {
			aliased.free()
		}
	}
	diag := ig_alias.step_into(aliased, 0.0, 0.1, mut aliased, decay_deriv, unsafe { nil })!
	assert math.abs(aliased[0] - 0.9) < 1e-12 && math.abs(aliased[1] - 1.8) < 1e-12
	assert diag.evals_count == 1

	mut st := [1.0, 0.0]
	mut dst := [999.0, -999.0]
	defer {
		unsafe {
			st.free()
			dst.free()
		}
	}
	if _ := ig.step_into(st, 1e16, 1e-6, mut dst, decay_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_step_size
		errors.destroy_error(err)
	}
	assert dst[0] == 999.0 && dst[1] == -999.0

	if _ := ig.step_into(st, 0.0, 0.1, mut dst, nan_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}
	assert dst[0] == 999.0 && dst[1] == -999.0

	if _ := ig.step_into(st, 0.0, 0.1, mut dst, blowup_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_stability_exceeded
		errors.destroy_error(err)
	}
	assert dst[0] == 999.0 && dst[1] == -999.0

	bad_t := units.new_quantity(1.0, units.unit_meter())!
	good_dt := units.new_quantity(0.1, units.unit_second())!
	if _ := ig.step_quantity_into(st, bad_t, good_dt, mut dst, decay_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}
}

fn const_large_deriv(_ f64, _ []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = math.ldexp(1.0, 52)
}

fn destroy_in_cb(self voidptr, mut sim Simulation, _ EventView) ! {
	unsafe {
		mut hits := &int(self)
		*hits = *hits + 1
	}
	sim.destroy()
}

fn test_des_traced_past_timestamp_step_deadline_deferred_destroy_and_rk4_subnormal() ! {
	// 1. advance_traced rejects event older than trace.last_time_ns() atomically without losing event!
	mut sim := new_simulation(EngineConfig{
		seed:              1
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   50
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }
	empty_p := []u8{}
	h := sim.schedule(EventSpec{ time_ns: 100, kind: 1, target_id: 1, payload: empty_p })!
	mut tr := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'past-tr'
		seed:              1
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       4
		max_payload_bytes: 16
		max_tag_bytes:     16
	})!
	defer { tr.destroy() }
	_ = tr.record(200, .clock_advance, 0, 0, empty_p)!
	mut log := TestDispatchLog{
		tags: []string{cap: 2}
	}
	defer {
		unsafe { log.tags.free() }
	}
	mdl := new_model_ref(voidptr(&log), log_dispatch_cb)!
	mut bg := bctx.background()
	if _ := sim.advance_traced(mut bg, 150, 4, mdl, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == err_past_time
		errors.destroy_error(err)
	}
	assert sim.now_ns() == 50 && sim.pending_count() == 1 && sim.revision().value() == 0
		&& log.tags.len == 0

	// 2. step() honors same-clock virtual deadline before dispatching event at t=100 >= dl=80!
	msrc := sim.clock_monotonic_source()!
	mut clk_ctx := bctx.background_with_clock(msrc)!
	defer { clk_ctx.destroy() }
	mut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut clk_ctx, 80, 2, 2)!
	defer {
		dl_cancel.close()
		dl_ctx.destroy()
	}
	if _ := sim.step(mut dl_ctx, mdl) {
		assert false
	} else {
		assert errors.code_of(err) == err_deadline_exceeded
		errors.destroy_error(err)
	}
	assert sim.pending_count() == 1 && sim.now_ns() == 50
	expect_cancel(mut sim, h, true)!

	// 3. Deferred destroy() inside ModelRef during advance() returns clean AdvanceReport.
	mut dsim := new_simulation(EngineConfig{
		seed:              2
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .fifo_only
	})!
	defer { dsim.destroy() }
	_ = dsim.schedule(EventSpec{ time_ns: 10, payload: empty_p })!
	_ = dsim.schedule(EventSpec{ time_ns: 20, payload: empty_p })!
	mut hits := 0
	dmdl := new_model_ref(voidptr(&hits), destroy_in_cb)!
	drep := dsim.advance(mut bg, 100, 4, dmdl)!
	assert drep.events_dispatched == 1 && drep.final_time_ns == 10 && hits == 1
		&& !dsim.is_initialized()

	// 4. RK4 scaled increment handles subnormal dt * large constant derivative without underflow.
	mut ig := new_integrator(IntegratorConfig{
		method:         .rk4
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1.0
		max_state_norm: 10.0
	})!
	defer { ig.destroy() }
	st0 := [0.0]
	mut out := [0.0]
	defer {
		unsafe {
			st0.free()
			out.free()
		}
	}
	dt_sub := math.ldexp(1.0, -1074)
	_ = ig.step_into(st0, 0.0, dt_sub, mut out, const_large_deriv, unsafe { nil })!
	expected := math.ldexp(1.0, -1022)
	assert out[0] > 0.0 && math.abs(out[0] - expected) <= expected * 1e-12
}

fn unit_spring_accel(_ f64, q []f64, mut a []f64, _ voidptr) ! {
	a[0] = -q[0]
}

fn test_symplectic_euler_hamiltonian_overlap_and_step_quantity_valid() ! {
	// 1. Symplectic Euler updates v_next = v + dt*a(q), then q_next = q + dt*v_next (distinct from explicit Euler!).
	mut ig_se := new_integrator(IntegratorConfig{
		method:         .symplectic_euler
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.5
		max_state_norm: 100.0
	})!
	defer { ig_se.destroy() }
	st := [1.0, 0.0]
	mut dst := [0.0, 0.0]
	defer {
		unsafe {
			st.free()
			dst.free()
		}
	}
	diag := ig_se.step_hamiltonian_into(st, 0.0, 0.1, mut dst, unit_spring_accel, unsafe { nil })!
	assert diag.evals_count == 1
	// v_next = 0 + 0.1 * (-1) = -0.1; q_next = 1.0 + 0.1 * (-0.1) = 0.99 (explicit Euler would give 1.0!).
	assert math.abs(dst[1] - (-0.1)) < 1e-12
	assert math.abs(dst[0] - 0.99) < 1e-12

	// Overlap denied on step_hamiltonian_into under .forbid_overlap.
	mut aliased := [1.0, 0.0]
	defer { unsafe { aliased.free() } }
	if _ := ig_se.step_hamiltonian_into(aliased, 0.0, 0.1, mut aliased, unit_spring_accel,
		unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_overlap_denied
		errors.destroy_error(err)
	}
	assert aliased[0] == 1.0 && aliased[1] == 0.0

	// 2. Valid step_quantity_into with SI millisecond quantities (t=0ms, dt=100ms = 0.1s).
	mut ig_eu := new_integrator(IntegratorConfig{
		method:         .euler
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.5
		max_state_norm: 100.0
	})!
	defer { ig_eu.destroy() }
	y0 := [1.0]
	mut y1 := [0.0]
	defer {
		unsafe {
			y0.free()
			y1.free()
		}
	}
	t_q := units.new_quantity(0.0, units.unit_millisecond())!
	dt_q := units.new_quantity(100.0, units.unit_millisecond())!
	qdiag := ig_eu.step_quantity_into(y0, t_q, dt_q, mut y1, decay_deriv, unsafe { nil })!
	assert math.abs(qdiag.next_t - 0.1) < 1e-12
	assert math.abs(y1[0] - 0.9) < 1e-12
}
