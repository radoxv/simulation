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

struct CancelCbState {
mut:
	cancel &bctx.Cancel
	hits   int
}

fn cancel_in_cb(self voidptr, mut _ Simulation, _ EventView) ! {
	unsafe {
		mut st := &CancelCbState(self)
		st.hits++
		st.cancel.cancel()
	}
}

fn zero_accel(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = 0.0
}

fn huge_const_accel(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = 1e308
}

fn test_hardening_advance_post_cancel_config_cap_units_overflow_and_verlet_scaling() ! {
	// B5: If a ModelRef callback cancels ctx during the final due event before until_ns,
	// advance() must detect cancellation and NOT advance VirtualClock to until_ns.
	mut sim := new_simulation(EngineConfig{
		seed:              11
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }
	empty_p := []u8{}
	_ = sim.schedule(EventSpec{ time_ns: 100, priority: 0, kind: 1, target_id: 1, payload: empty_p })!
	mut root := bctx.background()
	mut cctx, mut cancel := bctx.with_cancel_bounded(mut root, 2, 2)!
	defer {
		cancel.close()
		cctx.destroy()
	}
	mut cb_st := CancelCbState{
		cancel: &cancel
		hits:   0
	}
	mdl := new_model_ref(voidptr(&cb_st), cancel_in_cb)!
	if _ := sim.advance(mut cctx, 200, 8, mdl) {
		assert false
	} else {
		assert errors.code_of(err) == err_canceled
		assert errors.category_of(err) == .canceled
		errors.destroy_error(err)
	}
	assert cb_st.hits == 1 && sim.now_ns() == 100

	// B6: EngineConfig.validate() rejects unrepresentable max_events with err_invalid_config.
	if _ := (EngineConfig{
		seed:              1
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        max_int
		max_payload_bytes: 16
		tie_break_policy:  .fifo_only
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// B8: Huge SI time quantities overflowing conversion to seconds return engine error codes.
	huge_hr := units.new_quantity(1e308, units.unit_hour())!
	if _ := sim.schedule_after_quantity(huge_hr, 0, 1, 1, empty_p) {
		assert false
	} else {
		assert errors.code_of(err) == err_overflow
		errors.destroy_error(err)
	}
	mut ig_eu := new_integrator(IntegratorConfig{
		method:         .euler
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1.0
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
	zero_s := units.new_quantity(0.0, units.unit_second())!
	if _ := ig_eu.step_quantity_into(y0, zero_s, huge_hr, mut y1, decay_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}

	// B9: Velocity Verlet must not spuriously overflow 0.5*dt*dt (producing Inf*0=NaN) or a0+a1.
	mut ig_vv_big := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1e200
		max_state_norm: 100.0
	})!
	defer { ig_vv_big.destroy() }
	z_st := [0.0, 0.0]
	mut z_dst := [1.0, 1.0]
	defer {
		unsafe {
			z_st.free()
			z_dst.free()
		}
	}
	d_big := ig_vv_big.step_hamiltonian_into(z_st, 0.0, 1e200, mut z_dst, zero_accel, unsafe { nil })!
	assert d_big.next_t == 1e200 && z_dst[0] == 0.0 && z_dst[1] == 0.0

	mut ig_vv_small := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1.0
		max_state_norm: 100.0
	})!
	defer { ig_vv_small.destroy() }
	_ = ig_vv_small.step_hamiltonian_into(z_st, 0.0, 1e-308, mut z_dst, huge_const_accel,
		unsafe { nil })!
	assert math.is_finite(z_dst[0]) && math.abs(z_dst[1] - 1.0) < 1e-12
}

fn step_accel_0_then_1e308(t f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = if t == 0.0 { 0.0 } else { 1e308 }
}

fn subnormal_const_accel(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = math.ldexp(1.0, -1074)
}

fn unit_const_deriv(_ f64, _ []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = 1.0
}

fn test_hardening_r2_verlet_parity_rk4_subnormal_units_neg_and_budget_precedence() ! {
	// Rev H1 + Adv H1: Velocity Verlet must preserve bit-exact legacy results on normal inputs,
	// AND handle dt=2, a0=0, a1=1e308 -> v_next=1e308 and dt=1, a0=a1=2^-1074 -> v_next=2^-1074!
	mut ig_norm := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.1
		max_state_norm: 100.0
	})!
	defer { ig_norm.destroy() }
	st_n := [0.73, -0.41]
	mut dst_n := [0.0, 0.0]
	defer {
		unsafe {
			st_n.free()
			dst_n.free()
		}
	}
	dt_n := 0.013
	_ = ig_norm.step_hamiltonian_into(st_n, 0.0, dt_n, mut dst_n, unit_spring_accel, unsafe { nil })!
	a0_exp := -st_n[0]
	q_exp := st_n[0] + dt_n * st_n[1] + (0.5 * dt_n * dt_n) * a0_exp
	v_exp := st_n[1] + (0.5 * dt_n) * (a0_exp + (-q_exp))
	assert math.f64_bits(dst_n[0]) == math.f64_bits(q_exp)
	assert math.f64_bits(dst_n[1]) == math.f64_bits(v_exp)

	// Adv H1 counterexample 1: dt=2, q=v=0, a0=0, a1=1e308 -> v_next=1e308 (must NOT overflow dt*a1!).
	mut ig_hi := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         10.0
		max_state_norm: 1.5e308
	})!
	defer { ig_hi.destroy() }
	z2 := [0.0, 0.0]
	mut d2 := [0.0, 0.0]
	defer {
		unsafe {
			z2.free()
			d2.free()
		}
	}
	_ = ig_hi.step_hamiltonian_into(z2, 0.0, 2.0, mut d2, step_accel_0_then_1e308, unsafe { nil })!
	assert d2[0] == 0.0 && d2[1] == 1e308

	// Adv H1 counterexample 2: dt=1, v=0, a0=a1=2^-1074 -> v_next=2^-1074 (must NOT underflow to 0!).
	_ = ig_hi.step_hamiltonian_into(z2, 0.0, 1.0, mut d2, subnormal_const_accel, unsafe { nil })!
	assert d2[1] == math.ldexp(1.0, -1074)

	// Adv M2: RK4 constant dy=1 with dt=2^-1074 must preserve representable subnormal increment 2^-1074!
	mut ig_rk4 := new_integrator(IntegratorConfig{
		method:         .rk4
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1.0
		max_state_norm: 100.0
	})!
	defer { ig_rk4.destroy() }
	y0 := [0.0]
	mut y1 := [99.0]
	defer {
		unsafe {
			y0.free()
			y1.free()
		}
	}
	dt_min := math.ldexp(1.0, -1074)
	_ = ig_rk4.step_into(y0, 0.0, dt_min, mut y1, unit_const_deriv, unsafe { nil })!
	assert y1[0] == dt_min

	// Adv proof: step_quantity_into overflowing t preserves dst atomically.
	y1[0] = 77.0
	huge_hr := units.new_quantity(1e308, units.unit_hour())!
	good_s := units.new_quantity(0.1, units.unit_second())!
	if _ := ig_rk4.step_quantity_into(y0, huge_hr, good_s, mut y1, unit_const_deriv, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == err_nan_or_inf
		errors.destroy_error(err)
	}
	assert y1[0] == 77.0

	// Adv M4: schedule_after_quantity must reject negative subnormal milliseconds (not underflow to 0!).
	mut sim := new_simulation(EngineConfig{
		seed:              17
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        8
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }
	empty_p := []u8{}
	neg_sub_ms := units.new_quantity(-math.ldexp(1.0, -1074), units.unit_millisecond())!
	if _ := sim.schedule_after_quantity(neg_sub_ms, 0, 1, 1, empty_p) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_event
		errors.destroy_error(err)
	}
	assert sim.pending_count() == 0
	// Negative zero is equal to zero delay and rounds to 0 ns; sub-ns rounding: 0.4 ns -> 0, 0.6 ns -> 1.
	neg_zero_s := units.new_quantity(-0.0, units.unit_second())!
	h_nz := sim.schedule_after_quantity(neg_zero_s, 0, 1, 1, empty_p)!
	assert sim.next_event_ns() or { u64(99) } == 0
	expect_cancel(mut sim, h_nz, true)!
	sub_ns_lo := units.new_quantity(0.4e-9, units.unit_second())!
	h_lo := sim.schedule_after_quantity(sub_ns_lo, 0, 1, 1, empty_p)!
	assert sim.next_event_ns() or { u64(99) } == 0
	expect_cancel(mut sim, h_lo, true)!
	sub_ns_hi := units.new_quantity(0.6e-9, units.unit_second())!
	h_hi := sim.schedule_after_quantity(sub_ns_hi, 0, 1, 1, empty_p)!
	assert sim.next_event_ns() or { u64(99) } == 1
	expect_cancel(mut sim, h_hi, true)!

	// Adv M5: Exhausting max_dispatch before a later event past deadline must return hit_event_limit=true,
	// NOT a spurious err_deadline_exceeded (both advance and advance_traced)!
	_ = sim.schedule(EventSpec{ time_ns: 10, kind: 1, target_id: 1, payload: empty_p })!
	_ = sim.schedule(EventSpec{ time_ns: 100, kind: 2, target_id: 2, payload: empty_p })!
	msrc := sim.clock_monotonic_source()!
	mut clk_ctx := bctx.background_with_clock(msrc)!
	defer { clk_ctx.destroy() }
	mut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut clk_ctx, 50, 4, 4)!
	defer {
		dl_cancel.close()
		dl_ctx.destroy()
	}
	mut log := TestDispatchLog{
		tags: []string{cap: 4}
	}
	defer { unsafe { log.tags.free() } }
	mdl := new_model_ref(voidptr(&log), log_dispatch_cb)!
	mut tr := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'des-lim'
		seed:              17
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       8
		max_payload_bytes: 16
		max_tag_bytes:     16
	})!
	defer { tr.destroy() }
	rep := sim.advance_traced(mut dl_ctx, 200, 1, mdl, mut tr)!
	assert rep.events_dispatched == 1 && rep.final_time_ns == 10 && rep.hit_event_limit
		&& sim.pending_count() == 1 && tr.len() == 1

	// Adv proof: advance_traced post-callback cancellation stops at event timestamp without advancing to until_ns.
	mut sim_c := new_simulation(EngineConfig{
		seed:              18
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        4
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim_c.destroy() }
	_ = sim_c.schedule(EventSpec{ time_ns: 40, kind: 1, target_id: 1, payload: empty_p })!
	mut root := bctx.background()
	mut cctx, mut ccan := bctx.with_cancel_bounded(mut root, 2, 2)!
	defer {
		ccan.close()
		cctx.destroy()
	}
	mut c_st := CancelCbState{
		cancel: &ccan
		hits:   0
	}
	cmdl := new_model_ref(voidptr(&c_st), cancel_in_cb)!
	mut tr_c := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'des-can'
		seed:              18
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       8
		max_payload_bytes: 16
		max_tag_bytes:     16
	})!
	defer { tr_c.destroy() }
	if _ := sim_c.advance_traced(mut cctx, 200, 4, cmdl, mut tr_c) {
		assert false
	} else {
		assert errors.code_of(err) == err_canceled
		errors.destroy_error(err)
	}
	assert c_st.hits == 1 && sim_c.now_ns() == 40 && sim_c.revision().value() == 1
		&& sim_c.pending_count() == 0 && tr_c.len() == 1
}

fn accel_pow2_1000(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = math.ldexp(1.0, 1000)
}

fn accel_pow2_537(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = math.ldexp(1.0, 537)
}

fn deriv_min_subnormal(_ f64, _ []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = math.ldexp(1.0, -1074)
}

fn test_hardening_r3_verlet_and_rk4_subnormal_precision() ! {
	// Adv R2 M1a: Verlet dt = 3 * 2^-1074, a0 = a1 = 2^1000 -> v_next = 3 * 2^-74 (no 33% half_dt rounding loss!).
	mut ig_vv := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         1.0
		max_state_norm: 100.0
	})!
	defer { ig_vv.destroy() }
	z2 := [0.0, 0.0]
	mut d2 := [0.0, 0.0]
	defer {
		unsafe {
			z2.free()
			d2.free()
		}
	}
	dt_sub3 := 3.0 * math.ldexp(1.0, -1074)
	_ = ig_vv.step_hamiltonian_into(z2, 0.0, dt_sub3, mut d2, accel_pow2_1000, unsafe { nil })!
	exp_v := 3.0 * math.ldexp(1.0, -74)
	assert math.abs(d2[1] - exp_v) <= exp_v * 1e-15

	// Adv R2 M1b: Verlet dt = 1.25 * 2^-537, a0 = 2^537 -> q_next = 0.78125 * 2^-537 (no 28% half_dt2 rounding loss!).
	dt_mid := 1.25 * math.ldexp(1.0, -537)
	_ = ig_vv.step_hamiltonian_into(z2, 0.0, dt_mid, mut d2, accel_pow2_537, unsafe { nil })!
	exp_q := 0.78125 * math.ldexp(1.0, -537)
	assert math.abs(d2[0] - exp_q) <= exp_q * 1e-15

	// Adv R2 M2: RK4 dt = 1.0, constant dy = 2^-1074 -> y_next = 2^-1074 (not rounded to 0!).
	mut ig_rk4 := new_integrator(IntegratorConfig{
		method:         .rk4
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         2.0
		max_state_norm: 100.0
	})!
	defer { ig_rk4.destroy() }
	y0 := [0.0]
	mut y1 := [0.0]
	defer {
		unsafe {
			y0.free()
			y1.free()
		}
	}
	_ = ig_rk4.step_into(y0, 0.0, 1.0, mut y1, deriv_min_subnormal, unsafe { nil })!
	assert y1[0] == math.ldexp(1.0, -1074)

	// Rev R2 L1: Verlet position term preserves -0.0 sign on normal finite half_dt2.
	neg_z := [-0.0, -0.0]
	defer { unsafe { neg_z.free() } }
	_ = ig_vv.step_hamiltonian_into(neg_z, 0.0, 0.01, mut d2, neg_zero_accel, unsafe { nil })!
	assert math.f64_bits(d2[0]) == math.f64_bits(-0.0)

	// Adv R3 M2: RK4 with non-constant derivative dy(t) = 0.125 + 0.5*(t/dt)^2, dt = 2*2^-1074
	// must NOT lose small subnormal intermediate products before summing (exact increment 7s/12 -> s).
	dt_2s := 2.0 * math.ldexp(1.0, -1074)
	_ = ig_rk4.step_into(y0, 0.0, dt_2s, mut y1, mixed_subnormal_deriv, voidptr(&dt_2s))!
	assert y1[0] == math.ldexp(1.0, -1074)
}

fn mixed_subnormal_deriv(t f64, _ []f64, mut dy []f64, user_data voidptr) ! {
	dt := unsafe { *(&f64(user_data)) }
	u := t / dt
	dy[0] = 0.125 + 0.5 * u * u
}

fn neg_zero_accel(_ f64, _ []f64, mut a []f64, _ voidptr) ! {
	a[0] = -0.0
}
