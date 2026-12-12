module engine

import base.context as bctx
import kernels.random
import math

struct OracleEvent {
	time_ns  u64
	priority i32
	seq      u64
mut:
	canceled bool
}

struct LawDispatchRecorder {
mut:
	seqs   []u64
	times  []u64
	prev_t u64
}

fn law_record_cb(self voidptr, mut sim Simulation, ev EventView) ! {
	unsafe {
		mut rec := &LawDispatchRecorder(self)
		assert ev.time_ns == sim.now_ns()
		assert ev.time_ns >= rec.prev_t
		rec.prev_t = ev.time_ns
		rec.seqs << ev.seq
		rec.times << ev.time_ns
	}
}

fn law_decay_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = -y[0]
}

fn law_osc_accel(_ f64, q []f64, mut a []f64, _ voidptr) ! {
	a[0] = -4.0 * q[0]
}

fn law_osc_euler_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = y[1]
	dy[1] = -4.0 * y[0]
}

fn law_next_u64(mut prng random.Rng) u64 {
	return prng.next_u64() or { return 0 }
}

fn law_expect_cancel(mut s Simulation, h EventHandle) ! {
	ok := s.cancel(h)!
	assert ok
}

fn test_law_des_refinement_against_sorted_list_oracle() ! {
	mut prng := random.seeded(random.seed_from_u64(0xdeadbeef), .pcg32_v1)!
	mut sim := new_simulation(EngineConfig{
		seed:              0xdeadbeef
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        64
		max_payload_bytes: 16
		tie_break_policy:  .priority_then_fifo
	})!
	defer { sim.destroy() }

	total := 60
	mut oracle := []OracleEvent{len: total, cap: total}
	defer {
		unsafe {
			oracle.free()
		}
	}
	mut handles := []EventHandle{len: total, cap: total}
	defer {
		unsafe {
			handles.free()
		}
	}
	empty_p := []u8{}
	for i in 0 .. total {
		t_ns := law_next_u64(mut prng) % 25
		prio := i32(i64(law_next_u64(mut prng) % 7) - 3)
		h := sim.schedule(EventSpec{
			time_ns:  t_ns
			priority: prio
			kind:     u32(i + 1)
			payload:  empty_p
		})!
		handles[i] = h
		oracle[i] = OracleEvent{
			time_ns:  t_ns
			priority: prio
			seq:      u64(i + 1)
			canceled: false
		}
	}

	for _ in 0 .. 20 {
		idx := int(law_next_u64(mut prng) % u64(total))
		if !oracle[idx].canceled {
			law_expect_cancel(mut sim, handles[idx])!
			oracle[idx].canceled = true
		}
	}

	mut expected_seqs := []u64{cap: total}
	defer {
		unsafe {
			expected_seqs.free()
		}
	}
	mut live_cnt := 0
	for i in 0 .. total {
		if !oracle[i].canceled {
			live_cnt++
		}
	}
	mut used := []bool{len: total, cap: total}
	defer {
		unsafe {
			used.free()
		}
	}
	for _ in 0 .. live_cnt {
		mut best_idx := -1
		for j in 0 .. total {
			if oracle[j].canceled || used[j] {
				continue
			}
			if best_idx < 0 {
				best_idx = j
			} else {
				a := oracle[j]
				b := oracle[best_idx]
				if a.time_ns < b.time_ns
					|| (a.time_ns == b.time_ns && a.priority < b.priority)
					|| (a.time_ns == b.time_ns && a.priority == b.priority && a.seq < b.seq) {
					best_idx = j
				}
			}
		}
		used[best_idx] = true
		expected_seqs << oracle[best_idx].seq
	}

	mut rec := LawDispatchRecorder{
		seqs:  []u64{cap: total}
		times: []u64{cap: total}
	}
	defer {
		unsafe {
			rec.seqs.free()
			rec.times.free()
		}
	}
	mdl := new_model_ref(voidptr(&rec), law_record_cb)!
	mut bg := bctx.background()
	rep := sim.advance(mut bg, 100, 100, mdl)!
	assert rep.events_dispatched == u64(live_cnt)
	assert rec.seqs == expected_seqs
}

fn integrate_decay(method IntegratorMethod, steps int) !f64 {
	mut ig := new_integrator(IntegratorConfig{
		method:         method
		dim:            1
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.5
		max_state_norm: 100.0
	})!
	defer { ig.destroy() }
	dt := 1.0 / f64(steps)
	mut cur := [1.0]
	mut nxt := [0.0]
	defer {
		unsafe {
			cur.free()
			nxt.free()
		}
	}
	mut t := 0.0
	for _ in 0 .. steps {
		diag := ig.step_into(cur, t, dt, mut nxt, law_decay_deriv, unsafe { nil })!
		cur[0] = nxt[0]
		t = diag.next_t
	}
	return math.abs(cur[0] - math.exp(-1.0))
}

fn test_law_rk4_fourth_order_convergence() ! {
	e10 := integrate_decay(.rk4, 10)!
	e20 := integrate_decay(.rk4, 20)!
	e40 := integrate_decay(.rk4, 40)!
	r1 := e10 / e20
	r2 := e20 / e40
	assert r1 > 15.5 && r1 < 17.0
	assert r2 > 15.5 && r2 < 17.0

	ee10 := integrate_decay(.euler, 10)!
	ee20 := integrate_decay(.euler, 20)!
	re := ee10 / ee20
	assert re > 1.8 && re < 2.3
}

fn test_law_velocity_verlet_symplectic_energy_and_reversibility() ! {
	mut ig := new_integrator(IntegratorConfig{
		method:         .velocity_verlet
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.1
		max_state_norm: 100.0
	})!
	defer { ig.destroy() }

	dt := 0.01
	steps := 10_000
	mut cur := [1.0, 0.0]
	mut nxt := [0.0, 0.0]
	defer {
		unsafe {
			cur.free()
			nxt.free()
		}
	}
	h0 := 0.5 * (cur[1] * cur[1] + 4.0 * cur[0] * cur[0])
	mut max_rel_err := 0.0
	mut t := 0.0
	for _ in 0 .. steps {
		diag := ig.step_hamiltonian_into(cur, t, dt, mut nxt, law_osc_accel, unsafe { nil })!
		cur[0] = nxt[0]
		cur[1] = nxt[1]
		t = diag.next_t
		hn := 0.5 * (cur[1] * cur[1] + 4.0 * cur[0] * cur[0])
		rel := math.abs(hn - h0) / h0
		if rel > max_rel_err {
			max_rel_err = rel
		}
	}
	assert max_rel_err < 1e-3

	// Time-reversibility: negate velocity and step forward N steps.
	cur[1] = -cur[1]
	t = 0.0
	for _ in 0 .. steps {
		diag := ig.step_hamiltonian_into(cur, t, dt, mut nxt, law_osc_accel, unsafe { nil })!
		cur[0] = nxt[0]
		cur[1] = nxt[1]
		t = diag.next_t
	}
	assert math.abs(cur[0] - 1.0) < 1e-11
	assert math.abs(cur[1]) < 1e-11

	// Contrast Forward Euler secular energy blow-up.
	mut ig_euler := new_integrator(IntegratorConfig{
		method:         .euler
		dim:            2
		nan_policy:     .reject
		alias_policy:   .forbid_overlap
		max_dt:         0.1
		max_state_norm: 1000.0
	})!
	defer { ig_euler.destroy() }
	mut e_cur := [1.0, 0.0]
	mut e_nxt := [0.0, 0.0]
	defer {
		unsafe {
			e_cur.free()
			e_nxt.free()
		}
	}
	mut et := 0.0
	for _ in 0 .. 2000 {
		diag := ig_euler.step_into(e_cur, et, dt, mut e_nxt, law_osc_euler_deriv, unsafe { nil })!
		e_cur[0] = e_nxt[0]
		e_cur[1] = e_nxt[1]
		et = diag.next_t
	}
	he := 0.5 * (e_cur[1] * e_cur[1] + 4.0 * e_cur[0] * e_cur[0])
	assert math.abs(he - h0) / h0 > 1.0
}
