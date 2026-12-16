module engine

import base.context as bctx
import collections
import collections.tree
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

fn ref_cmp_prio(a HeapEventKey, b HeapEventKey) int {
	if a.time_ns < b.time_ns {
		return -1
	}
	if a.time_ns > b.time_ns {
		return 1
	}
	if a.priority < b.priority {
		return -1
	}
	if a.priority > b.priority {
		return 1
	}
	if a.seq < b.seq {
		return -1
	}
	if a.seq > b.seq {
		return 1
	}
	return 0
}

fn ref_cmp_fifo(a HeapEventKey, b HeapEventKey) int {
	if a.time_ns < b.time_ns {
		return -1
	}
	if a.time_ns > b.time_ns {
		return 1
	}
	if a.seq < b.seq {
		return -1
	}
	if a.seq > b.seq {
		return 1
	}
	return 0
}

fn verify_dary_vs_binary_100k(policy TieBreakPolicy) ! {
	n_init := 4000
	n_hold := 96000
	cap := n_init + 16
	cmp_fn := if policy == .priority_then_fifo {
		collections.CompareFn[HeapEventKey](ref_cmp_prio)
	} else {
		collections.CompareFn[HeapEventKey](ref_cmp_fifo)
	}
	mut ref_h := tree.new_heap[HeapEventKey](tree.HeapConfig{
		initial_cap: cap
		max_cap:     cap
	}, cmp_fn)!
	defer { ref_h.destroy() }
	mut dary_h := new_event_heap(cap, cap, policy)!
	defer { dary_h.destroy() }

	mut rng := random.seeded(random.seed_from_u64(0x51a7_4848), .pcg32_v1)!
	mut seq := u64(1)
	for _ in 0 .. n_init {
		r1 := rng.next_u64()!
		r2 := rng.next_u64()!
		k := HeapEventKey{
			time_ns:  (r1 & 63) * 10
			priority: i32(i64(r2 % 9) - 4)
			seq:      seq
		}
		seq++
		ref_h.push(k)!
		dary_h.push(k)!
	}
	// Hold-model 96,000 push+pop pairs + 4,000 drain = 100,000 exact dispatches with heavy ties.
	mut dispatched := 0
	for _ in 0 .. n_hold {
		r_top := ref_h.pop() or { panic('ref empty') }
		d_top := dary_h.pop() or { panic('dary empty') }
		assert d_top.time_ns == r_top.time_ns && d_top.priority == r_top.priority
			&& d_top.seq == r_top.seq
		dispatched++
		r1 := rng.next_u64()!
		r2 := rng.next_u64()!
		nk := HeapEventKey{
			time_ns:  r_top.time_ns + (r1 & 63) * 10
			priority: i32(i64(r2 % 9) - 4)
			seq:      seq
		}
		seq++
		ref_h.push(nk)!
		dary_h.push(nk)!
	}
	for ref_h.len() > 0 {
		r_top := ref_h.pop() or { break }
		d_top := dary_h.pop() or { panic('dary underflow') }
		assert d_top.time_ns == r_top.time_ns && d_top.priority == r_top.priority
			&& d_top.seq == r_top.seq
		dispatched++
	}
	assert dary_h.len() == 0 && dispatched == 100_000

	// Verify Floyd O(N) bottom-up heapify matches reference binary heap over 2,000 heavy-tie keys.
	mut ref_f := tree.new_heap[HeapEventKey](tree.HeapConfig{
		initial_cap: 2048
		max_cap:     2048
	}, cmp_fn)!
	defer { ref_f.destroy() }
	mut dary_f := new_event_heap(64, 2048, policy)!
	defer { dary_f.destroy() }
	for _ in 0 .. 2000 {
		r1 := rng.next_u64()!
		r2 := rng.next_u64()!
		k := HeapEventKey{
			time_ns:  (r1 & 31) * 5
			priority: i32(i64(r2 % 7) - 3)
			seq:      seq
		}
		seq++
		ref_f.push(k)!
		dary_f.append_for_rebuild(k)!
	}
	dary_f.heapify()
	for ref_f.len() > 0 {
		r_top := ref_f.pop() or { break }
		d_top := dary_f.pop() or { panic('heapify underflow') }
		assert d_top.time_ns == r_top.time_ns && d_top.priority == r_top.priority
			&& d_top.seq == r_top.seq
	}
	assert dary_f.len() == 0
}

fn test_law_dary_event_heap_100k_differential_oracle_vs_binary_heap() ! {
	verify_dary_vs_binary_100k(.priority_then_fifo)!
	verify_dary_vs_binary_100k(.fifo_only)!
}

fn law_expect_step(mut s Simulation, mut bg bctx.Context, mdl ModelRef, expected StepOutcome) ! {
	got := s.step(mut bg, mdl)!
	assert got == expected
}

fn run_law_des_simulation_heavy_ties_cancel_rebuild(policy TieBreakPolicy) ! {
	mut sim := unsafe { &Simulation(vcalloc(int(sizeof(Simulation)))) }
	if sim == unsafe { nil } {
		return error('oom')
	}
	defer {
		sim.destroy()
		unsafe { free(sim) }
	}
	unsafe {
		*sim = new_simulation(EngineConfig{
			seed:              991
			rng_algorithm:     .pcg32_v1
			initial_time_ns:   0
			max_events:        16
			max_payload_bytes: 16
			tie_break_policy:  policy
		})!
	}
	cmp_fn := if policy == .priority_then_fifo {
		collections.CompareFn[HeapEventKey](ref_cmp_prio)
	} else {
		collections.CompareFn[HeapEventKey](ref_cmp_fifo)
	}
	mut ref_h := tree.new_heap[HeapEventKey](tree.HeapConfig{
		initial_cap: 128
		max_cap:     1024
	}, cmp_fn)!
	defer { ref_h.destroy() }
	mut live_handles := []EventHandle{cap: 16}
	mut live_seqs := []u64{cap: 16}
	mut dead_map := map[u64]bool{}
	defer {
		unsafe {
			live_handles.free()
			live_seqs.free()
			dead_map.free()
		}
	}
	mut rng := random.seeded(random.seed_from_u64(0x71e5_0048), .pcg32_v1)!
	empty_p := []u8{}
	mut next_seq := u64(1)
	mut rec := LawDispatchRecorder{
		seqs:  []u64{cap: 512}
		times: []u64{cap: 512}
	}
	defer {
		unsafe {
			rec.seqs.free()
			rec.times.free()
		}
	}
	mdl := new_model_ref(voidptr(&rec), law_record_cb)!
	mut bg := bctx.background()

	// Pin an earliest live sentinel so canceled future events accumulate as non-top
	// tombstones and force repeated compact_heap() Floyd rebuilds under heavy ties.
	sentinel_h := sim.schedule(EventSpec{
		time_ns:  0
		priority: -10
		payload:  empty_p
	})!
	ref_h.push(HeapEventKey{
		time_ns:  0
		priority: -10
		seq:      next_seq
	})!
	sentinel_seq := next_seq
	next_seq++
	for i in 0 .. 40 {
		fh := sim.schedule(EventSpec{
			time_ns:  u64(1000 + (i & 3) * 100)
			priority: i32((i % 3) - 1)
			payload:  empty_p
		})!
		ref_h.push(HeapEventKey{
			time_ns:  u64(1000 + (i & 3) * 100)
			priority: i32((i % 3) - 1)
			seq:      next_seq
		})!
		sq := next_seq
		next_seq++
		if i % 2 == 0 || sim.pending_count() >= 14 {
			law_expect_cancel(mut sim, fh)!
			dead_map[sq] = true
		} else {
			live_handles << fh
			live_seqs << sq
		}
	}
	assert sim.stats().compactions > 0
	law_expect_cancel(mut sim, sentinel_h)!
	dead_map[sentinel_seq] = true

	// 300 mixed schedule/cancel/step cycles under heavy timestamp ties.
	for _ in 0 .. 300 {
		action := law_next_u64(mut rng) % 10
		if action < 5 && sim.pending_count() < 15 {
			t_ns := sim.now_ns() + (law_next_u64(mut rng) & 15) * 100
			prio := i32(i64(law_next_u64(mut rng) % 5) - 2)
			h := sim.schedule(EventSpec{
				time_ns:  t_ns
				priority: prio
				payload:  empty_p
			})!
			ref_h.push(HeapEventKey{
				time_ns:  t_ns
				priority: prio
				seq:      next_seq
			})!
			live_handles << h
			live_seqs << next_seq
			next_seq++
		} else if action < 8 && live_handles.len > 0 {
			pick := int(law_next_u64(mut rng) % u64(live_handles.len))
			h := live_handles[pick]
			sq := live_seqs[pick]
			live_handles.delete(pick)
			live_seqs.delete(pick)
			law_expect_cancel(mut sim, h)!
			dead_map[sq] = true
		} else if sim.pending_count() > 0 {
			// Strip dead top on reference heap and compare next_event_ns() before stepping.
			for {
				if rtop := ref_h.peek() {
					if dead_map[rtop.seq] {
						_ = ref_h.pop()
						continue
					}
					if next_t := sim.next_event_ns() {
						assert next_t == rtop.time_ns
					} else {
						assert false
					}
					break
				} else {
					break
				}
			}
			r_exp := ref_h.pop() or { panic('ref empty on step') }
			law_expect_step(mut sim, mut bg, mdl, .dispatched)!
			assert rec.seqs[rec.seqs.len - 1] == r_exp.seq
			assert rec.times[rec.times.len - 1] == r_exp.time_ns
			// Remove dispatched seq from live lists so we don't cancel it later.
			for idx in 0 .. live_seqs.len {
				if live_seqs[idx] == r_exp.seq {
					live_seqs.delete(idx)
					live_handles.delete(idx)
					break
				}
			}
		}
	}
	// Drain all remaining live events and verify exact order vs binary heap.
	for {
		mut expected_found := false
		mut r_exp := HeapEventKey{}
		for {
			if rtop := ref_h.pop() {
				if dead_map[rtop.seq] {
					continue
				}
				r_exp = rtop
				expected_found = true
				break
			} else {
				break
			}
		}
		if !expected_found {
			law_expect_step(mut sim, mut bg, mdl, .idle)!
			assert sim.next_event_ns() == none
			break
		}
		law_expect_step(mut sim, mut bg, mdl, .dispatched)!
		assert rec.seqs[rec.seqs.len - 1] == r_exp.seq
		assert rec.times[rec.times.len - 1] == r_exp.time_ns
	}
}

fn test_law_des_simulation_heavy_ties_cancel_rebuild_vs_binary_heap() ! {
	run_law_des_simulation_heavy_ties_cancel_rebuild(.priority_then_fifo)!
	run_law_des_simulation_heavy_ties_cancel_rebuild(.fifo_only)!
}
