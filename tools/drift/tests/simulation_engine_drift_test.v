module main

import base.context as bctx
import base.errors
import drift_v
import kernels.units
import math
import simulation.engine
import x.json2

struct DriftDesLog {
mut:
	tags       []string
	seqs       []u64
	times      []u64
	prios      []i32
	target_rev u64
}

fn drift_des_order_cb(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {
	unsafe {
		mut log := &DriftDesLog(self)
		log.seqs << ev.seq
		log.times << ev.time_ns
		log.prios << ev.priority
		_ = sim.now_ns()
	}
}

fn drift_des_cb(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {
	unsafe {
		mut log := &DriftDesLog(self)
		log.tags << ev.payload.bytestr()
		_ = sim.now_ns()
	}
}

fn drift_self_sched_cb(self voidptr, mut sim engine.Simulation, _ engine.EventView) ! {
	unsafe {
		log := &DriftDesLog(self)
		if sim.revision().value() < log.target_rev {
			ms := units.new_quantity(5.0, units.unit_millisecond())!
			empty_p := []u8{}
			_ = sim.schedule_after_quantity(ms, 0, 1, 1, empty_p)!
		}
	}
}

fn drift_decay_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = -y[0]
}

fn drift_nan_deriv(_ f64, _ []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = math.nan()
	dy[1] = 0.0
}

fn drift_blowup_deriv(_ f64, y []f64, mut dy []f64, _ voidptr) ! {
	dy[0] = 1000.0 * (y[0] + 1.0)
	dy[1] = 1000.0 * (y[1] + 1.0)
}

fn drift_osc_accel(_ f64, q []f64, mut a []f64, _ voidptr) ! {
	a[0] = -4.0 * q[0]
}

fn integrate_decay_drift(steps int) !f64 {
	mut ig := engine.new_integrator(engine.IntegratorConfig{
		method:         .rk4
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
	mut t := 0.0
	for _ in 0 .. steps {
		diag := ig.step_into(cur, t, dt, mut nxt, drift_decay_deriv, unsafe { nil })!
		cur[0] = nxt[0]
		t = diag.next_t
	}
	return math.abs(cur[0] - math.exp(-1.0))
}

fn run_simulation_engine_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := false
	mut err_code := ''
	mut category := ''
	mut category_sec := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut int_tert := i64(0)
	mut bool_out := false
	mut bool_sec := false
	mut bool_tert := false
	mut text_out := ''
	mut items_out := []string{}

	match op {
		'des_tie_break' {
			t_ns := u64(ctx.when_int(case_id, 'int_input')!)
			mut sim := engine.new_simulation(engine.EngineConfig{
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
			_ = sim.schedule(engine.EventSpec{ time_ns: t_ns, priority: 2, payload: p2s1 })!
			_ = sim.schedule(engine.EventSpec{ time_ns: t_ns, priority: 1, payload: p1s2 })!
			_ = sim.schedule(engine.EventSpec{ time_ns: t_ns, priority: 2, payload: p2s3 })!
			mut log := DriftDesLog{
				tags: []string{cap: 3}
			}
			mdl := engine.new_model_ref(voidptr(&log), drift_des_cb)!
			mut bg := bctx.background()
			rep := sim.advance(mut bg, t_ns, 10, mdl)!
			ok = true
			int_out = i64(rep.events_dispatched)
			items_out = log.tags

			mut sim_fifo := engine.new_simulation(engine.EngineConfig{
				seed:              1
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        8
				max_payload_bytes: 32
				tie_break_policy:  .fifo_only
			})!
			defer { sim_fifo.destroy() }
			_ = sim_fifo.schedule(engine.EventSpec{ time_ns: t_ns, priority: 2, payload: p2s1 })!
			_ = sim_fifo.schedule(engine.EventSpec{ time_ns: t_ns, priority: 1, payload: p1s2 })!
			_ = sim_fifo.schedule(engine.EventSpec{ time_ns: t_ns, priority: 2, payload: p2s3 })!
			mut log_fifo := DriftDesLog{
				tags: []string{cap: 3}
			}
			defer {
				unsafe {
					log_fifo.tags.free()
				}
			}
			mdl_fifo := engine.new_model_ref(voidptr(&log_fifo), drift_des_cb)!
			_ = sim_fifo.advance(mut bg, t_ns, 10, mdl_fifo)!
			bool_out = log_fifo.tags.len == 3 && log_fifo.tags[0] == 'p2-s1'
				&& log_fifo.tags[1] == 'p1-s2' && log_fifo.tags[2] == 'p2-s3'
		}
		'des_cancel_compaction' {
			limit := int(ctx.when_int(case_id, 'int_limit')!)
			cycles := int(ctx.when_int(case_id, 'int_arg')!)
			mut sim := engine.new_simulation(engine.EngineConfig{
				seed:              7
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        limit
				max_payload_bytes: 16
				tie_break_policy:  .priority_then_fifo
			})!
			defer { sim.destroy() }
			mut other := engine.new_simulation(engine.EngineConfig{
				seed:              8
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        limit
				max_payload_bytes: 16
				tie_break_policy:  .fifo_only
			})!
			defer { other.destroy() }
			empty_p := []u8{}
			mut first_ok := true
			mut second_res := false
			for i in 0 .. cycles {
				h := sim.schedule(engine.EventSpec{ time_ns: u64(100 + i), payload: empty_p })!
				c1 := sim.cancel(h)!
				c2 := sim.cancel(h)!
				if !c1 {
					first_ok = false
				}
				if c2 {
					second_res = true
				}
			}
			for i in 0 .. limit {
				_ = sim.schedule(engine.EventSpec{ time_ns: u64(200 + i), payload: empty_p })!
			}
			int_out = i64(sim.pending_count())
			bool_out = first_ok
			bool_sec = second_res
			foreign_h := other.schedule(engine.EventSpec{ time_ns: 10, payload: empty_p })!
			if _ := sim.cancel(foreign_h) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
		}
		'des_monotonic_advance' {
			until_t := u64(ctx.when_int(case_id, 'int_input')!)
			max_d := u64(ctx.when_int(case_id, 'int_limit')!)
			mut sim := engine.new_simulation(engine.EngineConfig{
				seed:              3
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        8
				max_payload_bytes: 16
				tie_break_policy:  .priority_then_fifo
			})!
			defer { sim.destroy() }
			empty_p := []u8{}
			_ = sim.schedule(engine.EventSpec{ time_ns: 100, payload: empty_p })!
			_ = sim.schedule(engine.EventSpec{ time_ns: 200, payload: empty_p })!
			_ = sim.schedule(engine.EventSpec{ time_ns: 300, payload: empty_p })!
			mut log := DriftDesLog{
				tags: []string{cap: 4}
			}
			defer {
				unsafe {
					log.tags.free()
				}
			}
			mdl := engine.new_model_ref(voidptr(&log), drift_des_cb)!
			mut bg := bctx.background()
			rep1 := sim.advance(mut bg, until_t, max_d, mdl)!
			int_out = i64(rep1.events_dispatched)
			bool_out = rep1.hit_event_limit
			rep2 := sim.advance(mut bg, until_t, 10, mdl)!
			int_sec = i64(rep2.final_time_ns)
			if _ := sim.advance(mut bg, until_t - 1, 10, mdl) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
		}
		'des_self_schedule_units' {
			target_cnt := u64(ctx.when_int(case_id, 'int_input')!)
			mut sim := engine.new_simulation(engine.EngineConfig{
				seed:              5
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        1
				max_payload_bytes: 16
				tie_break_policy:  .priority_then_fifo
			})!
			defer { sim.destroy() }
			empty_p := []u8{}
			_ = sim.schedule(engine.EventSpec{ time_ns: 1_000_000, payload: empty_p })!
			mut log := DriftDesLog{
				target_rev: target_cnt
			}
			mdl := engine.new_model_ref(voidptr(&log), drift_self_sched_cb)!
			mut bg := bctx.background()
			rep := sim.advance(mut bg, 25_000_000, 10, mdl)!
			int_out = i64(rep.events_dispatched)
			int_sec = i64(sim.revision().value())
			bool_out = (sim.now_ns() == 25_000_000)
			bad_q := units.new_quantity(1.0, units.unit_meter())!
			if _ := sim.schedule_after_quantity(bad_q, 0, 1, 1, empty_p) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
		}
		'des_context_cancel' {
			mut sim := engine.new_simulation(engine.EngineConfig{
				seed:              9
				rng_algorithm:     .pcg32_v1
				initial_time_ns:   0
				max_events:        4
				max_payload_bytes: 16
				tie_break_policy:  .priority_then_fifo
			})!
			defer { sim.destroy() }
			empty_p := []u8{}
			_ = sim.schedule(engine.EventSpec{ time_ns: 100, payload: empty_p })!
			mut bg := bctx.background()
			mut cctx, mut cancel := bctx.with_cancel_bounded(mut bg, 2, 2)!
			defer {
				cancel.close()
				cctx.destroy()
			}
			cancel.cancel()
			mut log := DriftDesLog{}
			mdl := engine.new_model_ref(voidptr(&log), drift_des_cb)!
			if _ := sim.advance(mut cctx, 200, 4, mdl) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
			int_out = i64(sim.now_ns())
			int_sec = i64(sim.pending_count())
		}
		'integrator_rk4_convergence' {
			n0 := int(ctx.when_int(case_id, 'int_input')!)
			e0 := integrate_decay_drift(n0)!
			e1 := integrate_decay_drift(n0 * 2)!
			e2 := integrate_decay_drift(n0 * 4)!
			r1 := e0 / e1
			r2 := e1 / e2
			ok = true
			int_out = i64(math.floor(r1))
			bool_out = (r1 > 15.5 && r1 < 17.0 && r2 > 15.5 && r2 < 17.0)
			bool_sec = (e2 < 1e-7)
		}
		'integrator_verlet_symplectic' {
			n := int(ctx.when_int(case_id, 'int_input')!)
			mut ig := engine.new_integrator(engine.IntegratorConfig{
				method:         .velocity_verlet
				dim:            2
				nan_policy:     .reject
				alias_policy:   .forbid_overlap
				max_dt:         0.1
				max_state_norm: 100.0
			})!
			defer { ig.destroy() }
			dt := 0.01
			mut cur := [1.0, 0.0]
			mut nxt := [0.0, 0.0]
			h0 := 0.5 * (cur[1] * cur[1] + 4.0 * cur[0] * cur[0])
			mut max_rel := 0.0
			mut t := 0.0
			for _ in 0 .. n {
				diag := ig.step_hamiltonian_into(cur, t, dt, mut nxt, drift_osc_accel, unsafe { nil })!
				cur[0] = nxt[0]
				cur[1] = nxt[1]
				t = diag.next_t
				hn := 0.5 * (cur[1] * cur[1] + 4.0 * cur[0] * cur[0])
				rel := math.abs(hn - h0) / h0
				if rel > max_rel {
					max_rel = rel
				}
			}
			cur[1] = -cur[1]
			t = 0.0
			for _ in 0 .. n {
				diag := ig.step_hamiltonian_into(cur, t, dt, mut nxt, drift_osc_accel, unsafe { nil })!
				cur[0] = nxt[0]
				cur[1] = nxt[1]
				t = diag.next_t
			}
			ok = true
			int_out = i64(n)
			bool_out = (max_rel < 1e-3)
			bool_sec = (math.abs(cur[0] - 1.0) < 1e-11 && math.abs(cur[1]) < 1e-11)
		}
		'integrator_nan_stability_atomic' {
			mut ig := engine.new_integrator(engine.IntegratorConfig{
				method:         .rk4
				dim:            2
				nan_policy:     .reject
				alias_policy:   .forbid_overlap
				max_dt:         0.5
				max_state_norm: 10.0
			})!
			defer { ig.destroy() }
			mut dst := [999.0, -999.0]
			if _ := ig.step_into([1.0, 0.0], 0.0, 0.1, mut dst, drift_nan_deriv, unsafe { nil }) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
			bool_out = (dst[0] == 999.0 && dst[1] == -999.0)

			if _ := ig.step_into([1.0, 0.0], 0.0, 0.1, mut dst, drift_blowup_deriv, unsafe { nil }) {
			} else {
				int_out = i64(errors.code_of(err))
				category_sec = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
			bool_sec = (dst[0] == 999.0 && dst[1] == -999.0)

			mut buf := [1.0, 2.0, 3.0]
			if _ := ig.step_into(buf[0..2], 0.0, 0.1, mut buf[1..3], drift_decay_deriv, unsafe { nil }) {
			} else {
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			bool_tert = (buf[1] == 2.0 && buf[2] == 3.0)
		}
		'engine_zero_and_unset' {
			if mut bad_ig := engine.new_integrator(engine.IntegratorConfig{
				method:         .velocity_verlet
				dim:            3
				nan_policy:     .reject
				alias_policy:   .forbid_overlap
				max_dt:         0.1
				max_state_norm: 10.0
			}) {
				bad_ig.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			mut zero_ig := engine.Integrator{}
			mut d1 := [0.0]
			if _ := zero_ig.step_into([1.0], 0.0, 0.1, mut d1, drift_decay_deriv, unsafe { nil }) {
			} else {
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			mut zero_sim := engine.Simulation{}
			mut bg := bctx.background()
			mut log := DriftDesLog{}
			mdl := engine.new_model_ref(voidptr(&log), drift_des_cb)!
			if _ := zero_sim.step(mut bg, mdl) {
				ok = true
			} else {
				err_code = '${errors.code_of(err)}'
				category = '${errors.category_of(err)}'
				errors.destroy_error(err)
			}
		}
		'des_dary_ties_rebuild' {
			total_live := int(ctx.when_int(case_id, 'int_input')!)
			max_ev := int(ctx.when_int(case_id, 'int_limit')!)
			empty_p := []u8{}
			mut bg := bctx.background()
			mut prio_ok := true
			mut fifo_ok := true
			mut peek_ok := true
			mut total_dispatched := 0
			// Test both .priority_then_fifo and .fifo_only with colliding timestamps,
			// forced tombstone compaction (Floyd O(N) rebuild), and strict order verification.
			for p_idx in 0 .. 2 {
				pol := if p_idx == 0 {
					engine.TieBreakPolicy.priority_then_fifo
				} else {
					engine.TieBreakPolicy.fifo_only
				}
				mut sim := engine.new_simulation(engine.EngineConfig{
					seed:              48
					rng_algorithm:     .pcg32_v1
					initial_time_ns:   0
					max_events:        max_ev
					max_payload_bytes: 16
					tie_break_policy:  pol
				})!
				defer { sim.destroy() }
				// Keep per_pol competing live events (with colliding timestamps and priorities)
				// alive ACROSS forced tombstone compaction so Floyd O(N) heapify() actually
				// rebuilds a nontrivial multi-level 4-ary heap before dispatch verification!
				per_pol := total_live / 2
				sent := sim.schedule(engine.EventSpec{ time_ns: 0, priority: -9, payload: empty_p })!
				for i in 0 .. per_pol - 2 {
					t_ns := if (i % 2) == 0 { u64(200) } else { u64(100) }
					pr := i32(3 - (i % 4))
					_ = sim.schedule(engine.EventSpec{
						time_ns:  t_ns
						priority: pr
						payload:  empty_p
					})!
				}
				// Schedule+cancel 40 future tombstones while per_pol - 1 live events stay queued,
				// forcing compact_heap() -> EventHeap.heapify() over all live events.
				for i in 0 .. 40 {
					h := sim.schedule(engine.EventSpec{
						time_ns:  u64(500 + (i & 3) * 100)
						priority: i32((i % 3) - 1)
						payload:  empty_p
					})!
					_ = sim.cancel(h)!
				}
				compacted := sim.stats().compactions > 0
				_ = sim.cancel(sent)!
				// Add final 2 colliding events so total live events == per_pol (half at t=100, half at t=200).
				_ = sim.schedule(engine.EventSpec{ time_ns: 200, priority: 3, payload: empty_p })!
				_ = sim.schedule(engine.EventSpec{ time_ns: 100, priority: 2, payload: empty_p })!
				mut log := DriftDesLog{
					seqs:  []u64{cap: per_pol}
					times: []u64{cap: per_pol}
					prios: []i32{cap: per_pol}
				}
				defer {
					unsafe {
						log.seqs.free()
						log.times.free()
						log.prios.free()
					}
				}
				mdl := engine.new_model_ref(voidptr(&log), drift_des_order_cb)!
				for i in 0 .. per_pol {
					nt := sim.next_event_ns() or { u64(max_u64) }
					exp_t := if i < per_pol / 2 { u64(100) } else { u64(200) }
					if nt != exp_t {
						peek_ok = false
					}
					st := sim.step(mut bg, mdl)!
					if st != .dispatched {
						peek_ok = false
					}
					total_dispatched++
				}
				if sim.next_event_ns() != none {
					peek_ok = false
				}
				mut ordered := compacted && log.seqs.len == per_pol
				for i in 1 .. log.seqs.len {
					if log.times[i] < log.times[i - 1] {
						ordered = false
					} else if log.times[i] == log.times[i - 1] {
						if pol == .priority_then_fifo {
							if log.prios[i] < log.prios[i - 1]
								|| (log.prios[i] == log.prios[i - 1] && log.seqs[i] <= log.seqs[i - 1]) {
								ordered = false
							}
						} else {
							if log.seqs[i] <= log.seqs[i - 1] {
								ordered = false
							}
						}
					}
				}
				if p_idx == 0 {
					prio_ok = ordered
				} else {
					fifo_ok = ordered
				}
			}
			ok = true
			int_out = i64(total_dispatched)
			bool_out = prio_ok
			bool_sec = fifo_ok
			bool_tert = peek_ok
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
	obs_map['int_tertiary'] = json2.Any(int_tert)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs_map['bool_tertiary'] = json2.Any(bool_tert)
	obs_map['text_output'] = json2.Any(text_out)
	obs_map['items'] = json2.Any(items_out)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			if items_out.cap > 0 {
				items_out.free()
			}
			obs.free()
			if err_code != '' {
				err_code.free()
			}
			if text_out != '' {
				text_out.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, []string{})
	}
}

fn test_simulation_engine_contract() ! {
	cases := [
		'engine-des-stable-tie-break-priority-and-fifo',
		'engine-des-cancel-and-capacity-compaction',
		'engine-des-monotonic-advance-and-past-time-rejected',
		'engine-des-model-self-schedule-and-units',
		'engine-des-context-cancellation-atomic',
		'engine-integrator-rk4-fourth-order-convergence',
		'engine-integrator-velocity-verlet-symplectic-energy-and-reversibility',
		'engine-integrator-nan-inf-and-stability-atomic',
		'engine-zero-value-and-unset-policy-rejected',
		'engine-des-dary-heap-ties-and-rebuild',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'simulation-engine'
		test:     'tools.drift.tests.simulation_engine_drift_test#test_simulation_engine_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_simulation_engine_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
