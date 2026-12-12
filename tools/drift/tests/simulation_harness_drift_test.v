module main

import base.clock
import base.context as bctx
import base.errors
import drift_v
import kernels.random
import simulation
import x.json2

fn hdrift_wall() clock.Timestamp {
	return clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual) or {
		errors.destroy_error(err)
		panic('unexpected timestamp error')
	}
}

fn hcat_name(c errors.Code) string {
	return errors.code_name(c)
}

fn hdrift_sim_cfg(seed u64, net_mode simulation.AdapterMode, disk_mode simulation.AdapterMode) simulation.SimConfig {
	return simulation.SimConfig{
		build_tag:               'hdrift-0.1'
		seed:                    seed
		rng_algorithm:           .pcg32_v1
		clock:                   simulation.VirtualClockConfig{
			initial_wall:     hdrift_wall()
			initial_mono_ns:  0
			max_advance_ns:   1_000_000
			wall_skew_policy: .forbid_wall_jumps
		}
		faults:                  simulation.FaultInjectorConfig{
			max_rules:         16
			max_custom_points: 4
			max_tag_bytes:     32
		}
		trace_checksum:          .crc32c
		max_trace_entries:       64
		max_trace_payload_bytes: 64
		max_tag_bytes:           32
		net_mode:                net_mode
		net:                     simulation.NetConfig{
			node_count:        4
			max_in_flight:     8
			max_payload_bytes: 128
			base_latency_ns:   10
			max_jitter_ns:     0
			delivery_order:    .fifo_per_link
		}
		disk_mode:               disk_mode
		disk:                    simulation.DiskConfig{
			sector_size:        64
			sector_count:       8
			max_pending_writes: 4
			crash_policy:       .drop_all_unflushed
		}
	}
}

fn h_replay_step(mut sim simulation.Sim, step u64, _ voidptr) !simulation.StepControl {
	r := sim.next_random_u64()!
	p := [u8(r & 0xff), u8(step & 0xff)]
	defer {
		unsafe {
			p.free()
		}
	}
	_ = sim.record_nondet_input(u32(step), 1, p)!
	return .continue_sim
}

fn h_safety_step(mut _ simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	return .continue_sim
}

fn h_safety_fail(s &simulation.Sim, user_data voidptr) ! {
	lim := unsafe { *(&u64(user_data)) }
	if s.now_ns() >= lim * 100 {
		return errors.new_literal(simulation.err_invariant_violated, .conflict, 'step limit reached')
	}
}

fn h_liveness_ok(s &simulation.Sim, user_data voidptr) bool {
	target := unsafe { *(&u64(user_data)) }
	return s.now_ns() >= target * 100
}

fn h_liveness_false(_ &simulation.Sim, _ voidptr) bool {
	return false
}

fn run_simulation_harness_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut cat_sec := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut int_tert := i64(0)
	mut bool_out := false
	mut bool_sec := false
	mut bool_tert := false
	mut text_out := ''
	mut items_out := []json2.Any{}

	match op {
		'net_order_and_partition' {
			nc := int(ctx.when_int(case_id, 'int_input')!)
			lat := u64(ctx.when_int(case_id, 'int_arg')!)
			mut net := simulation.new_sim_net(simulation.NetConfig{
				node_count:        nc
				max_in_flight:     8
				max_payload_bytes: 64
				base_latency_ns:   lat
				max_jitter_ns:     0
				delivery_order:    .fifo_per_link
			})!
			defer {
				net.destroy()
			}
			mut rng := random.seeded(random.seed_from_u64(1), .pcg32_v1)!
			mut frng := random.seeded(random.seed_from_u64(2), .pcg32_v1)!
			mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				fi.destroy()
			}
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'net-ord'
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       32
				max_payload_bytes: 32
				max_tag_bytes:     16
			})!
			defer {
				tr.destroy()
			}
			p1 := [u8(1)]
			p2 := [u8(2)]
			defer {
				unsafe {
					p1.free()
					p2.free()
				}
			}
			_ = net.send(0, 1, 10, p1, mut rng, mut frng, mut fi, mut tr)!
			_ = net.send(0, 1, 20, p2, mut rng, mut frng, mut fi, mut tr)!
			mut pkt1, st1 := net.try_deliver(200, mut rng, mut frng, mut fi, mut tr)!
			mut pkt2, st2 := net.try_deliver(200, mut rng, mut frng, mut fi, mut tr)!
			assert st1 == .delivered && st2 == .delivered
			assert pkt1.seq() < pkt2.seq()
			pkt1.destroy()
			pkt2.destroy()
			int_out = 2

			net.partition(0, 1)!
			mut rev_blocked := false
			if _ := net.send(1, 0, 210, p1, mut rng, mut frng, mut fi, mut tr) {
			} else {
				rev_blocked = errors.code_of(err) == simulation.err_network_partitioned
				errors.destroy_error(err)
			}
			if _ := net.send(0, 1, 210, p1, mut rng, mut frng, mut fi, mut tr) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			bool_out = rev_blocked && net.is_partitioned(0, 1) && net.is_partitioned(1, 0)
			net.heal(0, 1)!
			_ = net.send(0, 1, 220, p1, mut rng, mut frng, mut fi, mut tr)!
			mut pkt3, st3 := net.try_deliver(400, mut rng, mut frng, mut fi, mut tr)!
			bool_sec = st3 == .delivered
			pkt3.destroy()
		}
		'net_faults' {
			seed_v := u64(ctx.when_int(case_id, 'int_input')!)
			delay_v := u64(ctx.when_int(case_id, 'int_arg')!)
			mut net := simulation.new_sim_net(simulation.NetConfig{
				node_count:        3
				max_in_flight:     8
				max_payload_bytes: 64
				base_latency_ns:   100
				max_jitter_ns:     0
				delivery_order:    .fifo_per_link
			})!
			defer {
				net.destroy()
			}
			mut rng := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut frng := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         8
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				fi.destroy()
			}
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'net-flt'
				seed:              seed_v
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       32
				max_payload_bytes: 32
				max_tag_bytes:     16
			})!
			defer {
				tr.destroy()
			}
			msg := [u8(9)]
			defer {
				unsafe {
					msg.free()
				}
			}
			// 1) Duplicate
			fi.inject(simulation.FaultRule{
				rule_id:         1
				point:           .network_send
				kind:            .duplicate
				schedule:        .always
				max_activations: 1
			})!
			_ = net.send(0, 1, 0, msg, mut rng, mut frng, mut fi, mut tr)!

			// 2) Drop
			fi.clear()
			fi.inject(simulation.FaultRule{
				rule_id:         2
				point:           .network_send
				kind:            .drop
				schedule:        .always
				max_activations: 1
			})!
			_ = net.send(0, 1, 0, msg, mut rng, mut frng, mut fi, mut tr)!
			int_sec = i64(net.stats().dropped)

			// 3) Delay
			fi.clear()
			fi.inject(simulation.FaultRule{
				rule_id:         3
				point:           .network_send
				kind:            .delay
				schedule:        .always
				delay_ns:        delay_v
				max_activations: 1
			})!
			_ = net.send(0, 1, 0, msg, mut rng, mut frng, mut fi, mut tr)!

			mut dup_deliv := 0
			for {
				mut pkt, st := net.try_deliver(100, mut rng, mut frng, mut fi, mut tr)!
				if st == .delivered {
					dup_deliv++
					pkt.destroy()
				} else if st == .empty {
					break
				}
			}
			int_out = i64(dup_deliv)

			mut pkt_d, st_d := net.try_deliver(350, mut rng, mut frng, mut fi, mut tr)!
			assert st_d == .delivered
			int_tert = i64(pkt_d.deliver_at_ns())
			pkt_d.destroy()
			st_final := net.stats()
			bool_out = st_final.sent + st_final.duplicated == st_final.delivered + st_final.dropped + u64(st_final.in_flight)
		}
		'disk_fsync_crash_drop' {
			sec_sz := int(ctx.when_int(case_id, 'int_input')!)
			sec_cnt := int(ctx.when_int(case_id, 'int_arg')!)
			mut disk := simulation.new_sim_disk(simulation.DiskConfig{
				sector_size:        sec_sz
				sector_count:       sec_cnt
				max_pending_writes: 4
				crash_policy:       .drop_all_unflushed
			})!
			defer {
				disk.destroy()
			}
			mut frng := random.seeded(random.seed_from_u64(1), .pcg32_v1)!
			mut crng := random.seeded(random.seed_from_u64(2), .pcg32_v1)!
			mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				fi.destroy()
			}
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'dsk-drop'
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       32
				max_payload_bytes: 32
				max_tag_bytes:     16
			})!
			defer {
				tr.destroy()
			}
			d_fsync := []u8{len: sec_sz, init: u8(0x11)}
			d_dirty := []u8{len: sec_sz, init: u8(0x22)}
			mut rbuf := []u8{len: sec_sz}
			defer {
				unsafe {
					d_fsync.free()
					d_dirty.free()
					rbuf.free()
				}
			}
			_ = disk.write_sector(0, d_fsync, 10, mut frng, mut fi, mut tr)!
			int_out = i64(disk.dirty_count())
			_ = disk.fsync(20, mut frng, mut fi, mut tr)!
			int_sec = i64(disk.dirty_count())
			_ = disk.write_sector(1, d_dirty, 30, mut frng, mut fi, mut tr)!
			_ = disk.simulate_crash(40, mut crng, mut tr)!
			_ = disk.read_sector_into(0, 50, mut rbuf, mut frng, mut fi, mut tr)!
			bool_out = rbuf[0] == 0x11
			_ = disk.read_sector_into(1, 60, mut rbuf, mut frng, mut fi, mut tr)!
			bool_sec = rbuf[0] == 0x00
		}
		'disk_partial_crash_faults' {
			seed_v := u64(ctx.when_int(case_id, 'int_input')!)
			pbytes := int(ctx.when_int(case_id, 'int_arg')!)
			dcfg := simulation.DiskConfig{
				sector_size:        64
				sector_count:       8
				max_pending_writes: 4
				crash_policy:       .seeded_partial_unflushed
			}
			mut d1 := simulation.new_sim_disk(dcfg)!
			mut d2 := simulation.new_sim_disk(dcfg)!
			defer {
				d1.destroy()
				d2.destroy()
			}
			mut fi1 := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			mut fi2 := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				fi1.destroy()
				fi2.destroy()
			}
			mut tr1 := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'dp1'
				seed:              seed_v
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       32
				max_payload_bytes: 32
				max_tag_bytes:     16
			})!
			mut tr2 := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'dp2'
				seed:              seed_v
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       32
				max_payload_bytes: 32
				max_tag_bytes:     16
			})!
			defer {
				tr1.destroy()
				tr2.destroy()
			}
			mut f1 := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut f2 := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut c1 := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut c2 := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			pat := []u8{len: 64, init: u8(0xab)}
			defer {
				unsafe {
					pat.free()
				}
			}
			fi1.inject(simulation.FaultRule{
				rule_id:         1
				point:           .disk_write
				kind:            .partial_write
				schedule:        .always
				partial_bytes:   pbytes
				max_activations: 1
			})!
			fi2.inject(simulation.FaultRule{
				rule_id:         1
				point:           .disk_write
				kind:            .partial_write
				schedule:        .always
				partial_bytes:   pbytes
				max_activations: 1
			})!
			w1 := d1.write_sector(0, pat, 10, mut f1, mut fi1, mut tr1)!
			int_out = i64(w1)
			_ = d2.write_sector(0, pat, 10, mut f2, mut fi2, mut tr2)!
			mut sec_pat := []u8{len: 64}
			defer {
				unsafe { sec_pat.free() }
			}
			for s := u32(1); s < 4; s++ {
				for k in 0 .. 64 {
					sec_pat[k] = u8(0x20 + s)
				}
				_ = d1.write_sector(s, sec_pat, 10 + u64(s), mut f1, mut fi1, mut tr1)!
				_ = d2.write_sector(s, sec_pat, 10 + u64(s), mut f2, mut fi2, mut tr2)!
			}
			cr1 := d1.simulate_crash(20, mut c1, mut tr1)!
			cr2 := d2.simulate_crash(20, mut c2, mut tr2)!
			bool_out = cr1.persisted_dirty_sectors == cr2.persisted_dirty_sectors
				&& cr1.dropped_dirty_sectors == cr2.dropped_dirty_sectors
				&& simulation.digest_equals(cr1.durable_digest, cr2.durable_digest)

			// .disk_fsync fail_error leaves durable_bytes unchanged
			pre_dig := d1.durable_digest()!
			_ = d1.write_sector(4, pat, 30, mut f1, mut fi1, mut tr1)!
			fi1.inject(simulation.FaultRule{
				rule_id:         2
				point:           .disk_fsync
				kind:            .fail_error
				schedule:        .always
				max_activations: 1
			})!
			if _ := d1.fsync(40, mut f1, mut fi1, mut tr1) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			post_dig := d1.durable_digest()!
			bool_sec = simulation.digest_equals(pre_dig, post_dig)
		}
		'sim_run_and_replay' {
			seed_v := u64(ctx.when_int(case_id, 'int_input')!)
			steps_v := u64(ctx.when_int(case_id, 'int_arg')!)
			cfg := hdrift_sim_cfg(seed_v, .disabled, .disabled)
			mut s1 := simulation.new_sim(cfg)!
			mut s2 := simulation.new_sim(cfg)!
			defer {
				s1.destroy()
				s2.destroy()
			}
			mut bctx_root := bctx.background()
			opts := simulation.SimRunOptions{
				max_steps:           steps_v
				max_virtual_time_ns: steps_v * 200
				step_advance_ns:     100
				safety_policy:       .none
				liveness_policy:     .none
			}
			r1 := s1.run(mut bctx_root, opts, h_replay_step, unsafe { nil }, unsafe { nil },
				unsafe { nil })!
			r2 := s2.run(mut bctx_root, opts, h_replay_step, unsafe { nil }, unsafe { nil },
				unsafe { nil })!
			int_out = i64(r1.steps_executed)
			int_sec = i64(r1.final_time_ns)
			bool_out = simulation.digest_equals(r1.trace_digest, r2.trace_digest)
			vrep := s2.replay_verify(s1.trace_view(), .exact_strict)!
			bool_sec = vrep.matched
		}
		'sim_safety_violation' {
			fail_step := u64(ctx.when_int(case_id, 'int_input')!)
			mut sim := simulation.new_sim(hdrift_sim_cfg(1, .disabled, .disabled))!
			defer {
				sim.destroy()
			}
			mut bctx_root := bctx.background()
			if _ := sim.run(mut bctx_root, simulation.SimRunOptions{
				max_steps:           10
				max_virtual_time_ns: 2000
				step_advance_ns:     100
				safety_policy:       .check_every_step
				liveness_policy:     .none
			}, h_safety_step, h_safety_fail, unsafe { nil }, voidptr(&fail_step)) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			int_out = i64(sim.now_ns() / 100)
			bool_out = sim.now_ns() == 1000
		}
		'sim_liveness' {
			max_st := u64(ctx.when_int(case_id, 'int_input')!)
			target_st := u64(ctx.when_int(case_id, 'int_arg')!)
			mut s_ok := simulation.new_sim(hdrift_sim_cfg(1, .disabled, .disabled))!
			defer {
				s_ok.destroy()
			}
			mut bctx_root := bctx.background()
			rep := s_ok.run(mut bctx_root, simulation.SimRunOptions{
				max_steps:           max_st
				max_virtual_time_ns: 2000
				step_advance_ns:     100
				safety_policy:       .none
				liveness_policy:     .require_before_end
			}, h_safety_step, unsafe { nil }, h_liveness_ok, voidptr(&target_st))!
			int_out = i64(rep.steps_executed)
			bool_out = rep.liveness_satisfied

			mut s_fail := simulation.new_sim(hdrift_sim_cfg(2, .disabled, .disabled))!
			defer {
				s_fail.destroy()
			}
			if _ := s_fail.run(mut bctx_root, simulation.SimRunOptions{
				max_steps:           max_st
				max_virtual_time_ns: 2000
				step_advance_ns:     100
				safety_policy:       .none
				liveness_policy:     .require_before_end
			}, h_safety_step, unsafe { nil }, h_liveness_false, unsafe { nil }) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			bool_sec = false
		}
		'sim_context_cancel' {
			mut sim := simulation.new_sim(hdrift_sim_cfg(1, .disabled, .disabled))!
			defer {
				sim.destroy()
			}
			msrc := sim.clock_monotonic_source()!
			mut rctx := bctx.background_with_clock(msrc)!
			defer {
				rctx.destroy()
			}
			mut cctx, mut ccancel := bctx.with_cancel_bounded(mut rctx, 4, 4)!
			defer {
				ccancel.close()
				cctx.destroy()
			}
			ccancel.cancel()
			if _ := sim.run(mut cctx, simulation.SimRunOptions{
				max_steps:           5
				max_virtual_time_ns: 1000
				step_advance_ns:     100
				safety_policy:       .none
				liveness_policy:     .none
			}, h_safety_step, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			int_out = i64(sim.now_ns())

			mut dctx, mut dcancel := bctx.with_deadline_bounded(mut rctx, 50, 4, 4)!
			defer {
				dcancel.close()
				dctx.destroy()
			}
			_ = sim.advance_clock_ns(100)!
			if _ := sim.run(mut dctx, simulation.SimRunOptions{
				max_steps:           5
				max_virtual_time_ns: 1000
				step_advance_ns:     100
				safety_policy:       .none
				liveness_policy:     .none
			}, h_safety_step, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
			} else {
				int_sec = i64(errors.code_of(err))
				cat_sec = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'harness_zero_and_disabled' {
			if _ := simulation.new_sim(simulation.SimConfig{}) {
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			mut zsim := simulation.Sim{}
			if _ := zsim.advance_clock_ns(10) {
			} else {
				int_sec = i64(errors.code_of(err))
				cat_sec = hcat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			mut sim := simulation.new_sim(hdrift_sim_cfg(1, .disabled, .disabled))!
			defer {
				sim.destroy()
			}
			if _ := sim.net_partition(0, 1) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = hcat_name(errors.category_of(err))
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
	obs_map['category_secondary'] = json2.Any(cat_sec)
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

fn test_simulation_harness_contract() ! {
	cases := [
		'sim-net-delivery-order-and-partition',
		'sim-net-faults-drop-delay-duplicate',
		'sim-disk-buffered-vs-fsync-crash-drop',
		'sim-disk-seeded-partial-crash-and-faults',
		'sim-harness-deterministic-run-and-replay',
		'sim-harness-safety-invariant-violation',
		'sim-harness-liveness-satisfied-vs-timeout',
		'sim-harness-context-cancel-and-deadline',
		'sim-harness-zero-value-and-disabled-adapters',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'simulation-harness'
		test:     'tools.drift.tests.simulation_harness_drift_test#test_simulation_harness_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_simulation_harness_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
