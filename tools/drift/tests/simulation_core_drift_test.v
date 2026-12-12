module main

import base.clock
import base.errors
import drift_v
import kernels.random
import simulation
import time
import x.json2

fn drift_wall() clock.Timestamp {
	return clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual) or {
		errors.destroy_error(err)
		panic('unexpected timestamp error')
	}
}

fn cat_name(c errors.Code) string {
	return errors.code_name(c)
}

fn run_simulation_core_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'vclock_monotonic_bounds' {
			init_ns := u64(ctx.when_int(case_id, 'int_input')!)
			step_ns := u64(ctx.when_int(case_id, 'int_arg')!)
			max_adv := u64(ctx.when_int(case_id, 'int_limit')!)
			mut vc := simulation.new_virtual_clock(simulation.VirtualClockConfig{
				initial_wall:     drift_wall()
				initial_mono_ns:  init_ns
				max_advance_ns:   max_adv
				wall_skew_policy: .forbid_wall_jumps
			})!
			defer {
				vc.destroy()
			}
			_ = vc.advance_ns(max_adv)!
			_ = vc.advance_ns(step_ns)!
			int_out = i64(vc.now_ns())
			snap_adv := vc.advances()

			if _ := vc.advance(time.Duration(-1)) {
			} else {
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			if _ := vc.advance_ns(max_adv + 1) {
			} else {
				int_tert = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			if _ := vc.advance_to_ns(u64(int_out) - 1) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			bool_out = vc.now_ns() == u64(int_out) && vc.advances() == snap_adv
		}
		'vclock_wall_skew' {
			init_ns := u64(ctx.when_int(case_id, 'int_input')!)
			skew_ns := ctx.when_int(case_id, 'int_arg')!
			mut vc_forbid := simulation.new_virtual_clock(simulation.VirtualClockConfig{
				initial_wall:     drift_wall()
				initial_mono_ns:  init_ns
				max_advance_ns:   1_000_000
				wall_skew_policy: .forbid_wall_jumps
			})!
			defer {
				vc_forbid.destroy()
			}
			if _ := vc_forbid.apply_wall_skew(skew_ns) {
			} else {
				int_sec = i64(errors.code_of(err))
				cat_sec = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			mut vc_allow := simulation.new_virtual_clock(simulation.VirtualClockConfig{
				initial_wall:     drift_wall()
				initial_mono_ns:  init_ns
				max_advance_ns:   1_000_000
				wall_skew_policy: .allow_wall_jumps
			})!
			defer {
				vc_allow.destroy()
			}
			w0 := vc_allow.wall_now()!
			vc_allow.apply_wall_skew(skew_ns)!
			w1 := vc_allow.wall_now()!
			int_out = i64(vc_allow.now_ns())
			bool_out = w1.unix_seconds() != w0.unix_seconds()
			bool_sec = vc_allow.now_ns() == init_ns
		}
		'fault_declared_points' {
			tag_ok := ctx.when_str(case_id, 'text_arg')!
			tag_bad := ctx.when_str(case_id, 'text_extra')!
			mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         8
				max_custom_points: 4
				max_tag_bytes:     32
			})!
			defer {
				fi.destroy()
			}
			fi.declare_point(tag_ok)!
			bool_out = fi.has_point(.custom, tag_ok)
			bool_sec = fi.has_point(.custom, tag_bad)

			if _ := fi.inject(simulation.FaultRule{
				rule_id:         1
				point:           .disk_fsync
				kind:            .duplicate
				schedule:        .always
				max_activations: 1
			}) {
			} else {
				int_out = i64(errors.code_of(err))
				cat_sec = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			if _ := fi.inject(simulation.FaultRule{
				rule_id:         2
				point:           .custom
				point_tag:       tag_bad
				kind:            .fail_error
				schedule:        .always
				max_activations: 1
			}) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'fault_schedules' {
			seed_v := u64(ctx.when_int(case_id, 'int_input')!)
			nth_v := u64(ctx.when_int(case_id, 'int_arg')!)
			max_act := u64(ctx.when_int(case_id, 'int_limit')!)
			mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         8
				max_custom_points: 2
				max_tag_bytes:     32
			})!
			defer {
				fi.destroy()
			}
			mut rng := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			fi.inject(simulation.FaultRule{
				rule_id:         1
				point:           .network_send
				kind:            .drop
				schedule:        .always
				max_activations: max_act
			})!
			for _ in 0 .. 5 {
				_ = fi.evaluate(.network_send, '', 0, mut rng)!
			}
			int_out = i64(fi.total_activations())

			mut fi2 := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         8
				max_custom_points: 2
				max_tag_bytes:     32
			})!
			defer {
				fi2.destroy()
			}
			fi2.inject(simulation.FaultRule{
				rule_id:         2
				point:           .network_deliver
				kind:            .drop
				schedule:        .nth_hit
				trigger_hit:     nth_v
				max_activations: 1
			})!
			mut nth_fires := 0
			for _ in 0 .. 4 {
				d := fi2.evaluate(.network_deliver, '', 0, mut rng)!
				if d.triggered {
					nth_fires++
				}
			}
			int_sec = i64(nth_fires)

			// Window [100, 200)
			fi2.inject(simulation.FaultRule{
				rule_id:         3
				point:           .disk_read
				kind:            .fail_error
				schedule:        .window_ns
				start_ns:        100
				end_ns:          200
				max_activations: 5
			})!
			w_before := fi2.evaluate(.disk_read, '', 99, mut rng)!
			w_start := fi2.evaluate(.disk_read, '', 100, mut rng)!
			w_end := fi2.evaluate(.disk_read, '', 200, mut rng)!
			bool_out = !w_before.triggered && w_start.triggered && !w_end.triggered

			// Probabilistic determinism
			mut pa := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			mut pb := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				pa.destroy()
				pb.destroy()
			}
			prob_rule := simulation.FaultRule{
				rule_id:         4
				point:           .network_send
				kind:            .drop
				schedule:        .probabilistic
				probability:     0.5
				max_activations: 10
			}
			pa.inject(prob_rule)!
			pb.inject(prob_rule)!
			mut ra := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut rb := random.seeded(random.seed_from_u64(seed_v), .pcg32_v1)!
			mut same_prob := true
			for _ in 0 .. 10 {
				da := pa.evaluate(.network_send, '', 0, mut ra)!
				db := pb.evaluate(.network_send, '', 0, mut rb)!
				if da.triggered != db.triggered {
					same_prob = false
				}
			}
			bool_sec = same_prob

			// First-firing-rule winner in insertion order
			mut fw := simulation.new_fault_injector(simulation.FaultInjectorConfig{
				max_rules:         4
				max_custom_points: 0
				max_tag_bytes:     16
			})!
			defer {
				fw.destroy()
			}
			fw.inject(simulation.FaultRule{
				rule_id:         10
				point:           .disk_fsync
				kind:            .fail_error
				schedule:        .always
				max_activations: 1
			})!
			fw.inject(simulation.FaultRule{
				rule_id:         20
				point:           .disk_fsync
				kind:            .fail_error
				schedule:        .always
				max_activations: 1
			})!
			dw := fw.evaluate(.disk_fsync, '', 0, mut ra)!
			bool_tert = dw.triggered && dw.rule_id == 10
		}
		'trace_roundtrip_tamper' {
			btag := ctx.when_str(case_id, 'text_arg')!
			seed_v := u64(ctx.when_int(case_id, 'int_input')!)
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         btag
				seed:              seed_v
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       16
				max_payload_bytes: 64
				max_tag_bytes:     32
			})!
			defer {
				tr.destroy()
			}
			p := [u8(1), 2, 3]
			defer {
				unsafe {
					p.free()
				}
			}
			_ = tr.record(10, .clock_advance, 1, 10, p)!
			_ = tr.record(20, .event_dispatch, 2, 20, p)!
			_ = tr.record(30, .nondet_input, 3, 30, p)!

			sz := tr.encoded_size_bytes()!
			mut short := []u8{len: sz - 1, init: u8(0x77)}
			defer {
				unsafe {
					short.free()
				}
			}
			if _ := tr.encode_into(mut short) {
			} else {
				bool_tert = errors.code_of(err) == simulation.err_buffer_too_small && short[0] == 0x77
				errors.destroy_error(err)
			}
			mut buf := []u8{len: sz}
			defer {
				unsafe {
					buf.free()
				}
			}
			_ = tr.encode_into(mut buf)!
			limits := simulation.TraceDecodeLimits{
				max_frame_bytes:   4096
				max_entries:       16
				max_payload_bytes: 64
				max_tag_bytes:     32
			}
			mut dec := simulation.decode_trace(buf, .crc32c, limits)!
			defer {
				dec.destroy()
			}
			int_out = i64(dec.len())
			d1 := tr.digest()!
			d2 := dec.digest()!
			bool_out = simulation.digest_equals(d1, d2)
			h1 := tr.header()
			h2 := dec.header()
			bool_sec = h1.build_tag == h2.build_tag && h1.seed == h2.seed

			buf[buf.len / 2] ^= 0x01
			if mut bad := simulation.decode_trace(buf, .crc32c, limits) {
				bad.destroy()
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'trace_monotonic_and_divergence' {
			tag_a := ctx.when_str(case_id, 'text_arg')!
			tag_b := ctx.when_str(case_id, 'text_extra')!
			mut ta := simulation.new_trace(simulation.TraceConfig{
				build_tag:         tag_a
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       16
				max_payload_bytes: 32
				max_tag_bytes:     32
			})!
			mut tb := simulation.new_trace(simulation.TraceConfig{
				build_tag:         tag_b
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       16
				max_payload_bytes: 32
				max_tag_bytes:     32
			})!
			defer {
				ta.destroy()
				tb.destroy()
			}
			empty_p := []u8{}
			_ = ta.record(10, .clock_advance, 0, 0, empty_p)!
			_ = ta.record(20, .event_dispatch, 1, 1, empty_p)!
			_ = tb.record(10, .clock_advance, 0, 0, empty_p)!
			_ = tb.record(20, .event_dispatch, 1, 1, empty_p)!

			r_strict := ta.verify_replay(&tb, .exact_strict)!
			r_cross := ta.verify_replay(&tb, .cross_build_deterministic)!
			bool_out = r_strict.matched
			bool_sec = r_cross.matched

			mut tc := simulation.new_trace(simulation.TraceConfig{
				build_tag:         tag_a
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       16
				max_payload_bytes: 32
				max_tag_bytes:     32
			})!
			defer {
				tc.destroy()
			}
			_ = tc.record(10, .clock_advance, 0, 0, empty_p)!
			_ = tc.record(20, .event_dispatch, 99, 1, empty_p)!
			r_div := ta.verify_replay(&tc, .exact_strict)!
			int_out = i64(r_div.first_divergence_index)

			if _ := ta.record(15, .clock_advance, 0, 0, empty_p) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'trace_nondet_cursor' {
			actor := u32(ctx.when_int(case_id, 'int_input')!)
			code_v := u32(ctx.when_int(case_id, 'int_arg')!)
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'cur-test'
				seed:              1
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       16
				max_payload_bytes: 32
				max_tag_bytes:     32
			})!
			defer {
				tr.destroy()
			}
			in1 := [u8(0x11), 0x22]
			in2 := [u8(0x33), 0x44]
			defer {
				unsafe {
					in1.free()
					in2.free()
				}
			}
			_ = tr.record(10, .nondet_input, actor, code_v, in1)!
			_ = tr.record(20, .nondet_input, actor, code_v + 1, in2)!
			mut cur := tr.replay_cursor()!
			mut dst := []u8{len: 8}
			defer {
				unsafe {
					dst.free()
				}
			}
			n1 := cur.next_nondet_input_into(&tr, actor, code_v, mut dst)!
			n2 := cur.next_nondet_input_into(&tr, actor, code_v + 1, mut dst)!
			bool_out = n1 == 2 && n2 == 2 && dst[0] == 0x33 && dst[1] == 0x44
			int_out = 2

			pos_snap := cur.position()
			if _ := cur.next_nondet_input_into(&tr, actor, code_v, mut dst) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			assert cur.position() == pos_snap
		}
		'core_zero_and_unset' {
			if _ := simulation.new_virtual_clock(simulation.VirtualClockConfig{}) {
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			mut zvc := simulation.VirtualClock{}
			if _ := zvc.advance_ns(1) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
		}
		'sha256_nist_vectors' {
			txt := ctx.when_str(case_id, 'text_arg')!
			mut h := simulation.new_hasher256()
			mut b := []u8{len: txt.len}
			defer {
				unsafe {
					b.free()
				}
			}
			for i in 0 .. txt.len {
				b[i] = txt[i]
			}
			h.write(b)
			d := h.sum()!
			mut hex_buf := []u8{len: 64}
			defer {
				unsafe {
					hex_buf.free()
				}
			}
			_ = simulation.digest_hex_into(d, mut hex_buf)!
			text_out = hex_buf.bytestr()

			empty_b := []u8{}
			de := simulation.sha256_bytes(empty_b)
			_ = simulation.digest_hex_into(de, mut hex_buf)!
			empty_hex := hex_buf.bytestr()
			defer {
				unsafe {
					empty_hex.free()
				}
			}
			bool_out = empty_hex == 'e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855'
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

fn test_simulation_core_contract() ! {
	cases := [
		'sim-virtual-clock-monotonic-and-bounds',
		'sim-virtual-clock-wall-skew-policy',
		'sim-fault-injector-declared-points-only',
		'sim-fault-injector-deterministic-schedules',
		'sim-trace-roundtrip-and-tamper-fail-closed',
		'sim-trace-monotonic-time-and-replay-divergence',
		'sim-trace-nondet-input-replay-cursor',
		'sim-zero-value-and-unset-policy-rejected',
		'sim-sha256-nist-reference-vectors',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'simulation-core'
		test:     'tools.drift.tests.simulation_core_drift_test#test_simulation_core_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_simulation_core_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
