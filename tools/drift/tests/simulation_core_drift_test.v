module main

import base.clock
import base.errors
import codec
import drift_v
import kernels.random
import simulation
import time
import x.json2

fn drift_frame_v2(inner []u8) ![]u8 {
	needed := codec.frame_header_bytes + inner.len + codec.frame_checksum_bytes
	clim := codec.Limits{
		max_frame_bytes:   u64(needed) + 64
		max_nesting_depth: 1
		max_elements:      128
		max_string_bytes:  64
	}
	mut out := []u8{len: needed}
	_ = codec.encode_frame_into(mut out, inner, .crc32c, clim) or {
		unsafe { out.free() }
		return err
	}
	return out
}

fn drift_write_u32_le(mut buf []u8, off int, v u32) {
	buf[off] = u8(v & 0xff)
	buf[off + 1] = u8((v >> 8) & 0xff)
	buf[off + 2] = u8((v >> 16) & 0xff)
	buf[off + 3] = u8((v >> 24) & 0xff)
}

fn drift_write_u64_le(mut buf []u8, off int, v u64) {
	buf[off] = u8(v & 0xff)
	buf[off + 1] = u8((v >> 8) & 0xff)
	buf[off + 2] = u8((v >> 16) & 0xff)
	buf[off + 3] = u8((v >> 24) & 0xff)
	buf[off + 4] = u8((v >> 32) & 0xff)
	buf[off + 5] = u8((v >> 40) & 0xff)
	buf[off + 6] = u8((v >> 48) & 0xff)
	buf[off + 7] = u8((v >> 56) & 0xff)
}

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
		'trace_v2_roundtrip_parity' {
			btag := ctx.when_str(case_id, 'text_arg')!
			n_entries := int(ctx.when_int(case_id, 'int_input')!)
			cp_iv := int(ctx.when_int(case_id, 'int_arg')!)
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         btag
				seed:              2026
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       n_entries
				max_payload_bytes: 32
				max_tag_bytes:     32
			})!
			defer { tr.destroy() }
			p2 := [u8(0xca), 0xfe]
			empty_p := []u8{}
			defer { unsafe { p2.free() } }
			mut ts := u64(100)
			for i in 0 .. n_entries {
				if (i % 3) != 0 {
					ts += u64(50 * (i + 1))
				}
				actor := if (i % 2) == 0 { u32(i) } else { max_u32 - u32(i) }
				code_v := if (i % 2) == 0 { max_u32 - u32(i * 3) } else { u32(i * 7) }
				pl := if (i % 4) == 0 { p2 } else { empty_p }
				_ = tr.record(ts, .event_dispatch, actor, code_v, pl)!
			}
			v1_sz := tr.encoded_size_bytes()!
			opts := simulation.TraceV2Options{
				checkpoint_interval: cp_iv
			}
			v2_sz := tr.encoded_v2_size_bytes(opts)!
			bool_sec = v2_sz < v1_sz
			mut short_buf := []u8{len: v2_sz - 1, init: u8(0x66)}
			defer { unsafe { short_buf.free() } }
			if _ := tr.encode_v2_into(mut short_buf, opts) {
			} else {
				mut untouched := errors.code_of(err) == simulation.err_buffer_too_small
				for b in short_buf {
					if b != 0x66 {
						untouched = false
					}
				}
				bool_tert = untouched
				errors.destroy_error(err)
			}
			mut v2_buf := []u8{len: v2_sz}
			defer { unsafe { v2_buf.free() } }
			_ = tr.encode_v2_into(mut v2_buf, opts)!
			lim := simulation.TraceDecodeLimits{
				max_frame_bytes:   u64(v1_sz) + 64
				max_entries:       n_entries
				max_payload_bytes: 32
				max_tag_bytes:     32
			}
			mut dec := simulation.decode_trace(v2_buf, .crc32c, lim)!
			defer { dec.destroy() }
			idx := simulation.open_trace_v2_index(v2_buf, .crc32c, lim)!
			int_out = i64(dec.len())
			int_sec = i64(idx.checkpoint_count())
			d1 := tr.digest()!
			d2 := dec.digest()!
			ed1 := tr.entries_digest()!
			ed2 := dec.entries_digest()!
			rep := tr.verify_replay(&dec, .exact_strict)!
			bool_out = simulation.digest_equals(d1, d2) && simulation.digest_equals(ed1, ed2)
				&& rep.matched
			if _ := tr.encoded_v2_size_bytes(simulation.TraceV2Options{}) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'trace_v2_seek_and_cursor' {
			n_entries := int(ctx.when_int(case_id, 'int_input')!)
			cp_iv := int(ctx.when_int(case_id, 'int_arg')!)
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'seek-v2'
				seed:              7
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       n_entries
				max_payload_bytes: 16
				max_tag_bytes:     32
			})!
			defer { tr.destroy() }
			p2 := [u8(0x12), 0x34]
			empty_p := []u8{}
			defer { unsafe { p2.free() } }
			for i in 0 .. n_entries {
				t_ns := if i < 10 {
					u64(i * 100)
				} else if i <= 25 {
					u64(5000)
				} else {
					u64(6000 + (i - 26) * 100)
				}
				pl := if (i % 3) == 0 { p2 } else { empty_p }
				_ = tr.record(t_ns, .event_dispatch, u32(i % 4), u32(50 - i), pl)!
			}
			opts := simulation.TraceV2Options{
				checkpoint_interval: cp_iv
			}
			sz := tr.encoded_v2_size_bytes(opts)!
			mut buf := []u8{len: sz}
			defer { unsafe { buf.free() } }
			_ = tr.encode_v2_into(mut buf, opts)!
			lim := simulation.TraceDecodeLimits{
				max_frame_bytes:   u64(sz) + 64
				max_entries:       n_entries
				max_payload_bytes: 16
				max_tag_bytes:     32
			}
			idx := simulation.open_trace_v2_index(buf, .crc32c, lim)!
			r_dup := idx.seek_time_ns(5000)!
			r_after := idx.seek_time_ns(5001)!
			r_end := idx.seek_time_ns(999_999)!
			int_out = i64(r_dup.index)
			int_sec = i64(r_after.index)
			bool_sec = r_end.found
			mut cur := idx.cursor_at_time_ns(5000)!
			mut streamed := 0
			mut all_match := true
			for {
				s := cur.next()!
				if !s.found {
					break
				}
				exp := tr.at(10 + streamed)!
				if s.index != 10 + streamed || s.entry.seq != exp.seq
					|| s.entry.time_ns != exp.time_ns || s.entry.kind != exp.kind
					|| s.entry.actor_id != exp.actor_id || s.entry.code != exp.code
					|| s.entry.payload.len != exp.payload.len {
					all_match = false
				} else {
					for bi in 0 .. exp.payload.len {
						if s.entry.payload[bi] != exp.payload[bi] {
							all_match = false
						}
					}
				}
				streamed++
			}
			int_tert = i64(streamed)
			bool_out = all_match
			if _ := idx.entry_at(n_entries) {
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'trace_v2_corruption' {
			cp_iv := int(ctx.when_int(case_id, 'int_arg')!)
			mut tr := simulation.new_trace(simulation.TraceConfig{
				build_tag:         'corrupt'
				seed:              55
				rng_algorithm:     .pcg32_v1
				checksum:          .crc32c
				max_entries:       8
				max_payload_bytes: 16
				max_tag_bytes:     32
			})!
			defer { tr.destroy() }
			empty_p := []u8{}
			_ = tr.record(100, .clock_advance, 1, 10, empty_p)!
			_ = tr.record(200, .event_dispatch, 2, 20, empty_p)!
			_ = tr.record(300, .fault_triggered, 3, 30, empty_p)!
			_ = tr.record(400, .state_digest, 4, 40, empty_p)!
			opts := simulation.TraceV2Options{
				checkpoint_interval: cp_iv
			}
			v2_sz := tr.encoded_v2_size_bytes(opts)!
			mut v2_buf := []u8{len: v2_sz}
			defer { unsafe { v2_buf.free() } }
			_ = tr.encode_v2_into(mut v2_buf, opts)!
			lim := simulation.TraceDecodeLimits{
				max_frame_bytes:   4096
				max_entries:       8
				max_payload_bytes: 16
				max_tag_bytes:     32
			}
			// 1. Forged checkpoint cp[1].time_ns = 150 (< entry 1's time_ns=200) with valid recomputed CRC32C.
			inner_len := v2_buf.len - codec.frame_header_bytes - codec.frame_checksum_bytes
			base_inner := unsafe { v2_buf[codec.frame_header_bytes..codec.frame_header_bytes + inner_len] }
			meta_off := 26
			dir_off := 42
			mut forged_cp := base_inner.clone()
			drift_write_u64_le(mut forged_cp, dir_off + 16 + 8, 150)
			f_cp := drift_frame_v2(forged_cp)!
			if mut bad := simulation.decode_trace(f_cp, .crc32c, lim) {
				bad.destroy()
			} else {
				int_out = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			unsafe {
				forged_cp.free()
				f_cp.free()
			}
			// 2. Non-canonical overlong varint inside chunk.
			mut ov := []u8{len: 35 + 1 + 16 + 4}
			ov[0] = `S`
			ov[1] = `I`
			ov[2] = `M`
			ov[3] = `T`
			ov[4] = 2
			ov[14] = u8(random.Algorithm.pcg32_v1)
			drift_write_u32_le(mut ov, 15, 1)
			ov[19] = `a`
			drift_write_u32_le(mut ov, 20, 2)
			drift_write_u32_le(mut ov, 24, 2)
			drift_write_u32_le(mut ov, 28, 1)
			drift_write_u32_le(mut ov, 32, 4)
			drift_write_u64_le(mut ov, 36, 0)
			drift_write_u64_le(mut ov, 44, 10)
			ov[52] = 0x01
			ov[53] = 0x11
			ov[54] = 0x80
			ov[55] = 0x00
			f_ov := drift_frame_v2(ov)!
			if mut bad := simulation.decode_trace(f_ov, .crc32c, lim) {
				bad.destroy()
			} else {
				int_sec = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			unsafe {
				ov.free()
				f_ov.free()
			}
			// 3. v1 bytes passed to open_trace_v2_index rejected with err_invalid_trace.
			v1_sz := tr.encoded_size_bytes()!
			mut v1_buf := []u8{len: v1_sz}
			_ = tr.encode_into(mut v1_buf)!
			if _ := simulation.open_trace_v2_index(v1_buf, .crc32c, lim) {
			} else {
				int_tert = i64(errors.code_of(err))
				errors.destroy_error(err)
			}
			unsafe { v1_buf.free() }
			// 4. Forged trailing byte inside chunk.
			mut trail := []u8{len: base_inner.len + 1}
			copy(mut trail, base_inner)
			orig_slen := u32(base_inner[meta_off + 12]) | (u32(base_inner[meta_off + 13]) << 8) | (u32(base_inner[meta_off + 14]) << 16) | (u32(base_inner[meta_off + 15]) << 24)
			drift_write_u32_le(mut trail, meta_off + 12, orig_slen + 1)
			trail[base_inner.len] = 0x01
			f_tr := drift_frame_v2(trail)!
			if mut bad := simulation.decode_trace(f_tr, .crc32c, lim) {
				bad.destroy()
			} else {
				bool_out = errors.code_of(err) == simulation.err_invalid_trace
				errors.destroy_error(err)
			}
			unsafe {
				trail.free()
				f_tr.free()
			}
			// 5. Outer CRC32C single-bit flip rejected with err_invalid_trace (.corrupt).
			v2_buf[v2_buf.len / 2] ^= 0x01
			if mut bad := simulation.decode_trace(v2_buf, .crc32c, lim) {
				bad.destroy()
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = cat_name(errors.category_of(err))
				bool_sec = errors.code_of(err) == simulation.err_invalid_trace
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
		'sim-trace-v2-delta-roundtrip-and-digest-parity',
		'sim-trace-v2-seek-index-and-cursor',
		'sim-trace-v2-corruption-fail-closed',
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
