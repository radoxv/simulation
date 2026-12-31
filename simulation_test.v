module main

import base.clock
import base.context as bctx
import base.errors
import codec
import kernels.random
import simulation
import tasks.schedule
import time

fn make_test_wall() clock.Timestamp {
	return clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual) or {
		errors.destroy_error(err)
		panic('unexpected timestamp error')
	}
}

fn make_test_trace(seed u64, build_tag string, max_entries int, max_payload int) simulation.Trace {
	return simulation.new_trace(simulation.TraceConfig{
		build_tag:         build_tag
		seed:              seed
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       max_entries
		max_payload_bytes: max_payload
		max_tag_bytes:     64
	}) or {
		errors.destroy_error(err)
		panic('unexpected trace error')
	}
}

fn make_base_sim_config(seed u64, net_mode simulation.AdapterMode, disk_mode simulation.AdapterMode) simulation.SimConfig {
	return simulation.SimConfig{
		build_tag:               'test-build-0.1'
		seed:                    seed
		rng_algorithm:           .pcg32_v1
		clock:                   simulation.VirtualClockConfig{
			initial_wall:     make_test_wall()
			initial_mono_ns:  0
			max_advance_ns:   1_000_000
			wall_skew_policy: .allow_wall_jumps
		}
		faults:                  simulation.FaultInjectorConfig{
			max_rules:         16
			max_custom_points: 8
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
			max_payload_bytes: 256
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

fn test_sha256_vectors_and_helpers() {
	// Empty string
	empty_b := []u8{}
	d_empty := simulation.sha256_bytes(empty_b)
	mut hex_buf := []u8{len: 64}
	defer {
		unsafe {
			hex_buf.free()
		}
	}
	n := simulation.digest_hex_into(d_empty, mut hex_buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert n == 64
	hex_empty := hex_buf.bytestr()
	defer {
		unsafe {
			hex_empty.free()
		}
	}
	assert hex_empty == 'e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855'

	// "abc"
	abc_b := [u8(`a`), `b`, `c`]
	defer {
		unsafe {
			abc_b.free()
		}
	}
	d_abc := simulation.sha256_bytes(abc_b)
	_ = simulation.digest_hex_into(d_abc, mut hex_buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	hex_abc := hex_buf.bytestr()
	defer {
		unsafe {
			hex_abc.free()
		}
	}
	assert hex_abc == 'ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'

	// 448-bit 2-block NIST vector: "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
	msg448 := 'abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq'
	mut h448 := unsafe { &simulation.Hasher256(vcalloc(int(sizeof(simulation.Hasher256)))) }
	mut zero_h := unsafe { &simulation.Hasher256(vcalloc(int(sizeof(simulation.Hasher256)))) }
	if h448 == unsafe { nil } || zero_h == unsafe { nil } {
		unsafe {
			if h448 != nil {
				free(h448)
			}
			if zero_h != nil {
				free(zero_h)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(h448)
			free(zero_h)
		}
	}
	unsafe {
		*h448 = simulation.new_hasher256()
	}
	mut b448 := []u8{len: msg448.len}
	defer {
		unsafe {
			b448.free()
		}
	}
	for i in 0 .. msg448.len {
		b448[i] = msg448[i]
	}
	h448.write(b448)
	d448 := h448.sum() or {
		errors.destroy_error(err)
		assert false
		return
	}
	d448_2 := h448.sum() or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert simulation.digest_equals(d448, d448_2)
	_ = simulation.digest_hex_into(d448, mut hex_buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	hex448 := hex_buf.bytestr()
	defer {
		unsafe {
			hex448.free()
		}
	}
	assert hex448 == '248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1'

	// Small hex buffer fails atomically
	mut short_buf := []u8{len: 63, init: u8(0xaa)}
	defer {
		unsafe {
			short_buf.free()
		}
	}
	if _ := simulation.digest_hex_into(d_abc, mut short_buf) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_buffer_too_small
		errors.destroy_error(err)
	}
	assert short_buf[0] == 0xaa

	// Uninitialized Hasher256 fails closed
	assert !zero_h.is_initialized()
	if _ := zero_h.sum() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_uninitialized
		errors.destroy_error(err)
	}
}

fn test_virtual_clock_and_wall_skew() {
	if _ := simulation.new_virtual_clock(simulation.VirtualClockConfig{}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}

	mut vc := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     make_test_wall()
		initial_mono_ns:  1_000
		max_advance_ns:   500
		wall_skew_policy: .forbid_wall_jumps
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		vc.destroy()
	}
	assert vc.is_initialized()
	assert vc.now_ns() == 1_000
	assert vc.advance_ns(200) or {
		errors.destroy_error(err)
		assert false
		return
	} == 1_200
	assert vc.advances() == 1

	// No-op advance_to_ns(now) does not increment advances()
	assert vc.advance_to_ns(1_200) or {
		errors.destroy_error(err)
		assert false
		return
	} == 1_200
	assert vc.advances() == 1

	// Negative advance rejected atomically
	if _ := vc.advance(time.Duration(-1)) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_negative_advance
		errors.destroy_error(err)
	}
	// Past target rejected atomically
	if _ := vc.advance_to_ns(1_199) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_past_timestamp
		errors.destroy_error(err)
	}
	// Over max_advance_ns rejected atomically
	if _ := vc.advance_ns(501) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}
	// Wall skew forbidden
	if _ := vc.apply_wall_skew(100) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_wall_skew_forbidden
		assert errors.category_of(err) == .conflict
		errors.destroy_error(err)
	}
	assert vc.now_ns() == 1_200
	assert vc.advances() == 1

	// Allow wall jumps
	mut vc2 := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     make_test_wall()
		initial_mono_ns:  5_000
		max_advance_ns:   1_000
		wall_skew_policy: .allow_wall_jumps
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		vc2.destroy()
	}
	w0 := vc2.wall_now() or {
		errors.destroy_error(err)
		assert false
		return
	}
	vc2.apply_wall_skew(-2_000_000_000) or {
		errors.destroy_error(err)
		assert false
		return
	}
	w1 := vc2.wall_now() or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert vc2.now_ns() == 5_000
	assert w1.unix_seconds() == w0.unix_seconds() - 2
	// min_i64 skew rejected
	if _ := vc2.apply_wall_skew(min_i64) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_overflow
		errors.destroy_error(err)
	}
	vc2.destroy()
	vc2.destroy()
}

fn wheel_job_cb(mut _ bctx.Context, user_data voidptr) ! {
	unsafe {
		mut cnt := &int(user_data)
		*cnt = *cnt + 1
	}
}

fn test_virtual_clock_wheel_scheduler_interop() {
	mut vc := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     make_test_wall()
		initial_mono_ns:  1_000
		max_advance_ns:   10_000
		wall_skew_policy: .forbid_wall_jumps
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		vc.destroy()
	}
	msrc := vc.monotonic_source() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut ctx := bctx.background_with_clock(msrc) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		ctx.destroy()
	}
	mut sch := schedule.new_wheel_scheduler(schedule.WheelSchedulerConfig{
		max_jobs:    8
		wheel_slots: 16
		tick_ns:     10
		max_catchup: 8
		clock:       msrc
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		sch.destroy()
	}
	mut fired := 0
	_ = sch.after(100, wheel_job_cb, voidptr(&fired)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = vc.advance_ns(50) or {
		errors.destroy_error(err)
		assert false
		return
	}
	rep1 := sch.tick(mut ctx) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rep1.fired == 0 && fired == 0
	_ = vc.advance_ns(50) or {
		errors.destroy_error(err)
		assert false
		return
	}
	rep2 := sch.tick(mut ctx) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rep2.fired == 1 && fired == 1
}

fn test_fault_injector_declared_points_and_selection() {
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 1
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut rng := random.seeded(random.seed_from_u64(42), .pcg32_v1) or {
		errors.destroy_error(err)
		assert false
		return
	}

	fi.declare_point('rpc_send') or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.declare_point('rpc_send') or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert fi.has_point(.custom, 'rpc_send')
	assert !fi.has_point(.custom, 'undeclared')

	// Second custom point exceeds max_custom_points
	if _ := fi.declare_point('rpc_recv') {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}

	// Undeclared custom point rejected
	if _ := fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .custom
		point_tag:       'undeclared'
		kind:            .fail_error
		schedule:        .always
		max_activations: 1
	}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_unknown_fault_point
		errors.destroy_error(err)
	}

	// Incompatible (point, kind) rejected
	if _ := fi.inject(simulation.FaultRule{
		rule_id:         2
		point:           .disk_fsync
		kind:            .duplicate
		schedule:        .always
		max_activations: 1
	}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_fault
		errors.destroy_error(err)
	}

	// First-firing-rule in insertion order: rule 10 (.nth_hit=2) vs rule 11 (.always)
	fi.inject(simulation.FaultRule{
		rule_id:         10
		point:           .network_send
		kind:            .drop
		schedule:        .nth_hit
		trigger_hit:     2
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         11
		point:           .network_send
		kind:            .fail_error
		schedule:        .always
		max_activations: 2
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	d1 := fi.evaluate(.network_send, '', 0, mut rng) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert d1.triggered && d1.rule_id == 11
	d2 := fi.evaluate(.network_send, '', 0, mut rng) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert d2.triggered && d2.rule_id == 10
	assert fi.total_activations() == 2

	fi.remove(11) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert fi.rule_count() == 1
	if _ := fi.remove(999) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_not_found
		errors.destroy_error(err)
	}
}

fn test_trace_codec_replay_and_cursor() {
	mut t1 := make_test_trace(7, 'build-a', 8, 32)
	defer {
		t1.destroy()
	}
	p1 := [u8(1), 2, 3]
	p2 := [u8(4), 5]
	defer {
		unsafe {
			p1.free()
			p2.free()
		}
	}
	_ = t1.record(10, .nondet_input, 1, 100, p1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = t1.record(20, .clock_advance, 0, 0, []u8{}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = t1.record(30, .nondet_input, 2, 200, p2) or {
		errors.destroy_error(err)
		assert false
		return
	}

	// Backward timestamp rejected atomically
	if _ := t1.record(29, .clock_advance, 0, 0, []u8{}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_past_timestamp
		errors.destroy_error(err)
	}
	assert t1.len() == 3

	// Encode and decode roundtrip
	sz := t1.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut buf := []u8{len: sz}
	defer {
		unsafe {
			buf.free()
		}
	}
	mut short := []u8{len: sz - 1, init: u8(0x55)}
	defer {
		unsafe {
			short.free()
		}
	}
	if _ := t1.encode_into(mut short) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_buffer_too_small
		errors.destroy_error(err)
	}
	assert short[0] == 0x55

	written := t1.encode_into(mut buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert written == sz
	limits := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       16
		max_payload_bytes: 64
		max_tag_bytes:     64
	}
	mut t2 := simulation.decode_trace(buf, .crc32c, limits) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		t2.destroy()
	}
	rep := t1.verify_replay(&t2, .exact_strict) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rep.matched && rep.first_divergence_index == -1

	// Trailing byte rejected
	mut trailing := []u8{len: sz + 1}
	defer {
		unsafe {
			trailing.free()
		}
	}
	for i in 0 .. sz {
		trailing[i] = buf[i]
	}
	if mut bad := simulation.decode_trace(trailing, .crc32c, limits) {
		bad.destroy()
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		errors.destroy_error(err)
	}

	// Cursor atomic error on mismatch
	mut cur := t1.replay_cursor() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut dst := []u8{len: 8}
	defer {
		unsafe {
			dst.free()
		}
	}
	n1 := cur.next_nondet_input_into(&t1, 1, 100, mut dst) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert n1 == 3 && dst[0] == 1 && dst[2] == 3
	pos_before := cur.position()
	if _ := cur.next_nondet_input_into(&t1, 99, 200, mut dst) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_replay_divergence
		errors.destroy_error(err)
	}
	assert cur.position() == pos_before
	n2 := cur.next_nondet_input_into(&t1, 2, 200, mut dst) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert n2 == 2 && dst[0] == 4 && dst[1] == 5
}

fn test_sim_net_rollback_and_fifo_delay() {
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        3
		max_in_flight:     2
		max_payload_bytes: 64
		base_latency_ns:   10
		max_jitter_ns:     5
		delivery_order:    .fifo_per_link
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		net.destroy()
	}
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(11), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(22), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := make_test_trace(11, 'net-test', 16, 64)
	defer {
		tr.destroy()
	}
	msg := [u8(`h`), `i`]
	defer {
		unsafe {
			msg.free()
		}
	}
	// Send 1 packet to fill 1 of 2 slots
	_ = net.send(0, 1, 100, msg, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	// Inject duplicate fault on next send: only 1 slot left -> must fail with err_limit_exceeded and rollback RNG!
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .network_send
		kind:            .duplicate
		schedule:        .always
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut rng_probe := *rng
	mut frng_probe := *frng
	expected_r := rng_probe.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}
	expected_fr := frng_probe.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := net.send(0, 1, 110, msg, mut rng, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}
	assert fi.total_activations() == 0
	assert (rng.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}) == expected_r
	assert (frng.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}) == expected_fr
}

fn test_sim_disk_coalescing_and_partial_write() {
	mut disk := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: 1
		crash_policy:       .drop_all_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		disk.destroy()
	}
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if frng == unsafe { nil } {
		assert false
		return
	}
	defer {
		unsafe {
			free(frng)
		}
	}
	unsafe {
		*frng = random.seeded(random.seed_from_u64(5), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := make_test_trace(5, 'disk-test', 16, 64)
	defer {
		tr.destroy()
	}
	s_a := []u8{len: 64, init: u8(0xaa)}
	s_b := []u8{len: 64, init: u8(0xbb)}
	defer {
		unsafe {
			s_a.free()
			s_b.free()
		}
	}
	// Coalesce repeated writes to sector 0 even though max_pending_writes == 1
	_ = disk.write_sector(0, s_a, 10, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.write_sector(0, s_b, 20, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert disk.dirty_count() == 1

	// Different sector exceeds max_pending_writes == 1
	if _ := disk.write_sector(1, s_a, 30, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}
	// partial_bytes >= sector_size rejected atomically
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .disk_write
		kind:            .partial_write
		schedule:        .always
		partial_bytes:   64
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := disk.write_sector(0, s_a, 40, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_fault
		errors.destroy_error(err)
	}
}

fn reentrant_step_fn(mut sim simulation.Sim, step u64, _ voidptr) !simulation.StepControl {
	_ = step
	mut ctx := bctx.background()
	// Re-entrant run must fail with err_reentrant_call
	if _ := sim.run(mut ctx, simulation.SimRunOptions{
		max_steps:           1
		max_virtual_time_ns: 100
		step_advance_ns:     10
		safety_policy:       .none
		liveness_policy:     .none
	}, reentrant_step_fn, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
		return error('expected reentrant error')
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		assert code == simulation.err_reentrant_call
	}
	// Deferred destroy from inside callback must not UAF outer run()
	sim.destroy()
	return .stop_reached
}

fn test_sim_reentrancy_and_deferred_destroy() {
	mut sim := unsafe { &simulation.Sim(vcalloc(int(sizeof(simulation.Sim)))) }
	if sim == unsafe { nil } {
		assert false
		return
	}
	defer {
		sim.destroy()
		unsafe {
			free(sim)
		}
	}
	unsafe {
		*sim = simulation.new_sim(make_base_sim_config(99, .disabled, .disabled)) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut ctx := bctx.background()
	rep := sim.run(mut ctx, simulation.SimRunOptions{
		max_steps:           4
		max_virtual_time_ns: 1000
		step_advance_ns:     10
		safety_policy:       .none
		liveness_policy:     .none
	}, reentrant_step_fn, unsafe { nil }, unsafe { nil }, unsafe { nil }) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rep.steps_executed == 1 && rep.stopped_early
	assert !sim.is_initialized()
	sim.destroy()
}

fn test_high_bit_u32_adapter_bounds_and_jitter_max() {
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        4
		max_in_flight:     4
		max_payload_bytes: 32
		base_latency_ns:   0
		max_jitter_ns:     max_u64
		delivery_order:    .timestamp_stable
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		net.destroy()
	}
	high_id := u32(0x80000000)
	if _ := net.partition(high_id, 0) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	if _ := net.heal(0, max_u32) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	assert !net.is_partitioned(high_id, 0)

	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(1), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(2), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := make_test_trace(1, 'hi-id', 8, 64)
	defer {
		tr.destroy()
	}
	msg := [u8(1), 2]
	defer {
		unsafe { msg.free() }
	}
	if _ := net.send(high_id, 1, 0, msg, mut rng, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	assert net.in_flight() == 0 && tr.len() == 0

	mut disk := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: 2
		crash_policy:       .drop_all_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		disk.destroy()
	}
	sec := []u8{len: 64, init: u8(0x55)}
	mut dst := []u8{len: 64}
	defer {
		unsafe {
			sec.free()
			dst.free()
		}
	}
	if _ := disk.write_sector(high_id, sec, 10, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	if _ := disk.read_sector_into(max_u32, 10, mut dst, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	assert disk.dirty_count() == 0 && tr.len() == 0
}

fn test_network_deliver_faults_fifo_corruption_and_conservation() {
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        4
		max_in_flight:     8
		max_payload_bytes: 32
		base_latency_ns:   10
		max_jitter_ns:     0
		delivery_order:    .fifo_per_link
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		net.destroy()
	}
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(11), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(12), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         8
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := make_test_trace(11, 'deliv', 64, 64)
	defer {
		tr.destroy()
	}

	p1 := [u8(0x10)]
	p2 := [u8(0x20)]
	p3 := [u8(0x30)]
	p4 := [u8(0x40)]
	p5 := [u8(0x50)]
	defer {
		unsafe {
			p1.free()
			p2.free()
			p3.free()
			p4.free()
			p5.free()
		}
	}
	// Queue two same-link (0->1) packets at t=100,105 (due 110,115) and one unrelated (2->3) at t=106 (due 116).
	_ = net.send(0, 1, 100, p1, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = net.send(0, 1, 105, p2, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = net.send(2, 3, 106, p3, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	// Delivery-time delay on hit 1 delays p1 to 160 and must bump same-link p2 to 160 while 2->3 delivers at 116!
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .network_deliver
		kind:            .delay
		schedule:        .nth_hit
		trigger_hit:     1
		delay_ns:        50
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut pkt0, st0 := net.try_deliver(120, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	pkt0.destroy()
	assert st0 == .delayed_by_fault

	// Unrelated link 2->3 is still due at 116 <= 120.
	mut pkt_other, st_other := net.try_deliver(120, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		pkt_other.destroy()
	}
	assert st_other == .delivered && pkt_other.src_node() == 2 && pkt_other.payload_view()[0] == 0x30

	// p2 must NOT overtake delayed p1 at t=120!
	mut pkt_none, st_none := net.try_deliver(120, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	pkt_none.destroy()
	assert st_none == .empty

	// At t=160, p1 delivers before p2 in strict FIFO order.
	mut pkt1, st1 := net.try_deliver(160, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		pkt1.destroy()
	}
	mut pkt2, st2 := net.try_deliver(160, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		pkt2.destroy()
	}
	assert st1 == .delivered && pkt1.payload_view()[0] == 0x10
	assert st2 == .delivered && pkt2.payload_view()[0] == 0x20

	// Test delivery .drop, .fail_error (conservation!), and combined send+deliver .corrupt_byte (must not cancel).
	fi.clear()
	fi.inject(simulation.FaultRule{
		rule_id:         2
		point:           .network_send
		kind:            .corrupt_byte
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         3
		point:           .network_deliver
		kind:            .corrupt_byte
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = net.send(0, 1, 200, p4, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut pkt4, st4 := net.try_deliver(220, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		pkt4.destroy()
	}
	assert st4 == .delivered && pkt4.is_corrupted() && pkt4.payload_view()[0] == (0x40 ^ 0x03)

	fi.clear()
	_ = net.send(0, 1, 230, p5, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = net.send(0, 1, 235, p5, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         4
		point:           .network_deliver
		kind:            .drop
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         5
		point:           .network_deliver
		kind:            .fail_error
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut pkt_drop, st_drop := net.try_deliver(260, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	pkt_drop.destroy()
	assert st_drop == .dropped_by_fault

	if mut pkt_err, _ := net.try_deliver(260, mut rng, mut frng, mut fi, mut tr) {
		pkt_err.destroy()
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_fault_injected
		errors.destroy_error(err)
	}
	st_final := net.stats()
	assert st_final.sent == st_final.delivered + st_final.dropped + u64(st_final.in_flight)
	assert st_final.in_flight == 0
}

fn test_wall_skew_full_trace_rollback_and_decoded_trace_append_and_cursor_clear() {
	mut cfg := make_base_sim_config(7, .disabled, .disabled)
	mut sim := simulation.new_sim(simulation.SimConfig{
		build_tag:               cfg.build_tag
		seed:                    cfg.seed
		rng_algorithm:           cfg.rng_algorithm
		clock:                   simulation.VirtualClockConfig{
			initial_wall:     cfg.clock.initial_wall
			initial_mono_ns:  0
			max_advance_ns:   1_000_000
			wall_skew_policy: .allow_wall_jumps
		}
		faults:                  cfg.faults
		trace_checksum:          .crc32c
		max_trace_entries:       1
		max_trace_payload_bytes: 32
		max_tag_bytes:           32
		net_mode:                .disabled
		disk_mode:               .disabled
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		sim.destroy()
	}
	empty_p := []u8{}
	_ = sim.record_nondet_input(1, 1, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	sim.inject_fault(simulation.FaultRule{
		rule_id:         1
		point:           .clock_wall_skew
		kind:            .wall_skew
		schedule:        .always
		skew_ns:         5_000_000_000
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	wall_before := sim.wall_now() or {
		errors.destroy_error(err)
		assert false
		return
	}
	// Trace is full: repeated evaluate_fault must fail closed without skewing wall time or activating!
	for _ in 0 .. 2 {
		if _ := sim.evaluate_fault(.clock_wall_skew, '') {
			assert false
		} else {
			assert errors.code_of(err) == simulation.err_limit_exceeded
			errors.destroy_error(err)
		}
		wall_after := sim.wall_now() or {
			errors.destroy_error(err)
			assert false
			return
		}
		assert wall_after.equals_instant(wall_before)
		assert sim.fault_activations() == 0
	}

	// Decoded trace append under -gc none (0 leaks) + cursor invalidation across clear() & refill.
	mut tr := make_test_trace(55, 'dec-append', 4, 32)
	defer {
		tr.destroy()
	}
	p_a := [u8(0x11)]
	p_b := [u8(0x22)]
	defer {
		unsafe {
			p_a.free()
			p_b.free()
		}
	}
	_ = tr.record(10, .nondet_input, 1, 7, p_a) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut cur := tr.replay_cursor() or {
		errors.destroy_error(err)
		assert false
		return
	}
	// clear() + refill to exact same len=1 must invalidate old cursor!
	tr.clear()
	_ = tr.record(10, .nondet_input, 1, 7, p_b) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut out_b := []u8{len: 4}
	defer {
		unsafe { out_b.free() }
	}
	if _ := cur.next_nondet_input_into(&tr, 1, 7, mut out_b) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_replay_divergence
		errors.destroy_error(err)
	}

	sz := tr.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut frame := []u8{len: sz}
	defer {
		unsafe { frame.free() }
	}
	_ = tr.encode_into(mut frame) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut dec := simulation.decode_trace(frame, .crc32c, simulation.TraceDecodeLimits{
		max_frame_bytes:   u64(sz) + 64
		max_entries:       4
		max_payload_bytes: 32
		max_tag_bytes:     32
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		dec.destroy()
	}
	_ = dec.record(20, .clock_advance, 0, 0, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert dec.len() == 2
}

fn stop_early_step_fn(mut sim simulation.Sim, step u64, _ voidptr) !simulation.StepControl {
	_ = sim
	if step == 1 {
		return .stop_reached
	}
	return .continue_sim
}

fn always_false_liveness(_ &simulation.Sim, _ voidptr) bool {
	return false
}

fn continue_step_fn(mut sim simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	_ = sim
	return .continue_sim
}

fn test_disk_read_faults_dirty_partial_overlay_header_div_and_run_ceiling() {
	mut disk := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       2
		max_pending_writes: 2
		crash_policy:       .drop_all_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { disk.destroy() }

	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if frng == unsafe { nil } {
		assert false
		return
	}
	defer { unsafe { free(frng) } }
	unsafe {
		*frng = random.seeded(random.seed_from_u64(31), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         8
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { fi.destroy() }
	mut tr := make_test_trace(31, 'disk-read', 32, 64)
	defer { tr.destroy() }

	s11 := []u8{len: 64, init: u8(0x11)}
	s22 := []u8{len: 64, init: u8(0x22)}
	s33 := []u8{len: 64, init: u8(0x33)}
	mut rbuf := []u8{len: 64, init: u8(0xee)}
	defer {
		unsafe {
			s11.free()
			s22.free()
			s33.free()
			rbuf.free()
		}
	}
	// Durable 0x11 -> dirty pending 0x22 -> .partial_write 16B of 0x33 must overlay onto pending 0x22!
	_ = disk.write_sector(0, s11, 10, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.fsync(20, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.write_sector(0, s22, 30, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .disk_write
		kind:            .partial_write
		schedule:        .nth_hit
		trigger_hit:     1
		partial_bytes:   16
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	w_part := disk.write_sector(0, s33, 40, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert w_part == 16 && disk.dirty_count() == 1

	// .disk_read .fail_error leaves rbuf sentinel untouched and increments io_faults.
	fi.clear()
	fi.inject(simulation.FaultRule{
		rule_id:         2
		point:           .disk_read
		kind:            .fail_error
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := disk.read_sector_into(0, 50, mut rbuf, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_disk_io_fault
		errors.destroy_error(err)
	}
	assert rbuf[0] == 0xee && disk.stats().io_faults == 1

	// Clean read sees 16B of 0x33 + 48B of pending 0x22 (NOT durable 0x11!).
	_ = disk.read_sector_into(0, 60, mut rbuf, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rbuf[0] == 0x33 && rbuf[15] == 0x33 && rbuf[16] == 0x22 && rbuf[63] == 0x22

	// .disk_read .corrupt_byte flips bit 0 of byte 0 without modifying disk storage.
	fi.clear()
	fi.inject(simulation.FaultRule{
		rule_id:         3
		point:           .disk_read
		kind:            .corrupt_byte
		schedule:        .nth_hit
		trigger_hit:     1
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.read_sector_into(0, 70, mut rbuf, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rbuf[0] == (0x33 ^ 0x01)

	// Trace header seed mismatch reports first_divergence_index == -2.
	mut t_a := make_test_trace(10, 'same', 4, 32)
	mut t_b := make_test_trace(20, 'same', 4, 32)
	defer {
		t_a.destroy()
		t_b.destroy()
	}
	hrep := t_a.verify_replay(&t_b, .exact_strict) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert !hrep.matched && hrep.first_divergence_index == -2

	// Sim.run: .stop_reached with unmet liveness returns err_liveness_timeout, and ceiling is never overshot!
	mut s := simulation.new_sim(make_base_sim_config(42, .disabled, .disabled)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { s.destroy() }
	mut ctx := bctx.background()
	if _ := s.run(mut ctx, simulation.SimRunOptions{
		max_steps:           10
		max_virtual_time_ns: 100
		step_advance_ns:     30
		safety_policy:       .none
		liveness_policy:     .require_before_end
	}, stop_early_step_fn, unsafe { nil }, always_false_liveness, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_liveness_timeout
		errors.destroy_error(err)
	}

	// From now=60 with max=100 and step=30, only one more step (to 90) fits; next step (120 > 100) must NOT run!
	crep := s.run(mut ctx, simulation.SimRunOptions{
		max_steps:           10
		max_virtual_time_ns: 100
		step_advance_ns:     30
		safety_policy:       .none
		liveness_policy:     .none
	}, continue_step_fn, unsafe { nil }, unsafe { nil }, unsafe { nil }) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert crep.steps_executed == 1 && crep.final_time_ns == 90
}

fn frame_raw_payload_for_test(inner []u8) ![]u8 {
	needed := codec.frame_header_bytes + inner.len + codec.frame_checksum_bytes
	limits := codec.Limits{
		max_frame_bytes:   u64(needed) + 64
		max_nesting_depth: 1
		max_elements:      1024
		max_string_bytes:  128
	}
	mut out := []u8{len: needed}
	_ = codec.encode_frame_into(mut out, inner, .crc32c, limits) or {
		unsafe { out.free() }
		return err
	}
	return out
}

fn write_u32_le_test(mut buf []u8, off int, v u32) {
	buf[off] = u8(v & 0xff)
	buf[off + 1] = u8((v >> 8) & 0xff)
	buf[off + 2] = u8((v >> 16) & 0xff)
	buf[off + 3] = u8((v >> 24) & 0xff)
}

fn write_u64_le_test(mut buf []u8, off int, v u64) {
	buf[off] = u8(v & 0xff)
	buf[off + 1] = u8((v >> 8) & 0xff)
	buf[off + 2] = u8((v >> 16) & 0xff)
	buf[off + 3] = u8((v >> 24) & 0xff)
	buf[off + 4] = u8((v >> 32) & 0xff)
	buf[off + 5] = u8((v >> 40) & 0xff)
	buf[off + 6] = u8((v >> 48) & 0xff)
	buf[off + 7] = u8((v >> 56) & 0xff)
}

fn test_trace_encoders_preserve_bytes_outside_the_frame() ! {
	mut tr := make_test_trace(77, 'frame-boundary', 4, 64)
	defer { tr.destroy() }
	payload := [u8(1), 2, 3]
	defer { unsafe { payload.free() } }
	tr.record(3, .event_dispatch, 4, 5, payload)!
	tr.record(7, .state_digest, 8, 9, payload)!
	opts := simulation.TraceV2Options{ checkpoint_interval: 1 }
	for v2 in [false, true]! {
		need := if v2 { tr.encoded_v2_size_bytes(opts)! } else { tr.encoded_size_bytes()! }
		mut buf := []u8{len: need + 3, init: u8(0xa5)}
		defer { unsafe { buf.free() } }
		mut short := unsafe { buf[..need - 1] }
		if v2 {
			if _ := tr.encode_v2_into(mut short, opts) {
				assert false
			} else {
				assert errors.code_of(err) == simulation.err_buffer_too_small
				errors.destroy_error(err)
			}
		} else {
			if _ := tr.encode_into(mut short) {
				assert false
			} else {
				assert errors.code_of(err) == simulation.err_buffer_too_small
				errors.destroy_error(err)
			}
		}
		for b in buf {
			assert b == 0xa5
		}
		written := if v2 { tr.encode_v2_into(mut buf, opts)! } else { tr.encode_into(mut buf)! }
		assert written == need
		assert buf[need] == 0xa5 && buf[need + 1] == 0xa5 && buf[need + 2] == 0xa5
	}
}

fn test_trace_v2_options_empty_extremes_and_roundtrip() {
	// Zero/invalid TraceV2Options fail closed.
	mut tr := make_test_trace(77, 'v2-extremes', 32, 64)
	defer { tr.destroy() }
	if _ := tr.encoded_v2_size_bytes(simulation.TraceV2Options{}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := tr.encoded_v2_size_bytes(simulation.TraceV2Options{
		checkpoint_interval: simulation.trace_max_checkpoint_interval + 1
	}) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	// Zero-value TraceV2Index and TraceV2Cursor fail closed with err_uninitialized.
	zidx := simulation.TraceV2Index{}
	assert !zidx.is_initialized() && zidx.build_tag_bytes().len == 0
	if _ := zidx.entry_at(0) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_uninitialized
		errors.destroy_error(err)
	}
	if _ := zidx.seek_time_ns(0) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_uninitialized
		errors.destroy_error(err)
	}
	mut zcur := simulation.TraceV2Cursor{}
	if _ := zcur.next() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_uninitialized
		errors.destroy_error(err)
	}

	// Empty trace v2 round-trip and index behavior.
	opts4 := simulation.TraceV2Options{
		checkpoint_interval: 4
	}
	e_sz := tr.encoded_v2_size_bytes(opts4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut e_buf := []u8{len: e_sz}
	defer { unsafe { e_buf.free() } }
	_ = tr.encode_v2_into(mut e_buf, opts4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       32
		max_payload_bytes: 64
		max_tag_bytes:     64
	}
	mut dec_empty := simulation.decode_trace(e_buf, .crc32c, lim) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { dec_empty.destroy() }
	assert dec_empty.len() == 0
	d_orig := tr.digest() or {
		errors.destroy_error(err)
		assert false
		return
	}
	d_emp := dec_empty.digest() or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert simulation.digest_equals(d_orig, d_emp)
	eidx := simulation.open_trace_v2_index(e_buf, .crc32c, lim) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert eidx.is_initialized() && eidx.entry_count() == 0 && eidx.checkpoint_count() == 0
		&& eidx.checkpoint_interval() == 4
	eres := eidx.seek_time_ns(0) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert !eres.found && eres.index == -1
	if _ := eidx.entry_at(0) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}
	mut ecur := eidx.cursor_at_time_ns(0) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert ecur.remaining() == 0 && ecur.position() == 0

	// Extremes: non-monotonic u32 actor/code (0 <-> max_u32), 0..max_u64 timestamps, duplicates, payloads.
	empty_p := []u8{}
	p1 := [u8(0xaa), 0xbb, 0xcc]
	p2 := [u8(0x01)]
	defer {
		unsafe {
			p1.free()
			p2.free()
		}
	}
	_ = tr.record(0, .clock_advance, 0, max_u32, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(0, .event_dispatch, max_u32, 0, p1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(500, .fault_triggered, 0, max_u32, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(500, .net_send, 12345, 54321, p2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(max_u64 - 1, .disk_fsync, max_u32, max_u32, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(max_u64, .state_digest, 0, 1, p1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(max_u64, .nondet_input, 7, 7, empty_p) or {
		errors.destroy_error(err)
		assert false
		return
	}

	// Short buffer rejection is error-atomic.
	v2_sz := tr.encoded_v2_size_bytes(opts4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut short := []u8{len: v2_sz - 1, init: u8(0x5a)}
	defer { unsafe { short.free() } }
	if _ := tr.encode_v2_into(mut short, opts4) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_buffer_too_small
		for b in short {
			assert b == 0x5a
		}
		errors.destroy_error(err)
	}

	// Test cp_interval = 1, 3, 4, 16 (including > entry_count).
	intervals := [1, 3, 4, 16]
	defer { unsafe { intervals.free() } }
	for iv in intervals {
		iv_opts := simulation.TraceV2Options{
			checkpoint_interval: iv
		}
		sz := tr.encoded_v2_size_bytes(iv_opts) or {
			errors.destroy_error(err)
			assert false
			return
		}
		mut buf := []u8{len: sz}
		written := tr.encode_v2_into(mut buf, iv_opts) or {
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		assert written == sz
		mut dec := simulation.decode_trace(buf, .crc32c, lim) or {
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		d1 := tr.digest() or {
			dec.destroy()
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		d2 := dec.digest() or {
			dec.destroy()
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		ed1 := tr.entries_digest() or {
			dec.destroy()
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		ed2 := dec.entries_digest() or {
			dec.destroy()
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		assert simulation.digest_equals(d1, d2) && simulation.digest_equals(ed1, ed2)
		rep := tr.verify_replay(&dec, .exact_strict) or {
			dec.destroy()
			unsafe { buf.free() }
			errors.destroy_error(err)
			assert false
			return
		}
		assert rep.matched
		dec.destroy()
		unsafe { buf.free() }
	}

	// Passing v1 bytes to open_trace_v2_index fails closed with err_invalid_trace.
	v1_sz := tr.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v1_buf := []u8{len: v1_sz}
	defer { unsafe { v1_buf.free() } }
	_ = tr.encode_into(mut v1_buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := simulation.open_trace_v2_index(v1_buf, .crc32c, lim) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		errors.destroy_error(err)
	}
}

fn test_trace_v2_seek_duplicate_timestamps_and_cursor() {
	mut tr := make_test_trace(101, 'seek-dup', 64, 32)
	defer { tr.destroy() }
	p_a := [u8(0xde), 0xad]
	empty_p := []u8{}
	defer { unsafe { p_a.free() } }
	// Entries 0..9: time_ns = 100 * i (0..900)
	// Entries 10..25: ALL have duplicate time_ns = 5000 (spanning checkpoints at 8, 16, 24!)
	// Entries 26..31: time_ns = 6000 + 100 * (i - 26)
	for i in 0 .. 32 {
		t_ns := if i < 10 {
			u64(i * 100)
		} else if i <= 25 {
			u64(5000)
		} else {
			u64(6000 + (i - 26) * 100)
		}
		payload := if (i % 3) == 0 { p_a } else { empty_p }
		_ = tr.record(t_ns, .event_dispatch, u32(i % 5), u32(100 - i), payload) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	opts := simulation.TraceV2Options{
		checkpoint_interval: 8
	}
	sz := tr.encoded_v2_size_bytes(opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut buf := []u8{len: sz}
	defer { unsafe { buf.free() } }
	_ = tr.encode_v2_into(mut buf, opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   u64(sz) + 64
		max_entries:       64
		max_payload_bytes: 32
		max_tag_bytes:     64
	}
	idx := simulation.open_trace_v2_index(buf, .crc32c, lim) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert idx.entry_count() == 32 && idx.checkpoint_count() == 4
	assert idx.build_tag_bytes().len == 8 && idx.seed() == 101 && idx.rng_algorithm() == .pcg32_v1
	cp2_t := idx.checkpoint_time_ns(2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert cp2_t == 5000
	if _ := idx.checkpoint_time_ns(4) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_out_of_bounds
		errors.destroy_error(err)
	}

	// Duplicate run spanning checkpoints 1, 2, 3: MUST return first occurrence index 10!
	r_dup := idx.seek_time_ns(5000) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert r_dup.found && r_dup.index == 10 && r_dup.entry.time_ns == 5000
		&& r_dup.entry.seq == 11 && r_dup.entry.code == 90

	// Seeking just past 5000 MUST jump to index 26 (time_ns = 6000)!
	r_after := idx.seek_time_ns(5001) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert r_after.found && r_after.index == 26 && r_after.entry.time_ns == 6000

	// Seeking to 0 returns index 0; past end returns found=false.
	r0 := idx.seek_time_ns(0) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert r0.found && r0.index == 0 && r0.entry.payload.len == 2
	r_end := idx.seek_time_ns(999999) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert !r_end.found && r_end.index == -1

	// Cursor starting at time 5000 streams indices 10..31 seamlessly across checkpoint boundaries!
	mut cur := idx.cursor_at_time_ns(5000) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert cur.position() == 10 && cur.remaining() == 22
	for expected_idx in 10 .. 32 {
		step := cur.next() or {
			errors.destroy_error(err)
			assert false
			return
		}
		orig := tr.at(expected_idx) or {
			errors.destroy_error(err)
			assert false
			return
		}
		assert step.found && step.index == expected_idx && step.entry.seq == orig.seq
			&& step.entry.time_ns == orig.time_ns && step.entry.kind == orig.kind
			&& step.entry.actor_id == orig.actor_id && step.entry.code == orig.code
			&& step.entry.payload.len == orig.payload.len
		for bi in 0 .. orig.payload.len {
			assert step.entry.payload[bi] == orig.payload[bi]
		}
	}
	eof_step := cur.next() or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert !eof_step.found && cur.remaining() == 0
	idx.verify_all() or {
		errors.destroy_error(err)
		assert false
		return
	}
}

fn expect_v2_open_and_decode_err(frame []u8, lim simulation.TraceDecodeLimits, expected_code int) {
	if mut dec := simulation.decode_trace(frame, .crc32c, lim) {
		dec.destroy()
		assert false
	} else {
		assert errors.code_of(err) == expected_code
		errors.destroy_error(err)
	}
	if _ := simulation.open_trace_v2_index(frame, .crc32c, lim) {
		assert false
	} else {
		assert errors.code_of(err) == expected_code
		errors.destroy_error(err)
	}
}

fn expect_v2_chunk_err(frame []u8, lim simulation.TraceDecodeLimits, expected_code int) {
	if mut dec := simulation.decode_trace(frame, .crc32c, lim) {
		dec.destroy()
		assert false
	} else {
		assert errors.code_of(err) == expected_code
		errors.destroy_error(err)
	}
	idx := simulation.open_trace_v2_index(frame, .crc32c, lim) or {
		assert errors.code_of(err) == expected_code
		errors.destroy_error(err)
		return
	}
	if _ := idx.verify_all() {
		assert false
	} else {
		assert errors.code_of(err) == expected_code
		errors.destroy_error(err)
	}
}

fn test_trace_v2_corruption_and_forged_checkpoints_fail_closed() {
	mut tr := make_test_trace(55, 'corrupt', 16, 16)
	defer { tr.destroy() }
	p4 := [u8(1), 2, 3, 4]
	defer { unsafe { p4.free() } }
	_ = tr.record(100, .clock_advance, 1, 10, p4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(200, .event_dispatch, 2, 20, p4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(300, .fault_triggered, 3, 30, p4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = tr.record(400, .state_digest, 4, 40, p4) or {
		errors.destroy_error(err)
		assert false
		return
	}

	opts := simulation.TraceV2Options{
		checkpoint_interval: 2
	}
	sz := tr.encoded_v2_size_bytes(opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut valid_frame := []u8{len: sz}
	defer { unsafe { valid_frame.free() } }
	_ = tr.encode_v2_into(mut valid_frame, opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       16
		max_payload_bytes: 16
		max_tag_bytes:     32
	}

	// Non-crc32c policy fails closed with err_invalid_config.
	if _ := simulation.open_trace_v2_index(valid_frame, .none_checksum, lim) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}

	// 1. Single-bit outer CRC32C tamper fails closed on both decode_trace and open_trace_v2_index.
	mut bitflip := valid_frame.clone()
	defer { unsafe { bitflip.free() } }
	bitflip[bitflip.len / 2] ^= 0x01
	expect_v2_open_and_decode_err(bitflip, lim, simulation.err_invalid_trace)

	// 2. Trailing byte after valid frame fails closed.
	mut trailing := []u8{len: valid_frame.len + 1}
	defer { unsafe { trailing.free() } }
	copy(mut trailing, valid_frame)
	trailing[valid_frame.len] = 0x00
	expect_v2_open_and_decode_err(trailing, lim, simulation.err_invalid_trace)

	// Extract valid inner payload (between 12-byte frame header and 4-byte CRC32C trailer)
	// so we can forge recomputed valid CRC32C frames targeting each inner invariant!
	inner_len := valid_frame.len - codec.frame_header_bytes - codec.frame_checksum_bytes
	base_inner := unsafe { valid_frame[codec.frame_header_bytes..codec.frame_header_bytes + inner_len] }
	// Offsets for tag='corrupt' (len 7): meta_off = 19 + 7 = 26; dir_off = 42; cp0@42, cp1@58; stream_off = 74.
	meta_off := 26
	dir_off := 42
	stream_off := 74

	// 3. Unsupported version 3.
	mut bad_ver := base_inner.clone()
	bad_ver[4] = 3
	bad_ver[5] = 0
	f_ver := frame_raw_payload_for_test(bad_ver) or { panic('frame') }
	expect_v2_open_and_decode_err(f_ver, lim, simulation.err_invalid_trace)
	unsafe {
		bad_ver.free()
		f_ver.free()
	}

	// 4. Forged checkpoint_interval = 0.
	mut bad_iv := base_inner.clone()
	write_u32_le_test(mut bad_iv, meta_off + 4, 0)
	f_iv := frame_raw_payload_for_test(bad_iv) or { panic('frame') }
	expect_v2_open_and_decode_err(f_iv, lim, simulation.err_invalid_trace)
	unsafe {
		bad_iv.free()
		f_iv.free()
	}

	// 5. Forged checkpoint_count mismatch (claim 1 instead of 2).
	mut bad_cpc := base_inner.clone()
	write_u32_le_test(mut bad_cpc, meta_off + 8, 1)
	f_cpc := frame_raw_payload_for_test(bad_cpc) or { panic('frame') }
	expect_v2_open_and_decode_err(f_cpc, lim, simulation.err_invalid_trace)
	unsafe {
		bad_cpc.free()
		f_cpc.free()
	}

	// 6. Forged cp[0].byte_offset != 0.
	mut bad_cp0 := base_inner.clone()
	write_u64_le_test(mut bad_cp0, dir_off, 1)
	f_cp0 := frame_raw_payload_for_test(bad_cp0) or { panic('frame') }
	expect_v2_open_and_decode_err(f_cp0, lim, simulation.err_invalid_trace)
	unsafe {
		bad_cp0.free()
		f_cp0.free()
	}

	// 7. Forged cp[1].byte_offset out of bounds.
	mut bad_oob := base_inner.clone()
	write_u64_le_test(mut bad_oob, dir_off + 16, 9999)
	f_oob := frame_raw_payload_for_test(bad_oob) or { panic('frame') }
	expect_v2_open_and_decode_err(f_oob, lim, simulation.err_invalid_trace)
	unsafe {
		bad_oob.free()
		f_oob.free()
	}

	// 8. Forged non-monotonic cp[1].time_ns < cp[0].time_ns (50 < 100).
	mut bad_ts := base_inner.clone()
	write_u64_le_test(mut bad_ts, dir_off + 16 + 8, 50)
	f_ts := frame_raw_payload_for_test(bad_ts) or { panic('frame') }
	expect_v2_open_and_decode_err(f_ts, lim, simulation.err_invalid_trace)
	unsafe {
		bad_ts.free()
		f_ts.free()
	}

	// 9. Forged cp[1].time_ns = 150 (monotonic wrt cp[0]=100, but entry 1 in chunk 0 has time_ns=200 > 150!).
	mut bad_cross := base_inner.clone()
	write_u64_le_test(mut bad_cross, dir_off + 16 + 8, 150)
	f_cross := frame_raw_payload_for_test(bad_cross) or { panic('frame') }
	expect_v2_chunk_err(f_cross, lim, simulation.err_invalid_trace)
	// Also caught by TraceV2Index.entry_at(1), seek_time_ns(120), and TraceV2Cursor.next() atomically!
	bad_cross_idx := simulation.open_trace_v2_index(f_cross, .crc32c, lim) or {
		unsafe {
			bad_cross.free()
			f_cross.free()
		}
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := bad_cross_idx.entry_at(1) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		errors.destroy_error(err)
	}
	if _ := bad_cross_idx.seek_time_ns(120) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		errors.destroy_error(err)
	}
	mut bad_cur := bad_cross_idx.cursor_at_index(0) or {
		unsafe {
			bad_cross.free()
			f_cross.free()
		}
		errors.destroy_error(err)
		assert false
		return
	}
	_ = bad_cur.next() or {
		unsafe {
			bad_cross.free()
			f_cross.free()
		}
		errors.destroy_error(err)
		assert false
		return
	}
	assert bad_cur.position() == 1
	if _ := bad_cur.next() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		assert bad_cur.position() == 1 // Error-atomic: position unchanged on failure!
		errors.destroy_error(err)
	}
	unsafe {
		bad_cross.free()
		f_cross.free()
	}

	// 10. Forged checkpoint anchor entry carrying flag_time_delta bit (0x10).
	mut bad_anc := base_inner.clone()
	bad_anc[stream_off] |= 0x10
	f_anc := frame_raw_payload_for_test(bad_anc) or { panic('frame') }
	expect_v2_open_and_decode_err(f_anc, lim, simulation.err_invalid_trace)
	unsafe {
		bad_anc.free()
		f_anc.free()
	}

	// 11. Forged trailing garbage byte inside last chunk (increment stream_len + append 0x01).
	mut bad_trail := []u8{len: base_inner.len + 1}
	copy(mut bad_trail, base_inner)
	orig_slen := u32(base_inner[meta_off + 12]) | (u32(base_inner[meta_off + 13]) << 8) | (u32(base_inner[meta_off + 14]) << 16) | (u32(base_inner[meta_off + 15]) << 24)
	write_u32_le_test(mut bad_trail, meta_off + 12, orig_slen + 1)
	bad_trail[base_inner.len] = 0x01
	f_trail := frame_raw_payload_for_test(bad_trail) or { panic('frame') }
	expect_v2_chunk_err(f_trail, lim, simulation.err_invalid_trace)
	unsafe {
		bad_trail.free()
		f_trail.free()
	}

	// 12. Forged non-canonical overlong varint & u64 timestamp overflow & negative actor underflow.
	// Build minimal 2-entry v2 inner payload (tag='a', cp_interval=2, cp_count=1).
	// Test A: non-canonical overlong uvarint [0x80, 0x00] for time_delta on entry 1.
	mut overlong := []u8{len: 35 + 1 + 16 + 4}
	overlong[0] = `S`
	overlong[1] = `I`
	overlong[2] = `M`
	overlong[3] = `T`
	overlong[4] = 2
	overlong[14] = u8(random.Algorithm.pcg32_v1)
	write_u32_le_test(mut overlong, 15, 1)
	overlong[19] = `a`
	write_u32_le_test(mut overlong, 20, 2) // entry_count
	write_u32_le_test(mut overlong, 24, 2) // cp_interval
	write_u32_le_test(mut overlong, 28, 1) // cp_count
	write_u32_le_test(mut overlong, 32, 4) // stream_len
	write_u64_le_test(mut overlong, 36, 0) // cp0 offset
	write_u64_le_test(mut overlong, 44, 10) // cp0 time_ns
	overlong[52] = 0x01 // entry 0: kind=1, no deltas
	overlong[53] = 0x11 // entry 1: kind=1 | flag_time_delta
	overlong[54] = 0x80 // non-canonical overlong varint
	overlong[55] = 0x00
	f_ov := frame_raw_payload_for_test(overlong) or { panic('frame') }
	expect_v2_chunk_err(f_ov, lim, simulation.err_invalid_trace)
	unsafe { f_ov.free() }

	// Test B: u64 timestamp overflow (cp0 time_ns = max_u64, entry 1 delta = 1).
	write_u64_le_test(mut overlong, 44, max_u64)
	write_u32_le_test(mut overlong, 32, 3)
	mut u64_ov := overlong[..55].clone()
	u64_ov[54] = 0x01
	f_u64 := frame_raw_payload_for_test(u64_ov) or { panic('frame') }
	expect_v2_chunk_err(f_u64, lim, simulation.err_invalid_trace)
	unsafe {
		u64_ov.free()
		f_u64.free()
	}

	// Test C: actor_id signed delta underflow below 0 (cur_actor = 0, svarint -1 = zigzag 0x01).
	write_u64_le_test(mut overlong, 44, 10)
	mut neg_act := overlong[..55].clone()
	neg_act[53] = 0x21 // kind=1 | flag_actor_delta
	neg_act[54] = 0x01 // zigzag(-1)
	f_neg := frame_raw_payload_for_test(neg_act) or { panic('frame') }
	expect_v2_chunk_err(f_neg, lim, simulation.err_invalid_trace)
	unsafe {
		neg_act.free()
		f_neg.free()
		overlong.free()
	}

	// 13. Payload limit exceeded fails with err_limit_exceeded on decode_trace & verify_all.
	tight_lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       16
		max_payload_bytes: 2
		max_tag_bytes:     32
	}
	expect_v2_chunk_err(valid_frame, tight_lim, simulation.err_limit_exceeded)
}

fn count_step_fn(mut _ simulation.Sim, _ u64, user_data voidptr) !simulation.StepControl {
	unsafe {
		mut hits := &int(user_data)
		*hits = *hits + 1
	}
	return .continue_sim
}

fn destroy_continue_step_fn(mut sim simulation.Sim, _ u64, user_data voidptr) !simulation.StepControl {
	unsafe {
		mut hits := &int(user_data)
		*hits = *hits + 1
	}
	sim.destroy()
	return .continue_sim
}

fn test_hardening_sim_run_deadline_precheck_and_deferred_destroy_continue() {
	// B4a: Sim.run must check same-clock deadline against next_t = now + step_advance_ns
	// BEFORE advancing VirtualClock or running step_fn past the deadline.
	mut sim := simulation.new_sim(make_base_sim_config(42, .disabled, .disabled)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		sim.destroy()
	}
	msrc := sim.clock_monotonic_source() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut root_ctx := bctx.background_with_clock(msrc) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		root_ctx.destroy()
	}
	mut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut root_ctx, 150, 4, 4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		dl_cancel.close()
		dl_ctx.destroy()
	}
	mut hits := 0
	if _ := sim.run(mut dl_ctx, simulation.SimRunOptions{
		max_steps:           2
		max_virtual_time_ns: 1000
		step_advance_ns:     100
		safety_policy:       .none
		liveness_policy:     .none
	}, count_step_fn, unsafe { nil }, unsafe { nil }, voidptr(&hits)) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_deadline_exceeded
		assert errors.category_of(err) == .timeout
		errors.destroy_error(err)
	}
	// Step 0 ran at t=100 (< 150); step 1 would advance to t=200 >= 150 and must be rejected atomically!
	assert hits == 1 && sim.now_ns() == 100

	// B4b: Calling sim.destroy() inside step_fn and returning .continue_sim must halt immediately.
	mut dsim := unsafe { &simulation.Sim(vcalloc(int(sizeof(simulation.Sim)))) }
	if dsim == unsafe { nil } {
		assert false
		return
	}
	defer {
		dsim.destroy()
		unsafe {
			free(dsim)
		}
	}
	unsafe {
		*dsim = simulation.new_sim(make_base_sim_config(43, .disabled, .disabled)) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut bg := bctx.background()
	mut dhits := 0
	rep := dsim.run(mut bg, simulation.SimRunOptions{
		max_steps:           5
		max_virtual_time_ns: 1000
		step_advance_ns:     10
		safety_policy:       .none
		liveness_policy:     .none
	}, destroy_continue_step_fn, unsafe { nil }, unsafe { nil }, voidptr(&dhits)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert dhits == 1 && rep.steps_executed == 1 && rep.stopped_early && !dsim.is_initialized()
}

fn test_hardening_config_array_cap_bounds_and_net_overflow_code() {
	// B6: Unrepresentable array capacities must fail closed at validate() with err_invalid_config.
	if _ := (simulation.FaultInjectorConfig{
		max_rules:         max_int
		max_custom_points: 0
		max_tag_bytes:     16
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: max_int
		max_tag_bytes:     16
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (simulation.TraceConfig{
		build_tag:         'cap'
		seed:              1
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       max_int
		max_payload_bytes: 16
		max_tag_bytes:     16
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (simulation.TraceDecodeLimits{
		max_frame_bytes:   1024
		max_entries:       max_int
		max_payload_bytes: 16
		max_tag_bytes:     16
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (simulation.NetConfig{
		node_count:        2
		max_in_flight:     max_int
		max_payload_bytes: 16
		base_latency_ns:   0
		max_jitter_ns:     0
		delivery_order:    .fifo_per_link
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: max_int
		crash_policy:       .drop_all_unflushed
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}

	// B7: SimNet.send and SimNet.try_deliver timestamp overflows must return simulation.err_overflow (240005).
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        2
		max_in_flight:     4
		max_payload_bytes: 16
		base_latency_ns:   10
		max_jitter_ns:     0
		delivery_order:    .timestamp_stable
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		net.destroy()
	}
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(7), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(8), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := make_test_trace(7, 'net-ov', 8, 64)
	defer {
		tr.destroy()
	}
	msg := [u8(1)]
	defer {
		unsafe { msg.free() }
	}
	if _ := net.send(0, 1, max_u64 - 5, msg, mut rng, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_overflow
		errors.destroy_error(err)
	}
	assert net.in_flight() == 0 && tr.len() == 0

	// Enqueue packet at max_u64 - 15 (deliver_ns = max_u64 - 5), then trigger .delay fault with delay_ns = 10 -> overflow!
	_ = net.send(0, 1, max_u64 - 15, msg, mut rng, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .network_deliver
		kind:            .delay
		schedule:        .always
		delay_ns:        10
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	if mut pkt, _ := net.try_deliver(max_u64 - 5, mut rng, mut frng, mut fi, mut tr) {
		pkt.destroy()
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_overflow
		errors.destroy_error(err)
	}
	assert fi.total_activations() == 0 && net.in_flight() == 1
}

fn manual_adv_beyond_dl_step(mut sim simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	_ = sim.advance_clock_ns(80)!
	return .stop_reached
}

fn manual_adv_beyond_max_step(mut sim simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	_ = sim.advance_clock_ns(120)!
	return .stop_reached
}

fn manual_adv_to_beyond_max_step(mut sim simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	_ = sim.advance_clock_to_ns(101)!
	return .stop_reached
}

fn manual_adv_exact_max_step(mut sim simulation.Sim, _ u64, _ voidptr) !simulation.StepControl {
	_ = sim.advance_clock_ns(100)!
	return .continue_sim
}

fn noop_safety_check(_ &simulation.Sim, _ voidptr) ! {}

fn always_live_check(_ &simulation.Sim, _ voidptr) bool {
	return true
}

fn test_hardening_r2_sim_run_bounds_exact_deadline_and_manual_clock() {
	// Rev M2 / Adv: exact deadline equality next_t == deadline must fail closed with err_deadline_exceeded.
	mut sim_eq := simulation.new_sim(make_base_sim_config(50, .disabled, .disabled)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { sim_eq.destroy() }
	msrc_eq := sim_eq.clock_monotonic_source() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut rctx_eq := bctx.background_with_clock(msrc_eq) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { rctx_eq.destroy() }
	mut dl_eq, mut dlc_eq := bctx.with_deadline_bounded(mut rctx_eq, 100, 4, 4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		dlc_eq.close()
		dl_eq.destroy()
	}
	mut eq_hits := 0
	if _ := sim_eq.run(mut dl_eq, simulation.SimRunOptions{
		max_steps:           2
		max_virtual_time_ns: 1000
		step_advance_ns:     100
		safety_policy:       .none
		liveness_policy:     .none
	}, count_step_fn, unsafe { nil }, unsafe { nil }, voidptr(&eq_hits)) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_deadline_exceeded
		errors.destroy_error(err)
	}
	assert eq_hits == 0 && sim_eq.now_ns() == 0 && sim_eq.trace_len() == 0

	// Adv H2: callback-driven advance_clock* with step_advance_ns == 0 must enforce same-domain
	// deadline AND max_virtual_time_ns atomically without mutating clock or trace.
	mut sim_m := simulation.new_sim(make_base_sim_config(51, .disabled, .disabled)) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { sim_m.destroy() }
	msrc_m := sim_m.clock_monotonic_source() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut rctx_m := bctx.background_with_clock(msrc_m) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { rctx_m.destroy() }
	mut dl_m, mut dlc_m := bctx.with_deadline_bounded(mut rctx_m, 80, 4, 4) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		dlc_m.close()
		dl_m.destroy()
	}
	if _ := sim_m.run(mut dl_m, simulation.SimRunOptions{
		max_steps:           2
		max_virtual_time_ns: 100
		step_advance_ns:     0
		safety_policy:       .none
		liveness_policy:     .none
	}, manual_adv_beyond_dl_step, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_deadline_exceeded
		errors.destroy_error(err)
	}
	assert sim_m.now_ns() == 0 && sim_m.trace_len() == 0

	mut bg := bctx.background()
	if _ := sim_m.run(mut bg, simulation.SimRunOptions{
		max_steps:           2
		max_virtual_time_ns: 100
		step_advance_ns:     0
		safety_policy:       .none
		liveness_policy:     .none
	}, manual_adv_beyond_max_step, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}
	assert sim_m.now_ns() == 0 && sim_m.trace_len() == 0

	if _ := sim_m.run(mut bg, simulation.SimRunOptions{
		max_steps:           2
		max_virtual_time_ns: 100
		step_advance_ns:     0
		safety_policy:       .none
		liveness_policy:     .none
	}, manual_adv_to_beyond_max_step, unsafe { nil }, unsafe { nil }, unsafe { nil }) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_limit_exceeded
		errors.destroy_error(err)
	}
	assert sim_m.now_ns() == 0 && sim_m.trace_len() == 0

	// Advancing manually to exact max_virtual_time_ns succeeds and halts cleanly on next check.
	rep_ok := sim_m.run(mut bg, simulation.SimRunOptions{
		max_steps:           4
		max_virtual_time_ns: 100
		step_advance_ns:     0
		safety_policy:       .check_every_step
		liveness_policy:     .require_before_end
	}, manual_adv_exact_max_step, noop_safety_check, always_live_check, unsafe { nil }) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert rep_ok.steps_executed == 1 && rep_ok.final_time_ns == 100 && rep_ok.liveness_satisfied

	// After Sim.run exits, active run bounds are cleared so normal advance_clock_ns works again.
	_ = sim_m.advance_clock_ns(50) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert sim_m.now_ns() == 150
}

fn test_hardening_r2_trace_id_reuse_utf8_and_net_rng_rollback() {
	// Adv H3: Destroyed trace followed by identical recreate (even under heap pointer reuse)
	// must NOT satisfy a stale TraceReplayCursor on next() or next_nondet_input_into().
	cfg := simulation.TraceConfig{
		build_tag:         'reuse-id'
		seed:              77
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       8
		max_payload_bytes: 16
		max_tag_bytes:     32
	}
	p1 := [u8(0x11), 0x22]
	p2 := [u8(0xaa), 0xbb]
	defer {
		unsafe {
			p1.free()
			p2.free()
		}
	}
	mut t1 := simulation.new_trace(cfg) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = t1.record(10, .nondet_input, 1, 1, p1) or {
		t1.destroy()
		errors.destroy_error(err)
		assert false
		return
	}
	mut cur_next := t1.replay_cursor() or {
		t1.destroy()
		errors.destroy_error(err)
		assert false
		return
	}
	mut cur_nondet := t1.replay_cursor() or {
		t1.destroy()
		errors.destroy_error(err)
		assert false
		return
	}
	t1.destroy()

	mut t2 := simulation.new_trace(cfg) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { t2.destroy() }
	_ = t2.record(10, .nondet_input, 1, 1, p2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _, _ := cur_next.next(&t2) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_replay_divergence
		errors.destroy_error(err)
	}
	mut dst_nd := [u8(0), 0]
	defer { unsafe { dst_nd.free() } }
	if _ := cur_nondet.next_nondet_input_into(&t2, 1, 1, mut dst_nd) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_replay_divergence
		errors.destroy_error(err)
	}

	// Adv M6: Invalid UTF-8 build_tag must fail closed in TraceConfig.validate(), v1 decode_trace,
	// and v2 open_trace_v2_index / decode_trace (even with valid CRC32C).
	bad_utf8 := '\xff\xfe'
	if _ := (simulation.TraceConfig{
		build_tag:         bad_utf8
		seed:              1
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       4
		max_payload_bytes: 16
		max_tag_bytes:     16
	}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_config
		errors.destroy_error(err)
	}
	// Craft CRC32C-valid v1 frame with invalid UTF-8 build_tag.
	mut v1_tr := make_test_trace(1, 'ab', 4, 16)
	defer { v1_tr.destroy() }
	v1_sz := v1_tr.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v1_buf := []u8{len: v1_sz}
	defer { unsafe { v1_buf.free() } }
	_ = v1_tr.encode_into(mut v1_buf) or {
		errors.destroy_error(err)
		assert false
		return
	}
	// Extract inner payload, corrupt 2-byte build_tag at offset 19..21 to invalid UTF-8, reframe with valid CRC32C.
	mut v1_inner := v1_buf[codec.frame_header_bytes..v1_sz - codec.frame_checksum_bytes].clone()
	defer { unsafe { v1_inner.free() } }
	v1_inner[19] = 0xff
	v1_inner[20] = 0xfe
	v1_bad_frame := frame_raw_payload_for_test(v1_inner) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { unsafe { v1_bad_frame.free() } }
	dec_lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   1024
		max_entries:       8
		max_payload_bytes: 32
		max_tag_bytes:     32
	}
	if mut bad_v1 := simulation.decode_trace(v1_bad_frame, .crc32c, dec_lim) {
		bad_v1.destroy()
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_invalid_trace
		errors.destroy_error(err)
	}
	// Same for v2 frame with invalid UTF-8 build_tag.
	v2_opts := simulation.TraceV2Options{
		checkpoint_interval: 2
	}
	v2_sz := v1_tr.encoded_v2_size_bytes(v2_opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v2_buf := []u8{len: v2_sz}
	defer { unsafe { v2_buf.free() } }
	_ = v1_tr.encode_v2_into(mut v2_buf, v2_opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v2_inner := v2_buf[codec.frame_header_bytes..v2_sz - codec.frame_checksum_bytes].clone()
	defer { unsafe { v2_inner.free() } }
	v2_inner[19] = 0xff
	v2_inner[20] = 0xfe
	v2_bad_frame := frame_raw_payload_for_test(v2_inner) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { unsafe { v2_bad_frame.free() } }
	expect_v2_open_and_decode_err(v2_bad_frame, dec_lim, simulation.err_invalid_trace)

	// Adv proof: SimNet overflow rollback with nonzero jitter + probabilistic fault (p=1.0),
	// exercising lat_jit + extra_delay overflow and proving BOTH RNGs + trace + counters roll back.
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        2
		max_in_flight:     4
		max_payload_bytes: 16
		base_latency_ns:   max_u64 - 10
		max_jitter_ns:     10
		delivery_order:    .timestamp_stable
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { net.destroy() }
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(31), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(32), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer { fi.destroy() }
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .network_send
		kind:            .delay
		schedule:        .probabilistic
		probability:     1.0
		delay_ns:        20
		max_activations: 1
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut tr := make_test_trace(31, 'net-rb', 8, 64)
	defer { tr.destroy() }
	mut rng_probe := *rng
	mut frng_probe := *frng
	exp_r := rng_probe.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}
	exp_fr := frng_probe.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}
	if _ := net.send(0, 1, 0, p1, mut rng, mut frng, mut fi, mut tr) {
		assert false
	} else {
		assert errors.code_of(err) == simulation.err_overflow
		errors.destroy_error(err)
	}
	assert net.in_flight() == 0 && tr.len() == 0 && fi.total_activations() == 0
	assert (rng.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}) == exp_r
	assert (frng.next_u64() or {
		errors.destroy_error(err)
		assert false
		return
	}) == exp_fr
}

struct ConcurrentTraceWorker {
	v1_frame []u8
	v2_frame []u8
mut:
	traces  []simulation.Trace
	cursors []simulation.TraceReplayCursor
	ok      bool
}

fn concurrent_trace_id_worker(mut w ConcurrentTraceWorker) {
	lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       8
		max_payload_bytes: 16
		max_tag_bytes:     32
	}
	cfg := simulation.TraceConfig{
		build_tag:         'conc'
		seed:              1
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       8
		max_payload_bytes: 16
		max_tag_bytes:     32
	}
	p := [u8(1)]
	defer { unsafe { p.free() } }
	for _ in 0 .. 16 {
		mut t0 := simulation.new_trace(cfg) or {
			errors.destroy_error(err)
			return
		}
		_ = t0.record(10, .nondet_input, 1, 1, p) or {
			t0.destroy()
			errors.destroy_error(err)
			return
		}
		c0 := t0.replay_cursor() or {
			t0.destroy()
			errors.destroy_error(err)
			return
		}
		w.traces << t0
		w.cursors << c0

		mut t1 := simulation.decode_trace(w.v1_frame, .crc32c, lim) or {
			errors.destroy_error(err)
			return
		}
		c1 := t1.replay_cursor() or {
			t1.destroy()
			errors.destroy_error(err)
			return
		}
		w.traces << t1
		w.cursors << c1

		mut t2 := simulation.decode_trace(w.v2_frame, .crc32c, lim) or {
			errors.destroy_error(err)
			return
		}
		c2 := t2.replay_cursor() or {
			t2.destroy()
			errors.destroy_error(err)
			return
		}
		w.traces << t2
		w.cursors << c2
	}
	w.ok = true
}

fn free_concurrent_trace_worker(mut w ConcurrentTraceWorker) {
	for mut t in w.traces {
		t.destroy()
	}
	unsafe {
		if w.traces.cap > 0 {
			w.traces.free()
		}
		if w.cursors.cap > 0 {
			w.cursors.free()
		}
	}
}

fn test_hardening_r3_concurrent_trace_id_uniqueness() {
	// Adv R2 H1 / Rev R2 M1: Concurrent new_trace + v1/v2 decode_trace across 4 threads must
	// allocate strictly unique, race-free trace IDs so cross-trace cursors always fail closed.
	mut base_t := make_test_trace(1, 'conc', 8, 16)
	defer { base_t.destroy() }
	p := [u8(1)]
	defer { unsafe { p.free() } }
	_ = base_t.record(10, .nondet_input, 1, 1, p) or {
		errors.destroy_error(err)
		assert false
		return
	}
	v1_sz := base_t.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v1 := []u8{len: v1_sz, cap: v1_sz}
	defer { unsafe { v1.free() } }
	_ = base_t.encode_into(mut v1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	v2_opts := simulation.TraceV2Options{
		checkpoint_interval: 2
	}
	v2_sz := base_t.encoded_v2_size_bytes(v2_opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut v2 := []u8{len: v2_sz, cap: v2_sz}
	defer { unsafe { v2.free() } }
	_ = base_t.encode_v2_into(mut v2, v2_opts) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut w1 := &ConcurrentTraceWorker{
		v1_frame: v1
		v2_frame: v2
		traces:   []simulation.Trace{cap: 48}
		cursors:  []simulation.TraceReplayCursor{cap: 48}
	}
	mut w2 := &ConcurrentTraceWorker{
		v1_frame: v1
		v2_frame: v2
		traces:   []simulation.Trace{cap: 48}
		cursors:  []simulation.TraceReplayCursor{cap: 48}
	}
	mut w3 := &ConcurrentTraceWorker{
		v1_frame: v1
		v2_frame: v2
		traces:   []simulation.Trace{cap: 48}
		cursors:  []simulation.TraceReplayCursor{cap: 48}
	}
	mut w4 := &ConcurrentTraceWorker{
		v1_frame: v1
		v2_frame: v2
		traces:   []simulation.Trace{cap: 48}
		cursors:  []simulation.TraceReplayCursor{cap: 48}
	}
	defer {
		free_concurrent_trace_worker(mut w1)
		free_concurrent_trace_worker(mut w2)
		free_concurrent_trace_worker(mut w3)
		free_concurrent_trace_worker(mut w4)
		unsafe {
			free(w1)
			free(w2)
			free(w3)
			free(w4)
		}
	}
	th1 := spawn concurrent_trace_id_worker(mut w1)
	th2 := spawn concurrent_trace_id_worker(mut w2)
	th3 := spawn concurrent_trace_id_worker(mut w3)
	th4 := spawn concurrent_trace_id_worker(mut w4)
	th1.wait()
	th2.wait()
	th3.wait()
	th4.wait()
	assert w1.ok && w2.ok && w3.ok && w4.ok
	assert w1.traces.len == 48 && w2.traces.len == 48 && w3.traces.len == 48 && w4.traces.len == 48
	mut all_t := []&simulation.Trace{cap: 192}
	mut all_c := []simulation.TraceReplayCursor{cap: 192}
	defer {
		unsafe {
			all_t.free()
			all_c.free()
		}
	}
	for i in 0 .. 48 {
		all_t << &w1.traces[i]
		all_c << w1.cursors[i]
	}
	for i in 0 .. 48 {
		all_t << &w2.traces[i]
		all_c << w2.cursors[i]
	}
	for i in 0 .. 48 {
		all_t << &w3.traces[i]
		all_c << w3.cursors[i]
	}
	for i in 0 .. 48 {
		all_t << &w4.traces[i]
		all_c << w4.cursors[i]
	}
	for i in 0 .. all_t.len {
		for j in 0 .. all_t.len {
			if i == j {
				continue
			}
			mut cur := all_c[i]
			if _, _ := cur.next(all_t[j]) {
				assert false
			} else {
				assert errors.code_of(err) == simulation.err_replay_divergence
				errors.destroy_error(err)
			}
		}
	}
}

struct SimulationTsanArg {
mut:
	worker_id int
	digest0   u8
	ok        bool
}

fn simulation_tsan_worker(raw voidptr) bool {
	mut arg := unsafe { &SimulationTsanArg(raw) }
	empty_p := []u8{}
	for iter := 0; iter < 8; iter++ {
		mut tr := simulation.new_trace(simulation.TraceConfig{
			build_tag:         'tsan-build'
			seed:              u64(100 + arg.worker_id)
			rng_algorithm:     .pcg32_v1
			checksum:          .crc32c
			max_entries:       16
			max_payload_bytes: 32
			max_tag_bytes:     32
		}) or {
			errors.destroy_error(err)
			return false
		}
		for k := 0; k < 8; k++ {
			_ = tr.record(u64((k + 1) * 100), .event_dispatch, u32(k + 1), u32(k), empty_p) or {
				tr.destroy()
				errors.destroy_error(err)
				return false
			}
		}
		dig := tr.digest() or {
			tr.destroy()
			errors.destroy_error(err)
			return false
		}
		tr.destroy()
		if iter == 0 {
			arg.digest0 = dig[0]
		} else if dig[0] != arg.digest0 {
			return false
		}
	}
	arg.ok = true
	return true
}

fn test_concurrent_independent_traces_tsan() {
	worker_count := 4
	mut args := []SimulationTsanArg{len: worker_count, cap: worker_count}
	defer {
		unsafe { args.free() }
	}
	for i := 0; i < worker_count; i++ {
		args[i] = SimulationTsanArg{
			worker_id: i
		}
	}
	mut threads := []thread bool{cap: worker_count}
	for i := 0; i < worker_count; i++ {
		threads << spawn simulation_tsan_worker(voidptr(unsafe { &args[i] }))
	}
	mut results := threads.wait()
	defer {
		unsafe {
			threads.free()
			results.free()
		}
	}
	assert results.len == worker_count
	for i := 0; i < worker_count; i++ {
		assert results[i] && args[i].ok
	}
}
