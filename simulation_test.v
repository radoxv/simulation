module main

import base.clock
import base.context as bctx
import base.errors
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
