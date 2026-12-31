SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
export V_C_ERROR_BUG_REPORT_DISABLED := 1

# Verified compiler baseline is pinned in .v-version and tools/v-commit.
# If bootstrapping a local compiler archive under .toolchain/v, verify its
# SHA-256 before extraction and remove .toolchain/v/AGENTS.md after unzipping.
V ?= $(or $(wildcard .toolchain/v/v),$(shell command -v v))
VLINT ?= $(shell command -v vlint)
DRIFT ?= $(shell command -v drift)
VERSION := $(shell sed -n "s/^[[:space:]]*version: '\(.*\)'[[:space:]]*$$/\1/p" v.mod)
EPOCH := $(shell git log -1 --format=%ct 2>/dev/null || date +%s)
OUT ?= .build/dist
BIN ?=
MODULE_DIRS := engine robotics_sim
FMT_TARGETS := $(wildcard *.v) $(MODULE_DIRS) examples
VMOD_ROOT := $(CURDIR)/.build/vmodules
VMODULES_PATH := $(VMOD_ROOT):$(shell dirname '$(CURDIR)'):$(HOME)/.vmodules

COVERAGE_FILES := adapters.v engine/engine.v engine/event_heap.v engine/integrator.v \
	fault.v robotics_sim/providers.v robotics_sim/robotics_sim.v sha256.v sim.v \
	simulation.v trace.v trace_v2.v

.PHONY: vmod-shim test coverage fmt vet lsan tsan check-ci lint check-imports check-docs ext-probe drift-check drift-gate bridge-provenance check package clean

vmod-shim:
	@mkdir -p '$(VMOD_ROOT)'
	@ln -sfn '$(CURDIR)' '$(VMOD_ROOT)/simulation'

test: vmod-shim
	V='$(V)' VMODULES='$(VMODULES_PATH)' python3 tools/test.py

coverage: vmod-shim
	rm -rf -- .build/cover
	mkdir -p .build/cover
	VMODULES='$(VMODULES_PATH)' '$(V)' -coverage .build/cover test $(wildcard *_test.v) $(MODULE_DIRS)
	'$(V)' cover --json .build/cover/report.json .build/cover
	@expected=(); for file in $(COVERAGE_FILES); do \
		path=$$(realpath -e -- "$$file"); expected+=(--expect "$$path"); \
	done; python3 tools/check_v_coverage.py .build/cover/report.json --fail-under 65 "$${expected[@]}"

fmt:
	'$(V)' fmt -verify $(FMT_TARGETS)

vet: vmod-shim
	V='$(V)' VMODULES='$(VMODULES_PATH)' python3 tools/test.py --vet-only
	@shopt -s nullglob; dtests=(tools/drift/tests/*_test.v); \
	for f in "$${dtests[@]}"; do \
		out=$$(VMODULES='$(VMODULES_PATH):$(CURDIR)/tools/drift/bridges' '$(V)' vet "$$f" 2>&1); \
		if [ -n "$$out" ]; then echo "$$out" >&2; exit 1; fi; \
	done

# Compile and run every module test binary (from the canonical test.py manifest)
# AND public example directly under -gc none + ASan/LSan/UBSan (+ float-cast-overflow)
# to verify 0 leaks without instrumenting vtest.
lsan: vmod-shim
	@mkdir -p .build/lsan
	@mapfile -t test_files < <(python3 tools/test.py --list); \
	if [ "$${#test_files[@]}" -eq 0 ]; then echo "no *_test.v files found" >&2; exit 1; fi; \
	for f in "$${test_files[@]}"; do \
		slug="$${f%.v}"; \
		slug="$${slug//\//_}"; \
		out=".build/lsan/$$slug"; \
		echo "[lsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -skip-running -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined,float-cast-overflow' -o "$$out" "$$f"; \
		ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 \
		UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$out"; \
	done
	@shopt -s nullglob; examples=(examples/*/main.v); \
	if [ "$${#examples[@]}" -eq 0 ]; then echo "no examples/*/main.v files found" >&2; exit 1; fi; \
	for f in "$${examples[@]}"; do \
		dir="$${f%/main.v}"; \
		out=".build/lsan/$${dir//\//_}"; \
		echo "[lsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined,float-cast-overflow' -o "$$out" "$$dir"; \
		ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 \
		UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$out" >/dev/null; \
	done


TSAN_TESTS := simulation_test.v engine/engine_test.v robotics_sim/robotics_sim_test.v

tsan: vmod-shim
	@mkdir -p .build/tsan
	@for f in $(TSAN_TESTS); do \
		slug="$${f%.v}"; \
		out=".build/tsan/$${slug//\//_}"; \
		echo "[tsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -skip-running -gc none -cc gcc -cflags '-O1 -g -fno-omit-frame-pointer -fsanitize=thread' -o "$$out" "$$f"; \
		TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1 setarch "$$(uname -m)" -R "$$out"; \
	done

# Verify external VMODULES consumer can import simulation, simulation.engine,
# and simulation.robotics_sim, exercise clock-backed deadlines, DES stepping,
# trace cursors, provider stepping, and cloned receipts, and run cleanly under
# default GC, -skip-unused, and -gc none + ASan/LSan/UBSan.
ext-probe: vmod-shim
	@tmp='$(CURDIR)/.build/ext-probe.'$$$$; mkdir "$$tmp"; \
	trap 'rm -rf "$$tmp"' EXIT; \
	printf 'module main\nimport base.clock\nimport base.context as bctx\nimport base.errors\nimport kernels.units\nimport simulation\nimport simulation.engine\nimport simulation.robotics_sim\nfn probe_des(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {\n\tunsafe { mut c := &int(self); *c = *c + 1 }\n\tassert ev.time_ns == sim.now_ns()\n}\nfn run_probe() ! {\n\tassert simulation.version == "0.2.2"\n\tmut vclk := simulation.new_virtual_clock(simulation.VirtualClockConfig{\n\t\tinitial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!\n\t\tinitial_mono_ns:  1_000\n\t\tmax_advance_ns:   1_000_000_000\n\t\twall_skew_policy: .forbid_wall_jumps\n\t})!\n\tdefer { vclk.destroy() }\n\tmsrc := vclk.monotonic_source()!\n\tmut root_ctx := bctx.background_with_clock(msrc)!\n\tdefer { root_ctx.destroy() }\n\tmut dl_ctx, mut dl_cancel := bctx.with_deadline_bounded(mut root_ctx, 2_000, 4, 4)!\n\tdefer { dl_cancel.close(); dl_ctx.destroy() }\n\tassert vclk.advance_ns(500)! == 1_500\n\tdl_ctx.check()!\n\tmut des := engine.new_simulation(engine.EngineConfig{\n\t\tseed:              42\n\t\trng_algorithm:     .pcg32_v1\n\t\tinitial_time_ns:   0\n\t\tmax_events:        8\n\t\tmax_payload_bytes: 64\n\t\ttie_break_policy:  .priority_then_fifo\n\t})!\n\tdefer { des.destroy() }\n\tempty_p := []u8{}\n\t_ = des.schedule(engine.EventSpec{ time_ns: 100, priority: 1, kind: 1, target_id: 1, payload: empty_p })!\n\tmut fired := 0\n\tmdl := engine.new_model_ref(voidptr(&fired), probe_des)!\n\trep := des.advance(mut root_ctx, 200, 8, mdl)!\n\tassert rep.events_dispatched == 1 && fired == 1 && des.now_ns() == 200\n\tmut tr := simulation.new_trace(simulation.TraceConfig{\n\t\tbuild_tag:         "probe-v2"\n\t\tseed:              42\n\t\trng_algorithm:     .pcg32_v1\n\t\tchecksum:          .crc32c\n\t\tmax_entries:       8\n\t\tmax_payload_bytes: 16\n\t\tmax_tag_bytes:     32\n\t})!\n\tdefer { tr.destroy() }\n\t_ = tr.record(100, .event_dispatch, 1, 1, empty_p)!\n\t_ = tr.record(200, .event_dispatch, 2, 2, empty_p)!\n\tv2_opts := simulation.TraceV2Options{ checkpoint_interval: 1 }\n\tv2_sz := tr.encoded_v2_size_bytes(v2_opts)!\n\tmut v2_buf := []u8{len: v2_sz}\n\tdefer { unsafe { v2_buf.free() } }\n\t_ = tr.encode_v2_into(mut v2_buf, v2_opts)!\n\tv2_lim := simulation.TraceDecodeLimits{ max_frame_bytes: u64(v2_sz) + 64, max_entries: 8, max_payload_bytes: 16, max_tag_bytes: 32 }\n\tmut tr_dec := simulation.decode_trace(v2_buf, .crc32c, v2_lim)!\n\tdefer { tr_dec.destroy() }\n\tassert simulation.digest_equals(tr.digest()!, tr_dec.digest()!)\n\tv2_idx := simulation.open_trace_v2_index(v2_buf, .crc32c, v2_lim)!\n\tsres := v2_idx.seek_time_ns(150)!\n\tassert sres.found && sres.index == 1 && sres.entry.time_ns == 200\n\tmut prov := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{\n\t\tmass_kg:   units.new_quantity(1.0, units.unit_kilogram())!\n\t\tstiffness: 4.0\n\t\tdamping:   0.0\n\t\tmax_dt_s:  0.05\n\t\tmethod:    .velocity_verlet\n\t})!\n\tdefer { prov.destroy() }\n\tinit_st := [1.0, 0.0]\n\tdefer { unsafe { init_st.free() } }\n\tctrl := [0.0]\n\tdefer { unsafe { ctrl.free() } }\n\tmut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{\n\t\tscenario_id:     "probe-osc"\n\t\tmodel_name:      "point_mass_1d"\n\t\tmodel_version:   "1.0.0"\n\t\tseed:            7\n\t\trng_algorithm:   .pcg32_v1\n\t\tdt:              units.new_quantity(0.01, units.unit_second())!\n\t\tstep_count:      10\n\t\tinitial_state:   init_st\n\t\tcontrol_dim:     1\n\t\tinput_mode:      .constant_per_step\n\t\tcontrol_inputs:  ctrl\n\t\tsim_to_real_gap: robotics_sim.SimToRealGap{\n\t\t\tcontact_model:           .none_kinematic\n\t\t\tactuation_model:         .ideal_instant\n\t\t\tsensor_noise_model:      .noiseless\n\t\t\tmax_dt_s:                0.05\n\t\t\tknown_unmodeled_effects: "friction, latency"\n\t\t}\n\t})!\n\tdefer { sc.destroy() }\n\tpref := prov.as_provider_ref()!\n\tmut srun := robotics_sim.run_scenario(mut root_ctx, pref, &sc, robotics_sim.RunOptions{\n\t\tmax_steps:      32\n\t\tmax_state_dim:  8\n\t\tmax_state_norm: 100.0\n\t\ttrace_mode:     .final_only\n\t})!\n\tmut rcpt := srun.clone_receipt()!\n\tsrun.destroy()\n\tdefer { rcpt.destroy() }\n\trcpt.verify()!\n\tassert rcpt.steps_completed() == 10 && rcpt.safety_claim() == .no_safety_claim\n}\nfn main() {\n\trun_probe() or {\n\t\terrors.destroy_error(err)\n\t\texit(1)\n\t}\n}\n' > "$$tmp/ext_probe.v"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -o "$$tmp/ext_gc" "$$tmp/ext_probe.v"; \
	"$$tmp/ext_gc"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -no-skip-unused -o "$$tmp/ext_nsu" "$$tmp/ext_probe.v"; \
	"$$tmp/ext_nsu"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -nocache -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined,float-cast-overflow' -o "$$tmp/ext_lsan" "$$tmp/ext_probe.v"; \
	ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$tmp/ext_lsan"

lint:
	@test -n '$(VLINT)' || { echo 'vlint not found in PATH' >&2; exit 2; }
	'$(VLINT)' check-config --config vlint.toml .
	@rc=0; \
	out=$$('$(VLINT)' --config vlint.toml . 2>&1) || rc=$$?; \
	if [ -n "$$out" ]; then echo "$$out"; fi; \
	if [ "$$rc" -ne 0 ] || echo "$$out" | grep -qE 'warning:|warn[[:space:]]*\[|VL[0-9]{3}'; then exit 1; fi

check-imports:
	python3 tools/check_imports.py

check-docs: vmod-shim
	V='$(V)' VMODULES='$(VMODULES_PATH)' python3 tools/check_docs.py --check-snippets

drift-check:
	@test -n '$(DRIFT)' || { echo 'drift not found in PATH' >&2; exit 2; }
	'$(DRIFT)' check .drift

drift-gate: bridge-provenance vmod-shim
	@test -n '$(DRIFT)' || { echo 'drift not found in PATH' >&2; exit 2; }
	@rm -rf .build/events .build/mut-events .build/resolved
	@mkdir -p .build/resolved .build/events .build/mut-events
	'$(DRIFT)' show .drift/contracts --as json --out .build/resolved >/dev/null
	'$(DRIFT)' mutants .drift/contracts --out .build/mutants.json >/dev/null
	VJOBS=1 VMODULES='$(VMODULES_PATH):$(CURDIR)/tools/drift/bridges' DRIFT_CLI='$(DRIFT)' \
		DRIFT_RESOLVED=.build/resolved DRIFT_EVENTS=.build/events \
		DRIFT_MUTANTS=.build/mutants.json DRIFT_MUTATION_EVENTS=.build/mut-events \
		'$(V)' -W -gc none test tools/drift/tests
	'$(DRIFT)' gate .drift/contracts --events .build/events \
		--mutants .build/mutants.json --mutation-events .build/mut-events --explain

bridge-provenance:
	sha256sum -c --quiet tools/drift/bridges/drift_v/PROVENANCE.sha256

check: check-imports check-docs ext-probe fmt vet test lsan lint drift-check drift-gate bridge-provenance

check-ci: check tsan

package:
	tools/package.sh simulation '$(VERSION)' '$(EPOCH)' '$(OUT)' $(if $(BIN),'$(BIN)')

clean:
	rm -rf .build dist
