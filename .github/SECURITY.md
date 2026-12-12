# Security Policy

## Supported Versions

| Version | Supported |
| --- | --- |
| `0.1.x` | Yes |

## Reporting a Vulnerability

Do not disclose vulnerabilities in public issues, discussions, or pull requests.
Use one of these private channels:

1. [GitHub Private Vulnerability Reporting](https://github.com/radoxv/simulation/security/advisories/new).
2. Email `275622300+rad-ox@users.noreply.github.com` with `[SECURITY] simulation` in the subject.

Include the affected version, OS and architecture, V version (`v version`),
a minimal reproduction, and the impact and conditions needed to trigger it.
Sanitize traces, receipts, and logs before sharing.

## Security Model and Verification

- **Minimal acyclic dependencies.** `simulation`, `simulation.engine`, and
  `simulation.robotics_sim` import exclusively allow-listed Phase-07 upstream
  modules (`base`, `memory`, `kernels`, `codec`, `collections`, `tasks`,
  `storage`, `state`) and perform zero real OS disk/network I/O in production,
  enforced by `python3 tools/check_imports.py`.
- **Fail-closed policies and bounded inputs.** Zero values (`Struct{}`,
  `.unset`), backward virtual time, undeclared fault points, incompatible fault
  rules, oversized payloads, corrupt binary traces/receipts, NaN/Inf floats,
  missing `SimToRealGap` disclosures, and out-of-bounds limits fail closed.
- **Integrity vs cryptographic authentication.** CRC32C frame checksums and
  SHA-256 trace/receipt digests detect accidental corruption and replay
  divergence; they are **not** keyed MACs or digital signatures and do not
  authenticate untrusted authors without external owner signing.
- **Non-cryptographic simulation PRNGs.** `kernels.random` (`.pcg32_v1`,
  `.xoshiro256ss_v1`) is deterministic for reproducible simulation; never reuse
  simulation PRNGs for cryptographic keys, nonces, or tokens.
- **Manual-memory safety.** `make lsan` compiles and runs every module test
  suite and example under `-gc none` with ASan, LSan, and UBSan (`0` leaks),
  and `vlint` enforces the schema v2 policy in [`vlint.toml`](../vlint.toml).
- **Offline verification.** The Makefile exports
  `V_C_ERROR_BUG_REPORT_DISABLED=1` so V compiler checks do not send compile
  snippets externally. `make bridge-provenance` checks the vendored MIT DRIFT V
  bridge against `tools/drift/bridges/drift_v/PROVENANCE.sha256`.

See the [release checklist](../docs/release.md) and
[governance guide](../docs/governance.md) for repository controls.
