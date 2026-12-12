# Release Checklist — `radoxv/simulation`

1. Verify pinned compiler baseline (`.v-version`, `tools/v-commit`), pinned
   runtime dependencies in `.github/workflows/ci.yml` (`v_deps`), and DRIFT
   pins (`tools/drift/cli-version`, `tools/drift/revision`). Run
   `V_C_ERROR_BUG_REPORT_DISABLED=1 make check` and confirm native CI passes on
   both Linux and Windows (`ci / ci-gate`).
2. Confirm explicit owner approval on `.drift/config.toml` and all 4 contracts
   in `.drift/contracts/simulation-*.toml` (`drift status .drift`), then verify
   `make drift-gate` (and `bash tools/drift/run-drift.sh release` where
   authenticated CLI digest `tools/drift/cli.sha256` is provisioned).
3. Review API compatibility, `v.mod` / `simulation.v` `pub const version`
   parity, and `CHANGELOG.md`. Confirm documentation honestly states
   simulation-vs-real-stress boundaries, `SimToRealGap` disclosure obligations,
   and `.no_safety_claim` receipt semantics.
4. Apply repository hardening (`tools/harden-github-repo.sh --repo
   radoxv/simulation --ci-check "ci / ci-gate" --topics
   "vlang,library,gc-none,simulation,discrete-event,deterministic"
   --discussions`).
5. Run `make package` and verify the archive with `sha256sum -c SHA256SUMS`
   from `.build/dist`, run an [Assertide](https://github.com/rad-ox/assertide)
   evidence/SHA verification check against HEAD, then create and push the
   annotated release tag (`vX.Y.Z`) and verify the automatic GitHub Release and
   SLSA provenance attestation.
