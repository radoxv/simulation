#!/usr/bin/env python3
"""Local V import DAG and strict allow-list audit for radoxv/simulation."""
import argparse
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = {
    'vendor', 'drift_tests', 'dist', 'build', 'tools', '__pycache__',
}
IMPORT = re.compile(r'^\s*import\s+([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*)(?:\s|$|\{)', re.M)
MODULE = re.compile(r'^\s*module\s+([A-Za-z_]\w*)', re.M)
VMOD_NAME = re.compile(r"^\s*name:\s*'([^']+)'", re.M)

# Strict per-module allowed runtime imports (Phase 07 DAG — strictly acyclic):
# - Layer 0 `simulation` (root): deterministic virtual clock, fault injection,
#   binary trace/replay, simulated network/disk adapters, and Sim harness.
#   Zero real OS disk/network I/O.
# - Layer 1 `simulation.engine`: discrete-event simulation (DES) with bounded
#   priority queue + generational event cancellation and ODE/symplectic
#   integrators. Depends on `simulation` + allowed lower layers only.
# - Layer 2 `simulation.robotics_sim`: robotics simulator provider adapter,
#   Scenario/SimulationRun/Receipt with explicit SimToRealGap and deterministic
#   reference providers. Depends on `simulation`, `simulation.engine`, and
#   allowed lower layers only.
# - Zero imports of downstream/peer/dev modules (drift_v, robotics, flow,
#   query, check, bench, wire, security, syncdata, search, ai, ui, app, iot,
#   embedded, geometry, linalg, observations, quantum, science, energy,
#   tensor, compute, inspect, observe, spec, agents, sandbox, inference).
ALLOWED_RUNTIME_IMPORTS = {
    'simulation': {
        'base.clock',
        'base.context',
        'base.errors',
        'codec',
        'collections',
        'collections.tree',
        'kernels.bits',
        'kernels.bytes',
        'kernels.random',
        'memory',
        'math',
        'time',
    },
    'simulation.engine': {
        'simulation',
        'base.clock',
        'base.context',
        'base.errors',
        'collections',
        'collections.slots',
        'collections.tree',
        'kernels',
        'kernels.numeric',
        'kernels.random',
        'kernels.units',
        'memory',
        'state',
        'math',
        'time',
    },
    'simulation.robotics_sim': {
        'simulation',
        'simulation.engine',
        'base.context',
        'base.errors',
        'codec',
        'kernels',
        'kernels.bits',
        'kernels.bytes',
        'kernels.numeric',
        'kernels.random',
        'kernels.units',
        'memory',
        'state',
        'math',
        'time',
    },
}

ALLOWED_ENTRYPOINT_IMPORTS = {
    'simulation',
    'simulation.engine',
    'simulation.robotics_sim',
    'base.clock',
    'base.context',
    'base.errors',
    'codec',
    'collections',
    'collections.slots',
    'collections.tree',
    'kernels',
    'kernels.bits',
    'kernels.bytes',
    'kernels.numeric',
    'kernels.random',
    'kernels.units',
    'memory',
    'state',
    'tasks.schedule',
    'math',
    'time',
}

FORBIDDEN_PREFIXES = (
    'drift_v',
    'robotics',
    'flow',
    'query',
    'check',
    'bench',
    'wire',
    'security',
    'syncdata',
    'search',
    'ai',
    'ui',
    'app',
    'iot',
    'embedded',
    'geometry',
    'linalg',
    'observations',
    'quantum',
    'science',
    'energy',
    'tensor',
    'compute',
    'inspect',
    'observe',
    'spec',
    'agents',
    'sandbox',
    'inference',
)

BARE_SUBMODULES = {'engine', 'robotics_sim'}


def root_module_name(root: Path) -> str:
    vmod = root / 'v.mod'
    if vmod.is_file():
        m = VMOD_NAME.search(vmod.read_text(encoding='utf-8'))
        if m:
            return m[1]
    return root.name


def module_key_for_path(root: Path, root_mod: str, path: Path) -> str:
    rel_parts = path.parent.relative_to(root).parts
    if not rel_parts:
        return root_mod
    if rel_parts[0] == root_mod:
        return '.'.join(rel_parts)
    return '.'.join((root_mod, *rel_parts))


def scan(root: Path):
    root_mod = root_module_name(root)
    paths = [
        p for p in root.rglob('*.v')
        if not any(x.startswith('.') or x in EXCLUDED for x in p.relative_to(root).parts)
    ]
    modules = {}
    file_mod = {}
    violations = []
    for p in paths:
        if p.name.endswith('_test.v'):
            continue
        rel = str(p.relative_to(root))
        rel_parts = p.relative_to(root).parts
        m = MODULE.search(p.read_text(encoding='utf-8'))
        if not m:
            violations.append(f'{rel}: missing module declaration')
            continue
        decl_mod = m[1]
        if decl_mod == 'main':
            if not rel_parts or rel_parts[0] != 'examples':
                violations.append(f'{rel}: module main is only allowed under examples/')
            continue
        key = module_key_for_path(root, root_mod, p)
        expected_leaf = key.split('.')[-1]
        if decl_mod != expected_leaf:
            violations.append(f'{rel}: declared module {decl_mod} does not match directory module {expected_leaf}')
        modules.setdefault(key, set()).add(decl_mod)
        file_mod[p] = key

    edges, entrypoints, external = set(), set(), set()
    for mod_key in sorted(modules):
        if mod_key not in ALLOWED_RUNTIME_IMPORTS:
            violations.append(f'undeclared production module {mod_key}')
    for p in paths:
        if p.name.endswith('_test.v'):
            continue
        src = file_mod.get(p, '')
        rel = str(p.relative_to(root))
        for dst in IMPORT.findall(p.read_text(encoding='utf-8')):
            if dst in BARE_SUBMODULES:
                violations.append(f'{rel} uses unqualified bare submodule import {dst}; use simulation.{dst}')
            if any(dst == pref or dst.startswith(pref + '.') for pref in FORBIDDEN_PREFIXES):
                violations.append(f'{rel} imports forbidden dependency {dst} in production')
            if src in modules:
                allowed = ALLOWED_RUNTIME_IMPORTS.get(src)
                if allowed is None:
                    violations.append(f'{rel}: undeclared production module {src}')
                elif dst not in allowed:
                    violations.append(f'{rel}: disallowed runtime import {dst} from {src}')
                if dst in modules:
                    edges.add((src, dst))
                else:
                    external.add((rel, dst))
            elif dst in modules:
                entrypoints.add((rel, dst))
            else:
                if dst not in ALLOWED_ENTRYPOINT_IMPORTS:
                    violations.append(f'{rel}: disallowed entrypoint import {dst}')
                external.add((rel, dst))

    adj = {n: [] for n in modules}
    for a, b in edges:
        adj[a].append(b)
    visiting, done = set(), set()

    def visit(n):
        if n in visiting:
            violations.append(f'local import cycle through {n}')
            return
        if n in done:
            return
        visiting.add(n)
        for x in adj[n]:
            visit(x)
        visiting.remove(n)
        done.add(n)

    for n in sorted(adj):
        visit(n)

    return {
        'scope': 'direct local source imports with strict Phase-07 DAG (simulation -> simulation.engine -> simulation.robotics_sim) and allow-list enforcement',
        'modules': sorted(modules),
        'runtime_import_candidates': sorted(edges),
        'entrypoint_import_candidates': sorted(entrypoints),
        'allowed_external_and_vlib_imports': sorted(external),
        'violations': sorted(violations),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=ROOT)
    a = p.parse_args()
    report = scan(a.root.resolve())
    print(json.dumps(report, indent=2))
    raise SystemExit(1 if report['violations'] else 0)


if __name__ == '__main__':
    main()
