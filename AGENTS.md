# OptimalControlProblems.jl — Agent Navigation Guide

Quick-reference for any agent working on this repository.

---

## Repository Layout

A collection of optimal control problems, each available in one or more modelings.

```text
src/           # Module: the registry of problems and the API, one submodule per
               # responsibility (Modelings, Metadata, References, Catalogue, Problems)
ext/           # Weak-dependency extensions, one per package of a modeling
               # (JuMPModels, ModelingToolkitModels, OptimalControlExt, which also
               # holds the scalarized OptimalControl modeling, OptimalControlModelsExt, which
               # reads the files of OptimalControl), and the data of the problems:
               # MetaData/ (metadata, description and reference objectives of each problem)
               # and <Modeling>Models/ (the problem in a modeling, one file each)
test/          # Test suite: one environment per modeling in suite/, shared checks in
               # suite/core and common/, the slow tests in cron/ and robustness/
tools/         # Scripts: new problem (new), linter (lint), references, cron and CI reports
docs/          # Documentation site (Documenter, VitePress)
.github/       # Workflows: CI, the weekly crons (a rotation each), release
.ct-conventions/  # ct-conventions, cloned at the pinned tag (git-ignored)
.ct-agents/    # ct-agents, cloned at the pinned tag (git-ignored)
```

---

## Conventions

The coding conventions live in
[ct-conventions](https://github.com/control-toolbox/ct-conventions), pinned below to a
SemVer release tag (`vX.Y.Z`). Read them from a local clone in `.ct-conventions/`
(git-ignored, not a submodule). If it is missing, or `git -C .ct-conventions describe --tags`
is not the pinned tag, (re)create it:

```bash
rm -rf .ct-conventions
git -c advice.detachedHead=false clone --quiet --depth 1 --branch v0.15.0 https://github.com/control-toolbox/ct-conventions.git .ct-conventions
```

**Pinned version: ct-conventions v0.15.0.** Cite rules by identifier (`MOD3`, `TST1`), and
state the version you applied in plans and reports.

Read in this order:

| File | Content |
| --- | --- |
| [`rules/general.md`](.ct-conventions/rules/general.md) | Rules that hold everywhere — **always read** |
| [`README.md`](.ct-conventions/README.md) | Index of the rule files, one per area (`MOD`, `TYP`, `DIM`, `EXC`, `PERF`, `DOC`, `TST`, `SITE`, `CHG`, `REL`) |
| [`method.md`](.ct-conventions/method.md) | How to work: tests, coverage, docs build, output capture |
| [`plan-template.md`](.ct-conventions/plan-template.md) | Template for a substantial piece of work |

How agents behave on these repositories is described in
[ct-agents](https://github.com/control-toolbox/ct-agents).

---

## Key Conventions

- **English everywhere** — code, docs, commits, issues, PRs (`GEN1`).
- **User-facing package** — it exports its user API at top level, each name exported by a submodule (`MOD8`); internals stay qualified, `Package.Submodule._symbol`.
- **Qualified imports** — `using Pkg: Pkg`, never bare `using Pkg`; `import` is never used (`MOD3`, `MOD4`).
- **Fake types at module top-level** — never inside test functions (`TST3`).
- **Structured errors** — seven typed exceptions; pick by the choice rule (`EXC1`).
- **Type stability enforced** — hot paths `@inferred`-clean, verified with JET (`TYP8`, `PERF1`–`PERF5`).
- **1-D is a scalar** — a one-dimensional state/control/variable is a `Number` (`DIM1`).
- **Plan before code** — a local agent proposes a plan ([`plan-template.md`](.ct-conventions/plan-template.md)) and waits for confirmation before working on code. The process for remote agents is still to be defined.
- **Docstrings last** — written once the implementation is stable (`DOC1`–`DOC8`).
- **The human merges** — an agent never merges a pull request, except a release PR in `autonomous` mode, and then only with `release.jl merge` (see below).

---

## Recurring tasks

How a recurring task is done lives in [ct-agents](https://github.com/control-toolbox/ct-agents),
pinned below to a SemVer release tag (`vX.Y.Z`). Read it from a local clone in `.ct-agents/`
(git-ignored, not a submodule). If it is missing, or `git -C .ct-agents describe --tags` is
not the pinned tag, (re)create it:

```bash
rm -rf .ct-agents
git -c advice.detachedHead=false clone --quiet --depth 1 --branch v0.5.0 https://github.com/control-toolbox/ct-agents.git .ct-agents
```

**Pinned version: ct-agents v0.5.0.** State it, with the ct-conventions version, in
plans and reports.

- **Release.** When asked, in any language, to prepare a release, follow
  [`recipes/release.md`](.ct-agents/recipes/release.md) (rules `REL1`–`REL7`). Stable or
  beta is the human's choice: if the request does not say, ask; never infer it. State in
  the proposal the versions you apply: ct-agents, ct-conventions, and the commit of the
  CTActions clone `release.jl` runs from.
- **Add a problem, or a modeling of one.** Specific to this repository: follow
  [`ext/README.md`](ext/README.md). Start from the skeleton of `tools/new/problem.jl` (`new`,
  or `add` for a modeling) and write in place of its `TODO`s. Before the tests, run the
  linter, `julia --project tools/lint/problems.jl <problem>`, until it reports no ❌. No ❌
  does not mean the problem is right: paste the ℹ️ checklist of its report in the pull
  request and tick each box, or say why it is not ticked.
