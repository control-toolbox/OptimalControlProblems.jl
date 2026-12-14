# Tests of OptimalControlProblems.jl

How the tests are organized, run and extended. The tests themselves are discovered from
the files: this page lists none of them.

## Layout

```text
test/
├── runtests.jl     # dispatcher: runs core here, then each environment in a subprocess
├── Project.toml    # light environment of the dispatcher and of core (Test, Aqua, CTBase)
├── common/         # shared code, included by the tests (configurations, statuses, solvers)
├── suite/<group>/  # fast tests, run on every pull request
├── cron/<group>/   # slow tests of the same group, run by the crons
└── robustness/<group>/ # robustness report of the group, run by the weekly cron (#378)
```

- `suite/core/` has no extension loaded and runs in the dispatcher's process, always.
- Every other directory of `suite/` that holds a `Project.toml` is a **test environment**
  (one per modeling, plus `comparison` where every modeling is loaded). It runs in its
  own Julia process, in a temporary copy of its `Project.toml` where the package is
  developed, so that each extension is shown to load alone.
- `cron/<group>/` holds the slow tests of a group; they run in the environment of
  `suite/<group>/`, as `robustness/<group>/` does.
- `robustness/<group>/test_robustness.jl` solves every problem on the default grid of the
  modeling (`grid_size_data(problem, backend)`) under
  other options of each solver (`TestConfigs.ROBUSTNESS`): does the initial guess still
  lead to the best known solution? Reported, never tested. Run it with the word
  `robustness` (`Pkg.test(; test_args=["OptimalControl", "robustness"])`); it runs only
  then. MadNLP 0.10 reads the barrier parameter from its `barrier` option only, which the
  MadNLP strategy of OptimalControl does not know: `SolveOptimalControl` passes it with
  `bypass`.

## Running the tests

```julia
using Pkg
Pkg.test()                                              # core and every environment
Pkg.test(; test_args=["JuMP"])                          # core and one environment
Pkg.test(; test_args=["+ModelingToolkit"])              # every environment and an opt-in one
Pkg.test(; test_args=["core"])                          # core only
Pkg.test(; test_args=["cron"])                          # slow tests (cron/), every environment
Pkg.test(; test_args=["OptimalControl", "convergence"]) # suite and convergence report
Pkg.test(; test_args=["JuMP", "cron", "*convergence*"]) # environments, mode and file globs
Pkg.test(; test_args=["problem=beam"])                  # one problem, in every environment
Pkg.test(; test_args=["JuMP", "problem=beam,robot"])    # some problems, in one environment
Pkg.test(; test_args=["ModelingToolkit", "cron", "problem=beam,chain", "budget=3600"]) # a rotation
```

`test_args` is a list of:

- environment names: run those only; none given runs every environment except the opt-in
  ones (`OPT_IN` in `runtests.jl`); `+<name>` adds one to them (the coverage workflow runs
  `+ModelingToolkit`, so that the ModelingToolkit extension is covered);
- `cron`: run `cron/<group>/test_*.jl` instead of `suite/<group>/test_*.jl` (what the
  cron workflows run);
- `convergence`: run `suite/<group>/test_*.jl` and then `cron/<group>/test_*.jl`, that is the
  tests of every run plus the convergence report (off by default, see below); it cannot be
  combined with `cron`;
- file patterns (`*` and `?`, with or without `test_` and `.jl`);
- `problem=a,b`: test only these problems, for instance the one you add. A name that is
  not in the catalogue is an error (a selection matching nothing would test nothing and
  pass). `core` still runs entirely.
- `budget=<seconds>` (with `problem=`), and optionally `timeout=<seconds>` (45 min by
  default): the rotation of the crons (#435). Each problem runs in its own Julia process,
  in the order of `problem=`, and no new one starts once the budget is spent; a process past
  its timeout is stopped. A problem whose process crashed or was stopped gets the report row
  `process (crashed)` or `process (timeout after … s)`, an `error`
  (`TestStatus.write_process_report`). Each problem writes its own report,
  `test/reports/<environment>-cron-<problem>.md`.

In cron mode, an environment without a `cron/<name>/` directory is skipped.

## Three kinds of tests

Only the first two can fail a run (#360).

1. **Does not break** — every run. `suite/<modeling>/test_smoke.jl` builds every problem
   of the modeling in each of its configurations, on a small grid (`SMOKE_GRID`), and runs
   a few iterations (`SMOKE_MAX_ITER`): no exception, a finite objective. Convergence is
   not checked. The contracts, methods and API tests (`test_contract`, `test_methods`,
   `test_problem`, `core`) belong here too: `suite/JuMP/test_contract` builds two small models
   per problem, without a solve, to check what the problem file writes (its components, its
   initial guess, its time grid, and that it forwards every argument to the transcription).
2. **Model equivalence** — every run; the most important part, since comparing models is
   fair only if they are the same problem. `suite/comparison/` checks it without discretizing
   and without a solve (`test_modelings`): the JuMP modeling of every problem against the
   OptimalControl one and the scalarized one, on the times, the dynamics, the objective, the
   path and boundary constraints and the bounds, evaluated at points taken on the initial
   guess (#441). It checks that the JuMP discretization is CTDirect's (`test_equivalence`,
   #371, #401): every scheme and ordering on a few problems chosen by their features, since
   the discretization is the same code for every problem. The NLP of every problem is
   compared in the cron (see "What is compared, and what is not").
3. **Convergence** — off by default: in the cron, and on demand with the `convergence`
   argument or the label `test convergence`. `cron/<group>/test_convergence.jl` solves each
   problem on its default grid and **reports** the result without testing it: whether the
   solver says it converged (and why not), the objective, the iterations and the time, and
   the relative gap to the reference objective only when the problem has one, with which
   known solution it reached (`best`, `local` or `new`, #378). An
   exception still fails. This is what helps tune an initial guess: look at the results and
   adapt.

### What each modeling tests

The tests every modeling shares are written once, in `common/modeling_tests.jl`, and given the
solves of the modeling by an adapter (`common/jump_tests.jl`, `optimalcontrol_tests.jl`,
`modelingtoolkit_tests.jl`); the file of a modeling is a wrapper (#449 T4). The other tests are
specific, for the reason given.

| Test | JuMP | OptimalControl | OptimalControl, scalarized | ModelingToolkit | OptimalControlModels |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `test_draft` (shared) | ✓ | ✓ | ✓ | ✓ | ✓ |
| `test_smoke` (shared) | ✓ | ✓ | ✓ | ✓ | — ⁷ |
| `cron/…/test_convergence` (shared) | ✓ | ✓ | ✓ | ✓ | — ⁷ |
| `robustness/…/test_robustness` (shared) | ✓ | ✓ | — ¹ | — ¹ | — ⁷ |
| `test_problem` (shared) | — ² | ✓ | ✓ | ✓ | ✓ |
| `test_methods` | ✓ | ✓ | ✓ | ✓ | ✓ |
| `test_modelings` (the continuous problem) | in `comparison` | reference | in `comparison` | ✓ ³ | ✓ ³ |
| `test_features` (features, components) | components, in `comparison` | ✓ ⁴ | in `comparison` | components, in `test_modelings` | in `test_modelings` |
| `test_reference_solution` | — ⁵ | ✓ ⁵ | — ⁵ | — ⁵ | — ⁵ |
| `test_contract`, `test_build`, `test_tableaux`, `test_signs` | ✓ ⁶ | — | — | — | — |

1. The robustness of the initial guess is reported for one modeling of each kind of
   transcription, weekly: JuMP and OptimalControl. The function is shared, so another
   modeling needs a wrapper and a cron.
2. A JuMP problem function returns the discretized model, not a `Problem`.
3. Against the OptimalControl model, in its own environment, so that `comparison` stays free
   of ModelingToolkit.
4. The features are computed from the OptimalControl model (`OptimalControlProblems.features`):
   checked against the functions of OptimalControl; the scalarized model has the same
   features, and the other modelings the same components and dimensions.
5. The analytic solutions are properties of the continuous problem: checked once, on the
   OptimalControl model.
6. The JuMP discretization is written by this package (see "What is compared, and what is
   not").
7. A description of the problems, not solved here: it has no configuration in `configs.jl`, no
   cron and no reference objective. Its files are those of OptimalControl, so `test_modelings`
   checks that the two packages read the same problem in them, with the default parameters and
   with others, and `test_methods` that no problem warns when it is built.

The reference objectives are computed from these results, never typed: see
[`tools/references/README.md`](../tools/references/README.md). `core/test_consistency.jl`
fails when a reference no longer matches the default grid or parameters of its problem, or
when a problem `:valid` in one modeling only has no reference.

## Statuses and report

Every problem has a status per modeling (`:valid` or `:draft`, in its metadata). Tests
loop with `Main.TestStatus.for_each_problem(f, test, backends...)`:

- a `:valid` problem is checked with `Test.@test`: a failure fails the run;
- a `:draft` problem runs in a `DraftTestSet`: its outcome is recorded, a failure never
  fails the run;
- a test between several modelings is `:valid` only when the problem is `:valid` in all.

Each run writes `test/reports/<environment>[-cron].md` (git-ignored): one line per test
and problem, with its status and outcome (`pass`, `fail`, `error`, or `no test`). The
lines worth reading (drafts and checks that report instead of failing) are also printed.
The convergence report adds a second table, `Results of the solves` (also written as
`<environment>[-cron]-results.tsv`, objective at full precision), one line per solve, with
its grid size and scheme.

The results file also says how each solve was configured and how feasible its solution is
(#409), in columns after those of the table: `modeler` (empty for JuMP), `solver`, `options`
(every option given to the solver, defaults included, as an inline TOML table: read it with
`TOML.parse("o = " * cell)["o"]`) and `violation` (the largest violation of the
constraints, as each modeling measures it: JuMP counts the variable bounds, which Ipopt
relaxes by about the tolerance). A run with solves also writes
`<environment>[-cron]-environment.toml`: Julia, the machine, the commit and the run, and the
versions of the direct dependencies of the environment and of the packages that discretize
and solve (`TestStatus.KEY_DEPENDENCIES`). The tools read these files by column and by key;
they are never edited by hand. The reference solutions are computed from them
(`tools/references/`).

`:draft` means that the model is not finished or not equivalent to the other modelings,
not that it does not converge: convergence is reported, not tested.
A draft whose line says `pass` everywhere is ready to become `:valid`. The cron workflows
collect these files and publish their scope-specific report on the `results` branch.

## What is compared, and what is not

The philosophy of the tests (#441): **the modeling is tested for each problem, the
discretization once.** The package guarantees that the user solves the same problem with every
modeling it provides, and that the JuMP discretization, which it writes, is CTDirect's. It does
not test OptimalControl or CTDirect.

- **For each problem, the continuous problem** (`test_modelings`, pull requests): JuMP,
  OptimalControl and OptimalControlScalarized have the same times, dynamics, objective,
  constraints and bounds. Nothing is discretized, so nothing is compiled for it: a few seconds
  for every problem. The objective is compared, not its split between the integrand and the
  cost (OptimalControl moves a sign or a factor into the integrand, JuMP keeps it around the
  integral). The components and dimensions agree too (`test_features`), a problem builds and
  runs a few iterations in each configuration (`test_smoke`), and what its file writes
  (components, initial guess, time grid, forwarded arguments) is checked on small models
  (`test_contract`). The modelings share the initial guess by construction (every one reads
  the metadata): it has no test of its own.
- **Once, the discretization**, which is the same code for every problem: the schemes, the
  orderings, the start values, the arguments given to `JuMP.Model` and the model dictionary
  are tested on fake problems written by hand (`suite/JuMP/test_build`, `test_tableaux`).
  Against CTDirect, all four schemes and both orderings are tested on **representative
  problems** (`common/representative.jl`): the fewest that have every property the generic code
  treats differently (cost, free times, scalar or vector state, control and variable, box,
  path and boundary constraints), computed from the features, never named
  (`test_equivalence`). The solution built from a JuMP model and its interpolations are
  tested on the same problems (`test_solution`).
- **In the cron, the NLP of every problem** (`cron/comparison/`, Friday): the JuMP NLP against
  CTDirect's, for the trapezoidal rule and the interleaved ordering. The discretization of
  CTDirect is compiled for each problem (about a minute each), which a pull request does not
  afford. No solver is run: the NLPs are built and evaluated, and compared to `1e-10`
  (objective, gradient, constraints, Jacobian, Hessian). Unlike the convergence reports it is
  a test: it does not depend on the platform, so a difference fails the run and appears in the
  `cron-failure` issue of the scope `comparison`.
- **Not compared**: the solutions found by two solvers. After a solve, two modelings are two
  optimization paths, and a problem with several local solutions ends on one or the other
  depending on the platform; convergence is reported, never tested. The one exception is
  `beam`, solved by JuMP and by CTDirect on the same small NLP in `test_solution`, which
  checks the solution built from a JuMP model, costate signs included (#326).
- **The modelings are independent** (#435) but for the definition of the problems
  (parameters, initial guess, description): each has its configurations
  (`CONFIGS.<modeling>`), its default grid (`grid_size_data(problem, backend)`: the grid of
  the problem, coarser for ModelingToolkit, or the entry of the modeling in `:grid_sizes`)
  and its reference objectives, computed from its own solves (`[<modeling>.<scheme>]` in
  `ext/MetaData/references/`, #474). The gap of a solve in the reports is to the reference of
  its modeling; the problem pages show how close the modelings are, computed when they are
  built. Not tested either: the
  Exa modeler against ADNLP and the NLP of the scalarized model, which are properties of
  OptimalControl.

How to read a failure: a failure on one problem is an error in the modeling of that problem; a
failure on the representative problems or in `suite/JuMP/test_build` is an error of the generic
transcription; a failure in the cron is a difference between the JuMP NLP and CTDirect's.

**What goes when the JuMP discretization leaves this package**: `suite/JuMP/test_build`,
`test_tableaux`, `test_equivalence`, `common/equivalence.jl`, `common/representative.jl` and the
cron `comparison`. They test code that this package writes; their files say so.

The modelings that return a `Problem` (`OptimalControl`, `OptimalControlScalarized`,
`OptimalControlModels`, `ModelingToolkit`) share their tests: `common/modeling_tests.jl` holds `test_problem`,
`test_smoke` and `test_convergence`, parameterized by the backend and by an adapter, the
solves of the modeling (`common/optimalcontrol_tests.jl` for the two OptimalControl modelings,
`common/modelingtoolkit_tests.jl` for ModelingToolkit), and each test file is a wrapper that
gives its backend.

## Configurations

`common/configs.jl` is the single matrix of configurations: solver options, the grid and
iterations of the smoke solves, the grid of the comparison, and the configurations to solve
with per modeling. A test loops over
`Main.TestConfigs.CONFIGS.<modeling>`; it never writes solver options itself.

## Continuous integration

The CI runs on a pull request only with a runner label. It then tests **what the pull
request changes** (#405), and the scope labels only **add** to it:

| Labels | Effect |
| --- | --- |
| `run ci kkt-runner`, `run ci occidata-runner` | run the GPU tests (environment `GPU`, see below) on this self-hosted runner |
| `run ci github-runner` | run the CI on GitHub runners (Ubuntu and Julia 1.13 only for now; Julia 1.10, macOS and Windows come back at the end of #310, see #344) |
| `test <environment> backend`, `test comparison` | add these environments, with the problems of the automatic scope (every problem if it has none) |
| `test all problems` | every problem, in the environments of the automatic scope and of the labels |
| `test everything` | every environment (except the opt-in ones) and every problem |
| `test convergence` | add the convergence report (argument `convergence`): the convergence tests of the selected environments run after the others, and report without failing |

Adding or removing a label reruns the CI when a runner label is set. `core` always runs.
A label starts its own run through `Labels.yml` (CTActions
[label dispatch](https://github.com/control-toolbox/CTActions/blob/main/docs/workflows/label-dispatch.md)):
the run is in the Actions tab and as a commit status of the pull request (`CI / github`), not in
its Checks tab.

**When to add `test convergence`.** When the pull request can change what a solve returns
(a model, an initial guess, a solver option, a scheme), or changes code that only the
convergence tests run: `test/cron/`, the `outcome` and `settings` of the solve modules,
`TestStatus.result!`. The smoke solves of the default run call `solve` but none of these.
The label solves every selected problem on its default grid, as the crons do, one
environment after another: on a pull request that touches a shared file (every problem), it
adds about the time of the three convergence crons, some 35 minutes (#412). No label runs
`robustness/`: run it locally (`test_args=["<environment>", "robustness", "problem=…"]`) and
paste the output in the pull request.

**The automatic scope.** Each changed file gives environments and problems, and the run is
their union (one product, environments × problems: a little more than needed when several
modelings change different problems). The rules are read from the repository:

| Changed file | Environments | Problems |
| --- | --- | --- |
| `ext/<M>Models/<p>.jl`, a problem of a modeling | `M`, `comparison` | `p` |
| another file of `ext/<M>Models/` (e.g. `schemes/`) | `M`, `comparison` | all |
| `ext/<E>.jl`, an extension | those whose `Project.toml` holds its triggers | all |
| a file of `ext/MetaData/` named after a problem (metadata, description) | all | `p` |
| `test/suite/<env>/**` | `env` (none for `core` and the opt-in ones) | all |
| `test/common/<f>.jl` | those whose tests include it, directly or not; all if `test/runtests.jl` names it | all |
| `test/cron/**`, `test/robustness/**`, `tools/**`, `docs/**`, Markdown outside `ext/` | none: `core` only | — |
| anything else (`src/`, `Project.toml`, `test/runtests.jl`, workflows...) | all | all |

A removed or renamed file, an unreadable or truncated file list, no file, a release pull
request, or an event other than a pull request run everything: narrowing only happens on
positive evidence. The opt-in environments (`OPT_IN` in `runtests.jl`) never enter the
automatic scope; their label adds them. The decision, file by file, is in the job summary
of the `scope` job. It is made by `tools/ci/scope.py`, tested by
`python3 -m unittest discover -s tools/ci/test -p 'test_*.py'`.

`problem=` also narrows `core`: checks that loop over problems run for the selected
problems only, while the repository-wide checks (files, metadata schema) are unaffected.
An edited draft problem runs as draft: it cannot fail the run. Coverage is unaffected —
`Coverage.yml` runs on pushes to `main` and tags, never on a narrowed pull request. The
cron ignores labels and problem scoping.

## GPU tests

The environment `GPU` (`test/suite/GPU/`) solves every problem of the OptimalControl and
OptimalControlScalarized modelings with Exa and MadNLP on the GPU (`GPU_CONFIGS` in
`common/configs.jl`, small grid), written once in `common/gpu_tests.jl`; the two files of the
environment are wrappers. It is opt-in, like `ModelingToolkit`: `CUDA`, `CUDSS` and
`MadNLPGPU` are heavy and useless on a CPU runner. Run it with
`Pkg.test(; test_args=["GPU"])`, or with the labels above on a pull request; on a push to
`main` a single GPU run goes to `kkt`, or `occidata` if `kkt` is offline.

The capabilities are read from `Main.TestCapabilities` (`common/capabilities.jl`), never
asked to CUDA in a test file (`TST6`): without a functional device the solves are reported
as skipped (`Broken` in the summary); on a runner named `kkt` or `occidata`, a missing
device fails `test_contract`.

## ModelingToolkit tests

The environment `ModelingToolkit` (`test/suite/ModelingToolkit/`) solves the problems written
with ModelingToolkit.jl by direct single shooting with Corleone.jl and Ipopt
(`CONFIGS.ModelingToolkit` in `common/configs.jl`, `common/solve_modelingtoolkit.jl`): the
controls are piecewise constant on the grid, started from the initial guess of the problem,
and the path constraints are imposed at its nodes. As in the examples of Corleone, the grid
is coarse (`grid_size_data(problem, ModelingToolkitBackend())`, at most
`MODELING_TOOLKIT_GRID_SIZE` = 50 steps: one integration per control interval) and the
Hessian is a quasi-Newton one (`hessian_approximation = "limited-memory"`): the exact one,
by ForwardDiff through every integration, is dense and costly (#435). The convergence test
compiles on the smoke grid first (the `warmup` of the adapter), then times the solve. It is opt-in, for its heavy dependencies
(`Pkg.test(; test_args=["ModelingToolkit"])`, or the label `test ModelingToolkit backend`).

It follows the three kinds of tests. Its model equivalence is `suite/ModelingToolkit/test_modelings`:
the `System` of every problem is read as the data of a JuMP problem
(`common/continuous_modelingtoolkit.jl`) and compared with the OptimalControl model by
`Continuous.compare`, as `suite/comparison/test_modelings` does for JuMP. It runs in this
environment, which therefore loads OptimalControl too, so that the `comparison` environment
stays free of ModelingToolkit. Its convergence report (`cron/ModelingToolkit`, weekly, a rotation with a budget, #435) gives
the gap to the reference objective of ModelingToolkit for the single shooting
(`[ModelingToolkit.shooting_single]`, #474), else to the objective of the analytic solution,
when the problem has one; `violation` is the largest violation of the constraints of the NLP
solved. The costates are not computed by Corleone and are left empty.

## Adding a test

1. Pick the group: `core` for what needs no extension, the modeling environment for one
   modeling, `comparison` for several; `suite/` if it is fast, `cron/` if it solves on
   the default grid.
2. Create `test_<name>.jl` following rule `TST1` of ct-conventions: a module, qualified
   imports, one entry function `test_<name>()`, redefined at top level:

   ```julia
   module TestName

   using Test: Test
   using OptimalControlProblems: OptimalControlProblems

   const VERBOSE = isdefined(Main, :TestOptions) ? Main.TestOptions.VERBOSE : true
   const SHOWTIMING = isdefined(Main, :TestOptions) ? Main.TestOptions.SHOWTIMING : true

   function test_name()
       Test.@testset "what is tested" verbose = VERBOSE showtiming = SHOWTIMING begin
           Main.TestStatus.for_each_problem("name", OptimalControlProblems.JuMPBackend()) do problem
               # build, solve, check with Test.@test
           end
       end
   end

   end # module TestName

   test_name() = TestName.test_name()
   ```

3. Never write a problem name: loop over the catalogue (a consistency test of `core`
   fails on a problem name written in `src/`, `test/` or an extension file). A fact about
   one problem goes into its metadata.
4. Every check you add must be shown to fail on a deliberately broken case.

## Adding an environment

Add `suite/<name>/Project.toml` (and `cron/<name>/` if needed): it is discovered. Add
its scope label `test <name> backend` to the repository, and its name to `OPT_IN` in
`runtests.jl` if it must run only when named.
