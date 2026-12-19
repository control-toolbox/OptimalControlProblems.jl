# Changelog

All notable changes to OptimalControlProblems will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### ✅ Compatibility

- **OptimalControlModels 0.4** is allowed, besides 0.3.1 and later. Its breaking change
  concerns the multipliers of a solution, which are not used here: the models are the same.

## [0.6.2] - 2026-12-16

### 💥 Breaking Changes

These changes came with 0.6.0-beta and are missing from its entry.

#### The costate of a JuMP model has the opposite sign

- **`costate(model)` of a solved JuMP model is the opposite of the one of 0.5**, for every
  problem: it is `-JuMP.dual`, the sign convention of OptimalControl (#326). Its values are
  placed at the middle of each step, no longer at its first node. In `space_shuttle`, the
  components of the altitude and of the velocity are also multiplied by `1e5` and `1e4`: they
  are those of the scaled states (#396). **No error is thrown: the values change.**
- **Why**: the same problem gives the same costate in JuMP and in OptimalControl.

**Migration**:

```julia
# Before
p = costate(model)

# After, for the sign of 0.5
p = t -> -costate(model)(t)
```

#### Parameters of `space_shuttle`, `balanced_field` and `brachistochrone`

- **`space_shuttle`: `Δt_min` and `Δt_max` are replaced by `tf_l` and `tf_u`**, the bounds of
  the final time, 1500 and 2500 s (#324). The JuMP model used `grid_size * Δt_min` and
  `grid_size * Δt_max`: its solution depended on the grid, and changes on a grid other than the
  default one, 500. `α_t0`, which was not used, is removed.
- **`balanced_field` and `brachistochrone`: the bounds are now read from the parameters.** The
  models of 0.5 had them written in the code, and ignored `v_min` and `α_min`, `u_min` and
  `u_max`. The defaults take the values that were used (`v_min = 1`, `α_min = 0`,
  `u_min = -1.57`, `u_max = 1.57`), so the default problems do not change. New parameters:
  `h_min` and `tf_min`, `tf_l` and `tf_u`. `v_max`, which was not used, is removed.
- **A parameter that does not exist is ignored without an error**, as in 0.5: check the names
  with `parameters_data(problem)`.
- **Why**: a parameter that is listed has an effect, and a problem does not depend on its grid.

**Migration**:

```julia
# Before
space_shuttle(JuMPBackend(); grid_size=500, parameters=(Δt_min=3.5, Δt_max=4.5))

# After
space_shuttle(JuMPBackend(); grid_size=500, parameters=(tf_l=1750.0, tf_u=2250.0))
```

#### The intermediate expressions of a JuMP model are removed

- **`model[:N]`, `model[:Δt]` and the expressions of the dynamics and of the cost
  (`model[:dx₁]`, `model[:dc]`, …) no longer exist.** The variables, the dynamics constraints
  (`model[:∂x₁]`) and the accessors are unchanged. The variables and the constraints are
  ordered node by node; `ordering=:blocks` groups them by kind.
- **Why**: the discretization is written once for every problem and scheme (#368).

**Migration**:

```julia
# Before
N = model[:N]
Δt = value(model[:Δt])

# After
T = time_grid(model)
N = length(T) - 1
Δt = step(T)
```

See [BREAKING.md](BREAKING.md).

### 📚 Documentation

- **Place in control-toolbox**: the README and the home page of the documentation present
  OptimalControlProblems.jl next to OptimalControlModels.jl and OptimalControl.jl, at the same
  level.

### ✅ Compatibility

- **Breaking**: see the `💥 Breaking Changes` subsection above.

## [0.6.1-beta] - 2026-12-14

### ✨ New Features

- **New modeling `OptimalControlModelsBackend`**: the problems as models of
  [OptimalControlModels.jl](https://github.com/control-toolbox/OptimalControlModels.jl)
  (0.3.1 or later), `beam(OptimalControlModelsBackend())`, loaded with that package. It
  describes a problem (dimensions, dynamics, costs, constraints, bounds, initial guess) and is
  not solved here. The collection and the statuses are those of `OptimalControlBackend()`: both
  read the same files, and the tests check that they give the same problem. OptimalControlModels
  and this package export some names with different meanings (`state`, `model`,
  `state_dimension`, …): load it with `import OptimalControlModels as OCM` (#515).

### 🛠 Enhancements

- `solution(model, pb)` says that it needs the OptimalControl problem when it is given the one of
  another modeling, in place of an error of a missing method (#515).

### 🔄 Refactoring

- `double_oscillator`: the functions of the OptimalControl model are defined before it, which is
  the same problem; its recorded results are reported as out of date until the next cron (#515).

### 📚 Documentation

- **Logo**: the rocket is moved along its axis, by 8 % of its length, to be better centred, in
  the logo and in the small version; the planets do not move. The logo and its licence are now
  in the README (#511).

### 📦 Dependencies

- New weak dependency: OptimalControlModels, 0.3.1 or later (#515).

### ✅ Compatibility

- **No breaking changes**: the existing modelings, their names and their problems are unchanged.
  See [BREAKING.md](BREAKING.md).

## [0.6.0-beta] - 2026-12-13

### 💥 Breaking Changes

#### `grid_size_data(problem)` replaced by `grid_size_data(problem, backend)`

- **The grid depends on the modeling**: `grid_size_data(problem, backend)` is the default
  grid of `problem` in the modeling of `backend` (#473); the one-argument form is removed.
  The field `:grid_size` of the metadata is still the grid of the problem, the default of the
  modelings but for ModelingToolkit (coarser, solved by shooting).
- **Why**: the modelings are independent (#435), and a grid without a modeling was the wrong
  one for ModelingToolkit and for any problem with `:grid_sizes`.

**Migration**:

```julia
# Before
N = grid_size_data(:beam)

# After
N = grid_size_data(:beam, OptimalControlBackend())
```

#### The references are by modeling

- **`reference_objective`, `solution_kind`, `references` and `best_reference` take the
  backend**: each modeling has its own reference objectives, computed from its own solves at
  its own default grid (`grid_size_data(problem, backend)`) and discretization (the
  trapezoidal rule, single shooting for ModelingToolkit). The files
  `ext/MetaData/references/<problem>.toml` have one table per modeling and scheme,
  `[JuMP.trapeze]`.
- **Why**: the modelings are independent (#435): different solvers, grids and
  discretizations; a reference shared by every modeling mixed them, and a modeling with its
  own grid (ModelingToolkit) had none.

**Migration**:

```julia
# Before
OptimalControlProblems.reference_objective(:beam)
OptimalControlProblems.solution_kind(:beam, objective; grid_size=500, scheme=:trapeze)

# After
OptimalControlProblems.reference_objective(:beam, OptimalControlBackend())
OptimalControlProblems.solution_kind(
    :beam, JuMPBackend(), objective; grid_size=500, scheme=:trapeze
)
```

#### OptimalControl problems return the continuous problem

- **A problem function of the `OptimalControlBackend` and
  `OptimalControlScalarizedBackend` modelings returns a `Problem`**: the continuous
  model and its initial guess. It no longer discretizes with the trapezoidal rule, and
  no longer takes a description, `grid_size` or keyword arguments for the
  discretization; only `parameters` remains.
- **Why**: OptimalControl v2 removes `direct_transcription`; the scheme, the grid, the
  modeler, the solver and CPU/GPU are chosen in `solve`, as the benchmarks need.

**Migration**:

```julia
# Before
docp = beam(OptimalControlBackend(), :adnlp; grid_size=500)
nlp = nlp_model(docp)

# After
pb = beam(OptimalControlBackend())
sol = solve(model(pb); init=initial_guess(pb), grid_size=500)
```

#### `metadata(:problem)` renamed to `problem_metadata(:problem)`

- **`metadata(::Symbol)` and `metadata()` are removed.** Use `problem_metadata`, or
  `metadata(pb)` on a built `Problem`.
- **Why**: `metadata` is now the function OptimalControl reexports from CTBase; a method
  on `Symbol` would be type piracy, and a function of our own would conflict with it.

**Migration**:

```julia
# Before
metadata(:beam)[:grid_size]

# After
problem_metadata(:beam)[:grid_size]
metadata(beam(OptimalControlBackend()))[:grid_size]
```

#### `CTBase.UnauthorizedCall` replaced by `CTBase.Exceptions.PreconditionError`

- Passing `parameters` to a problem that has none throws
  `CTBase.Exceptions.PreconditionError`: `UnauthorizedCall` does not exist in CTBase 0.30.
- A problem requested in a modeling whose package is not loaded throws
  `CTBase.Exceptions.ExtensionError`, and a problem the modeling does not have throws
  `CTBase.Exceptions.IncorrectArgument` (`problems(backend)` lists what it has).

#### The scalarized problems are a modeling: `<problem>_s` is removed

- **`beam_s(OptimalControlBackend())` no longer exists**: the scalarized formulation (vector
  states and controls unrolled into scalar components) is the modeling
  `OptimalControlScalarizedBackend`, with its own list of problems.
- **Why**: the modelings are independent (#435): each has its own problems, grid and
  references, and the name `<problem>_s` doubled every function of the catalogue.

**Migration**:

```julia
# Before
docp = beam_s(OptimalControlBackend(); grid_size=500)

# After (the problem is then the continuous one, see the item above)
pb = beam(OptimalControlScalarizedBackend())
```

#### `problems()` lists the valid problems, by modeling

- **`problems()` no longer returns every problem of the collection**: it returns the
  problems that are `:valid` in at least one modeling. `problems(backend)` returns those of
  a modeling, `problems(backend1, backend2)` those they have in common, and the keyword
  `status` (`:valid`, `:draft` or `:all`) selects the status.
  The list has 22 problems: `bioreactor`, `cart_pendulum` and `moonlander`, left out of the
  list of 0.5, are now in it, since each is valid in at least one modeling.
- **Why**: each modeling has its own list of problems, and a `:draft` problem is not
  expected to converge (#310).

**Migration**:

```julia
# Before
problems()

# After
problems(; status=:all)            # every problem
problems(JuMPBackend())            # the valid problems of a modeling
```

#### The components of the JuMP model of `bryson_denham` are renamed

- **The state is `x₁`, `x₂` and the costate `∂x₁`, `∂x₂`** (they were `x1`, `x2` and `p1`,
  `p2`), in the variables of the model and in `state_components` and `costate_components`.
- **Why**: the components have the same names in every modeling (#469).

**Migration**:

```julia
# Before
model[:x1]

# After
model[:x₁]
```

#### Shared accessors are the CTModels functions

- `time_grid`, `state`, `control`, `costate`, `variable`, `objective`, `iterations` and
  the `*_components` / `*_dimension` accessors are the functions of CTModels that
  OptimalControl reexports (`objective` and `variable` were ExaModels functions).

See [BREAKING.md](BREAKING.md).

### ✨ New Features

- **Two more modelings**: `ModelingToolkitBackend` (the `ModelingToolkit` extension; a problem
  is solved by shooting with Corleone, #308) and `OptimalControlScalarizedBackend`. Each
  modeling has its own list of problems, `problems(backend)`.
- `OptimalControlProblems.status(problem)` says in which modelings a problem exists and whether
  it is `:valid` or a `:draft`; `OptimalControlProblems.features(problem)` gives its
  dimensions, the kind of cost, fixed or free times and the number of constraints of each kind.
- **JuMP discretization**: the keyword `scheme` (`:trapeze`, `:euler`, `:euler_implicit` or
  `:midpoint`, given by Butcher tableaux) and `ordering` (`:interleaved`, as CTDirect, or
  `:blocks`) of the JuMP problems (#368, #383, #390).
- **Reference objectives and solutions**: `OptimalControlProblems.reference_objective`,
  `solution_kind`, `references` and `best_reference` (by modeling, see above), typed as
  `NumericalReference`, and `analytic_reference` for the problems with an analytic solution
  (`AnalyticReference`) (#375, #379, #409).
- `Problem` type, read with `model`, `initial_guess` and `metadata`, and shown with
  its modeling, status and dimensions.
- `using OptimalControl, OptimalControlProblems` loads without name conflict.
- `solution(model, pb)` builds a `CTModels.Solution` from a solved JuMP model and the
  `Problem` of the same problem: `plot(sol)`, `state(sol)`, `control(sol)`, `costate(sol)`,
  `objective(sol)` and `iterations(sol)` work on it. The JuMP costate uses the sign
  convention of `rules/signs.md` (`-JuMP.dual`, the same as OptimalControl, #326) and is
  stamped at the step midpoints.
- `grid_size_data(problem, backend)`: the default grid of a problem in a modeling, the grid
  of the problem but for ModelingToolkit, solved by shooting on a coarser one (at most 50
  steps); a problem can set it per modeling with the optional metadata field `:grid_sizes`
  (#435).

### 🛠 Enhancements

- The initial guess of a problem is written once, in its metadata (`:init`), and shared by
  every modeling (#395).
- The metadata give the unit and the meaning of every parameter (`:parameter_info`), shown on
  the page of the problem (#461).
- The JuMP model of `space_shuttle` writes its dynamics on the scaled state, as the
  OptimalControl one does (#396).
- Two tools for those who add a problem: the linter `tools/lint/problems.jl` (#467) and the
  skeleton `tools/new/problem.jl` (#468).
- The initial guess of `rocket` is a function of time, independent of the grid.
- `model[:time_grid]` of a JuMP model takes an optional function that gives the value of a
  variable: `model[:time_grid](JuMP.start_value)` is the time grid at the initial guess, before
  any solve, also when a time is free. Without argument it is unchanged.
- A JuMP model keeps the `ProblemData` it was built from in `model[:problem_data]`: the
  continuous functions of the problem (times, dynamics, cost, constraints, bounds), which the
  tests compare with the OptimalControl model without discretizing (#441).
- The tests separate what a problem writes (its modeling, compared with the other modelings
  without discretizing, for every problem) from the discretization, the same for every problem
  (tested once on fake problems, and on a few representative problems against CTDirect): see
  `test/README.md` (#441). A weekly cron, `comparison`, compares the NLP of every problem with
  CTDirect's.
- The ModelingToolkit modeling follows the same tests (#439): its model is compared with the
  OptimalControl one without discretizing, it shares the API, smoke and convergence tests of
  the other modelings, and a weekly cron reports its solves by direct shooting with Corleone,
  started from the initial guess of the problem, with their trajectories for the documentation.
- `vanderpol`, `robbins` and `jackson` are written in the ModelingToolkit modeling too, with a
  Lagrange cost, a Mayer cost, state and control bounds (#439).
- The extension loaded with OptimalControl is named `OptimalControlExt` (it was
  `OptimalControlModels`, the name of a package): `Base.get_extension` takes the new name
  (#505).

### 📚 Documentation

- The documentation is rewritten (VitePress): a page per problem with its modelings and the
  results of the weekly crons, a gallery, a status page and guides per modeling (#307, #311, #314).
- A page on solving with ModelingToolkit and Corleone (#490), a Tips page (#491) and a page
  on the levels of the API (#492).
- ct-conventions pinned at `v0.13.0` and ct-agents at `v0.5.0` in `AGENTS.md`; the `Release` workflow of CTActions is called from `.github/workflows/Release.yml`.
- ct-conventions pinned at `v0.14.0` in `AGENTS.md`.
- ct-conventions pinned at `v0.15.0` in `AGENTS.md`.
- **A logo**, on the site and in the README. It is derived from the Julia logo (© Stefan
  Karpinski) and is under the same licence, CC BY-NC-SA 4.0; the package stays under MIT.

### 📦 Dependencies

- OptimalControl 3 (its beta is in ct-registry), CTModels 0.21, CTBase 0.30 (#484).
- ModelingToolkit 11 is a weak dependency; SHA and TOML are dependencies; OrderedCollections 2
  is accepted.
- CTDirect, ADNLPModels, ExaModels and SolverCore are no longer dependencies.

### ✅ Compatibility

- **Breaking**: see the `💥 Breaking Changes` subsection above.

## [0.5.0] - 2026-03-10 — baseline

This is the reference version. No changelog was maintained before this point;
use `git log` for earlier history. Breaking changes from this version onward
are tracked in [BREAKING.md](BREAKING.md).
