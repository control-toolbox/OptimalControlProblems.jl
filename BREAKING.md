# Breaking Changes

This document describes breaking changes in OptimalControlProblems releases.

## [0.6.2] - 2026-12-16

**For a user of 0.5**: the breaking changes are those of this section and of 0.6.0-beta below.
`reference_objective`, `solution_kind`, `references` and `best_reference` did not exist in 0.5:
there is nothing to migrate for them. To find the results of 0.5 with OptimalControl, add
`scheme=:trapeze` to `solve`, whose default is now `:midpoint`.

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

## [0.6.1-beta] - 2026-12-14

## Non-breaking note (0.6.1-beta)

- **`solution(model, pb)` throws an `IncorrectArgument`, no longer a `MethodError`, when `pb` is
  the problem of a modeling other than OptimalControl.** The call failed before and still fails,
  with a message that says what to pass. **No breaking change**; no migration required.

## [0.6.0-beta] - 2026-12-13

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

## [0.5.0] - 2026-03-10 — baseline

Breaking changes from this version onward are tracked here.
