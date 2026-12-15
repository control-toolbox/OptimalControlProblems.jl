# [Migrating from 0.5](@id migration)

The breaking changes since 0.5, with how to update your code. The full list is in
[`BREAKING.md`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/BREAKING.md).

## An OptimalControl problem is the continuous problem

A problem of the OptimalControl modelings returns a [`Problem`](@ref OptimalControlProblems.Problems.Problem):
the continuous model and its initial guess. It no longer discretizes, and no longer takes a
description or `grid_size`: the discretization, the modeler and the solver are chosen in
`solve`.

```julia
docp = beam(OptimalControlBackend(), :adnlp; grid_size=500)        # [!code --]
nlp = nlp_model(docp)                                              # [!code --]
pb = beam(OptimalControlBackend())                                 # [!code ++]
sol = solve(model(pb), :collocation, :adnlp, :ipopt;               # [!code ++]
            init=initial_guess(pb), grid_size=500,                 # [!code ++]
            scheme=:trapeze)                                       # [!code ++]
```

`scheme=:trapeze` gives the discretization of 0.5; the default of `solve` is `:midpoint`.

## `metadata(:problem)` is `problem_metadata(:problem)`

`metadata` is now the function OptimalControl reexports; on a built problem it gives the
metadata of that problem.

```julia
metadata(:beam)[:grid_size]                                        # [!code --]
problem_metadata(:beam)[:grid_size]                                # [!code ++]
metadata(beam(OptimalControlBackend()))[:grid_size]                # [!code ++]
```

## The grid and the references depend on the modeling

The modelings are independent: each has its default grid (the grid of the problem, coarser
for ModelingToolkit, solved by shooting) and its reference objectives, computed from its own
solves. The functions take the backend.

```julia
grid_size_data(:beam)                                              # [!code --]
grid_size_data(:beam, OptimalControlBackend())                     # [!code ++]
OptimalControlProblems.reference_objective(:beam)                  # [!code --]
OptimalControlProblems.reference_objective(:beam, JuMPBackend())   # [!code ++]
```

`solution_kind`, `references` and `best_reference` take the backend the same way.

## The scalarized problems are a modeling

The scalarized formulation (vector states and controls unrolled into scalar components) is
the modeling `OptimalControlScalarizedBackend`: there is no `<problem>_s` function any more.
Like the other OptimalControl modelings, it returns the continuous problem.

```julia
docp = beam_s(OptimalControlBackend(); grid_size=500)              # [!code --]
pb = beam(OptimalControlScalarizedBackend())                       # [!code ++]
```

## `problems` lists the valid problems, by modeling

`problems()` returns the problems that are `:valid` in at least one modeling, not every
problem of the collection. Give a modeling to list its problems, several for those they have
in common, and `status` (`:valid`, `:draft` or `:all`) to choose.

```julia
problems()                                                         # [!code --]
problems(; status=:all)                                            # [!code ++]
problems(JuMPBackend())                                            # [!code ++]
problems(JuMPBackend(), OptimalControlBackend())                   # [!code ++]
```

## The costate of a JuMP model has the opposite sign

`costate(model)` follows the sign convention of OptimalControl: it is the opposite of the one
of 0.5, for every problem, **without an error**. Its values are placed at the middle of each
step, no longer at its first node.

```julia
p = costate(model)                                                 # [!code --]
p = t -> -costate(model)(t) # for the sign of 0.5                  # [!code ++]
```

In `space_shuttle`, the components of the altitude and of the velocity are also multiplied by
`1e5` and `1e4`: they are those of the scaled states.

## Parameters of three problems

In `space_shuttle`, the bounds of the final time are `tf_l` and `tf_u`, in place of `Δt_min`
and `Δt_max`, which the JuMP model multiplied by the grid size: its solution no longer depends
on the grid in this way. `α_t0`, which was not used, is removed.

```julia
space_shuttle(JuMPBackend(); parameters=(Δt_min=3.5, Δt_max=4.5))  # [!code --]
space_shuttle(JuMPBackend(); parameters=(tf_l=1750.0, tf_u=2250.0)) # [!code ++]
```

In `balanced_field` (`v_min`, `α_min`) and `brachistochrone` (`u_min`, `u_max`), the bounds
given as parameters now have an effect; 0.5 ignored them. The defaults are the values 0.5
used, so the default problems do not change. `v_max` of `balanced_field`, which was not used,
is removed.

A parameter that does not exist is ignored without an error: check the names with
`parameters_data(:space_shuttle)`.

## The contents of a JuMP model

The intermediate expressions (`model[:N]`, `model[:Δt]`, those of the dynamics and of the
cost) are removed; the variables, the dynamics constraints and the accessors remain.

```julia
N = model[:N]                                                      # [!code --]
Δt = value(model[:Δt])                                             # [!code --]
T = time_grid(model)                                               # [!code ++]
N = length(T) - 1                                                  # [!code ++]
Δt = step(T)                                                       # [!code ++]
```

The components of `bryson_denham` are `x₁`, `x₂` and the costates `∂x₁`, `∂x₂`, as in the
other modelings (they were `x1`, `x2`, `p1`, `p2`).

```julia
model[:x1]                                                         # [!code --]
model[:x₁]                                                         # [!code ++]
```

## Errors

Passing `parameters` to a problem that has none throws
`CTBase.Exceptions.PreconditionError`, instead of `CTBase.UnauthorizedCall`. A problem
requested in a modeling whose package is not loaded throws `CTBase.Exceptions.ExtensionError`,
and a problem the modeling does not have throws `CTBase.Exceptions.IncorrectArgument`:
`problems(backend)` lists what it has.

## Accessors

`time_grid`, `state`, `control`, `costate`, `variable`, `objective`, `iterations` and the
`*_components` / `*_dimension` accessors are the functions of CTModels that OptimalControl
reexports: `using OptimalControl, OptimalControlProblems` brings no name conflict, and they
work on JuMP models as on OptimalControl solutions.
