# [Tips](@id tips)

Short answers to what goes wrong most often when using the collection. Each tip names a
symptom, gives the fix in a few lines, shows its effect when it can, and links to the page that
goes further.

```@example tips
using OptimalControl, OptimalControlProblems
using NLPModelsIpopt
nothing # hide
```

## [The objective is not the reference](@id tips-reference)

!!! tip "Solve the discretization of the reference, and compare to the reference of the modeling"
    A reference objective is the objective of a **discretized** problem: for one modeling, one
    scheme and one grid. Give `solve` the scheme and the grid of the reference
    (`scheme=:trapeze`, `grid_size=grid_size_data(:p, backend)`), and compare to the reference
    of the modeling you solved, `reference_objective(:p, backend)`.

The default discretization of `solve` is not the one of the references. On the
[double oscillator](@ref description-double_oscillator):

```@repl tips
pb = double_oscillator(OptimalControlBackend());
reference = OptimalControlProblems.reference_objective(:double_oscillator, OptimalControlBackend());
gap(sol) = abs(objective(sol) - reference) / abs(reference);
sol = solve(model(pb), :collocation, :adnlp, :ipopt; init=initial_guess(pb), display=false);
length(time_grid(sol)) - 1   # the number of steps
gap(sol)
```

```@example tips
@assert gap(sol) > 1e-5 # hide
nothing # hide
```

On the grid and with the scheme of the reference, the gap is at the level of the tolerance of
the solver:

```@repl tips
N = grid_size_data(:double_oscillator, OptimalControlBackend())
sol = solve(
    model(pb), :collocation, :adnlp, :ipopt;
    init=initial_guess(pb), grid_size=N, scheme=:trapeze, display=false,
);
gap(sol)
```

```@example tips
@assert gap(sol) < 1e-6 # hide
nothing # hide
```

Each modeling has its own references, computed from its own solves on its own grid
(ModelingToolkit is solved by shooting, on a coarser grid): do not compare a JuMP solve to the
reference of OptimalControl. See [Compare modelings](@ref compare-modelings).

## [A problem is not available in a modeling](@id tips-missing)

!!! tip "List the problems of the modeling, and read the status of the problem"
    `problems(backend)` lists the problems of a modeling, and
    `OptimalControlProblems.status(:p)` says in which modelings a problem exists, `:valid` or
    `:draft`. A draft is listed with `problems(backend; status=:all)`.

A problem requested in a modeling that does not have it throws
`CTBase.Exceptions.IncorrectArgument`. `moonlander` is not written in ModelingToolkit yet:

```@repl tips
OptimalControlProblems.status(:moonlander)
:moonlander in problems(ModelingToolkitBackend())
```

See [Get a problem](@ref get-problem) and the [Status](@ref problems-status) page.

## [An error asks to load a package](@id tips-extension)

!!! tip "Load the package of the modeling"
    Each modeling is an extension, loaded with its package: `using OptimalControl`,
    `using JuMP` or `using ModelingToolkit`. Without it, building a problem in that modeling
    throws `CTBase.Exceptions.ExtensionError`, which names the package to load.

The [Installation](@ref installation) page lists, for each modeling, the package of the
extension and the packages to solve it.

## [The JuMP costate has the opposite sign](@id tips-costate)

!!! tip "Build the solution with `solution`"
    The costate of a JuMP model is the multiplier of its dynamics constraints. JuMP gives it
    with the opposite sign of OptimalControl (`JuMP.dual`). `solution(nlp, pb)` builds an
    OptimalControl solution from the solved model, with the sign convention of OptimalControl.

The two solutions are then drawn over each other: see [Plot a solution](@ref plot-solution).

## [A ModelingToolkit solve is slow](@id tips-mtk-slow)

!!! tip "Approximate the Hessian, and keep the grid coarse"
    Solved by shooting, a ModelingToolkit problem integrates its dynamics on every interval of
    the grid at every iteration. Give Ipopt `hessian_approximation="limited-memory"`, and keep
    the default grid of the modeling, `grid_size_data(:p, ModelingToolkitBackend())`, at most
    50 steps.

The exact Hessian, by automatic differentiation through every integration, is dense: on a fine
grid it costs minutes and gigabytes. See [Solve with ModelingToolkit](@ref solve-modelingtoolkit).

## [The objective differs on another machine](@id tips-platform)

!!! tip "Compare to the range of the platforms"
    The same configuration does not reach exactly the same objective on every platform:
    processors, systems and GPUs round floating-point operations differently, and a solver
    stops at a point within its tolerance.

Each problem page gives, for each configuration, the platforms it was solved on and, when they
differ, the range of their objectives: a solve on your machine lands in that range, or close to
it. See the [Overview](@ref problems-overview) of the problems.
