```@meta
Draft = true
```

# [Solve with ModelingToolkit](@id solve-modelingtoolkit)

A ModelingToolkit problem is continuous: `model(pb)` is a
[ModelingToolkit.jl](https://docs.sciml.ai/ModelingToolkit/stable/) `System`, with its
dynamics, its costs and its constraints, and `initial_guess(pb)` its initial guess. Nothing is
discretized yet. The collection solves it by **direct single shooting** with
[Corleone.jl](https://sciml.github.io/Corleone.jl/dev/): the controls are piecewise constant on a
grid, the dynamics is integrated by an ODE solver, and the parameters of the controls are
optimized by Ipopt, through [Optimization.jl](https://docs.sciml.ai/Optimization/stable/).

```@example mtk
using ModelingToolkit, OptimalControlProblems
using Corleone, ComponentArrays
using Optimization, OptimizationMOI, Ipopt
using OrdinaryDiffEqTsit5
```

`ComponentArrays` is needed: Corleone uses it to pack the parameters of the problem into the
vector the solver optimizes.

## Get the problem

We take the [Van der Pol oscillator](@ref description-vanderpol): a Lagrange cost, a fixed
final time, no path constraint.

```@example mtk
pb = vanderpol(ModelingToolkitBackend())
sys = model(pb)
```

```@example mtk
initial_guess(pb)
```

## Build the shooting problem

The controls are the inputs of the `System`. Each one is constant on each interval of the grid,
and starts from the initial guess of the problem. The grid is the default grid of the
ModelingToolkit modeling, coarser than the one of the other modelings: a shooting method
integrates the dynamics on every interval at every iteration.

```@example mtk
params = metadata(pb)[:parameters]
t0, tf = float(params.t0), float(params.tf)
N = grid_size_data(:vanderpol, ModelingToolkitBackend())
grid = range(t0, tf; length=N)

controls = filter(ModelingToolkit.isinput, ModelingToolkit.unknowns(sys))
u0 = initial_guess(pb).control           # a number here: one control
inits = [u => u0 for u in controls]
switches = [u => collect(grid[1:(end - 1)]) for u in controls]

dynamic = Corleone.CorleoneDynamicOptProblem(
    sys, inits, switches...; algorithm=Tsit5(), tspan=(t0, tf)
)
problem = OptimizationProblem(dynamic, Optimization.AutoForwardDiff())
nothing # hide
```

## Solve it

The Hessian is approximated by L-BFGS (`hessian_approximation="limited-memory"`), as in the
examples of Corleone: the exact one, by automatic differentiation through the integration of
every interval, is dense and costly.

```@example mtk
result = solve(
    problem, Ipopt.Optimizer();
    tol=1e-8, mu_strategy="adaptive",
    hessian_approximation="limited-memory",
    print_level=0, sb="yes",
)
result.retcode, result.objective
```

## Check the result

Each modeling has its own reference objective, computed from its own solves on its own grid.
The one of ModelingToolkit is for single shooting on its default grid:

```@example mtk
reference = OptimalControlProblems.reference_objective(:vanderpol, ModelingToolkitBackend())
```

```@example mtk
@assert abs(result.objective - reference) / abs(reference) < 1e-6 # hide
abs(result.objective - reference) / abs(reference)
```

The [problem page](@ref description-vanderpol) draws the trajectory of this solve, published by
the ModelingToolkit cron, next to those of the other modelings.

## Path constraints and a free final time

Two features of a problem need more than the example above. The tests of the collection handle
both, in
[`test/common/solve_modelingtoolkit.jl`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/test/common/solve_modelingtoolkit.jl):

- **A path constraint**, a constraint on the state at every time, such as ``x_1(t) \le 0.1``:
  Corleone evaluates the constraints at given times, so the constraint is imposed at each node
  of the grid.
- **A free final time**: Corleone integrates on a fixed horizon. The problem is then written in
  the reduced time ``s = (t - t_0)/(t_f - t_0) \in [0, 1]``, and ``t_f`` is a parameter of the
  `System` that is optimized, started from the initial guess.

The initial value of a state may also be free (`tunable = true`): it is then optimized too,
started from the initial guess of the state.

`OptimalControlProblems.features(:p)` says which of these a problem has (see
[Get a problem](@ref get-problem)). The collection uses single shooting only; Corleone also
does multiple and multi-stage shooting: see the
[Corleone documentation](https://sciml.github.io/Corleone.jl/dev/).
