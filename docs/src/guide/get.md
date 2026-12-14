# [Get a problem](@id get-problem)

How to choose problems, build one in a modeling, change its parameters, and read its metadata
without building it.

```@example get
using OptimalControl, JuMP, OptimalControlProblems
```

## Choose the problems

```@repl get
problems(OptimalControlBackend())
```

`problems(backend)` lists the problems valid in that modeling, and
`problems(backend1, backend2)` those valid in both. The keyword `status` (`:valid`, `:draft` or
`:all`) selects by status. Every list is computed from the files of the package, so it is
always up to date.

## Build a problem

A problem is a function of the modeling backend. Each modeling returns the most abstract object
it can represent, and takes at retrieval only what it needs to build it:

| Modeling | Returns | Keywords |
| :--- | :--- | :--- |
| OptimalControl, scalarized OptimalControl | a [`Problem`](@ref OptimalControlProblems.Problems.Problem): the continuous problem and its initial guess | `parameters`, `init` |
| OptimalControlModels | a [`Problem`](@ref OptimalControlProblems.Problems.Problem): the continuous problem as an `OptimalControlModels.Model`, and its initial guess (see [below](@ref get-ocm)) | `parameters`, `init` |
| JuMP | a `JuMP.Model`, already discretized | `grid_size`, `scheme`, `ordering`, `parameters`, `init`, and the arguments of `JuMP.Model` |
| ModelingToolkit | a [`Problem`](@ref OptimalControlProblems.Problems.Problem): the continuous problem as a `ModelingToolkit.System`, and its initial guess (see [Solve with ModelingToolkit](@ref solve-modelingtoolkit)) | `parameters`, `init` |

```@repl get
pb = chain(OptimalControlBackend())
nlp = chain(JuMPBackend(); grid_size=50);
num_variables(nlp)
```

## [A model of OptimalControlModels](@id get-ocm)

`OptimalControlModelsBackend` gives the problems as models of OptimalControlModels.jl, to read
the problem (its dimensions, dynamics, costs, constraints and bounds) without discretizing or
solving it. The collection is the one of OptimalControl, with the same statuses: the problems are
read from the same files.

OptimalControlModels exports `state`, `model`, `state_dimension` and other names that this
package, and OptimalControl, export with another meaning. Load it with `import`, and write its
functions qualified:

```@repl get
import OptimalControlModels as OCM
pb = chain(OptimalControlModelsBackend())
ocp = model(pb);
OCM.state_dimension(ocp), OCM.criterion(ocp)
dx = zeros(3);
OCM.dynamics(ocp)(dx, 0.0, [1.0, 2.0, 3.0], 0.5, nothing);
dx
```

A state, a control or a variable of dimension 1 is a scalar in these functions, and an absent one
is `nothing`.

## Change the parameters

The default parameters are in the metadata; `parameters` replaces some of them, the others keep
their default value.

```@repl get
parameters_data(:beam)
pb = beam(OptimalControlBackend(); parameters=(x₁_u=0.2,));
metadata(pb)[:parameters]
```

The [problem page](@ref description-beam) of each problem lists its parameters.

## Read the metadata

| Function | Returns |
| :--- | :--- |
| `problem_metadata(:p)` | every metadata field, without building the problem |
| `metadata(pb)` | the metadata of a built `Problem`, with the parameters it was built with |
| `grid_size_data(:p, backend)` | the default number of steps in the modeling of `backend` |
| `parameters_data(:p)` | the default parameters |
| `OptimalControlProblems.initial_guess_data(:p)` | the shared initial guess (see [Initial guess](@ref initial-guess)) |
| `OptimalControlProblems.reference_objective(:p, backend; grid_size, scheme)` | the reference objective of the discretized problem in the modeling of `backend`, or `nothing` |
| `OptimalControlProblems.reference_solution_data(:p)` | the analytic solution of the continuous problem, when known |
| `OptimalControlProblems.features(:p)` | dimensions, kind of cost, free times, constraints |
| `OptimalControlProblems.status(:p)` | the status in each modeling |

```@repl get
OptimalControlProblems.features(:chain)
```
