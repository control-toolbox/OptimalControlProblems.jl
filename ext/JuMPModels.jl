module JuMPModels

# the names the model files use everywhere (MOD4): the backend, the parameters, the grid
using OptimalControlProblems:
    OptimalControlProblems, JuMPBackend, parameters_data, grid_size_data
using JuMP: JuMP
using CTBase: CTBase
using CTModels: CTModels
using DocStringExtensions: TYPEDEF, TYPEDSIGNATURES

# The schemes, written once for every problem. They live in a subdirectory: every file
# directly under `JuMPModels/` is a problem.
include(joinpath("JuMPModels", "schemes", "data.jl"))
include(joinpath("JuMPModels", "schemes", "tableaux.jl"))
include(joinpath("JuMPModels", "schemes", "build.jl"))

# Include only files belonging to this modeling. The file presence is the
# source of truth for availability.
for problem in OptimalControlProblems.problems(JuMPBackend(); status=:all)
    include(joinpath("JuMPModels", "$(problem).jl"))
end

"""
$(TYPEDSIGNATURES)

Return the list of costate component names stored in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:costate_components`.

# Returns

- `Vector{String}`: The names of the costate components.

# Example

```julia-repl
julia> costate_components(model)
["∂x", "∂v", "∂θ", "∂ω"]
```
"""
costate_components(model::JuMP.GenericModel) = model[:costate_components]

"""
$(TYPEDSIGNATURES)

Return the list of state component names stored in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:state_components`.

# Returns

- `Vector{String}`: The names of the state components.

# Example

```julia-repl
julia> OptimalControlProblems.state_components(model)
["x", "v", "θ", "ω"]
```
"""
CTModels.Models.state_components(model::JuMP.GenericModel) = model[:state_components]

"""
$(TYPEDSIGNATURES)

Return the list of control component names stored in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:control_components`.

# Returns

- `Vector{String}`: The names of the control components.

# Example

```julia-repl
julia> OptimalControlProblems.control_components(model)
["Fex"]
```
"""
function CTModels.Models.control_components(model::JuMP.GenericModel)
    return model[:control_components]
end

"""
$(TYPEDSIGNATURES)

Return the list of additional variable component names stored in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:variable_components`.

# Returns

- `Vector{String}`: The names of the additional variable components.

# Example

```julia-repl
julia> OptimalControlProblems.variable_components(model)
["tf", "ddx"]
```
"""
function CTModels.Models.variable_components(model::JuMP.GenericModel)
    return model[:variable_components]
end

"""
$(TYPEDSIGNATURES)

Return the number of state components in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:state_components`.

# Returns

- `Int`: The number of state components.

# Example

```julia-repl
julia> OptimalControlProblems.state_dimension(model)
4
```
"""
function CTModels.Models.state_dimension(model::JuMP.GenericModel)
    return length(model[:state_components])
end

"""
$(TYPEDSIGNATURES)

Return the number of control components in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:control_components`.

# Returns

- `Int`: The number of control components.

# Example

```julia-repl
julia> OptimalControlProblems.control_dimension(model)
1
```
"""
function CTModels.Models.control_dimension(model::JuMP.GenericModel)
    return length(model[:control_components])
end

"""
$(TYPEDSIGNATURES)

Return the number of additional variable components in a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: A JuMP model that contains the key `:variable_components`.

# Returns

- `Int`: The number of additional variable components.

# Example

```julia-repl
julia> OptimalControlProblems.variable_dimension(model)
2
```
"""
function CTModels.Models.variable_dimension(model::JuMP.GenericModel)
    return length(model[:variable_components])
end

"""
$(TYPEDSIGNATURES)

Compute the discretised time grid for a given optimal control problem solved with JuMP.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Returns

- `t_jp::AbstractVector{Float64}`: A vector of time points spanning from initial time `t0 = 0` to the final time `tf`.

# Example

```julia-repl
julia> tgrid = OptimalControlProblems.time_grid(model)
0.0:0.1:1.0
```
"""
CTModels.Components.time_grid(model::JuMP.GenericModel) = model[:time_grid]()

"""
$(TYPEDSIGNATURES)

Extract and interpolate the state trajectory from a JuMP model of an optimal control problem.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Returns

- `fx::Function`: A function of continuous time returning the interpolated state.  
  If the state is scalar, the function returns a scalar; otherwise, a vector.

# Example

```julia-repl
julia> x = OptimalControlProblems.state(model)
julia> x(0.5)
[0.23, 0.71]
```
"""
function CTModels.Components.state(model::JuMP.GenericModel)

    # time grid
    T = CTModels.Components.time_grid(model)
    N = length(T) - 1

    # get components and dimension
    x_vars = CTModels.Models.state_components(model)
    dim_x = CTModels.Models.state_dimension(model)

    # get state from the model
    X = zeros(N + 1, dim_x)
    for i in 1:dim_x
        X[:, i] = JuMP.value.(model[Symbol(x_vars[i])])
    end

    # interpolate
    N = size(X, 1)
    V = CTBase.Core.matrix2vec(X[:, 1:dim_x], 1)
    x = CTBase.Interpolation.ctinterpolate(T[1:N], V)

    # force scalar output when dimension is 1
    fx = (dim_x == 1) ? deepcopy(t -> x(t)[1]) : deepcopy(t -> x(t))

    return fx
end

"""
$(TYPEDSIGNATURES)

Extract and interpolate the control trajectory from a JuMP model of an optimal control problem.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Returns

- `fu::Function`: A function of continuous time returning the interpolated control.  
  If the control is scalar, the function returns a scalar; otherwise, a vector.

# Example

```julia-repl
julia> u = OptimalControlProblems.control(model)
julia> u(0.25)
0.42
```
"""
function CTModels.Components.control(model::JuMP.GenericModel)

    # time grid and control at its nodes
    T = CTModels.Components.time_grid(model)
    dim_u = CTModels.Models.control_dimension(model)
    U = _control_at_nodes(model, length(T) - 1)

    # interpolate: linear between the nodes for a scheme with final control, steppost
    # (one control per step) otherwise
    V = CTBase.Core.matrix2vec(U[:, 1:dim_u], 1)
    u = if _control_interpolation(model) == :linear
        CTBase.Interpolation.ctinterpolate(T, V)
    else
        CTBase.Interpolation.ctinterpolate_constant(T, V)
    end

    # force scalar output when dimension is 1
    fu = (dim_u == 1) ? deepcopy(t -> u(t)[1]) : deepcopy(t -> u(t))

    return fu
end

"""
$(TYPEDSIGNATURES)

Return the signed multiplier `y = μU - μL` of the constraint `ref` in the convention of
`rules/signs.md` (ct-conventions, SGN1, SGN3): the multiplier `y` of a row `c(x) ∈ S`
satisfies `∇F_min + Jᵀy = 0`, with `F_min` the objective of the equivalent minimization
(`F` for a minimization, `-F` for a maximization).

`JuMP.dual` returns the MOI `ConstraintDual`, a convention fixed by MathOptInterface,
independent of the solver and of the objective sense — it is the one of the equivalent
minimization, `∇F_min - Jᵀy_MOI = 0`. The signed multiplier is hence `-JuMP.dual`, for a
`Min` and a `Max` model alike (SGN1: `min f` and `max -f` have the same multipliers).

See <https://jump.dev/MathOptInterface.jl/stable/background/duality/>.

# Arguments

- `ref`: A JuMP constraint reference.

# Returns

- `Float64`: The signed multiplier `-JuMP.dual(ref)`.
"""
_multiplier(ref) = -JuMP.dual(ref)

"""
$(TYPEDSIGNATURES)

Return the time stamps of the dynamics multipliers: the multiplier of a step
approximates the costate at the middle of the step (the discrete adjoint of the scheme,
CTDirect.jl#640), so the values are stamped at the midpoints `t_i + h_i/2` of the steps,
not at the nodes.

Evaluations outside `[τ_1, τ_N]` return the first / last value (`ctinterpolate`
extrapolates flat), i.e. the multiplier of the first / last step.

# Arguments

- `T`: The node time grid `t_0, …, t_N` (`length(T) == N + 1`).

# Returns

- `Vector{Float64}`: The `N` step midpoints `(T[i] + T[i + 1]) / 2`.
"""
_costate_times(T) = [(T[i] + T[i + 1]) / 2 for i in 1:(length(T) - 1)]

"""
$(TYPEDSIGNATURES)

Interpolate the costate matrix `P` (sampled at step midpoints `_costate_times(T)`)
into a function of continuous time, coercing to scalar when `dim_x == 1`.

# Arguments

- `T`: The node time grid `t_0, …, t_N`.
- `P`: The `N × dim_x` matrix of step multipliers.
- `dim_x::Int`: The state dimension.

# Returns

- `Function`: A function of continuous time returning the interpolated costate (scalar when
  `dim_x == 1`, vector otherwise).
"""
function _interpolate_costate(T, P, dim_x::Int)
    V = CTBase.Core.matrix2vec(P[:, 1:dim_x], 1)
    p = if length(T) == 2
        t -> P[1, 1:dim_x]
    else
        CTBase.Interpolation.ctinterpolate(_costate_times(T), V)
    end
    return (dim_x == 1) ? deepcopy(t -> p(t)[1]) : deepcopy(t -> p(t))
end

"""
$(TYPEDSIGNATURES)

Extract and interpolate the costate trajectory (dual variables associated with states) from a JuMP model of an optimal control problem.

The sign convention is the one of `rules/signs.md` (ct-conventions, SGN1–SGN3): the
duals returned by the solver through `JuMP.dual` (the MOI `ConstraintDual`, independent
of the solver) are negated, see `_multiplier`. The multiplier of a step is stamped at
its midpoint `t_i + h_i/2`, the time it approximates (see `_costate_times`).

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Returns

- `fp::Function`: A function of continuous time returning the interpolated costate.  
  If the costate is scalar, the function returns a scalar; otherwise, a vector.

# Example

```julia-repl
julia> p = OptimalControlProblems.costate(model)
julia> p(0.75)
[-0.12, 0.05]
```
"""
function CTModels.Components.costate(model::JuMP.GenericModel)
    T = CTModels.Components.time_grid(model)
    dim_x = CTModels.Models.state_dimension(model)
    P = _values(model, costate_components(model), _multiplier)
    return _interpolate_costate(T, P, dim_x)
end

"""
$(TYPEDSIGNATURES)

Extract scalar or vector decision variables (such as final time when free) from a JuMP model of an optimal control problem.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Returns

- `var::Union{Float64,Vector{Float64}}`:  
  - `Float64[]` if the problem defines no additional variables.  
  - A scalar if there is one variable.  
  - A vector if multiple variables exist.

# Example

```julia-repl
julia> v = OptimalControlProblems.variable(model)
1.5
```
"""
function CTModels.Components.variable(model::JuMP.GenericModel)

    # get components and dimension
    v_vars = CTModels.Models.variable_components(model)
    dim_v = CTModels.Models.variable_dimension(model)
    if dim_v == 0
        return Float64[]
    end

    # get variable from the model
    v = zeros(dim_v)
    for i in 1:dim_v
        v[i] = JuMP.value.(model[Symbol(v_vars[i])])
    end

    # force scalar output when dimension is 1
    var = (dim_v == 1) ? v[1] : v

    return var
end

"""
$(TYPEDSIGNATURES)

Get the objective value from a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Example

```julia-repl
julia> OptimalControlProblems.objective(model)
1.5
```
"""
function CTModels.Components.objective(model::JuMP.GenericModel)
    return JuMP.objective_value(model)
end

"""
$(TYPEDSIGNATURES)

Get the number of iterations from a JuMP model.

# Arguments

- `model::JuMP.GenericModel`: The JuMP model containing the problem solution.

# Example

```julia-repl
julia> OptimalControlProblems.iterations(model)
20
```
"""
function CTModels.Solutions.iterations(model::JuMP.GenericModel)
    return JuMP.barrier_iterations(model)
end

"""
$(TYPEDSIGNATURES)

Build the `CTModels.Solution` of a solved JuMP model, from the continuous model of `pb`, the
`Problem` of the same problem in OptimalControl. The states and the controls are given at the
nodes of the grid of the model, as CTDirect gives them: with one control per step
(`:euler`, `:euler_implicit`, `:midpoint`) the last control is repeated at the last node
and the control is piecewise constant; with the trapezoidal rule it is interpolated
linearly. The costate is given on the step midpoints of the grid, with the sign convention
of `rules/signs.md` (`-JuMP.dual`, see `costate`) — the same as an
OptimalControl solution (#326).

# Arguments

- `model::JuMP.GenericModel`: A solved JuMP model of the collection.
- `pb::OptimalControlProblems.Problem`: The problem of the same name, for the OptimalControl modelings.

# Throws

- `CTBase.Exceptions.PreconditionError`: If the model has not been solved.
- `CTBase.Exceptions.IncorrectArgument`: If the dimensions of the model and of `pb` differ, or
  if `pb` is a problem of another modeling (ModelingToolkit, OptimalControlModels).

# Example

```julia-repl
julia> using JuMP, Ipopt, OptimalControl, OptimalControlProblems
julia> model = beam(JuMPBackend(); grid_size=100)
julia> set_optimizer(model, Ipopt.Optimizer); optimize!(model)
julia> sol = solution(model, beam(OptimalControlBackend()))
julia> plot(sol)
```
"""
function OptimalControlProblems.solution(
    model::JuMP.GenericModel, pb::OptimalControlProblems.Problem
)
    JuMP.has_values(model) || throw(
        CTBase.Exceptions.PreconditionError(
            "The JuMP model has no solution";
            reason="the model has not been solved (termination status $(JuMP.termination_status(model)))",
            suggestion="call JuMP.optimize! on the model before building its solution",
            context="OptimalControlProblems.solution",
        ),
    )
    ocp = CTModels.Solutions.model(pb)
    ocp isa CTModels.Models.AbstractModel || throw(
        CTBase.Exceptions.IncorrectArgument(
            "a solution is built from the OptimalControl model of the problem";
            got="a Problem of the modeling $(pb.modeling)",
            expected="a Problem of an OptimalControl modeling",
            suggestion="give $(pb.name)(OptimalControlBackend())",
            context="OptimalControlProblems.solution",
        ),
    )
    dims = (
        state=(
            length(CTModels.Models.state_components(model)),
            CTModels.Models.state_dimension(ocp),
        ),
        control=(
            length(CTModels.Models.control_components(model)),
            CTModels.Models.control_dimension(ocp),
        ),
        variable=(
            length(CTModels.Models.variable_components(model)),
            CTModels.Models.variable_dimension(ocp),
        ),
    )
    for (name, (n_jump, n_ocp)) in pairs(dims)
        n_jump == n_ocp || throw(
            CTBase.Exceptions.IncorrectArgument(
                "The JuMP model and the problem differ in the dimension of the $name";
                got="$n_jump in the JuMP model",
                expected="$n_ocp, as in the problem $(pb.name)",
                suggestion="give the Problem of the same problem as the model",
                context="OptimalControlProblems.solution",
            ),
        )
    end

    T = collect(Float64, CTModels.Components.time_grid(model))
    N = length(T) - 1
    X = _values(model, CTModels.Models.state_components(model), JuMP.value)
    U = _control_at_nodes(model, N)
    P = _values(model, costate_components(model), _multiplier)
    v = Float64[
        JuMP.value(model[Symbol(c)]) for c in CTModels.Models.variable_components(model)
    ]

    status = JuMP.termination_status(model)
    iterations = try
        Int(JuMP.barrier_iterations(model))
    catch err
        err isa JuMP.MOI.UnsupportedAttribute || rethrow()
        CTBase.Core.NotProvided
    end
    return CTModels.Solutions.build_solution(
        ocp,
        T,
        T,
        _costate_times(T),
        T,
        X,
        U,
        v,
        P;
        objective=JuMP.objective_value(model),
        iterations=iterations,
        message=JuMP.raw_status(model),
        status=Symbol(lowercase(string(status))),
        successful=status in (JuMP.MOI.OPTIMAL, JuMP.MOI.LOCALLY_SOLVED),
        control_interpolation=_control_interpolation(model),
    )
end

"""
$(TYPEDSIGNATURES)

The control of a solved model at the `N+1` nodes. A scheme without final control has one
control per step: the last one is repeated at the last node, as CTDirect does.

# Arguments
- `model::JuMP.GenericModel`: the solved model.
- `N::Int`: the number of steps.

# Returns
- `Matrix{Float64}`: one row per node, one column per component.
"""
function _control_at_nodes(model::JuMP.GenericModel, N::Int)
    U = _values(model, CTModels.Models.control_components(model), JuMP.value)
    return size(U, 1) == N ? vcat(U, U[end:end, :]) : U
end

"""
$(TYPEDSIGNATURES)

The interpolation of the control between the nodes, for the solution built from the model.

# Arguments
- `model::JuMP.GenericModel`: the model, with its `:scheme`.

# Returns
- `Symbol`: `:linear` for a scheme with a final control, `:constant` (steppost) for one
  control per step.
"""
function _control_interpolation(model::JuMP.GenericModel)
    return has_final_control(tableau(model[:scheme])) ? :linear : :constant
end

"""
$(TYPEDSIGNATURES)

The values of variables or constraints of the model, read by `f`.

# Arguments
- `model::JuMP.GenericModel`: the model.
- `names`: the names of the containers (`"x₁"`, …).
- `f`: what to read of each element (`JuMP.value`, `JuMP.dual`, …).

# Returns
- `Matrix{Float64}`: one column per name, one row per element.
"""
function _values(model::JuMP.GenericModel, names, f)
    return reduce(
        hcat, [Float64[f(x) for x in collect(model[Symbol(name)])] for name in names]
    )
end

end
