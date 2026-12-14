# The OptimalControlModels model of a problem as the continuous data `Continuous.compare`
# reads (#441): the fields of the JuMP `ProblemData` (times, dynamics, Lagrange integrand,
# cost, path and boundary constraints, bounds), as functions of the point. Used by
# `suite/OptimalControlModels/test_modelings`, which compares the model of every problem with
# the OptimalControl one, as `suite/comparison/test_modelings` does for JuMP.
module ContinuousOptimalControlModels

using OptimalControlModels: OptimalControlModels

const OCM = OptimalControlModels

"""The argument `x` of dimension `n` as a function of a model takes it: nothing when there is
none, a scalar in dimension 1."""
argument(x, n) =
    if n == 0
        nothing
    elseif n == 1
        only(x)
    else
        x
    end

"""The value of the function in place `f!` with `n` rows, at the arguments `args`."""
function value(f!, n, args...)
    r = zeros(n)
    f!(r, args...)
    return r
end

"""The rows of the block `block` of nonlinear constraints: `(lower bound, function, upper
bound)`, `call(f!, args...)` being the value of the block at a point."""
function constraints(block, call)
    f! = OCM.block_function(block)
    lower, upper = OCM.lower_bounds(block), OCM.upper_bounds(block)
    return [
        (lower[i], (args...) -> call(f!, length(lower), args...)[i], upper[i]) for
        i in eachindex(lower, upper)
    ]
end

"""The bounds `(lower, upper)` of each of the `n` components, `nothing` where the box
constraints `block` have none."""
function bounds(block, n)
    lower, upper = Vector{Any}(nothing, n), Vector{Any}(nothing, n)
    for (i, l, u) in
        zip(OCM.component_indices(block), OCM.lower_bounds(block), OCM.upper_bounds(block))
        lower[i], upper[i] = l, u
    end
    return [(lower=lower[i], upper=upper[i]) for i in 1:n]
end

"""The data of the model `ocp`, to be given to `Continuous.compare`."""
function problem_data(ocp)
    n, m, q = OCM.state_dimension(ocp),
    OCM.control_dimension(ocp),
    OCM.variable_dimension(ocp)
    X(x) = argument(x, n)
    U(u) = argument(u, m)
    V(v) = argument(v, q)
    sign = OCM.criterion(ocp) === :min ? 1.0 : -1.0
    f! = OCM.dynamics(ocp)
    g = OCM.has_mayer_cost(ocp) ? OCM.mayer(ocp) : (x0, xf, v) -> 0.0
    L = OCM.has_lagrange_cost(ocp) ? OCM.lagrange(ocp) : nothing
    return (
        times=v -> (OCM.initial_time(ocp, V(v)), OCM.final_time(ocp, V(v))),
        dynamics=(x, u, v, t) -> value(f!, n, t, X(x), U(u), V(v)),
        lagrange=isnothing(L) ? nothing : (x, u, v, t) -> L(t, X(x), U(u), V(v)),
        cost=(I, x0, xf, v) -> sign * (g(X(x0), X(xf), V(v)) + I),
        path=constraints(
            OCM.path_constraints_nl(ocp),
            (c!, k, x, u, v, t) -> value(c!, k, t, X(x), U(u), V(v)),
        ),
        boundary=constraints(
            OCM.boundary_constraints_nl(ocp),
            (c!, k, x0, xf, v) -> value(c!, k, X(x0), X(xf), V(v)),
        ),
        state=bounds(OCM.state_constraints_box(ocp), n),
        control=bounds(OCM.control_constraints_box(ocp), m),
        variable=bounds(OCM.variable_constraints_box(ocp), q),
    )
end

end # module ContinuousOptimalControlModels
