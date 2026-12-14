# Documentation adapters: what the documentation needs to know about each modeling. One entry
# per modeling of `OptimalControlProblems.Modelings.MODELING_SPECS`, the single place where a modeling is
# named; the page generators loop over the modelings and never name one.
#
# - `title`: display name;
# - `summary`: one sentence, shown on the Installation page and on the problem pages;
# - `packages`: what to load besides OptimalControlProblems to get and solve a problem (to get it
#   only, when the modeling is not solved);
# - `snippet(problem, grid_size)`: the short code to get and solve `problem`;
# - `model_start`: the first line of the model in a problem file of this modeling, whose block
#   is shown on the problem pages (see `model_excerpt`);
# - `checked_against`: the modeling whose NLP this one is checked equal to on every pull request
#   (`test/suite/comparison/test_equivalence.jl`), or `nothing`;
# - `solved`: whether the crons solve the problems in this modeling: the results and solutions are
#   shown only then.

using OptimalControlProblems: OptimalControlProblems

const ADAPTERS = Dict{Symbol,NamedTuple}(
    :OptimalControl => (
        title="OptimalControl",
        summary="The continuous problem, written with the `@def` syntax of OptimalControl.jl, \
            discretized and solved by `OptimalControl.solve`.",
        packages=["OptimalControl", "NLPModelsIpopt"],
        snippet=(problem, grid_size) -> """
            using OptimalControl, OptimalControlProblems
            using NLPModelsIpopt

            pb = $(problem)(OptimalControlBackend())
            sol = solve(
                model(pb), :collocation, :adnlp, :ipopt;
                init=initial_guess(pb),
                grid_size=$(grid_size),
                scheme=:trapeze,
            )
            objective(sol)""",
        model_start=r"^\s*ocp = @def begin",
        checked_against=nothing,
        solved=true,
    ),
    :OptimalControlScalarized => (
        title="OptimalControl, scalarized",
        summary="The same continuous problem, written with scalar components only, as needed \
            by the ExaModels modeler on CPU and GPU.",
        packages=["OptimalControl", "MadNLP"],
        snippet=(problem, grid_size) -> """
            using OptimalControl, OptimalControlProblems
            using MadNLP

            pb = $(problem)(OptimalControlScalarizedBackend())
            sol = solve(
                model(pb), :collocation, :exa, :madnlp;
                init=initial_guess(pb),
                grid_size=$(grid_size),
                scheme=:trapeze,
            )
            objective(sol)""",
        model_start=r"^\s*ocp = @def begin",
        checked_against=:OptimalControl,
        solved=true,
    ),
    # compared with OptimalControl at the continuous level, in its own test environment
    # (`suite/OptimalControlModels/test_modelings`): there is no NLP to check
    :OptimalControlModels => (
        title="OptimalControlModels",
        summary="The continuous problem as a model of OptimalControlModels.jl, read from the \
            same file as the OptimalControl one: a description of the problem, whose functions \
            are at hand. It is not discretized nor solved here.",
        packages=["OptimalControlModels"],
        snippet=(problem, grid_size) -> """
            using OptimalControlProblems
            import OptimalControlModels as OCM # both packages export `state`, `model`…

            pb = $(problem)(OptimalControlModelsBackend())
            ocp = model(pb)          # an OptimalControlModels.Model
            init = initial_guess(pb) # the initial guess of the problem
            OCM.state_dimension(ocp)
            f! = OCM.dynamics(ocp)   # f!(dx, t, x, u, v)""",
        model_start=r"^\s*ocp = @def begin",
        checked_against=nothing,
        solved=false,
    ),
    :JuMP => (
        title="JuMP",
        summary="A JuMP model, already discretized: the scheme and the grid are chosen when \
            the problem is built.",
        packages=["JuMP", "Ipopt"],
        snippet=(problem, grid_size) -> """
            using JuMP, Ipopt, OptimalControlProblems

            nlp = $(problem)(
                JuMPBackend();
                grid_size=$(grid_size),
                scheme=:trapeze,
            )
            set_optimizer(nlp, Ipopt.Optimizer)
            optimize!(nlp)
            objective_value(nlp)""",
        model_start=r"^\s*data = ProblemData\(",
        checked_against=:OptimalControl,
        solved=true,
    ),
    :ModelingToolkit => (
        title="ModelingToolkit",
        summary="The continuous problem, written as a ModelingToolkit.jl `System` with its \
            costs and constraints. It is solved by direct single shooting with Corleone.jl: \
            the controls are piecewise constant and the state path constraints are imposed at the \
            nodes of the grid; these choices are not part of the model, so the snippet stops at \
            the model; the guide page \"Solve with ModelingToolkit\" shows a solve.",
        packages=[
            "ModelingToolkit",
            "Corleone",
            "ComponentArrays",
            "Optimization",
            "OptimizationMOI",
            "OrdinaryDiffEqTsit5",
            "Ipopt",
        ],
        snippet=(problem, grid_size) -> """
            using ModelingToolkit, OptimalControlProblems

            pb = $(problem)(ModelingToolkitBackend())
            sys = model(pb)          # a ModelingToolkit.System
            init = initial_guess(pb) # the initial guess of the problem""",
        model_start=r"^\s*ModelingToolkit\.@named sys = ModelingToolkit\.System\(",
        # compared with OptimalControl at the continuous level, in the opt-in ModelingToolkit
        # environment only (`suite/ModelingToolkit/test_modelings`): not on every pull request
        checked_against=nothing,
        solved=true,
    ),
)

# A modeling without an adapter would be missing from every page: fail the build instead.
for spec in OptimalControlProblems.Modelings.MODELING_SPECS
    haskey(ADAPTERS, spec.name) ||
        error("No documentation adapter for the modeling $(spec.name) in docs/modelings.jl")
end

"""The modelings, in the order of the modeling table, as `(spec, adapter)` pairs."""
function modelings()
    return [
        (spec, ADAPTERS[spec.name]) for
        spec in OptimalControlProblems.Modelings.MODELING_SPECS
    ]
end

"""The modelings in which `problem` exists, whatever its status there."""
function modelings(problem::Symbol)
    return [
        (spec, adapter) for (spec, adapter) in modelings() if
        problem in OptimalControlProblems.problems(spec.backend(); status=:all)
    ]
end

"""Path of the file of `problem` in the modeling `spec`, relative to the repository root."""
problem_file(problem::Symbol, spec) = joinpath("ext", spec.directory, "$(problem).jl")

"""
The block of the model in the file `text`: from the line matching `start` to the first next
line at the same indentation that closes it (`end` or `)`), dedented. The whole file when the
start line is not found.
"""
function model_excerpt(text::AbstractString, start::Regex)
    lines = split(text, '\n')
    first = findfirst(l -> occursin(start, l), lines)
    isnothing(first) && return strip(text)
    indent = length(lines[first]) - length(lstrip(lines[first]))
    last = findnext(eachindex(lines), first + 1) do i
        l = lines[i]
        isempty(strip(l)) && return false
        return length(l) - length(lstrip(l)) == indent && startswith(lstrip(l), r"end|\)")
    end
    block = lines[first:something(last, length(lines))]
    pad = " "^indent
    return join((startswith(l, pad) ? l[(indent + 1):end] : lstrip(l) for l in block), '\n')
end
