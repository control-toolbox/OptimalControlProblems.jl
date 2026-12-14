# [Compare modelings](@id compare-modelings)

A problem written in two modelings is two writings of the same mathematical problem. The
collection checks that they are, and compares every solve to the reference objective of its
modeling.

## The same NLP

Discretized the same way, two modelings of a problem must give the **same nonlinear program**:
the same variables, constraints and objective, and the same derivatives, at the initial guess.
On every pull request, the tests build both NLPs and compare them:

```@eval
using Markdown
rows = String[]
for (spec, adapter) in Main.modelings()
    other = adapter.checked_against
    isnothing(other) && continue
    push!(rows, "| $(adapter.title) | $(Main.ADAPTERS[other].title) |")
end
Markdown.parse("""
| Modeling | compared to |
| :--- | :--- |
$(join(rows, "\n"))
""")
```

for every problem valid in both, with the trapezoidal rule, and with every scheme and both
orderings on a few problems chosen to cover every feature (kind of cost, free times, variable,
kind of constraint). See [JuMP schemes](@ref jump-schemes) for the NLP of each scheme.

ModelingToolkit is not discretized the same way (it is solved by shooting), so it has no NLP
to compare: its model is compared with the OptimalControl one at the continuous level (the
dynamics, costs and constraints at points taken around the initial guess), in its own test
environment.

OptimalControlModels has no NLP here either: its problems are read from the same files as the
OptimalControl ones, and the tests check, at the continuous level again, that the two packages
read the same problem in them.

The solutions are not compared: two solves of the same NLP by two solvers, or by the same
solver from two modelings, are two optimization paths, and may stop at two points within the
tolerance, or at two local solutions.

## A reference objective per modeling

The modelings are independent: each has its own solvers, grids and discretizations. Each
problem therefore has reference objectives **per modeling and scheme**, on the default grid of
the modeling: the best objective among the solves of that modeling that converged, in the
convergence and robustness crons. Each solve is shown with its **gap to the reference of its
modeling**, as it is: a gap is reported, never tested.

On each problem page, the **Compare** tab, present when the problem has two modelings or more,
shows:

- which pairs of modelings are checked to give the same NLP;
- the results of each modeling side by side, each against its own reference: number of solves,
  objective, largest gap;
- the references of the modelings against each other, when they share a grid: how close the
  modelings are, computed when the page is built;
- which solution each modeling reached, when the problem has several local solutions.

For example, [Mountain car](@ref description-mountain_car) has two local solutions, and the
Compare tab says which configurations reach which.

## Compare yourself

To compare two modelings, build them the same way, and compare each objective to the
reference of its modeling:

```@example compare
using OptimalControl, JuMP, Ipopt, NLPModelsIpopt, OptimalControlProblems

problem = :beam
N = grid_size_data(problem, OptimalControlBackend())
reference(backend) = OptimalControlProblems.reference_objective(
    problem, backend; grid_size=N, scheme=:trapeze
)

pb = OptimalControlProblems.beam(OptimalControlBackend())
sol = solve(
    model(pb), :collocation, :adnlp, :ipopt;
    init=initial_guess(pb), grid_size=N, scheme=:trapeze, display=false,
)

nlp = OptimalControlProblems.beam(JuMPBackend(); grid_size=N, scheme=:trapeze)
set_optimizer(nlp, Ipopt.Optimizer)
set_silent(nlp)
optimize!(nlp)

gap(J, backend) = abs(J - reference(backend)) / abs(reference(backend))
(
    OptimalControl=gap(objective(sol), OptimalControlBackend()),
    JuMP=gap(objective_value(nlp), JuMPBackend()),
)
```
