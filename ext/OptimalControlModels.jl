module OptimalControlModels

# the names the model files use everywhere (MOD4): the backends, the parameters, `@def`
using OptimalControlProblems:
    OptimalControlProblems,
    OptimalControlBackend,
    OptimalControlScalarizedBackend,
    parameters_data
using OptimalControl: OptimalControl, @def

# Include only files belonging to this modeling. The file presence is the
# source of truth for availability.
for problem in OptimalControlProblems.problems(OptimalControlBackend(); status=:all)
    include(joinpath("OptimalControlModels", "$(problem).jl"))
end

# Scalarized OptimalControl problems use a distinct backend and directory.
for problem in
    OptimalControlProblems.problems(OptimalControlScalarizedBackend(); status=:all)
    include(joinpath("OptimalControlScalarizedModels", "$(problem).jl"))
end

end
