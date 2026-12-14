isdefined(Main, :ModelingTests) ||
    include(joinpath(@__DIR__, "..", "..", "common", "modeling_tests.jl"))

module TestProblemOptimalControlModels

using OptimalControlModels: OptimalControlModels # loads the OptimalControlModelsExt extension
using OptimalControlProblems: OptimalControlProblems

# The API of a problem of this modeling; written once in `common/modeling_tests.jl` (#441).
function test_problem()
    return Main.ModelingTests.test_problem(
        OptimalControlProblems.OptimalControlModelsBackend();
        model_type=OptimalControlModels.Model,
    )
end

end # module TestProblemOptimalControlModels

test_problem() = TestProblemOptimalControlModels.test_problem()
