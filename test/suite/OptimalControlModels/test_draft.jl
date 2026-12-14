isdefined(Main, :ModelingTests) ||
    include(joinpath(@__DIR__, "..", "..", "common", "modeling_tests.jl"))

module TestDraftOptimalControlModels

using OptimalControlModels: OptimalControlModels # loads the OptimalControlModelsExt extension
using OptimalControlProblems: OptimalControlProblems

# A draft warns when it is built, a valid problem does not; written once in
# `common/modeling_tests.jl` (#449 T4). Nothing is solved: the adapter is empty.
function test_draft()
    return Main.ModelingTests.test_draft(
        OptimalControlProblems.OptimalControlModelsBackend(), (;)
    )
end

end # module TestDraftOptimalControlModels

test_draft() = TestDraftOptimalControlModels.test_draft()
