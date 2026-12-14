isdefined(Main, :TestMethods) ||
    include(joinpath(@__DIR__, "..", "..", "common", "methods.jl"))

module TestMethodsOptimalControlModels

using Test: Test
using OptimalControlModels: OptimalControlModels # loads the OptimalControlModelsExt extension
using OptimalControlProblems: OptimalControlProblems

const OCP = OptimalControlProblems
const VERBOSE = isdefined(Main, :TestOptions) ? Main.TestOptions.VERBOSE : true
const SHOWTIMING = isdefined(Main, :TestOptions) ? Main.TestOptions.SHOWTIMING : true

function test_methods()
    backend = OCP.OptimalControlModelsBackend()
    Test.@testset "OptimalControlModels methods of the extension" verbose = VERBOSE showtiming =
        SHOWTIMING begin
        Main.TestMethods.test_methods(backend, :OptimalControlModelsExt)
    end
    # No problem warns when it is built: `@def` warns on a name that is not defined yet, such
    # as a function written after the model. A draft does, and is left out.
    Test.@testset "OptimalControlModels: no warning" verbose = VERBOSE showtiming =
        SHOWTIMING begin
        for problem in Main.TestStatus.selected(OCP.problems(backend))
            Test.@test_logs getfield(OCP, problem)(backend)
        end
    end
    # What the extension changes in the files of the OptimalControl modeling: the names of the
    # modeling, and nothing else.
    Test.@testset "OptimalControlModels: the names of the modeling" begin
        rename = Base.get_extension(OCP, :OptimalControlModelsExt)._rename
        e = :(g(b::OptimalControlBackend, :p, :OptimalControl, OptimalControl, x₁ + 1.0))
        Test.@test rename(e) == :(g(
            b::OptimalControlModelsBackend,
            :p,
            :OptimalControlModels,
            OptimalControl,
            x₁ + 1.0,
        ))
        Test.@test rename("with the OptimalControl backend, OptimalControlBackend()") ==
            "with the OptimalControlModels backend, OptimalControlModelsBackend()"
    end
end

end # module TestMethodsOptimalControlModels

test_methods() = TestMethodsOptimalControlModels.test_methods()
