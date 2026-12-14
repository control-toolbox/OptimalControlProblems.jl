isdefined(Main, :ModelingTests) ||
    include(joinpath(@__DIR__, "..", "..", "common", "modeling_tests.jl"))
isdefined(Main, :Continuous) ||
    include(joinpath(@__DIR__, "..", "..", "common", "continuous.jl"))
isdefined(Main, :ContinuousOptimalControlModels) ||
    include(joinpath(@__DIR__, "..", "..", "common", "continuous_optimalcontrolmodels.jl"))

module TestModelingsOptimalControlModels

using Test: Test
using OptimalControl: OptimalControl # loads the OptimalControlExt extension
using OptimalControlModels: OptimalControlModels # loads the OptimalControlModelsExt extension
using OptimalControlProblems: OptimalControlProblems

const OCP = OptimalControlProblems
const VERBOSE = isdefined(Main, :TestOptions) ? Main.TestOptions.VERBOSE : true
const SHOWTIMING = isdefined(Main, :TestOptions) ? Main.TestOptions.SHOWTIMING : true

"""The parameters a problem is compared with: the defaults, and others where it has some."""
function parameters(problem)
    defaults = OCP.parameters_data(problem)
    other = isnothing(defaults) ? nothing : Main.ModelingTests.changed(defaults)
    return isnothing(other) ? (nothing,) : (nothing, other)
end

# Do the two parsers read the same problem in the file they share? As
# `suite/comparison/test_modelings` for JuMP (#441), at the continuous level and without a
# solve: the OptimalControlModels model is read as the data of a JuMP problem
# (`common/continuous_optimalcontrolmodels.jl`) and compared by `Continuous.compare`. Here and
# not in `comparison`, as for ModelingToolkit: each modeling adds its package to its own
# environment only.
function test_modelings()
    backend, other = OCP.OptimalControlModelsBackend(), OCP.OptimalControlBackend()
    Test.@testset "modelings: the same continuous problem" verbose = VERBOSE showtiming =
        SHOWTIMING begin
        Main.TestStatus.for_each_problem("test_modelings", backend, other) do problem
            build = getfield(OCP, problem)
            for params in parameters(problem)
                pb = build(backend; parameters=params)
                ref = build(other; parameters=params)
                model, ocp = OCP.model(pb), OCP.model(ref)
                # the names, the criterion and the features
                for name in (
                    :state_name,
                    :control_name,
                    :variable_name,
                    :state_components,
                    :control_components,
                    :variable_components,
                    :time_name,
                    :criterion,
                )
                    Test.@test getproperty(OptimalControlModels, name)(model) ==
                        getproperty(OptimalControl, name)(ocp)
                end
                Test.@test OCP.features(pb) == OCP.features(ref)
                data = Main.ContinuousOptimalControlModels.problem_data(model)
                checks = Main.Continuous.compare(data, ocp, OCP.initial_guess(ref))
                for (name, ok) in sort!(collect(checks); by=first)
                    Test.@testset "$name" begin
                        Test.@test ok
                    end
                end
            end
        end
    end
end

end # module TestModelingsOptimalControlModels

test_modelings() = TestModelingsOptimalControlModels.test_modelings()
