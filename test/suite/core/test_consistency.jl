module TestConsistency

using Test: Test
using OptimalControlProblems: OptimalControlProblems

const VERBOSE = isdefined(Main, :TestOptions) ? Main.TestOptions.VERBOSE : true
const SHOWTIMING = isdefined(Main, :TestOptions) ? Main.TestOptions.SHOWTIMING : true

const OCP = OptimalControlProblems
const ROOT = pkgdir(OptimalControlProblems)
const EXT = joinpath(ROOT, "ext")

# The hand-written data of a problem, in ext/MetaData/: its metadata and its description,
# one file each, side by side.
const DATA_FILES = (".jl", ".md")

function names_in(dir, extension)
    return sort!([
        Symbol(first(splitext(f))) for f in readdir(dir) if endswith(f, extension)
    ])
end

"""Files of the problem `problem` in `ext/` (model files, metadata, description)."""
function test_files()
    Test.@testset "files" verbose = VERBOSE begin
        problems = OCP.problems(; status=:all)
        # the list of the problems, read from the files when the package was compiled, is
        # the one the files give now
        Test.@test OCP.Metadata.make_list_of_problems() ==
            (OCP.Metadata.PROBLEM_NAMES, OCP.Metadata.METADATA_PATH)
        # metadata and descriptions: one file each per problem, and nothing else
        for extension in DATA_FILES
            Test.@test names_in(joinpath(EXT, "MetaData"), extension) == problems
        end
        # model directories: exactly the directories of the modeling table, each written by
        # one modeling; a modeling without files of its own has those of its source
        model_dirs = sort!([
            d for d in readdir(EXT) if isdir(joinpath(EXT, d)) && endswith(d, "Models")
        ])
        Test.@test model_dirs ==
            sort!([spec.directory for spec in OCP.Modelings.WRITTEN_SPECS])
        for spec in OCP.Modelings.MODELING_SPECS
            isnothing(spec.source) && continue
            source = only(s for s in OCP.Modelings.WRITTEN_SPECS if s.name === spec.source)
            Test.@test spec.directory == source.directory
        end
        for spec in OCP.Modelings.MODELING_SPECS
            files = names_in(joinpath(EXT, spec.directory), ".jl")
            # every model file belongs to a problem that has metadata
            Test.@test files ⊆ problems
            # and the catalogue lists exactly the problems having a model file
            Test.@test files == OCP.problems(spec.backend(); status=:all)
        end
        # every problem has at least one modeling
        for problem in problems
            Test.@test any(
                spec -> isfile(joinpath(EXT, spec.directory, "$problem.jl")),
                OCP.Modelings.MODELING_SPECS,
            )
        end
    end
end

"""Required and optional fields of the metadata, with their types; the values of the statuses."""
function test_schema()
    Test.@testset "metadata schema" verbose = VERBOSE begin
        schema = OCP.Metadata.METADATA_SCHEMA
        for problem in OCP.problems(; status=:all)
            data = OCP.problem_metadata(problem)
            for (key, T) in pairs(schema.required)
                Test.@test haskey(data, key) && data[key] isa T
            end
            for (key, value) in data
                haskey(schema.required, key) && continue
                T = get(schema.optional, key, get(schema.generated, key, Union{}))
                Test.@test value isa T
            end
            # a modeling that takes its files from another one has its status
            for spec in OCP.Modelings.MODELING_SPECS
                isnothing(spec.source) && continue
                Test.@test get(data[:status], spec.name, :none) ===
                    get(data[:status], spec.source, :none)
            end
            # a status is declared exactly for the modelings having a model file: the
            # linter (`tools/lint/ProblemLint.jl`, `test_lint`)
            Test.@test all(in((:draft, :valid)), values(data[:status]))
        end
    end
end

"""
Every problem `:valid` somewhere has a reference: another modeling where it is `:valid`, or
a reference objective in one of its modelings, at the default grid of the modeling (#375).
A modeling that shares the files of another one is not another writing of the problem: it does
not count.
"""
function test_comparison_rule()
    Test.@testset "comparison rule" verbose = VERBOSE begin
        for problem in OCP.problems(; status=:all)
            statuses = OCP.status(problem)
            valid = [
                spec.name for spec in OCP.Modelings.WRITTEN_SPECS if
                get(statuses, spec.name, :none) === :valid
            ]
            isempty(valid) && continue
            Test.@test length(valid) >= 2 || any(
                spec -> !isnothing(OCP.reference_objective(problem, spec.backend())),
                OCP.Modelings.MODELING_SPECS,
            )
        end
    end
end

"""
The reference objectives (#375) match the problem: computed, in each modeling, at the default
grid of the problem in the modeling with its default parameters, otherwise they are stale
and must be computed again (`tools/references/update.jl`). A modeling where the problem is
`:valid` without a reference objective is reported, not failed (the comparison rule fails
when the problem has no reference at all).
"""
function test_reference_objectives()
    Test.@testset "reference objectives" verbose = VERBOSE begin
        # generated by tools/references/update.jl, never written by hand: its header (#409)
        for file in readdir(OCP.References.REFERENCES_PATH; join=true)
            Test.@test startswith(
                read(file, String), "# Reference objectives of the problem"
            )
        end
        for problem in OCP.problems(; status=:all)
            data = OCP.problem_metadata(problem)
            tables = get(data, :reference_objective, (;))
            for (modeling, references) in pairs(tables),
                (scheme, entry) in pairs(references)

                backend = only(
                    s.backend() for s in OCP.Modelings.MODELING_SPECS if s.name === modeling
                )
                Test.@test entry.grid_size == OCP.grid_size_data(problem, backend)
                Test.@test entry.parameters == repr(data[:parameters])
                Test.@test entry.source in (:computed,)
                Test.@test isfinite(entry.value)
                # known solutions (#378): best first, distinct, the reference is the best
                Test.@test first(entry.solutions) == entry.value
                Test.@test issorted(entry.solutions)
                Test.@test entry.agreement == (length(entry.solutions) == 1)
                function kind(x)
                    return OCP.solution_kind(
                        problem, backend, x; grid_size=entry.grid_size, scheme=scheme
                    )
                end
                Test.@test kind(entry.value) === :best
                Test.@test all(s -> kind(s) in (:best, :local), entry.solutions)
                Test.@test all(s -> kind(s) === :local, entry.solutions[2:end])
                far = maximum(abs, entry.solutions) * 10 + 1
                Test.@test kind(far) === :new
                # each known solution says how it was obtained (#409): a file written before
                # has none, compute the references again (tools/references/update.jl)
                Test.@test length(entry.references) == length(entry.solutions)
                Test.@test [r.objective for r in entry.references] == entry.solutions
                Test.@test all(
                    r ->
                        r.grid_size == entry.grid_size &&
                        r.scheme === scheme &&
                        r.modeling === modeling,
                    entry.references,
                )
            end
            # each modeling where the problem is `:valid` without its reference: reported
            # (a modeling without files of its own is not solved, and has no reference)
            missing_references = [
                spec.name for spec in OCP.Modelings.WRITTEN_SPECS if
                get(OCP.status(problem), spec.name, :none) === :valid &&
                    isnothing(OCP.reference_objective(problem, spec.backend()))
            ]
            isempty(missing_references) && continue
            Main.TestStatus.report!(
                "reference objectives",
                problem,
                join(missing_references, ", "),
                :valid,
                "no reference objective",
            )
        end
    end
end

# Files where a problem name must never appear: the problem list is derived from files.
function source_files()
    files = String[]
    for dir in (joinpath(ROOT, "src"), joinpath(ROOT, "test"))
        for (root, _, fs) in walkdir(dir), f in fs
            endswith(f, ".jl") && push!(files, joinpath(root, f))
        end
    end
    # the extension entry files, not the per-problem directories
    append!(files, [joinpath(EXT, f) for f in readdir(EXT) if endswith(f, ".jl")])
    return files
end

"""No list of problem names written by hand in `src/`, `test/`, or the extension files."""
function test_no_handwritten_list()
    Test.@testset "no hand-written list" verbose = VERBOSE begin
        problems = OCP.problems(; status=:all)
        pattern = Regex(
            "(?<![:\\w]):(" *
            join(string.(problems), "|") *
            ")\\b|\"(" *
            join(string.(problems), "|") *
            ")\"",
        )
        files = source_files()
        Test.@test !isempty(files)
        for file in files
            in_docstring = false
            for (i, line) in enumerate(eachline(file))
                # docstrings may show a problem as an example; code may not name one
                isodd(count("\"\"\"", line)) && (in_docstring=(!in_docstring); continue)
                in_docstring && continue
                m = match(pattern, line)
                isnothing(m) && continue
                @error "Problem name written by hand" file = relpath(file, ROOT) line = i text = strip(
                    line
                )
                Test.@test isnothing(m)
            end
        end
    end
end

"""
The analytic solutions of the continuous problems (#379): a state, a control, an objective
and a source for the default parameters. That they solve the problem is checked against the
OptimalControl model (`test/suite/OptimalControl/test_reference_solution.jl`).
"""
function test_reference_solutions()
    Test.@testset "reference solutions" verbose = VERBOSE begin
        problems = filter(
            p -> haskey(OCP.problem_metadata(p), :reference_solution),
            OCP.problems(; status=:all),
        )
        Test.@test !isempty(problems)
        for problem in problems
            solution = OCP.reference_solution_data(problem)
            Test.@test keys(solution) == (:state, :control, :objective, :source)
            Test.@test isfinite(solution.objective) && !isempty(solution.source)
            t0, tf = OCP.parameters_data(problem).t0, OCP.parameters_data(problem).tf
            for t in range(t0, tf; length=5)
                Test.@test all(isfinite, solution.state(t)) &&
                    all(isfinite, solution.control(t))
            end
        end
    end
end

function test_consistency()
    Test.@testset "consistency of the collection" verbose = VERBOSE showtiming = SHOWTIMING begin
        test_files()
        test_schema()
        test_comparison_rule()
        test_reference_objectives()
        test_no_handwritten_list()
        test_reference_solutions()
    end
end

end # module TestConsistency

test_consistency() = TestConsistency.test_consistency()
