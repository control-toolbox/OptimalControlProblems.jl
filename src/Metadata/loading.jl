"""
The schema of a metadata file `ext/MetaData/<problem>.jl`: its `required` and `optional`
fields with their types, and the fields `generated` by tools, never written in these files
(`:reference_objective`, from the reference files). Checked when the package loads and by the
consistency tests.
"""
const METADATA_SCHEMA = (
    required=(
        grid_size=Int,
        parameters=Union{Nothing,NamedTuple},
        parameter_info=NamedTuple,
        status=NamedTuple,
        init=Function,
    ),
    optional=(notes=AbstractString, reference_solution=Function, grid_sizes=NamedTuple),
    generated=(reference_objective=NamedTuple,),
)
"""
The metadata of every problem, `problem => fields`, checked against
[`OptimalControlProblems.Metadata.METADATA_SCHEMA`](@ref) when the package loads; read with
[`OptimalControlProblems.Metadata.problem_metadata`](@ref).
"""
const METADATA_STORAGE = OrderedDict{Symbol,OrderedDict}()

"""
$(TYPEDSIGNATURES)

The error of a field of a metadata file that is missing, unknown or of the wrong type.

# Arguments
- `problem`: the name of the problem.
- `key`: the field at fault.
- `got`, `expected`: what was found, and what the schema expects.

# Returns
- `CTBase.Exceptions.IncorrectArgument`: the error to throw, pointing to the file and to
  [`OptimalControlProblems.Metadata.METADATA_SCHEMA`](@ref).
"""
function _metadata_error(problem, key, got, expected)
    return CTBase.Exceptions.IncorrectArgument(
        "invalid metadata field $(key) of $(problem)";
        got,
        expected,
        suggestion="fix ext/MetaData/$(problem).jl, see METADATA_SCHEMA",
    )
end

"""
$(TYPEDSIGNATURES)

The statuses of `problem` in every modeling: those of its metadata file, and for a modeling
that takes its files from another one (`source` in
[`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref)), the status of that one.

# Arguments
- `problem::Symbol`: the name of the problem.
- `written::NamedTuple`: the `:status` of the metadata file.

# Returns
- `NamedTuple`: `modeling => status`.

# Throws
- `CTBase.Exceptions.IncorrectArgument`: when the file gives the status of a modeling that
  takes it from another one.
"""
function _statuses(problem::Symbol, written::NamedTuple)
    statuses = written
    for (; name, source) in Modelings.MODELING_SPECS
        isnothing(source) && continue
        haskey(written, name) && throw(
            _metadata_error(
                problem,
                :status,
                "a status for $(name)",
                "none: it is that of $(source)",
            ),
        )
        haskey(written, source) || continue
        statuses = merge(statuses, NamedTuple{(name,)}((written[source],)))
    end
    return statuses
end

# ------- Problem Metadata -------
# Each file `ext/MetaData/<problem>.jl` is an `OrderedDict`, the value of its `include`: it
# defines no name in this module.
for problem in PROBLEM_NAMES
    raw = include(joinpath(METADATA_PATH, "$problem.jl"))
    raw isa AbstractDict ||
        throw(_metadata_error(problem, "(the file)", "a $(typeof(raw))", "an OrderedDict"))
    data = OrderedDict{Symbol,Any}()
    for (key, T) in pairs(METADATA_SCHEMA.required)
        haskey(raw, key) || throw(_metadata_error(problem, key, "no field", "a $(T)"))
        raw[key] isa T ||
            throw(_metadata_error(problem, key, "a $(typeof(raw[key]))", "a $(T)"))
        data[key] = raw[key]
    end
    for (key, value) in raw
        haskey(METADATA_SCHEMA.required, key) && continue
        haskey(METADATA_SCHEMA.optional, key) || throw(
            _metadata_error(problem, key, "an unknown field", "a field of METADATA_SCHEMA"),
        )
        T = METADATA_SCHEMA.optional[key]
        value isa T || throw(_metadata_error(problem, key, "a $(typeof(value))", "a $(T)"))
        data[key] = value
    end
    data[:status] = _statuses(problem, data[:status])
    METADATA_STORAGE[problem] = data
end
