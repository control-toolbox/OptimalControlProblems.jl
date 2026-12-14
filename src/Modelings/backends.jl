"""
$(TYPEDEF)

Abstract tag selecting an optimal control problem modeling.
"""
abstract type AbstractModelBackend end

"""Select the JuMP modeling."""
struct JuMPBackend <: AbstractModelBackend end

"""Select the OptimalControl modeling."""
struct OptimalControlBackend <: AbstractModelBackend end

"""Select the scalarized OptimalControl modeling."""
struct OptimalControlScalarizedBackend <: AbstractModelBackend end

"""
Select the OptimalControlModels modeling: the models of OptimalControlModels.jl, read from the
files of the OptimalControl modeling.
"""
struct OptimalControlModelsBackend <: AbstractModelBackend end

"""Select the ModelingToolkit modeling."""
struct ModelingToolkitBackend <: AbstractModelBackend end

"""
The table of the modelings, the single place where a modeling is declared: one named tuple
per modeling, with its `name` (a `Symbol`, the key of the statuses in the metadata), its
`backend` type, the `directory` of its models in `ext/`, the `weakdep` package whose
extension loads them, and its `source`: `nothing` when the modeling has its own files, or the
name of the modeling whose files, and statuses, are its own too.

See also: [`OptimalControlProblems.Modelings.MODELING_BY_TYPE`](@ref),
[`OptimalControlProblems.Modelings.WEAKDEPS`](@ref).
"""
const MODELING_SPECS = (
    (
        name=:OptimalControl,
        backend=OptimalControlBackend,
        directory="OptimalControlModels",
        weakdep=:OptimalControl,
        source=nothing,
    ),
    (
        name=:OptimalControlScalarized,
        backend=OptimalControlScalarizedBackend,
        directory="OptimalControlScalarizedModels",
        weakdep=:OptimalControl,
        source=nothing,
    ),
    (
        name=:OptimalControlModels,
        backend=OptimalControlModelsBackend,
        directory="OptimalControlModels",
        weakdep=:OptimalControlModels,
        source=:OptimalControl,
    ),
    (
        name=:JuMP,
        backend=JuMPBackend,
        directory="JuMPModels",
        weakdep=:JuMP,
        source=nothing,
    ),
    (
        name=:ModelingToolkit,
        backend=ModelingToolkitBackend,
        directory="ModelingToolkitModels",
        weakdep=:ModelingToolkit,
        source=nothing,
    ),
)

"""
The entries of [`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref) that have files of
their own (no `source`): what is counted once per file, or written by hand per modeling.
"""
const WRITTEN_SPECS = filter(spec -> isnothing(spec.source), MODELING_SPECS)

"""
The entry of [`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref) of each backend type.
"""
const MODELING_BY_TYPE = Dict(spec.backend => spec for spec in MODELING_SPECS)

"""
The weak dependency of each backend type: the package to load for its modeling, named by the
`ExtensionError` of a problem asked for without it.
"""
const WEAKDEPS = Dict(spec.backend => spec.weakdep for spec in MODELING_SPECS)

"""The `ext/` directory of the package, where the models of each modeling live."""
const EXT_PATH = normpath(joinpath(@__DIR__, "..", "..", "ext"))

# The modeling directories are precompilation dependencies: adding a problem file must
# invalidate the package cache.
for spec in MODELING_SPECS
    Base.include_dependency(joinpath(EXT_PATH, spec.directory))
end

"""
$(TYPEDSIGNATURES)

The entry of [`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref) of a backend.

# Arguments
- `backend::AbstractModelBackend`: the backend of a modeling.

# Returns
- `NamedTuple`: its `name`, `backend`, `directory`, `weakdep` and `source`.

# Throws
- `CTBase.Exceptions.IncorrectArgument`: when the backend has no entry in the table.
"""
function _modeling_spec(::T) where {T<:AbstractModelBackend}
    return get(MODELING_BY_TYPE, T) do
        return throw(CTBase.Exceptions.IncorrectArgument("Unknown modeling backend $(T)"))
    end
end

"""
$(TYPEDSIGNATURES)

The path of the model file of `problem` in a modeling, whether it exists or not.

# Arguments
- `problem::Symbol`: the name of the problem.
- `spec`: the entry of the modeling in [`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref).

# Returns
- `String`: `ext/<directory>/<problem>.jl`.
"""
function _problem_file(problem::Symbol, spec)
    return joinpath(EXT_PATH, spec.directory, "$(problem).jl")
end

"""
$(TYPEDSIGNATURES)

Whether `problem` exists in a modeling: its model file is there (the single source of truth
of the availability of a problem, `ext/README.md`).

# Arguments
- `problem::Symbol`: the name of the problem.
- `spec`: the entry of the modeling in [`OptimalControlProblems.Modelings.MODELING_SPECS`](@ref).

# Returns
- `Bool`: `true` when `ext/<directory>/<problem>.jl` exists.
"""
function _problem_exists(problem::Symbol, spec)
    return isfile(_problem_file(problem, spec))
end
