"""
$(TYPEDSIGNATURES)

The problems of the collection, read from the files: one metadata file per problem,
`ext/MetaData/<problem>.jl`. The directory is a precompilation dependency, so that adding a
problem invalidates the cache of the package.

# Returns
- `Tuple{Tuple,String}`: the names of the problems, sorted, and the path of the directory.
"""
function make_list_of_problems()
    path = joinpath(@__DIR__, "..", "..", "ext", "MetaData")
    Base.include_dependency(path)
    files = filter(endswith(".jl"), readdir(path))
    return tuple(sort!(Symbol.(first.(splitext.(files))))...), path
end

const PROBLEM_NAMES, METADATA_PATH = make_list_of_problems()

@doc """
The names of the problems of the collection, sorted: one per metadata file of
`ext/MetaData/`, never written by hand. See
[`OptimalControlProblems.Metadata.make_list_of_problems`](@ref).
""" PROBLEM_NAMES

@doc """
The directory of the metadata files, `ext/MetaData/`: one `<problem>.jl` (the metadata) and
one `<problem>.md` (the description) per problem, and the reference files in `references/`.
""" METADATA_PATH
