module OptimalControlModelsExt

# the names the model files use everywhere (MOD4): the backend, the parameters, `@def`
using OptimalControlProblems:
    OptimalControlProblems, OptimalControlModelsBackend, parameters_data
using OptimalControlModels: OptimalControlModels, @def
using DocStringExtensions: TYPEDSIGNATURES

"""
$(TYPEDSIGNATURES)

The expression `e` of a file of the OptimalControl modeling, for this one: the backend
`OptimalControlModelsBackend`, the name `:OptimalControlModels`, and both in the docstring.
The model itself is not changed: it is read by the `@def` of OptimalControlModels.

# Arguments
- `e`: an expression of the file, given by `include`.

# Returns
- the same expression, with these names.
"""
_rename(e) = e
_rename(e::Expr) = Expr(e.head, map(_rename, e.args)...)
_rename(s::Symbol) = s === :OptimalControlBackend ? :OptimalControlModelsBackend : s
function _rename(q::QuoteNode)
    return q.value === :OptimalControl ? QuoteNode(:OptimalControlModels) : q
end
function _rename(text::String)
    return replace(
        text,
        "OptimalControl backend" => "OptimalControlModels backend",
        "OptimalControlBackend" => "OptimalControlModelsBackend",
    )
end

# The problems are those of the OptimalControl modeling, read from the same files: a model is
# written once, and the two modelings cannot differ.
for problem in OptimalControlProblems.problems(OptimalControlModelsBackend(); status=:all)
    include(_rename, joinpath("OptimalControlModels", "$(problem).jl"))
end

"""
$(TYPEDSIGNATURES)

The functions that read a model of OptimalControlModels are those of OptimalControlModels.

# Arguments
- `ocp::OptimalControlModels.AbstractModel`: the model of a problem.

# Returns
- `Module`: `OptimalControlModels`.
"""
function OptimalControlProblems.Problems._accessors(::OptimalControlModels.AbstractModel)
    return OptimalControlModels
end

end # module OptimalControlModelsExt
