# ==============================================================================
# OptimalControlProblems API Reference Manager
#
# One CTBase automatic_reference_documentation call per documented page (SITE1, SITE2).
# The files of the package are read from `src/<Submodule>/`; keep the lists of the
# extensions in sync with ext/ when files are added, removed, or renamed, otherwise
# docstrings silently drop out of the reference.
#
# The problem functions (`beam`, `chain`, …) are left out: each problem has its own page.
# ==============================================================================

const reference_documentation = CTBase.DevTools.automatic_reference_documentation

"""
    generate_api_reference(src_dir::String, ext_dir::String)

Generate the API reference of OptimalControlProblems and of its extensions (SITE3).
Returns the list of pages.
"""
function generate_api_reference(src_dir::String, ext_dir::String)
    src(files...) = [abspath(joinpath(src_dir, f)) for f in files]
    ext(files...) = [abspath(joinpath(ext_dir, f)) for f in files]

    EXCLUDE_SYMBOLS = vcat(
        Symbol[:include, :eval], collect(OptimalControlProblems.Metadata.PROBLEM_NAMES)
    )

    # The package and its submodules (#413), each with the files of its directory
    # `src/<Name>/`: both lists are read from the package, never written here. The public API
    # of a submodule is what it exports (the package re-exports part of it).
    O = OptimalControlProblems
    submodules = sort!(
        [
            m for m in (getfield(O, n) for n in names(O; all=true)) if
            m isa Module && m !== O && parentmodule(m) === O
        ];
        by=nameof,
    )
    files_of(m) = sort!([
        abspath(f) for f in readdir(joinpath(src_dir, string(nameof(m))); join=true) if
        endswith(f, ".jl")
    ])
    package_modules = Any[
        O => src("OptimalControlProblems.jl");
        [m => files_of(m) for m in submodules]
    ]

    # ── Extensions: their methods extend the package functions, and what is their own is
    #    private, so they appear in the Internals page only (loaded conditionally) ──
    extensions_config = [
        (
            sym=:JuMPModels,
            files=ext(
                "JuMPModels.jl",
                joinpath("JuMPModels", "schemes", "data.jl"),
                joinpath("JuMPModels", "schemes", "tableaux.jl"),
                joinpath("JuMPModels", "schemes", "build.jl"),
            ),
        ),
        (sym=:OptimalControlExt, files=ext("OptimalControlExt.jl")),
        (sym=:OptimalControlModelsExt, files=ext("OptimalControlModelsExt.jl")),
        (sym=:ModelingToolkitModels, files=ext("ModelingToolkitModels.jl")),
    ]
    loaded_extensions = [
        (cfg=cfg, mod=Base.get_extension(OptimalControlProblems, cfg.sym)) for
        cfg in extensions_config if
        !isnothing(Base.get_extension(OptimalControlProblems, cfg.sym))
    ]

    # ── Public page: the package ──────────────────────────────────────────────
    pages = Any[reference_documentation(;
        subdirectory="api",
        primary_modules=package_modules,
        exclude=EXCLUDE_SYMBOLS,
        public=true,
        private=false,
        title="OptimalControlProblems",
        title_in_menu="OptimalControlProblems",
        filename="api_public",
    ),]

    # ── Internals: all private symbols in one page, sections by module ────────
    internals_modules = Any[package_modules...]
    for entry in loaded_extensions
        push!(internals_modules, entry.mod => entry.cfg.files)
    end
    push!(
        pages,
        reference_documentation(;
            subdirectory="api",
            primary_modules=internals_modules,
            exclude=EXCLUDE_SYMBOLS,
            public=false,
            private=true,
            title="Internals",
            title_in_menu="Internals",
            filename="internals",
        ),
    )

    # the levels first: which names are the user's, before the docstrings
    pushfirst!(pages, generate_levels_page(abspath(joinpath(@__DIR__, "src"))))

    return pages
end

# ==============================================================================
# API levels (api/levels.md, #458)
#
# Three levels, as in OptimalControl: exported (level 1, `names(OptimalControlProblems)`),
# qualified (level 2, what a submodule exports and the package does not re-export, reached as
# `OptimalControlProblems.name`) and internal (level 3, the submodules and what they do not
# export). Every list is computed from the module: nothing is written here but the text that
# explains the choices.
# ==============================================================================

"""The submodules of the package, sorted by name."""
function _submodules()
    O = OptimalControlProblems
    return sort!(
        [
            m for m in (getfield(O, n) for n in names(O; all=true)) if
            m isa Module && m !== O && parentmodule(m) === O
        ];
        by=nameof,
    )
end

"""
Whether `name` of module `m` is an alias of a function or type of another package (`const
state = CTModels.Components.state`): its docstring is there, not on the pages of this
package.
"""
function _external(m::Module, name::Symbol)
    v = getfield(m, name)
    (v isa Function || v isa Type) || return false
    return Base.moduleroot(parentmodule(v)) !== OptimalControlProblems
end

"""
The type of this package a method of `name` is documented for in module `m`, when `name` is
a function of another package (`model(pb::Problem)`, `metadata(pb::Problem)`): the docstring
is stored under that package, so the link goes to the type. `nothing` otherwise.
"""
function _documented_for(m::Module, name::Symbol)
    for (binding, multidoc) in Base.Docs.meta(m)
        binding.var === name || continue
        for sig in keys(multidoc.docs)
            sig isa DataType && sig <: Tuple && !isempty(sig.parameters) || continue
            T = sig.parameters[1]  # a parametric type (`Problem`) is a `UnionAll`
            T isa Type || continue
            D = Base.unwrap_unionall(T)
            D isa DataType &&
                Base.moduleroot(D.name.module) === OptimalControlProblems &&
                return D.name.wrapper
        end
    end
    return nothing
end

"""
A link to the docstring of `name` of module `m`, shown as `shown`: its own, the one of the
type its method is documented for (see `_documented_for`), or plain code when it has none on
the pages of this package (an alias of another package, see `_external`).
"""
function _level_link(m::Module, name::Symbol, shown::AbstractString)
    owner = which(m, name)
    if _external(owner, name)
        T = _documented_for(owner, name)
        isnothing(T) && return "`$(shown)`"
        return "[`$(shown)`](@ref $(parentmodule(T)).$(nameof(T)))"
    end
    Base.Docs.hasdoc(owner, name) || return "`$(shown)`"
    return "[`$(shown)`](@ref $(owner).$(name))"
end

"""The first sentence of the docstring of the module `m`."""
function _module_summary(m::Module)
    text = string(Base.Docs.doc(m))
    first_line = strip(first(split(text, "\n\n")))
    return replace(first_line, "\n" => " ")
end

"""
    generate_levels_page(docs_src::String)

Write `api/levels.md`, the page of the API levels, computed from the package. Returns its
entry of the pages.
"""
function generate_levels_page(docs_src::String)
    O = OptimalControlProblems
    exported = setdiff(names(O), [nameof(O)])
    problems = Set(O.Metadata.PROBLEM_NAMES)
    backends = sort!([
        n for n in exported if
        (v = getfield(O, n)) isa Type && v <: O.Modelings.AbstractModelBackend
    ])
    rest = sort!(setdiff(exported, problems, backends))
    aliases = filter(
        n -> _external(O, n) && isnothing(_documented_for(which(O, n), n)), rest
    )
    others = setdiff(rest, aliases)
    subs = _submodules()
    qualified = [
        (m, n) for m in subs for n in sort!(setdiff(names(m), exported, [nameof(m)]))
    ]
    link1(n) = _level_link(O, n, string(n))
    page = joinpath(docs_src, "api", "levels.md")
    mkpath(dirname(page))
    open(page, "w") do io
        print(
            io,
            """
            # [API levels](@id api-levels)

            Which names of OptimalControlProblems are yours, and how to reach them. The lists
            below are computed from the package, and each name links to its documentation.

            | Level | Reached as | What |
            | :--- | :--- | :--- |
            | 1. Exported | `using OptimalControlProblems`, then `name` | the problems, the modelings, what a script writes in every call |
            | 2. Qualified | `OptimalControlProblems.name` | the status, features and references of a problem, the types of the references |
            | 3. Internal | not for users | the submodules and what they do not export |

            **Why these choices.** The package is used directly, like OptimalControl: it
            exports what a script writes unqualified, and the guide pages use these names bare.
            The other public names are written qualified, `OptimalControlProblems.status(:beam)`,
            which says where they come from and keeps the session free of names such as
            `status` or `features`. The accessors (`state`, `objective`, …) are those of
            OptimalControl: `using OptimalControl, OptimalControlProblems` brings no conflict.

            ## Level 1: exported ($(length(exported)) names)

            **The problems** ($(length(problems))): one function per problem, called with a
            modeling, `beam(OptimalControlBackend())`. Each has its page, from
            [All the problems](@ref problems-browser).

            **The modelings** ($(length(backends))): $(join(link1.(backends), ", ")).

            **The problem, its data and its solution** ($(length(others))): $(join(link1.(others), ", ")).

            **The accessors shared with OptimalControl** ($(length(aliases))): $(join(("`$(n)`" for n in aliases), ", ")).
            They are the functions of CTModels that OptimalControl re-exports, so that they work
            on a JuMP model as on an OptimalControl solution; see the
            [solution object](https://control-toolbox.org/OptimalControl.jl/dev/results/solution)
            in the documentation of OptimalControl.

            ## Level 2: qualified ($(length(qualified)) names)

            What a submodule exports and the package does not re-export: reached as
            `OptimalControlProblems.name`.

            | Name | Submodule |
            | :--- | :--- |
            """,
        )
        for (m, n) in qualified
            println(
                io,
                "| $(_level_link(m, n, "OptimalControlProblems.$(n)")) | `$(nameof(m))` |",
            )
        end
        print(
            io,
            """

            ## Level 3: internal

            The submodules, one responsibility each, and what they do not export: the helpers
            whose name starts with `_`, used by the extensions and the tests. They are
            reachable as `OptimalControlProblems.Submodule.name`, but a user should not need
            them; they are documented on the page [Internals](internals.md).

            | Submodule | Responsibility |
            | :--- | :--- |
            """,
        )
        for m in subs
            println(io, "| `$(nameof(m))` | $(_module_summary(m)) |")
        end
    end
    return "API levels" => "api/levels.md"
end

"""
    with_api_reference(f::Function, src_dir::String, ext_dir::String)

Generates the API reference, executes `f(pages)`, and cleans up generated files (SITE10).
"""
function with_api_reference(f::Function, src_dir::String, ext_dir::String)
    pages = generate_api_reference(src_dir, ext_dir)
    try
        f(pages)
    finally
        docs_src = abspath(joinpath(@__DIR__, "src"))
        function cleanup(pages)
            for p in pages
                content = last(p)
                if content isa AbstractString
                    fname = endswith(content, ".md") ? content : content * ".md"
                    full_path = joinpath(docs_src, fname)
                    isfile(full_path) && rm(full_path)
                elseif content isa Vector
                    cleanup(content)
                end
            end
        end
        cleanup(pages)
    end
end
