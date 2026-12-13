```@raw html
---
layout: home

hero:
  name: OptimalControlProblems.jl
  text: Optimal control problems, ready to solve
  tagline: A collection of ODE-governed optimal control problems for testing and benchmarking — each with its parameters, a shared initial guess and reference objectives, written in one or more modelings — OptimalControl, JuMP, ModelingToolkit.
  image:
    src: /logo.svg
    alt: Logo of OptimalControlProblems.jl
  actions:
    - theme: brand
      text: Get started
      link: /getting-started/installation
    - theme: alt
      text: Browse the problems
      link: /problems_browser
    - theme: alt
      text: GitHub
      link: https://github.com/control-toolbox/OptimalControlProblems.jl
    - theme: alt
      text: Citing us
      link: /#home-citing

features:
  - title: Several modelings
    details: The continuous problem with OptimalControl.jl or ModelingToolkit.jl, a discretized problem with JuMP — checked to describe the same problem.
    link: /guide/compare
  - title: Metadata-driven
    details: Every problem carries its description, its parameters, a shared initial guess and a reference objective.
    link: /problems-overview
  - title: Results published
    details: The weekly crons solve every problem in every modeling; each solve is compared to the reference of its modeling, and drawn on the problem page.
    link: /problems-status
  - title: An ecosystem
    details: Part of control-toolbox, with a modeller, OptimalControlModels.jl, and a solver, OptimalControl.jl. The collection can be used without them.
    link: https://control-toolbox.org
---
```

```@meta
CurrentModule = OptimalControlProblems
```

**OptimalControlProblems.jl** is a collection of optimal control problems governed by ordinary
differential equations, for testing and benchmarking. Each problem comes with its description,
its parameters, a shared initial guess and a reference objective, and is written in one or more
**modelings**: the continuous problem with [OptimalControl.jl](https://control-toolbox.org/OptimalControl.jl/dev/),
or as a [ModelingToolkit.jl](https://docs.sciml.ai/ModelingToolkit/stable/) `System`, a
discretized problem with [JuMP](https://jump.dev). The package is part of the
[control-toolbox ecosystem](https://github.com/control-toolbox).

!!! note "Each modeling is an extension"
    The package alone lists the problems and their metadata. A modeling becomes available when
    its package is loaded: `using OptimalControl` for the OptimalControl modelings, `using JuMP`
    for JuMP, `using ModelingToolkit` for ModelingToolkit. See [Installation](@ref installation).

## The modelings

```@eval
using Markdown
rows = ["| $(a.title) | `$(nameof(s.backend))()` | $(a.summary) |" for (s, a) in Main.modelings()]
Markdown.parse("""
| Modeling | Backend | What you get |
| :--- | :--- | :--- |
$(join(rows, "\n"))
""")
```

The modelings of a problem are checked to describe the same problem: JuMP and the OptimalControl
modelings give the same nonlinear program, ModelingToolkit the same continuous problem. Each
modeling has its own reference objectives, computed from its own solves, and each
[problem page](@ref problems-overview) shows the modelings side by side.

## Quick start

```julia
using OptimalControl, OptimalControlProblems
using NLPModelsIpopt

pb = beam(OptimalControlBackend())   # the continuous problem
sol = solve(
    model(pb), :collocation, :adnlp, :ipopt;
    init=initial_guess(pb), grid_size=500, scheme=:trapeze,
)
objective(sol)
```

## Where to go next

- **[Your first problem](@ref first-problem)**: get a problem, solve it, check the result.
- **[Guided tour](@ref guided-tour)**: the collection, the metadata, the modelings.
- **User guide**: [get a problem](@ref get-problem), solve it with
  [OptimalControl](@ref solve-optimalcontrol), [JuMP](@ref solve-jump) or
  [ModelingToolkit](@ref solve-modelingtoolkit),
  [choose the initial guess](@ref initial-guess), [compare modelings](@ref compare-modelings),
  [plot a solution](@ref plot-solution), and the [tips](@ref tips) for what goes wrong most often.
- **[Problems](@ref problems-overview)**: every problem, with its modelings and results.

## [Citing us](@id home-citing)

If you use OptimalControlProblems.jl in your work, please cite us:

> Caillau, J.-B., Cots, O., Gergaud, J., & Martinon, P. *OptimalControlProblems.jl: a collection of optimal control problems with ODE's in Julia*. [doi.org/10.5281/zenodo.17013180](https://doi.org/10.5281/zenodo.17013180)

or in bibtex format:

```bibtex
@software{OptimalControlProblems_jl,
author = {Caillau, Jean-Baptiste and Cots, Olivier and Gergaud, Joseph and Martinon, Pierre},
doi = {10.5281/zenodo.17013180},
license = {["MIT"]},
title = {{OptimalControlProblems.jl: a collection of optimal control problems with ODE's in Julia}},
url = {https://control-toolbox.org/OptimalControlProblems.jl}
}
```

## Contributing

If you think you found a bug or if you have a feature request / suggestion, feel free to open an [issue](https://github.com/control-toolbox/OptimalControlProblems.jl/issues). Before opening a pull request, please start an issue or a discussion on the topic. To add a problem, see the [Developers](@ref developers) page.

If you want to ask a question, feel free to start a discussion [here](https://github.com/orgs/control-toolbox/discussions). This forum is for general discussion about this repository and the [control-toolbox organization](https://github.com/control-toolbox).

## Other collections of problems

Many problems of the collection come from other collections, cited in the references of their
description. These collections, and others, are good places to find more problems. The last
column is computed from the descriptions of the problems.

```@eval
using Markdown
# (name, link, what it holds, how the descriptions cite it)
collections = [
    ("BOCOP examples", "https://project.inria.fr/bocop/files/2017/05/Examples-BOCOP.pdf",
        "the examples of the BOCOP solver (Inria)", r"BOCOP"),
    ("COPS", "https://www.mcs.anl.gov/~more/cops/",
        "Constrained Optimization Problem Set (Argonne); in Julia: [COPSBenchmark.jl](https://github.com/MadNLP/COPSBenchmark.jl)", r"COPS|cops"),
    ("Dymos", "https://openmdao.github.io/dymos/",
        "the examples of Dymos (OpenMDAO)", r"[Dd]ymos"),
    ("Betts", "https://doi.org/10.1137/1.9780898718577",
        "*Practical Methods for Optimal Control and Estimation Using Nonlinear Programming*, SIAM, 2010", r"Betts"),
    ("PSOPT", "https://www.psopt.net/list-of-examples",
        "the examples of the PSOPT solver", r"PSOPT|psopt"),
    ("MINTOC", "https://mintoc.de",
        "a benchmark library of mixed-integer optimal control problems", r"MINTOC|mintoc"),
    ("GPOPS-II", "https://gpops2.com/examples.html",
        "the examples of the GPOPS-II solver", r"GPOPS"),
    ("ICLOCS", "http://www.ee.ic.ac.uk/ICLOCS/Examples.html",
        "the examples of ICLOCS (Imperial College London)", r"ICLOCS"),
]
dir = joinpath(pkgdir(Main.OptimalControlProblems), "ext", "MetaData")
cited(key) = sort!([
    splitext(f)[1] for f in readdir(dir) if endswith(f, ".md") &&
    (r = match(r"### References(.*)"s, read(joinpath(dir, f), String)); !isnothing(r) && occursin(key, r[1]))
])
rows = map(collections) do (name, url, what, key)
    ps = cited(key)
    "| [$(name)]($(url)) | $(what) | $(isempty(ps) ? "—" : join(("`$p`" for p in ps), ", ")) |"
end
Markdown.parse("""
| Collection | What it holds | Problems here that cite it |
| :--- | :--- | :--- |
$(join(rows, "\n"))
""")
```

The people who wrote the problems, the tests and the tools are the
[contributors of the repository](https://github.com/control-toolbox/OptimalControlProblems.jl/graphs/contributors).

## Logo

The logo of OptimalControlProblems.jl is derived from the
[Julia logo](https://github.com/JuliaLang/julia-logo-graphics), © Stefan Karpinski, with
changes, and is under the same licence,
[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). The package itself is
under the MIT license.

## [Reproducibility](@id home-reproducibility)

```@setup main
using Pkg
using InteractiveUtils
```

The pages of this site execute their code when the documentation is built, against a
single pinned environment. You can inspect that environment below, or download it and
rebuild it locally.

| Download | Contents |
| :--- | :--- |
| [`Project.toml`](assets/Project.toml) | the packages this documentation depends on directly |
| [`Manifest.toml`](assets/Manifest.toml) | the exact version of every package in the resolved dependency tree |

::: details Environment used to build this documentation

**Julia version and operating system**

```@example main
versioninfo() # hide
```

**Direct dependencies**

```@example main
Pkg.status() # hide
```

**Full dependency tree**

```@example main
Pkg.status(; mode = PKGMODE_MANIFEST) # hide
```

:::
