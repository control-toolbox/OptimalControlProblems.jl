```@raw html
---
layout: home

hero:
  name: OptimalControlProblems.jl
  text: Optimal control problems, ready to solve
  tagline: A collection of ODE-governed optimal control problems for testing and benchmarking — each with its parameters, a shared initial guess and reference objectives, written in one or more modelings — OptimalControl, JuMP, ModelingToolkit.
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
    details: Part of control-toolbox — tutorials, benchmarks and applications built on OptimalControl.jl.
    link: https://control-toolbox.org/OptimalControl.jl/dev/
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
  [plot a solution](@ref plot-solution).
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

## Credits (not exhaustive!)

- [BaptisteCbl](https://github.com/BaptisteCbl)
- [0Yassine0](https://github.com/0Yassine0)
- [Nico77310](https://github.com/Nico77310)
- [frapac](https://github.com/frapac)
- [AmielMetier](https://github.com/AmielMetier)
- [HediChennoufi](https://github.com/HediChennoufi)
- [BOCOP - A collection of examples](https://project.inria.fr/bocop/files/2017/05/Examples-BOCOP.pdf)
- [COPS: Large-Scale Optimization Problems](https://www.mcs.anl.gov/~more/cops) and [COPSBenchmark.jl](https://github.com/MadNLP/COPSBenchmark.jl)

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
