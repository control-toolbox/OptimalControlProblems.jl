# [Developers](@id developers)

How the collection is built, tested and documented. The procedures live next to the code they
describe, in READMEs, so that they change with it; this page says where to find them.

## The principle

**What can be computed is generated or checked, never maintained by hand.** The availability of
a problem in a modeling is the presence of its file; the features are computed from the model;
the reference objectives from the results of the crons; the documentation pages from the files
of each problem. A test checks that no list of problems is written by hand.

## Where to read

| I want to | Read |
| :--- | :--- |
| add a problem, or a modeling | [`ext/README.md`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/ext/README.md) |
| run the tests, or add one | [`test/README.md`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/test/README.md) |
| know what the crons do, and handle the issues they open | [`.github/workflows/README.md`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/.github/workflows/README.md) |
| compute the reference objectives again | [`tools/references/README.md`](https://github.com/control-toolbox/OptimalControlProblems.jl/blob/main/tools/references/README.md) |
| know the NLP of each JuMP scheme | [JuMP schemes](@ref jump-schemes) |
| follow the conventions of the ecosystem | [ct-conventions](https://github.com/control-toolbox/ct-conventions) and `AGENTS.md` |

## Three kinds of tests

| Kind | When | Fails on |
| :--- | :--- | :--- |
| Does not break | every pull request, small grid, a few iterations | an exception or a non-finite objective |
| Same problem | every pull request, no solve | two modelings that give different NLPs (for ModelingToolkit: a different continuous problem) |
| Convergence | the weekly crons, or on demand (label `test convergence`) | nothing: the solver status and the gap to the reference of the modeling are reported |

The convergence results feed the reference objectives and the problem pages, and the
[Status](@ref problems-status) page shows the latest reports.

## The documentation

The problem pages, the Status page and the API Reference are generated at each build;
`docs/modelings.jl` holds what the pages need to know about each modeling. The build solves
nothing for the problem pages: their results come from the crons. To build it locally:

```bash
julia --project=docs docs/make.jl
npx serve docs/build/1 --listen 5173
```

`make.jl` clears `docs/build/` before it builds, so a server on it shows nothing until the
build ends. To keep the previous site browsable meanwhile, serve the preview once and rebuild
through it; the preview is replaced only when a build succeeds:

```bash
docs/preview.sh serve          # http://localhost:5175, in its own terminal
docs/preview.sh build          # after each change; prints "preview updated"
```

To check one page, build it alone: the other pages are put in draft mode, so their code does
not run, and a failing page is easy to find. The build runs in a copy of the repository, with
your uncommitted changes: your pages are not touched, and `docs/preview.sh build` can run at
the same time. The log of each page, the page as built and a summary (with the errors a
`@repl` block shows, which do not fail the build) are written to `docs/build-pages/`:

```bash
docs/build-pages.sh guide/compare.md    # one or more pages
docs/build-pages.sh --check            # every page in draft: no code runs, a broken reference fails
```
