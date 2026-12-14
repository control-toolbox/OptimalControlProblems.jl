# The problems and their modelings

How the problems are stored, and how to add a problem or a modeling. Nothing here lists the
problems: the lists are computed from the files.

## Layout

```text
ext/
├── MetaData/<problem>.jl          # metadata of every problem: one file each
├── MetaData/<problem>.md          # description of every problem, next to its metadata
├── MetaData/references/<problem>.toml  # reference objectives, generated (tools/references)
├── <Modeling>Models/<problem>.jl  # the problem in a modeling, one directory per modeling
├── JuMPModels.jl                  # extension of the JuMP modeling
├── ModelingToolkitModels.jl       # extension of the ModelingToolkit modeling
├── OptimalControlExt.jl           # extension of the OptimalControl modelings
└── OptimalControlModelsExt.jl     # extension of the OptimalControlModels modeling, which has
                                   # no directory: it reads the files of OptimalControlModels/
```

- A problem **exists** in a modeling when its file `<Modeling>Models/<problem>.jl` does. This is
  the only source of truth: `problems(backend)` reads it, and no list of problems is written by
  hand anywhere (a test checks it).
- The modelings are listed once, in `MODELING_SPECS` (`src/Modelings/backends.jl`): name,
  backend type, directory, weak dependency, source.
- The directory `OptimalControlModels/` is that of the **OptimalControl** modeling. The modeling
  named OptimalControlModels (the package OptimalControlModels.jl) has no file of its own: its
  `source` is OptimalControl, its extension includes the same files with the `@def` of
  OptimalControlModels, and a problem has the same status in both, so `:status` never names it.
- Each modeling returns the most abstract object it can represent: OptimalControl returns the
  continuous problem (`Problem`), JuMP a discretized model.

## Add a problem

0. **Skeleton**: `julia --project tools/new/problem.jl new <problem> <modelings...>` writes
   the files of the steps below from the templates of `tools/new/templates/`, an example
   problem in each modeling given, `:draft`; `add <problem> <modelings...>` adds a modeling
   to an existing problem (a model file, a `:draft` status). Their `TODO`s mark what to write
   in place of the example; the linter (step 4) fails until none is left. A new modeling of
   the package needs its template there (a test checks it).
1. **Metadata**, `MetaData/<problem>.jl`: an `OrderedDict`, the value of the file (it defines
   no name), with
   - `:grid_size`, the default number of steps;
   - `:parameters`, a `NamedTuple` of the default parameters, or `nothing`; every bound of
     the problem is one of them, never a number written in a model;
   - `:parameter_info`, the unit (`nothing` if none) and the meaning of each parameter, in
     their order, shown on the page of the problem;
   - `:status`, one entry per modeling where the problem has a file, `:draft` to start with;
   - `:init`, the initial guess shared by every modeling, a function of the parameters
     returning `(state=…, control=…, variable=…)`;
   - optionally `:notes` (why a modeling is a draft), `:reference_solution` (the analytic
     solution of the continuous problem, see `src/Metadata/solutions.jl`) and `:grid_sizes`
     (the grid in a modeling where the default of the modeling does not suit the problem:
     `grid_size_data(problem, backend)` reads `:grid_size`, but ModelingToolkit, solved by
     shooting, takes a coarser one).

   The schema is `METADATA_SCHEMA` in `src/Metadata/loading.jl`, checked when the
   package loads.
2. **Description**, `MetaData/<problem>.md`, next to the metadata: the problem in words, then
   the sections `### Mathematical formulation`, `### Qualitative behaviour` (optional),
   `### Characteristics` (what cannot be computed: the page shows the dimensions and the kinds
   of constraints) and `### References`, with at least one entry. No parameters section: the
   page generates it from the metadata.
3. **Models**: one file per modeling, `<Modeling>Models/<problem>.jl`. Copy the file of a
   problem with the same features (kind of cost, free times, constraints) in the same modeling:
   - OptimalControl: a method `OptimalControlProblems.<problem>(::OptimalControlBackend;
     parameters, init)` that writes the model with `@def` and returns
     `OptimalControlProblems.Problems._problem(…)`. OptimalControlModels reads the same file:
     use the syntax both packages accept, and define a function used in the model before it;
   - scalarized OptimalControl: the same model with scalar components only;
   - JuMP: a method that declares the problem as `ProblemData` (continuous functions, no
     discretization) and calls `build`; the schemes are written once, in
     `JuMPModels/schemes/`;
   - ModelingToolkit: a method that writes the continuous model with ModelingToolkit.jl
     (`@variables`, `Differential`, `Symbolics.Integral`, `System`) and returns `_problem(…)`.
4. **Lint it**: `julia --project tools/lint/problems.jl <problem>` checks what the steps above
   ask, the same way for every problem: the files and a status per model file, the outline and
   sources of the description, `:parameter_info`, and in each model file the method and its
   keywords, the draft warning, `parameters_data`, `_initial_guess`, the parameters it reads
   (all used, all of the problem) and no bound written in the code (a bound is a parameter).
   Its report also lists what other tools check (☑️) and what is left to check by hand (ℹ️):
   no failure does not mean the problem is right. The ℹ️ list is a checklist: paste it in the
   pull request and tick each box, or say why not. `test_lint` runs the linter on every
   problem.
5. **Test it**: `Pkg.test(; test_args=["problem=<problem>"])` runs every test on this problem
   only (see `test/README.md`). The consistency tests check the files and the metadata; the
   smoke tests that it builds and runs; the equivalence tests that two modelings give the same
   NLP.
6. **Valid**: once the tests pass in a modeling, set its status to `:valid`. A problem valid in
   one modeling only needs a reference objective (the comparison rule, checked).
7. **Reference objective**: computed from the convergence crons by
   `tools/references/update.jl` (see `tools/references/README.md`).

The documentation page of the problem is generated from these files: nothing to write in
`docs/`.

## Add a modeling

1. A backend type and an entry in `MODELING_SPECS` (`src/Modelings/backends.jl`).
2. A directory `ext/<Modeling>Models/` and the extension that includes its files, declared in
   `Project.toml` (`[weakdeps]`, `[extensions]`). A modeling can also take its files, and its
   statuses, from another one: `source` in its entry names it, and it then has no directory, no
   template in `tools/new/templates/` and nothing in the metadata (see
   `OptimalControlModelsExt.jl`). Elsewhere `source` is `nothing`.
3. A test environment, `test/suite/<Modeling>/` (see `test/README.md`).
4. A **documentation adapter** in `docs/modelings.jl`: display name, one-sentence summary,
   packages to load, the code to get and solve a problem, the first line of the model in a
   problem file, the modeling it is checked equal to, and whether the crons solve it. Every page loops over the
   modelings: the new one then appears on the Installation page, on every problem page (its
   own tab, and in the comparison) and on the Status page, without other change. The build
   fails if a modeling has no adapter.
