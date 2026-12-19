# Cron report: JuMP

<sub>`CronJuMP.yml` · weekly (Tuesday 03:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-15T03:40:31+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403
Commit: `ab96d402fb4009a06eb26966dddc50cef2902483`
Julia: `1.13`
Package version: `0.6.1-beta`

| platform | test | problem | modelings | status | outcome |
| --- | --- | --- | --- | --- | --- |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | balanced_field | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | balanced_field | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | beam | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | beam | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | bioreactor | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | bioreactor | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | brachistochrone | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | brachistochrone | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | bryson_denham | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | bryson_denham | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | cart_pendulum | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | cart_pendulum | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | chain | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | chain | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | dielectrophoretic_particle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | dielectrophoretic_particle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | double_oscillator | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | double_oscillator | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | ducted_fan | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | ducted_fan | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | electric_vehicle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | electric_vehicle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | glider | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | glider | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | insurance | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | insurance | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | jackson | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | jackson | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | moonlander | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | moonlander | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | mountain_car | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | mountain_car | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | robbins | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | robbins | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | robot | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | robot | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | rocket | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | rocket | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | space_shuttle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | space_shuttle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | steering | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | steering | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | vanderpol | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | vanderpol | JuMP | valid | pass |

## Convergence (reported, not tested)

| platform | problem | modeling | configuration | result | reason | objective | iterations | time | gap | solution | change |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cron-JuMP-1.13-ubuntu-latest | balanced_field | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 771.011 | 17 | 0.114527 | 2.33249e-10 | best |  |
| cron-JuMP-1.13-windows-latest | balanced_field | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 771.011 | 17 | 0.178792 | 2.33249e-10 | best |  |
| cron-JuMP-1.13-ubuntu-latest | beam | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 8.88928 | 18 | 0.0443889 | 4.74394e-8 | best |  |
| cron-JuMP-1.13-windows-latest | beam | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 8.88928 | 18 | 0.085996 | 4.76265e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | bioreactor | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -12.9255 | 202 | 2.38482 | 0.000327787 | local |  |
| cron-JuMP-1.13-windows-latest | bioreactor | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -12.9255 | 190 | 3.68938 | 0.000327787 | local |  |
| cron-JuMP-1.13-ubuntu-latest | brachistochrone | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.80293 | 18 | 0.161106 | 3.02973e-8 | best |  |
| cron-JuMP-1.13-windows-latest | brachistochrone | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.80293 | 18 | 0.282844 | 3.02973e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | bryson_denham | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 4.00014 | 16 | 0.0407339 | 0.0 | best |  |
| cron-JuMP-1.13-windows-latest | bryson_denham | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 4.00014 | 16 | 0.0770104 | 2.22037e-16 | best |  |
| cron-JuMP-1.13-ubuntu-latest | cart_pendulum | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.74397 | 306 | 2.95094 | 6.02436e-8 | best |  |
| cron-JuMP-1.13-windows-latest | cart_pendulum | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.74397 | 378 | 5.15226 | 6.90592e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | chain | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 5.06858 | 14 | 0.124101 | 0.0 | best |  |
| cron-JuMP-1.13-windows-latest | chain | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 5.06858 | 14 | 0.197266 | 5.25697e-16 | best |  |
| cron-JuMP-1.13-ubuntu-latest | dielectrophoretic_particle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 7.81132 | 13 | 0.0637478 | 4.41642e-8 | best |  |
| cron-JuMP-1.13-windows-latest | dielectrophoretic_particle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 7.81132 | 13 | 0.0957493 | 4.41642e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | double_oscillator | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.000910923 | 5 | 0.0358686 | 6.24487e-12 | best |  |
| cron-JuMP-1.13-windows-latest | double_oscillator | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.000910923 | 5 | 0.0514484 | 6.24475e-12 | best |  |
| cron-JuMP-1.13-ubuntu-latest | ducted_fan | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1831.83 | 113 | 1.09785 | 7.66189e-8 | best |  |
| cron-JuMP-1.13-windows-latest | ducted_fan | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1831.83 | 113 | 1.73899 | 5.07636e-9 | best |  |
| cron-JuMP-1.13-ubuntu-latest | electric_vehicle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1228.6 | 4 | 0.0583961 | 0.0 | best |  |
| cron-JuMP-1.13-windows-latest | electric_vehicle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1228.6 | 4 | 0.0836801 | 1.85067e-16 | best |  |
| cron-JuMP-1.13-ubuntu-latest | glider | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1247.98 | 100 | 27.2913 | 9.97938e-11 | best |  |
| cron-JuMP-1.13-windows-latest | glider | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1247.98 | 104 | 35.305 | 1.01905e-10 | best |  |
| cron-JuMP-1.13-ubuntu-latest | insurance | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -2.05921 | 95 | 1.1134 | 4.51664e-7 | best |  |
| cron-JuMP-1.13-windows-latest | insurance | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -2.05921 | 86 | 1.44772 | 2.82068e-6 | best |  |
| cron-JuMP-1.13-ubuntu-latest | jackson | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.191822 | 58 | 0.190459 | 9.40053e-7 | best |  |
| cron-JuMP-1.13-windows-latest | jackson | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.191822 | 58 | 0.323181 | 9.40053e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | moonlander | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.96181 | 96 | 2.66776 | 9.15298e-7 | best |  |
| cron-JuMP-1.13-windows-latest | moonlander | JuMP | solver=ipopt | not_converged | ITERATION_LIMIT | 0.961872 | 1000 | 40.2727 | 6.35122e-5 |  |  |
| cron-JuMP-1.13-ubuntu-latest | mountain_car | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 102.398 | 41 | 0.094439 | 0.000161895 | local |  |
| cron-JuMP-1.13-windows-latest | mountain_car | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 102.398 | 41 | 0.137587 | 0.000161895 | local |  |
| cron-JuMP-1.13-ubuntu-latest | robbins | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 19.4666 | 18 | 0.0552208 | 8.49109e-9 | best |  |
| cron-JuMP-1.13-windows-latest | robbins | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 19.4666 | 18 | 0.0843995 | 8.49109e-9 | best |  |
| cron-JuMP-1.13-ubuntu-latest | robot | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 9.14113 | 15 | 0.181077 | 1.62977e-7 | best |  |
| cron-JuMP-1.13-windows-latest | robot | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 9.14113 | 15 | 0.31925 | 1.62977e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | rocket | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1.01284 | 21 | 0.240349 | 1.71069e-6 | best |  |
| cron-JuMP-1.13-windows-latest | rocket | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1.01284 | 21 | 0.410048 | 1.71069e-6 | best |  |
| cron-JuMP-1.13-ubuntu-latest | space_shuttle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.595875 | 116 | 5.70447 | 1.99977e-11 | best |  |
| cron-JuMP-1.13-windows-latest | space_shuttle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.595875 | 116 | 6.47194 | 1.99983e-11 | best |  |
| cron-JuMP-1.13-ubuntu-latest | steering | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.554572 | 8 | 0.17176 | 2.00195e-16 | best |  |
| cron-JuMP-1.13-windows-latest | steering | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.554572 | 8 | 0.334198 | 2.00195e-16 | best |  |
| cron-JuMP-1.13-ubuntu-latest | vanderpol | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.04781 | 3 | 0.0553293 | 2.11913e-16 | best |  |
| cron-JuMP-1.13-windows-latest | vanderpol | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.04781 | 3 | 0.0799916 | 0.0 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| balanced_field | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| beam | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| bioreactor | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| brachistochrone | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| bryson_denham | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| cart_pendulum | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| chain | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| dielectrophoretic_particle | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| double_oscillator | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| ducted_fan | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| electric_vehicle | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| glider | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| insurance | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| jackson | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| moonlander | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| mountain_car | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| robbins | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| robot | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| rocket | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| space_shuttle | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| steering | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
| vanderpol | 2026-12-15 03:40 (this run) | [49453567403](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49453567403) |
