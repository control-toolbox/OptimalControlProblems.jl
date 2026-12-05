# Cron report: JuMP

<sub>`CronJuMP.yml` · weekly (Tuesday 04:00 UTC) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-01T04:19:22+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/46573866915
Commit: `e9e0004c7c11f27f2776bf3a798ecb2c73822752`
Julia: `1.13`
Package version: `0.5.0`

| platform | test | problem | modelings | status | outcome |
| --- | --- | --- | --- | --- | --- |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | balanced_field | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | beam | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | bioreactor | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | brachistochrone | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | bryson_denham | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | cart_pendulum | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | chain | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | dielectrophoretic_particle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | double_oscillator | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | ducted_fan | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | electric_vehicle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | glider | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | insurance | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | jackson | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | moonlander | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | mountain_car | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | robbins | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | robot | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | rocket | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | space_shuttle | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | steering | JuMP | valid | pass |
| cron-JuMP-1.13-ubuntu-latest | test_convergence solver=ipopt | vanderpol | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | balanced_field | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | beam | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | bioreactor | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | brachistochrone | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | bryson_denham | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | cart_pendulum | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | chain | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | dielectrophoretic_particle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | double_oscillator | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | ducted_fan | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | electric_vehicle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | glider | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | insurance | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | jackson | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | moonlander | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | mountain_car | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | robbins | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | robot | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | rocket | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | space_shuttle | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | steering | JuMP | valid | pass |
| cron-JuMP-1.13-windows-latest | test_convergence solver=ipopt | vanderpol | JuMP | valid | pass |

## Convergence (reported, not tested)

| platform | problem | modeling | configuration | result | reason | objective | iterations | time | gap | solution | change |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cron-JuMP-1.13-ubuntu-latest | balanced_field | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 771.011 | 17 | 0.115051 | 2.33249e-10 | best |  |
| cron-JuMP-1.13-ubuntu-latest | beam | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 8.88928 | 18 | 0.0273042 | 4.74394e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | bioreactor | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -12.9255 | 202 | 2.78958 | 0.000327787 | local |  |
| cron-JuMP-1.13-ubuntu-latest | brachistochrone | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.80293 | 18 | 0.202343 | 3.02973e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | bryson_denham | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 4.00014 | 16 | 0.023588 | 0.0 | best |  |
| cron-JuMP-1.13-ubuntu-latest | cart_pendulum | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.74397 | 306 | 3.54376 | 6.02436e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | chain | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 5.06858 | 14 | 0.103623 | 0.0 | best |  |
| cron-JuMP-1.13-ubuntu-latest | dielectrophoretic_particle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 7.81132 | 13 | 0.047768 | 4.41642e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | double_oscillator | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.000910923 | 5 | 0.0184116 | 6.24487e-12 | best |  |
| cron-JuMP-1.13-ubuntu-latest | ducted_fan | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1831.83 | 113 | 1.11894 | 7.66189e-8 | best |  |
| cron-JuMP-1.13-ubuntu-latest | electric_vehicle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1228.6 | 4 | 0.0412092 | 0.0 | best |  |
| cron-JuMP-1.13-ubuntu-latest | glider | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1247.98 | 100 | 27.6302 | 9.97938e-11 | best |  |
| cron-JuMP-1.13-ubuntu-latest | insurance | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -2.05921 | 95 | 1.10627 | 4.51664e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | jackson | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.191822 | 58 | 0.171993 | 9.40053e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | moonlander | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.96181 | 96 | 2.96601 | 9.15298e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | mountain_car | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 102.398 | 41 | 0.0713893 | 0.000161895 | local |  |
| cron-JuMP-1.13-ubuntu-latest | robbins | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 19.4666 | 18 | 0.0369273 | 8.49109e-9 | best |  |
| cron-JuMP-1.13-ubuntu-latest | robot | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 9.14113 | 15 | 0.169 | 1.62977e-7 | best |  |
| cron-JuMP-1.13-ubuntu-latest | rocket | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1.01284 | 21 | 0.240726 | 1.71069e-6 | best |  |
| cron-JuMP-1.13-ubuntu-latest | space_shuttle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.595875 | 116 | 5.79066 | 1.99977e-11 | best |  |
| cron-JuMP-1.13-ubuntu-latest | steering | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.554572 | 8 | 0.158404 | 2.00195e-16 | best |  |
| cron-JuMP-1.13-ubuntu-latest | vanderpol | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.04781 | 3 | 0.0373476 | 2.11913e-16 | best |  |
| cron-JuMP-1.13-windows-latest | balanced_field | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 771.011 | 17 | 0.14314 | 2.33249e-10 | best |  |
| cron-JuMP-1.13-windows-latest | beam | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 8.88928 | 18 | 0.0365374 | 4.74394e-8 | best |  |
| cron-JuMP-1.13-windows-latest | bioreactor | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -12.9255 | 202 | 3.45804 | 0.000327787 | local |  |
| cron-JuMP-1.13-windows-latest | brachistochrone | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.80293 | 18 | 0.173643 | 3.02973e-8 | best |  |
| cron-JuMP-1.13-windows-latest | bryson_denham | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 4.00014 | 16 | 0.0310579 | 0.0 | best |  |
| cron-JuMP-1.13-windows-latest | cart_pendulum | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.74397 | 383 | 5.52379 | 6.98995e-7 | best |  |
| cron-JuMP-1.13-windows-latest | chain | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 5.06858 | 14 | 0.123594 | 1.75232e-16 | best |  |
| cron-JuMP-1.13-windows-latest | dielectrophoretic_particle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 7.81132 | 13 | 0.0569638 | 4.41642e-8 | best |  |
| cron-JuMP-1.13-windows-latest | double_oscillator | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.000910923 | 5 | 0.0241488 | 6.24487e-12 | best |  |
| cron-JuMP-1.13-windows-latest | ducted_fan | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1831.83 | 109 | 1.5076 | 7.66189e-8 | best |  |
| cron-JuMP-1.13-windows-latest | electric_vehicle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1228.6 | 4 | 0.0438508 | 0.0 | best |  |
| cron-JuMP-1.13-windows-latest | glider | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1247.98 | 41 | 24.0112 | 1.03355e-10 | best |  |
| cron-JuMP-1.13-windows-latest | insurance | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -2.05921 | 88 | 1.48014 | 2.82062e-6 | best |  |
| cron-JuMP-1.13-windows-latest | jackson | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.191822 | 58 | 0.214151 | 9.40053e-7 | best |  |
| cron-JuMP-1.13-windows-latest | moonlander | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.96181 | 68 | 2.4887 | 9.15275e-7 | best |  |
| cron-JuMP-1.13-windows-latest | mountain_car | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 102.398 | 41 | 0.0915851 | 0.000161895 | local |  |
| cron-JuMP-1.13-windows-latest | robbins | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 19.4666 | 18 | 0.0470299 | 8.49109e-9 | best |  |
| cron-JuMP-1.13-windows-latest | robot | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 9.14113 | 15 | 0.388781 | 1.62977e-7 | best |  |
| cron-JuMP-1.13-windows-latest | rocket | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -1.01284 | 21 | 0.325216 | 1.71069e-6 | best |  |
| cron-JuMP-1.13-windows-latest | space_shuttle | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | -0.595875 | 116 | 6.36405 | 1.9997e-11 | best |  |
| cron-JuMP-1.13-windows-latest | steering | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 0.554572 | 8 | 0.189577 | 2.00195e-16 | best |  |
| cron-JuMP-1.13-windows-latest | vanderpol | JuMP | solver=ipopt | converged | LOCALLY_SOLVED | 1.04781 | 3 | 0.0560622 | 0.0 | best |  |
