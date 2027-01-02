# Cron report: ModelingToolkit

<sub>`CronModelingToolkit.yml` · weekly (Monday 02:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-28T03:09:53+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744
Commit: `db640ab20b468700bb8a789df8fa219b56319ed4`
Julia: `1.13`
Package version: `0.6.2`

| platform | test | problem | modelings | status | outcome |
| --- | --- | --- | --- | --- | --- |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | beam | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | beam | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | bioreactor | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | bioreactor | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | bryson_denham | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | bryson_denham | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | chain | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | chain | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | double_oscillator | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | double_oscillator | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | electric_vehicle | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | electric_vehicle | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | jackson | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | jackson | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | mountain_car | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | mountain_car | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | robbins | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | robbins | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-ubuntu-latest | test_convergence shooting=single solver=ipopt | vanderpol | ModelingToolkit | valid | pass |
| cron-ModelingToolkit-1.13-windows-latest | test_convergence shooting=single solver=ipopt | vanderpol | ModelingToolkit | valid | pass |

## Convergence (reported, not tested)

| platform | problem | modeling | configuration | result | reason | objective | iterations | time | gap | solution | change |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cron-ModelingToolkit-1.13-ubuntu-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 20.5705 | 3.99242e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 33.5675 | 0.0 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 266 | 30.193 | 5.61807e-10 | best | gained |
| cron-ModelingToolkit-1.13-windows-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 330 | 55.358 | 1.63794e-9 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 17.3109 | 4.43684e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 29.5297 | 6.65527e-16 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 281 | 16.7254 | 2.46143e-11 | best | gained |
| cron-ModelingToolkit-1.13-windows-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 303 | 28.5196 | 7.76504e-11 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 8.03592 | 2.38016e-15 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 12.3875 | 2.14214e-15 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 17.1416 | 1.03227e-13 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 24.5083 | 2.32354e-13 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 82 | 34.9374 | 2.32999e-14 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 82 | 63.8722 | 9.84093e-15 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 26.7014 | 5.53815e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 45.8191 | 5.53815e-16 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 16 | 18.5883 | 8.8014e-11 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 16 | 30.7064 | 8.80548e-11 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 7.59226 | 4.23788e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 12.4936 | 6.35682e-16 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| beam | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| bioreactor | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| bryson_denham | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| chain | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| double_oscillator | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| electric_vehicle | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| jackson | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| mountain_car | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| robbins | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
| vanderpol | 2026-12-28 03:09 (this run) | [52207825744](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/52207825744) |
