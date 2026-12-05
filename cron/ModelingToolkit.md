# Cron report: ModelingToolkit

<sub>`CronModelingToolkit.yml` · daily (04:00 UTC), a rotation with a budget of 1 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-05T04:52:20+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678
Commit: `9308d16632644a8664676bd07344fde4c6bcbfcb`
Julia: `1.13`
Package version: `0.5.0`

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
| cron-ModelingToolkit-1.13-ubuntu-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 21.1582 | 0.00109876 |  |  |
| cron-ModelingToolkit-1.13-windows-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 28.6303 | 0.00109876 |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 245 | 31.5271 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 307 | 42.9581 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 17.8034 | 0.00091242 |  |  |
| cron-ModelingToolkit-1.13-windows-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 24.8929 | 0.00091242 |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 135 | 15.6145 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 213 | 23.4013 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 7.87477 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 10.9933 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 15.4911 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 21.94 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 82 | 30.5157 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 82 | 46.8423 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 23.8343 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 34.3916 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 15 | 18.0342 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 16 | 25.7141 |  |  |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 7.71248 |  |  |  |
| cron-ModelingToolkit-1.13-windows-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 10.6004 |  |  |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| beam | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| bioreactor | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| bryson_denham | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| chain | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| double_oscillator | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| electric_vehicle | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| jackson | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| mountain_car | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| robbins | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
| vanderpol | 2026-12-05 04:52 (this run) | [47476425678](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/47476425678) |
