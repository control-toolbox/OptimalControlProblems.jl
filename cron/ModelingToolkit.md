# Cron report: ModelingToolkit

<sub>`CronModelingToolkit.yml` · weekly (Monday 02:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-14T03:06:08+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544
Commit: `503cebc3e2befba12bf035e42187f4827bdd9fcf`
Julia: `1.13`
Package version: `0.6.0-beta`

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
| cron-ModelingToolkit-1.13-ubuntu-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 28.8507 | 3.99242e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | beam | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 8.89866 | 11 | 25.6948 | 0.0 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 266 | 48.8842 | 5.61807e-10 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | bioreactor | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -12.9174 | 312 | 45.6569 | 2.29112e-9 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 26.5377 | 4.43684e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | bryson_denham | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 4.00365 | 13 | 22.7668 | 0.0 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 281 | 23.9118 | 2.46143e-11 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | chain | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 5.06859 | 745 | 30.1383 | 2.81985e-11 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 11.7624 | 3.45122e-15 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | double_oscillator | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 0.000911035 | 16 | 10.063 | 2.38016e-15 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 22.5374 | 1.55026e-13 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | electric_vehicle | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1229.08 | 9 | 19.9931 | 4.95786e-14 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 82 | 43.7614 | 2.32999e-14 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | jackson | ModelingToolkit | shooting=single solver=ipopt | converged | Success | -0.191789 | 105 | 40.2016 | 7.93063e-13 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 34.3165 | 5.53815e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | mountain_car | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 102.64 | 32 | 29.7009 | 2.76907e-16 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 16 | 25.932 | 8.8014e-11 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | robbins | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 20.3006 | 15 | 23.5205 | 3.19465e-11 | best |  |
| cron-ModelingToolkit-1.13-ubuntu-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 10.7208 | 4.23788e-16 | best |  |
| cron-ModelingToolkit-1.13-windows-latest | vanderpol | ModelingToolkit | shooting=single solver=ipopt | converged | Success | 1.0479 | 11 | 9.81664 | 2.11894e-16 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| beam | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| bioreactor | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| bryson_denham | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| chain | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| double_oscillator | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| electric_vehicle | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| jackson | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| mountain_car | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| robbins | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
| vanderpol | 2026-12-14 03:06 (this run) | [49197382544](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/49197382544) |
