# Cron report: OptimalControl-robustness

<sub>`CronRobustness.yml` · weekly (Saturday 07:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-19T08:26:22+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896
Commit: `694f562ba37570384b6803d11902327b92e41629`
Julia: `1.13`
Package version: `0.6.2`

| platform | test | problem | modelings | status | outcome |
| --- | --- | --- | --- | --- | --- |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | balanced_field | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | beam | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | bioreactor | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | brachistochrone | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | bryson_denham | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | cart_pendulum | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | chain | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | dielectrophoretic_particle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | double_oscillator | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | ducted_fan | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | electric_vehicle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | glider | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | insurance | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | jackson | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | moonlander | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | mountain_car | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | robbins | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | robot | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | rocket | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | space_shuttle | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | steering | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=0.001 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp mu_init=1.0e-5 | vanderpol | OptimalControl | valid | pass |
| cron-OptimalControl-robustness-1.13-windows-latest | test_robustness modeler=exa solver=madnlp barrier=loqo | vanderpol | OptimalControl | valid | pass |

## Convergence (reported, not tested)

| platform | problem | modeling | configuration | result | reason | objective | iterations | time | gap | solution | change |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 28.9336 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.11641 | 2.33432e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.509499 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 19.9313 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.103567 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 0.962812 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 39.3279 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.45359 | 2.33436e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.752134 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 26.0179 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.142494 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 1.50862 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 27.5712 | 4.76084e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.05754 | 3.06742e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.341515 | 4.49848e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 11.7968 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.025047 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 0.917553 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 36.8345 | 4.76101e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.4434 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.389121 | 4.4985e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 16.3247 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.030054 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 1.40943 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 30.3653 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 190 | 3.01836 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 1.8039 | 2.74772e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 165 | 17.379 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 151 | 0.560657 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 126 | 1.39361 | 0.000287928 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 37.7989 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 183 | 3.81764 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 2.32501 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 165 | 21.2564 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 151 | 0.604187 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 126 | 1.62991 | 0.000287928 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 27.7777 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.17082 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.406819 | 3.69472e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 12.7622 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.541 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 4.43725 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 34.9398 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.41482 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.556502 | 4.9263e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 15.5121 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.70609 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 6.41691 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 27.511 | 6.39775e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.03001 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.348671 | 6.6611e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 11.7415 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0260103 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 0.913943 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 34.5631 | 6.40653e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.34011 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.391785 | 1.11018e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 14.3716 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0288201 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 1.12995 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 539 | 36.2959 | 1.23032e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 443 | 6.39359 | 1.28285e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 282 | 3.32491 | 1.23531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 37.5145 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 385 | 2.06619 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 265 | 1.99716 | 1.45815e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 477 | 45.3375 | 1.23026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 391 | 7.36389 | 1.14399e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 326 | 5.26913 | 1.23533e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 46.0787 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 385 | 2.81666 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 265 | 2.54551 | 1.45815e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 26.8276 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.11803 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.354456 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 12.4112 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.0272848 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.915763 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 33.9162 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.39498 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.459037 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 15.4721 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.029425 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 1.16514 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 27.6163 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.09607 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.347335 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 12.6285 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0183584 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 0.914034 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 35.4661 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.41396 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.46053 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 15.6919 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0253785 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 1.22597 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 28.661 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.11152 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.356071 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 13.8803 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0167749 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.974262 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 36.4885 | 4.76089e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.42352 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.518286 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 17.4595 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0232592 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 1.14188 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 30.4225 | 3.32627e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 90 | 1.92845 | 5.09666e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 78 | 0.930966 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 86 | 17.6178 | 4.99872e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 200 | 0.828652 | 5.00032e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.18784 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 38.8122 | 3.32654e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 93 | 2.66917 | 7.65671e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 81 | 1.24888 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 86 | 22.196 | 4.99872e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 200 | 1.20556 | 5.00032e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.56603 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 28.5241 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.07139 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.326775 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 13.6019 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.00881746 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.897316 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 36.3957 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.37505 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.428379 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 16.931 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.0105268 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 1.12966 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 226 | 73.3804 | 9.98259e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 54 | 26.2831 | 9.25543e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 55.24 | 3.28504e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 81.0523 | 3.62201e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.196467 | 2.26667e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.36163 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 133 | 103.616 | 9.98485e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 35 | 33.4886 | 5.37289e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 85.3967 | 3.28482e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 102.568 | 3.62201e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.255284 | 2.26667e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.65211 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 31.9992 | 2.1566e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.12723 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 184 | 2.37935 | 2.86379e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | -1.93504 | 1000 | 23.0757 | 0.0603005 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 232 | 1.3683 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.3823 | 4.32027e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 39.9618 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.75392 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 249 | 4.3075 | 2.98541e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | -1.93504 | 1000 | 28.625 | 0.0603005 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 232 | 1.85109 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.7238 | 4.32027e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 27.2712 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.2997 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.410098 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 14.02 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.16395 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.10619 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 33.7289 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.62523 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.516936 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 16.9525 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.175861 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.31376 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 41 | 31.106 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.96181 | 71 | 2.99834 | 9.15257e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 59 | 2.04691 | 7.32984e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 17.4499 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.208294 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.10954 | 4.64386e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 97 | 40.8011 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | not_converged | max_iter | 0.962127 | 1000 | 38.3391 | 0.000328197 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 62 | 2.72217 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 21.3088 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.289234 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.36279 | 4.64386e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 27.0961 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.0656 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.424372 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 11.8956 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0633454 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 0.928794 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 33.8172 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.52763 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.497827 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 14.6211 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.068684 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 1.19219 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 28.0876 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.09796 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.353508 | 3.65005e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 11.9959 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0391743 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 0.973126 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 34.6867 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.32536 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.436963 | 5.47508e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 14.5147 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0433409 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 1.14241 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 28.5465 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.18997 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.432175 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 16.5715 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0669222 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.03396 | 1.31552e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 35.4677 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.45085 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.539276 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 20.0059 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0930487 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.27949 | 1.31552e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 28.7873 | 2.11273e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.25385 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.580114 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 15.3274 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.108621 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 0.968463 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 35.7632 | 2.11251e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.52777 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.709376 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 18.5953 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.122596 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 1.14974 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 31.7726 | 6.0134e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 4.76592 | 1.99953e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 3.37773 | 2.60845e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 48.5833 | 1.5192e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.25955 | 1.80423e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 99.2435 | 4.42788e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 39.2031 | 6.01331e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 5.71763 | 1.99977e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 4.0583 | 4.28532e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 61.3306 | 1.5192e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.66755 | 1.80423e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 149.674 | 4.42788e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 27.8129 | 4.36825e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.13866 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.408719 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 13.122 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0565131 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 0.933844 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 35.0387 | 4.36624e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.43475 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.518847 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 15.9893 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0430057 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 1.12313 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 28.1224 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.07046 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.333902 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 12.5648 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.00737677 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.904382 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 35.166 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.38033 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.424439 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 15.4089 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.0087658 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 1.08925 | 2.96678e-15 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| balanced_field | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| beam | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| bioreactor | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| brachistochrone | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| bryson_denham | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| cart_pendulum | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| chain | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| dielectrophoretic_particle | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| double_oscillator | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| ducted_fan | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| electric_vehicle | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| glider | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| insurance | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| jackson | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| moonlander | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| mountain_car | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| robbins | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| robot | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| rocket | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| space_shuttle | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| steering | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
| vanderpol | 2026-12-19 08:26 (this run) | [50457781896](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/50457781896) |
