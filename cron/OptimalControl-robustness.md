# Cron report: OptimalControl-robustness

<sub>`CronRobustness.yml` · weekly (Saturday 07:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-12T08:07:07+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933
Commit: `04a232f3d02afa538a25c492b9bd19e63133948d`
Julia: `1.13`
Package version: `0.5.0`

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
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 28.5145 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.06557 | 2.33432e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.527632 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 19.2717 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.0932209 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 0.947405 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 26.6005 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 0.968708 | 2.33436e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.48205 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 16.5081 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.082312 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 0.810737 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 28.0289 | 4.76084e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.28175 | 3.06742e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.297683 | 4.49848e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 11.7097 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.0206114 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 0.926749 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 25.4242 | 4.76101e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.00183 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.278937 | 4.4985e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 10.6985 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.0204056 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 0.881551 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 31.5251 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 190 | 3.01499 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 1.70971 | 2.74772e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 165 | 17.4007 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 151 | 0.466853 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 126 | 1.35459 | 0.000287928 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 30.399 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 183 | 3.17416 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 2.01887 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 165 | 15.8623 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 151 | 0.436795 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 126 | 1.30712 | 0.000287928 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 28.3678 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.1497 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.406744 | 3.69472e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 12.3169 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.30468 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 5.10318 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 29.2157 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.14996 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.484809 | 4.9263e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 13.0632 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.42965 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 3.608 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 26.579 | 6.39775e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.01948 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.298417 | 6.6611e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 11.1838 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0207974 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 0.889228 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 25.5653 | 6.40653e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 0.992902 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.267864 | 1.11018e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 10.5344 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0222697 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 0.871333 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 539 | 34.4815 | 1.23032e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 443 | 5.83808 | 1.28285e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 282 | 3.14893 | 1.23531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 35.4908 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 385 | 1.63884 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 265 | 1.73338 | 1.45815e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 477 | 34.3856 | 1.23026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 391 | 5.85595 | 1.14399e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 326 | 4.39599 | 1.23533e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 32.497 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 385 | 1.72588 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 265 | 1.67637 | 1.45815e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 25.5077 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.03825 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.343556 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 11.7297 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.021309 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.921044 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 24.7504 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.998545 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.343253 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 10.6815 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.0206062 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.788912 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 27.0678 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.10263 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.346531 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 12.2654 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0163012 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 0.902328 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 25.6053 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.02564 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.475748 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 10.6804 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0147003 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 0.772182 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 27.4314 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.13391 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.363137 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 13.3581 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0153874 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.968187 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 27.1251 | 4.76089e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.04373 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.351089 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 12.6954 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0160168 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.934498 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 29.2416 | 3.32627e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 90 | 1.81901 | 5.09666e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 78 | 0.876005 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 86 | 16.8789 | 4.99872e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 200 | 0.731344 | 5.00032e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.12739 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 29.8259 | 3.32654e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 93 | 2.04197 | 7.65671e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 81 | 1.01856 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 86 | 16.4964 | 4.99872e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 200 | 0.8784 | 5.00032e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.15211 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 27.9644 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.11698 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.31757 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 13.2347 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.00825414 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.900368 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 30.1488 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.09431 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.331183 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 13.1187 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.0082097 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.900078 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 226 | 85.5388 | 9.98259e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 54 | 34.6693 | 9.25543e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 73.5094 | 3.28504e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 81.7455 | 3.62201e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.183434 | 2.26667e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.32021 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 133 | 63.9581 | 9.98485e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 35 | 16.2036 | 5.37289e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 38.6472 | 3.28482e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 76.4013 | 3.62201e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.169882 | 2.26667e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.29341 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 31.4274 | 2.1566e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 1.92919 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 184 | 2.04732 | 2.86379e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | -1.93504 | 1000 | 21.3062 | 0.0603005 |  | lost |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 232 | 1.19962 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.31229 | 4.32027e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 32.5212 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.16999 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 249 | 3.37437 | 2.98541e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | -1.93504 | 1000 | 21.7186 | 0.0603005 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 232 | 1.31373 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.3142 | 4.32027e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 25.6369 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.47907 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.382075 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 13.3753 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.131449 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.11867 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 28.1248 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.38438 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.450588 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 13.9037 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.13322 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.08445 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 41 | 30.4193 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.96181 | 71 | 2.74247 | 9.15257e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 59 | 1.876 | 7.32984e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 16.8643 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.204348 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.07749 | 4.64386e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 97 | 32.3817 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | not_converged | max_iter | 0.962127 | 1000 | 31.0822 | 0.000328197 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 62 | 2.24753 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 17.1722 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.200569 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.13542 | 4.64386e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 25.8219 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.09465 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.395623 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 11.2389 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0487754 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 0.927468 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 29.0095 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.00569 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.426564 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 11.0174 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.050044 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 0.912504 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 27.2958 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.08827 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.338613 | 3.65005e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 11.4857 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0318484 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 0.913093 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 27.9574 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.11894 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.365175 | 5.47508e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 11.5736 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0332142 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 0.929366 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 27.8981 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.16834 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.413722 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 16.0624 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0626032 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 0.996985 | 1.31552e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 27.7945 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.16923 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.464309 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 15.0446 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0667645 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 0.963334 | 1.31552e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 27.5901 | 2.11273e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.234 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.550207 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 14.6906 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.0966135 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 0.928387 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 29.7288 | 2.11251e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.23079 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.60989 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 14.2029 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.09193 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 0.89447 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 30.9511 | 6.0134e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 4.31728 | 1.99953e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 3.05236 | 2.60845e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 48.1829 | 1.5192e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.14401 | 1.80423e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 131.79 | 4.42788e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 31.8173 | 6.01331e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 5.65807 | 1.99977e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 4.23793 | 4.28532e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 44.5125 | 1.5192e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.14527 | 1.80423e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 85.3959 | 4.42788e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 27.4558 | 4.36825e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.11637 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.403808 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 12.8554 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0292682 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 0.919352 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 27.3726 | 4.36624e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.13677 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.398591 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 12.2275 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0285437 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 0.90601 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 27.9214 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.06674 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.329629 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 12.1225 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.00674822 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.881652 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 27.3657 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.04384 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.338993 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 11.757 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.0063908 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.86571 | 2.96678e-15 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| balanced_field | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| beam | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| bioreactor | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| brachistochrone | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| bryson_denham | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| cart_pendulum | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| chain | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| dielectrophoretic_particle | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| double_oscillator | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| ducted_fan | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| electric_vehicle | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| glider | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| insurance | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| jackson | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| moonlander | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| mountain_car | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| robbins | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| robot | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| rocket | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| space_shuttle | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| steering | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
| vanderpol | 2026-12-12 08:07 (this run) | [48945137933](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/48945137933) |
