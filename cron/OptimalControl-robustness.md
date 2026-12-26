# Cron report: OptimalControl-robustness

<sub>`CronRobustness.yml` · weekly (Saturday 07:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2026-12-26T08:04:00+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979
Commit: `db640ab20b468700bb8a789df8fa219b56319ed4`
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
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 34.5771 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.36589 | 2.33432e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.67365 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 24.1916 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.131841 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 1.35541 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 38.899 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.50471 | 2.33436e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.740792 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 27.4177 | 2.84582e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.13803 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 1.50349 | 2.43048e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 34.57 | 4.76084e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.35495 | 3.06742e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.432126 | 4.49848e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 14.9093 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.0293863 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 1.17395 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 39.5709 | 4.76101e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.55415 | 3.78481e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.472169 | 4.4985e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 17.8804 | 2.11844e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 20 | 0.0325269 | 1.96424e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 27 | 1.31878 | 2.81235e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 38.1455 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 190 | 4.06396 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 2.4516 | 2.74772e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 165 | 21.6111 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 151 | 0.68318 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 126 | 1.85748 | 0.000287928 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 41.1847 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 188 | 4.70013 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 2.65696 | 8.24315e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9294 | 178 | 23.8103 | 2.02141e-5 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9262 | 149 | 0.711489 | 0.000269725 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.9259 | 129 | 1.9807 | 0.000289561 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 34.4117 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.38134 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.507839 | 3.69472e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 16.1554 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.8631 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 6.65607 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 37.2689 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.54184 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.566584 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 18.2183 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 2.07047 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 5.75236 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 33.9937 | 6.39775e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.27687 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.385413 | 6.6611e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 14.458 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0340838 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 1.11492 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 36.8629 | 6.40653e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.41136 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.461675 | 1.33222e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 16.1635 | 1.76864e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 25 | 0.0671813 | 1.62689e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 1.26655 | 7.05857e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 539 | 46.2547 | 1.23032e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 443 | 8.81059 | 1.28285e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 282 | 4.90131 | 1.23531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 47.7102 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 385 | 2.80826 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 265 | 2.67186 | 1.45815e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 471 | 48.3779 | 1.23037e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 339 | 7.0939 | 1.2826e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 290 | 4.95961 | 1.2353e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 215 | 50.2389 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 502 | 3.1898 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 266 | 3.15475 | 1.67725e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 32.9722 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.4003 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.466206 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 15.78 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.0314501 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 1.16622 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 35.4422 | 8.76161e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.5148 | 8.76161e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.4862 | 8.76161e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 17.1148 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.0351331 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 1.25028 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 34.9525 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.38524 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.48665 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 15.7881 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0245258 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 1.13235 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 37.2284 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.48627 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.471247 | 3.41112e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 17.3656 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0248816 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 1.26499 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 35.4723 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.44285 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.463162 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 17.3983 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.022707 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 1.15526 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 38.6032 | 4.76089e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.54221 | 6.24713e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.49829 | 7.14134e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 19.063 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0235427 | 1.19022e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 1.23897 | 1.78534e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 38.0687 | 3.32627e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 90 | 2.68589 | 5.09666e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 78 | 1.34782 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 86 | 22.6623 | 4.99872e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 200 | 1.13309 | 5.00032e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.59745 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 40.8334 | 3.32632e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 114 | 3.07534 | 7.66178e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 85 | 1.46344 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 88 | 23.9268 | 4.99874e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 206 | 1.26181 | 4.99857e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.65627 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 36.282 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.3751 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.415257 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 17.0415 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.0111255 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 1.15241 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 38.5007 | 9.25337e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.43537 | 9.25337e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.454522 | 9.25337e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 18.5681 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.0113157 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 1.21159 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 226 | 108.136 | 9.98259e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 54 | 42.4223 | 9.25543e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 90.6996 | 3.28504e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 103.953 | 3.62201e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.248225 | 2.26667e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 2.05821 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 152 | 91.9139 | 9.99722e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 68 | 32.0336 | 1.47832e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 66.4308 | 3.28533e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 106 | 109.268 | 4.26151e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.24781 | 2.26722e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.77352 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 40.742 | 2.1566e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.78627 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 184 | 3.29043 | 2.86379e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | -1.93504 | 1000 | 29.1988 | 0.0603005 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 232 | 1.88495 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.92391 | 4.32027e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 43.0631 | 4.31319e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 95 | 3.12441 | 4.51663e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 178 | 3.50662 | 2.8638e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -2.05921 | 263 | 23.545 | 4.34883e-7 | best | gained |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 226 | 1.9891 | 2.83736e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.90113 | 4.32026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 33.2338 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.72167 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.527104 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 17.8985 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.203622 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.40378 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 36.8035 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.8215 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.567021 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 19.0707 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.208417 | 1.31367e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.48269 | 5.15619e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 41 | 38.4512 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.96181 | 71 | 3.88371 | 9.15257e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 59 | 3.03591 | 7.32984e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 22.0389 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.297559 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.43699 | 4.64386e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961811 | 81 | 42.7993 | 1.2598e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.96181 | 57 | 4.10671 | 9.15253e-7 | best | gained |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 101 | 4.54302 | 1.1889e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 23.2321 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.290566 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.56684 | 4.64378e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 33.9802 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.33805 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.541099 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 14.8509 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0831135 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 1.17768 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 35.6772 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.43653 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.587282 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 16.0573 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0844354 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 1.24934 | 6.94018e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 34.8342 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.40325 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.45296 | 3.65005e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 15.2016 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0501897 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 1.25672 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 36.9625 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.46012 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.470331 | 7.30011e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 16.2389 | 9.64095e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0567937 | 9.64336e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 1.28496 | 7.37528e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 36.2865 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.51322 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.570151 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 21.1619 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0957539 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.44902 | 1.31552e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 37.5232 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.58707 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.58452 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 22.1633 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0947515 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.3875 | 1.31519e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 36.0856 | 2.11273e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.62639 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.776925 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 19.6755 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.131058 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 1.24723 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 37.9078 | 2.11207e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.67494 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.780817 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 20.7384 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.142986 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 1.28629 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 39.6673 | 6.0134e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 6.04306 | 1.99953e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 4.70482 | 2.60845e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 62.8167 | 1.5192e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.68444 | 1.80423e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 149.864 | 4.42788e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 41.5266 | 6.01323e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 6.35034 | 1.99953e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 4.69528 | 2.42214e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 64.2386 | 1.51922e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.68877 | 1.80403e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 119.296 | 4.42765e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 34.6335 | 4.36825e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.465 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.51281 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 16.6864 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0454633 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 1.19449 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 36.9475 | 4.36624e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.55067 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.573309 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 18.1965 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0528601 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 1.33506 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 33.7208 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.30026 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.409751 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 15.2569 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.00926668 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 1.09321 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 38.917 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.45453 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.463868 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 17.6572 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.0094529 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 1.34015 | 4.23825e-16 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| balanced_field | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| beam | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| bioreactor | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| brachistochrone | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| bryson_denham | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| cart_pendulum | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| chain | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| dielectrophoretic_particle | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| double_oscillator | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| ducted_fan | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| electric_vehicle | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| glider | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| insurance | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| jackson | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| moonlander | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| mountain_car | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| robbins | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| robot | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| rocket | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| space_shuttle | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| steering | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
| vanderpol | 2026-12-26 08:04 (this run) | [51913089979](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/51913089979) |
