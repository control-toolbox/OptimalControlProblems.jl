# Cron report: OptimalControl-robustness

<sub>`CronRobustness.yml` · weekly (Saturday 07:00 UTC), a rotation with a budget of 4 h (#435) · Julia 1.13, Ubuntu + Windows, CPU</sub>

Generated: 2027-01-02T08:16:46+00:00
Run: https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506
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
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 36.0497 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.40416 | 2.33432e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.620063 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 23.6681 | 2.83107e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.117549 | 2.94903e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 1.17461 | 2.43047e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 771.011 | 23 | 31.6555 | 2.09876e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 771.011 | 17 | 1.16105 | 2.33436e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 771.011 | 52 | 0.572797 | 2.09906e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 771.011 | 52 | 20.7166 | 2.83107e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 771.011 | 54 | 0.11207 | 2.94903e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | balanced_field | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 771.011 | 33 | 1.00448 | 2.43047e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 34.5523 | 4.76084e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.33243 | 3.06742e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.349555 | 4.49848e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 14.1253 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.0263933 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 1.0985 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 8.88928 | 22 | 30.8295 | 4.76101e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 8.88928 | 18 | 1.17908 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 8.88928 | 19 | 0.321343 | 4.4985e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 8.88928 | 23 | 12.8892 | 2.1179e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 8.88928 | 21 | 0.0277727 | 2.01823e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | beam | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 8.88928 | 28 | 0.996271 | 3.7313e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 37.6545 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 190 | 3.55596 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 1.99341 | 2.74772e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9292 | 176 | 22.1027 | 3.95667e-5 | new |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9265 | 145 | 0.542606 | 0.000250063 | new |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 133 | 1.62055 | 0.000288137 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -12.9255 | 105 | 35.8315 | 0.000327811 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -12.9255 | 183 | 3.9159 | 0.000327787 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -12.9297 | 160 | 2.32116 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -12.9292 | 176 | 20.8065 | 3.95667e-5 | new |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -12.9265 | 145 | 0.586336 | 0.000250063 | new |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bioreactor | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -12.926 | 133 | 1.52731 | 0.000288137 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 34.6962 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.40209 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.489247 | 3.69472e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 15.817 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.57222 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 6.42055 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.80293 | 21 | 29.9013 | 5.39397e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.80293 | 18 | 1.24804 | 3.02973e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.80293 | 22 | 0.458396 | 4.9263e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.80293 | 22 | 13.9798 | 2.73289e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | not_converged | MAXIMUM_ITERATIONS_EXCEEDED | 1.77768 | 1000 | 1.60165 | 0.0140036 |  |  |
| cron-OptimalControl-robustness-1.13-windows-latest | brachistochrone | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.8435 | 100 | 4.75027 | 0.0224989 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 34.4166 | 6.39775e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.34483 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.356455 | 6.6611e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 14.3877 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0326318 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 1.10942 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 4.00014 | 16 | 29.8092 | 6.40653e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 4.00014 | 16 | 1.05493 | 1.06404e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 4.00014 | 21 | 0.356178 | 1.11018e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 4.00014 | 26 | 12.2435 | 1.76837e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 4.00014 | 23 | 0.0267744 | 1.61267e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | bryson_denham | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 4.00014 | 29 | 0.985573 | 7.10909e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 539 | 44.3456 | 1.23032e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 443 | 7.37572 | 1.28285e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 282 | 4.1258 | 1.23531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 214 | 28.4028 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 362 | 2.00265 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 267 | 2.43072 | 2.23904e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.74397 | 477 | 40.5565 | 1.23026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.74397 | 391 | 6.66531 | 1.14399e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.74397 | 326 | 4.65885 | 1.23533e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.74397 | 214 | 26.0876 | 1.03055e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.74397 | 362 | 2.12278 | 1.03076e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | cart_pendulum | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.74397 | 267 | 2.15803 | 2.23904e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 32.9008 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.31738 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.437088 | 5.25697e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 15.1517 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.0279205 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 1.08832 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 5.06858 | 14 | 28.4255 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 5.06858 | 14 | 1.1595 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 5.06858 | 14 | 0.370749 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 13.4222 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.027826 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | chain | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 5.06858 | 14 | 0.953487 | 5.16585e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 34.1521 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.3153 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.419115 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 15.5294 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0203697 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 1.09637 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 7.81132 | 15 | 28.7153 | 7.80268e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 7.81132 | 13 | 1.17549 | 4.41642e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 7.81132 | 14 | 0.388119 | 1.13704e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 7.81132 | 14 | 13.308 | 3.96748e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 7.81132 | 13 | 0.0194851 | 3.98454e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | dielectrophoretic_particle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 7.81132 | 19 | 0.934641 | 3.97008e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 35.5507 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.4064 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.442034 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 18.1403 | 1.19022e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.019758 | 1.19022e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 1.10501 | 1.66631e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.000910923 | 6 | 31.7832 | 4.76089e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 1.28792 | 6.24677e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.000910923 | 5 | 0.414301 | 2.38045e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 16.8678 | 1.19022e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.0220328 | 1.19022e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | double_oscillator | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.000910923 | 5 | 0.973744 | 1.66631e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 37.3993 | 3.32627e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 90 | 2.25743 | 5.09666e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 78 | 1.08937 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 88 | 21.138 | 4.99882e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 209 | 0.97648 | 7.64302e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.41878 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1831.83 | 36 | 32.483 | 3.32654e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1831.83 | 93 | 2.16098 | 7.65671e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1831.83 | 81 | 1.02638 | 7.4729e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1831.83 | 88 | 17.551 | 4.99882e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1831.83 | 209 | 0.963824 | 7.64302e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | ducted_fan | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1831.83 | 71 | 1.23103 | 4.99865e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 34.6899 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.27462 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.386376 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 16.8615 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.0103179 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 1.12217 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1228.6 | 4 | 30.0293 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1228.6 | 4 | 1.16996 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1228.6 | 4 | 0.354273 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 14.5916 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.010183 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | electric_vehicle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1228.6 | 4 | 0.902055 | 3.70135e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 226 | 102.32 | 9.98259e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 54 | 40.7099 | 9.25543e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 84.8027 | 3.28504e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 44.7757 | 3.59104e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.190208 | 2.26849e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.50389 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1247.98 | 133 | 74.2463 | 9.98485e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1247.98 | 35 | 22.2273 | 5.37289e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1247.98 | 83 | 55.8819 | 3.28482e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 36.839 | 3.59104e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1247.98 | 26 | 0.179473 | 2.26849e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | glider | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1247.98 | 59 | 1.29865 | 4.99138e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 40.1745 | 2.1566e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.49529 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 184 | 2.70033 | 2.86379e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -2.05921 | 213 | 22.3665 | 4.34882e-7 | best | gained |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 223 | 1.36396 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.61174 | 4.32026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -2.05921 | 145 | 33.4228 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -2.05921 | 93 | 2.31771 | 4.517e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -2.05921 | 249 | 3.68474 | 2.98541e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -2.05921 | 213 | 18.7534 | 4.34882e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -2.05921 | 223 | 1.39968 | 4.34883e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | insurance | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -2.05921 | 79 | 1.43203 | 4.32026e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 33.7555 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.56295 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.474642 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 17.9394 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.164755 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.2913 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.191822 | 22 | 28.0445 | 1.49156e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.191822 | 58 | 1.37591 | 1.60611e-14 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.191822 | 29 | 0.454146 | 9.40052e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.191822 | 65 | 15.1565 | 1.3136e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.191822 | 60 | 0.158778 | 1.31368e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | jackson | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVED_TO_ACCEPTABLE_LEVEL | -0.191822 | 71 | 1.09907 | 5.17175e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 41 | 38.9353 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.96181 | 71 | 3.64904 | 9.15257e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 59 | 2.41006 | 7.32984e-14 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 20.8153 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.23476 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.35098 | 4.64385e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.961812 | 97 | 36.7295 | 1.62232e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | not_converged | max_iter | 0.962127 | 1000 | 37.0647 | 0.000328197 |  | lost |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.961811 | 62 | 2.54486 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 18.3015 | 8.23508e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.96181 | 39 | 0.232394 | 8.23509e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | moonlander | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.96181 | 36 | 1.45249 | 4.64385e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 33.9749 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.37358 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.508248 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 14.6629 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0630715 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 1.1179 | 1.11043e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 102.381 | 44 | 29.1605 | 2.18572e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 102.398 | 41 | 1.13125 | 0.000161897 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 102.381 | 88 | 0.482565 | 1.02452e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 102.381 | 88 | 12.6509 | 2.61296e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 102.398 | 84 | 0.0663671 | 0.000161895 | local |  |
| cron-OptimalControl-robustness-1.13-windows-latest | mountain_car | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 102.381 | 39 | 0.979198 | 1.11043e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 34.7994 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.35908 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.378512 | 3.65005e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 14.5006 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0744539 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 1.14068 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 19.4666 | 29 | 31.2878 | 2.07881e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 19.4666 | 18 | 1.19863 | 1.2297e-8 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 19.4666 | 21 | 0.399611 | 5.47508e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 19.4666 | 29 | 13.3058 | 9.65325e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 19.4666 | 27 | 0.0415854 | 9.63314e-9 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robbins | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 19.4666 | 41 | 0.989708 | 7.37515e-8 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 35.522 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.42577 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.515958 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 18.8506 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.0799097 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.24708 | 1.31531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 9.14113 | 19 | 32.6191 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 9.14113 | 15 | 1.29165 | 1.62977e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 9.14113 | 17 | 0.499149 | 1.31007e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 9.14113 | 17 | 17.2604 | 1.97391e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 9.14113 | 19 | 0.118051 | 1.9148e-7 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | robot | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 9.14113 | 37 | 1.16592 | 1.31531e-7 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 36.056 | 2.11273e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.52873 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.679304 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 17.5303 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.119714 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 1.23752 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -1.01283 | 22 | 32.0454 | 2.11251e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -1.01284 | 21 | 1.37495 | 1.71069e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -1.01284 | 33 | 0.654221 | 1.09437e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -1.01284 | 34 | 15.8914 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -1.01284 | 37 | 0.125762 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | rocket | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -1.01284 | 32 | 1.00708 | 1.6491e-6 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 39.6143 | 6.0134e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 5.38632 | 1.99953e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 3.70351 | 2.60845e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 46.3717 | 1.51922e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.38233 | 1.80414e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 161.325 | 4.42814e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | -0.595875 | 83 | 36.811 | 6.01331e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | -0.595875 | 116 | 5.83925 | 1.99977e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | -0.595875 | 106 | 4.35691 | 4.28532e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | -0.595875 | 105 | 40.9359 | 1.51922e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | -0.595875 | 102 | 1.42739 | 1.80414e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | space_shuttle | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | -0.595875 | 157 | 105.445 | 4.42814e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 34.9335 | 4.36825e-13 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.39172 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.478274 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 15.3416 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0383812 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 1.12469 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 0.554572 | 13 | 29.8661 | 4.36624e-13 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 0.554572 | 8 | 1.23124 | 0.0 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 0.554572 | 10 | 0.435362 | 2.37391e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 13.1695 | 2.39555e-10 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 0.554572 | 10 | 0.0359593 | 6.83404e-12 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | steering | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 0.554572 | 11 | 0.993002 | 4.26799e-11 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 35.3115 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.31529 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.404989 | 4.23825e-16 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 16.0541 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.00871924 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-ubuntu-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 1.09206 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone | converged | first_order | 1.04781 | 3 | 31.2437 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_init=0.001 | converged | first_order | 1.04781 | 3 | 1.17371 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=adnlp solver=ipopt mu_strategy=monotone mu_init=0.001 | converged | first_order | 1.04781 | 3 | 0.360717 | 2.11913e-16 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=0.001 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 14.7163 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp mu_init=1.0e-5 | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.0086474 | 2.96678e-15 | best |  |
| cron-OptimalControl-robustness-1.13-windows-latest | vanderpol | OptimalControl | modeler=exa solver=madnlp barrier=loqo | converged | SOLVE_SUCCEEDED | 1.04781 | 3 | 0.995783 | 2.96678e-15 | best |  |

## Rotation (#435)

Each run tests the problems tested longest ago, while its time budget lasts; the tables above show the last result of every problem.

| problem | last tested | run |
| --- | --- | --- |
| balanced_field | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| beam | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| bioreactor | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| brachistochrone | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| bryson_denham | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| cart_pendulum | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| chain | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| dielectrophoretic_particle | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| double_oscillator | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| ducted_fan | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| electric_vehicle | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| glider | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| insurance | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| jackson | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| moonlander | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| mountain_car | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| robbins | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| robot | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| rocket | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| space_shuttle | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| steering | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
| vanderpol | 2027-01-02 08:16 (this run) | [53263836506](https://github.com/control-toolbox/OptimalControlProblems.jl/actions/runs/53263836506) |
