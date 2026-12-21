# Smart Industrial Thermal Controller

ESP32 / FreeRTOS simulation of a thermal process in Wokwi. A split-range PID sends heating and cooling commands to a mathematical plant. A Python dashboard reads serial telemetry and applies statistical process control (SPC) to the simulated temperature residual.

![Setpoint and model response during one clean simulation run](graphs/thermal_clean_run.svg)

## One recorded run

| Metric | Result |
| --- | ---: |
| Telemetry samples | 1,458 |
| Nominal telemetry rate | 5 Hz |
| Elapsed simulated time between first and last records | 291.4 s |
| Logged control overruns | 0 |
| Highest execution time in the recorded packets | 1.071 ms |
| Highest cumulative execution-time counter reported by firmware | 1.192 ms |

The trace is from the original simulation log; it predates the GPIO correction in this review copy. The simulated plant followed setpoint changes from 45.11 to 60.00 to 30.12 and back to 45.11 °C. The firmware showed no alarms or trips during this run. SPC events are stored separately; a statistical signal is not proof of a sensor fault.

## Files

- `wokwi/`: Arduino sketch, matching Wokwi diagram and library list.
- `tools/`: original Python dashboard and optional performance analysis script.
- `data/`: paired, unmodified process telemetry and SPC event logs for the plotted run.
- `docs/`: [full project report](docs/Smart_Industrial_Thermal_Controller_Report.pdf) and release checks.
- `circuit-outputs/`: Wokwi screenshots of [normal operation](circuit-outputs/01-normal-operation.webp), [sensor warning](circuit-outputs/02-sensor-warning.webp), and [high-temperature trip](circuit-outputs/03-high-temperature-trip.webp).
- `graphs/`: the logged-run SVG above, plus [normal operation](graphs/01-normal-dashboard.webp), [sensor-warning SPC](graphs/02-spc-sensor-warning.webp), and [heating/cooling response](graphs/03-heating-and-cooling-response.webp) dashboard captures.

The [circuit overview](wokwi/circuit-overview.webp) and the screenshots come from the original simulation. They do not verify the GPIO change made in this review copy.

## Open the simulation

1. In Wokwi, start a classic ESP32 Arduino project. Copy in `sketch.ino`, `diagram.json`, and `libraries.txt` from `wokwi/`. The sketch uses the Arduino-ESP32 3.x LEDC API.
2. Start the simulation. Check the OLED and 115200-baud serial output.
3. If your simulator setup exposes an RFC2217 serial server on localhost port 4000, run `python -m pip install -r requirements.txt` and `python tools/dashboard_spc.py`. The dashboard expects that endpoint. The Wokwi browser serial panel alone does not expose that local connection. See [Wokwi's project configuration guide](https://docs.wokwi.com/vscode/project-config) for the VS Code route; a local firmware build is needed for that route.

The checked-in data and chart can be inspected without the dashboard. The optional analysis script expects abrupt setpoint steps; its step-detection criteria can reject the manual knob transitions in this log. The chart is not an output of that script.

## Limits

This is a simulation-only portfolio project, not a hardware benchmark or a verified plant safety system. The “model” temperature is a simulator reference, not a calibrated independent measurement. The supplied clean log does not establish a fault-detection rate. The GPIO change in this package has only been checked against the diagram; compile and exercise the servo in Wokwi before publishing.
