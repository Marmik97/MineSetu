# Gas Simulation and Screening Flags

`rover_gas` simulates a post-blast underground mine gas environment (`GasField`) and five onboard sensors (`MQ-4`, `MQ-7`, `MQ-136`, `AO-03`, and `MCP9808`).

**Claim wording**: All outputs from `rover_gas` and `tools/gas_hud.py` are **screening flags only**, never calibrated concentrations (`mg/m3`) or regulatory certification. All sensor constants and alarm thresholds in `config/gas.yaml` are assumed values to be calibrated on hardware.

## Simulated Sensors

- **MQ-4 (CH4)**: 300-10,000 ppm range, 10 s `T90`, 30 s recovery, H2 cross-sensitivity, raw output in Volts (`V`).
- **MQ-7 (CO / reducing-gas screening)**: 20-2,000 ppm range, raw output in `V`. Default mode is `constant_5v`.
- **MQ-136 (H2S)**: 1-100 ppm range, slower recovery after high exposure (`>= 20 ppm`), CO cross-sensitivity, raw output in `V`.
- **AO-03 (O2)**: electrochemical, 1-25 %vol, 15 s `T90`, raw output in `mA`.
- **MCP9808 (Temperature)**: 12-bit (`0.0625 degC`) quantisation, 0.25 s conversion period, raw output in `degC`.

Each gas sensor model includes Gaussian noise, first-order response lag, and a seeded dropout probability (`0.02` default).

## MQ-7 Constant 5 V Note

The Hanwei MQ-7 datasheet specifies alternating the heater between 60 s at 5.0 V (purge) and 90 s at 1.4 V (CO-selective sense). Running the MQ-7 at **constant 5 V** (`mq7_mode: constant_5v`, the default here for continuous screening without a dual-voltage heater regulator) is off the datasheet heater cycle.

On real hardware, constant 5 V operation will be less CO-specific, show higher cross-sensitivity to CH4, H2, and alcohol vapours, and settle more slowly after exposure. Switching `sensors.mq7.mq7_mode` to `"cycled"` in `config/gas.yaml` enables the 60 s / 90 s cycle model.

## Per-Sensor Scores and Caveat

Offline scoring (`tools/score_gas.py`) compares the sensor-derived screening flags against reference flags computed from the true field using the same threshold profile (`NIOSH_OSHA` or `DGMS_CMR`).

**Caveat**: Simulation precision, recall, F1, and latency scores reflect the configured sensor models, noise, and thresholds in `config/gas.yaml`, **not** real hardware reliability. Freshly measured per-sensor scores from this release are reported in [docs/RESULTS.md](RESULTS.md).
