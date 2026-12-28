# Motor Fault Detection Using Vibration Analysis (4 kHz PWM DC Motor)

A **MATLAB/Simulink & Simscape R2025a** simulation project for detecting **rotor imbalance** and **bearing wear** in a brushed DC motor driven by a **4 kHz PWM H-bridge**.

Replicated and verified from [*Fault Detection for Electric Motors Using Vibration Analysis with 4 kHz PWM Excitation* (WiredWhite)](https://wiredwhite.com/motor-fault-detection-vibration-analysis/).

---

## Project Architecture

The primary model (`models/MotorFaultDetection_PWM4kHz.slx`) is organized into five zones:

1. **Zone 1 — 4 kHz PWM & DC Motor Drive:** `Controlled PWM Voltage` (4 kHz) → `H-Bridge` (`REV`/`BRK` tied to `REF`) → `Current Sensor` → **Maxon `RE_65_388985_24`** (24 V PMDC motor).
2. **Zone 2 — Mechanical Drivetrain & Bearing:** Inertia, viscous damping, `Ideal Torque Sensor`, `Fault Torque Injector`, `Bearing` (10 N load), and dynamic bearing friction estimator (`out.damp`).
3. **Zone 3 — Flexible Shaft & Motion Outputs:** Simscape Driveline `Flexible Shaft` outputting forces (`Fr`), moments (`M`), velocities (`V`), and angular velocities (`W`).
4. **Zone 4 — Three-Axis Accelerometer:** Aerospace Blockset `Three-axis Accelerometer` (`G = [0; 0; -9.81] m/s²`, outputting `Z ≈ +9.81 m/s²` at rest).
5. **Zone 5 — Statistical Fault Detection Logic:** Running-mean feature extractor (`N = 1024` samples at `10 kHz`, `T_win = 0.1024 s`), linear surface velocity `v = 2π R f_r`, and Equation (1) resonance benchmark.

A pure-Simulink fallback model (`models/MotorFaultDetection_Analytical.slx`) is also included for environments without Simscape toolboxes.

---

## Governing Equations

### Equation (1) — PWM-Induced Mechanical Resonance Amplitude
$$A_v(f) = \frac{K \cdot m \cdot V_{dc}}{\left|1 - (f/f_n)^2 + j(2\zeta f/f_n)\right|}$$
- Bearing natural frequency: `f_n = 120 Hz`
- Damping ratio drops from **`ζ = 0.10` (healthy)** to **`ζ = 0.02` (worn bearing)**.

### Equation (2) — Mean Angular Velocity Derivative / Torque Balance
$$\mu_{dwx} = \frac{1}{T}\int_0^T \frac{d\omega_x}{dt}\,dt = \frac{1}{J}\left(T_{em} - T_{load} - B\omega_x - T_{fault}\right)$$
- **Healthy:** `T_fault = 0`
- **Rotor imbalance:** sinusoidal torque ripple at rotational frequency `f_r` (`0.02 N·m` amplitude)
- **Bearing wear:** resonant excitation at `f_n = 120 Hz` + `4.5×` bearing friction factor

---

## Simulation Results (Verified in MATLAB R2025a)

All three scenarios were simulated for **`15.0 s`** (`motorMode = 'maxon_re65_fig'`, `pwmMode = 'averaged'`, `MaxStep = 5e-4 s`).

| Scenario | `f_r` (Hz) | `m` | `v` (m/s) | `μ_dwz` (rad/s²) | AC `RMS_dwz` (rad/s²) | `FFT@f_r` (rad/s²) | `FFT@120Hz` (rad/s²) | Mean `damp` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **healthy** | 29.30 | 0.42 | 5.98 | 0.7257 | 0.3729 | 0.00288 | 0.00072 | 0.03698 |
| **imbalance** | 29.30 | 0.42 | 5.98 | 0.7244 | 0.5126 | 0.01798* | 0.00078 | 0.03698 |
| **bearing_wear** | 29.30 | 0.42 | 5.98 | 0.7255 | 1.5300 | 0.00330 | 2.04900 | 0.16640 |

> \*In the FFT plot below, the **imbalance** peak reaches `~0.26 rad/s²` near `29.3 Hz` (slightly broadened by motor acceleration during `t = 10–15 s`, so the single-bin lookup at `29.30 Hz` reports `0.018`). **Bearing wear** shows a sharp **`2.049 rad/s²`** resonance peak at **`120 Hz`** and a **`4.5×`** increase in bearing friction (`damp`).

### 1. Core Motor Responses (Velocity, Acceleration, Current, Torque)
![Motor Responses](results/figures/fig1_motor_responses.png)

### 2. Three-Axis Accelerometer Output (Healthy Baseline)
![Three-Axis Accelerometer Output](results/figures/fig2_accelerometer_output.png)

### 3. Equation (1) Analytical Resonance Curve (`ζ = 0.10` vs `ζ = 0.02`)
![Equation 1 Resonance Curve](results/figures/fig3_eq1_resonance_curve.png)

### 4. Steady-State Fault Signatures (`dω_z/dt` Time Zoom & FFT Spectrum)
![Fault Detection Comparison](results/figures/fig4_fault_comparison_fft.png)

---

## Repository Structure

```text
MotorFaultDetection_WiredWhite/
├── README.md                                        # Project documentation & verified results
├── .gitignore                                       # Excludes slprj/, *.slxc, temp/OS files
├── docs/
│   └── TECHNICAL_NOTES.md                           # Detailed article notes & parameter comparison
├── models/
│   ├── MotorFaultDetection_PWM4kHz.slx              # Primary Simulink/Simscape model (5 zones)
│   └── MotorFaultDetection_Analytical.slx           # Pure-Simulink analytical fallback model
├── scripts/
│   ├── init_params.m                                # Centralized parameters & fault-mode presets
│   ├── build_motor_fault_model.m                    # Programmatic builder for PWM 4 kHz model
│   ├── build_analytical_fault_model.m               # Programmatic builder for analytical model
│   └── run_fault_detection_analysis.m               # End-to-end runner, FFT table & PNG export
├── results/
│   ├── summary_metrics.csv                          # Tabular quantitative simulation metrics
│   └── figures/
│       ├── fig1_motor_responses.png                 # Figs 2–5 replication
│       ├── fig2_accelerometer_output.png            # Fig 7 replication
│       ├── fig3_eq1_resonance_curve.png             # Eq (1) resonance plot
│       └── fig4_fault_comparison_fft.png            # Steady-state time zoom & FFT spectrum
└── archive/
    └── motor_fault_detection_results_archive.zip    # Bundled archive (SLX models, figures, CSV, docs)
```

---

## Quick Start (MATLAB R2025a)

1. Open MATLAB and add the `scripts/` and `models/` folders to your path (or run directly from `scripts/`):
   ```matlab
   cd('scripts');
   run_fault_detection_analysis
   ```
2. To rebuild the Simscape model from scratch:
   ```matlab
   build_motor_fault_model('healthy', 'maxon_re65_fig', false);
   ```
3. To switch between fast averaged mode and full 4 kHz PWM switching ripple, edit `params.pwmMode` in `scripts/init_params.m`:
   - `'averaged'` (default): `MaxStep = 5e-4 s` (~2 min for all 3 scenarios)
   - `'pwm'`: `MaxStep = 1.25e-5 s` (resolves 4 kHz switching edges)

---

## Requirements

- **MATLAB R2025a** (or compatible release)
- **Simulink**
- For `MotorFaultDetection_PWM4kHz.slx`: **Simscape**, **Simscape Electrical**, **Simscape Driveline**, and **Aerospace Blockset**
- For `MotorFaultDetection_Analytical.slx`: **Simulink** only

---

## Reference

- Waqas Javaid, *Motor Fault Detection Using Vibration Analysis*, WiredWhite (2025): https://wiredwhite.com/motor-fault-detection-vibration-analysis/
