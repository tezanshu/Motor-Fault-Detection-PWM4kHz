# Extracted Article Summary & Exact Simulink Replication Notes

**Source:** [Motor Fault Detection Using Vibration Analysis | WiredWhite](https://wiredwhite.com/motor-fault-detection-vibration-analysis/)  
**Title:** *Fault Detection for Electric Motors Using Vibration Analysis with 4 kHz PWM Excitation*  
**Author:** Waqas Javaid (MATLAB & Simulink Challenge Project 2025)

---

## 1. Core Methodology & Governing Equations

- **System:** Brushed DC motor driven by a **4 kHz PWM** signal via an H-bridge.
- **Monitored Features:**
  - Running means of triaxial angular velocities: `μ_Wx`, `μ_Wy`, `μ_Wz`
  - Running means of angular velocity derivatives: `μ_dwx`, `μ_dwy`, `μ_dwz`
  - Operating normalizers: rotational frequency `f_r` (Hz), modulation index `m` (`0.2`–`0.8`), rotor linear surface velocity `v = 2π R f_r` (m/s).
- **Sampling & Window:** `10 kHz` sampling frequency, sliding window `N = 1024` samples (`≈ 0.1024 s`).
- **Detection Rule:** Alarm triggered when any feature deviates by more than **±3σ** from the healthy baseline mean (false alarm rate `< 0.3%` under Gaussian assumption).

### Equation (1) — PWM-Induced Mechanical Resonance Amplitude
$$A_v(f) = \frac{K \cdot m \cdot V_{dc}}{\left|1 - (f/f_n)^2 + j(2\zeta f/f_n)\right|}$$
- Bearing wear shifts/exposes resonance at **`f_n = 120 Hz`** and reduces damping **`ζ`** from **`0.10` (healthy)** to **`0.02` (worn)**.

### Equation (2) — Mean Angular Velocity Derivative / Torque Balance
$$\mu_{dwx} = \frac{1}{T}\int_0^T \frac{d\omega_x}{dt}\,dt = \frac{1}{J}\left(T_{em} - T_{load} - B\omega_x - T_{fault}\right)$$
- Healthy: `T_fault ≈ 0` ⇒ `μ_dwx ≈ 0`.
- Rotor imbalance: sinusoidal torque ripple at `f_r` (`0.02 N·m` in Sec VI) shifts `μ_dwx` away from zero.

---

## 2. Important Finding: Article Prose vs. Actual Simulink Screenshots

By inspecting all 15 figures on the page, two parameter sets appear in the source article. **Both are supported in `init_params.m`:**

| Parameter | Actual Simulink Screenshots (Figs 1–13) — **Default** | Article Prose (Secs III–VI) |
|---|---|---|
| Motor Block | **`Maxon:RE_65_388985_24`** (24 V PMDC, `R=0.0891 Ω`, `L=0.031 mH`, `K_i=53.7 mN·m/A`, `K_v=5.62345 mV/rpm`, `J_rotor=1290 g·cm²`) | Generic 12 V DC Motor (`R=1 Ω`, `L=0.5 mH`, `K_e=0.05 V/(rad/s)`, `J=1e-4 kg·m²`, `B=1e-5 N·m·s/rad`) |
| Drive Circuit (Fig 8) | `Controlled PWM Voltage` (4 kHz) + `H-Bridge` (`REV`/`BRK` tied to `REF`) + `Current Sensor` + commented `Fault` | Comparator (4 kHz triangle wave) + ideal H-bridge (`1 μs` dead-time) |
| Shaft Model (Fig 9) | Simscape Driveline `Flexible Shaft` outputting `Fr`, `M`, `V`, `W` to scopes `s1`–`s4` and `out.Fr`/`out.M`/`out.V`/`out.W` | Second-order mechanical system |
| Bearing / Load (Fig 1) | `Bearing` block with `Constant = 10 N` load + `Bearing friction` (`out.damp`) + commented `Variable Rotational Damper` | Resonance at `f_n = 120 Hz`, `ζ = 0.1` → `0.02` |
| Sensor (Fig 6) | Aerospace Blockset `Three-axis Accelerometer` (`CGxyz`, `Gxyz=[0;0;9.81]`) → `out.AcceleroOut` + commented `Three-axis Gyro` (`out.gyroOut`) | Virtual triaxial accelerometer |
| Simulation Stop Time | **`15.0 s`** (`Velocity ≈ 1700 RPM`, peak `I ≈ 50.1 A`, peak `T ≈ 2.69 N·m`, peak `α ≈ 134 rad/s²`, `Accel:3 ≈ 9.81 m/s²`) | `10 s` baseline calibration |

---

## 3. Project Files & Organization

1. [init_params.m](../scripts/init_params.m) — All parameters (`faultMode`, `motorMode`, `pwmMode`).
2. [build_motor_fault_model.m](../scripts/build_motor_fault_model.m) — Organized 5-zone Simulink/Simscape builder generating [MotorFaultDetection_PWM4kHz.slx](../models/MotorFaultDetection_PWM4kHz.slx).
3. [build_analytical_fault_model.m](../scripts/build_analytical_fault_model.m) — Pure-Simulink fallback implementing Eq (1) & Eq (2) + 4 kHz triangle carrier PWM without requiring Simscape.
4. [run_fault_detection_analysis.m](../scripts/run_fault_detection_analysis.m) — Runs Healthy, Rotor Imbalance & Bearing Wear, prints metrics table, and exports PNGs to `results/figures/`.

---

## 4. Verification Status in This Workspace

- **MATLAB R2025a Verified:** All library block paths (`ee_lib`, `sdl_lib`, `fl_lib`, `nesl_utility`, `aerolibnav`), port IDs (`Flexible Shaft` `Fsupports`/`Msupports`/`Vsupports`/`Wsupports`), and `Maxon:RE_65_388985_24` parameters were verified and built into [MotorFaultDetection_PWM4kHz.slx](../models/MotorFaultDetection_PWM4kHz.slx) with zero wiring warnings.
- **Pure-Simulink Fallback:** [MotorFaultDetection_Analytical.slx](../models/MotorFaultDetection_Analytical.slx) is also built and saved.
- **End-to-End Simulation Completed (`15.0 s`, `averaged` PWM mode, `MaxStep = 5e-4 s`, ~2m total for all 3 scenarios):**

| Scenario | `f_r` (Hz) | `m` | `v` (m/s) | `μ_dwz` | AC `RMS_dwz` | `FFT@f_r` | `FFT@120Hz` | `damp` |
|---|---|---|---|---|---|---|---|---|
| `healthy` | 29.30 | 0.42 | 5.98 | 0.7257 | 0.3729 | 0.00288 | 0.00072 | 0.03698 |
| `imbalance` | 29.30 | 0.42 | 5.98 | 0.7244 | 0.5126 | 0.01798 | 0.00078 | 0.03698 |
| `bearing_wear` | 29.30 | 0.42 | 5.98 | 0.7255 | 1.530 | 0.00330 | 2.049 | 0.1664 |

- **Saved Result Plots (`results/figures/`):**
  - `fig1_motor_responses.png` — Figs 2–5 (Velocity, Angular Acceleration, Current, Torque)
  - `fig2_accelerometer_output.png` — Fig 7 (3-Axis Accelerometer output with `Z ≈ 9.81 m/s²`)
  - `fig3_eq1_resonance_curve.png` — Eq (1) resonance curve (`ζ = 0.10` vs `ζ = 0.02` at `f_n = 120 Hz`)
  - `fig4_fault_comparison_fft.png` — Steady-state `dω_z/dt` zoom (`14.8–15.0 s`) & FFT spectrum clearly separating Healthy, Imbalance (`f_r ≈ 29.3 Hz`, peak `~0.26 rad/s²`), and Bearing Wear (`f_n = 120 Hz`, peak `2.05 rad/s²`)

> **Tip:** To switch from fast averaged mode (`MaxStep = 5e-4 s`) to full 4 kHz PWM switching ripple, set `params.pwmMode = 'pwm'` in `scripts/init_params.m` (which automatically sets `MaxStep = 1.25e-5 s`).
