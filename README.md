# V2X: Near-Field Localization and Vehicle Platoon Digital Twin

A MATLAB-based research project exploring **near-field localization for Vehicle-to-Everything (V2X) communication**, phase-based position estimation using antenna arrays, and its application to Cooperative Adaptive Cruise Control (CACC) through vehicle-platoon digital-twin simulations.

The project investigates how near-field antenna-array measurements can improve vehicle localization and how localization accuracy translates into vehicle-following and platoon stability performance.

**New in v4:** near-field V2X ranging is fused with radar in a Kalman filter, and each vehicle carries a self-monitoring **array digital twin** that learns its own antenna phase calibration, detects and isolates faulty elements, and uses radar as an external reference to make the calibration observable. As far as we could find, this combination (near-field sidelink ranging + radar fusion + online array calibration, evaluated in a closed-loop platoon) has not been published.

## Project Overview

The project is organized around three interconnected areas:

### 1. Near-Field V2X Localization

- Modelling spherical wavefront propagation in the radiative near-field region.
- Generating differential phase measurements across a uniform linear antenna array.
- Incorporating phase noise based on communication SNR, pilot symbols, and subcarriers.
- Estimating vehicle position in terms of distance and angular orientation.
- Implementing grid-search maximum likelihood (ML) estimation with local optimization.
- Evaluating theoretical localization performance using the Position Error Bound (PEB).

### 2. Low-Complexity Position Estimation

Exploration of computationally efficient alternatives to conventional maximum likelihood estimation.

- Quadratic phase approximation for near-field localization.
- Least-squares estimation of angular position and distance.
- ML refinement of the quadratic estimator.
- Monte Carlo simulations to evaluate estimation accuracy.
- Comparison of estimator RMSE against the theoretical Position Error Bound.

### 3. Vehicle Platoon Digital Twin

Integration of near-field localization into a multi-vehicle Cooperative Adaptive Cruise Control (CACC) simulation.

The digital twin compares three positioning approaches:

- **GNSS:** Position measurements with correlated localization errors.
- **Near-Field (NF):** Sidelink-based gap estimation using near-field localization accuracy.
- **Radar:** Gap and relative-velocity measurements.

The simulation incorporates:
- Multi-vehicle platoon dynamics.
- CACC control with proportional-derivative feedback.
- Actuator dynamics and communication latency.
- Periodic communication packets and packet-loss scenarios.
- Monte Carlo evaluation of platoon performance.
- Inter-vehicle gap tracking and string-error analysis.

### 4. Array Digital Twin and NF + Radar Fusion (v4)

- Per-vehicle software model of the receive array (`twin_init.m`, `twin_step.m`) that runs alongside the real measurements.
- Subtracts the learned per-element phase bias, fits position with a whitened Levenberg-Marquardt solver (`nf_fit.m`), and checks the fit with a chi-square health test.
- Masks a faulty element by leave-one-out after repeated alarms; learns slow calibration drift with a per-element Kalman filter.
- Radar-aided calibration: linear and quadratic phase biases are unobservable from the array alone (they look like a change of angle and range), so radar range is used as an external reference, weighted by (gap / 15 m)² so radar bias learned at short gaps is not amplified at long gaps.
- Fused gap Kalman filter per follower: state [gap, relative speed, relative acceleration]; measurements from CAM (relative speed and acceleration), radar (gap, relative speed) and near-field (gap, variance from the PEB).
- dCACC graceful degradation (Ploeg et al. 2015): when CAMs are lost, the follower keeps CACC gains and uses its own estimate of the predecessor's acceleration instead of dropping to ACC.
- Scenarios with bursty Gilbert-Elliott packet loss, a 15 s radar outage, and a 60° antenna-element fault.

## Repository Structure

```text
V2X/
│
├── FraunhoferDistance.m
├── nearfieldBounds.m
│
├── PhaseMeasurements.m
├── GridSearch.m
├── quadphase_estimator.m
├── monte_carlo_estimator.m
│
├── WavefrontVisualization.m
├── test_localization.m
├── validate_fig2.m
├── validate_fig6.m
│
├── nf_estimate.m
├── nf_phase_meas.m
├── nf_calibration_study.m
├── snr_linkbudget.m
│
├── nf_phase.m                  (v4: noiseless differential phase model)
├── nf_coarse.m                 (v4: closed-form initial guess)
├── nf_fit.m                    (v4: whitened LM position fit)
├── twin_init.m                 (v4: array digital twin state)
├── twin_step.m                 (v4: twin update: health test, fault masking, drift learning)
├── array_twin_demo.m           (v4: stand-alone array twin demo)
│
├── platoon_digital_twin.m
├── platoon_twin_v2.m
├── platoon_config.m            (v4 parameters added, defaults reproduce v3)
├── leader_profile.m
├── platoon_sim.m               (v4 fused schemes added)
├── platoon_twin_v3.m
├── platoon_twin_v4.m           (v4 Monte Carlo: NF + radar + twin)
├── headway_sweep.m             (now the v4 sweep, 11 schemes)
├── plot_headway_sweep.m        (now a function: any sweep CSV)
│
├── Figure_pdt.png
├── wavefront.png
├── phase_array.png
├── near_vs_far_field.png
├── fig2_matlab.png
├── fig6_matlab.png
├── rmse_vs_peb.png
├── quadphase_rmse_peb.png
├── platoon_v2.png
├── nf_calibration.png
├── platoon_v3.png
├── headway_sweep.png / .csv    (v3 sweep, kept)
├── results_v3.csv
├── twin_error_health.png       (array twin demo)
├── twin_bias_recovery.png      (array twin demo)
├── platoon_v4.png              (v4, scenario C time series)
├── platoon_v4_summary.png      (v4, all scenarios)
└── headway_sweep_v4.png / .csv / _detail.csv
```

## Implementation Details

| File | Description |
|---|---|
| `FraunhoferDistance.m` | Computes the Fraunhofer distance for antenna-array analysis. |
| `nearfieldBounds.m` | Evaluates theoretical near-field localization bounds. |
| `PhaseMeasurements.m` | Generates noisy differential phase measurements. |
| `GridSearch.m` | Implements grid-search ML position estimation with local refinement (`GridSearch`). |
| `quadphase_estimator.m` | Implements low-complexity quadratic phase-based localization. |
| `monte_carlo_estimator.m` | Evaluates localization RMSE against theoretical PEB using Monte Carlo trials. |
| `WavefrontVisualization.m` | Visualizes antenna-array wavefront propagation. |
| `test_localization.m` | Tests the localization implementation. |
| `validate_fig2.m` | Validation script for Figure 2. |
| `validate_fig6.m` | Validation script for Figure 6. |
| `platoon_digital_twin.m` | Initial vehicle-platoon digital-twin implementation. |
| `platoon_twin_v2.m` | Extended six-vehicle CACC simulation with localization comparisons and packet-loss scenarios. |
| `platoon_config.m` | All platoon parameters in one place (placeholders flagged). v4 adds radar bias / outage, odometry scale error, phase drift, element fault, fusion-filter and twin settings; all default to off, so v3 results are unchanged. |
| `platoon_sim.m` | One platoon run: time-headway CACC, ACC/fallback mode, GNSS / radar / near-field sensing, packet-loss models. v4 adds the sensing modes `dcacc`, `nf_radar`, `nf_radar_twin`, `nf_radar_twin_cal` (fused Kalman filter, array twin, radar-aided calibration) and outputs `gap_hat`, `est_err`, `est_rms`, `health`, `detect`, `src`. |
| `platoon_twin_v3.m` | Monte Carlo comparison of sensing schemes under three packet-loss scenarios. |
| `platoon_twin_v4.m` | v4 Monte Carlo (20 runs): 8 schemes x 3 scenarios (no loss; Gilbert-Elliott loss; GE loss + radar outage 25-40 s + 60° element fault at 30 s). Writes `results_v4.csv`, `results_v4.mat`, `platoon_v4.png`, `platoon_v4_summary.png`. |
| `headway_sweep.m` | v4 minimum-safe-headway sweep: 11 schemes incl. dCACC and NF+radar(+twin)(+cal), 3 loss settings. Writes `headway_sweep_v4.csv`, `headway_sweep_v4_detail.csv`, `headway_sweep_v4.png` (the v3 `headway_sweep.csv/png` are left as they are). |
| `plot_headway_sweep.m` | `plot_headway_sweep(csv, png)` redraws any sweep figure from its CSV; with no arguments it redraws the v3 figure. |
| `nf_phase.m` | Noiseless differential phase across the array for a given angle and range. |
| `nf_coarse.m` | Closed-form (quadratic-phase) initial guess for angle and range. |
| `nf_fit.m` | Whitened Levenberg-Marquardt fit of angle and range to measured phases, with a chi-square residual. |
| `twin_init.m` / `twin_step.m` | Array digital twin: bias subtraction, fit, health test, leave-one-out fault masking, per-element drift learning. |
| `array_twin_demo.m` | Stand-alone demo of the array twin (drift + fault on one array); produces `twin_error_health.png`, `twin_bias_recovery.png`. |
| `nf_calibration_study.m` | Near-field ranging error vs per-element phase calibration error. |
| `nf_estimate.m` | Quadratic (Fresnel) LS fit + Gauss-Newton refinement, as a reusable function. |
| `nf_phase_meas.m` | Noisy, wrapped differential phases incl. calibration error. |
| `snr_linkbudget.m` | Range-dependent SNR from a free-space link budget. |
| `leader_profile.m` | Leader manoeuvres (`brake`, `stopgo`). |

## Simulation Parameters

The near-field localization implementation uses the following representative configuration:

| Parameter | Value |
|---|---:|
| Carrier frequency | 5.9 GHz |
| Antenna elements | 41 |
| Antenna spacing | λ/2 |
| Pilot OFDM symbols | 2 |
| Pilot subcarriers | 120 |
| Implementation loss | 6 dB |
| Reference SNR | 20 dB |

The simulation parameters can be modified within the respective MATLAB scripts.

## Results and Visualizations

### Near-Field Wavefront Propagation

Visualizing the spherical wavefront characteristics and the difference between near-field and far-field propagation.

![Wavefront Visualization](wavefront.png)

### Antenna Array and Phase Measurements

Visualization of the antenna-array configuration and phase measurements used for position estimation.

![Antenna Array](phase_array.png)

### Near-Field vs Far-Field

![Near Field vs Far Field](near_vs_far_field.png)

### Localization Accuracy

Comparison of estimator RMSE against the theoretical Position Error Bound.

![RMSE vs PEB](rmse_vs_peb.png)

### Quadratic Phase Estimator

Performance comparison between the low-complexity quadratic least-squares estimator, its ML-refined version, and the theoretical bound.

![Quadratic Estimator](quadphase_rmse_peb.png)

### Vehicle Platoon Digital Twin

Simulation of a multi-vehicle CACC platoon comparing GNSS, near-field localization, and radar-based positioning approaches.

![Platoon Digital Twin](platoon_v2.png)

### Platoon v3: estimator in the loop

`platoon_twin_v3.m` replaces the CRLB-sampled near-field error with the actual estimator (`nf_estimate.m`) run on simulated phases at every received packet, uses constant time-headway spacing (r = 2 m, h = 0.6 s), common-mode-aware GNSS (code DGNSS 0.5 m, RTK 2 cm), a datasheet-class radar (72 ms, 0.1 m), an ACC baseline, and a stop-and-go manoeuvre that brings gaps down to 2-5 m.

Preliminary findings (Octave 8.4, see `results_v3.csv`, `headway_sweep.csv`):

- **Calibration dominates near-field accuracy.** Without calibration error the estimator attains the CRLB (sub-mm at 5 m, ~1 cm at 20 m). A per-element phase error of only 0.5 deg raises the gap RMSE to ~9 cm at 10 m and ~35 cm at 20 m, i.e. worse than radar beyond ~10 m. The quadratic-fit-only bias (~1-2 cm at 2-5 m) is negligible for control and removed by one Gauss-Newton step.
- **Packet loss is the real problem for V2X-based ranging.** Near-field and GNSS ranging ride on the same packet as the CACC feedforward, so a lost packet costs both. Under bursty (Gilbert-Elliott) loss, radar CACC stays safe from h = 0.7 s, but near-field and RTK-GNSS CACC need more than 1.6 s, i.e. worse than plain radar ACC (1.1 s).
- Without packet loss, all CACC variants pass at the smallest headway tested; the empirical criterion is not sensitive enough there and a frequency-domain string-stability analysis is needed.

![Calibration study](nf_calibration.png)
![Minimum headway](headway_sweep.png)
![Platoon v3](platoon_v3.png)

### Array Digital Twin

`array_twin_demo.m` runs the twin on one 41-element array for 120 s with per-element calibration error, slow drift, and a fault on one element at t = 70 s.

- **First figure, top:** 2-D position error. Raw estimation (no twin) sits around 1 m and gets worse after the fault. The twin with self-calibration only is identical to raw until the fault (it cannot remove the range error, see below), but after the fault it masks the bad element and stays near 1 m instead of climbing. The twin with reference beacons reaches about 0.1 m, close to the oracle that knows the true bias and to the twin's own predicted bound (PEB).
- **First figure, bottom:** health statistic χ²/dof (1 = healthy). Raw is at 10³ because the calibration error is visible in the residual, and jumps to 10⁴ at the fault. The twin stays at 1 throughout, because it subtracts the learned bias and masks the faulty element.
- **Second figure:** learned per-element bias against the truth. Self-calibration recovers everything except a smooth linear + quadratic part (bottom, orange), which matches the predicted unobservable part (grey). With an external reference (green) that part is recovered too.

![Twin error and health](twin_error_health.png)
![Twin bias recovery](twin_bias_recovery.png)

Two findings from building it:

- **Self-calibration alone cannot remove range error.** A per-element bias that is linear across the array looks exactly like a change of angle, and a quadratic one looks exactly like a change of range. The array cannot tell these apart from geometry, so it needs an external range reference.
- **The reference must be distance-weighted.** Radar has its own bias (a few cm). If the twin learns the quadratic bias at a short gap d0, the radar bias is folded into curvature and the range error grows as (d/d0)² at longer gaps. Weighting the reference update by min(1, (gap/15 m)²) fixes this: in scenario A the fused gap error dropped from 0.091 m to 0.028 m.

### Platoon v4: near-field + radar fusion with array twin

`platoon_twin_v4.m` runs a 6-vehicle platoon (stop-and-go leader, h = 0.6 s) with realistic sensor imperfections: radar range bias 3 cm per vehicle, speedometer scale error 0.2 %, per-element calibration error 3°, phase drift 0.01° per packet. Schemes:

| Scheme | Gap from | When CAMs are lost |
|---|---|---|
| ACC (radar) | radar | (no V2X) |
| CACC radar | radar | ACC fallback (v3 model) |
| dCACC radar | radar + CAM in a Kalman filter | keeps CACC with estimated predecessor acceleration |
| CACC NF only | near-field estimate per packet | ACC fallback |
| NF+radar | radar + near-field in the Kalman filter | dCACC |
| NF+radar+twin | as above, NF through the array twin (fault detection, drift learning) | dCACC |
| NF+radar+twin+cal | as above, plus radar-aided calibration | dCACC |

Reference results, 20 runs per cell (RMSe = spacing error averaged over all followers; est = RMS of gap belief minus truth):

| Scheme | A: RMSe / est [m] | B: RMSe / est [m] | C: RMSe / est [m] | C: worst min gap [m] |
|---|---|---|---|---|
| ACC (radar) | 1.34 / 0.104 (P(col) 0.35) | 1.35 / 0.104 | 14.2 / 19.4 | -0.09 |
| CACC radar | 0.091 / 0.104 | 0.248 / 0.104 | 12.3 / 19.1 | 1.35 |
| dCACC radar | 0.099 / 0.037 | 0.154 / 0.035 | 0.237 / 0.186 | 2.49 |
| CACC NF only | 0.588 / 0.773 | 0.725 / 0.788 (P(col) 0.10) | 0.732 / 0.793 | -3.49 |
| NF+radar | 0.165 / 0.195 | 0.211 / 0.192 | 0.257 / 0.209 | 2.41 |
| NF+radar+twin | 0.165 / 0.195 | 0.211 / 0.192 | 0.254 / 0.202 | 2.41 |
| **NF+radar+twin+cal** | **0.093 / 0.029** | **0.152 / 0.027** | **0.190 / 0.031** | **2.59** |

Fault detection in scenario C (twin schemes): detected 0.32 s after the fault on average, correct element masked in 100 % of runs.

What the numbers say:

- **The full system (NF+radar+twin+cal) is the only one whose gap estimate stays at ~3 cm in all three scenarios.** During the radar outage, dCACC dead-reckons and its estimate drifts (0.186 m RMS, ~0.3 m by the end of the outage); the near-field link keeps the full system at 0.031 m. Spacing error averaged over followers is lowest for the full system in scenario C (0.190 vs 0.237 m for dCACC).
- **Near-field without calibration is not good enough.** With 3° calibration error, NF alone gives ~0.8 m gap error and one collision in ten runs under bursty loss. Fusing with radar makes it safe; the twin alone (no external reference) does not improve range accuracy, as the unobservability argument predicts. Radar-aided calibration is what brings it down to ~3 cm.
- **The twin catches hardware faults the filter cannot.** A 60° jump on one element is flagged within about 3 packets and the right element is masked; without the twin, the fault becomes a range bias the Kalman filter partly absorbs.
- **CACC radar and ACC in scenario C** use the v3 model, which has no dead reckoning: during the radar outage they lose the gap entirely (estimate error ~19 m). dCACC is the fair radar baseline.
- In scenarios A and B the full system matches dCACC on spacing error; the gain shows up where radar fails.

![Platoon v4](platoon_v4.png)
![Platoon v4 summary](platoon_v4_summary.png)

### Minimum safe headway (v4)

`headway_sweep.m` now sweeps h = 0.1-1.6 s for 11 schemes under three loss settings (10 runs per point; pass if every run keeps gap ≥ 1 m and mean acceleration amplification γ_a ≤ 1.01). Same sensor imperfections as v4.

| Scheme | no loss | GE loss | GE loss + radar outage |
|---|---:|---:|---:|
| ideal | 0.1 | 0.1 | 0.1 |
| ACC (radar) | 1.1 | 1.1 | >1.6 |
| CACC radar | 0.1 | 0.5 | >1.6 |
| dCACC radar | 0.1 | 0.2 | 0.3 |
| CACC GNSS-DGNSS | 0.3 | 1.4 | 1.4 |
| CACC GNSS-RTK | 0.1 | 1.2 | 1.2 |
| CACC NF (cal 0°) | 0.1 | 0.9 | 0.9 |
| CACC NF (cal 3°) | 0.1 | 0.9 | 0.9 |
| NF+radar | 0.1 | 0.3 | 0.4 |
| NF+radar+twin | 0.1 | 0.3 | 0.4 |
| NF+radar+twin+cal | 0.1 | 0.3 | 0.4 |

- Fusing NF with radar cuts the required headway under bursty loss from 0.9 s (NF only) to 0.3 s, and keeps it at 0.4 s during a radar outage, where CACC radar and ACC cannot find any safe headway in the range.
- dCACC radar is 0.1 s better on this test. At h = 0.2-0.3 s the fused schemes fail only the string test by a small margin (γ_a ≈ 1.013 vs 1.010) while keeping larger minimum gaps (2.12 m vs 2.04 m at h = 0.2 s, GE loss). Raising the NF noise floor did not change γ_a, so it is not measurement jitter; it is an open question for a frequency-domain string-stability analysis.
- The headway test is not sensitive to gap-estimate accuracy (all schemes are dominated by packet-loss dynamics), so it hides the main benefit of the full system, which shows up in `platoon_twin_v4` as gap accuracy during radar failure.

![Minimum headway v4](headway_sweep_v4.png)

> **About these v4 numbers and figures.** The tables and the `platoon_v4*.png` / `headway_sweep_v4.png` figures in this commit come from a line-by-line Python port of `platoon_sim.m` used to validate the MATLAB code; the `.m` files themselves have not yet been run in MATLAB. Running `platoon_twin_v4` and `headway_sweep` overwrites these figures and CSVs with MATLAB's own output. Expect the same trends; exact numbers can differ because MATLAB and Python draw different random numbers.

## Getting Started

### Requirements

- MATLAB
- MATLAB Optimization and numerical computation functions used by the scripts (the core implementation uses standard MATLAB functions).
- All project `.m` files available in the same working directory or on the MATLAB path.

### Running the Simulations

1. Clone the repository:

   ```bash
   git clone https://github.com/Reyansh-B/V2X.git
   ```

2. Navigate to the project directory:

   ```bash
   cd V2X
   ```

3. Open MATLAB and set the project directory as the current working directory.

4. Run the relevant scripts individually:

   ```matlab
   PhaseMeasurements
   ```

   ```matlab
   monte_carlo_estimator
   ```

   ```matlab
   quadphase_estimator
   ```

   ```matlab
   platoon_twin_v2
   ```

   ```matlab
   nf_calibration_study   % ~1 min
   platoon_twin_v3        % ~10 min
   ```

   v4 (array twin, NF + radar fusion):

   ```matlab
   array_twin_demo        % < 1 min, stand-alone twin on one array
   platoon_twin_v4        % ~5-15 min, writes results_v4.csv and platoon_v4*.png
   headway_sweep          % ~30-60 min, writes headway_sweep_v4*.csv and headway_sweep_v4.png
   plot_headway_sweep('headway_sweep_v4.csv')   % redraw without rerunning
   plot_headway_sweep                           % redraw the v3 figure
   ```

   The v3 scripts also run in GNU Octave 8 (`octave --no-gui --eval platoon_twin_v3`).

   To run a single v4 world and inspect it:

   ```matlab
   cfg = platoon_config();
   cfg.radar.bias = 0.03; cfg.odo_bias = 0.002;
   cfg.nf.sig_cal = 3*pi/180; cfg.nf.drift_deg = 0.01;
   cfg.loss.type = 'ge'; cfg.radar.outage = [25 40]; cfg.nf.fault = [30 3 11 60];
   o = platoon_sim(cfg, 'nf_radar_twin_cal', 1);
   plot(o.t, o.est_err.'); xlabel('t [s]'); ylabel('gap belief - truth [m]');
   ```

**Note:** Run the scripts individually rather than executing the entire directory at once. The platoon simulation depends on `nearfieldBounds.m`, which must be accessible on the MATLAB path.

## Research Focus

This project explores the intersection of:

- Vehicle-to-Everything (V2X) communication.
- Near-field antenna-array localization.
- Spherical wavefront modelling.
- Statistical signal processing and parameter estimation.
- Cooperative Adaptive Cruise Control.
- Communication-aware vehicle platoon control.
- Digital-twin-based performance evaluation.
- Online antenna-array calibration and fault detection (array digital twin).
- Multi-sensor fusion (near-field V2X + radar) for safe platooning.
