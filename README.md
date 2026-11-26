# V2X: Near-Field Localization and Vehicle Platoon Digital Twin

A MATLAB-based research project exploring **near-field localization for Vehicle-to-Everything (V2X) communication**, phase-based position estimation using antenna arrays, and its application to Cooperative Adaptive Cruise Control (CACC) through vehicle-platoon digital-twin simulations.

The project investigates how near-field antenna-array measurements can improve vehicle localization and how localization accuracy translates into vehicle-following and platoon stability performance.

**New in v4:** near-field V2X ranging is fused with radar in a Kalman filter, and each vehicle carries a self-monitoring **array digital twin** that learns its own antenna phase calibration, detects and isolates faulty elements, and uses radar as an external reference to make the calibration observable. As far as we could find, this combination (near-field sidelink ranging + radar fusion + online array calibration, evaluated in a closed-loop platoon) has not been published.

**New in v5:** **uncertainty-aware spacing.** The fused filter's own gap uncertainty (made honest and checked) sets the gap each car keeps, live: tight while the car knows the gap well, wider only when it doesn't (radar lost, packets lost, twin alarm). v5 also uses **common random numbers**, so every scheme sees exactly the same packet losses and noise in a given run, which makes the comparisons fair.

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

### 5. Uncertainty-Aware Spacing (v5)

- Desired gap = r + h₀·v + m(t), where the margin m(t) follows κ·σ_gap (κ = 3) plus extra headway (0.8 s) while the car is in ACC fallback; it rises at most 1 m/s and shrinks at most 0.5 m/s.
- σ_gap is the fused Kalman filter's own gap standard deviation. It's only useful if it's honest, so the filter models how odometry error accumulates (`cfg.fus.q_odo`) and the scripts report how often the real error stays within 3σ.
- Common random numbers (`cfg.crn`): packet losses, phase drift, phase noise and radar noise are drawn up front from the seed, so run r is the same "world" for every scheme.
- Tested at a tight base headway h₀ = 0.3 s, including a 30 s radar outage (scenario D).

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
├── platoon_twin_v5.m           (v5 Monte Carlo: + uncertainty-aware spacing, fair RNG)
├── plot_switching.m            (when each part of the system switches, one run)
├── headway_sweep.m             (now the v5 sweep, 13 schemes, 4 loss settings)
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
├── headway_sweep_v4.png / .csv / _detail.csv
├── platoon_v5.png              (v5, scenario D time series)
├── platoon_v5_summary.png      (v5, all scenarios)
├── headway_sweep_v5.png / .csv / _detail.csv
├── switching_timeline.png      (sensing / mode / twin switching over one run)
└── switching_zoom.png          (the switching rules, zoomed)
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
| `platoon_config.m` | All platoon parameters in one place (placeholders flagged). v4 adds radar bias / outage, odometry scale error, phase drift, element fault, fusion-filter and twin settings; all default to off, so v3 results are unchanged. v5 adds `cfg.crn` (common random numbers), `cfg.fus.q_odo` (honest filter) and `cfg.adapt` (uncertainty-aware spacing), also off by default, so v3 and v4 results are unchanged. |
| `platoon_sim.m` | One platoon run: time-headway CACC, ACC/fallback mode, GNSS / radar / near-field sensing, packet-loss models. v4 adds the sensing modes `dcacc`, `nf_radar`, `nf_radar_twin`, `nf_radar_twin_cal` (fused Kalman filter, array twin, radar-aided calibration) and outputs `gap_hat`, `est_err`, `est_rms`, `health`, `detect`, `src`. v5 adds common random numbers, the margin m(t) in the CACC law, and outputs `margin`, `sig_gap`, plus switching logs `mode` (0 CACC, 1 dCACC, 2 ACC), `rx` (message received/lost), `nf_fix` (NF fix used/rejected), `cal_step`. |
| `platoon_twin_v3.m` | Monte Carlo comparison of sensing schemes under three packet-loss scenarios. |
| `plot_switching.m` | Runs one world of scenario C with the v5 settings and plots, for the car whose antenna breaks, when each part switches: messages received/lost, radar on/out, NF fixes used/rejected, calibration steps, antenna masking, which sensors feed the gap, controller mode, and σ / margin / real error. Writes `switching_timeline.png`, `switching_zoom.png`. |
| `platoon_twin_v5.m` | v5 Monte Carlo (20 runs, h₀ = 0.3 s, common random numbers, honest filter): 11 schemes (the v4 ones plus dCACC / NF+radar+twin / NF+radar+twin+cal with uncertainty-aware spacing) x 4 scenarios (A-C as v4, D = GE loss + radar outage 10-40 s). Writes `results_v5.csv`, `results_v5.mat`, `platoon_v5.png`, `platoon_v5_summary.png`. |
| `platoon_twin_v4.m` | v4 Monte Carlo (20 runs): 8 schemes x 3 scenarios (no loss; Gilbert-Elliott loss; GE loss + radar outage 25-40 s + 60° element fault at 30 s). Writes `results_v4.csv`, `results_v4.mat`, `platoon_v4.png`, `platoon_v4_summary.png`. |
| `headway_sweep.m` | v5 minimum-safe-headway sweep with common random numbers: 13 schemes incl. dCACC, NF+radar(+twin)(+cal) and the two adaptive-spacing schemes, 4 loss settings (none, GE, GE + outage 25-40 s, GE + outage 10-40 s). Writes `headway_sweep_v5.csv`, `headway_sweep_v5_detail.csv`, `headway_sweep_v5.png`. The v3 and v4 sweep files are left as they are. |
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
- dCACC radar is 0.1 s better on this test. At h = 0.2-0.3 s the fused schemes fail only the string test by a small margin (γ_a ≈ 1.013 vs 1.010) while keeping larger minimum gaps (2.12 m vs 2.04 m at h = 0.2 s, GE loss). **Resolved in v5:** this was a random-number artefact. The NF code draws extra random numbers, which changed the packet-loss pattern each scheme saw. With common random numbers, a fused scheme that never uses NF gives exactly the same trajectory as dCACC, and dCACC and the full system have identical γ_a (1.0084 at h = 0.3 s).
- The headway test is not sensitive to gap-estimate accuracy (all schemes are dominated by packet-loss dynamics), so it hides the main benefit of the full system, which shows up in `platoon_twin_v4` as gap accuracy during radar failure.

![Minimum headway v4](headway_sweep_v4.png)

> **About these v4 numbers and figures.** The tables and the `platoon_v4*.png` / `headway_sweep_v4.png` figures in this commit come from a line-by-line Python port of `platoon_sim.m` used to validate the MATLAB code; the `.m` files themselves have not yet been run in MATLAB. Running `platoon_twin_v4` and `headway_sweep` overwrites these figures and CSVs with MATLAB's own output. Expect the same trends; exact numbers can differ because MATLAB and Python draw different random numbers.

### Platoon v5: uncertainty-aware spacing

`platoon_twin_v5.m` asks what the better gap estimate is *worth*. If a car knows how uncertain it is about the gap, it can keep a tight gap while it's confident and back off only when it isn't. v5 runs a tighter platoon (base headway h₀ = 0.3 s) with the same sensor imperfections as v4, plus scenario D: a 30 s radar outage (10-40 s) during bursty packet loss. Three changes make this meaningful:

1. **Fair comparison (common random numbers).** In v4, the NF code drew extra random numbers, so different schemes saw different packet-loss patterns in the same run. Now every scheme sees the same losses and noise in run r. Check: with radar always on, a fused scheme that never uses NF reproduces dCACC exactly.
2. **Honest uncertainty.** Before the filter's σ_gap can set the spacing, it has to be honest. Without modelling odometry drift, both filters were overconfident (real error inside 3σ only ~76% of the time). With `q_odo = 0.008` they are consistent (~98-99.5%).
3. **Spacing policy.** Desired gap = r + h₀·v + m(t), with m(t) → 3·σ_gap + 0.8 s·v while in ACC fallback, slew-limited.

Reference results, h₀ = 0.3 s, 20 runs (worst = worst minimum gap over all runs; margin = mean extra gap during the radar outage; in 3σ = share of time the real gap error is within 3σ_gap):

| Scheme | D: P(crash) | D: worst gap [m] | D: mean gap [m] | C / D: margin in outage [m] | in 3σ (D) |
|---|---|---|---|---|---|
| dCACC, fixed spacing | 0.05 | -1.30 | 5.40 | 0 / 0 | 99.8 % |
| NF+radar (no twin), fixed | 0.15 | diverged | - | 0 / 0 | 86.0 % |
| NF+radar+twin+cal, fixed | 0.05 | -1.36 | 5.39 | 0 / 0 | 99.5 % |
| dCACC, adaptive | **0** | 0.72 | 5.89 | 0.86 / 0.72 | 99.7 % |
| NF+radar+twin, adaptive | **0** | 0.63 | 5.55 | 0.16 / 0.12 | 86.5 % |
| **NF+radar+twin+cal, adaptive** | **0** | 0.63 | **5.54** | **0.16 / 0.12** | **99.5 %** |

In scenarios A and B no fused scheme crashes, with fixed or adaptive spacing, and the margin stays small for all (≈ 0.08-0.14 m mean).

What the numbers say:

- **At h₀ = 0.3 s, fixed spacing is not safe through a long radar outage**, whatever the sensing: dCACC and the full system each crash once in 20 runs. The crash isn't an estimation error (the full system knew the gap to about 1 cm at the time); a packet-loss burst during hard braking leaves the car with no feedforward and no radar, i.e. ACC at 0.3 s headway.
- **Uncertainty-aware spacing removes every crash** in all four scenarios, for all three schemes it was tested with (dCACC, NF+radar+twin, NF+radar+twin+cal).
- **The full system pays about 5-6x less for that safety.** During the radar outage, dCACC has to add 0.7-0.9 m to every gap, the full system 0.12-0.16 m, because near-field ranging keeps its σ_gap small. In scenario D its platoon is about 0.35 m per gap (6 %) shorter than adaptive dCACC.
- **The twin matters when radar is gone.** Without the twin, NF+radar diverges in the long outage (3 crashes in 20 runs, gap estimate off by 16 m): with nothing else to check it against, a bad near-field fix goes straight into the filter. With the twin it stays at a few cm.
- **Radar-aided calibration is what makes the uncertainty honest.** Without it, the remaining array bias isn't in the filter's error model, so the real error is outside 3σ about 13 % of the time. The margin is then too small for the real error. It caused no crash here, because the errors are only a few cm, but the safety argument no longer holds.
- **Cost:** acceleration amplification rises slightly with the margin (γ_a ≈ 1.011 vs 1.008 in scenario D), and spacing error measured against r + h₀v is larger by construction, because the car deliberately keeps the extra margin.

![Platoon v5](platoon_v5.png)
![Platoon v5 summary](platoon_v5_summary.png)

### Minimum safe headway (v5)

`headway_sweep.m` (v5) repeats the sweep with common random numbers and the honest filter, adds the two adaptive-spacing schemes, and adds the long radar outage. For adaptive schemes, h is the base headway h₀.

| Scheme | no loss | GE loss | GE + outage 25-40 s | GE + outage 10-40 s |
|---|---:|---:|---:|---:|
| ideal | 0.1 | 0.1 | 0.1 | 0.1 |
| ACC (radar) | 1.1 | 1.1 | >1.6 | >1.6 |
| CACC radar | 0.1 | 0.6 | 1.5 | >1.6 |
| dCACC radar | 0.1 | 0.3 | 0.3 | 0.5 |
| CACC GNSS-DGNSS | 0.3 | 0.9 | 0.9 | 0.9 |
| CACC GNSS-RTK | 0.1 | 0.9 | 0.9 | 0.9 |
| CACC NF | 0.1 | 0.9 | 0.9 | 0.9 |
| CACC NF cal3deg | 0.1 | 0.9 | 0.9 | 0.9 |
| NF+radar | 0.1 | 0.3 | 0.3 | 0.6 |
| NF+radar+twin | 0.1 | 0.3 | 0.3 | 0.6 |
| NF+radar+twin+cal | 0.1 | 0.3 | 0.3 | 0.6 |
| dCACC adaptive | 0.1 | 0.2 | 0.3 | 0.3 |
| NF+radar+twin+cal adaptive | 0.1 | 0.2 | 0.3 | 0.4 |

- **The v4 "dCACC is 0.1 s better" result is gone.** With fair random numbers, dCACC and every fused scheme need the same 0.3 s under bursty loss and under the 25-40 s outage.
- **A long radar outage pushes every fixed-spacing scheme to 0.5-0.6 s.** Adaptive spacing brings it back to 0.3 s (dCACC) and 0.4 s (full system). ACC and plain CACC radar find no safe headway at all once radar is lost for long.
- **Where the full system loses:** with adaptive spacing in the long outage it misses h₀ = 0.3 s only on the string test (γ_a = 1.0107 vs the 1.01 limit; its gaps pass). Its margin follows σ_gap, which jumps with every packet-loss burst while radar is down, so the margin is small but spiky. dCACC's margin is about 5x larger but steady, which damps the platoon. Smoothing the margin (e.g. low-pass filtering σ_gap) is the obvious next step.
- **This test ignores how much margin a scheme adds.** At the same h₀ = 0.3 s in scenario D, the adaptive full system keeps a 0.35 m shorter mean gap than adaptive dCACC (v5 Monte Carlo), so "smallest h₀" and "shortest platoon" are not the same question.

![Minimum headway v5](headway_sweep_v5.png)

> **About the v5 numbers and figures.** As for v4, the tables and `platoon_v5*.png` / `headway_sweep_v5.png` come from the line-by-line Python port used to validate the MATLAB code; the MATLAB scripts overwrite them when run. MATLAB draws different random numbers, so expect the same trends, not identical values (with only 20 runs, a 1-in-20 crash may show up in a different run, or not at all).

### How the system switches

Two separate things switch, and it helps to keep them apart:

- **Sensing: where the gap measurement comes from.** This is the *scheme* (ACC radar, CACC radar, dCACC, NF only, NF+radar(+twin)(+cal)). Inside the fused schemes there is no hard switch: one Kalman filter takes whatever arrives (V2X message every 0.1 s, radar every 72 ms, NF fix with each received message once the twin approves it) and weights each by its uncertainty.
- **Control: what the controller does with it.** This is the *mode*, checked every 10 ms:

| Mode | When | Feedforward | Gains |
|---|---|---|---|
| CACC | newest message ≤ 0.5 s old | predecessor's acceleration from the message | kp 0.2, kd 0.7 |
| dCACC | message older than 0.5 s, radar working | own acceleration + filter's relative-acceleration estimate | kp 0.2, kd 0.7 |
| ACC | message older than 0.5 s, no radar | none | kp 1.5, kd 2.0 |

The next message that arrives returns the car to CACC. The twin makes two decisions per packet: reject the NF fix if the fit fails the χ² health test (χ²/dof > 2.08), and after 3 failures in a row mask the element whose removal makes the fit healthy (at most 3 elements). Radar-aided calibration runs only when the fix is healthy and radar is working; it pauses during a radar outage, and the array keeps what it learned. The uncertainty-aware margin follows 3σ (+0.8 s·v in ACC), rising at most 1 m/s and falling at most 0.5 m/s.

`plot_switching.m` shows all of this for one run of scenario C (the figures below come from the Python port; running the script replaces them with MATLAB's). In the reference run, after the warm-up the gap was measured by radar + NF 51 % of the time, radar only 8 % (lost packets, since NF rides on the packet), NF only 35 % (radar outage) and nothing 6 % (a packet-loss burst during the outage). ACC happens exactly in those "nothing" stretches: no message, no radar, and therefore no NF either.

![Switching timeline](switching_timeline.png)
![Switching zoom](switching_zoom.png)

### Status, limitations and next steps

What the work shows so far (Python reference values; MATLAB runs pending):

- Calibration, not noise, limits near-field ranging; the array cannot learn the range-like part of its error without an external reference, and a radar reference must be distance-weighted.
- Near-field alone is not a safe gap sensor under bursty packet loss; fused with radar and checked by the array twin, it keeps the gap estimate at ~3 cm in every scenario, including a radar outage with an antenna fault.
- With uncertainty-aware spacing, a 0.3 s headway platoon had no crashes in any scenario, and the full system needed about 5-6x less extra margin than radar-only dCACC during radar loss.

Known limitations:

- All v4/v5 numbers come from the Python validation port; the MATLAB scripts still have to be run.
- The channel has no multipath (road reflection, scattering, car body); phase-based ranging is sensitive to it.
- No comparison yet with 3GPP Rel-18 sidelink positioning (SL-RTT / SL-AoA), whose accuracy is limited by the ITS-band bandwidth.
- 20 runs per case is too few for crash probabilities; radar outages hit all cars at once; spacing parameters (κ, h_fb, slew rates, q_odo) were tuned on the test scenarios.
- In the long-outage headway sweep, adaptive dCACC still needs a smaller base headway (0.3 s vs 0.4 s), because the filter's σ jumps when nothing is measured, making the full system's margin spiky.

Next steps:

1. Run all scripts in MATLAB; 200-500 runs per case with confidence intervals; per-vehicle radar faults.
2. Add a multipath channel and separate hardware faults from multipath in the twin.
3. Add an SL-RTT / AoA baseline at 20 and 100 MHz.
4. Candidate headline contributions: radar-free self-calibration from platoon motion (the gap changes in a way known from the V2X-reported speeds, which should make the range-like calibration error observable), gap integrity monitoring (protection levels instead of 3σ), or near-field verification of V2X position claims (misbehaviour detection).
5. Hardware: a scaled switched array (e.g. 8 elements, 0.5 m at 5.8 GHz, near field to ~10 m) with phase extraction, the quadratic estimator and the health test on the ZedBoard/PYNQ FPGA.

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
   ```

   v5 (uncertainty-aware spacing, fair comparison):

   ```matlab
   platoon_twin_v5        % ~15-30 min, writes results_v5.csv and platoon_v5*.png
   plot_switching         % < 2 min, writes switching_timeline.png and switching_zoom.png
   headway_sweep          % ~1-3 h, writes headway_sweep_v5*.csv and headway_sweep_v5.png
   plot_headway_sweep('headway_sweep_v5.csv')   % redraw without rerunning
   plot_headway_sweep('headway_sweep_v4.csv')   % redraw the v4 figure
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

   The same world with v5 uncertainty-aware spacing:

   ```matlab
   cfg.h = 0.3; cfg.crn = true; cfg.fus.q_odo = 0.008;
   cfg.adapt.kappa = 3; cfg.adapt.h_fb = 0.8;
   o = platoon_sim(cfg, 'nf_radar_twin_cal', 1);
   plot(o.t, o.margin.'); xlabel('t [s]'); ylabel('spacing margin m(t) [m]');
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
- Uncertainty-aware spacing: using the estimator's own confidence to set the gap.
