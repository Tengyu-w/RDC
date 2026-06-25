# Execution Reliability in Contact-Rich Robot Control

中文题目：接触丰富机器人控制中的执行可靠性

## Takeaway

This upgrade turns the RDC wall-contact simulation into an execution-reliability study. It adds contact metrics, risk-aware damping, action-outcome residuals, per-step diagnostics, and visual evidence. The result is deliberately evidence-first: risk-aware damping improved trace length and mean tracking error in this rollout, but it did not solve torque saturation and it introduced more contact oscillation and elastic-energy risk.

## Today’s Upgrade

- Added contact reliability metrics: contact establishment time, contact losses, penetration, saturation, tracking error, and energy risk.
- Added a risk-aware damping controller that changes damping and wall-tracing speed using energy, saturation, and contact-oscillation risk.
- Added action-outcome residual logging: planned tip position, actual tip position, residual, and residual growth warnings.
- Added per-step contact diagnostics and visualization figures so the controller behavior can be inspected directly.

## Visual Evidence

### 1. Reliability Pipeline

![Reliability pipeline](../outputs/contact_reliability/figures/05_reliability_pipeline.png)

### 2. Original Drake Simulation Summary Plots

| Baseline V9 | Risk-aware damping |
|---|---|
| ![Baseline simulation summary](../outputs/contact_reliability/baseline_v9_plot.png) | ![Risk-aware simulation summary](../outputs/contact_reliability/risk_aware_damping_plot.png) |

### 3. Metric Comparison

![Metric comparison](../outputs/contact_reliability/figures/01_metric_summary.png)

### 4. Planned vs Actual Tip Trajectory

![Trajectory overlay](../outputs/contact_reliability/figures/02_trajectory_overlay.png)

### 5. Action-Outcome Residual Timeline

![Residual timeline](../outputs/contact_reliability/figures/03_residual_timeline.png)

### 6. Contact and Risk Timeline

![Contact risk timeline](../outputs/contact_reliability/figures/04_contact_risk_timeline.png)

## Key Numbers

| metric | unit | baseline controller | risk-aware damping | result |
|---|---:|---:|---:|---|
| contact_established_time | s | 4.001 | 4.001 |  |
| contact_loss_count | events | 0 | 4 | worse |
| wall_penetration_mean | m | 7.8897e-09 | 1.61532e-08 | worse |
| wall_penetration_max | m | 9.20698e-05 | 0.000101086 | worse |
| torque_saturation_rate | ratio | 0.999893 | 0.999893 | unchanged |
| tracking_error_mean | m | 0.373716 | 0.341784 | improved |
| energy_risk | risk | 0 | 0.877625 | worse |
| contact_oscillation_index | m/s | 0.01339 | 0.0568658 | worse |
| trace_length_m | m | 0.771574 | 0.890513 | improved |
| final_error_m | m | 0.443414 | 0.364911 | improved |

## Interpretation

Confirmed facts from this rollout: both controllers establish contact at about 4.001 s. Risk-aware damping increases trace length from 0.771574 m to 0.890513 m, reduces mean tracking error from 0.373716 m to 0.341784 m, and reduces final error from 0.443414 m to 0.364911 m.

The same evidence also shows unresolved execution risk: torque saturation remains almost continuous, contact oscillation is higher under the risk-aware controller, and energy risk increases. So the honest conclusion is not that the new controller is universally better; it is that the upgraded metrics make low-level reliability failures visible and measurable.

## Action-Outcome Residual

The residual table records the planned tip position, actual tip position, and residual at every 1 ms step. A sustained increase in residual norm is marked as a warning. This mirrors the surgical-robotics idea of policy-planned motion versus robot-executed motion: if the residual keeps growing, execution is becoming unreliable.

## Limitations

- Only one deterministic rollout per controller is reported; this is preliminary evidence, not a statistical claim.
- Contact is inferred from wall-gap geometry in simulation, not a real force/torque sensor.
- The risk-aware controller is intentionally simple and still suffers from severe torque saturation.

## Recommended Next Experiment

Run a sweep over wall friction, wall damping, torque limits, and trajectory speed. Report mean and worst-case contact loss, penetration, residual growth, saturation rate, and trace length. This would turn the current single-rollout prototype into a stronger reliability evaluation.

## Outputs

- `/mnt/c/Users/77941/Desktop/robotics dynamical control/k24041876/outputs/contact_reliability/contact_metrics.csv`
- `/mnt/c/Users/77941/Desktop/robotics dynamical control/k24041876/outputs/contact_reliability/trajectory_residual.csv`
- `/mnt/c/Users/77941/Desktop/robotics dynamical control/k24041876/outputs/contact_reliability/contact_diagnostics.csv`
- `/mnt/c/Users/77941/Desktop/robotics dynamical control/k24041876/outputs/contact_reliability/risk_aware_damping_summary.csv`
- `/mnt/c/Users/77941/Desktop/robotics dynamical control/k24041876/outputs/contact_reliability/figures`

## Email Contribution Sentence

我的 RDC 项目让我理解执行可靠性不只是感知或策略问题，也和接触动力学、力矩限制、阻尼、轨迹跟踪和控制器饱和有关。
