# Execution Reliability in Contact-Rich Robot Control

中文题目：接触丰富机器人控制中的策略条件执行可靠性

## Takeaway

This upgrade turns the RDC wall-contact simulation into an execution-reliability study. It adds contact metrics, risk-aware damping, policy-conditioned execution routing, action-outcome residuals, per-step diagnostics, and visual evidence. The result is deliberately evidence-first: the comparison asks which execution risks improve, which remain unresolved, and whether a high-level policy route can be audited at the low-level control layer.

## Today's Upgrade

- Added contact reliability metrics: contact establishment time, contact losses, penetration, saturation, tracking error, and energy risk.
- Added a risk-aware damping controller that changes damping and wall-tracing speed using energy, saturation, and contact-oscillation risk.
- Added a policy-conditioned supervisor that maps high-level routes into speed, damping, contact, and review behavior.
- Kept the implementation in one low-level control head inside `k24041876.py`; the policy layer schedules the existing controller rather than replacing it.
- Added action-outcome residual logging: planned tip position, actual tip position, residual, and residual growth warnings.
- Added per-step contact diagnostics and visualization figures so the controller behavior can be inspected directly.

## Visual Evidence

### 1. Reliability Pipeline

![Reliability pipeline](../outputs/contact_reliability/figures/05_reliability_pipeline.png)

### 2. Original Drake Simulation Summary Plots

| Baseline V9 | Risk-aware damping | Policy-conditioned |
|---|---|---|
| ![Baseline simulation summary](../outputs/contact_reliability/baseline_v9_plot.png) | ![Risk-aware simulation summary](../outputs/contact_reliability/risk_aware_damping_plot.png) | ![Policy-conditioned simulation summary](../outputs/contact_reliability/policy_conditioned_plot.png) |

### 3. Metric Comparison

![Metric comparison](../outputs/contact_reliability/figures/01_metric_summary.png)

### 4. Planned vs Actual Tip Trajectory

![Trajectory overlay](../outputs/contact_reliability/figures/02_trajectory_overlay.png)

### 5. Action-Outcome Residual Timeline

![Residual timeline](../outputs/contact_reliability/figures/03_residual_timeline.png)

### 6. Contact and Risk Timeline

![Contact risk timeline](../outputs/contact_reliability/figures/04_contact_risk_timeline.png)

## Key Numbers

| metric | unit | baseline controller | risk-aware damping | policy-conditioned | risk result | policy vs risk |
|---|---:|---:|---:|---:|---|---|
| contact_established_time | s | 4.001 | 4.001 | 4.001 |  |  |
| contact_loss_count | events | 0 | 4 | 2 | worse | improved |
| wall_penetration_mean | m | 7.8897e-09 | 1.61532e-08 | 2.02256e-08 | worse | worse |
| wall_penetration_max | m | 9.20698e-05 | 0.000101086 | 0.000107032 | worse | worse |
| torque_saturation_rate | ratio | 0.999893 | 0.999893 | 0.999893 | unchanged | unchanged |
| tracking_error_mean | m | 0.373716 | 0.341784 | 0.32678 | improved | improved |
| energy_risk | risk | 0 | 0.877625 | 0.857721 | worse | improved |
| contact_oscillation_index | m/s | 0.01339 | 0.0568658 | 0.0492223 | worse | improved |
| trace_length_m | m | 0.771574 | 0.890513 | 0.889107 | improved | worse |
| final_error_m | m | 0.443414 | 0.364911 | 0.364747 | improved | improved |

## Interpretation

Confirmed facts from this rollout are reported controller by controller rather than as a blanket success claim. Risk-aware damping increases trace length from 0.771574 m to 0.890513 m, reduces mean tracking error from 0.373716 m to 0.341784 m, and reduces final error from 0.443414 m to 0.364911 m. The policy-conditioned run adds an explicit policy-to-control audit trail through route counts, policy risk, speed scaling, and residual risk.

The honest conclusion is not that any single controller is universally better. The important upgrade is that residual growth, contact losses, saturation, energy risk, and route interventions make low-level reliability failures visible, measurable, and connectable to a high-level execution policy.

## Action-Outcome Residual

The residual table records the planned tip position, actual tip position, and residual at every 1 ms step. A sustained increase in residual norm is marked as a warning. This mirrors the surgical-robotics idea of policy-planned motion versus robot-executed motion: if the residual keeps growing, execution is becoming unreliable.

## Limitations

- Only one deterministic rollout per controller is reported; this is preliminary evidence, not a statistical claim.
- Contact is inferred from wall-gap geometry in simulation, not a real force/torque sensor.
- The risk-aware controller is intentionally simple and still suffers from severe torque saturation.

## Recommended Next Experiment

Run a sweep over wall friction, wall damping, torque limits, and trajectory speed. Report mean and worst-case contact loss, penetration, residual growth, saturation rate, and trace length. This would turn the current single-rollout prototype into a stronger reliability evaluation.

## Outputs

- `C:\Users\77941\Desktop\robotics dynamical control\_github_upload\RDC\outputs\contact_reliability\contact_metrics.csv`
- `C:\Users\77941\Desktop\robotics dynamical control\_github_upload\RDC\outputs\contact_reliability\trajectory_residual.csv`
- `C:\Users\77941\Desktop\robotics dynamical control\_github_upload\RDC\outputs\contact_reliability\contact_diagnostics.csv`
- `C:\Users\77941\Desktop\robotics dynamical control\_github_upload\RDC\outputs\contact_reliability\risk_aware_damping_summary.csv`
- `C:\Users\77941\Desktop\robotics dynamical control\_github_upload\RDC\outputs\contact_reliability\figures`

## Email Contribution Sentence

我的 RDC 项目把高层策略意图连接到低层接触控制，用轨迹残差、接触丢失、力矩饱和和弹性能量风险评估机器人执行是否可靠。
