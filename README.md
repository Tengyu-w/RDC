# Flexible-Joint Contact Control in Drake

Research code and public evidence for studying execution reliability in a
Drake-based flexible-joint contact-control project.

The project studies a 2-DOF planar manipulator with flexible joints performing
wall-contact motion. The goal is to approach a wall and draw a near-vertical
line while handling elastic joint deflection, motor torque saturation, gravity,
and contact interaction.

The research upgrade asks a more general robot-learning question:

> When a high-level policy intends a contact-rich motion, can the low-level
> control head expose whether physical execution is becoming unreliable?

This is a research prototype. It is not a hardware-validated safety system and
does not claim real-robot deployment.

## Application Entry

If you are reviewing this repository for PhD fit, start here:

1. [Application index](docs/APPLICATION_INDEX.md)
2. [Research proposal](docs/RESEARCH_PROPOSAL.md)
3. [Experiment evidence summary](docs/EXPERIMENT_EVIDENCE_SUMMARY.md)
4. [Research report](docs/RESEARCH_REPORT.md)
5. [Figure atlas](docs/FIGURE_ATLAS.md)

The intended application framing is trustworthy robot learning and
policy-to-control execution reliability for contact-rich manipulation.

## Final Controller And Reliability Upgrade

The submitted controller combines:

- joint-space PD posture regulation
- Jacobian-transpose task-space interaction control
- gravity compensation
- motor-side damping
- torque saturation
- a minimum-jerk wall-tracing trajectory

The upgraded experiment compares:

- `baseline_v9`: the revised fixed-saturation wall-contact controller.
- `risk_aware_damping`: damping and speed scheduling from elastic-energy,
  saturation, and contact-oscillation risk.
- `policy_conditioned`: high-level route decisions mapped into speed, damping,
  contact, and review behavior inside the same low-level control head.

The strongest claim is not that contact control is solved. The stronger claim
is that the repository now measures how a policy-intended motion can fail at
the physical execution layer.

## What The Policy Layer Actually Controls

The wall-tracing task is still the same: the robot approaches the wall and
slides downward along it. The upgrade is that the controller no longer executes
the downward trace with one fixed behavior. During contact execution, runtime
risk evidence selects a route, and that route changes the control parameters
inside the same controller head.

| Route | Meaning | Speed scale | Damping boost | Control effect |
| --- | --- | ---: | ---: | --- |
| `continue` | Keep tracing normally. | 1.00 | 0.00 | No extra scheduling. |
| `slow_down` | Residual/risk is rising mildly. | 0.98 | 0.04 | Slightly reduce vertical tracing speed. |
| `safe_damping` | Contact, energy, or saturation risk is high. | 0.93 | 0.12 | Add Cartesian and motor damping. |
| `recontact` | Contact may be weakening. | 0.88 | 0.10 | Slow down and bias the controller toward recontact. |
| `hold_review` | Execution is too risky for normal tracing. | 0.80 | 0.20 | Stronger damping and conservative motion. |

These route values are not only labels. They enter the control law directly:

```python
v_des_eff[1] *= speed_scale
dx = 3.0 + 5.0 * damping_risk + 2.0 * damping_boost
dz = 24.0 + 12.0 * damping_risk + 8.0 * damping_boost
Kd_motor += np.array([2.0, 4.0]) * damping_risk
```

So the policy-conditioned layer controls:

- the downward wall-tracing speed;
- Cartesian contact damping in x and z;
- motor-side damping for flexible-joint oscillation;
- contact force limits and task-space weight;
- the route log used to audit execution.

In the current policy-conditioned rollout, the route distribution was:

| Route | Steps |
| --- | ---: |
| `continue` | 4658 |
| `safe_damping` | 22994 |
| `slow_down` | 10 |
| `hold_review` | 338 |

The mean speed scale was `0.940`, which means the policy layer was actively
modulating how the wall trace was executed rather than only logging risk after
the fact.

## Key Results Snapshot

| Metric | Baseline V9 | Risk-aware damping | Policy-conditioned |
| --- | ---: | ---: | ---: |
| Trace length (m) | 0.772 | 0.891 | 0.889 |
| Mean tracking error (m) | 0.374 | 0.342 | 0.327 |
| Final error (m) | 0.443 | 0.365 | 0.365 |
| Contact losses | 0 | 4 | 2 |
| Energy risk | 0.000 | 0.878 | 0.858 |
| Contact oscillation | 0.013 | 0.057 | 0.049 |
| Torque saturation | 0.9999 | 0.9999 | 0.9999 |

Policy-conditioned scheduling keeps nearly the same wall-tracing distance as
risk-aware damping while improving mean tracking error, contact losses, energy
risk, and contact oscillation in this rollout. Torque saturation remains the
main unresolved bottleneck.

## Repository Contents

- `k24041876.py` - final controller and simulation loop
- `simulator_setup.py` - Drake plant, flexible joints, and wall setup
- `plotting.py` - plotting utilities
- `control_results_final.png` - final simulation result
- `K24041876_Revised_Submission.pdf` - final report
- `run_contact_reliability.py` - batch runner for the execution-reliability upgrade
- `build_contact_reliability_visuals.py` - visualization/report builder for contact reliability results
- `outputs/contact_reliability/` - generated metrics, residual logs, diagnostics, and figures
- `reports/contact_execution_reliability_report.md` - upgraded reliability report
- `docs/` - application-facing proposal, report, evidence summary, and figure atlas

## Running

This project requires Drake / `pydrake`.

```bash
python k24041876.py
```

To regenerate the contact-rich execution reliability experiment:

```bash
python run_contact_reliability.py
```

This compares three controller conditions:

- `baseline_v9`: the revised fixed-saturation wall-contact controller.
- `risk_aware_damping`: a controller that schedules damping and speed from elastic-energy, saturation, and contact-oscillation risk.
- `policy_conditioned`: a high-level execution supervisor that routes policy intent into low-level control modes such as `continue`, `slow_down`, `safe_damping`, `recontact`, and `hold_review`.

The policy-conditioned condition is intentionally a transparent supervisor, not a trained RL claim. Its purpose is to connect high-level policy decisions to physical control evidence: residual growth, contact loss, torque saturation, elastic energy, and route interventions.

Implementation note: all controller logic is still written in the single control head inside `k24041876.py`. The policy-conditioned layer does not replace the controller with a separate learned policy; it routes high-level intent into the same low-level control function.

The batch run writes:

- `outputs/contact_reliability/contact_metrics.csv`
- `outputs/contact_reliability/trajectory_residual.csv`
- `outputs/contact_reliability/contact_diagnostics.csv`
- `outputs/contact_reliability/risk_aware_damping_summary.csv`
- `reports/contact_execution_reliability_report.md`

## PhD Application Framing

This upgrade reframes the coursework controller as an execution-reliability bridge:

```text
high-level policy intent
  -> route decision
  -> speed / damping / contact-mode control
  -> Drake flexible-joint contact simulation
  -> residual, saturation, contact, and energy-risk evidence
```

The strongest claim is not that the controller is solved. The stronger claim is that the project measures how a learned or scripted policy can fail at the physical execution layer, and how those failures can be routed into conservative control behavior.

On the original WSL environment, the working interpreter was:

```bash
/home/wty921/miniconda3/bin/python
```
