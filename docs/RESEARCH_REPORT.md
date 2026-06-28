# Research Report

## Project Summary

This repository studies execution reliability in a Drake-based flexible-joint
contact-control simulation. The original task is a 2-DOF planar manipulator
approaching a wall and drawing a near-vertical line under elastic joints,
gravity, torque saturation, and contact interaction.

The research upgrade reframes the task as a policy-to-control reliability
problem. The main contribution is not a new learned controller. Instead, the
project keeps the controller in one low-level control head and adds auditable
evidence for whether high-level action intent is being physically executed
reliably.

## System

The system contains:

- a Drake flexible-joint manipulator and wall-contact setup;
- a minimum-jerk Cartesian reference trajectory;
- inverse kinematics and damped pseudo-inverse velocity tracking;
- joint-space posture regulation;
- Jacobian-transpose task-space contact control;
- gravity compensation;
- motor-side damping;
- torque saturation;
- execution-reliability diagnostics.

## Controller Variants

### Baseline V9

The baseline is the revised fixed-saturation controller from the final
coursework version. It provides the main physical controller and establishes a
reference rollout.

### Risk-Aware Damping

The risk-aware damping variant schedules damping and speed using:

- elastic energy;
- contact-gap oscillation;
- torque saturation history.

This variant improves trace length and tracking error in the current rollout,
but also creates more contact losses and higher energy/contact oscillation
risk.

### Policy-Conditioned Controller

The policy-conditioned controller adds a transparent route layer:

```text
execution evidence
  -> continue / slow_down / safe_damping / recontact / hold_review
  -> speed, damping, contact, and task-weight scheduling
  -> same low-level control head
```

This is the important code-structure claim: the policy layer is not a separate
controller. It schedules the existing control head inside `k24041876.py`.

## Metrics

The evaluation logs:

- contact establishment time;
- contact loss count;
- wall penetration mean and max;
- torque saturation rate;
- mean and max tracking error;
- elastic energy risk;
- contact oscillation;
- residual growth events;
- trace length;
- final error;
- route counts and policy risk for the policy-conditioned controller.

## Current Results

| Metric | Baseline V9 | Risk-aware damping | Policy-conditioned |
| --- | ---: | ---: | ---: |
| Contact established time (s) | 4.001 | 4.001 | 4.001 |
| Contact losses | 0 | 4 | 2 |
| Wall penetration max (m) | 0.000092 | 0.000101 | 0.000107 |
| Torque saturation rate | 0.9999 | 0.9999 | 0.9999 |
| Mean tracking error (m) | 0.374 | 0.342 | 0.327 |
| Energy risk | 0.000 | 0.878 | 0.858 |
| Contact oscillation | 0.013 | 0.057 | 0.049 |
| Trace length (m) | 0.772 | 0.891 | 0.889 |
| Final error (m) | 0.443 | 0.365 | 0.365 |

## Interpretation

The baseline is conservative in some contact metrics but traces a shorter wall
segment. Risk-aware damping improves task progress but exposes contact losses,
elastic energy risk, and oscillation.

Policy-conditioned scheduling keeps nearly the same trace length as risk-aware
damping and improves mean tracking error, final error, contact loss count,
contact oscillation, and energy risk relative to risk-aware damping.

The most important limitation is that all controllers remain almost fully
torque-saturated. This means the correct research conclusion is not that the
controller is solved. The stronger conclusion is that the project now makes
the low-level execution bottleneck measurable.

## Relation To Broader Portfolio

This project complements reliability-aware perception and surgical RL work:

- ECG reliability asks when a classifier prediction should be trusted.
- Surgical RL reliability asks when a policy rollout should recover, review, or
  stop.
- This RDC project asks whether the physical control layer actually executed
  the intended motion reliably.

Together, the projects form a line from perception reliability to policy
reliability to physical execution reliability.

## Reproducibility

The original working interpreter was:

```bash
/home/wty921/miniconda3/bin/python
```

Regenerate all current evidence:

```bash
python run_contact_reliability.py
```

This writes CSV diagnostics, metrics JSON files, figures, and the Markdown
report in `reports/contact_execution_reliability_report.md`.

## Limitations

- Simulation only.
- Single deterministic rollout per controller.
- No hardware validation.
- No learned policy training.
- No statistical robustness sweep yet.
- Contact inferred from geometry rather than force sensing.
- Torque saturation remains unresolved.

## Next Work

The most useful next experiment is a robustness sweep over torque limits,
trajectory speed, wall friction, wall damping, and wall stiffness. The key
question should be whether policy-conditioned route scheduling reduces
worst-case residual growth and contact loss under changed dynamics.

