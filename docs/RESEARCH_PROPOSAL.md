# Research Proposal

## Title

Policy-Conditioned Execution Reliability for Contact-Rich Robot Control

## Motivation

Modern robot policies can produce plausible high-level actions while still
failing at the physical execution layer. A policy may intend to maintain
contact, trace a surface, or recover from drift, but the low-level controller
may experience actuator saturation, elastic energy buildup, contact loss,
penetration, oscillation, or growing action-outcome residuals.

This project asks how a robotics control system can expose those execution
failures without overclaiming closed-loop safety. It uses a Drake flexible-joint
wall-contact simulation as a controlled setting where contact-rich execution
can be measured directly.

## Research Question

When a high-level policy intends a contact-rich motion, can the same low-level
control head expose execution unreliability and route conservative behavior
before failure becomes invisible in final-position metrics?

## Hypothesis

A policy-conditioned reliability layer can improve interpretability and some
execution metrics by turning residual, contact, energy, and saturation evidence
into route decisions such as `continue`, `slow_down`, `safe_damping`,
`recontact`, and `hold_review`.

The hypothesis is intentionally modest. The project does not claim that this
solves contact control or robot safety. It claims that policy intent can be
audited at the physical control layer.

## Method

The controller remains one low-level control head in `k24041876.py`.

```text
planned contact motion
  -> one control head
  -> optional policy-conditioned scheduling
  -> flexible-joint Drake simulation
  -> residual/contact/saturation/energy evidence
  -> route-level interpretation
```

The comparison includes:

1. `baseline_v9`: fixed revised wall-contact controller.
2. `risk_aware_damping`: damping and speed scheduling from energy, saturation,
   and contact oscillation risk.
3. `policy_conditioned`: high-level route decisions mapped into speed,
   damping, contact behavior, and review-style interventions inside the same
   controller.

## Current Evidence

Single-rollout results show:

| Metric | Baseline | Risk-aware damping | Policy-conditioned |
| --- | ---: | ---: | ---: |
| Trace length (m) | 0.772 | 0.891 | 0.889 |
| Mean tracking error (m) | 0.374 | 0.342 | 0.327 |
| Final error (m) | 0.443 | 0.365 | 0.365 |
| Contact losses | 0 | 4 | 2 |
| Energy risk | 0.000 | 0.878 | 0.858 |
| Contact oscillation | 0.013 | 0.057 | 0.049 |
| Torque saturation | 0.9999 | 0.9999 | 0.9999 |

Interpretation: policy-conditioned scheduling keeps nearly the same trace
length as risk-aware damping while improving mean tracking error, final error,
contact loss count, contact oscillation, and energy risk versus the risk-aware
variant. However, torque saturation remains almost continuous, so the project
should not claim solved control.

## Proposed Next Experiments

- Sweep wall friction, wall damping, wall stiffness, trajectory speed, and
  torque limits.
- Report mean and worst-case contact loss, penetration, residual growth, energy
  risk, and trace length.
- Add a simple high-level policy stub that emits route intents from external
  rollout logs.
- Compare route timing: immediate damping, delayed damping, recontact, and hold.
- Test whether residual thresholds generalize under changed contact dynamics.

## Expected Contribution

The expected contribution is a small but clear bridge between high-level robot
policy reliability and low-level physical execution:

> A policy may choose the intended action, but the control layer must reveal
> whether that action is physically being executed reliably.

## Scope

This is a research prototype and simulation study. It is not a hardware safety
system, not an RL training result, and not a formal stability proof.

