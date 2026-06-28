# Experiment Evidence Summary

This document is the compact research narrative behind the repository. It is
written for a PhD supervisor who wants to understand what was done, why each
step was necessary, what the evidence shows, and where the work remains
limited.

## 1. Starting Problem

The original coursework problem was a flexible-joint 2-DOF manipulator tracing
a near-vertical line while interacting with a wall. The controller needed to
handle gravity, elastic joint deflection, motor torque saturation, and contact
interaction.

The upgraded research question is:

> Can low-level control evidence reveal when policy-intended contact execution
> is becoming unreliable?

## 2. Baseline Controller

The baseline controller combines:

- joint-space posture regulation;
- Jacobian-transpose task-space interaction control;
- gravity compensation;
- motor damping;
- torque saturation;
- minimum-jerk wall-tracing reference motion.

The baseline is useful because it gives a concrete physical execution layer
instead of only a policy or perception monitor.

## 3. Risk-Aware Damping Upgrade

The first reliability upgrade uses elastic-energy risk, saturation history, and
contact-gap oscillation to schedule damping and wall-tracing speed.

This variant improves task completion in the deterministic rollout:

- trace length: 0.772 m to 0.891 m;
- mean tracking error: 0.374 m to 0.342 m;
- final error: 0.443 m to 0.365 m.

It also exposes unresolved risks:

- contact losses increase from 0 to 4;
- contact oscillation increases;
- energy risk appears;
- torque saturation remains almost continuous.

The conclusion is not that risk-aware damping solves the task. The conclusion
is that reliability metrics make the tradeoff visible.

## 4. Policy-Conditioned Scheduling

The second upgrade adds a transparent policy-conditioned scheduler. It routes
runtime evidence into:

- `continue`;
- `slow_down`;
- `safe_damping`;
- `recontact`;
- `hold_review`.

Important implementation detail: the route layer does not replace the
controller. It schedules the same control head inside `k24041876.py`.

The policy-conditioned run keeps nearly the same trace length as risk-aware
damping while improving several reliability metrics:

| Metric | Risk-aware damping | Policy-conditioned | Direction |
| --- | ---: | ---: | --- |
| Trace length (m) | 0.891 | 0.889 | nearly unchanged |
| Mean tracking error (m) | 0.342 | 0.327 | improved |
| Final error (m) | 0.365 | 0.365 | slightly improved |
| Contact losses | 4 | 2 | improved |
| Contact oscillation | 0.057 | 0.049 | improved |
| Energy risk | 0.878 | 0.858 | improved |

## 5. Action-Outcome Residuals

The residual logs compare planned tip position with actual tip position at
every 1 ms step. Sustained residual growth is marked as a warning.

This mirrors the policy-execution question used in robot learning:

> The policy may plan a motion, but did the robot physically produce the
> intended outcome?

## 6. Route-Level Evidence

The policy-conditioned controller records:

- route counts;
- policy risk;
- residual risk;
- contact-loss risk;
- speed scaling;
- damping risk;
- contact state.

In the current rollout, most policy interventions are `safe_damping`, with a
smaller number of `hold_review` events. This shows that the system is not just
plotting a scalar risk value; it is translating execution evidence into an
auditable route.

## 7. Limitations

- Only one deterministic rollout per controller is reported.
- The controller remains heavily torque-saturated.
- Contact is inferred from simulation geometry.
- The policy layer is a transparent scheduler, not a learned RL policy.
- No real robot or hardware-facing code is run.

## 8. Final Claim

The strongest claim is:

> A contact-rich control project can be reframed as a policy-to-control
> execution reliability study by logging residuals, contact diagnostics,
> saturation, energy risk, and policy-conditioned route interventions inside
> the same low-level control head.

