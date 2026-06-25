# Flexible-Joint Contact Control in Drake

This repository contains the final version of a Drake-based robotics dynamics and control project.

The project studies a 2-DOF planar manipulator with flexible joints performing wall-contact motion. The goal is to approach a wall and draw a near-vertical line while handling elastic joint deflection, motor torque saturation, gravity, and contact interaction.

## Final Controller

The submitted controller combines:

- joint-space PD posture regulation
- Jacobian-transpose task-space interaction control
- gravity compensation
- motor-side damping
- torque saturation
- a minimum-jerk wall-tracing trajectory

The final result improves the wall-tracing distance compared with earlier attempts, but it does not fully reach the desired lower endpoint. The limitation is discussed in the report.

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

## Running

This project requires Drake / `pydrake`.

```bash
python k24041876.py
```

To regenerate the contact-rich execution reliability experiment:

```bash
python run_contact_reliability.py
```

This compares the baseline controller against the risk-aware damping controller and writes:

- `outputs/contact_reliability/contact_metrics.csv`
- `outputs/contact_reliability/trajectory_residual.csv`
- `outputs/contact_reliability/contact_diagnostics.csv`
- `outputs/contact_reliability/risk_aware_damping_summary.csv`
- `reports/contact_execution_reliability_report.md`

On the original WSL environment, the working interpreter was:

```bash
/home/wty921/miniconda3/bin/python
```
