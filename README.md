# Flexible-Joint Contact Control in Drake

This repository contains a Drake-based robotics dynamics and control coursework project for a 2-DOF planar manipulator with flexible joints. The task is to approach a compliant wall and draw a near-vertical line while managing contact, motor torque saturation, and elastic joint wind-up.

## Project Summary

The project studies why aggressive contact control can fail in a flexible-joint robot. In this model, the motor coordinates are not identical to the link coordinates:

```text
q = theta + delta
```

where `theta` is the motor angle and `delta` is the elastic joint deflection. During wall contact, energy can accumulate in the elastic joints, causing delay, oscillation, torque saturation, and incomplete wall tracing.

The final submitted controller, referred to as `Full V9`, combines:

- joint-space PD posture regulation
- Jacobian-transpose task-space interaction control
- gravity compensation
- motor-side damping
- torque saturation
- slower minimum-jerk wall-tracing trajectory
- revised flexible-joint stiffness and link-2 collision geometry

## Key Result

The original Version 8 result only traced about `0.165 m` vertically on the wall. The final fixed V9 configuration traces about `0.772 m`, reaching a minimum contact height of approximately `0.847 m`.

The desired endpoint is lower than this, so the task is improved but not fully solved. This limitation is intentionally reported rather than hidden.

## Ablation Study

The repository includes an ablation runner that separates controller changes from plant/model changes.

| Setting | Controller | Plant | Trace length |
|---|---:|---:|---:|
| V8 original plant | v8 | original | 0.165 m |
| V9 controller only | v9 | original | 0.186 m |
| V9 model only | v8 | revised | 0.505 m |
| Full V9 fixed | v9 | revised | 0.772 m |
| Energy-aware V10 experiment | energy | revised | 0.499 m |

The ablation shows that the model-side stiffness and collision-geometry revisions are a major part of the improvement, while the controller changes add further performance. An energy-aware controller was tested as a research extension, but in the current tuning it is more conservative than Full V9.

## Files

- `k24041876.py` - main simulation and controller script
- `simulator_setup.py` - Drake plant and wall setup
- `plotting.py` - result plotting utilities
- `run_ablation.py` - automated ablation study runner
- `ablation_results.csv` - numerical comparison table
- `control_results_full_v9_fixed.png` - final V9 plot
- `K24041876_Revised_Submission.pdf` - revised report
- `k24041876.mp4` - simulation recording from the original coursework run

## Running

The project requires Drake / `pydrake`.

Run the final V9 simulation:

```bash
python k24041876.py
```

Run the ablation study:

```bash
python run_ablation.py
```

On the author's WSL environment, the working interpreter was:

```bash
/home/wty921/miniconda3/bin/python
```

## Research Relevance

This project is relevant to contact-rich robot control and surgical/medical robotics because it studies low-level safe interaction control under flexible-joint dynamics, saturation, and contact-induced instability.
