import csv
import math
import os
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT
OUTPUT_DIR = WORKSPACE / "outputs" / "contact_reliability"
FIGURE_DIR = OUTPUT_DIR / "figures"
REPORT_DIR = WORKSPACE / "reports"
REPORT_PATH = REPORT_DIR / "contact_execution_reliability_report.md"


RUN_LABELS = ["baseline_v9", "risk_aware_damping", "policy_conditioned"]
RUN_NAMES = {
    "baseline_v9": "Baseline V9",
    "risk_aware_damping": "Risk-aware damping",
    "policy_conditioned": "Policy-conditioned",
}
RUN_COLORS = {
    "baseline_v9": "#1f77b4",
    "risk_aware_damping": "#d62728",
    "policy_conditioned": "#2ca02c",
}


def read_rows(path):
    with open(path, "r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def as_float(row, key, default=0.0):
    value = row.get(key)
    if value in (None, ""):
        return default
    try:
        return float(value)
    except ValueError:
        return default


def as_int(row, key, default=0):
    value = row.get(key)
    if value in (None, ""):
        return default
    try:
        return int(float(value))
    except ValueError:
        return default


def rows_by_run(rows):
    grouped = {label: [] for label in RUN_LABELS}
    for row in rows:
        label = row.get("run_label")
        if label in grouped:
            grouped[label].append(row)
    return grouped


def downsample(values, max_points=4000):
    arr = np.asarray(values)
    if len(arr) <= max_points:
        return arr
    idx = np.linspace(0, len(arr) - 1, max_points).astype(int)
    return arr[idx]


def metric_row_map():
    rows = read_rows(OUTPUT_DIR / "contact_metrics.csv")
    return {row["run_label"]: row for row in rows}


def summary_rows():
    return read_rows(OUTPUT_DIR / "risk_aware_damping_summary.csv")


def plot_metric_summary(metrics):
    FIGURE_DIR.mkdir(parents=True, exist_ok=True)
    figure_path = FIGURE_DIR / "01_metric_summary.png"
    metric_specs = [
        ("Trace length", "trace_length_m", "m", 1.0, "higher"),
        ("Mean tracking error", "tracking_error_mean", "m", 1.0, "lower"),
        ("Final error", "final_error_m", "m", 1.0, "lower"),
        ("Contact losses", "contact_loss_count", "events", 1.0, "lower"),
        ("Max penetration", "wall_penetration_max", "mm", 1000.0, "lower"),
        ("Torque saturation", "torque_saturation_rate", "%", 100.0, "lower"),
        ("Energy risk", "energy_risk", "risk", 1.0, "lower"),
        ("Contact oscillation", "contact_oscillation_index", "m/s", 1.0, "lower"),
    ]

    fig, axes = plt.subplots(2, 4, figsize=(15, 7.4))
    fig.suptitle("Contact Reliability Metrics Across Controllers", fontsize=15, fontweight="bold")
    for ax, (title, key, unit, scale, direction) in zip(axes.ravel(), metric_specs):
        vals = [as_float(metrics[label], key) * scale for label in RUN_LABELS]
        colors = [RUN_COLORS[label] for label in RUN_LABELS]
        bars = ax.bar([RUN_NAMES[label] for label in RUN_LABELS], vals, color=colors, alpha=0.88)
        ax.set_title(f"{title}\n({unit}, {direction} is better)", fontsize=10)
        ax.grid(axis="y", alpha=0.25)
        ax.tick_params(axis="x", labelrotation=18)
        ymax = max(vals) if vals else 1.0
        if ymax <= 0:
            ymax = 1.0
        ax.set_ylim(0, ymax * 1.22)
        for bar, value in zip(bars, vals):
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bar.get_height() + ymax * 0.035,
                f"{value:.3g}",
                ha="center",
                va="bottom",
                fontsize=9,
            )
    fig.tight_layout(rect=[0, 0.02, 1, 0.94])
    fig.savefig(figure_path, dpi=180)
    plt.close(fig)
    return figure_path


def plot_trajectory_overlay(residuals, diagnostics):
    figure_path = FIGURE_DIR / "02_trajectory_overlay.png"
    residual_by_run = rows_by_run(residuals)
    diagnostics_by_run = rows_by_run(diagnostics)

    fig, ax = plt.subplots(figsize=(9.5, 7.5))
    fig.suptitle("Planned vs Actual Tip Trajectory", fontsize=15, fontweight="bold")

    planned_rows = residual_by_run["baseline_v9"]
    planned_x = downsample([as_float(row, "planned_tip_x_m") for row in planned_rows])
    planned_z = downsample([as_float(row, "planned_tip_z_m") for row in planned_rows])
    ax.plot(planned_x, planned_z, "k--", linewidth=2.0, label="Planned tip path")

    all_wall_values = []
    contact_wall_values = []
    for rows in diagnostics_by_run.values():
        all_wall_values.extend([as_float(row, "wall_surface_x_m") for row in rows[:100]])
        contact_wall_values.extend([as_float(row, "wall_surface_x_m") for row in rows if as_float(row, "time_s") >= 4.0])
    if all_wall_values:
        nominal_wall_x = float(np.mean(all_wall_values))
        ax.axvline(
            nominal_wall_x,
            color="#555555",
            linestyle=":",
            linewidth=2.0,
            label=f"Nominal wall x={nominal_wall_x:.3f} m",
        )
    if contact_wall_values:
        displaced_wall_x = float(np.mean(contact_wall_values))
        ax.axvline(
            displaced_wall_x,
            color="#999999",
            linestyle="-.",
            linewidth=1.6,
            label=f"Mean displaced wall x={displaced_wall_x:.3f} m",
        )

    for label in RUN_LABELS:
        rows = residual_by_run[label]
        actual_x = downsample([as_float(row, "actual_tip_x_m") for row in rows])
        actual_z = downsample([as_float(row, "actual_tip_z_m") for row in rows])
        ax.plot(actual_x, actual_z, color=RUN_COLORS[label], linewidth=2.2, label=f"{RUN_NAMES[label]} actual")
        ax.scatter(actual_x[0], actual_z[0], s=52, color=RUN_COLORS[label], marker="o")
        ax.scatter(actual_x[-1], actual_z[-1], s=70, color=RUN_COLORS[label], marker="s")

    ax.set_xlabel("Tip x position (m)")
    ax.set_ylabel("Tip z position (m)")
    ax.grid(alpha=0.28)
    ax.axis("equal")
    ax.legend(loc="best")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(figure_path, dpi=180)
    plt.close(fig)
    return figure_path


def plot_residual_timeline(residuals):
    figure_path = FIGURE_DIR / "03_residual_timeline.png"
    residual_by_run = rows_by_run(residuals)

    fig, ax = plt.subplots(figsize=(12, 5.8))
    fig.suptitle("Action-Outcome Residual Over Time", fontsize=15, fontweight="bold")
    for label in RUN_LABELS:
        rows = residual_by_run[label]
        t = downsample([as_float(row, "time_s") for row in rows])
        residual_norm = downsample([as_float(row, "residual_norm_m") for row in rows])
        warning_rows = [row for row in rows if as_int(row, "residual_warning") == 1]
        warning_t = downsample([as_float(row, "time_s") for row in warning_rows], max_points=900)
        warning_residual = downsample([as_float(row, "residual_norm_m") for row in warning_rows], max_points=900)
        ax.plot(t, residual_norm, color=RUN_COLORS[label], linewidth=1.8, label=RUN_NAMES[label])
        if len(warning_t):
            ax.scatter(warning_t, warning_residual, s=5, color=RUN_COLORS[label], alpha=0.2)
    ax.axvline(4.0, color="#444444", linestyle="--", linewidth=1.5, label="contact phase starts")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Residual norm (m)")
    ax.grid(alpha=0.28)
    ax.legend(loc="best")
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(figure_path, dpi=180)
    plt.close(fig)
    return figure_path


def plot_contact_risk_timeline(diagnostics):
    figure_path = FIGURE_DIR / "04_contact_risk_timeline.png"
    diagnostics_by_run = rows_by_run(diagnostics)

    fig, axes = plt.subplots(4, 1, figsize=(13, 10.5), sharex=True)
    fig.suptitle("Contact and Risk Diagnostics Timeline", fontsize=15, fontweight="bold")

    for label in RUN_LABELS:
        rows = diagnostics_by_run[label]
        t = downsample([as_float(row, "time_s") for row in rows])
        contact = downsample([as_int(row, "contact") for row in rows])
        gap_mm = downsample([as_float(row, "dist_to_wall_m") * 1000.0 for row in rows])
        penetration_mm = downsample([as_float(row, "wall_penetration_m") * 1000.0 for row in rows])
        saturation = downsample([min(as_float(row, "saturation_level"), 2.5) for row in rows])
        energy_risk = downsample([as_float(row, "energy_risk") for row in rows])
        damping_risk = downsample([as_float(row, "damping_risk") for row in rows])
        contact_osc_risk = downsample([as_float(row, "contact_oscillation_risk") for row in rows])
        speed_scale = downsample([as_float(row, "speed_scale") for row in rows])

        color = RUN_COLORS[label]
        axes[0].plot(t, contact, color=color, linewidth=1.5, label=RUN_NAMES[label])
        axes[1].plot(t, gap_mm, color=color, linewidth=1.5, label=f"{RUN_NAMES[label]} gap")
        axes[1].plot(t, penetration_mm, color=color, linewidth=1.1, linestyle="--", alpha=0.75, label=f"{RUN_NAMES[label]} penetration")
        axes[2].plot(t, saturation, color=color, linewidth=1.5, label=f"{RUN_NAMES[label]} saturation")
        axes[2].plot(t, speed_scale, color=color, linewidth=1.2, linestyle="--", alpha=0.8, label=f"{RUN_NAMES[label]} speed scale")
        axes[3].plot(t, energy_risk, color=color, linewidth=1.5, label=f"{RUN_NAMES[label]} energy risk")
        axes[3].plot(t, damping_risk, color=color, linewidth=1.2, linestyle="--", label=f"{RUN_NAMES[label]} damping risk")
        axes[3].plot(t, contact_osc_risk, color=color, linewidth=1.0, linestyle=":", label=f"{RUN_NAMES[label]} oscillation risk")

    axes[0].set_ylabel("Contact")
    axes[0].set_ylim(-0.08, 1.08)
    axes[1].set_ylabel("Wall gap / penetration (mm)")
    axes[2].set_ylabel("Saturation / speed")
    axes[2].axhline(1.0, color="#555555", linestyle=":", linewidth=1.0)
    axes[3].set_ylabel("Risk")
    axes[3].set_xlabel("Time (s)")
    axes[3].set_ylim(-0.05, 1.05)
    for ax in axes:
        ax.axvline(4.0, color="#444444", linestyle="--", linewidth=1.0)
        ax.grid(alpha=0.25)
        ax.legend(loc="upper right", ncol=2, fontsize=8)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(figure_path, dpi=180)
    plt.close(fig)
    return figure_path


def plot_reliability_pipeline():
    figure_path = FIGURE_DIR / "05_reliability_pipeline.png"
    fig, ax = plt.subplots(figsize=(12, 4.8))
    fig.suptitle("Execution Reliability Evaluation Pipeline", fontsize=15, fontweight="bold")
    ax.set_axis_off()

    boxes = [
        (0.04, 0.58, "Planned motion\nminimum-jerk wall trace"),
        (0.27, 0.58, "Controller\nbaseline or risk-aware damping"),
        (0.50, 0.58, "Contact dynamics\nwall gap, spring energy,\ntorque saturation"),
        (0.73, 0.58, "Execution evidence\nactual tip path + residual"),
        (0.27, 0.16, "Risk triggers\nenergy, saturation,\ncontact oscillation"),
        (0.50, 0.16, "Reliability metrics\nloss count, penetration,\ntracking error"),
    ]

    for x, y, text in boxes:
        rect = plt.Rectangle((x, y), 0.19, 0.24, facecolor="#eef3f7", edgecolor="#3b4a5a", linewidth=1.3)
        ax.add_patch(rect)
        ax.text(x + 0.095, y + 0.12, text, ha="center", va="center", fontsize=10)

    def arrow(start, end):
        ax.annotate(
            "",
            xy=end,
            xytext=start,
            arrowprops=dict(arrowstyle="->", linewidth=1.6, color="#3b4a5a"),
        )

    arrow((0.23, 0.70), (0.27, 0.70))
    arrow((0.46, 0.70), (0.50, 0.70))
    arrow((0.69, 0.70), (0.73, 0.70))
    arrow((0.595, 0.58), (0.365, 0.40))
    arrow((0.365, 0.40), (0.365, 0.58))
    arrow((0.595, 0.58), (0.595, 0.40))

    ax.text(
        0.04,
        0.05,
        "Interpretation: residual growth means the robot outcome is drifting away from the planned action; "
        "contact losses, penetration, saturation, and elastic energy expose low-level execution bottlenecks.",
        fontsize=10,
        color="#333333",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.92])
    fig.savefig(figure_path, dpi=180)
    plt.close(fig)
    return figure_path


def generate_figures():
    FIGURE_DIR.mkdir(parents=True, exist_ok=True)
    metrics = metric_row_map()
    residuals = read_rows(OUTPUT_DIR / "trajectory_residual.csv")
    diagnostics = read_rows(OUTPUT_DIR / "contact_diagnostics.csv")
    figures = [
        plot_reliability_pipeline(),
        plot_metric_summary(metrics),
        plot_trajectory_overlay(residuals, diagnostics),
        plot_residual_timeline(residuals),
        plot_contact_risk_timeline(diagnostics),
    ]
    return figures


def fmt(value):
    if value in (None, ""):
        return "NA"
    try:
        number = float(value)
    except (TypeError, ValueError):
        return str(value)
    if math.isclose(number, 0.0, abs_tol=1e-12):
        return "0"
    return f"{number:.6g}"


def rel(path):
    return Path(os.path.relpath(path, REPORT_DIR)).as_posix()


def write_report():
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    metrics = metric_row_map()
    summary = summary_rows()
    baseline = metrics["baseline_v9"]
    risk = metrics["risk_aware_damping"]
    policy = metrics.get("policy_conditioned", {})

    image_paths = {
        "pipeline": FIGURE_DIR / "05_reliability_pipeline.png",
        "metrics": FIGURE_DIR / "01_metric_summary.png",
        "trajectory": FIGURE_DIR / "02_trajectory_overlay.png",
        "residual": FIGURE_DIR / "03_residual_timeline.png",
        "timeline": FIGURE_DIR / "04_contact_risk_timeline.png",
        "baseline_plot": OUTPUT_DIR / "baseline_v9_plot.png",
        "risk_plot": OUTPUT_DIR / "risk_aware_damping_plot.png",
        "policy_plot": OUTPUT_DIR / "policy_conditioned_plot.png",
    }

    key_metrics = [
        ("contact_established_time", "s"),
        ("contact_loss_count", "events"),
        ("wall_penetration_mean", "m"),
        ("wall_penetration_max", "m"),
        ("torque_saturation_rate", "ratio"),
        ("tracking_error_mean", "m"),
        ("energy_risk", "risk"),
        ("contact_oscillation_index", "m/s"),
        ("trace_length_m", "m"),
        ("final_error_m", "m"),
    ]

    summary_map = {row["metric"]: row for row in summary}
    lines = [
        "# Execution Reliability in Contact-Rich Robot Control",
        "",
        "中文题目：接触丰富机器人控制中的策略条件执行可靠性",
        "",
        "## Takeaway",
        "",
        (
            "This upgrade turns the RDC wall-contact simulation into an execution-reliability study. "
            "It adds contact metrics, risk-aware damping, policy-conditioned execution routing, "
            "action-outcome residuals, per-step diagnostics, and visual evidence. The result is deliberately "
            "evidence-first: the comparison asks which execution risks improve, which remain unresolved, "
            "and whether a high-level policy route can be audited at the low-level control layer."
        ),
        "",
        "## Today's Upgrade",
        "",
        "- Added contact reliability metrics: contact establishment time, contact losses, penetration, saturation, tracking error, and energy risk.",
        "- Added a risk-aware damping controller that changes damping and wall-tracing speed using energy, saturation, and contact-oscillation risk.",
        "- Added a policy-conditioned supervisor that maps high-level routes into speed, damping, contact, and review behavior.",
        "- Kept the implementation in one low-level control head inside `k24041876.py`; the policy layer schedules the existing controller rather than replacing it.",
        "- Added action-outcome residual logging: planned tip position, actual tip position, residual, and residual growth warnings.",
        "- Added per-step contact diagnostics and visualization figures so the controller behavior can be inspected directly.",
        "",
        "## Visual Evidence",
        "",
        "### 1. Reliability Pipeline",
        "",
        f"![Reliability pipeline]({rel(image_paths['pipeline'])})",
        "",
        "### 2. Original Drake Simulation Summary Plots",
        "",
        "| Baseline V9 | Risk-aware damping | Policy-conditioned |",
        "|---|---|---|",
        f"| ![Baseline simulation summary]({rel(image_paths['baseline_plot'])}) | ![Risk-aware simulation summary]({rel(image_paths['risk_plot'])}) | ![Policy-conditioned simulation summary]({rel(image_paths['policy_plot'])}) |",
        "",
        "### 3. Metric Comparison",
        "",
        f"![Metric comparison]({rel(image_paths['metrics'])})",
        "",
        "### 4. Planned vs Actual Tip Trajectory",
        "",
        f"![Trajectory overlay]({rel(image_paths['trajectory'])})",
        "",
        "### 5. Action-Outcome Residual Timeline",
        "",
        f"![Residual timeline]({rel(image_paths['residual'])})",
        "",
        "### 6. Contact and Risk Timeline",
        "",
        f"![Contact risk timeline]({rel(image_paths['timeline'])})",
        "",
        "## Key Numbers",
        "",
        "| metric | unit | baseline controller | risk-aware damping | policy-conditioned | risk result | policy vs risk |",
        "|---|---:|---:|---:|---:|---|---|",
    ]

    for metric, unit in key_metrics:
        row = summary_map.get(metric, {})
        result = row.get("result", "")
        policy_result = row.get("policy_vs_risk_aware_result", "")
        lines.append(
            f"| {metric} | {unit} | {fmt(baseline.get(metric))} | {fmt(risk.get(metric))} | "
            f"{fmt(policy.get(metric))} | {result} | {policy_result} |"
        )

    lines.extend(
        [
            "",
            "## Interpretation",
            "",
            (
                "Confirmed facts from this rollout are reported controller by controller rather than as a blanket "
                "success claim. Risk-aware damping increases trace length from "
                f"{fmt(baseline.get('trace_length_m'))} m to {fmt(risk.get('trace_length_m'))} m, "
                "reduces mean tracking error from "
                f"{fmt(baseline.get('tracking_error_mean'))} m to {fmt(risk.get('tracking_error_mean'))} m, "
                "and reduces final error from "
                f"{fmt(baseline.get('final_error_m'))} m to {fmt(risk.get('final_error_m'))} m. "
                "The policy-conditioned run adds an explicit policy-to-control audit trail through route counts, "
                "policy risk, speed scaling, and residual risk."
            ),
            "",
            (
                "The honest conclusion is not that any single controller is universally better. The important upgrade "
                "is that residual growth, contact losses, saturation, energy risk, and route interventions make "
                "low-level reliability failures visible, measurable, and connectable to a high-level execution policy."
            ),
            "",
            "## Action-Outcome Residual",
            "",
            (
                "The residual table records the planned tip position, actual tip position, and residual at every 1 ms step. "
                "A sustained increase in residual norm is marked as a warning. This mirrors the surgical-robotics idea of "
                "policy-planned motion versus robot-executed motion: if the residual keeps growing, execution is becoming unreliable."
            ),
            "",
            "## Limitations",
            "",
            "- Only one deterministic rollout per controller is reported; this is preliminary evidence, not a statistical claim.",
            "- Contact is inferred from wall-gap geometry in simulation, not a real force/torque sensor.",
            "- The risk-aware controller is intentionally simple and still suffers from severe torque saturation.",
            "",
            "## Recommended Next Experiment",
            "",
            (
                "Run a sweep over wall friction, wall damping, torque limits, and trajectory speed. "
                "Report mean and worst-case contact loss, penetration, residual growth, saturation rate, and trace length. "
                "This would turn the current single-rollout prototype into a stronger reliability evaluation."
            ),
            "",
            "## Outputs",
            "",
            f"- `{OUTPUT_DIR / 'contact_metrics.csv'}`",
            f"- `{OUTPUT_DIR / 'trajectory_residual.csv'}`",
            f"- `{OUTPUT_DIR / 'contact_diagnostics.csv'}`",
            f"- `{OUTPUT_DIR / 'risk_aware_damping_summary.csv'}`",
            f"- `{FIGURE_DIR}`",
            "",
            "## Email Contribution Sentence",
            "",
            (
                "我的 RDC 项目把高层策略意图连接到低层接触控制，"
                "用轨迹残差、接触丢失、力矩饱和和弹性能量风险评估机器人执行是否可靠。"
            ),
            "",
        ]
    )

    REPORT_PATH.write_text("\n".join(lines), encoding="utf-8")
    return REPORT_PATH


def main():
    figures = generate_figures()
    report_path = write_report()
    print("Contact reliability figures:")
    for figure in figures:
        print(f"- {figure}")
    print(f"Report updated: {report_path}")


if __name__ == "__main__":
    main()
