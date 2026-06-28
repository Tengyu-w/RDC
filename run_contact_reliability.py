import csv
import json
import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT
OUTPUT_DIR = WORKSPACE / "outputs" / "contact_reliability"
REPORT_DIR = WORKSPACE / "reports"


SETTINGS = [
    {
        "experiment": "baseline controller",
        "run_label": "baseline_v9",
        "controller": "v9",
        "plant": "revised",
        "description": "Revised fixed-saturation controller on the revised flexible-joint plant.",
    },
    {
        "experiment": "risk-aware damping controller",
        "run_label": "risk_aware_damping",
        "controller": "risk_aware_damping",
        "plant": "revised",
        "description": "Risk-aware damping and trajectory-speed scheduling under elastic, saturation, and contact-oscillation risk.",
    },
    {
        "experiment": "policy-conditioned execution supervisor",
        "run_label": "policy_conditioned",
        "controller": "policy_conditioned",
        "plant": "revised",
        "description": "High-level policy route decisions mapped to low-level velocity, damping, contact, and review behavior.",
    },
]


CONTACT_COLUMNS = [
    "experiment",
    "run_label",
    "controller_variant",
    "plant_variant",
    "contact_established_time",
    "contact_established_step",
    "contact_loss_count",
    "contact_loss_count_raw",
    "wall_penetration_mean",
    "wall_penetration_max",
    "torque_saturation_rate",
    "tracking_error_mean",
    "energy_risk",
    "contact_oscillation_index",
    "residual_growth_event_count",
    "mean_damping_risk",
    "mean_policy_risk",
    "max_policy_risk",
    "mean_residual_risk",
    "policy_intervention_ratio",
    "policy_route_counts",
    "mean_speed_scale",
    "trace_length_m",
    "final_error_m",
    "description",
    "metrics_file",
    "residual_file",
    "diagnostics_file",
    "plot_file",
]


SUMMARY_METRICS = [
    ("contact_loss_count", "lower", "Contact should stay established once the tool reaches the wall."),
    ("wall_penetration_mean", "lower", "Lower penetration means less wall intrusion during contact."),
    ("wall_penetration_max", "lower", "Lower peak penetration reduces hard-contact risk."),
    ("torque_saturation_rate", "lower", "Lower saturation leaves more actuator authority."),
    ("tracking_error_mean", "lower", "Lower residual means better action-outcome agreement."),
    ("contact_oscillation_index", "lower", "Lower gap-rate oscillation indicates steadier contact."),
    ("residual_growth_event_count", "lower", "Fewer increasing residual runs indicate more reliable execution."),
    ("trace_length_m", "higher", "Longer wall trace means more of the contact task was completed."),
    ("final_error_m", "lower", "Lower final error means the endpoint is closer to plan."),
    ("energy_risk", "lower", "Lower elastic-energy risk leaves less stored spring energy."),
]


def run_setting(setting):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    metrics_file = OUTPUT_DIR / f"{setting['run_label']}_metrics.json"
    residual_file = OUTPUT_DIR / f"{setting['run_label']}_trajectory_residual.csv"
    diagnostics_file = OUTPUT_DIR / f"{setting['run_label']}_contact_diagnostics.csv"
    plot_file = OUTPUT_DIR / f"{setting['run_label']}_plot.png"

    env = os.environ.copy()
    env.update(
        {
            "RDC_CONTROLLER_VARIANT": setting["controller"],
            "RDC_PLANT_VARIANT": setting["plant"],
            "RDC_RUN_LABEL": setting["run_label"],
            "RDC_METRICS_FILE": str(metrics_file),
            "RDC_RESIDUAL_FILE": str(residual_file),
            "RDC_DIAGNOSTICS_FILE": str(diagnostics_file),
            "RDC_PLOT_FILE": str(plot_file),
            "RDC_BATCH": "1",
            "RDC_ENABLE_MESHCAT": "0",
            "MPLBACKEND": "Agg",
            "PYTHONIOENCODING": "utf-8",
        }
    )

    print("=" * 72)
    print(f"Running {setting['experiment']} ({setting['controller']} / {setting['plant']})")
    print("=" * 72)
    subprocess.run([sys.executable, str(ROOT / "k24041876.py")], cwd=ROOT, env=env, check=True)

    with open(metrics_file, "r", encoding="utf-8") as f:
        metrics = json.load(f)

    metrics["experiment"] = setting["experiment"]
    metrics["description"] = setting["description"]
    metrics["metrics_file"] = str(metrics_file)
    metrics["residual_file"] = str(residual_file)
    metrics["diagnostics_file"] = str(diagnostics_file)
    metrics["plot_file"] = str(plot_file)
    return metrics


def value_for_contact_csv(row, key):
    if row is None:
        return None
    aliases = {
        "wall_penetration_mean": "wall_penetration_mean_m",
        "wall_penetration_max": "wall_penetration_max_m",
        "tracking_error_mean": "tracking_error_mean_m",
    }
    return row.get(key, row.get(aliases.get(key, key)))


def write_contact_metrics(results):
    csv_path = OUTPUT_DIR / "contact_metrics.csv"
    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CONTACT_COLUMNS)
        writer.writeheader()
        for row in results:
            writer.writerow({key: value_for_contact_csv(row, key) for key in CONTACT_COLUMNS})
    return csv_path


def write_combined_residuals(results):
    csv_path = OUTPUT_DIR / "trajectory_residual.csv"
    fieldnames = None
    with open(csv_path, "w", encoding="utf-8", newline="") as out_f:
        writer = None
        for row in results:
            residual_file = Path(row["residual_file"])
            with open(residual_file, "r", encoding="utf-8", newline="") as in_f:
                reader = csv.DictReader(in_f)
                if fieldnames is None:
                    fieldnames = reader.fieldnames
                    writer = csv.DictWriter(out_f, fieldnames=fieldnames)
                    writer.writeheader()
                for residual_row in reader:
                    writer.writerow(residual_row)
    return csv_path


def write_combined_diagnostics(results):
    csv_path = OUTPUT_DIR / "contact_diagnostics.csv"
    fieldnames = None
    with open(csv_path, "w", encoding="utf-8", newline="") as out_f:
        writer = None
        for row in results:
            diagnostics_file = Path(row["diagnostics_file"])
            with open(diagnostics_file, "r", encoding="utf-8", newline="") as in_f:
                reader = csv.DictReader(in_f)
                if fieldnames is None:
                    fieldnames = reader.fieldnames
                    writer = csv.DictWriter(out_f, fieldnames=fieldnames)
                    writer.writeheader()
                for diagnostics_row in reader:
                    writer.writerow(diagnostics_row)
    return csv_path


def classify_change(baseline_value, risk_value, direction):
    if baseline_value is None or risk_value is None:
        return "not_available"
    if abs(risk_value - baseline_value) <= 1e-12:
        return "unchanged"
    improved = risk_value < baseline_value if direction == "lower" else risk_value > baseline_value
    return "improved" if improved else "worse"


def write_summary(results):
    baseline = next(row for row in results if row["run_label"] == "baseline_v9")
    risk = next(row for row in results if row["run_label"] == "risk_aware_damping")
    policy = next((row for row in results if row["run_label"] == "policy_conditioned"), None)

    csv_path = OUTPUT_DIR / "risk_aware_damping_summary.csv"
    columns = [
        "metric",
        "preferred_direction",
        "baseline_value",
        "risk_aware_value",
        "policy_conditioned_value",
        "absolute_change",
        "relative_change",
        "result",
        "policy_vs_baseline_result",
        "policy_vs_risk_aware_result",
        "interpretation",
    ]

    rows = []
    for metric, direction, interpretation in SUMMARY_METRICS:
        baseline_value = value_for_contact_csv(baseline, metric)
        risk_value = value_for_contact_csv(risk, metric)
        if baseline_value is None or risk_value is None:
            absolute_change = None
            relative_change = None
        else:
            absolute_change = risk_value - baseline_value
            relative_change = None if abs(baseline_value) < 1e-12 else absolute_change / abs(baseline_value)
        policy_value = value_for_contact_csv(policy, metric) if policy is not None else None
        rows.append(
            {
                "metric": metric,
                "preferred_direction": direction,
                "baseline_value": baseline_value,
                "risk_aware_value": risk_value,
                "policy_conditioned_value": policy_value,
                "absolute_change": absolute_change,
                "relative_change": relative_change,
                "result": classify_change(baseline_value, risk_value, direction),
                "policy_vs_baseline_result": classify_change(baseline_value, policy_value, direction),
                "policy_vs_risk_aware_result": classify_change(risk_value, policy_value, direction),
                "interpretation": interpretation,
            }
        )

    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    return csv_path, rows


def fmt(value):
    if value is None:
        return "NA"
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value)


def write_report(results, summary_rows, contact_csv, residual_csv, diagnostics_csv, summary_csv):
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    report_path = REPORT_DIR / "contact_execution_reliability_report.md"
    baseline = next(row for row in results if row["run_label"] == "baseline_v9")
    risk = next(row for row in results if row["run_label"] == "risk_aware_damping")

    key_metrics = [
        "contact_established_time",
        "contact_loss_count",
        "wall_penetration_mean",
        "wall_penetration_max",
        "torque_saturation_rate",
        "tracking_error_mean",
        "energy_risk",
        "contact_oscillation_index",
        "trace_length_m",
        "final_error_m",
    ]

    lines = [
        "# Execution Reliability in Contact-Rich Robot Control",
        "",
        "中文题目：接触丰富机器人控制中的策略条件执行可靠性",
        "",
        "## Takeaway",
        "",
        (
            "This upgrade reframes the RDC wall-contact task as an execution-reliability study. "
            "The evidence connects low-level reliability to contact establishment/loss, wall penetration, "
            "actuator saturation, elastic-energy risk, trajectory residuals, and damping/velocity scheduling. "
            "All conclusions here come from one deterministic Drake rollout per controller, so they should be "
            "treated as preliminary rather than statistically validated."
        ),
        "",
        "## Metric Table",
        "",
        "| metric | baseline controller | risk-aware damping | direction |",
        "|---|---:|---:|---|",
    ]
    for metric in key_metrics:
        summary = next((row for row in summary_rows if row["metric"] == metric), None)
        direction = summary["result"] if summary else ""
        lines.append(
            f"| {metric} | {fmt(value_for_contact_csv(baseline, metric))} | "
            f"{fmt(value_for_contact_csv(risk, metric))} | {direction} |"
        )

    lines.extend(
        [
            "",
            "## Comparison Summary",
            "",
            (
                f"The baseline controller is `{baseline['controller_variant']}` and the risk-aware controller is "
                f"`{risk['controller_variant']}`. The risk-aware controller raises motor damping and reduces "
                "wall-tracing speed when elastic energy, torque saturation history, or contact-gap oscillation "
                "indicate elevated execution risk."
            ),
            "",
            "Main observed effects:",
        ]
    )
    for row in summary_rows:
        if row["metric"] in {
            "contact_loss_count",
            "torque_saturation_rate",
            "tracking_error_mean",
            "contact_oscillation_index",
            "trace_length_m",
            "final_error_m",
        }:
            lines.append(
                f"- {row['metric']}: {row['result']} "
                f"({fmt(row['baseline_value'])} -> {fmt(row['risk_aware_value'])})."
            )

    lines.extend(
        [
            "",
            "## Action-Outcome Residual",
            "",
            (
                "The residual file records `planned_tip_position - actual_tip_position` for every simulation step. "
                "A sustained increase in `residual_norm_m` is flagged by `residual_warning`, representing an "
                "action-outcome mismatch analogous to a policy-planned motion diverging from robot execution."
            ),
            "",
            "## Limitations",
            "",
            "- Only one rollout per controller was run; there are no random seeds or robustness sweeps.",
            "- Contact is inferred from the wall gap threshold used in the coursework simulation, not from a force sensor.",
            "- The controller is a simulation prototype and is not validated for hardware deployment.",
            "",
            "## Recommended Next Experiment",
            "",
            (
                "Run a small sweep over wall friction, wall damping, motor torque limit, and trajectory speed. "
                "Report mean and worst-case contact loss, penetration, residual growth, and saturation rate across "
                "the sweep before making stronger reliability claims."
            ),
            "",
            "## Outputs",
            "",
            f"- `{contact_csv}`",
            f"- `{residual_csv}`",
            f"- `{diagnostics_csv}`",
            f"- `{summary_csv}`",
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

    report_path.write_text("\n".join(lines), encoding="utf-8")
    return report_path


def main():
    results = [run_setting(setting) for setting in SETTINGS]
    contact_csv = write_contact_metrics(results)
    residual_csv = write_combined_residuals(results)
    diagnostics_csv = write_combined_diagnostics(results)
    summary_csv, summary_rows = write_summary(results)
    report_path = write_report(results, summary_rows, contact_csv, residual_csv, diagnostics_csv, summary_csv)
    visual_script = ROOT / "build_contact_reliability_visuals.py"
    if visual_script.exists():
        subprocess.run([sys.executable, str(visual_script)], cwd=WORKSPACE, check=True)

    print("=" * 72)
    print("Contact reliability outputs written:")
    print(f"- {contact_csv}")
    print(f"- {residual_csv}")
    print(f"- {diagnostics_csv}")
    print(f"- {summary_csv}")
    print(f"- {report_path}")


if __name__ == "__main__":
    main()
