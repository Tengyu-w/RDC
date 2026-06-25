import csv
import json
import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent

SETTINGS = [
    {
        "setting": "V8 original plant",
        "controller": "v8",
        "plant": "original",
        "description": "Original controller with original stiffness and collision geometry.",
    },
    {
        "setting": "V9 controller only",
        "controller": "v9",
        "plant": "original",
        "description": "Revised fixed-saturation controller on the original plant.",
    },
    {
        "setting": "V9 model only",
        "controller": "v8",
        "plant": "revised",
        "description": "Original controller on the revised stiffness and pen-tip collision model.",
    },
    {
        "setting": "Full V9 fixed",
        "controller": "v9",
        "plant": "revised",
        "description": "Revised fixed-saturation controller and revised plant.",
    },
    {
        "setting": "Energy-aware V10",
        "controller": "energy",
        "plant": "revised",
        "description": "Full revised plant with elastic-energy-aware contact scheduling.",
    },
]


def run_setting(setting):
    label = (
        setting["setting"]
        .lower()
        .replace(" ", "_")
        .replace("-", "_")
    )
    metrics_file = ROOT / f"metrics_{label}.json"
    plot_file = ROOT / f"control_results_{label}.png"

    env = os.environ.copy()
    env.update(
        {
            "RDC_CONTROLLER_VARIANT": setting["controller"],
            "RDC_PLANT_VARIANT": setting["plant"],
            "RDC_RUN_LABEL": label,
            "RDC_METRICS_FILE": str(metrics_file),
            "RDC_PLOT_FILE": str(plot_file),
            "RDC_BATCH": "1",
            "RDC_ENABLE_MESHCAT": "0",
            "MPLBACKEND": "Agg",
        }
    )

    print("=" * 72)
    print(f"Running {setting['setting']} ({setting['controller']} / {setting['plant']})")
    print("=" * 72)
    subprocess.run([sys.executable, str(ROOT / "k24041876.py")], cwd=ROOT, env=env, check=True)

    with open(metrics_file, "r", encoding="utf-8") as f:
        metrics = json.load(f)
    metrics["setting"] = setting["setting"]
    metrics["description"] = setting["description"]
    metrics["plot_file"] = str(plot_file)
    metrics["metrics_file"] = str(metrics_file)
    return metrics


def main():
    results = [run_setting(setting) for setting in SETTINGS]

    csv_path = ROOT / "ablation_results.csv"
    columns = [
        "setting",
        "controller_variant",
        "plant_variant",
        "k1",
        "k2",
        "link2_collision_radius",
        "trace_length_m",
        "min_contact_z_m",
        "max_elastic_energy_j",
        "peak_abs_delta2_rad",
        "motor_saturation_ratio",
        "max_penetration_m",
        "torque_chatter_index_nm_per_s",
        "description",
        "plot_file",
        "metrics_file",
    ]

    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        for row in results:
            writer.writerow({key: row.get(key) for key in columns})

    print("=" * 72)
    print(f"Ablation table saved to {csv_path}")
    print("=" * 72)
    print("Setting, Controller, Plant, Trace length")
    for row in results:
        print(
            "{}, {}, {}, {:.3f} m".format(
                row["setting"],
                row["controller_variant"],
                row["plant_variant"],
                row["trace_length_m"],
            )
        )


if __name__ == "__main__":
    main()
