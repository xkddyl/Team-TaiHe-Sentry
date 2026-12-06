"""Compare recorded SI free fall with the analytic gravity solution."""
import argparse
import json
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np


def analyze(directory):
    rows = json.loads((directory / "physical.json").read_text())
    protocol = json.loads((directory / "protocol.json").read_text())
    figure, axes = plt.subplots(2, 1, figsize=(8, 7), constrained_layout=True)
    results = []
    for mass in protocol["mass_kg"]:
        for step in protocol["dt_s"]:
            group = [r for r in rows if r["mass"] == mass and r["dt"] == step]
            values = np.array([[r["time"], r["z"], r["vz"]] for r in group])
            if not len(values) or not np.isfinite(values).all():
                raise ValueError("missing or invalid physics observations")
            time, height, speed = values.T
            reference = 2 - .5 * 9.81 * time**2
            position_error = float(np.max(abs(height-reference)))
            velocity_error = float(np.max(abs(speed+9.81*time)))
            results.append(dict(mass=mass, step=step, position_error_m=position_error,
                                velocity_error_m_s=velocity_error,
                                passed=position_error <= protocol["acceptance_position_error_m"]
                                and velocity_error <= protocol["acceptance_velocity_error_m_s"]))
            label = f"{mass} kg, {1/step:.0f} Hz"
            axes[0].plot(time, height, label=label)
            axes[1].plot(time, height-reference, label=label)
    axes[0].plot(time, reference, "--", label="analytic")
    axes[0].set(ylabel="height (m)")
    axes[1].set(ylabel="height error (m)", xlabel="physics time (s)")
    for axis in axes:
        axis.legend()
    figure.savefig(directory / "physics_comparison.png")
    (directory / "evaluation.json").write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))
    if not all(result["passed"] for result in results):
        raise RuntimeError("Physics experiment failed its frozen acceptance limits")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    analyze(parser.parse_args().directory)
