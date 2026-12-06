"""Independent analytic comparison of passive teaching experiments, SI units."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def analyze(directory):
    protocol = json.loads((directory / "protocol.json").read_text())
    raw = [json.loads(line) for line in (directory / "samples.jsonl").read_text().splitlines()]
    summary = []
    figure, axes = plt.subplots(3, 2, figsize=(12, 12), constrained_layout=True)
    kinds = list(dict.fromkeys(c["kind"] for c in protocol["cases"]))
    for axis, kind in zip(axes.flat, kinds):
        repeats = {}
        for case in [c for c in protocol["cases"] if c["kind"] == kind]:
            rows = [r for r in raw if all(r[k] == case[k] for k in ("kind", "dt", "repeat", "mass"))]
            if len(rows) != round(case["duration"]/case["dt"]):
                raise ValueError("incomplete condition")
            array = np.array([[r["time"], *r["position"], *r["velocity"], *r["angular_rad_s"]] for r in rows])
            if not np.isfinite(array).all() or not np.all(np.diff(array[:, 0]) > 0):
                raise ValueError("invalid state or timestamp")
            np.testing.assert_allclose(np.diff(array[:, 0]), case["dt"], atol=1e-12, rtol=0)
            t = array[:, 0]
            p, v, w = array[:, 1:4], array[:, 4:7], array[:, 7:10]
            result = {k: case[k] for k in ("kind", "dt", "repeat", "mass")}
            if kind == "fall":
                error = p[:, 2] - (2 - 9.81*t*t/2)
                metric = np.max(abs(error))
                result.update(position_max_error_m=float(metric), worst_time_s=float(t[np.argmax(abs(error))]),
                              velocity_error_m_s=float(np.max(abs(v[:, 2]+9.81*t))))
                result["within_limits"] = metric <= .1 and result["velocity_error_m_s"] <= .02
                y = error
                axis.set_ylabel("z error (m)")
            elif kind == "translation":
                error = v[:, 0] - (case["force"]/case["mass"])*t
                result.update(velocity_error_m_s=float(np.max(abs(error))), position_error_m=float(np.max(abs(p[:, 0]-(case["force"]/case["mass"])*t*t/2))))
                result["within_limits"] = result["velocity_error_m_s"] <= .02 and result["position_error_m"] <= .1
                y = v[:, 0]
                axis.set_ylabel("vx (m/s)")
            elif kind == "rotation":
                error = w[:, 2] - .02/(.2**2/6)*t
                result["angular_velocity_error_rad_s"] = float(np.max(abs(error)))
                result["within_limits"] = result["angular_velocity_error_rad_s"] <= .03
                y = w[:, 2]
                axis.set_ylabel("wz (rad/s)")
            elif kind.startswith("friction"):
                acceleration = float(np.polyfit(t[len(t)//4:], v[len(t)//4:, 0], 1)[0])
                reference = max(0, case["force"]-.4*9.81)
                result.update(acceleration_m_s2=acceleration, coulomb_reference_m_s2=reference,
                              displacement_m=float(p[-1, 0]), kinetic_energy_final_J=float(.5*np.dot(v[-1], v[-1])))
                result["within_limits"] = (abs(p[-1, 0]) <= .02 if kind=="friction_static" else abs(acceleration-reference)<=1)
                y = v[:, 0]
                axis.set_ylabel("vx (m/s)")
            else:
                result.update(final_height_m=float(p[-1, 2]), final_speed_m_s=float(np.linalg.norm(v[-1])),
                              minimum_height_m=float(p[:, 2].min()),
                              energy_initial_J=9.81*.5,
                              energy_final_J=float(9.81*p[-1, 2]+.5*np.dot(v[-1],v[-1])))
                result["within_limits"] = abs(p[-1,2]-.1)<=.03 and result["final_speed_m_s"]<=.1
                y=p[:,2]
                axis.set_ylabel("z (m)")
            key=(case["dt"],case["mass"])
            if case["repeat"] == 0:
                repeats[key]=array
            else:
                result["repeat_max_absolute_state_difference"]=float(np.max(abs(array-repeats[key])))
            axis.plot(t,y,label=f'{case["mass"]}kg {1/case["dt"]:.0f}Hz r{case["repeat"]}')
            result["within_limits"] = bool(result["within_limits"])
            summary.append(result)
        axis.set_title(kind)
        axis.set_xlabel("physics time (s)")
        axis.legend()
    figure.suptitle("PhysX passive dynamics | source: dynamics_03/samples.jsonl")
    figure.savefig(directory/"comparison.png")
    (directory/"analysis.json").write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))
    return summary


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    results=analyze(parser.parse_args().directory)
    if not all(r["within_limits"] for r in results):
        raise SystemExit(1)
