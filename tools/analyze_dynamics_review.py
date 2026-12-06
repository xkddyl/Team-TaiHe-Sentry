"""Independent analytic comparison of passive teaching experiments, SI units."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def analyze(directory):
    protocol = json.loads((directory / "protocol.json").read_text())
    raw = [json.loads(line) for line in (directory / "samples.jsonl").read_text().splitlines()]
    if not protocol["cases"] or not raw:
        raise ValueError("empty protocol or data")
    for case in protocol["cases"]:
        numeric = [case[k] for k in ("dt","repeat","mass","duration","side","force","torque","mu")]
        if not np.isfinite(numeric).all() or min(case["dt"],case["mass"],case["duration"],case["side"]) <= 0:
            raise ValueError("invalid case parameters")
        paired = [c["repeat"] for c in protocol["cases"] if all(c[k]==case[k] for k in ("kind","dt","mass"))]
        if sorted(paired) != [0,1]:
            raise ValueError("complete review requires two independent repetitions")
    for row in raw:
        if any(len(row[k]) != 3 for k in ("position","velocity","angular_rad_s")):
            raise ValueError("three-component state required")
        matches = [c for c in protocol["cases"] if all(row.get(k)==c[k] for k in ("kind","dt","repeat","mass"))]
        if len(matches)!=1 or any(row.get(k)!=value for k,value in matches[0].items()):
            raise ValueError("record parameters differ from protocol")
    gravity = float(protocol["gravity"])
    if not np.isfinite(gravity) or gravity < 0:
        raise ValueError("invalid gravity")
    limits = protocol["thresholds"]
    keys = ("kind", "dt", "repeat", "mass")
    identifiers = [tuple(c[k] for k in keys) for c in protocol["cases"]]
    if len(set(identifiers)) != len(identifiers):
        raise ValueError("duplicate protocol condition")
    if any(tuple(r[k] for k in keys) not in identifiers for r in raw):
        raise ValueError("unexpected condition in data")
    summary = []
    figure, axes = plt.subplots(3, 2, figsize=(12, 12), constrained_layout=True)
    kinds = list(dict.fromkeys(c["kind"] for c in protocol["cases"]))
    if len(kinds) > 6 or set(kinds) - {"fall","translation","rotation","friction_static","friction_dynamic","contact"}:
        raise ValueError("unsupported experiment kind")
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
            np.testing.assert_allclose(array[:, 0], np.arange(1, len(rows)+1)*case["dt"], atol=1e-12, rtol=0)
            t = array[:, 0]
            p, v, w = array[:, 1:4], array[:, 4:7], array[:, 7:10]
            result = {k: case[k] for k in ("kind", "dt", "repeat", "mass")}
            if kind == "fall":
                error = p[:, 2] - (2 - gravity*t*t/2)
                metric = np.max(abs(error))
                result.update(position_max_error_m=float(metric), worst_time_s=float(t[np.argmax(abs(error))]),
                              velocity_error_m_s=float(np.max(abs(v[:, 2]+gravity*t))))
                result["within_limits"] = metric <= limits["free_position_m"] and result["velocity_error_m_s"] <= limits["free_velocity_m_s"]
                y = error
                axis.set_ylabel("z error (m)")
            elif kind == "translation":
                error = v[:, 0] - (case["force"]/case["mass"])*t
                result.update(velocity_error_m_s=float(np.max(abs(error))), position_error_m=float(np.max(abs(p[:, 0]-(case["force"]/case["mass"])*t*t/2))))
                result["within_limits"] = result["velocity_error_m_s"] <= limits["free_velocity_m_s"] and result["position_error_m"] <= limits["free_position_m"]
                y = v[:, 0]
                axis.set_ylabel("vx (m/s)")
            elif kind == "rotation":
                error = w[:, 2] - case["torque"]/(case["mass"]*case["side"]**2/6)*t
                result["angular_velocity_error_rad_s"] = float(np.max(abs(error)))
                result["within_limits"] = result["angular_velocity_error_rad_s"] <= limits["rotation_rad_s"]
                y = w[:, 2]
                axis.set_ylabel("wz (rad/s)")
            elif kind.startswith("friction"):
                acceleration = float(np.polyfit(t[len(t)//4:], v[len(t)//4:, 0], 1)[0])
                reference = max(0, case["force"]/case["mass"]-case["mu"]*protocol["gravity"])
                result.update(acceleration_m_s2=acceleration, coulomb_reference_m_s2=reference,
                              displacement_m=float(p[-1, 0]), kinetic_energy_final_J=float(.5*case["mass"]*np.dot(v[-1], v[-1])))
                result["within_limits"] = (abs(p[-1, 0]) <= limits["static_travel_m"] if kind=="friction_static" else abs(acceleration-reference)<=limits["friction_accel_m_s2"])
                y = v[:, 0]
                axis.set_ylabel("vx (m/s)")
            else:
                result.update(final_height_m=float(p[-1, 2]), final_speed_m_s=float(np.linalg.norm(v[-1])),
                              minimum_height_m=float(p[:, 2].min()),
                              energy_initial_J=case["mass"]*gravity*.5,
                              energy_final_J=float(case["mass"]*(gravity*p[-1, 2]+.5*np.dot(v[-1],v[-1]))))
                result["within_limits"] = abs(p[-1,2]-case["side"]/2)<=limits["contact_final_height_error_m"] and result["final_speed_m_s"]<=limits["contact_final_speed_m_s"]
                y=p[:,2]
                axis.set_ylabel("z (m)")
            key=(case["dt"],case["mass"])
            if case["repeat"] == 0:
                repeats[key]=array
            else:
                if key not in repeats:
                    raise ValueError("repeat lacks baseline")
                result["repeat_max_absolute_state_difference"]=float(np.max(abs(array-repeats[key])))
                result["within_limits"] = result["within_limits"] and result["repeat_max_absolute_state_difference"] <= limits["repeat_max_difference"]
            axis.plot(t,y,label=f'{case["mass"]}kg {1/case["dt"]:.0f}Hz r{case["repeat"]}')
            result["within_limits"] = bool(result["within_limits"])
            summary.append(result)
        axis.set_title(kind)
        axis.set_xlabel("physics time (s)")
        axis.legend()
    figure.suptitle(f"PhysX passive dynamics | source: {directory.name}/samples.jsonl")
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
