"""Differentiate a translating point observed in a rotating planar frame (SI)."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def derivatives(samples, step):
    samples = np.asarray(samples, dtype=float)
    if samples.ndim not in (1, 2) or samples.shape[0] < 3 or samples.size == 0:
        raise ValueError("three or more scalar/vector samples required")
    if not np.isfinite(samples).all():
        raise ValueError("samples must be finite")
    interval = np.asarray(step, dtype=float)
    if interval.ndim != 0 or not np.isfinite(interval) or interval <= 0:
        raise ValueError("step must be a positive finite scalar")
    step = float(interval)
    try:
        with np.errstate(over="raise", divide="raise", invalid="raise", under="raise"):
            velocity = (samples[2:] - samples[:-2]) / (2 * step)
            acceleration = (samples[2:] - 2 * samples[1:-1] + samples[:-2]) / np.square(interval)
    except FloatingPointError as error:
        raise ValueError("sample scale cannot produce reliable finite derivatives") from error
    if not np.isfinite(velocity).all() or not np.isfinite(acceleration).all():
        raise ValueError("non-finite derivatives")
    return velocity, acceleration


def experiment(output):
    output.mkdir(exist_ok=False, parents=True)
    fig, axes = plt.subplots(4, 1, figsize=(8, 10), constrained_layout=True)
    errors = []
    with (output / "samples.csv").open("x") as stream:
        writer = csv.writer(stream)
        writer.writerow(["step_s", "time_s", "x_m", "vx_m_s", "ax_m_s2", "vx_numeric_m_s", "ax_numeric_m_s2", "y_m", "vy_m_s", "ay_m_s2", "vy_numeric_m_s", "ay_numeric_m_s2"])
        for hz in (10, 20, 40, 80):
            dt = 1 / hz
            t = np.arange(2 * hz + 1) * dt
            # Laboratory coordinates of a point moving radially at 1 m/s
            # in a frame rotating at 1 rad/s.
            basis = np.column_stack((np.cos(t), np.sin(t)))
            normal = np.column_stack((-np.sin(t), np.cos(t)))
            position = t[:, None] * basis
            velocity = basis + t[:, None] * normal
            acceleration = 2 * normal - position
            v, a = derivatives(position, dt)
            interior = slice(1, -1)
            errors.append(np.max(np.linalg.norm(a - acceleration[interior], axis=1)))
            for row in zip(t[interior], position[interior, 0], velocity[interior, 0], acceleration[interior, 0], v[:, 0], a[:, 0], position[interior, 1], velocity[interior, 1], acceleration[interior, 1], v[:, 1], a[:, 1]):
                writer.writerow((dt, *row))
            if hz == 10:
                for axis, values, label in zip(axes, [position, velocity, acceleration], ["x (m)", "vx (m/s)", "ax (m/s²)"]):
                    axis.plot(t, values[:, 0], label="analytic")
                    axis.set(xlabel="time (s)", ylabel=label)
                for axis, values in zip(axes[1:3], [v, a]):
                    axis.plot(t[interior], values[:, 0], ".", label="central difference")
                    axis.legend()
    axes[3].loglog([.1, .05, .025, .0125], errors, "o-")
    axes[3].set(xlabel="sample interval (s)", ylabel="max acceleration error (m/s²)")
    fig.savefig(output / "sampling.png")
    print(errors)
    assert np.all(np.diff(errors) < 0)
    for x in [np.ones(5), np.arange(5.)**2]:
        _, second = derivatives(x, 1)
        np.testing.assert_allclose(second, 0 if np.all(x == 1) else 2)
    try:
        derivatives([0, np.nan, 2], 1)
    except ValueError:
        return
    raise AssertionError("missing measurement accepted")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    experiment(parser.parse_args().output)
