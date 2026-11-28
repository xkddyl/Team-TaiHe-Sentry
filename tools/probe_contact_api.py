"""Inspect the Isaac Sim 6 contact-sensor runtime API."""

import inspect

import isaacsim.sensors.experimental.physics as physics_sensors
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager


print("MODULE", physics_sensors.__file__)
for name in ("Contact", "ContactSensor"):
    value = getattr(physics_sensors, name)
    print(name, inspect.signature(value))
    print(inspect.getdoc(value))

print("APP_UTILS")
for name in (
    "play",
    "pause",
    "stop",
    "update_app_async",
    "step_async",
    "step",
):
    if hasattr(app_utils, name):
        print(name, inspect.signature(getattr(app_utils, name)))

print("SIM_MANAGER")
for name in dir(SimulationManager):
    if "step" in name.lower() or "simulation" in name.lower():
        try:
            print(name, inspect.signature(getattr(SimulationManager, name)))
        except (TypeError, ValueError):
            print(name)
