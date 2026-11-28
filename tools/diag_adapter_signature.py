import importlib.util
import inspect
import sys
from importlib.machinery import SourceFileLoader
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for name in ("v014_swerve_adapter", "v014_swerve_adapter_runtime", "swerve_kinematics"):
    sys.modules.pop(name, None)


def load(name, path):
    spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, str(path)))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


kin = load("swerve_kinematics", ROOT / "tools/swerve_kinematics.py")
adapter = load("v014_swerve_adapter_runtime", ROOT / "tools/v014_swerve_adapter.py")
print("ADAPTER_FILE", adapter.__file__)
print("SIGNATURE", inspect.signature(adapter.V014SwerveAdapter.command))
print("INVERSE_SIGNATURE", inspect.signature(kin.SwerveKinematics.inverse))
