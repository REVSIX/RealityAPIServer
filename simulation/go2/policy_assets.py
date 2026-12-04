"""Fetch and verify the checkpoints used by the optional simulated Go2 controller."""
import hashlib
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen


CACHE = Path(__file__).resolve().parents[2] / ".go2-policies"
RAW = "https://raw.githubusercontent.com/"
ASSETS = {
    "walking": (
        "FERBIN12/go2-quadruped-locomotion-mujoco/211d5bff1f5ca371b1876a30d2357873fce7a65b/policy/go2_policy.onnx",
        "7a9d4c7bdb2b0287bd0f66e4b79168bf56fa6bf5e8d6ebc26654f51c3142c0fa",
    ),
    "backflip": (
        "Robot-Nav/GO2_backflip/732ddac12eafc7191e66ca3364c5ace35a675349/model_6000_actor.onnx",
        "01ed2b209cea10ad002aed462407cf864602326d52811a3ddd82da784cca1f32",
    ),
    "handstand-actor": (
        "Sang-SC/go2_quad2hand/bd410e4d91d3fabc1bedf1348fabe64542446e96/go2_deploy/pre_train/go2_actor.onnx",
        "a517731107d65d34fbe73f5e72f5f4c9b8d9e6e3fb12b345e02a63d88973a6b3",
    ),
    "handstand-estimator": (
        "Sang-SC/go2_quad2hand/bd410e4d91d3fabc1bedf1348fabe64542446e96/go2_deploy/pre_train/go2_estimator.onnx",
        "05330692a0f4ddd324286ef02890b1a9d3ee583a25c02477ca00e201a89ef1db",
    ),
}


def checkpoint(name):
    path = CACHE / f"{name}.onnx"
    if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == ASSETS[name][1]:
        return path
    raise ValueError(f"Missing or invalid {name} weights. Run python -m simulation.go2.policy_assets.")


def fetch():
    CACHE.mkdir(exist_ok=True)
    for name, (source, digest) in ASSETS.items():
        try:
            checkpoint(name)
        except ValueError:
            with urlopen(RAW + source, timeout=30) as response:
                contents = response.read(5_000_001)
            if hashlib.sha256(contents).hexdigest() != digest:
                raise ValueError(f"Checksum mismatch for {name} weights.")
            with NamedTemporaryFile(dir=CACHE, delete=False) as staged:
                temp = Path(staged.name)
                staged.write(contents)
            try:
                temp.replace(CACHE / f"{name}.onnx")
            finally:
                temp.unlink(missing_ok=True)
        print(f"Verified {name}")


if __name__ == "__main__":
    fetch()
