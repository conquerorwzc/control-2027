"""Import the 1127 P1 ONNX without regenerating the CubeMX board project."""
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import onnx

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "UserApp/components/chassis/chassis_wheel_legged_rl/generated/p1_flat_1127"
NAME = "shu_p1_1127"
FILES = [NAME + suffix for suffix in (
    ".c", ".h", "_config.h", "_data.c", "_data.h", "_data_params.c", "_data_params.h",
)]


def policy_interface(path):
    model = onnx.load(path)
    onnx.checker.check_model(model, full_check=True)
    ports = []
    for value in (*model.graph.input, *model.graph.output):
        tensor = value.type.tensor_type
        shape = tuple(d.dim_value if d.HasField("dim_value") else d.dim_param for d in tensor.shape.dim)
        ports.append((value.name, tensor.elem_type, shape))
    version = {p.key: p.value for p in model.metadata_props}.get("observation_version")
    return len(model.graph.input), ports, version


def check_interface(previous, candidate):
    old = policy_interface(previous)
    new = policy_interface(candidate)
    expected = (2, [("obs", onnx.TensorProto.FLOAT, (1, 27)),
                    ("obs_history", onnx.TensorProto.FLOAT, (1, 130)),
                    ("actions", onnx.TensorProto.FLOAT, (1, 6))], "4")
    if new != old or new != expected:
        raise ValueError(f"Incompatible P1 interface. Installed: {old}; candidate: {new}; required: {expected}")
    print("P1 interface matches: obs[1,27], obs_history[1,130] -> actions[1,6], float32, obs v4")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("onnx", type=Path)
    parser.add_argument("--check-only", action="store_true", help="Compare the ONNX interface without replacing files")
    parser.add_argument("--tool", type=Path, default=Path.home() /
                        "STM32Cube/Repository/Packs/STMicroelectronics/X-CUBE-AI/10.2.1/Utilities/windows/stedgeai.exe")
    args = parser.parse_args()
    model = args.onnx.resolve(strict=True)
    check_interface(DEST / "p1_flat_chassis.onnx", model)
    if args.check_only:
        return
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / "output"
        subprocess.run([str(args.tool.resolve(strict=True)), "generate", "--target", "stm32h7", "--name", NAME,
                        "-m", str(model), "--compression", "none", "-O", "time",
                        "--workspace", str(Path(tmp) / "workspace"), "--output", str(output)], cwd=tmp, check=True)
        report = (output / (NAME + "_generate_report.txt")).read_text(encoding="utf-8")
        for port, shape in (("input 1/2", "'obs', f32(1x27)"), ("input 2/2", "'obs_history', f32(1x130)"),
                            ("output 1/1", "'actions', f32(1x6)")):
            if not re.search(r"^" + port + r"\s*:\s*" + re.escape(shape), report, re.MULTILINE):
                raise ValueError(f"Incompatible policy interface: expected {port} {shape}")
        for name in FILES:
            if not (output / name).is_file():
                raise FileNotFoundError(output / name)
        # Stage on the destination volume so each directory rename is atomic.
        DEST.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=DEST.parent) as staging:
            new = Path(staging) / "new"
            old = Path(staging) / "previous"
            cubeai = new / "cubeai"
            shutil.copytree(DEST, new)
            for name in FILES:
                shutil.copyfile(output / name, cubeai / name)
            shutil.copyfile(DEST / "cubeai/LICENSE.txt", cubeai / "LICENSE.txt")
            graph = new / "p1_flat_chassis.onnx"
            shutil.copyfile(model, graph)
            digest = hashlib.sha256(graph.read_bytes()).hexdigest()
            manifest = json.loads((DEST / "manifest.json").read_text(encoding="utf-8-sig"))
            if manifest.get("onnx_sha256") != digest:
                manifest = {}
            metadata = model.with_name("export_info.json")
            if metadata.is_file():
                info = json.loads(metadata.read_text(encoding="utf-8-sig"))
                if info.get("onnx_sha256") == digest:
                    manifest = {key: info[key] for key in (
                        "run", "checkpoint", "checkpoint_step", "checkpoint_sha256", "task",
                        "training_git_commit", "observation_version", "inputs", "outputs", "dtype",
                        "opset", "inference_validator", "comparison_cases", "inference_max_abs_error",
                        "deployment") if key in info}
            manifest.update(graph=graph.name, onnx_sha256=digest)
            (new / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
            if DEST.exists():
                DEST.rename(old)
            try:
                new.rename(DEST)
            except OSError:
                if old.exists():
                    old.rename(DEST)
                raise
    print(f"Imported {model.name} into {DEST}")


if __name__ == "__main__":
    main()

