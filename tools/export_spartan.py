"""Rebuild a Spartan policy from a checkpoint archive and compare backends on fixed input."""
import argparse
import json
import os
from pathlib import Path
import sys
import tarfile

_DEPTH_VALUE_M = 2.0


def _resolve_bundle(source: Path, bundle_name: str) -> Path:
    for candidate in (source / bundle_name, source / "checkpoints" / bundle_name):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        f"Missing checkpoint archive {bundle_name} in {source}. "
        "Place the three Spartan checkpoint *.tar.gz archives under runtime/spartan/checkpoints/."
    )


def _build_canonical_state(sizes: dict, np):
    if sizes.get("margin_conditioning"):
        raise ValueError("Expected non-margin-conditioned Spartan policy")
    raw = np.array([
        0.0, 0.0, -0.561,   # relative payload position [m]
        0.0, 0.0, 0.0,      # payload velocity [m/s]
        0.0, 0.0, 0.0,      # quadrotor velocity [m/s]
        5.0, 0.0, -0.561,   # relative goal [m]
        0.0, 0.0, 0.0, 1.0, # quadrotor quaternion xyzw
    ], dtype=np.float32)
    if raw.size != int(sizes["state_dim"]):
        raise ValueError(f"state has {raw.size} values, model expects {sizes['state_dim']}")
    return raw


def _run_trt_engine(engine_path: str, inputs: dict):
    import tensorrt as trt
    import torch
    import numpy as np

    logger = trt.Logger(trt.Logger.WARNING)
    with open(engine_path, "rb") as stream:
        engine = trt.Runtime(logger).deserialize_cuda_engine(stream.read())
    if engine is None:
        raise RuntimeError(f"TRT engine deserialization failed: {engine_path}")
    context = engine.create_execution_context()
    buffers = {}
    for index in range(engine.num_io_tensors):
        name = engine.get_tensor_name(index)
        shape = tuple(engine.get_tensor_shape(name))
        if engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
            arr = np.ascontiguousarray(inputs[name], dtype=np.float32)
            if arr.shape != shape:
                raise ValueError(f"input '{name}' has shape {arr.shape}, engine expects {shape}")
            buffers[name] = torch.from_numpy(arr).cuda()
        else:
            buffers[name] = torch.empty(shape, dtype=torch.float32, device="cuda")
        context.set_tensor_address(name, buffers[name].data_ptr())

    stream = torch.cuda.Stream()
    if not context.execute_async_v3(stream.cuda_stream):
        raise RuntimeError("TRT execute_async_v3 failed")
    stream.synchronize()
    return (buffers["predicted_traj"].cpu().numpy(), buffers["mode_probs"].cpu().numpy())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoints", type=Path, help="Directory containing the Spartan checkpoint *.tar.gz archives")
    parser.add_argument("output", type=Path, help="Output directory for policy.onnx and norm_stats.yaml")
    profiles = json.loads(Path(__file__).with_name("spartan_profiles.json").read_text(encoding="utf-8"))
    by_speed = {profile["speed"]: profile for profile in profiles}
    parser.add_argument("--speed", type=int, choices=by_speed, default=3)
    parser.add_argument("--tensorrt", action="store_true", help="Also build and verify a local engine")
    parser.add_argument("--verify-only", action="store_true", help="Test the existing export")
    parser.add_argument("--depth-m", type=float)
    parser.add_argument("--goal-x-m", type=float)
    parser.add_argument("--result-json", type=Path, help="Save the detailed model test result")
    args = parser.parse_args()
    if args.depth_m is not None and not 0.2 <= args.depth_m <= 6:
        parser.error("--depth-m must be between 0.2 and 6")
    if args.goal_x_m is not None and not 0.1 <= args.goal_x_m <= 8:
        parser.error("--goal-x-m must be between 0.1 and 8")
    profile = by_speed[args.speed]
    dataset = profile["dataset"]
    checkpoint = f'policy_ep{profile["epoch"]:04d}.pth'
    checkpoints_dir, output = args.checkpoints.resolve(), args.output.resolve()
    stage = output / "checkpoint"
    if args.verify_only:
        configurations = sorted(stage.glob(f"data/zarr/models/{dataset}/*/config.yaml"))
        if len(configurations) != 1:
            parser.error(f'Expected one staged configuration for {dataset} under {stage}')
        run = configurations[0].parent.relative_to(stage)
    else:
        bundle_path = _resolve_bundle(checkpoints_dir, profile["bundle"])
        output.mkdir(parents=True, exist_ok=True)
        stage.mkdir(exist_ok=True)
        with tarfile.open(bundle_path) as bundle:
            config_member, = [m for m in bundle.getmembers()
                              if m.name.endswith("/config.yaml") and dataset in Path(m.name).parts]
            run = Path(config_member.name).parent
            files = [m for m in bundle.getmembers() if m.isfile() and
                     (Path(m.name) in (run / "config.yaml", run / checkpoint)
                      or Path(m.name).parts[:2] == ("data", "normalization_stats"))]
            bundle.extractall(stage, members=files, filter="data")
    weights = run / checkpoint
    if not (stage / weights).is_file():
        parser.error(f"Missing staged checkpoint {stage / weights}")

    os.environ["POLYFLY_DIR"] = str(stage)
    os.environ.pop("NVIDIA_TF32_OVERRIDE", None)
    sys.path.insert(0, str(Path(__file__).with_name("spartan_policy")))
    import numpy as np
    import torch
    import yaml
    from poly_fly.deep_poly_fly import convert_to_tensorrt as converter
    from poly_fly.deep_poly_fly.model.policy import load_model_from_checkpoint
    from spartan_runtime import SpartanPolicy

    if not args.verify_only:
        if not args.tensorrt:
            # Write policy.onnx and norm_stats.yaml without building a TensorRT engine.
            converter.build_trt_engine = lambda *unused, **options: None

        sys.argv = [sys.argv[0], "--checkpoint", str(stage / weights),
                    "--config", str(stage / run / "config.yaml"), "--subdirectory", run.parent.name,
                    "--run-id", run.name, "--output-dir", str(output), "--deploy-dir", ""]
        converter.main()

    with (stage / run / "config.yaml").open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    model = load_model_from_checkpoint(str(stage / weights), config, torch.device("cpu"))
    wrapper = converter._PolicyExportWrapper(model).eval()
    runtime = SpartanPolicy(output)
    stats = runtime.sizes
    raw = _build_canonical_state(stats, np)
    if args.goal_x_m is not None:
        raw[9] = args.goal_x_m
    depth_m = _DEPTH_VALUE_M if args.depth_m is None else args.depth_m
    state = (raw - np.asarray(stats["state_mean"], np.float32)) / (
        np.asarray(stats["state_std"], np.float32) + np.float32(1e-6))
    depth = np.full((1, 1, 64, 64), (np.float32(depth_m) - runtime.mean) / runtime.scale,
                    dtype=np.float32)
    with torch.no_grad():
        reference = [v.numpy() for v in wrapper(torch.from_numpy(state[None]),
                                               torch.from_numpy(depth))]
    prediction = runtime.forward(state, depth)
    names = ("predicted_traj", "mode_probs")
    errors = {key: float(np.max(np.abs(a - b)))
              for key, a, b in zip(names, reference, prediction)}
    for offset, key, width in ((0, "fut_robot_pos", 3), (3, "fut_payload_pos", 3),
                               (6, "fut_quat", 4), (10, "fut_robot_vel", 3),
                               (13, "fut_payload_vel", 3)):
        section = (reference[0] - prediction[0])[..., offset:offset + width]
        scale = np.asarray(stats[key + "_std"], np.float32).reshape(10, width)
        errors[key] = float(np.max(np.abs(section * (scale + 1e-6))))

    if args.tensorrt:
        trt_prediction = _run_trt_engine(str(output / "policy.engine"),
                                         {"state": state[None], "depth": depth})
        for key, value, result in zip(names, reference, trt_prediction):
            errors["tensorrt_" + key] = float(np.max(np.abs(value - result)))

    tolerance = 1e-5
    passed = all(np.isfinite(error) and error <= tolerance for error in errors.values())
    if args.goal_x_m is None and args.depth_m is None:
        (output / "parity.json").write_text(json.dumps(errors, indent=2) + "\n", encoding="utf-8")
    if args.result_json is not None:
        positions = []
        for offset, key in ((0, "fut_robot_pos"), (3, "fut_payload_pos")):
            mean = np.asarray(stats[key + "_mean"], np.float32).reshape(10, 3)
            scale = np.asarray(stats[key + "_std"], np.float32).reshape(10, 3) + 1e-6
            positions.append(prediction[0][0, 0, :, offset:offset + 3] * scale + mean)
        detail = dict(model_speed_mps=args.speed, checkpoint=checkpoint,
                      depth_m=depth_m, goal_x_m=float(raw[9]), mode_probability=float(prediction[1][0, 0]),
                      normalized_state=state.tolist(), normalized_depth=float(depth[0, 0, 0, 0]),
                      steps=np.column_stack((np.arange(1, 11) / 10, *positions)).tolist(),
                      errors=errors, tolerance=tolerance, passed=passed)
        args.result_json.write_text(json.dumps(detail, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(errors, indent=2))
    if not passed and args.result_json is None:
        raise SystemExit("A backend exceeded the 1e-5 model test tolerance")


if __name__ == "__main__":
    main()
