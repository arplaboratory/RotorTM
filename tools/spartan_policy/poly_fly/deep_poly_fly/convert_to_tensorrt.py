"""
convert_to_tensorrt.py

Converts a poly_fly Policy checkpoint (.pth) to a TensorRT engine (.engine) for
deployment in the C++ il_nodelet.  Also exports the normalization statistics
required for pre/post-processing to norm_stats.yaml.

Usage:
    python convert_to_tensorrt.py \
        --checkpoint /path/to/policy.pth \
        --config     /path/to/config.yaml \
        --subdirectory forests \
        --run-id     config-forests-20250101-120000 \
        [--output-dir /path/to/output] \
        [--deploy-dir /path/to/std_trackers/tensor_rt/<subdir>/trt] \
        [--fp16]

Outputs (written to --output-dir, default '<checkpoint_dir>/trt'):
    policy.onnx        – intermediate ONNX graph
    policy.engine      – serialised TensorRT engine
    norm_stats.yaml    – normalization stats (state, depth, future components)

The same three files are also copied into the C++ deploy dir (--deploy-dir,
default '$COLCON_WS_DIR/src/arpl_quadrotor_control/trackers/std_trackers/
tensor_rt/<subdirectory>/trt') so the robot loads the freshly-built engine with
no manual move. Pass --deploy-dir '' to skip the copy.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np
import yaml
import torch
import torch.nn as nn


# ---------------------------------------------------------------------------
# Thin wrapper that exposes only the two outputs the C++ node needs
# ---------------------------------------------------------------------------

class _PolicyExportWrapper(nn.Module):
    """Wraps Policy.forward and returns only (predicted_traj, mode_probs)."""

    def __init__(self, policy: nn.Module):
        super().__init__()
        self.policy = policy

    def forward(self, states: torch.Tensor, depth_images: torch.Tensor):
        predicted_traj, mode_probs, *_ = self.policy(states, depth_images)
        return predicted_traj, mode_probs


# ---------------------------------------------------------------------------
# ONNX export
# ---------------------------------------------------------------------------

def export_onnx(wrapper: nn.Module, onnx_path: str, state_dim: int,
                img_h: int, img_w: int, device: torch.device) -> None:
    wrapper.eval()
    dummy_state = torch.zeros(1, state_dim, dtype=torch.float32, device=device)
    dummy_depth = torch.zeros(1, 1, img_h, img_w, dtype=torch.float32, device=device)

    torch.onnx.export(
        wrapper,
        (dummy_state, dummy_depth),
        onnx_path,
        export_params=True,
        opset_version=17,
        # do_constant_folding=True,
        input_names=["state", "depth"],
        output_names=["predicted_traj", "mode_probs"],
        dynamic_axes=None,  # fixed batch=1
        verbose=False,
    )
    print(f"[convert] ONNX exported → {onnx_path}")


# ---------------------------------------------------------------------------
# TensorRT engine build
# ---------------------------------------------------------------------------

def build_trt_engine(onnx_path: str, engine_path: str, fp16: bool) -> None:
    try:
        import tensorrt as trt
    except ImportError:
        print("[convert] ERROR: tensorrt Python package not found. Install it and re-run.")
        sys.exit(1)

    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network()
    parser = trt.OnnxParser(network, logger)

    with open(onnx_path, "rb") as f:
        if not parser.parse(f.read()):
            for i in range(parser.num_errors):
                print(f"[convert] ONNX parse error {i}: {parser.get_error(i)}")
            sys.exit(1)
    print(f"[convert] ONNX parsed successfully.")

    # ------------------------------------------------------------------
    # Work around a TensorRT 10.3 (JetPack) fusion bug.
    #
    # The 6-layer state-encoder MLP gets fused into a single kernel that is
    # mis-compiled and returns structurally wrong results — verified identical
    # error across FP16, FP32, TF32 on/off, every optimization level, all tactic
    # sources, and constant-folding on/off (so it is NOT a precision issue). The
    # only reliable fix is to break the fusion by marking each per-layer ReLU
    # activation output as a network output, which forces TRT to emit separate
    # per-layer kernels that compute correctly (validated 25/25 random inputs vs
    # onnxruntime, max|Δ| ~5e-3). The C++ inference nodes auto-bind scratch
    # buffers for these extra outputs.
    n_defuse = 0
    for i in range(network.num_layers):
        layer = network.get_layer(i)
        if layer.type == trt.LayerType.ACTIVATION and "state_encoder" in layer.name:
            out = layer.get_output(0)
            if out is not None and not out.is_network_output:
                network.mark_output(out)
                out.name = f"se_defuse_{n_defuse}"
                n_defuse += 1
    print(f"[convert] De-fusion workaround: marked {n_defuse} state-encoder "
          f"activation tensors as outputs (TRT 10.3 MLP-fusion bug).")
    if n_defuse == 0:
        print("[convert] WARNING: no state-encoder activations marked — the "
              "fusion-bug workaround did not apply; engine may be incorrect.")

    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)  # 1 GiB

    # Force true FP32 accumulation (disable TF32 on Ampere/Orin) for determinism.
    # NOTE: precision does not affect the fusion bug above, but full FP32 keeps the
    # engine bit-faithful to the PyTorch/ONNX reference. FP16 is intentionally not
    # enabled — this small policy net does not need it.
    if hasattr(trt.BuilderFlag, "TF32"):
        config.clear_flag(trt.BuilderFlag.TF32)
    if fp16:
        print("[convert] NOTE: --fp16 ignored; building full FP32 engine "
              "(correctness over speed for this policy net).")

    serialized_engine = builder.build_serialized_network(network, config)
    if serialized_engine is None:
        print("[convert] ERROR: TensorRT engine build failed.")
        sys.exit(1)

    with open(engine_path, "wb") as f:
        f.write(serialized_engine)
    print(f"[convert] TensorRT engine serialized → {engine_path}")


# ---------------------------------------------------------------------------
# Normalization stats export
# ---------------------------------------------------------------------------

def _to_flat_list(arr: np.ndarray) -> list:
    """Flatten a numpy array to a Python list of Python floats for YAML."""
    return arr.flatten().astype(float).tolist()


def save_norm_stats(norm: dict, yaml_path: str, horizon: int, *,
                    img_h: int, img_w: int, n_modes: int, action_dim: int,
                    physical_state_dim: int, margin_conditioning: bool,
                    src_h: int = None, src_w: int = None) -> None:
    """Serialize norm_stats dict to a YAML file readable by yaml-cpp."""
    src_h = int(src_h or img_h)
    src_w = int(src_w or img_w)

    def _arr(key):
        return np.asarray(norm[key], dtype=np.float32)

    out = {
        # ---- engine I/O sizes (read by the test scripts / C++ node) ----
        "img_height": int(img_h),
        "img_width":  int(img_w),
        # Depth preprocessing: resize the camera depth to the source size, clamp, then
        # average-pool down to img_height x img_width (dataloader.utils.downsample_depth).
        # "none" when the policy consumes the source size directly.
        "depth_source_height": src_h,
        "depth_source_width":  src_w,
        "depth_downsample": "avg_pool" if (src_h, src_w) != (int(img_h), int(img_w)) else "none",
        "n_prediction_modes": int(n_modes),
        "action_dim": int(action_dim),
        # physical_state_dim excludes the margin channel; state_dim includes it.
        "physical_state_dim": int(physical_state_dim),
        "margin_conditioning": bool(margin_conditioning),
        # Index of the raw margin (metres) in the state vector, -1 when off.
        "margin_index": int(physical_state_dim) if margin_conditioning else -1,

        # ---- state input normalization ----
        "state_dim": int(_arr("state_mean").size),
        "state_mean": _to_flat_list(_arr("state_mean")),
        "state_std":  _to_flat_list(_arr("state_std")),

        # ---- depth input normalization ----
        "depth_mean": float(norm["depth_mean"]),
        "depth_std":  float(norm["depth_std"]),

        # ---- future trajectory unnormalization ----
        # Each is stored as a flat list of length horizon * dims.
        # The C++ loader reads: value[h * dims + d]
        "horizon": horizon,

        "fut_robot_pos_dims":   3,
        "fut_robot_pos_mean":   _to_flat_list(_arr("fut_robot_pos_mean")),
        "fut_robot_pos_std":    _to_flat_list(_arr("fut_robot_pos_std")),

        "fut_payload_pos_dims": 3,
        "fut_payload_pos_mean": _to_flat_list(_arr("fut_payload_pos_mean")),
        "fut_payload_pos_std":  _to_flat_list(_arr("fut_payload_pos_std")),

        "fut_quat_dims":        4,
        "fut_quat_mean":        _to_flat_list(_arr("fut_quat_mean")),
        "fut_quat_std":         _to_flat_list(_arr("fut_quat_std")),

        "fut_robot_vel_dims":   3,
        "fut_robot_vel_mean":   _to_flat_list(_arr("fut_robot_vel_mean")),
        "fut_robot_vel_std":    _to_flat_list(_arr("fut_robot_vel_std")),

        "fut_payload_vel_dims": 3,
        "fut_payload_vel_mean": _to_flat_list(_arr("fut_payload_vel_mean")),
        "fut_payload_vel_std":  _to_flat_list(_arr("fut_payload_vel_std")),
    }

    with open(yaml_path, "w") as f:
        yaml.safe_dump(out, f, sort_keys=False, default_flow_style=False)

    print(f"[convert] norm_stats.yaml written → {yaml_path}")

    # Print a quick sanity check
    print("[convert] Normalization stats summary:")
    print(f"  img             : {out['img_height']}x{out['img_width']}")
    print(f"  modes/action_dim: {out['n_prediction_modes']}/{out['action_dim']}")
    print(f"  margin_index    : {out['margin_index']}")
    print(f"  state_dim       : {out['state_dim']}")
    print(f"  state_mean[:4]  : {out['state_mean'][:4]}")
    print(f"  depth_mean      : {out['depth_mean']:.4f}")
    print(f"  depth_std       : {out['depth_std']:.4f}")
    print(f"  horizon         : {out['horizon']}")
    print(f"  fut_robot_pos_mean (first step): {out['fut_robot_pos_mean'][:3]}")
    print(f"  fut_quat_mean (first step)     : {out['fut_quat_mean'][:4]}")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Convert poly_fly policy checkpoint to TensorRT engine.")
    ap.add_argument("--checkpoint",   required=True,  help="Path to policy .pth checkpoint")
    ap.add_argument("--config",       required=True,  help="Path to policy config.yaml")
    ap.add_argument("--subdirectory", required=True,  help="Zarr dataset subdirectory name (e.g. 'forests')")
    ap.add_argument("--run-id",       required=True,  dest="run_id",
                    help="Training run_id (directory name under models/<subdirectory>/)")
    ap.add_argument("--output-dir",   required=False, dest="output_dir", default=None,
                    help="Directory where policy.onnx, policy.engine, norm_stats.yaml are "
                         "written. Defaults to '<checkpoint_dir>/trt' so the artifacts land "
                         "exactly where the C++ node and test scripts read them — no manual move.")
    ap.add_argument("--deploy-dir",   required=False, dest="deploy_dir", default=None,
                    help="Directory the C++ std_trackers package reads the engine from "
                         "(the install tree symlinks into it). The final policy.onnx, "
                         "policy.engine and norm_stats.yaml are copied here so the robot "
                         "always loads the freshly-built engine. Defaults to "
                         "'$COLCON_WS_DIR/src/arpl_quadrotor_control/trackers/std_trackers/"
                         "tensor_rt/<subdirectory>/trt'. Pass '' to skip the copy.")
    ap.add_argument("--fp16",         action="store_true", help="(Ignored) kept for compatibility; "
                    "engine is always built full FP32.")
    args = ap.parse_args()

    # Default the output dir to the 'trt' folder next to the checkpoint, so the
    # engine/onnx/norm_stats are always written to the deployment location for
    # whatever checkpoint is passed (eliminates the manual file-move step).
    if args.output_dir:
        out_dir = Path(args.output_dir)
    else:
        out_dir = Path(args.checkpoint).resolve().parent / "trt"
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"[convert] Output directory: {out_dir}")

    # ---- Load config ----
    with open(args.config, "r") as f:
        cfg = yaml.safe_load(f) or {}

    pol_cfg = cfg["model"]["policy"]
    state_dim  = int(pol_cfg["state_encoder"]["state_dim"])
    img_h      = int(pol_cfg["image_vae"]["input_height"])
    img_w      = int(pol_cfg["image_vae"]["input_width"])
    # Source resolution the depth is clamped at before being average-pooled to img (64x64
    # policies trained from 128x128 renders); defaults to img when the config has none.
    src_h      = int(pol_cfg["image_vae"].get("source_height", img_h))
    src_w      = int(pol_cfg["image_vae"].get("source_width", img_w))
    if src_h % img_h or src_w % img_w:
        raise ValueError(f"source depth {src_h}x{src_w} is not an integer multiple of {img_h}x{img_w}")
    horizon    = int(pol_cfg["horizon"])
    n_modes    = int(pol_cfg["n_prediction_modes"])
    action_dim = int(pol_cfg["action_dim"])
    use_relative_robot_states = bool(pol_cfg.get("use_relative_robot_states", True))
    use_pretrained_depth_ae   = bool(pol_cfg.get("use_pretrained_depth_ae", False))

    margin_conditioning = bool((pol_cfg.get("margin_conditioning", {}) or {}).get("enabled", False))
    # The ONNX dummy input must be the width the MODEL takes, not the physical state_dim:
    # with margin conditioning the policy takes one extra raw-margin channel that the
    # config's state_encoder.state_dim (the physical width) does not include.
    state_input_dim = state_dim + (1 if margin_conditioning else 0)
    print(f"[convert] state_dim={state_dim}, img=({img_h},{img_w}), depth source=({src_h},{src_w}), horizon={horizon}")
    print(f"[convert] margin_conditioning={margin_conditioning}, state_input_dim={state_input_dim}")
    if margin_conditioning:
        # DEPLOYMENT GAP: the engine and norm_stats.yaml agree on 17 inputs, but nothing
        # here tells the C++ inference node WHAT to put in the trailing channel. It must
        # write the planner margin in metres (raw, un-normalized -- the node applies
        # state_mean/state_std itself). If it leaves a zero there, the policy silently
        # receives a margin of 0 m, which normalizes far outside the trained range.
        print(
            "[convert] WARNING: margin_conditioning is ON. The C++ inference node MUST "
            "fill state channel "
            f"{state_input_dim - 1} with the planner margin in metres (raw, un-normalized) "
            "before invoking the engine. A zero there is NOT a safe default.",
            flush=True,
        )
    print(f"[convert] use_relative_robot_states={use_relative_robot_states}")
    print(f"[convert] use_pretrained_depth_ae={use_pretrained_depth_ae}")

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[convert] Using device: {device}")

    # ---- Load model ----
    from poly_fly.deep_poly_fly.model.policy import load_model_from_checkpoint
    model = load_model_from_checkpoint(args.checkpoint, cfg, device)
    model.eval()
    print(f"[convert] Checkpoint loaded: {args.checkpoint}")

    wrapper = _PolicyExportWrapper(model).to(device)
    wrapper.eval()

    # ---- Export ONNX ----
    onnx_path = str(out_dir / "policy.onnx")
    # Export from CPU: the ONNX graph is device-independent, and torch's constant-folding
    # pass mixes cuda/cpu tensors on the cascade's index assignments
    # (traj[:, :, idx] = ...) when the model sits on CUDA.
    export_device = torch.device("cpu")
    wrapper = wrapper.to(export_device)
    export_onnx(wrapper, onnx_path, state_input_dim, img_h, img_w, export_device)

    # ---- Build TensorRT engine ----
    engine_path = str(out_dir / "policy.engine")
    build_trt_engine(onnx_path, engine_path, fp16=args.fp16)

    # ---- Save normalization stats ----
    from poly_fly.data_io.utils import load_all_normalization_stats
    print(f"[convert] Loading normalization stats: subdirectory={args.subdirectory}, run_id={args.run_id}")
    norm = load_all_normalization_stats(
        subdirectory=args.subdirectory,
        run_id=args.run_id,
        pretrain_ae=use_pretrained_depth_ae,
        use_relative_robot_states=use_relative_robot_states,
        include_margin=margin_conditioning,
    )

    # save_norm_stats writes state_dim as state_mean.size; that MUST equal the width the
    # exported engine takes, or the C++ node would normalize a different number of
    # channels than the engine consumes. Fail here rather than at deploy time.
    _stats_dim = int(np.asarray(norm["state_mean"], dtype=np.float32).size)
    if _stats_dim != state_input_dim:
        raise RuntimeError(
            f"state_dim disagreement: the exported engine takes {state_input_dim} state "
            f"inputs but the normalization stats carry {_stats_dim} "
            f"(margin_conditioning={margin_conditioning}). These must match."
        )

    yaml_path = str(out_dir / "norm_stats.yaml")
    save_norm_stats(norm, yaml_path, horizon, img_h=img_h, img_w=img_w,
                    n_modes=n_modes, action_dim=action_dim,
                    physical_state_dim=state_dim,
                    margin_conditioning=margin_conditioning,
                    src_h=src_h, src_w=src_w)

    # ---- Copy artifacts into the C++ deploy dir (so the robot loads this engine) ----
    _deploy_artifacts(out_dir, args.deploy_dir, args.subdirectory)

    print("[convert] Done.")


def _resolve_deploy_dir(deploy_dir_arg, subdirectory: str):
    """Return the deploy dir Path, or None if copying should be skipped."""
    if deploy_dir_arg is not None:
        # Explicit flag. Empty string => deliberately skip the copy.
        if deploy_dir_arg == "":
            print("[convert] --deploy-dir '' given; skipping copy to deploy dir.")
            return None
        return Path(deploy_dir_arg)

    ws = os.environ.get("COLCON_WS_DIR", "")
    if not ws:
        print("[convert] WARNING: $COLCON_WS_DIR unset and no --deploy-dir given; "
              "skipping copy to deploy dir. The robot will keep using its current "
              "engine until you copy the files manually.")
        return None
    return (Path(ws) / "src/arpl_quadrotor_control/trackers/std_trackers"
            / "tensor_rt" / subdirectory / "trt")


def _deploy_artifacts(out_dir: Path, deploy_dir_arg, subdirectory: str) -> None:
    import shutil

    deploy_dir = _resolve_deploy_dir(deploy_dir_arg, subdirectory)
    if deploy_dir is None:
        return

    # Avoid copying onto ourselves when out_dir already is the deploy dir.
    if deploy_dir.resolve() == out_dir.resolve():
        print(f"[convert] Deploy dir == output dir ({deploy_dir}); nothing to copy.")
        return

    if (deploy_dir / "policy.engine").exists():
        print(f"[convert] WARNING: {deploy_dir} already holds a policy.engine; it is being "
              f"overwritten. Pass --deploy-dir to deploy a second policy alongside it.")
    deploy_dir.mkdir(parents=True, exist_ok=True)
    print(f"[convert] Copying artifacts to deploy dir: {deploy_dir}")
    for fname in ("policy.onnx", "policy.engine", "norm_stats.yaml"):
        src = out_dir / fname
        dst = deploy_dir / fname
        shutil.copyfile(src, dst)
        print(f"[convert]   {src} -> {dst}")


if __name__ == "__main__":
    main()
    # Best-epoch (ep30) margin-conditioned cascade policy; output lands in <run>/trt:
    # RUN=data/zarr/models/forests_long_vhs/config_512_6m_cascade_poly_v2_forests_long_bs33bs34bs56_margin_vhs-forests_long_vhs-divA-d0.7-w0.25-sharedhead-cascade-20261007-190054
    # python src/poly_fly/deep_poly_fly/convert_to_tensorrt.py \
    # --checkpoint $RUN/policy_ep0030.pth \
    # --config     $RUN/config.yaml \
    # --subdirectory forests_long_vhs \
    # --run-id     $(basename $RUN)
