"""Spartan ONNX inference with the handoff's OpenCV depth preprocessing."""
from array import array
from pathlib import Path
import struct
import sys

import cv2
import numpy as np
import onnxruntime as ort
import yaml


class SpartanPolicy:
    def __init__(self, model_dir):
        path = Path(model_dir)
        with (path / "norm_stats.yaml").open(encoding="utf-8") as stream:
            stats = yaml.safe_load(stream)
        dimensions = ("state_dim", "img_height", "img_width", "horizon",
                      "action_dim", "n_prediction_modes")
        if tuple(stats[key] for key in dimensions) != (16, 64, 64, 10, 16, 1):
            raise ValueError("Expected the 16-state, 64-pixel, single-mode Spartan policy")

        self.mean = np.float32(stats["depth_mean"])
        self.scale = np.float32(stats["depth_std"]) + np.float32(1e-6)
        self.sizes = stats
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        # Keep verification and flight on the same FP32 kernels. The CPU layout
        # rewrites at ENABLE_ALL amplify roundoff in the 4 m/s checkpoint.
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
        self.session = ort.InferenceSession(
            str(path / "policy.onnx"), sess_options=options,
            providers=["CPUExecutionProvider"],
        )

    def normalization(self):
        groups = ("state", "fut_robot_pos", "fut_payload_pos", "fut_quat",
                  "fut_robot_vel", "fut_payload_vel")
        entries = (value for group in groups for kind in ("mean", "std")
                   for value in self.sizes[f"{group}_{kind}"])
        return array("f", entries)

    def normalized_depth(self, pixels, height, width):
        depth = np.asarray(pixels, dtype=np.float32).reshape(int(height), int(width))
        if np.isnan(depth).any():
            raise ValueError("NaN in rendered depth image")
        # Preserve the renderer's far/near sentinels across OpenCV interpolation.
        # Mixing Inf with a finite value during resampling otherwise yields NaN.
        depth = np.nan_to_num(depth, posinf=6.0, neginf=0.0)
        low = cv2.resize(depth, (64, 64), interpolation=cv2.INTER_AREA)
        high = cv2.resize(low, (128, 128), interpolation=cv2.INTER_LINEAR)
        clipped = np.clip(high, 0.2, 6.0)
        pooled = clipped.reshape(64, 2, 64, 2).mean(axis=(1, 3))
        return (pooled - self.mean) / self.scale

    def forward(self, state, depth):
        inputs = {"state": np.asarray(state, dtype=np.float32).reshape(1, 16),
                  "depth": np.asarray(depth, dtype=np.float32).reshape(1, 1, 64, 64)}
        return self.session.run(["predicted_traj", "mode_probs"], inputs)

    def infer(self, state, pixels, height, width):
        depth = self.normalized_depth(pixels, height, width)
        trajectory, probabilities = self.forward(state, depth)
        return array("f", np.concatenate((depth.ravel(), trajectory.ravel(),
                                           probabilities.ravel())))

def serve(model_dir):
    """Keep the model loaded while MATLAB sends complete frames over stdin."""
    policy = SpartanPolicy(model_dir)
    source, target = sys.stdin.buffer, sys.stdout.buffer
    target.write(policy.normalization().tobytes())
    target.flush()
    while header := source.read(8):
        height, width = struct.unpack("<II", header)
        state = np.frombuffer(source.read(16 * 4), dtype="<f4")
        depth = np.frombuffer(source.read(height * width * 4), dtype="<f4")
        target.write(policy.infer(state, depth, height, width).tobytes())
        target.flush()


if __name__ == "__main__":
    serve(sys.argv[1])
