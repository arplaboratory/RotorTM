from __future__ import annotations
import argparse
import os
import re
import sys
import csv
import warnings
import numpy as np
import pandas as pd
import yaml
from scipy.spatial.transform import Rotation as R

from pathlib import Path
from dataclasses import asdict, is_dataclass

from poly_fly.utils.utils import (
    MPC,
    dictToClass,
    vec2asym,
    yamlToDict)

import random

from poly_fly.data_io.enums import DatasetKeys as DK, AttrKeys

try:
    BASE_DIR = os.environ['POLYFLY_DIR']
except KeyError:
    raise EnvironmentError("Required environment variable 'POLYFLY_DIR' is not set.")

PARAMS_DIR = os.path.join(BASE_DIR, "data", "params")
GIFS_DIR = os.path.join(BASE_DIR, "data", "gifs")
CSV_DIR = os.path.join(BASE_DIR, "data", "csvs")
IMG_DIR = os.path.join(BASE_DIR, "data", "imgs")
DEPTH_DIR = os.path.join(BASE_DIR, "data", "depth")
ZARR_DIR = os.path.join(BASE_DIR, "data", "zarr")
DEPTH_SCALE_FACTOR = 10.0  # scale depth images by this factor to get meters

NORMALIZATION_STATS_DIR = os.path.join(BASE_DIR, "data", "normalization_stats")
DEFAULT_NORMALIZATION_STATE_KEYS_BODY = [
    "payload_pos_body",
    "payload_vel_body",
    "robot_vel_body",
    "robot_quat",
    "robot_goal_body",
    "rot_mat",
]
DEFAULT_NORMALIZATION_STATE_KEYS_WORLD = [
    "payload_pos_world",
    "payload_vel_world",
    "robot_vel_world",
    "robot_quat",
    "robot_goal_world",
    "rot_mat",
]
DEFAULT_NORMALIZATION_STATE_KEYS = DEFAULT_NORMALIZATION_STATE_KEYS_BODY
DEFAULT_NORMALIZATION_FUTURE_KEYS_BODY = [
    "future_robot_pos_body",
    "future_payload_pos_body",
    "future_quaternion_deltas",
    "future_robot_vel_body",
    "future_payload_vel_body",
    "future_rot_mat",
    "future_ctbr",  # collective thrust + body rates (frame-agnostic control)
]
DEFAULT_NORMALIZATION_FUTURE_KEYS_WORLD = [
    "future_robot_pos_world",
    "future_payload_pos_world",
    "future_quaternion_deltas",
    "future_robot_vel_world",
    "future_payload_vel_world",
    "future_rot_mat",
    "future_ctbr",  # collective thrust + body rates (frame-agnostic control)
]
DEFAULT_NORMALIZATION_FUTURE_KEYS = DEFAULT_NORMALIZATION_FUTURE_KEYS_BODY

# Margin conditioning: an optional per-trajectory scalar appended AFTER the regular state
# keys. It is only a required normalization key when margin conditioning is on, so every
# NPZ written before this feature existed keeps loading unchanged.
MARGIN_NORMALIZATION_KEY = "margin"

# The planner margin is baked into every trajectory name by generate_forest.py:939 as
# f"m{planner_margin}".replace(".", "p"), e.g. "..._m0p5_...", "..._m0p75_...".
# Verified across all five zarr stores (584,470 names): every name contains exactly one
# such token, and it always equals params["margin"] (500/500 sampled yamls).
# The trailing separator is a LOOKAHEAD, not a consumed character: with "_" consumed,
# back-to-back tokens ("_m0p5_m0p2_") would overlap, only one would be found, and the
# ambiguity check below would silently pass on a wrong value.
# Note this requires the "p" -- an integer planner_margin would render as "_m1_" and is
# deliberately rejected rather than guessed at.
_MARGIN_TOKEN_RE = re.compile(r"_m(\d+)p(\d+)(?=_)")


def margin_from_name(name) -> float:
    """Parse the planner margin (m) out of a trajectory name.

    Raises if the token is absent or ambiguous, so a future change to the naming scheme
    fails loudly instead of silently mis-capturing some other token.
    """
    text = str(name)
    matches = _MARGIN_TOKEN_RE.findall(text)
    if len(matches) != 1:
        raise ValueError(
            f"Expected exactly one '_m<int>p<int>_' margin token in trajectory name "
            f"{text!r}, found {len(matches)}. Margin conditioning cannot infer the margin "
            f"for this trajectory."
        )
    whole, frac = matches[0]
    return float(f"{whole}.{frac}")


def margin_from_params(params) -> float:
    """Read the planner margin (m) off a loaded MPC params object (or dict)."""
    value = params.get("margin") if isinstance(params, dict) else getattr(params, "margin", None)
    if value is None:
        raise ValueError("params has no 'margin' field; cannot infer the planner margin.")
    return float(value)


def get_normalization_state_keys(
    use_relative_robot_states: bool, include_margin: bool = False
) -> list[str]:
    keys = (
        DEFAULT_NORMALIZATION_STATE_KEYS_BODY
        if use_relative_robot_states
        else DEFAULT_NORMALIZATION_STATE_KEYS_WORLD
    )
    # Return a fresh list: callers append to this, and the module-level constant must not
    # be mutated (a mutated global would make later include_margin=False loads reject
    # legacy NPZs that legitimately have no margin entry).
    return list(keys) + ([MARGIN_NORMALIZATION_KEY] if include_margin else [])

def get_normalization_future_keys(use_relative_robot_states: bool) -> list[str]:
    return (
        DEFAULT_NORMALIZATION_FUTURE_KEYS_BODY
        if use_relative_robot_states
        else DEFAULT_NORMALIZATION_FUTURE_KEYS_WORLD
    )

def find_base_dirs() -> tuple[Path, Path, Path]:
    base = Path(os.environ.get("POLYFLY_DIR", Path.cwd()))
    csv_dir = base / "data" / "csvs"
    params_dir = base / "data" / "params"
    return base, csv_dir, params_dir

def load_all_csvs_and_params(csv_subdirectory) -> dict[str, list]:
    """
    In the CSV subdirectory, loop through each CSV file, find the matching YAML,
    load the data using `load(csv_path, yaml_path)`, and return a dict:
      key   = CSV stem (filename without extension)
      value = list containing the return values of `load`
    """
    csv_root = Path(CSV_DIR) / str(csv_subdirectory)
    yaml_root = Path(PARAMS_DIR) / str(csv_subdirectory)

    if not csv_root.exists():
        raise FileNotFoundError(f"CSV subdirectory not found: {csv_root}")
    if not yaml_root.exists():
        # not fatal; we may still map via guess_yaml_from_csv
        print(f"[warn] YAML subdirectory not found: {yaml_root} — will try to guess per CSV")

    out: dict[str, list] = {}
    csv_files = sorted(csv_root.glob("*.csv"))

    print(f"[info] loading {len(csv_files)} csv files [load_all_csvs_and_params]")
    for csv_path in csv_files:
        # print(f"loading csv {csv_path}")
        stem = csv_path.stem
        yaml_path = (yaml_root / f"{stem}.yaml")
        if not yaml_path.exists():
            # fallback to guesser using global PARAMS_DIR
            yaml_path = guess_yaml_from_csv(csv_path, Path(PARAMS_DIR))
        if not yaml_path.exists():
            print(f"[skip] No YAML found for CSV: {csv_path} (expected {yaml_path})")
            continue

        try:
            loaded = load(str(csv_path), str(yaml_path))  # returns tuple
            out[stem] = list(loaded)
        except Exception as e:
            print(f"[error] Failed to load {csv_path} with {yaml_path}: {e}")

    return out


def load_all_csvs_and_params_names(csv_subdirectory) -> dict[str, list]:
    """
    Return two aligned lists:
      - csv_files: list[Path] of CSV files under CSV_DIR/<csv_subdirectory>
      - yaml_paths: list[Path] of matched YAML files under PARAMS_DIR/<csv_subdirectory> (or guessed)
    """
    csv_root = Path(CSV_DIR) / str(csv_subdirectory)
    yaml_root = Path(PARAMS_DIR) / str(csv_subdirectory)

    if not csv_root.exists():
        raise FileNotFoundError(f"CSV subdirectory not found: {csv_root}")
    if not yaml_root.exists():
        print(f"[warn] YAML subdirectory not found: {yaml_root} — will try to guess per CSV")

    csv_files = sorted(csv_root.glob("*.csv"))
    yaml_paths = []

    print(f"[info] loading {len(csv_files)} csv files [load_all_csvs_and_params_names]")
    for csv_path in csv_files:
        # print(f"loading csv {csv_path}")
        stem = csv_path.stem
        yaml_path = (yaml_root / f"{stem}.yaml")

        if not yaml_path.exists():
            # fallback to guesser using global PARAMS_DIR
            yaml_path = guess_yaml_from_csv(csv_path, Path(PARAMS_DIR))

        if not yaml_path.exists():
            raise Exception(f"[skip] No YAML found for CSV: {csv_path} (expected {yaml_path})")

        yaml_paths.append(yaml_path)

    return csv_files, yaml_paths

def load(csv_path, yaml_path, depth_path=None):
    data = load_csv(csv_path)
    params = load_params(yaml_path)

    # Attach params and YAML metadata
    data[DK.PARAMS] = params
    data[DK.YAML_FILE] = str(yaml_path)
    data[DK.YAML_FILE_NAME] = Path(yaml_path).name

    if depth_path:
        depth = load_depth_data(depth_path)
        data[DK.DEPTH] = depth
    else:
        data[DK.DEPTH] = None

    return data
    
def load_csv(csv_path):
    """
    Read the CSV produced by `save_csv_arrays`.

    Returns:
        time            : (N,)
        sol_x           : (9, N)     # payload pos/vel/acc
        sol_u           : (3, N)     # jerk inputs
        sol_quad_x      : (9, N)     # quad pos/vel/acc
        sol_quad_quat   : (4, N)     # quad quaternion (w,x,y,z). If missing → zeros
        sol_payload_rpy : (3, N)     # payload rpy
        quad_ang        : (N, 3)     # quad body angular velocity. If missing → zeros
        collective_thrust : (N, 1)   # sum of motor thrusts. If missing → zeros
    """
    df = pd.read_csv(csv_path)
    if "time" not in df.columns:
        raise ValueError("Expected 'time' column in CSV.")
    time = df["time"].to_numpy(dtype=float)
    N = time.shape[0]

    # Collect column groups by prefix
    x_cols = [c for c in df.columns if c.startswith(f"{DK.SOL_X}_")]
    u_cols = [c for c in df.columns if c.startswith(f"{DK.SOL_U}_")]
    quad_x_cols = [c for c in df.columns if c.startswith(f"{DK.SOL_QUAD_X}_")]
    quad_quat_cols = [c for c in df.columns if c.startswith(f"{DK.SOL_QUAD_QUAT}_")]
    payload_rpy_cols = [c for c in df.columns if c.startswith(f"{DK.SOL_PAYLOAD_RPY}_")]
    rot_mat_cols = [c for c in df.columns if c.startswith(f"{DK.ROT_MAT}_")]
    quad_ang_cols = [c for c in df.columns if c.startswith(f"{DK.QUAD_ANG}_")]
    collective_thrust_cols = [c for c in df.columns if c.startswith(f"{DK.COLLECTIVE_THRUST}_")]
    obs_distances_cols = [c for c in df.columns if c.startswith(f"{DK.OBS_DISTANCES}_")]

    # Validate presence and expected counts for mandatory groups
    if len(x_cols) != 9:
        raise ValueError(f"Expected 9 payload state columns 'sol_x_*'; got {len(x_cols)}")
    if len(u_cols) != 3:
        raise ValueError(f"Expected 3 input columns 'sol_u_*'; got {len(u_cols)}")
    if len(quad_x_cols) != 9:
        raise ValueError(f"Expected 9 quad state columns 'sol_quad_x_*'; got {len(quad_x_cols)}")

    # Quaternion columns are optional but if present must be 4
    if len(quad_quat_cols) not in (0, 4):
        raise ValueError(
            f"Expected either 0 or 4 quad quaternion columns 'sol_quad_quat_*'; got {len(quad_quat_cols)}"
        )

    # Payload RPY columns are optional but if present must be 3
    if len(payload_rpy_cols) > 0 and len(payload_rpy_cols) != 3:
        raise ValueError(
            f"Expected 3 payload rpy columns 'sol_payload_rpy_*'; got {len(payload_rpy_cols)}"
        )

    # quad_ang (3) / collective_thrust (1) are optional on read (older CSVs predate
    # them) but if present must have the exact count.
    if len(quad_ang_cols) not in (0, 3):
        raise ValueError(
            f"Expected either 0 or 3 quad angular velocity columns 'quad_ang_*'; got {len(quad_ang_cols)}"
        )
    if len(collective_thrust_cols) not in (0, 1):
        raise ValueError(
            f"Expected either 0 or 1 collective thrust columns 'collective_thrust_*'; got {len(collective_thrust_cols)}"
        )
    if len(obs_distances_cols) not in (0, 1):
        raise ValueError(
            f"Expected either 0 or 1 obstacle distance columns 'obs_distances_*'; got {len(obs_distances_cols)}"
        )

    # Sort each group numerically by suffix
    x_cols = sorted(x_cols, key=lambda c: int(c.split("_")[-1]))
    u_cols = sorted(u_cols, key=lambda c: int(c.split("_")[-1]))
    quad_x_cols = sorted(quad_x_cols, key=lambda c: int(c.split("_")[-1]))
    quad_quat_cols = sorted(quad_quat_cols, key=lambda c: int(c.split("_")[-1]))
    payload_rpy_cols = sorted(payload_rpy_cols, key=lambda c: int(c.split("_")[-1]))
    rot_mat_cols = sorted(rot_mat_cols, key=lambda c: int(c.split("_")[-1]))
    quad_ang_cols = sorted(quad_ang_cols, key=lambda c: int(c.split("_")[-1]))
    collective_thrust_cols = sorted(collective_thrust_cols, key=lambda c: int(c.split("_")[-1]))

    sol_x = df[x_cols].to_numpy(dtype=float)            
    sol_u = df[u_cols].to_numpy(dtype=float)              
    sol_quad_x = df[quad_x_cols].to_numpy(dtype=float)

    assert len(quad_quat_cols) == 4
    sol_quad_quat = df[quad_quat_cols].to_numpy(dtype=float)

    assert len(payload_rpy_cols) == 3
    sol_payload_rpy = df[payload_rpy_cols].to_numpy(dtype=float)

    assert len(rot_mat_cols) == 6
    sol_rot_mat = df[rot_mat_cols].to_numpy(dtype=float)

    # quad_ang / collective_thrust: zeros + warn if absent (older CSVs).
    if len(quad_ang_cols) == 3:
        quad_ang = df[quad_ang_cols].to_numpy(dtype=float)
    else:
        warnings.warn(f"{csv_path}: no 'quad_ang_*' columns; filling with zeros.")
        quad_ang = np.zeros((N, 3), dtype=float)
    if len(collective_thrust_cols) == 1:
        collective_thrust = df[collective_thrust_cols].to_numpy(dtype=float)
    else:
        warnings.warn(f"{csv_path}: no 'collective_thrust_*' columns; filling with zeros.")
        collective_thrust = np.zeros((N, 1), dtype=float)
    if len(obs_distances_cols) == 1:
        obs_distances = df[obs_distances_cols].to_numpy(dtype=float)
    else:
        warnings.warn(f"{csv_path}: no 'obs_distances_*' columns; filling with zeros.")
        obs_distances = np.zeros((N, 1), dtype=float)

    # Extra sanity checks: lengths must match time length
    if sol_x.shape[0] != N:
        raise ValueError(f"sol_x has {sol_x.shape[0]} samples but time has {N}.")
    if sol_u.shape[0] != N:
        raise ValueError(f"sol_u has {sol_u.shape[0]} samples but time has {N}.")
    if sol_quad_x.shape[0] != N:
        raise ValueError(f"sol_quad_x has {sol_quad_x.shape[0]} samples but time has {N}.")
    if sol_quad_quat.shape[0] != N:
        raise ValueError(f"sol_quad_quat has {sol_quad_quat.shape[0]} samples but time has {N}.")
    if sol_payload_rpy.shape[0] != N:
        raise ValueError(f"sol_payload_rpy has {sol_payload_rpy.shape[0]} samples but time has {N}.")

    return {
        DK.TIME: time,
        DK.SOL_X: sol_x,
        DK.SOL_U: sol_u,
        DK.SOL_QUAD_X: sol_quad_x,
        DK.SOL_QUAD_QUAT: sol_quad_quat,
        DK.SOL_PAYLOAD_RPY: sol_payload_rpy,
        DK.QUAD_ANG: quad_ang,
        DK.COLLECTIVE_THRUST: collective_thrust,
        DK.OBS_DISTANCES: obs_distances,
        DK.ROT_MAT: sol_rot_mat,
    }

def load_obstacle_info_from_yaml(yaml_path):
    """
    Load obstacle information (position + dimensions) starting from a yaml path.

    Returns:
        np.ndarray with dtype [('x', float), ('y', float), ('z', float),
                               ('xL', float), ('yL', float), ('zL', float)]
        One row per obstacle.
    """
    params = load_params(yaml_path)       
    return load_obstacle_info_from_params(params)

def load_obstacle_info_from_params(params):
    """
    Simplified: assumes params is an MPC object and params.obstacles is a dict:
        obstacle_id -> { 'x','y','l','b', optional: 'z','h','xL','yL','zL' }
    Returns structured ndarray with fields (x,y,z,xL,yL,zL).
    """
    dtype = np.dtype(
        [
            ("x", "f8"),
            ("y", "f8"),
            ("z", "f8"),
            ("xL", "f8"),
            ("yL", "f8"),
            ("zL", "f8"),
        ]
    )
    if not params.obstacles:
        return np.zeros(0, dtype=dtype)

    records = []
    for _, obs in params.obstacles.items():
        x = obs["x"]
        y = obs["y"]
        z = obs.get("z", 0.0)
        # Allow either explicit xL/yL/zL or legacy l/b/h
        xL = obs.get("l", np.inf)
        yL = obs.get("b", np.inf)
        zL = obs.get("h", np.inf)
        records.append((float(x), float(y), float(z), float(xL), float(yL), float(zL)))

    return np.array(records, dtype=dtype)

def load_env_bounds_from_yaml(yaml_path):
    obs = load_obstacle_info_from_yaml(yaml_path)
    
    min_x = np.inf
    max_x = -np.inf
    min_y = np.inf
    max_y = -np.inf
    for o in obs:
        x = o["x"]
        y = o["y"]
        xL = o["xL"]
        yL = o["yL"]
        zL = o["zL"]
        min_x = min(min_x, x - xL)
        max_x = max(max_x, x + xL)
        min_y = min(min_y, y - yL)
        max_y = max(max_y, y + yL)

    return min_x, max_x, min_y, max_y

def load_env_bounds_from_params(params):
    obs = load_obstacle_info_from_params(params)
    return load_env_bounds_from_obs(obs)

def load_env_bounds_from_obs(obs):
    min_x = np.inf
    max_x = -np.inf
    min_y = np.inf
    max_y = -np.inf
    for o in obs:
        x = o["x"]
        y = o["y"]
        xL = o["xL"]
        yL = o["yL"]
        zL = o["zL"]
        min_x = min(min_x, x - xL)
        max_x = max(max_x, x + xL)
        min_y = min(min_y, y - yL)
        max_y = max(max_y, y + yL)
    return min_x, max_x, min_y, max_y
    
def save_csv_arrays(data: dict):
    """
    Save CSV using a dictionary payload.
    Required enum keys:
      - AttrKeys.CSV_FILEPATH: str (full output path to CSV)
      - DK.TIME: (T,)
      - DK.SOL_X: (T, Nx)
      - DK.SOL_U: (T, Nu)
      - DK.SOL_QUAD_X: (T, Nqx)
      - DK.SOL_QUAD_QUAT: (T, 4)
      - DK.SOL_PAYLOAD_RPY: (T, 3)
    """
    required = [
        AttrKeys.CSV_FILEPATH,
        DK.TIME,
        DK.SOL_X,
        DK.SOL_U,
        DK.SOL_QUAD_X,
        DK.SOL_QUAD_QUAT,
        DK.SOL_PAYLOAD_RPY,
        DK.ROT_MAT,
    ]
    missing = [k for k in required if k not in data]
    if missing:
        raise ValueError(f"save_csv_arrays missing required keys: {missing}")

    csv_filepath = data[AttrKeys.CSV_FILEPATH]
    times = data[DK.TIME]
    sol_x = data[DK.SOL_X]
    sol_u = data[DK.SOL_U]
    sol_quad_x = data[DK.SOL_QUAD_X]
    sol_robot_quat = data[DK.SOL_QUAD_QUAT]
    sol_payload_rpy = data[DK.SOL_PAYLOAD_RPY]
    sol_rot_mat = data[DK.ROT_MAT].reshape(times.shape[0], 6)

    # quad_ang (T,3) / collective_thrust (T,1) are MPC-tracking outputs and are
    # only present in MPC-tracked CSVs (the planner / forest generators do not
    # produce them). Write them only when present so those callers are unaffected.
    quad_ang = np.asarray(data[DK.QUAD_ANG]) if DK.QUAD_ANG in data else None
    collective_thrust = (
        np.asarray(data[DK.COLLECTIVE_THRUST]).reshape(times.shape[0], 1)
        if DK.COLLECTIVE_THRUST in data else None
    )
    # obs_distances (T,1) is a planner output (min distance to obstacles along the
    # reference); older CSVs predate it, so it is optional on write too.
    obs_distances = (
        np.asarray(data[DK.OBS_DISTANCES]).reshape(times.shape[0], 1)
        if DK.OBS_DISTANCES in data else None
    )

    # Ensure parent directory exists
    os.makedirs(os.path.dirname(csv_filepath), exist_ok=True)

    # print(f"writing to {csv_filepath}")
    with open(csv_filepath, mode='w', newline='') as file:
        writer = csv.writer(file)

        # Write header using enums
        header = (
            [DK.TIME]
            + [f'{DK.SOL_X}_{i}' for i in range(sol_x.shape[1])]
            + [f'{DK.SOL_U}_{i}' for i in range(sol_u.shape[1])]
            + [f'{DK.SOL_QUAD_X}_{i}' for i in range(sol_quad_x.shape[1])]
            + [f'{DK.SOL_QUAD_QUAT}_{i}' for i in range(sol_robot_quat.shape[1])]
            + [f'{DK.SOL_PAYLOAD_RPY}_{i}' for i in range(sol_payload_rpy.shape[1])]
            + [f'{DK.ROT_MAT}_{i}' for i in range(sol_rot_mat.shape[1])]
        )
        if quad_ang is not None:
            header += [f'{DK.QUAD_ANG}_{i}' for i in range(quad_ang.shape[1])]
        if collective_thrust is not None:
            header += [f'{DK.COLLECTIVE_THRUST}_{i}' for i in range(collective_thrust.shape[1])]
        if obs_distances is not None:
            header += [f'{DK.OBS_DISTANCES}_{i}' for i in range(obs_distances.shape[1])]
        writer.writerow(header)

        # Write data rows
        for idx, t in enumerate(times):
            row = (
                [t]
                + sol_x[idx, :].tolist()
                + sol_u[idx, :].tolist()
                + sol_quad_x[idx, :].tolist()
                + sol_robot_quat[idx, :].tolist()
                + sol_payload_rpy[idx, :].tolist()
                + sol_rot_mat[idx, :].tolist()
            )
            if quad_ang is not None:
                row += quad_ang[idx, :].tolist()
            if collective_thrust is not None:
                row += collective_thrust[idx, :].tolist()
            if obs_distances is not None:
                row += obs_distances[idx, :].tolist()
            writer.writerow(row)

def save_depth_data(filename, times, depth, subdirectory: str = "depth") -> str:
    """
    Save a stack of depth frames aligned with 'times' to a compressed NPZ.
    - filename: stem to use for the saved file (no extension)
    - times: 1-D array-like of timestamps (length T)
    - depth: numpy array of shape (T, H, W) or (T, H, W, C), float preferred
    - subdirectory: subfolder under DEPTH_DIR where to place the 'depth' outputs
    Returns the full path to the saved file.
    """
    times = np.asarray(times)
    depth = np.asarray(depth)
    if times.ndim != 1:
        raise ValueError(f"times must be 1-D, got shape {times.shape}")
    if depth.shape[0] != times.shape[0]:
        raise ValueError(f"Depth length {depth.shape[0]} must match times length {times.shape[0]}.")

    min_value = np.min(depth)
    if min_value < 0: 
        print(depth)
        raise ValueError(f"Depth contains negative values (min {min_value}).")

    out_dir = Path(DEPTH_DIR) / str(subdirectory)
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{filename}.npz"
    np.savez_compressed(out_path, time=times, depth=depth.astype(np.float16, copy=False))
    return str(out_path)

def load_depth_data(p):
    """
    Load depth NPZ saved by save_depth_data.
    Expects file at: DEPTH_DIR/<subdirectory>/<filename>.npz
    Returns:
      time:  (T,) float array
      depth: (T, H, W) or (T, H, W, C) float array
    """
    if not p.exists():
        raise FileNotFoundError(f"Depth file not found: {p}")
    with np.load(p) as data:
        time = data["time"]
        depth = data["depth"]
    return time, depth

def guess_yaml_from_csv(csv_path: Path, params_dir: Path) -> Path:
    try:
        parts = csv_path.parts
        if "csvs" in parts:
            idx = parts.index("csvs")
            rel = Path(*parts[idx + 1 :])
        else:
            rel = csv_path
        return params_dir / rel.with_suffix(".yaml")
    except Exception:
        return params_dir / csv_path.with_suffix(".yaml").name

def load_params(yaml_path: Path):
    """
    Build MPC params object.
    Preference
      1) If csv_path provided and a sidecar '<csv>.params.yaml' exists → use it
      2) Otherwise load mapped params YAML (yaml_path) or raise if missing
    """
    if type(yaml_path) == str:
        yaml_str = yaml_path
        marker = os.path.join("data", "params") + os.sep
        if marker in yaml_str:
            # keep only "subdir/file.yaml"
            rel_part = yaml_str.split(marker, 1)[1]
            yaml_path = Path(PARAMS_DIR) / rel_part
        else:
            # fall back to using the basename only
            yaml_path = Path(PARAMS_DIR) / os.path.basename(yaml_str)

    if not yaml_path.exists():
        raise FileNotFoundError(f"Could not locate params YAML: {yaml_path}")
    return dictToClass(MPC, yamlToDict(str(yaml_path)))

def params_to_dict(params) -> dict:
    if is_dataclass(params):
        return asdict(params)
    if isinstance(params, dict):
        return dict(params)
    if hasattr(params, "__dict__"):
        return dict(params.__dict__)
    raise TypeError(f"Unsupported params type: {type(params)}")

def params_to_yaml_text(params) -> str:
    params_dict = params_to_dict(params)
    return yaml.safe_dump(params_dict, sort_keys=False)

def params_from_yaml_text(text: str):
    params_dict = yaml.safe_load(text) or {}
    if not isinstance(params_dict, dict):
        raise ValueError("Expected params YAML to load as a dict.")
    return dictToClass(MPC, params_dict)

def save_params(params_path, params):
    with open(params_path, "w") as f_params:
        yaml.safe_dump(asdict(params), f_params, sort_keys=False)

def save_all(data: dict):
    """
    Save all artifacts (CSV and YAML) using a single dictionary.
    Required enum keys:
      - AttrKeys.STEM
      - AttrKeys.CSV_SUBDIRECTORY
      - DK.TIME
      - DK.SOL_X
      - DK.SOL_U
      - DK.SOL_QUAD_X
      - DK.SOL_QUAD_QUAT
      - DK.SOL_PAYLOAD_RPY
      - DK.PARAMS
    """
    required = [
        AttrKeys.STEM,
        AttrKeys.CSV_SUBDIRECTORY,
        DK.TIME,
        DK.SOL_X,
        DK.SOL_U,
        DK.SOL_QUAD_X,
        DK.SOL_QUAD_QUAT,
        DK.SOL_PAYLOAD_RPY,
        DK.PARAMS,
        DK.ROT_MAT,
    ]
    missing = [k for k in required if k not in data]
    if missing:
        raise ValueError(f"save_all missing required keys: {missing}")

    filename = data[AttrKeys.STEM]
    subdirectory = data[AttrKeys.CSV_SUBDIRECTORY]
    interpolated_time = data[DK.TIME]
    interpolated_x = data[DK.SOL_X]
    interpolated_u = data[DK.SOL_U]
    interpolated_quad_x = data[DK.SOL_QUAD_X]
    robot_quat = data[DK.SOL_QUAD_QUAT]
    interpolated_payload_rpy = data[DK.SOL_PAYLOAD_RPY]
    params = data[DK.PARAMS]
    interpolated_rot_mat = data[DK.ROT_MAT]

    # Ensure directories exist
    os.makedirs(os.path.join(CSV_DIR, subdirectory), exist_ok=True)
    os.makedirs(os.path.join(PARAMS_DIR, subdirectory), exist_ok=True)

    filedir_csv = os.path.join(CSV_DIR, subdirectory, filename) + ".csv"
    filedir_params = os.path.join(PARAMS_DIR, subdirectory, filename) + ".yaml"

    csv_payload = {
        AttrKeys.CSV_FILEPATH: filedir_csv,
        DK.TIME: interpolated_time,
        DK.SOL_X: interpolated_x,
        DK.SOL_U: interpolated_u,
        DK.SOL_QUAD_X: interpolated_quad_x,
        DK.SOL_QUAD_QUAT: robot_quat,
        DK.SOL_PAYLOAD_RPY: interpolated_payload_rpy,
        DK.ROT_MAT: interpolated_rot_mat,
    }
    # Carry the MPC-tracking outputs through when present (only MPC-tracked data
    # has them; the planner / forest generators omit them).
    if DK.QUAD_ANG in data:
        csv_payload[DK.QUAD_ANG] = data[DK.QUAD_ANG]
    if DK.COLLECTIVE_THRUST in data:
        csv_payload[DK.COLLECTIVE_THRUST] = data[DK.COLLECTIVE_THRUST]
    if DK.OBS_DISTANCES in data:
        csv_payload[DK.OBS_DISTANCES] = data[DK.OBS_DISTANCES]
    save_csv_arrays(csv_payload)
    save_params(filedir_params, params)

def find_csvs(num_files,
              yaml_dir="/home/mrunal/Documents/poly_fly/data/params/forests",
              csv_dir="/home/mrunal/Documents/poly_fly/data/csvs/forests"):
    """
    Return two lists (yaml_paths, csv_paths) of length `num_files` with matching stems:
      - yaml:  {yaml_dir}/forest_*.yaml
      - csv:   {csv_dir}/forest_*.csv
    Pairs are chosen in lexicographic order by YAML filename.
    Raises if not enough matching pairs exist.
    """
    ydir = Path(yaml_dir)
    cdir = Path(csv_dir)
    if not ydir.is_dir():
        raise FileNotFoundError(f"YAML dir not found: {yaml_dir}")
    if not cdir.is_dir():
        raise FileNotFoundError(f"CSV dir not found: {csv_dir}")

    candidates = sorted(p for p in ydir.glob("forest_*.yaml") if p.is_file())
    # Randomize YAML candidates to pick random (yaml,csv) pairs
    random.shuffle(candidates)

    pairs = []
    for y in candidates:
        stem = y.stem  # e.g., forest_008_s443094727
        c = cdir / f"{stem}.csv"
        if c.exists():
            pairs.append((str(y), str(c)))
            if len(pairs) >= num_files:
                break

    if len(pairs) < num_files:
        raise FileNotFoundError(
            f"Requested {num_files} (yaml,csv) pairs but found {len(pairs)}. "
            f"yaml_dir={yaml_dir}, csv_dir={csv_dir}"
        )
    yaml_paths, csv_paths = zip(*pairs)
    return list(yaml_paths), list(csv_paths)

def _future_index_matrix(N: int, future_horizon: int) -> np.ndarray:
    """(N, H) int index matrix for extract_future_trajectory.

    out[i, h] gathers x[i + 1 + h], clipped to the last index N-1 (so the tail of
    each window — and the entire last row — repeats x[-1]). Matches the original
    per-row loop exactly.
    """
    i = np.arange(N)[:, None]
    h = np.arange(future_horizon)[None, :]
    return np.minimum(i + 1 + h, N - 1)


def _past_index_matrix(N: int, past_horizon: int) -> np.ndarray:
    """(N, PH) int index matrix for extract_past_trajectory / extract_past_depth.

    Two regimes matching the original loop:
      - i >= PH (strict past): out[i, k] = x[i - PH + k]   (indices i-PH .. i-1)
      - i <  PH (left-padded, includes current): out[i, k] = x[max(0, i-PH+1+k)]
        so the rightmost entry is x[i] and the left is padded with x[0].
    """
    i = np.arange(N)[:, None]
    k = np.arange(past_horizon)[None, :]
    idx_strict = i - past_horizon + k
    idx_pad = np.clip(i - past_horizon + 1 + k, 0, None)
    idx = np.where(i < past_horizon, idx_pad, idx_strict)
    return np.clip(idx, 0, N - 1)


def extract_future_trajectory(future_horizon: int, x):
    if future_horizon <= 0:
        raise ValueError("future_horizon must be a positive integer")
    x = np.asarray(x)
    if x.ndim != 2:
        raise ValueError(f"x must have shape [N, M], got {x.shape}")

    # Vectorized gather (equivalent to the original per-row loop; pads the tail of
    # each window and the final row with x[-1]).
    return x[_future_index_matrix(x.shape[0], future_horizon)]

def extract_past_trajectory(past_horizon: int, x):
    """
    Extract past trajectory windows for each timestep.

    For each index i, returns a window of length `past_horizon`:
      - if i < past_horizon: includes x[i] and pads on the left with x[0]
      - if i >= past_horizon: strictly past, i.e. x[i-past_horizon] .. x[i-1]

    Example (H = 3):
        i = 0 -> [x[0], x[0], x[0]]
        i = 1 -> [x[0], x[0], x[1]]
        i = 2 -> [x[0], x[1], x[2]]
        i = 3 -> [x[0], x[1], x[2]]   # no x[3]
        i = 4 -> [x[1], x[2], x[3]]
    """
    if past_horizon <= 0:
        raise ValueError("past_horizon must be a positive integer")
    x = np.asarray(x)
    if x.ndim != 2:
        raise ValueError(f"x must have shape [N, M], got {x.shape}")

    # Vectorized gather equivalent to the original per-row loop.
    return x[_past_index_matrix(x.shape[0], past_horizon)]
 
def extract_past_depth(past_horizon: int, depth: np.ndarray) -> np.ndarray:
    """
    Extract past depth windows for each timestep, following the same padding
    logic as extract_past_trajectory.

    Args:
        past_horizon: number of past frames per timestep.
        depth: (T, H, W) or (T, H, W, C) array.

    Returns:
        (T, past_horizon, H, W) or (T, past_horizon, H, W, C) array.
    """
    if past_horizon <= 0:
        raise ValueError("past_horizon must be a positive integer")
    depth = np.asarray(depth)
    if depth.ndim < 3:
        raise ValueError(f"depth must have shape (T, H, W[, C]), got {depth.shape}")

    # Vectorized gather over the time axis (same window logic as
    # extract_past_trajectory); result is (T, past_horizon, H, W[, C]).
    return depth[_past_index_matrix(depth.shape[0], past_horizon)]

# def get_bodyframe(quaternion):
#     # SciPy expects quaternion = [x, y, z, w]
#     r = R.from_quat(quaternion).as_matrix()

#     # Body x-axis expressed in world frame (column 0)
#     x = r[:, 0].copy()

#     # Project onto world XY plane for yaw-only frame
#     x[2] = 0.0
#     nx = np.linalg.norm(x)
#     assert nx > 1e-8

#     x /= nx
#     z = np.array([0.0, 0.0, 1.0])

#     # Right-handed frame: y = z × x
#     y = np.cross(z, x)
#     y /= np.linalg.norm(y)

#     # Re-orthonormalize x to be safe
#     x = np.cross(y, z)

#     R_yaw_mat = np.column_stack((x, y, z))
#     return R.from_matrix(R_yaw_mat)

def get_bodyframe(quaternion):
    return R.identity()

    
def quaternion_to_bodyframe(quat_robot_world):
    """
    Convert robot orientation quaternions from world frame to body-yaw frame.

    Args:
        quat_robot_world: (N, 4) array of quaternions (x,y,z,w) in world frame.

    Returns:
        (N, 4) array of quaternions (x,y,z,w) expressed in body-yaw frame.
    """
    quat_robot_world = np.asarray(quat_robot_world)
    quat_robot_body = np.zeros_like(quat_robot_world)
    for i in range(quat_robot_world.shape[0]):
        r_world = R.from_quat(quat_robot_world[i, :])
        r_body_world = get_bodyframe(quat_robot_world[i, :])
        r_robot_body = r_body_world.inv() * r_world
        quat_robot_body[i, :] = r_robot_body.as_quat()
    return quat_robot_body

def canonicalize_quat(quat_xyzw):
    """Resolve the quaternion double cover by forcing w >= 0 (xyzw ordering).

    q and -q are the same rotation, but mixed signs are poison for a learned
    encoder, so one representative has to be pinned. This is the single source of
    truth for that rule -- ROBOT_QUAT_BODY and the D_QUAT delta target below both
    go through it, as does phys_state_to_wm_state at eval time, so the convention
    cannot drift apart between training and inference the way it previously did.

    w >= 0 matches what the policy pipeline assumes. Flipping this rule
    invalidates any world-model checkpoint trained under the old one *and* the
    cached normalization stats in global_stats.npz, which are not keyed on it.

    Accepts any shape ending in 4: (4,), (N, 4), (T, H, 4).
    """
    q = np.asarray(quat_xyzw)
    if q.shape[-1] != 4:
        raise ValueError(f"canonicalize_quat expects (..., 4) xyzw, got {q.shape}")
    # np.where over the scalar column broadcasts cleanly across every leading
    # shape, unlike boolean-mask assignment which needs 2-D input.
    sign = np.where(q[..., 3:4] < 0, -1, 1).astype(q.dtype, copy=False)
    return q * sign


def quaternion_trajectory_to_bodyframe(quat_robot_world, base_quat):
    """
    Convert a quaternion trajectory from world frame to body-yaw frame.

    Args:
        quat_robot_world: (T, H, 4) array of quaternions (x,y,z,w) in world frame.
        base_quat: (T, 4) array of base quaternions used to define the body-yaw frame.

    Returns:
        (T, H, 4) array of quaternions (x,y,z,w) in body-yaw frame.
    """
    quat_robot_world = np.asarray(quat_robot_world)
    quat_robot_body = np.zeros_like(quat_robot_world)
    base_quat = np.asarray(base_quat)
    if base_quat.shape[0] != quat_robot_world.shape[0]:
        raise ValueError(
            f"base_quat T mismatch: base_quat T={base_quat.shape[0]} vs quat_robot_world T={quat_robot_world.shape[0]}"
        )
    for i in range(quat_robot_world.shape[0]):
        r_body_world = get_bodyframe(base_quat[i, :])
        for j in range(quat_robot_world.shape[1]):
            r_world = R.from_quat(quat_robot_world[i, j, :])
            r_robot_body = r_body_world.inv() * r_world
            quat_robot_body[i, j, :] = r_robot_body.as_quat()
    return quat_robot_body

def make_trajectory_relative(x, base_x, base_q):
    x = np.asarray(x)
    assert x.ndim == 3
    assert x.shape[0] == base_x.shape[0]
    assert x.shape[2] == base_x.shape[1]
    assert x.shape[0] == base_q.shape[0]

    out = np.zeros_like(x)

    for i in range(x.shape[0]):
        r_inv = get_bodyframe(base_q[i]).inv()
        for j in range(x.shape[1]):
            out[i, j, :] =  r_inv.apply(x[i, j, :] - base_x[i, :])

    return out

def extract_relative_quaternion(future_quaternion, base_quaternion):
    """
    Compute per-timestep relative quaternion deltas for a future quaternion trajectory.

    Args:
        future_quaternion: (T, H, 4) array of future quaternions (x,y,z,w).
        base_quaternion:   (T, 4) array of base quaternions at the current step (x,y,z,w).

    Returns:
        (T, H, 4) array of relative quaternion deltas q_rel = q_base^{-1} * q_future.
    """
    fq = np.asarray(future_quaternion)
    bq = np.asarray(base_quaternion)

    if fq.ndim != 3 or fq.shape[2] != 4:
        raise ValueError(f"future_quaternion must have shape (T, H, 4), got {fq.shape}")
    if bq.ndim != 2 or bq.shape[1] != 4:
        raise ValueError(f"base_quaternion must have shape (T, 4), got {bq.shape}")
    if fq.shape[0] != bq.shape[0]:
        raise ValueError(f"T mismatch: future_quaternion T={fq.shape[0]} vs base_quaternion T={bq.shape[0]}")

    T, H, _ = fq.shape
    out = np.zeros_like(fq, dtype=np.float32)

    for i in range(T):
        for j in range(H):
            out[i, j] = fq[i, j] - bq[i]  # Store relative quaternion delta
    return out

def extract_relative_payload_pos(
    payload_pos_world,
    future_payload_pos_world,
    future_quaternion,
):
    """
    Compute future payload positions expressed in the robot body-yaw frame and
    relative to the current payload position.

    Args:
        payload_pos_world:      (T, 3) array, current payload position in world.
        future_payload_pos:     (T, H, 3) array, future payload positions in world.
        future_quaternion:      (T, 4) array, robot quaternion (x,y,z,w) at time t.

    Returns:
        (T, H, 3) array:
            x_rel_body[t, h] = R_yaw(q[t])^T @ (future_payload_pos[t, h] - payload_pos_world[t])
    """
    payload_pos_world = np.asarray(payload_pos_world)
    future_payload_pos_world = np.asarray(future_payload_pos_world)
    future_quaternion = np.asarray(future_quaternion)

    if payload_pos_world.ndim != 2 or payload_pos_world.shape[1] != 3:
        raise ValueError(f"payload_pos_world must have shape (T, 3), got {payload_pos_world.shape}")
    if future_payload_pos_world.ndim != 3 or future_payload_pos_world.shape[2] != 3:
        raise ValueError(f"future_payload_pos_world must have shape (T, H, 3), got {future_payload_pos_world.shape}")
    if future_quaternion.ndim != 2 or future_quaternion.shape[1] != 4:
        raise ValueError(f"future_quaternion must have shape (T, 4), got {future_quaternion.shape}")
    if future_payload_pos_world.shape[0] != payload_pos_world.shape[0] or future_quaternion.shape[0] != payload_pos_world.shape[0]:
        raise ValueError(
            f"T mismatch: payload_pos_world T={payload_pos_world.shape[0]}, "
            f"future_payload_pos_world T={future_payload_pos_world.shape[0]}, "
            f"future_quaternion T={future_quaternion.shape[0]}"
        )

    T, H, _ = future_payload_pos_world.shape
    # world-frame relative displacement payload_future - payload_current
    x_payload_wrt_robot_in_world = future_payload_pos_world - payload_pos_world[:, None, :]
    x_payload_wrt_robot_in_body = np.zeros_like(x_payload_wrt_robot_in_world, dtype=np.float32)

    for i in range(T):
        r_inv = get_bodyframe(future_quaternion[i, :]).inv()
        for j in range(H):
            x_payload_wrt_robot_in_body[i, j, :] = r_inv.apply(x_payload_wrt_robot_in_world[i, j, :])

    return x_payload_wrt_robot_in_body

def make_vel_relative(v, base_q):
    v = np.asarray(v)
    assert v.ndim == 2
    assert v.shape[0] == base_q.shape[0]
    assert v.shape[1] == 3

    N = v.shape[0]
    out = np.zeros_like(v)
    for i in range(v.shape[0]):
        r_inv = get_bodyframe(base_q[i]).inv()
        out[i, :] = r_inv.apply(v[i, :])    
    return out


def vector_in_bodyframe(v, q):
    """
    Rotate vector v (N, 3,) from world frame to body frame using quaternion q (N, 4,) (x,y,z,w).
    Returns vector in body frame (N, 3,).
    """
    if v.ndim != 2 or v.shape[1] != 3:
        raise ValueError("v must have shape (N, 3)")
    if q.ndim != 2 or q.shape[1] != 4 or q.shape[0] != v.shape[0]:
        raise ValueError("q must have shape (N, 4) matching v first dimension")

    N = v.shape[0]
    v_body = np.zeros_like(v)

    for i in range(N):
        r_inv = get_bodyframe(q[i, :]).inv()
        v_body[i, :] = r_inv.apply(v[i, :])
    return v_body

def make_vel_trajectory_relative(v, base_q, base_v):
    v = np.asarray(v)
    assert v.ndim == 3
    assert v.shape[0] == base_q.shape[0]
    assert v.shape[2] == 3
    
    out = np.zeros_like(v)
    for i in range(v.shape[0]):
        r_inv = get_bodyframe(base_q[i]).inv()
        for j in range(v.shape[1]):
            out[i, j, :] = r_inv.apply(v[i, j, :] - base_v[i,:])

    return out

# write a test for make_trajectory_relative
def test_make_trajectory_relative():
    x = np.array([
        [[2, 2, 2], [4, 5, 6], [7, 8, 9]],
        [[1, 1, 1], [5, 6, 7], [8, 9, 10]]
    ])
    expected_output = np.array([
        [[0, 0, 0], [3, 3, 3], [6, 6, 6]],
        [[0, 0, 0], [3, 3, 3], [6, 6, 6]]
    ])
    output = make_trajectory_relative(x)
    assert np.array_equal(output, expected_output), f"Expected {expected_output}, but got {output}"
    
    print("test_make_trajectory_relative passed.")

# ----------------------- Normalization stats I/O -----------------------
def _norm_stats_path(subdirectory, run_id):
    """
    Build full path for the per-run normalization stats NPZ file.

    Layout:
        NORMALIZATION_STATS_DIR/
            <subdirectory>/
                <run_id>/
                    normalization_stats.npz
    """
    subdirectory = subdirectory or "global"
    run_id = run_id or "default"
    root = os.path.join(NORMALIZATION_STATS_DIR, subdirectory, run_id)
    os.makedirs(root, exist_ok=True)
    return os.path.join(root, "normalization_stats.npz")

def _depth_stats_path(subdirectory):
    """
    Build full path for the dataset-scoped depth normalization stats NPZ file.

    Layout:
        NORMALIZATION_STATS_DIR/
            <subdirectory>/
                depth_normalization_stats.npz
    """
    subdirectory = subdirectory or "global"
    root = os.path.join(NORMALIZATION_STATS_DIR, subdirectory)
    os.makedirs(root, exist_ok=True)
    return os.path.join(root, "depth_normalization_stats.npz")

def save_normalization_stats(
    dict_mean,
    dict_std,
    subdirectory=None,
    run_id=None,
    include_depth=True,
    use_relative_robot_states=True,
    include_margin=False,
):
    """
    Save normalization stats (means and stds) into a single NPZ file.
    Expects keys: required_state_keys ∪ required_future_keys, plus 'depth' if include_depth.
    Saved under NORMALIZATION_STATS_DIR/<subdirectory>/<run_id>/normalization_stats.npz.

    include_margin adds the margin-conditioning scalar to the REQUIRED set. Note the
    payload below is built from `required`, not from dict_mean.keys(), so a margin entry
    that is not registered here would be silently dropped and only surface as a KeyError
    at rollout time -- hence the flag rather than duck-typing on the dict.
    """
    required_state_keys = get_normalization_state_keys(
        use_relative_robot_states, include_margin=include_margin
    )
    required_future_keys = get_normalization_future_keys(use_relative_robot_states)

    required = set(required_state_keys) | set(required_future_keys)
    if include_depth:
        required |= {"depth"}
    missing_mean = required - set(dict_mean.keys())
    missing_std = required - set(dict_std.keys())
    if missing_mean:
        raise ValueError(f"mean dict missing keys: {sorted(missing_mean)}")
    if missing_std:
        raise ValueError(f"std dict missing keys: {sorted(missing_std)}")

    path = _norm_stats_path(subdirectory, run_id)
    payload = {}
    for k in sorted(required):
        payload[f"mean__{k}"] = np.asarray(dict_mean[k])
        payload[f"std__{k}"] = np.asarray(dict_std[k])
    np.savez_compressed(path, **payload)

def load_normalization_stats(
    subdirectory=None,
    run_id=None,
    include_depth=True,
    use_relative_robot_states=True,
    include_margin=False,
):
    """
    Load normalization stats from NPZ and return (dict_mean, dict_std).

    Reads from NORMALIZATION_STATS_DIR/<subdirectory>/<run_id>/normalization_stats.npz.

    include_margin defaults to False so every NPZ written before margin conditioning
    existed keeps loading: margin is only a required key when the caller asks for it.
    """
    # print(f"include_depth: {include_depth}")
    # print(f"subdirectory: {subdirectory}")
    # print(f"run_id: {run_id}")
    required_state_keys = get_normalization_state_keys(
        use_relative_robot_states, include_margin=include_margin
    )
    required_future_keys = get_normalization_future_keys(use_relative_robot_states)
    path = _norm_stats_path(subdirectory, run_id)
    if not os.path.isfile(path):
        raise FileNotFoundError(f"Normalization stats file not found: {path}")

    dict_mean, dict_std = {}, {}
    with np.load(path, allow_pickle=False) as data:
        for name in data.files:
            if name.startswith("mean__"):
                key = name[len("mean__"):]
                dict_mean[key] = data[name]
            elif name.startswith("std__"):
                key = name[len("std__"):]
                dict_std[key] = data[name]

    required = set(required_state_keys) | set(required_future_keys)
    if include_depth:
        required |= {"depth"}
    missing_mean = required - set(dict_mean.keys())
    missing_std = required - set(dict_std.keys())
    if missing_mean:
        raise ValueError(f"Loaded mean dict missing keys: {sorted(missing_mean)}")
    if missing_std:
        raise ValueError(f"Loaded std dict missing keys: {sorted(missing_std)}")

    return dict_mean, dict_std

def load_all_normalization_stats(
    subdirectory,
    run_id,
    pretrain_ae,
    use_relative_robot_states,
    include_margin=False,
):
    """
    Load and assemble all normalization stats needed for inference into a single cache dict.

    Returns a dict with keys:
        state_mean, state_std, depth_mean, depth_std,
        fut_robot_pos_mean/std, fut_payload_pos_mean/std,
        fut_quat_mean/std, fut_robot_vel_mean/std, fut_payload_vel_mean/std
    """
    dict_mean, dict_std = load_normalization_stats(
        subdirectory=subdirectory,
        run_id=run_id,
        include_depth=not pretrain_ae,
        use_relative_robot_states=use_relative_robot_states,
        include_margin=include_margin,
    )

    # Load depth stats: prefer bundled key, fall back to depth-only NPZ
    if not pretrain_ae:
        depth_mean = float(np.asarray(dict_mean[DK.DEPTH]))
        depth_std = float(np.asarray(dict_std[DK.DEPTH]))
    else:
        _dm, _ds = load_depth_normalization_stats(subdirectory=subdirectory, run_id=run_id)
        depth_mean = float(np.asarray(_dm))
        depth_std = float(np.asarray(_ds))

    payload_pos_key  = DK.PAYLOAD_POS_BODY  if use_relative_robot_states else DK.PAYLOAD_POS_WORLD
    payload_vel_key  = DK.PAYLOAD_VEL_BODY  if use_relative_robot_states else DK.PAYLOAD_VEL_WORLD
    robot_vel_key    = DK.ROBOT_VEL_BODY    if use_relative_robot_states else DK.ROBOT_VEL_WORLD
    robot_goal_key   = DK.ROBOT_GOAL_BODY   if use_relative_robot_states else DK.ROBOT_GOAL_WORLD

    _mean_parts = [
        np.asarray(dict_mean[payload_pos_key]).reshape(-1),
        np.asarray(dict_mean[payload_vel_key]).reshape(-1),
        np.asarray(dict_mean[robot_vel_key]).reshape(-1),
        np.asarray(dict_mean[robot_goal_key]).reshape(-1),
        np.asarray(dict_mean[DK.ROBOT_QUAT]).reshape(-1),
    ]
    _std_parts = [
        np.asarray(dict_std[payload_pos_key]).reshape(-1),
        np.asarray(dict_std[payload_vel_key]).reshape(-1),
        np.asarray(dict_std[robot_vel_key]).reshape(-1),
        np.asarray(dict_std[robot_goal_key]).reshape(-1),
        np.asarray(dict_std[DK.ROBOT_QUAT]).reshape(-1),
    ]
    if include_margin:
        # ORDERING CONTRACT: margin is LAST, matching the loader's _build_state_vec, which
        # appends the normalized margin after every regular state part. Keeping it last is
        # what lets the rollout sites do a single flat (x - mean) / (std + eps).
        _mean_parts.append(np.asarray(dict_mean[MARGIN_NORMALIZATION_KEY]).reshape(-1))
        _std_parts.append(np.asarray(dict_std[MARGIN_NORMALIZATION_KEY]).reshape(-1))
    state_mean = np.concatenate(_mean_parts, axis=0).astype(np.float32)
    state_std = np.concatenate(_std_parts, axis=0).astype(np.float32)

    fut_rel = use_relative_robot_states
    return {
        "state_mean": state_mean,
        "state_std": state_std,
        "depth_mean": depth_mean,
        "depth_std": depth_std,
        "fut_robot_pos_mean":   np.asarray(dict_mean[DK.FUTURE_ROBOT_POS_BODY   if fut_rel else DK.FUTURE_ROBOT_POS_WORLD]).astype(np.float32),
        "fut_robot_pos_std":    np.asarray(dict_std [DK.FUTURE_ROBOT_POS_BODY   if fut_rel else DK.FUTURE_ROBOT_POS_WORLD]).astype(np.float32),
        "fut_payload_pos_mean": np.asarray(dict_mean[DK.FUTURE_PAYLOAD_POS_BODY if fut_rel else DK.FUTURE_PAYLOAD_POS_WORLD]).astype(np.float32),
        "fut_payload_pos_std":  np.asarray(dict_std [DK.FUTURE_PAYLOAD_POS_BODY if fut_rel else DK.FUTURE_PAYLOAD_POS_WORLD]).astype(np.float32),
        "fut_quat_mean":        np.asarray(dict_mean[DK.FUTURE_QUATERNION_DELTAS]).astype(np.float32),
        "fut_quat_std":         np.asarray(dict_std [DK.FUTURE_QUATERNION_DELTAS]).astype(np.float32),
        "fut_robot_vel_mean":   np.asarray(dict_mean[DK.FUTURE_ROBOT_VEL_BODY   if fut_rel else DK.FUTURE_ROBOT_VEL_WORLD]).astype(np.float32),
        "fut_robot_vel_std":    np.asarray(dict_std [DK.FUTURE_ROBOT_VEL_BODY   if fut_rel else DK.FUTURE_ROBOT_VEL_WORLD]).astype(np.float32),
        "fut_payload_vel_mean": np.asarray(dict_mean[DK.FUTURE_PAYLOAD_VEL_BODY if fut_rel else DK.FUTURE_PAYLOAD_VEL_WORLD]).astype(np.float32),
        "fut_payload_vel_std":  np.asarray(dict_std [DK.FUTURE_PAYLOAD_VEL_BODY if fut_rel else DK.FUTURE_PAYLOAD_VEL_WORLD]).astype(np.float32),
    }

# ---------------- Depth-only normalization stats I/O ----------------
_DEPTH_STATS_ANNOUNCED = set()  # paths already reported by load_depth_normalization_stats (once per process)


def _run_depth_stats_path(subdirectory, run_id):
    """Per-run copy of the depth stats, next to that run's normalization_stats.npz:
    NORMALIZATION_STATS_DIR/<subdirectory>/<run_id>/depth_normalization_stats.npz. No mkdir side effect."""
    return os.path.join(NORMALIZATION_STATS_DIR, subdirectory or "global", run_id,
                        "depth_normalization_stats.npz")


def save_depth_normalization_stats(
    depth_mean,
    depth_std,
    subdirectory=None,
    run_id=None,
):
    """
    Save only depth normalization stats.

    With run_id (policy training, deep_poly_fly/train.py): saved ONLY as that run's per-run copy
    (see _run_depth_stats_path), which load_depth_normalization_stats(run_id=...) prefers. The shared
    dataset file is left alone, so one run (e.g. a --limit smoke test) can no longer change the depth
    normalization every other run on the dataset evaluates with.
    Without run_id (dataset-level image-encoder training, train_image_encoder.py): saved to the shared
    NORMALIZATION_STATS_DIR/<subdirectory>/depth_normalization_stats.npz, next to the dataset-level
    depth_ae/autoencoder.pth it describes.
    """
    payload = {
        "mean__depth": np.asarray(depth_mean),
        "std__depth": np.asarray(depth_std),
    }
    if run_id:
        path = _run_depth_stats_path(subdirectory, run_id)
        os.makedirs(os.path.dirname(path), exist_ok=True)
    else:
        path = _depth_stats_path(subdirectory)
    np.savez_compressed(path, **payload)

def load_depth_normalization_stats(
    subdirectory=None,
    run_id=None,
    verbose=True,
):
    """
    Load only depth normalization stats.
    Returns (depth_mean, depth_std).

    With run_id: use that run's per-run copy if it exists, otherwise fall back to the shared
    dataset file (runs trained before per-run copies existed). Prints which one was used.
    """
    path = _depth_stats_path(subdirectory)
    if run_id:
        run_path = _run_depth_stats_path(subdirectory, run_id)
        if os.path.isfile(run_path):
            path = run_path
            msg = f"[depth stats] using per-run copy: {run_path}"
        else:
            msg = (f"[depth stats] no per-run copy for run_id={run_id!r} (run predates per-run copies); "
                   f"using the shared dataset file: {path}")
        if verbose and msg not in _DEPTH_STATS_ANNOUNCED:
            _DEPTH_STATS_ANNOUNCED.add(msg)
            print(msg, flush=True)
    if not os.path.isfile(path):
        raise FileNotFoundError(f"Depth normalization stats file not found: {path}")
    with np.load(path, allow_pickle=False) as data:
        if "mean__depth" not in data or "std__depth" not in data:
            raise ValueError("Depth normalization NPZ missing required keys 'mean__depth' and 'std__depth'.")
        depth_mean = data["mean__depth"]
        depth_std = data["std__depth"]
    return depth_mean, depth_std

def get_rotation_matrix_from_quat(quat):
    """
    Convert quaternion (x,y,z, w) to rotation matrix (3x3).
    Inout is shape (N,4)
    """
    mats = R.from_quat(quat).as_matrix()    
    # extract first 2 columns of the rotation matrix
    return mats[:, :, :2]

def process_rotation_matrix(rot_mat):
    """
    Input is (N, 6) representing first two columns of rotation matrix.
    Return (N, 3, 3)
    """ 
    N = rot_mat.shape[0]
    if rot_mat.shape[1] != 6:
        raise ValueError(f"Expected rot_mat shape (N,6), got {rot_mat.shape}")
    
    rot_mat_33 = np.zeros((N, 3, 3))
    rot_mat_33[:, :, :2] = rot_mat.reshape(N, 3, 2)
    # compute third column as cross product of first two columns
    rot_mat_33[:, :, 2] = np.cross(rot_mat_33[:, :, 0], rot_mat_33[:, :, 1])
    return rot_mat_33

# ----------------------- ALL_DATA pack / extract -----------------------
# Base per-timestep channels concatenated into the single ALL_DATA (T, D) matrix.
# Every other per-timestep quantity (future_*/past_*/*_body/rot_mat) is DERIVED
# from these at load time by extract_data(). `rot_mat` is intentionally NOT a base
# channel — it is recomputed from sol_quad_quat (see DK.ROT_MAT in extract_data).
BASE_CHANNEL_SPEC = [
    (DK.TIME, 1),
    (DK.SOL_X, 9),
    (DK.SOL_U, 3),
    (DK.SOL_QUAD_X, 9),
    (DK.SOL_QUAD_QUAT, 4),
    (DK.SOL_PAYLOAD_RPY, 3),
    (DK.QUAD_ANG, 3),          # quad body angular velocity (MPC-tracked state)
    (DK.COLLECTIVE_THRUST, 1),  # sum of the 4 motor thrusts (MPC control u0)
    # New channels must be APPENDED: inserting mid-list shifts the offsets below
    # and silently corrupts reads of previously-built zarr stores.
    (DK.OBS_DISTANCES, 1),      # min distance to obstacles along the planner reference
]

# {key: (start_col, dim)} and total width, derived from BASE_CHANNEL_SPEC.
BASE_CHANNEL_OFFSETS = {}
_o = 0
for _k, _d in BASE_CHANNEL_SPEC:
    BASE_CHANNEL_OFFSETS[_k] = (_o, _d)
    _o += _d
BASE_CHANNEL_DIM = _o  # == 34

def pack_base_channels(arrays: dict) -> np.ndarray:
    """Concatenate the base channels (in BASE_CHANNEL_SPEC order) into (T, D).

    `arrays` maps each base DK key to its (T, dim) array (DK.TIME may be (T,)).
    """
    cols = []
    for key, dim in BASE_CHANNEL_SPEC:
        a = np.asarray(arrays[key])
        if a.ndim == 1:
            a = a.reshape(-1, 1)
        if a.ndim != 2 or a.shape[1] != dim:
            raise ValueError(
                f"pack_base_channels: '{key}' must be (T, {dim}), got {a.shape}"
            )
        cols.append(a)
    return np.concatenate(cols, axis=1)

def _fwd_diff(x):
    """Forward difference: out[t] = x[t+1] - x[t], with out[T-1] = 0.

    Appending the last row to itself makes the final difference exactly zero, so
    the result keeps the input's length and the terminal step contributes no
    spurious target.
    """
    x = np.asarray(x)
    return np.diff(x, axis=0, append=x[-1:])

def extract_data(data, key, horizon=None, past_horizon=None):
    """Reconstruct any per-timestep quantity from the packed ALL_DATA matrix.

    Single source of truth for deriving the dict the dataloader/consumers expect.
    `data` is the raw loaded dict holding at least DK.ALL_DATA and DK.ROBOT_GOAL_WORLD
    (a (3,) goal); DK.DEPTH is required for DK.PAST_DEPTH. `horizon`/`past_horizon`
    fall back to AttrKeys.HORIZON / AttrKeys.PAST_HORIZON in `data` when omitted.

    Mirrors the legacy poly_fly.data_io.zarr_io._compute_traj_data exactly,
    including its reference-frame asymmetries.
    """
    all_data = np.asarray(data[DK.ALL_DATA])
    T = all_data.shape[0]

    def base(k):
        start, dim = BASE_CHANNEL_OFFSETS[k]
        return all_data[:, start:start + dim]

    quat = base(DK.SOL_QUAD_QUAT)              # (T, 4) xyzw
    sol_x = base(DK.SOL_X)                      # (T, 9)
    sol_quad_x = base(DK.SOL_QUAD_X)           # (T, 9)
    quad_ang = base(DK.QUAD_ANG)               # (T, 3) body angular velocity
    collective_thrust = base(DK.COLLECTIVE_THRUST)  # (T, 1) sum of motor thrusts
    payload_pos_world = sol_x[:, 0:3]
    payload_vel_world = sol_x[:, 3:6]
    robot_pos_world = sol_quad_x[:, 0:3]
    robot_vel_world = sol_quad_x[:, 3:6]

    # ---- base passthroughs ----
    if key == DK.TIME:
        return base(DK.TIME).reshape(-1)
    if key in (DK.SOL_U, DK.U):
        return base(DK.SOL_U)
    if key == DK.SOL_X:
        return sol_x
    if key == DK.SOL_QUAD_X:
        return sol_quad_x
    if key == DK.SOL_PAYLOAD_RPY:
        return base(DK.SOL_PAYLOAD_RPY)
    if key == DK.QUAD_ANG:
        return base(DK.QUAD_ANG)
    if key == DK.COLLECTIVE_THRUST:
        return base(DK.COLLECTIVE_THRUST)
    if key == DK.OBS_DISTANCES:
        # Zarr stores built before this channel existed have a 33-col ALL_DATA;
        # fall back to zeros so old datasets keep loading.
        start, dim = BASE_CHANNEL_OFFSETS[DK.OBS_DISTANCES]
        if all_data.shape[1] < start + dim:
            warnings.warn(
                f"ALL_DATA has {all_data.shape[1]} cols (< {start + dim}); "
                "no 'obs_distances' channel, filling with zeros."
            )
            return np.zeros((T, dim), dtype=all_data.dtype)
        return base(DK.OBS_DISTANCES)
    if key == DK.ROBOT_QUAT:
        return quat
    if key == DK.PAYLOAD_POS_WORLD:
        return payload_pos_world
    if key == DK.PAYLOAD_VEL_WORLD:
        return payload_vel_world
    if key == DK.ROBOT_POS_WORLD:
        return robot_pos_world
    if key == DK.ROBOT_VEL_WORLD:
        return robot_vel_world

    # ---- rotation matrix: derived from the quaternion (not stored) ----
    if key == DK.ROT_MAT:
        return get_rotation_matrix_from_quat(quat).reshape(T, 6)
    if key == DK.FUTURE_ROT_MAT:
        rot_mat = get_rotation_matrix_from_quat(quat).reshape(T, 6)
        return extract_future_trajectory(_h(data, horizon), rot_mat)

    # ===== body-frame block =====================================================
    # NOTE: assumes get_bodyframe == identity (utils.py get_bodyframe). With the
    # identity no-op every body-frame transform collapses to a plain
    # subtraction/copy. Revisit this whole block when a real yaw frame is restored.
    if key == DK.PAYLOAD_POS_BODY:
        return payload_pos_world - robot_pos_world
    if key == DK.PAYLOAD_VEL_BODY:
        return payload_vel_world
    if key == DK.ROBOT_VEL_BODY:
        return robot_vel_world
    if key == DK.ROBOT_QUAT_BODY:
        # NOT a pure passthrough: with identity get_bodyframe the legacy
        # quaternion_to_bodyframe still round-trips through scipy Rotation, which
        # normalizes and sign-canonicalizes the quaternion. Reproduce exactly.
        # canonicalize_quat then pins w >= 0 HERE, at the source, so consumers
        # (WM dataloader state, D_QUAT below, the diagnostic scripts) no longer
        # each re-apply their own copy of the rule and drift apart.
        return canonicalize_quat(quaternion_to_bodyframe(quat))

    goal3 = np.asarray(data[DK.ROBOT_GOAL_WORLD]).reshape(-1)[:3]
    if key == DK.ROBOT_GOAL_WORLD:
        return np.repeat(goal3[None, :], T, axis=0).astype(all_data.dtype, copy=False)
    if key == DK.ROBOT_GOAL_BODY:
        return goal3[None, :] - robot_pos_world

    # payload_pos_body / payload_vel_body feed the past_payload_* windows below.
    payload_pos_body = payload_pos_world - robot_pos_world
    payload_vel_body = payload_vel_world

    # ---- world-model delta targets ----
    # Plain forward differences of the quantities defined above; no windowing, so
    # these never need `horizon`/`past_horizon`. The body-frame keys collapse to
    # the world frame here because get_bodyframe() is the identity (see the
    # body-frame block above), which keeps every delta in one consistent frame.
    # d_quat is a raw element-wise subtraction of the xyzw quaternion, not a
    # quaternion product -- it is what the decoder's delta head is trained to regress.
    # It differences ROBOT_QUAT_BODY (bodyframe round-trip + w >= 0), i.e. exactly
    # the quantity that lands in the world model's 13-dim state, so that
    # state[t] + delta[t] == state[t+1] holds and predicted deltas can be
    # integrated back into absolute states. Differencing the raw `quat` instead
    # would reintroduce double-cover jumps the state never sees.
    if key == DK.D_POS_QUAD:
        return _fwd_diff(robot_pos_world)
    if key == DK.D_VEL_QUAD:
        return _fwd_diff(robot_vel_world)
    if key == DK.D_POS_PAYLOAD:
        return _fwd_diff(payload_pos_body)
    if key == DK.D_QUAT:
        return _fwd_diff(canonicalize_quat(quaternion_to_bodyframe(quat)))
    if key == DK.D_VEL_PAYLOAD:
        return _fwd_diff(payload_vel_body)

    # ---- future windows ----
    if key == DK.FUTURE_ROBOT_POS_WORLD:
        return extract_future_trajectory(_h(data, horizon), robot_pos_world)
    if key == DK.FUTURE_ROBOT_POS_BODY:
        fw = extract_future_trajectory(_h(data, horizon), robot_pos_world)
        return fw - robot_pos_world[:, None, :]
    if key == DK.FUTURE_PAYLOAD_POS_WORLD:
        return extract_future_trajectory(_h(data, horizon), payload_pos_world)
    if key == DK.FUTURE_PAYLOAD_POS_BODY:
        fw = extract_future_trajectory(_h(data, horizon), payload_pos_world)
        return fw - payload_pos_world[:, None, :]
    if key == DK.FUTURE_ROBOT_VEL_WORLD:
        return extract_future_trajectory(_h(data, horizon), robot_vel_world)
    if key == DK.FUTURE_ROBOT_VEL_BODY:
        fw = extract_future_trajectory(_h(data, horizon), robot_vel_world)
        return fw - robot_vel_world[:, None, :]
    if key == DK.FUTURE_PAYLOAD_VEL_WORLD:
        return extract_future_trajectory(_h(data, horizon), payload_vel_world)
    if key == DK.FUTURE_PAYLOAD_VEL_BODY:
        fw = extract_future_trajectory(_h(data, horizon), payload_vel_world)
        return fw - payload_vel_world[:, None, :]
    if key == DK.FUTURE_QUATERNION:
        return extract_future_trajectory(_h(data, horizon), quat)
    if key == DK.FUTURE_QUATERNION_DELTAS:
        fq = extract_future_trajectory(_h(data, horizon), quat)
        return fq - quat[:, None, :]
    if key == DK.FUTURE_QUATERNION_DELTAS_BODY:
        # Like ROBOT_QUAT_BODY: the *_body quaternion path round-trips through
        # scipy Rotation (sign-canonicalization), so it is NOT just fq - quat.
        fq = extract_future_trajectory(_h(data, horizon), quat)
        fq_body = quaternion_trajectory_to_bodyframe(fq, quat)
        q_body = quaternion_to_bodyframe(quat)
        return extract_relative_quaternion(fq_body, q_body)
    if key == DK.FUTURE_CTBR:
        # Per-step control over the horizon: [collective_thrust, wx, wy, wz] (T,H,4).
        fct = extract_future_trajectory(_h(data, horizon), collective_thrust)  # (T,H,1)
        fqa = extract_future_trajectory(_h(data, horizon), quad_ang)           # (T,H,3)
        return np.concatenate([fct, fqa], axis=-1)

    # ---- past windows ----
    if key == DK.PAST_ROBOT_POS:
        pw = extract_past_trajectory(_ph(data, past_horizon), robot_pos_world)
        return pw - robot_pos_world[:, None, :]
    if key == DK.PAST_ROBOT_VEL:
        # NOTE: kept in world frame (no relative transform), matching legacy.
        return extract_past_trajectory(_ph(data, past_horizon), robot_vel_world)
    if key == DK.PAST_QUATERNION_DELTAS:
        pq = extract_past_trajectory(_ph(data, past_horizon), quat)
        return pq - quat[:, None, :]
    if key == DK.PAST_PAYLOAD_POS:
        pw = extract_past_trajectory(_ph(data, past_horizon), payload_pos_body)
        return pw - payload_pos_body[:, None, :]
    if key == DK.PAST_PAYLOAD_VEL:
        return extract_past_trajectory(_ph(data, past_horizon), payload_vel_body)
    if key == DK.PAST_GOAL:
        goal_body = goal3[None, :] - robot_pos_world
        return extract_past_trajectory(_ph(data, past_horizon), goal_body)
    if key == DK.PAST_DEPTH:
        return extract_past_depth(_ph(data, past_horizon), np.asarray(data[DK.DEPTH]))

    # ---- minor passthroughs ----
    if key == DK.STATE_LIMIT_PROFILE_INT:
        return data[DK.STATE_LIMIT_PROFILE_INT]

    raise KeyError(f"extract_data: unsupported key '{key}'")

def _h(data, horizon):
    if horizon is not None:
        return int(horizon)
    return int(data[AttrKeys.HORIZON])

def _ph(data, past_horizon):
    if past_horizon is not None:
        return int(past_horizon)
    return int(data[AttrKeys.PAST_HORIZON])

# def fit_polynomial(prediction, order=3, dt=0.1):
#     """
#     Fit a polynomial of given order independently to each dimension of a horizon
#     prediction and resample it on the same time grid.

#     Args:
#         prediction: (H, A) array, H time steps, A dimensions.
#         order:      polynomial order (clamped to <= H-1).
#         dt:         timestep spacing used to build the time grid.

#     Returns:
#         (H, A) array of smoothed values.
#     """
#     prediction = np.asarray(prediction)
#     if prediction.ndim != 2:
#         raise ValueError(f"prediction must have shape (H, A), got {prediction.shape}")
#     H, A = prediction.shape
#     if H == 0:
#         return prediction.copy()

#     t = np.arange(H, dtype=float) * dt
#     smoothed = np.zeros_like(prediction, dtype=float)

#     for a in range(A):
#         y = prediction[:, a]
#         k = min(order, H - 1) if H > 1 else 0
#         if H == 1 or k <= 0:
#             smoothed[:, a] = y
#             continue
#         coeffs = np.polyfit(t, y, deg=k)
#         p = np.poly1d(coeffs)
#         smoothed[:, a] = p(t)

#     return smoothed

def clip_goal_xy(goal_body, clip_magnitude):
    """Cap the XY magnitude of a (body-frame) goal vector; Z is left unchanged.

    Shared by the training loader and every inference/rollout path so a run trained
    with a given cap is evaluated with the same one. clip_magnitude None or <= 0 is a
    no-op (returns the goal unchanged). Does not mutate the input in place.
    """
    if clip_magnitude is None or clip_magnitude <= 0:
        return goal_body
    xy = float(np.linalg.norm(goal_body[:2]))
    if xy > clip_magnitude:
        goal_body = goal_body.copy()
        goal_body[:2] = goal_body[:2] / xy * clip_magnitude
    return goal_body


def fit_polynomial(prediction, order=3, dt=0.1, dt_sample=None):
    """
    Fit a polynomial of given order independently to each dimension of a horizon
    prediction and resample it on (potentially) a different time grid.

    Args:
        prediction: (H, A) array, H time steps, A dimensions.
        order:      polynomial order (clamped to <= H-1).
        dt:         timestep spacing used to build the *fitting* time grid.
        dt_sample:  timestep spacing used for *sampling*; if None, uses dt.

    Returns:
        (H, A) array of smoothed values evaluated at t = k * dt_sample.
    """
    prediction = np.asarray(prediction)
    if prediction.ndim != 2:
        raise ValueError(f"prediction must have shape (H, A), got {prediction.shape}")
    H, A = prediction.shape
    if H == 0:
        return prediction.copy()

    if dt_sample is None:
        dt_sample = dt
    if dt_sample <= 0:
        raise ValueError(f"dt_sample must be positive, got {dt_sample}")

    # Time grid for fitting (original spacing)
    t_fit = np.arange(H, dtype=float) * dt
    # Time grid for sampling (possibly different spacing, same number of samples)
    t_sample = np.arange(H, dtype=float) * dt_sample

    smoothed = np.zeros_like(prediction, dtype=float)

    for a in range(A):
        y = prediction[:, a]
        k = min(order, H - 1) if H > 1 else 0
        if H == 1 or k <= 0:
            smoothed[:, a] = y
            continue
        coeffs = np.polyfit(t_fit, y, deg=k)
        p = np.poly1d(coeffs)
        # This is the key line you asked about:
        # evaluate the polynomial on the *sample* grid instead of t_fit.
        smoothed[:, a] = p(t_sample)

    return smoothed