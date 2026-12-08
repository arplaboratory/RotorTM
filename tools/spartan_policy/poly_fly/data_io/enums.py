class GroupNames:
    TRAJS = "trajs"

class DatasetKeys:
    NAME = "name"
    TIME = "time"
    PATH = "path"
    DEPTH_TIME = "depth_time"

    PAYLOAD_POS_WORLD = "payload_pos_world"
    PAYLOAD_POS_BODY = "payload_pos_body"
    PAYLOAD_VEL_BODY = "payload_vel_body"
    PAYLOAD_VEL_WORLD = "payload_vel_world"

    ROBOT_POS_WORLD = "robot_pos_world"
    ROBOT_VEL_WORLD = "robot_vel_world"
    ROBOT_VEL_BODY = "robot_vel_body"
    ROBOT_QUAT = "robot_quat"
    ROBOT_QUAT_BODY = "robot_quat_body"
    U = "u"

    FUTURE_ROBOT_POS_WORLD = "future_robot_pos_world"
    FUTURE_ROBOT_POS_BODY = "future_robot_pos_body"
    FUTURE_PAYLOAD_POS_BODY = "future_payload_pos_body"
    FUTURE_PAYLOAD_POS_WORLD = "future_payload_pos_world"
    FUTURE_QUATERNION = "future_quaternion"
    FUTURE_ROBOT_VEL_BODY = "future_robot_vel_body"
    FUTURE_ROBOT_VEL_WORLD = "future_robot_vel_world"
    FUTURE_PAYLOAD_VEL_BODY = "future_payload_vel_body"
    FUTURE_PAYLOAD_VEL_WORLD = "future_payload_vel_world"
    FUTURE_ROT_MAT = "future_rot_mat"
    FUTURE_QUATERNION_DELTAS = "future_quaternion_deltas"
    FUTURE_QUATERNION_DELTAS_BODY = "future_quaternion_deltas_body"
    # Per-step control over the prediction horizon: [collective_thrust, wx, wy, wz] (T,H,4)
    FUTURE_CTBR = "future_ctbr"

    PAST_ROBOT_POS = "past_robot_pos"
    PAST_ROBOT_VEL = "past_robot_vel"
    PAST_QUATERNION_DELTAS = "past_quaternion_deltas"
    PAST_DEPTH = "past_depth"
    PAST_PAYLOAD_POS = "past_payload_pos"
    PAST_PAYLOAD_VEL = "past_payload_vel"

    ROBOT_GOAL_WORLD = "robot_goal_world"
    ROBOT_GOAL_BODY = "robot_goal_body"

    DEPTH = "depth"
    YAML_FILE = "yaml_file"
    YAML_FILE_NAME = "yaml_file_name"
    SOL_X = "sol_x"
    SOL_U = "sol_u"
    SOL_QUAD_X = "sol_quad_x"
    PARAMS = "params"
    SOL_PAYLOAD_RPY = "sol_payload_rpy"
    SOL_QUAD_QUAT = "sol_quad_quat"
    QUAD_ANG = "quad_ang"                # (T,3) quad body angular velocity (state 16:19)
    COLLECTIVE_THRUST = "collective_thrust"  # (T,1) sum of the 4 motor thrusts (u0)
    OBS_DISTANCES = "obs_distances"      # (T,1) min distance to obstacles along the planner reference
    ROT_MAT = "rot_mat"
    PAST_GOAL = "past_goal"
    STATE_LIMIT_PROFILE_INT = "state_limit_profile_int"

    # World-model delta targets: forward differences x[t+1]-x[t], last row zero.
    # Concatenated in this order into the 16-dim vector the Dreamer decoder's
    # delta head regresses: [0:3] d_pos_quad, [3:6] d_vel_quad,
    # [6:9] d_pos_payload, [9:13] d_quat, [13:16] d_vel_payload.
    D_POS_QUAD = "d_pos_quad"            # (T,3) diff of robot_pos_world
    D_VEL_QUAD = "d_vel_quad"            # (T,3) diff of robot_vel_body
    D_POS_PAYLOAD = "d_pos_payload"      # (T,3) diff of payload_pos_body
    D_QUAT = "d_quat"                    # (T,4) diff of robot_quat (xyzw), raw subtraction
    D_VEL_PAYLOAD = "d_vel_payload"      # (T,3) diff of payload_vel_body

    # Single concatenated (T, D) matrix of base per-timestep channels. All other
    # per-timestep quantities (future_*/past_*/*_body/rot_mat) are derived from it
    # at load time via poly_fly.data_io.utils.extract_data.
    ALL_DATA = "all_data"

class AttrKeys:
    T = "T"
    STEM = "stem"
    YAML_FILE_NAME = "yaml_file_name"
    NUM_TRAJS = "num_trajs"
    CSV_SUBDIRECTORY = "csv_subdirectory"
    CSV_FILEPATH = "csv_filepath"
    HORIZON = "horizon"
    PAST_HORIZON = "past_horizon"