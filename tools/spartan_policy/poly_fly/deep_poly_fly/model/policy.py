from typing import Sequence, Union, Mapping, Any, Dict, Optional
import copy
import math
import torch
from torch import nn, Tensor
import yaml
import torch.nn.functional as F

from poly_fly.deep_poly_fly.model.state_encoder import StateEncoder, get_activation
from poly_fly.deep_poly_fly.model.vae import VanillaVAE

class Policy(nn.Module):
    """
    Policy network that fuses state and depth-image latents to predict a sequence of actions.

    All architecture hyperparameters should be provided via config (see from_config).
    """

    # Action dims [0:POS_DIMS] are FUTURE_ROBOT_POS_BODY(3) + FUTURE_PAYLOAD_POS_BODY(3).
    # This layout holds for both use_rotation_mat settings (only the rotation block after
    # it changes width), so the slice is stable -- see loader.unnormalize_data.
    POS_DIMS = 6

    # Mode-repulsion variants; see mode_diversity_loss for the semantics of each.
    DIVERSITY_MODES = ("all_pairs", "all_pairs_detach_winner", "losers_only")

    # Polynomial-smoothing layout (16-dim quaternion action layout, use_rotation_mat=False):
    # [robot_pos(3), payload_pos(3), quat(4), robot_vel(3), payload_vel(3)]. The 12 smoothed
    # dims (pos + vel) are these action indices; the 4 quaternion dims are predicted per-step
    # and NOT smoothed (matches fit_polynomial in the rollout).
    SMOOTH_ACTION_IDX = (0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15)  # robot_pos, payload_pos, robot_vel, payload_vel
    QUAT_ACTION_IDX = (6, 7, 8, 9)

    # Dynamics-consistency cascade (Phase 5): the head predicts the robot (quad) position curve
    # first, then DERIVES the rest from it through a shared map (a learned flatness map). These
    # split SMOOTH_ACTION_IDX into the flat output (robot_pos) and everything derived from it.
    ROBOT_POS_IDX = (0, 1, 2)                                  # the flat output (quad position)
    REMAINING_SMOOTH_IDX = (3, 4, 5, 10, 11, 12, 13, 14, 15)   # payload_pos, robot_vel, payload_vel

    # Horizon prefix used for the *_early diagnostics -- separation over the steps the
    # controller actually commits to next, as opposed to the full-horizon number which is
    # dominated by the last timesteps.
    EARLY_HORIZON_STEPS = 3
    def __init__(
        self,
        *,
        # State encoder config
        state_dim: int,
        state_latent_dim: int,
        state_hidden_dims: Sequence[int],
        state_activation: Union[str, nn.Module, Dict[str, Any]],
        # Image VAE encoder config
        image_in_channels: int,
        image_latent_dim: int,
        image_hidden_dims: Sequence[int],
        image_latent_mode: str,
        image_input_height: int,
        image_input_width: int,
        # Post-fusion MLP config
        combined_hidden_dims: Sequence[int],
        combined_activation: Union[str, nn.Module, Dict[str, Any]],
        # Output config
        action_dim: int,
        horizon: int,
        n_prediction_modes: int,
        prediction_head_num_linear_layers: int,
        shared_output_head: bool = False,  # NEW: one output decoder for all modes
        polynomial_smoothing: bool = False,  # NEW: predict per-component polynomial coeffs, not free points
        polynomial_degree: int = 6,          # NEW: degree of each per-component polynomial
        dynamics_cascade: bool = False,      # NEW (Phase 5): predict robot_pos, derive the rest
        cascade_pos_latent_dim: int = 64,    # NEW: width of the position->latent bottleneck
        cascade_detach_positions: bool = True,  # NEW: stop-grad positions into Stage-2 (False = coupled)
        cascade_head_layers: int = 1,           # NEW: linear layers in Stage-1/Stage-3 heads (>=2 = MLP)
        ctbr_from_positions: bool = False,      # NEW (Phase 6): derive CTBR from cat[pos_latent, state_latent] (cascade only)
        eps: float,
        ae_loss_factor: float,  # NEW
        use_soft_assignment: bool,  # NEW
        use_rotation_mat: bool,
        kl_loss_factor: float,  # NEW
        ctbr_dim: int,  # NEW: collective thrust + body rates head output dim (4)
        ctbr_hidden_dim: int,  # NEW: reduced hidden dim for the ctbr feature head
        ctbr_head_num_linear_layers: int,  # NEW
        ctbr_loss_factor: float,  # NEW
        diversity_loss_factor: float = 0.0,  # NEW: weight on the mode-repulsion hinge (0 = disabled)
        diversity_delta: float = 0.5,        # NEW: hinge threshold, per-timestep metres
        diversity_mode: str = "all_pairs_detach_winner",  # NEW: see mode_diversity_loss
        prediction_loss_mode_norm: Optional[int] = None,  # NEW: divisor of the WTA trajectory loss (None = n_prediction_modes)
        use_pretrained_depth_ae: bool = False,
        use_memory: bool = False,       # NEW: GRU memory path over a history window
        gru_hidden_dim: int = 512,      # NEW: GRU final hidden size -> feeds heads
        gru_num_layers: int = 1,        # NEW
        history_len: int = 10,          # NEW: sequence length L (bookkeeping; nn.GRU handles any length)
        margin_conditioning: bool = False,   # NEW: condition on the planner obstacle margin
        margin_embed_dim: int = 3,           # NEW: width of the margin embedding ("3 neuron MLP")
        margin_activation: Union[str, nn.Module, Dict[str, Any]] = "relu",  # NEW
    ):
        super().__init__()

        # Validate state encoder config
        if not isinstance(state_dim, int) or state_dim <= 0:
            raise ValueError("state_dim must be a positive int.")
        if not isinstance(state_latent_dim, int) or state_latent_dim <= 0:
            raise ValueError("state_latent_dim must be a positive int.")
        if not isinstance(state_hidden_dims, Sequence) or len(state_hidden_dims) < 1:
            raise ValueError("state_hidden_dims must be a non-empty sequence.")

        # Validate image VAE config
        if not isinstance(image_in_channels, int) or image_in_channels <= 0:
            raise ValueError("image_in_channels must be a positive int.")
        if not isinstance(image_latent_dim, int) or image_latent_dim <= 0:
            raise ValueError("image_latent_dim must be a positive int.")
        if not isinstance(image_hidden_dims, Sequence) or len(image_hidden_dims) < 1:
            raise ValueError("image_hidden_dims must be a non-empty sequence.")
        if image_latent_mode not in ("mu", "sample"):
            raise ValueError("image_latent_mode must be either 'mu' or 'sample'.")
        if not isinstance(image_input_height, int) or not isinstance(image_input_width, int):
            raise ValueError("image_input_height/width must be ints.")

        # Validate post-fusion head config
        if not isinstance(combined_hidden_dims, Sequence) or len(combined_hidden_dims) < 1:
            raise ValueError("combined_hidden_dims must be a non-empty sequence.")
        self.combined_hidden_dims = combined_hidden_dims

        # Validate output config
        if not isinstance(action_dim, int) or action_dim <= 0:
            raise ValueError("action_dim must be a positive int.")
        if not isinstance(horizon, int) or horizon <= 0:
            raise ValueError("horizon must be a positive int.")

        # Validate prediction head config
        if not isinstance(prediction_head_num_linear_layers, int) or prediction_head_num_linear_layers < 1:
            raise ValueError("prediction_head_num_linear_layers must be a positive int (>= 1).")
        assert prediction_head_num_linear_layers > 1, "prediction_head_num_linear_layers must be > 1."

        # Validate shared output head  # NEW
        # When True, all modes decode through ONE Linear(in_dim, horizon*action_dim) instead
        # of one per mode. The per-mode output head carries an input-INDEPENDENT bias
        # (horizon*action_dim params) that can encode a fixed trajectory offset per mode --
        # a "rigid fan" that satisfies the diversity hinge without being scene-conditioned.
        # Sharing removes that degree of freedom: mode differences must come through
        # latent_pred, i.e. through input-conditioned features.
        if not isinstance(shared_output_head, bool):
            raise ValueError("shared_output_head must be a bool.")
        self.shared_output_head = shared_output_head

        # Validate ctbr head config
        if not isinstance(ctbr_dim, int) or ctbr_dim <= 0:
            raise ValueError("ctbr_dim must be a positive int.")
        self.ctbr_dim = ctbr_dim
        if not isinstance(ctbr_hidden_dim, int) or ctbr_hidden_dim <= 0:
            raise ValueError("ctbr_hidden_dim must be a positive int.")
        self.ctbr_hidden_dim = ctbr_hidden_dim
        if not isinstance(ctbr_head_num_linear_layers, int) or ctbr_head_num_linear_layers < 1:
            raise ValueError("ctbr_head_num_linear_layers must be a positive int (>= 1).")
        if not isinstance(ctbr_loss_factor, (float, int)) or float(ctbr_loss_factor) < 0.0:
            raise ValueError("ctbr_loss_factor must be a non-negative float.")
        self.ctbr_loss_factor = float(ctbr_loss_factor)

        # Validate eps weighting for mode losses
        if not isinstance(eps, (float, int)) or not (0.0 <= float(eps) < 0.5):
            raise ValueError("eps must be a float in [0.0, 0.5).")
        self.eps = float(eps)

        # Validate AE loss factor
        if not isinstance(ae_loss_factor, (float, int)) or float(ae_loss_factor) < 0.0:
            raise ValueError("ae_loss_factor must be a non-negative float.")
        self.ae_loss_factor = float(ae_loss_factor)

        # Validate KL loss factor  # NEW
        if not isinstance(kl_loss_factor, (float, int)) or float(kl_loss_factor) < 0.0:
            raise ValueError("kl_loss_factor must be a non-negative float.")
        self.kl_loss_factor = float(kl_loss_factor)  # NEW

        # Validate mode-diversity (repulsion) config  # NEW
        if not isinstance(diversity_loss_factor, (float, int)) or float(diversity_loss_factor) < 0.0:
            raise ValueError("diversity_loss_factor must be a non-negative float.")
        self.diversity_loss_factor = float(diversity_loss_factor)
        if not isinstance(diversity_delta, (float, int)) or float(diversity_delta) < 0.0:
            raise ValueError("diversity_delta must be a non-negative float.")
        self.diversity_delta = float(diversity_delta)
        if diversity_mode not in self.DIVERSITY_MODES:
            raise ValueError(
                f"diversity_mode must be one of {sorted(self.DIVERSITY_MODES)}, got {diversity_mode!r}."
            )
        self.diversity_mode = diversity_mode

        # The winner-take-all trajectory loss counts each sample's winning mode once but is divided by the
        # mode count, so its weight vs the CE / CTBR / AE terms scales as 1/n_prediction_modes. Setting this
        # (e.g. 6 for the 6-mode base) keeps that weight fixed when only the mode count changes (modes ablation).
        if prediction_loss_mode_norm is not None and (
                isinstance(prediction_loss_mode_norm, bool) or not isinstance(prediction_loss_mode_norm, int)
                or prediction_loss_mode_norm <= 0):
            raise ValueError("prediction_loss_mode_norm must be a positive int or None.")
        self.prediction_loss_mode_norm = prediction_loss_mode_norm

        # Validate use_soft_assignment
        if not isinstance(use_soft_assignment, bool):
            raise ValueError("use_soft_assignment must be a bool.")
        self.use_soft_assignment = use_soft_assignment

        if not isinstance(use_rotation_mat, bool):
            raise ValueError("use_rotation_mat must be a bool.")
        self.use_rotation_mat = use_rotation_mat

        if not isinstance(use_pretrained_depth_ae, bool):
            raise ValueError("use_pretrained_depth_ae must be a bool.")
        self.use_pretrained_depth_ae = use_pretrained_depth_ae

        if not isinstance(use_memory, bool):
            raise ValueError("use_memory must be a bool.")
        self.use_memory = use_memory
        if not isinstance(history_len, int) or history_len < 1:
            raise ValueError("history_len must be a positive int (>= 1).")
        self.history_len = history_len
        if self.use_memory:
            if not isinstance(gru_hidden_dim, int) or gru_hidden_dim <= 0:
                raise ValueError("gru_hidden_dim must be a positive int.")
            if not isinstance(gru_num_layers, int) or gru_num_layers < 1:
                raise ValueError("gru_num_layers must be a positive int (>= 1).")
        
        # ---- Margin conditioning (optional, OFF by default) --------------------------
        # The planner obstacle margin (m) arrives as one extra channel appended to the
        # state vector, is embedded by a small MLP, and the embedding replaces it before
        # the state encoder. `state_dim` keeps meaning the PHYSICAL state width (16), so
        # no existing config needs editing and a disabled model is byte-identical to the
        # pre-feature one.
        self.margin_conditioning = bool(margin_conditioning)
        if self.margin_conditioning and (
            not isinstance(margin_embed_dim, int) or isinstance(margin_embed_dim, bool)
            or margin_embed_dim <= 0
        ):
            raise ValueError("margin_embed_dim must be a positive int.")
        self.margin_embed_dim = int(margin_embed_dim) if self.margin_conditioning else 0
        if self.margin_conditioning:
            # Named with a "state_encoder" prefix on purpose: convert_to_tensorrt.py:122
            # de-fuses activations by matching `"state_encoder" in layer.name`, and this
            # ReLU feeds straight into the first encoder Linear -- exactly the TRT 10.3
            # MLP fusion that workaround exists to break.
            self.state_encoder_margin_mlp = nn.Sequential(
                nn.Linear(1, self.margin_embed_dim),
                get_activation(margin_activation),
            )
        # else: deliberately NOT constructed, so the state dict has no extra keys and old
        # checkpoints keep loading with strict=True.

        # Width the caller must supply: physical state + 1 raw margin channel.
        self.physical_state_dim = state_dim
        self.expected_state_input_dim = state_dim + (1 if self.margin_conditioning else 0)

        # Instantiate encoders from params
        self.state_encoder = StateEncoder(
            state_dim=state_dim + self.margin_embed_dim,
            latent_dim=state_latent_dim,
            hidden_dims=state_hidden_dims,
            activation=state_activation,  # resolved inside StateEncoder
        )
        self.image_vae = VanillaVAE(
            in_channels=image_in_channels,
            latent_dim=image_latent_dim,
            hidden_dims=list(image_hidden_dims),
            input_height=image_input_height,
            input_width=image_input_width,
        )
        self._configure_pretrained_depth_ae()

        self.action_dim = action_dim
        self.n_prediction_modes = n_prediction_modes
        self.horizon = horizon
        self.image_latent_mode = image_latent_mode

        self.combined_latent_dim = self.state_encoder.latent_dim + self.image_vae.latent_dim

        # Build post-fusion aggregator: a GRU over the history window (use_memory)
        # or the legacy single-step MLP head. Both produce a (N, in_dim) latent that
        # feeds the identical downstream prediction/ctbr/logit heads (in_dim == 512).
        act = get_activation(combined_activation)
        if self.use_memory:
            self.gru = nn.GRU(
                input_size=self.combined_latent_dim,
                hidden_size=gru_hidden_dim,
                num_layers=gru_num_layers,
                batch_first=True,
            )
            in_dim = gru_hidden_dim
        else:
            mlp_layers = []
            in_dim = self.combined_latent_dim
            for h in combined_hidden_dims:
                if not isinstance(h, int) or h <= 0:
                    raise ValueError("All combined_hidden_dims entries must be positive ints.")
                mlp_layers.append(nn.Linear(in_dim, h))
                mlp_layers.append(copy.deepcopy(act))
                in_dim = h
            self.head = nn.Sequential(*mlp_layers)

        # --- Polynomial-smoothing head config ---------------------------------------------
        # When enabled the trajectory head predicts, per mode, (degree+1) coefficients for each
        # of the 12 smoothed dims (pos+vel) PLUS per-timestep quaternion (H*4), instead of
        # H*action_dim free points. A fixed Vandermonde layer evaluates the polynomials at the
        # known time grid, so the output lies on a smooth degree-d curve. Point-space loss is
        # unchanged; the quaternion is not smoothed (matches fit_polynomial in the rollout).
        if not isinstance(polynomial_smoothing, bool):
            raise ValueError("polynomial_smoothing must be a bool.")
        self.polynomial_smoothing = polynomial_smoothing
        if not isinstance(polynomial_degree, int) or polynomial_degree < 1:
            raise ValueError("polynomial_degree must be a positive int.")
        self.polynomial_degree = int(polynomial_degree)

        if self.polynomial_smoothing:
            if use_rotation_mat:
                raise ValueError("polynomial_smoothing supports the 16-dim quaternion layout only "
                                 "(use_rotation_mat=False).")
            if action_dim != 16:
                raise ValueError(f"polynomial_smoothing expects action_dim=16, got {action_dim}.")
            eff_deg = min(self.polynomial_degree, horizon - 1)  # clamp like fit_polynomial
            ncoef = eff_deg + 1
            self._poly_ncoef = ncoef
            n_smooth = len(self.SMOOTH_ACTION_IDX)  # 12
            self._traj_out_dim = n_smooth * ncoef + horizon * len(self.QUAT_ACTION_IDX)
            # Vandermonde on a normalised grid [0,1] (better-conditioned than t up to 0.9);
            # poly1d convention -> highest power first, so coeff[:, 0] multiplies t^eff_deg.
            t = torch.linspace(0.0, 1.0, horizon)
            V = torch.stack([t ** (eff_deg - k) for k in range(ncoef)], dim=1)  # (H, ncoef)
            self.register_buffer("poly_vander", V, persistent=False)
            self.register_buffer("_smooth_idx", torch.tensor(self.SMOOTH_ACTION_IDX, dtype=torch.long), persistent=False)
            self.register_buffer("_quat_idx", torch.tensor(self.QUAT_ACTION_IDX, dtype=torch.long), persistent=False)
            print(f"[Policy] polynomial_smoothing ON: degree={eff_deg} (requested {self.polynomial_degree}), "
                  f"traj head out_dim={self._traj_out_dim} (dense would be {horizon*action_dim})")
        else:
            self._traj_out_dim = horizon * action_dim

        # --- Dynamics-consistency cascade (Phase 5) -----------------------------------------
        # Predict the robot (quad) position curve, then DERIVE payload_pos / vels / quaternion
        # from it through a map SHARED across modes, so every mode -- not just the WTA winner --
        # is internally consistent. Requires the polynomial head (clean derivatives), the
        # single-step (non-memory) path, and the 16-dim quaternion layout. Replaces the single
        # prediction_output_head with a 3-stage chain; feature/ctbr/logit heads are unchanged.
        if not isinstance(dynamics_cascade, bool):
            raise ValueError("dynamics_cascade must be a bool.")
        self.dynamics_cascade = dynamics_cascade
        if not isinstance(cascade_pos_latent_dim, int) or cascade_pos_latent_dim <= 0:
            raise ValueError("cascade_pos_latent_dim must be a positive int.")
        self.cascade_pos_latent_dim = int(cascade_pos_latent_dim)
        if not isinstance(cascade_detach_positions, bool):
            raise ValueError("cascade_detach_positions must be a bool.")
        self.cascade_detach_positions = cascade_detach_positions
        if not isinstance(cascade_head_layers, int) or cascade_head_layers < 1:
            raise ValueError("cascade_head_layers must be a positive int (>= 1).")
        self.cascade_head_layers = int(cascade_head_layers)
        # Phase 6: derive CTBR from the position latent instead of the detached trajectory
        # feature. Needs the cascade's pos_latent, so it is cascade-only.
        if not isinstance(ctbr_from_positions, bool):
            raise ValueError("ctbr_from_positions must be a bool.")
        self.ctbr_from_positions = ctbr_from_positions
        if self.ctbr_from_positions and not self.dynamics_cascade:
            raise ValueError("ctbr_from_positions requires dynamics_cascade=True (needs pos_latent).")
        if self.dynamics_cascade:
            if not self.polynomial_smoothing:
                raise ValueError("dynamics_cascade requires polynomial_smoothing=True.")
            if action_dim != 16:
                raise ValueError(f"dynamics_cascade expects action_dim=16, got {action_dim}.")
            if use_rotation_mat:
                raise ValueError("dynamics_cascade supports the 16-dim quaternion layout only "
                                 "(use_rotation_mat=False).")
            if self.use_memory:
                raise ValueError("dynamics_cascade requires use_memory=False (single-step head).")
            ncoef = self._poly_ncoef
            n_rp = len(self.ROBOT_POS_IDX)          # 3
            n_rem = len(self.REMAINING_SMOOTH_IDX)  # 9
            n_quat = len(self.QUAT_ACTION_IDX)      # 4
            self._cascade_stage1_out = n_rp * ncoef                        # robot_pos coeffs
            self._cascade_pos_in = horizon * n_rp                          # reconstructed pos points
            self._cascade_stage3_out = n_rem * ncoef + horizon * n_quat    # remaining coeffs + quat
            stage3_in = self.cascade_pos_latent_dim + self.state_encoder.latent_dim
            self.register_buffer("_robot_pos_idx",
                                 torch.tensor(self.ROBOT_POS_IDX, dtype=torch.long), persistent=False)
            self.register_buffer("_remaining_smooth_idx",
                                 torch.tensor(self.REMAINING_SMOOTH_IDX, dtype=torch.long), persistent=False)

            def _mk_mlp(din, dout, hidden, n_layers):
                # n_layers Linear layers ((n_layers-1) hidden + output), activation between.
                # n_layers=1 -> a single Linear (the original behaviour).
                if n_layers <= 1:
                    return nn.Sequential(nn.Linear(din, dout))
                layers = [nn.Linear(din, hidden), copy.deepcopy(act)]
                for _ in range(n_layers - 2):
                    layers += [nn.Linear(hidden, hidden), copy.deepcopy(act)]
                layers.append(nn.Linear(hidden, dout))
                return nn.Sequential(*layers)

            def _mk_pos_coeff():    # Stage 1: latent_pred -> robot_pos poly coeffs
                return _mk_mlp(in_dim, self._cascade_stage1_out, in_dim, self.cascade_head_layers)

            def _mk_pos_encoder():  # Stage 2: reconstructed robot_pos points -> position latent (2-layer)
                return nn.Sequential(
                    nn.Linear(self._cascade_pos_in, self.cascade_pos_latent_dim),
                    copy.deepcopy(act),
                    nn.Linear(self.cascade_pos_latent_dim, self.cascade_pos_latent_dim),
                )

            def _mk_remaining():    # Stage 3: [pos_latent | state_latent] -> remaining coeffs + quat
                return _mk_mlp(stage3_in, self._cascade_stage3_out, stage3_in, self.cascade_head_layers)

            def _mk_ctbr():     # Phase 6: [pos_latent | state_latent] -> horizon * ctbr commands.
                # Same depth/width as the standalone CTBR head (ctbr_head config), only the
                # input width differs (stage3_in vs in_dim).
                layers = []
                cur = stage3_in
                for _ in range(ctbr_head_num_linear_layers):
                    layers += [nn.Linear(cur, self.ctbr_hidden_dim), copy.deepcopy(act)]
                    cur = self.ctbr_hidden_dim
                layers.append(nn.Linear(self.ctbr_hidden_dim, horizon * ctbr_dim))
                return nn.Sequential(*layers)

            if self.shared_output_head:
                self.cascade_pos_coeff_head = _mk_pos_coeff()
                self.cascade_pos_encoder = _mk_pos_encoder()
                self.cascade_remaining_head = _mk_remaining()
                if self.ctbr_from_positions:
                    self.cascade_ctbr_head = _mk_ctbr()
            else:
                self.cascade_pos_coeff_heads = nn.ModuleList(_mk_pos_coeff() for _ in range(self.n_prediction_modes))
                self.cascade_pos_encoders = nn.ModuleList(_mk_pos_encoder() for _ in range(self.n_prediction_modes))
                self.cascade_remaining_heads = nn.ModuleList(_mk_remaining() for _ in range(self.n_prediction_modes))
                if self.ctbr_from_positions:
                    self.cascade_ctbr_heads = nn.ModuleList(_mk_ctbr() for _ in range(self.n_prediction_modes))
            print(f"[Policy] dynamics_cascade ON: stage1(pos)={self._cascade_stage1_out} -> "
                  f"pos_enc({self._cascade_pos_in}->{self.cascade_pos_latent_dim}) + "
                  f"state_latent({self.state_encoder.latent_dim}) -> stage3={self._cascade_stage3_out}; "
                  f"shared={self.shared_output_head}, detach_positions={self.cascade_detach_positions}, "
                  f"head_layers={self.cascade_head_layers}")
            if self.ctbr_from_positions:
                print(f"[Policy] ctbr_from_positions ON: ctbr <- cat[pos_latent, state_latent]"
                      f"({stage3_in}) DETACHED -> {ctbr_head_num_linear_layers+1} Linear -> "
                      f"{horizon*ctbr_dim}; shared={self.shared_output_head}")

        self.prediction_feature_heads = nn.ModuleList()
        if not self.dynamics_cascade:
            if self.shared_output_head:
                # One decoder shared by every mode (see the note in validation above).
                self.prediction_output_head = nn.Sequential(nn.Linear(in_dim, self._traj_out_dim))
            else:
                self.prediction_output_heads = nn.ModuleList()
        self.ctbr_prediction_feature_heads = nn.ModuleList()
        self.ctbr_prediction_output_heads = nn.ModuleList()
        for _ in range(self.n_prediction_modes):
            feature_layers = []
            # (num_layers - 1) hidden linear layers with activation
            for _ in range(prediction_head_num_linear_layers - 1):
                feature_layers.append(nn.Linear(in_dim, in_dim))
                feature_layers.append(copy.deepcopy(act))
            self.prediction_feature_heads.append(nn.Sequential(*feature_layers))

            if not self.dynamics_cascade and not self.shared_output_head:
                output_layers = []
                output_layers.append(nn.Linear(in_dim, self._traj_out_dim))
                self.prediction_output_heads.append(nn.Sequential(*output_layers))

            # ctbr head (per mode): consumes this mode's trajectory feature
            # (latent_pred, detached — see forward) and reduces in_dim -> ctbr_hidden_dim
            # over num_linear_layers, then outputs horizon * ctbr_dim =
            # the [thrust, wx, wy, wz] control sequence.
            # Skipped entirely when ctbr_from_positions: CTBR is then derived inside the
            # cascade from the position latent (cascade_ctbr_head), and these standalone
            # heads would be dead params.
            if not self.ctbr_from_positions:
                ctbr_feature_layers = []
                cur = in_dim
                for _ in range(ctbr_head_num_linear_layers):
                    ctbr_feature_layers.append(nn.Linear(cur, ctbr_hidden_dim))
                    ctbr_feature_layers.append(copy.deepcopy(act))
                    cur = ctbr_hidden_dim
                self.ctbr_prediction_feature_heads.append(nn.Sequential(*ctbr_feature_layers))
                self.ctbr_prediction_output_heads.append(
                    nn.Sequential(nn.Linear(ctbr_hidden_dim, horizon * ctbr_dim))
                )
                
        # TODO Add temperature parameter?
        logit_hidden_dim = 64
        latent_preds_dim = self.n_prediction_modes * in_dim
        self.logit_head = nn.Sequential(
            nn.Linear(latent_preds_dim, logit_hidden_dim),
            nn.ReLU(),
            nn.Linear(logit_hidden_dim, logit_hidden_dim),
            nn.ReLU(),
            nn.Linear(logit_hidden_dim, self.n_prediction_modes),
        )

        self.softmin = nn.Softmin(dim=1)

        # Std of the position action dims, used to express inter-mode distances in metres
        # instead of z-scores. Only the std is needed: the normalization mean cancels in a
        # difference, (x_i*s + m) - (x_j*s + m) == (x_i - x_j)*s.
        #
        # Shape is (horizon, POS_DIMS), NOT (POS_DIMS,) -- the loader normalizes futures
        # per-timestep, so future_stats[key]["std"] is (H, 3) per key. It broadcasts against
        # predicted_traj[..., :POS_DIMS] of shape (N, M, H, POS_DIMS).
        #
        # Non-persistent so it stays out of state_dict and does not break existing checkpoints.
        # Populated from the dataset by set_pos_scale(); defaults to ones (== z-score units).
        self.register_buffer(
            "pos_scale", torch.ones(self.horizon, self.POS_DIMS), persistent=False
        )

    def _configure_pretrained_depth_ae(self) -> None:
        print("use_pretrained_depth_ae: ", self.use_pretrained_depth_ae)
        for param in self.image_vae.parameters():
            param.requires_grad = not self.use_pretrained_depth_ae
        if self.use_pretrained_depth_ae:
            self.image_vae.eval()
        elif self.training:
            self.image_vae.train()

    def train(self, mode: bool = True):
        super().train(mode)
        if self.use_pretrained_depth_ae:
            self.image_vae.eval()
        return self

    def print_info(self) -> None:
        self.image_vae.print_info()
        self.state_encoder.print_info()
        if self.margin_conditioning:
            print(
                f"  margin_conditioning: ON (physical={self.physical_state_dim}, "
                f"embed={self.margin_embed_dim}, "
                f"encoder_in={self.state_encoder.state_dim})"
            )
        else:
            print("  margin_conditioning: OFF")
        print(
            f"Policy: state_dim={self.state_encoder.state_dim}, "
            f"state_latent_dim={self.state_encoder.latent_dim}, "
            f"image_latent_dim={self.image_vae.latent_dim}, "
            f"action_dim={self.action_dim}, "
            f"ctbr_dim={self.ctbr_dim}, "
            f"horizon={self.horizon}, "
            f"n_prediction_modes={self.n_prediction_modes}, "
            f"combined_latent_dim={self.combined_latent_dim}, "
            f"combined_hidden_dims={self.combined_hidden_dims}"
        )
        if getattr(self, "dynamics_cascade", False):
            print(
                f"  dynamics_cascade: ON (shared={self.shared_output_head}, "
                f"pos_latent_dim={self.cascade_pos_latent_dim}, "
                f"detach_positions={self.cascade_detach_positions}, "
                f"head_layers={self.cascade_head_layers}) -- robot_pos predicted, "
                f"payload_pos/vels/quat derived"
            )
            if getattr(self, "ctbr_from_positions", False):
                print(
                    f"  ctbr_from_positions: ON (shared={self.shared_output_head}) -- "
                    f"CTBR derived from cat[pos_latent, state_latent] (detached)"
                )

    @classmethod
    def from_config(cls, cfg: Mapping[str, Any]) -> "Policy":
        """
        Build a Policy from a config dict (see config.yaml for schema).
        """
        pol = cfg["model"]["policy"]
        se = pol["state_encoder"]
        iv = pol["image_vae"]
        head = pol["head"]
        ph = pol.get("prediction_head", {})
        ch = pol.get("ctbr_head", {})
        gru = pol.get("gru", {}) or {}
        return cls(
            state_dim=se["state_dim"],
            state_latent_dim=se["latent_dim"],
            state_hidden_dims=se["hidden_dims"],
            state_activation=se["activation"],
            image_in_channels=iv["in_channels"],
            image_latent_dim=iv["latent_dim"],
            image_hidden_dims=iv["hidden_dims"],
            image_latent_mode=iv.get("latent_mode", "mu"),
            image_input_height=iv["input_height"],
            image_input_width=iv["input_width"],
            combined_hidden_dims=head["hidden_dims"],
            combined_activation=head["activation"],
            action_dim=pol["action_dim"],
            horizon=pol["horizon"],
            n_prediction_modes=pol["n_prediction_modes"],
            prediction_head_num_linear_layers=int(ph["num_linear_layers"]),
            shared_output_head=bool(ph.get("shared_output_head", False)),  # NEW, default False
            polynomial_smoothing=bool((pol.get("polynomial_smoothing", {}) or {}).get("enabled", False)),  # NEW
            polynomial_degree=int((pol.get("polynomial_smoothing", {}) or {}).get("degree", 6)),  # NEW
            dynamics_cascade=bool((pol.get("dynamics_cascade", {}) or {}).get("enabled", False)),  # NEW (Phase 5)
            cascade_pos_latent_dim=int((pol.get("dynamics_cascade", {}) or {}).get("pos_latent_dim", 64)),  # NEW
            cascade_detach_positions=bool((pol.get("dynamics_cascade", {}) or {}).get("detach_positions", True)),  # NEW
            cascade_head_layers=int((pol.get("dynamics_cascade", {}) or {}).get("head_layers", 1)),  # NEW
            ctbr_from_positions=bool((pol.get("dynamics_cascade", {}) or {}).get("ctbr_from_positions", False)),  # NEW (Phase 6)
            # NEW: margin conditioning. `or {}` tolerates an explicit `null`, not just a
            # missing key, so old snapshots and hand-edited configs both resolve to OFF.
            margin_conditioning=bool((pol.get("margin_conditioning", {}) or {}).get("enabled", False)),
            margin_embed_dim=int((pol.get("margin_conditioning", {}) or {}).get("embed_dim", 3)),
            margin_activation=(pol.get("margin_conditioning", {}) or {}).get("activation", "relu"),
            eps=float(pol["eps"]),  # default 0.05
            ae_loss_factor=float(pol["ae_loss_factor"]),  # NEW
            use_soft_assignment=bool(pol["use_soft_assignment"]),  # NEW
            use_rotation_mat=bool(pol["use_rotation_mat"]),
            kl_loss_factor=float(pol.get("kl_loss_factor", 0.0)),  # NEW, default 0.0
            ctbr_dim=int(pol["ctbr_dim"]),  # NEW
            ctbr_hidden_dim=int(ch["hidden_dim"]),  # NEW
            ctbr_head_num_linear_layers=int(ch["num_linear_layers"]),  # NEW
            ctbr_loss_factor=float(pol["ctbr_loss_factor"]),  # NEW
            diversity_loss_factor=float(pol.get("diversity_loss_factor", 0.0)),  # NEW, default 0.0
            diversity_delta=float(pol.get("diversity_delta", 0.5)),  # NEW
            diversity_mode=str(pol.get("diversity_mode", "all_pairs_detach_winner")),  # NEW
            prediction_loss_mode_norm=(None if pol.get("prediction_loss_mode_norm") is None
                                       else int(pol["prediction_loss_mode_norm"])),  # NEW, default None
            use_pretrained_depth_ae=bool(pol["use_pretrained_depth_ae"]),
            use_memory=bool(pol.get("use_memory", False)),  # NEW
            gru_hidden_dim=int(gru.get("hidden_dim", 512)),  # NEW
            gru_num_layers=int(gru.get("num_layers", 1)),  # NEW
            history_len=int(gru.get("history_len", 10)),  # NEW
        )

    def image_encoder(self, depth_images: Tensor) -> Tensor:
        recons, input_x, mu, log_var = self.image_vae(depth_images)
        return recons, input_x, mu, log_var

    def _encode_depth_mu(self, depth_images: Tensor) -> Tensor:
        """Encode depth to its latent mean only (no decode). Respects the frozen-AE flag."""
        if self.use_pretrained_depth_ae:
            with torch.no_grad():
                mu, _log_var = self.image_vae.encode(depth_images)
        else:
            mu, _log_var = self.image_vae.encode(depth_images)
        return mu

    def _apply_margin_conditioning(self, states: Tensor) -> Tensor:
        """Replace the trailing raw-margin channel with its learned embedding.

        Input  (..., physical_state_dim + 1) when enabled, (..., physical_state_dim) when not.
        Output (..., physical_state_dim + margin_embed_dim) / unchanged, respectively.
        """
        got = states.shape[-1]
        if got != self.expected_state_input_dim:
            raise ValueError(
                f"Expected a state vector of width {self.expected_state_input_dim}, got {got}. "
                f"margin_conditioning is "
                f"{'ON' if self.margin_conditioning else 'OFF'} "
                f"(physical state_dim={self.physical_state_dim}"
                + (f", +1 raw margin channel" if self.margin_conditioning else "")
                + "). The dataloader and the policy config must agree on this flag."
            )
        if not self.margin_conditioning:
            return states
        physical = states[..., : self.physical_state_dim]
        margin = states[..., self.physical_state_dim : self.physical_state_dim + 1]
        return torch.cat([physical, self.state_encoder_margin_mlp(margin)], dim=-1)

    def _fuse(self, states: Tensor, depth_images: Tensor):
        """Fuse state + depth into a single (N, in_dim) latent for the heads.

        Returns (combined_latent (N, in_dim), state_latent (N, Ds_latent)). The state latent
        is exposed for the dynamics cascade (Phase 5), which conditions Stage-3 on the current
        state; it is the current-frame state latent (last step when use_memory).

        - use_memory=False: states (N, Ds), depth (N, C, H, W) -> encode -> cat -> MLP head.
        - use_memory=True:  states (N, L, Ds), depth (N, L, C, H, W) -> per-step encode
          (state encoder + depth mu, no decode) -> fuse -> GRU -> final hidden state.
        """
        if self.use_memory:
            N, L = states.shape[0], states.shape[1]
            state_latent = self.state_encoder(states.reshape(N * L, states.shape[-1]))
            state_latent = state_latent.view(N, L, -1)                       # (N, L, Ds_latent)
            depth_mu = self._encode_depth_mu(depth_images.reshape(N * L, *depth_images.shape[2:]))
            depth_latent = depth_mu.view(N, L, -1)                           # (N, L, Dd_latent)
            combined_seq = torch.cat([state_latent, depth_latent], dim=2)    # (N, L, combined)
            out, _h = self.gru(combined_seq)
            return out[:, -1, :], state_latent[:, -1, :]                     # (N, gru_hidden_dim), (N, Ds_latent)
        else:
            state_latent = self.state_encoder(states)
            depth_latent = self._encode_depth_mu(depth_images)
            combined = torch.cat([state_latent, depth_latent], dim=1)
            return self.head(combined), state_latent

    def sample(self, states: Tensor, depth_images: Tensor) -> Tensor:
        """
        Sample a trajectory from the policy.
        """
        return self.forward(states, depth_images)

    def forward(self, states: Tensor, depth_images: Tensor) -> Tensor:
        """
        - use_memory=False: states (N, state_dim), depth_images (N, C, H, W)
        - use_memory=True:  states (N, L, state_dim), depth_images (N, L, C, H, W)
        - returns: (predicted_traj, mode_probs, depth_recons, depth_input,
                    depth_latent, depth_log_var, logits, predicted_ctbr)
        """
        # Margin conditioning: split off the trailing raw-margin channel, embed it, and
        # put the embedding back in its place. Done here, once, so the use_memory and
        # single-step paths in _fuse are both covered by one edit. `reshape` in _fuse
        # copies, so the non-contiguous slice produced here is safe there.
        states = self._apply_margin_conditioning(states)

        # Fused latent (single-step head or GRU over the history window).
        combined_latent, state_latent = self._fuse(states, depth_images)

        # AE-loss bookkeeping on the CURRENT frame only (last step when use_memory),
        # so the depth AE loss/return values are unchanged and only one frame is decoded.
        current_depth = depth_images[:, -1] if self.use_memory else depth_images
        if self.use_pretrained_depth_ae:
            with torch.no_grad():
                depth_recons, depth_input, depth_latent, depth_log_var = self.image_encoder(current_depth)
        else:
            depth_recons, depth_input, depth_latent, depth_log_var = self.image_encoder(current_depth)

        # Mode-specific predictions
        mode_outputs = []
        ctbr_outputs = []
        latent_preds = []
        for j in range(self.n_prediction_modes):
            latent_pred = self.prediction_feature_heads[j](combined_latent)
            latent_preds.append(latent_pred)
            if self.dynamics_cascade:
                traj, cascade_ctbr = self._cascade_decode(latent_pred, state_latent, j)  # (N,H,A), (N,H,4)|None
                mode_outputs.append(traj)
            else:
                # One shared decoder, or this mode's own -- see shared_output_head.
                output_head = (self.prediction_output_head if self.shared_output_head
                               else self.prediction_output_heads[j])
                flat = output_head(latent_pred)  # (N, self._traj_out_dim)
                if self.polynomial_smoothing:
                    mode_outputs.append(self._reconstruct_from_poly(flat))  # (N, H, A)
                else:
                    mode_outputs.append(flat.view(-1, self.horizon, self.action_dim))  # (N, H, A)
                cascade_ctbr = None

            if cascade_ctbr is not None:
                # Phase 6: CTBR derived inside the cascade from this mode's position latent.
                ctbr_outputs.append(cascade_ctbr)  # (N, H, ctbr_dim)
            else:
                # Standalone CTBR head consumes THIS mode's trajectory feature (latent_pred),
                # detached so ctbr-loss gradients do not perturb the trajectory head.
                ctbr_latent = self.ctbr_prediction_feature_heads[j](latent_pred.detach())
                ctbr_flat = self.ctbr_prediction_output_heads[j](ctbr_latent)  # (N, horizon * ctbr_dim)
                ctbr_outputs.append(ctbr_flat.view(-1, self.horizon, self.ctbr_dim))  # (N, H, 4)

        # Stack into (N, n_prediction_modes, H, A)
        predicted_traj = torch.stack(mode_outputs, dim=1)
        # Stack into (N, n_prediction_modes, H, ctbr_dim)
        predicted_ctbr = torch.stack(ctbr_outputs, dim=1)

        # Get logits for each mode from concatenated latent preds
        latent_preds = torch.cat(latent_preds, dim=1)  # (N, n_prediction_modes * latent_dim)
        logits = self.logit_head(latent_preds)  # (N, n_prediction_modes)
        mode_probs = F.softmax(logits, dim=-1)

        return predicted_traj, mode_probs, depth_recons, depth_input, depth_latent, depth_log_var, logits, predicted_ctbr
        
    def loss_function(self, gt_traj: Tensor, predicted_traj: Tensor, mode_probs: Tensor,
        depth_recons, depth_input, image_latent, depth_log_var, logits,
        predicted_ctbr: Tensor, gt_ctbr: Tensor) -> Tensor:
        """
        compute loss function for each mode of the input prediction.
        # predicted_traj: (N, modes, H, A)
        # gt_traj: (N, H, A)
        # mode_probs: (N, modes)
        # predicted_ctbr: (N, modes, H, ctbr_dim)
        # gt_ctbr: (N, H, ctbr_dim)
        Returns a scalar final loss.
        """
        mode_losses = [
            self.mode_loss_function(predicted_traj[:, j, :, :], gt_traj)  # (N,)
            for j in range(predicted_traj.size(1))
        ]
        losses = torch.stack(mode_losses, dim=1)  # (N, modes)
        assert losses.shape == mode_probs.shape 

        distances = [
            self.traj_distance_metric(predicted_traj[:, j, :, :], gt_traj)  # (N,)
            for j in range(predicted_traj.size(1))
        ]
        distances = torch.stack(distances, dim=1)  # (N, modes)
        assert distances.shape == mode_probs.shape 

        closest_indices = torch.argmin(distances, dim=1)  # (N,)

        if not self.use_soft_assignment:
            prediction_loss = torch.tensor(0.0, device=predicted_traj.device, dtype=losses.dtype)
            for j in range(predicted_traj.size(1)):
                mask = (closest_indices == j).float()
                if self.n_prediction_modes == 1:
                    prediction_loss += (losses[:, j] * mask).mean()
                else:
                    prediction_loss += (losses[:, j] * mask * (1 - self.eps) + losses[:, j] * (1 - mask) * self.eps/(self.n_prediction_modes - 1)).mean()
        else:
            distance_logits = self.softmin(distances)  # (N, modes)
            prediction_loss = torch.tensor(0.0, device=predicted_traj.device, dtype=losses.dtype)
            for j in range(predicted_traj.size(1)):
                if self.n_prediction_modes == 1:
                    prediction_loss += (losses[:, j] * distance_logits[:, j]).mean()
                else:
                    prediction_loss += (losses[:, j] * distance_logits[:, j] * (1 - self.eps) + 
                        losses[:, j] * (1 - distance_logits[:, j]) * self.eps/(self.n_prediction_modes - 1)).mean()
                
        prediction_loss = prediction_loss / (self.prediction_loss_mode_norm or predicted_traj.size(1))        
        prediction_loss *= 2000.0

        # Negative log-likelihood of the closest trajectory
        # prob_loss = 0.0
        # for i in range(predicted_traj.size(0)):
        #     prob_loss += -torch.log(mode_probs[i, closest_indices[i]] + 1e-6)
        # prob_loss = prob_loss / predicted_traj.size(0)
        prob_loss = torch.nn.functional.cross_entropy(logits, closest_indices)  # mean NLL
        final_loss = prediction_loss + 1.0 * prob_loss

        # ctbr loss: supervise the ctbr head on the SAME winner-take-all mode chosen
        # for the trajectory. Gather that mode's predicted ctbr and MSE against GT.
        N = predicted_ctbr.size(0)
        selected_ctbr = predicted_ctbr[torch.arange(N, device=predicted_ctbr.device), closest_indices]  # (N,H,ctbr_dim)
        ctbr_loss = F.mse_loss(selected_ctbr, gt_ctbr)
        scaled_ctbr_loss = self.ctbr_loss_factor * ctbr_loss
        final_loss += scaled_ctbr_loss

        # KL divergence term over mode logits (mixture usage)  # NEW
        kl_loss = self.kl_divergence_loss(logits)  # scalar
        scaled_kl_loss = self.kl_loss_factor * kl_loss
        final_loss += scaled_kl_loss

        # Mode-diversity repulsion between the predicted trajectories themselves.  # NEW
        # Note the KL term above only constrains the mode-usage categorical: a policy can
        # satisfy it with uniform logits while every head emits an identical path. This is
        # the term that penalizes the trajectories for being geometrically identical.
        # Skipped entirely at factor 0.0 so the default config is a provable no-op.
        if self.diversity_loss_factor > 0.0:
            diversity_loss = self.mode_diversity_loss(predicted_traj, closest_indices)
            scaled_diversity_loss = self.diversity_loss_factor * diversity_loss
            final_loss = final_loss + scaled_diversity_loss
        else:
            diversity_loss = predicted_traj.new_zeros(())
            scaled_diversity_loss = predicted_traj.new_zeros(())

        # Get autoencoder loss for depth images
        ae_loss = self.image_vae.loss_function(depth_recons, depth_input, image_latent, depth_log_var)
        scaled_ae_loss = self.ae_loss_factor * ae_loss['loss']
        final_loss += scaled_ae_loss
        
        out = {
            "loss": final_loss,
            "recon_loss": ae_loss['recon_loss'],
            "kld_loss": ae_loss['kld_loss'],
            "scaled_ae_loss": scaled_ae_loss,
            "prediction_loss": prediction_loss,
            "prob_loss": prob_loss,
            "kl_loss": kl_loss,               # NEW: raw KL over logits
            "scaled_kl_loss": scaled_kl_loss, # NEW: weighted KL contribution
            "ctbr_loss": ctbr_loss,               # NEW: raw ctbr MSE on selected mode
            "scaled_ctbr_loss": scaled_ctbr_loss, # NEW: weighted ctbr contribution
            "diversity_loss": diversity_loss,               # NEW: raw hinge violation, metres
            "scaled_diversity_loss": scaled_diversity_loss, # NEW: weighted contribution
        }
        # NEW: collapse diagnostics (no-grad, always computed so the baseline is measurable
        # even with diversity_loss_factor == 0.0).
        out.update(self.mode_diversity_metrics(predicted_traj, closest_indices))
        return out

    def traj_distance_metric(self, traj1: Tensor, traj2: Tensor) -> Tensor:
        """
        Compute a distance between two trajectories over the first 7 horizon steps.
        traj1: (N, H, A)
        traj2: (N, H, A)
        Returns: (N,)
        """
        assert traj1.shape == traj2.shape, "traj1 and traj2 must have the same shape"
        traj1 = traj1[:, :10, :]
        traj2 = traj2[:, :10, :]
        N, H, A = traj1.shape
        assert H == 10
        
        h_weight = torch.ones((H)).to(traj1.device)

        diff = traj1 - traj2                      # (N, H, A)
        se_t = diff.pow(2).mean(dim=2)            # (N, H)  MSE over actions at each timestep
        return (se_t * h_weight).mean(dim=1)     # (N,)    weighted mean over H

    def mode_loss_function(self, pos: Tensor, future_pos: Tensor) -> Tensor:
        """
        Compute MSE loss between a single predicted trajectory and ground truth future positions
        over the first 7 horizon steps.
        pos: (N, H, A)
        future_pos: (N, H, A)
        Returns: (N,)
        """
        pos = pos[:, :10, :]
        future_pos = future_pos[:, :10, :]
        N, H, A = pos.shape

        h_weight = torch.full((H,), 0.1).to(pos.device)

        use_weights = False
        action_weights = torch.ones((A)).to(pos.device)
        action_weights[10:16] = 0  # quad and payload vels

        diff = pos - future_pos  # (N, H, A)
        if use_weights:
            diff = diff * action_weights.view(1, 1, -1)
        se_t = diff.pow(2).mean(dim=2)  # (N, H)  MSE over actions at each timestep
        return (se_t * h_weight).mean(dim=1)

    def kl_divergence_loss(self, logits):
        log_mode_probs = F.log_softmax(logits, dim=-1)          # (N, modes)
        mode_probs     = log_mode_probs.exp()                   # (N, modes)

        # Uniform prior over modes
        uniform = torch.full_like(mode_probs, 1.0 / self.n_prediction_modes)

        # KL(uniform || p) = sum q * (log q - log p)
        kl_to_uniform = F.kl_div(
            log_mode_probs,        # input: log p
            uniform,               # target: q
            reduction='batchmean'  # average over batch
        )

        return kl_to_uniform

    def set_pos_scale(self, std) -> None:
        """
        Set the per-dim std used to express inter-mode distances in metres.

        `std` must have shape (horizon, POS_DIMS) -- the loader normalizes futures
        per-timestep, so each key's std is (H, 3) and the two position keys concatenate
        along the LAST axis to (H, 6). Order must match how the loader concatenates futures:
        [FUTURE_ROBOT_POS_*(3), FUTURE_PAYLOAD_POS_*(3)]. See
        DepthAndStateDataset.unnormalize_data.
        """
        s = torch.as_tensor(std, dtype=torch.float32)
        expected = (self.horizon, self.POS_DIMS)
        if tuple(s.shape) != expected:
            raise ValueError(
                f"pos_scale expects shape {expected} (per-timestep std of robot+payload "
                f"position), got {tuple(s.shape)}."
            )
        if not torch.isfinite(s).all() or bool((s <= 0).any()):
            raise ValueError(f"pos_scale must be finite and strictly positive; got min {float(s.min())}.")
        self.pos_scale = s.to(self.pos_scale.device)

    def _cascade_decode(self, latent_pred: Tensor, state_latent: Tensor, mode_idx: int):
        """Dynamics-consistency cascade (Phase 5). Predict the robot (quad) position curve
        from this mode's latent, then DERIVE the rest from it:

          Stage 1: latent_pred -> robot_pos poly coeffs -> robot_pos points (via poly_vander)
          Stage 2: robot_pos points (DETACHED) -> position latent
          Stage 3: [pos_latent | state_latent] -> payload_pos/vels coeffs + per-step quaternion

        The copy of robot_pos written into the trajectory is NOT detached (the position loss
        trains Stage 1); the copy feeding Stage 2 IS detached, so Stage-3 losses cannot perturb
        the positions -- 'position is the flat output', the rest is fit to it. Only reached when
        dynamics_cascade is enabled (which requires polynomial_smoothing).

        Returns (traj (N, H, A), ctbr). When ctbr_from_positions (Phase 6) is enabled, ctbr is
        (N, H, ctbr_dim) derived from cat[pos_latent, state_latent] DETACHED so the large
        ctbr loss cannot perturb the trajectory/state representations; otherwise ctbr is None
        and the caller uses the standalone CTBR head.
        """
        N = latent_pred.shape[0]
        ncoef = self._poly_ncoef
        if self.shared_output_head:
            pos_head, pos_enc, rem_head = (self.cascade_pos_coeff_head,
                                           self.cascade_pos_encoder,
                                           self.cascade_remaining_head)
        else:
            pos_head, pos_enc, rem_head = (self.cascade_pos_coeff_heads[mode_idx],
                                           self.cascade_pos_encoders[mode_idx],
                                           self.cascade_remaining_heads[mode_idx])

        # Stage 1: robot_pos coefficients -> smooth robot_pos points
        pos_coeffs = pos_head(latent_pred).reshape(N, self._robot_pos_idx.numel(), ncoef)  # (N, 3, ncoef)
        robot_pos = torch.einsum("ncd,hd->nhc", pos_coeffs, self.poly_vander)              # (N, H, 3)

        # Stage 2: positions -> position latent, concat with the current-state latent.
        # Detached by default (positions trained by their own loss only); when coupled
        # (cascade_detach_positions=False) Stage-3 losses also help shape the positions.
        pos_for_enc = robot_pos.detach() if self.cascade_detach_positions else robot_pos
        pos_latent = pos_enc(pos_for_enc.reshape(N, self._cascade_pos_in))                 # (N, pos_latent_dim)
        rem_in = torch.cat([pos_latent, state_latent], dim=-1)                             # (N, pos_latent+Ds)

        # Stage 3: remaining smoothed coefficients + per-step quaternion
        rem = rem_head(rem_in)                                                             # (N, stage3_out)
        n_rem = self._remaining_smooth_idx.numel()
        rem_coeffs = rem[:, : n_rem * ncoef].reshape(N, n_rem, ncoef)                      # (N, 9, ncoef)
        quat = rem[:, n_rem * ncoef :].reshape(N, self.horizon, self._quat_idx.numel())    # (N, H, 4)
        rem_pts = torch.einsum("ncd,hd->nhc", rem_coeffs, self.poly_vander)                # (N, H, 9)

        # Assemble (N, H, A) in the canonical action-index order
        traj = latent_pred.new_zeros(N, self.horizon, self.action_dim)
        traj[:, :, self._robot_pos_idx] = robot_pos
        traj[:, :, self._remaining_smooth_idx] = rem_pts
        traj[:, :, self._quat_idx] = quat

        # Phase 6: CTBR derived from the (detached) position latent + current-state latent,
        # so each mode's control is consistent with that mode's positions via one shared map.
        ctbr = None
        if self.ctbr_from_positions:
            ctbr_head = (self.cascade_ctbr_head if self.shared_output_head
                         else self.cascade_ctbr_heads[mode_idx])
            ctbr_in = torch.cat([pos_latent, state_latent], dim=-1).detach()               # (N, pos_latent+Ds)
            ctbr = ctbr_head(ctbr_in).reshape(N, self.horizon, self.ctbr_dim)              # (N, H, ctbr_dim)
        return traj, ctbr

    def _reconstruct_from_poly(self, flat: Tensor) -> Tensor:
        """
        Turn a flat polynomial-coefficient + quaternion vector into an (N, H, action_dim)
        trajectory. flat is (N, self._traj_out_dim): the first 12*ncoef entries are the
        per-component coefficients (poly1d convention, highest power first), the rest are the
        per-timestep quaternion (H*4). The Vandermonde eval is a fixed linear map, so gradients
        flow to the coefficient head. Only reached when polynomial_smoothing is enabled.
        """
        N = flat.shape[0]
        ncoef = self._poly_ncoef
        n_smooth = self._smooth_idx.numel()          # 12
        coeffs = flat[:, : n_smooth * ncoef].reshape(N, n_smooth, ncoef)     # (N, 12, ncoef)
        quat = flat[:, n_smooth * ncoef :].reshape(N, self.horizon, self._quat_idx.numel())  # (N, H, 4)
        # smoothed[n, h, c] = sum_d coeffs[n, c, d] * V[h, d]
        smoothed = torch.einsum("ncd,hd->nhc", coeffs, self.poly_vander)     # (N, H, 12)
        traj = flat.new_zeros(N, self.horizon, self.action_dim)
        traj[:, :, self._smooth_idx] = smoothed
        traj[:, :, self._quat_idx] = quat
        return traj

    def _mode_pair_distances(self, predicted_traj: Tensor, detach_winner_idx=None, n_steps=None):
        """
        Distance between every unordered pair of modes, in metres per timestep.

        predicted_traj    : (N, M, H, A) normalized model output
        detach_winner_idx : (N,) or None. When given, the winning mode contributes to the
                            distances but receives no gradient (it becomes a frozen anchor).
        n_steps           : restrict to the first n_steps of the horizon. Used for the
                            early-horizon diagnostic; None means the whole horizon.

        Returns (d, iu) where d is (N, P) and iu is (2, P), P = M*(M-1)/2.
        """
        if n_steps is not None:
            if not (0 < n_steps <= predicted_traj.shape[2]):
                raise ValueError(
                    f"n_steps must be in (0, {predicted_traj.shape[2]}], got {n_steps}."
                )
            predicted_traj = predicted_traj[:, :, :n_steps, :]
        N, M, H, A = predicted_traj.shape
        dev = predicted_traj.device
        # Holds for both use_rotation_mat layouts (action_dim 16 or 22): only the rotation
        # block after the positions changes width. Assert rather than assume.
        if A < self.POS_DIMS:
            raise ValueError(
                f"action_dim {A} < POS_DIMS {self.POS_DIMS}; cannot slice position dims."
            )

        # Only the std is needed -- the normalization mean cancels in a difference.
        # pos_scale is (horizon, POS_DIMS) and must be sliced to match a truncated horizon,
        # otherwise (N,M,n_steps,6) * (horizon,6) fails to broadcast.
        scale = self.pos_scale[:H] if H != self.pos_scale.shape[0] else self.pos_scale
        pos = predicted_traj[..., : self.POS_DIMS] * scale
        z = pos.reshape(N, M, H * self.POS_DIMS)

        if detach_winner_idx is not None:
            w = F.one_hot(detach_winner_idx, M).unsqueeze(-1).to(z.dtype)  # (N, M, 1)
            z = z * (1 - w) + z.detach() * w

        iu = torch.triu_indices(M, M, offset=1, device=dev)  # (2, P)
        diff = z[:, iu[0], :] - z[:, iu[1], :]               # (N, P, H*POS_DIMS)
        # The +1e-12 keeps the sqrt gradient finite at exactly-coincident modes, which is
        # precisely the collapsed state this loss exists to escape. d(sqrt(s+e))/dx =
        # diff/sqrt(s+e) is bounded by 1, so this does not blow up near zero either.
        d = torch.sqrt(diff.pow(2).sum(-1) + 1e-12) / math.sqrt(H)
        return d, iu

    def mode_diversity_loss(self, predicted_traj: Tensor, closest_indices: Tensor, mode=None) -> Tensor:
        """
        Hinge repulsion between predicted modes. Zero gradient once a pair is at least
        `diversity_delta` metres apart -- the free_nats trick with the sign flipped, since
        diversity is maximized where a KL floor is minimized.

        predicted_traj  : (N, M, H, A) normalized model output
        closest_indices : (N,) per-sample winner-take-all mode index
        mode:
          "all_pairs"               all pairs; every mode takes gradient, winner included.
          "all_pairs_detach_winner" all pairs, but the winner is a frozen anchor that the
                                    other modes are pushed off of (default).
          "losers_only"             only loser-loser pairs; the winner is ignored entirely.

        Returns a scalar: mean hinge violation in metres.
        """
        mode = self.diversity_mode if mode is None else mode
        if mode not in self.DIVERSITY_MODES:
            raise ValueError(
                f"diversity_mode must be one of {sorted(self.DIVERSITY_MODES)}, got {mode!r}."
            )

        N, M = predicted_traj.shape[0], predicted_traj.shape[1]
        if M < 2:
            # Only reached when diversity_loss_factor > 0, so this is a config error, not a
            # degraded mode: repulsion between fewer than two modes is meaningless.
            raise ValueError(
                f"mode_diversity_loss requires n_prediction_modes >= 2, got {M}. "
                f"Set diversity_loss_factor to 0.0 for single-mode training."
            )

        detach_idx = closest_indices if mode == "all_pairs_detach_winner" else None
        d, iu = self._mode_pair_distances(predicted_traj, detach_winner_idx=detach_idx)

        viol = F.relu(self.diversity_delta - d)  # (N, P); 0 once d >= delta

        if mode == "losers_only":
            # Drop every pair touching the winner.
            w = closest_indices.view(N, 1)
            pair_ok = (iu[0].view(1, -1) != w) & (iu[1].view(1, -1) != w)  # (N, P)
            return (viol * pair_ok).sum() / pair_ok.sum().clamp(min=1)

        return viol.mean()

    @torch.no_grad()
    def mode_diversity_metrics(self, predicted_traj: Tensor, closest_indices: Tensor) -> Dict[str, float]:
        """
        Diagnostics for mode collapse. Distances in metres per timestep; entropy in nats
        (log(n_prediction_modes) is uniform usage, 0.0 means one head wins everything).
        """
        M = predicted_traj.shape[1]
        if M < 2:
            # NaN, not 0.0: with fewer than two modes there are no pairs, and a 0.0 here
            # would read as "fully collapsed" in the logs -- the opposite of undefined.
            nan = float("nan")
            # Same keys as the M >= 2 path: train.py accumulates every key each batch.
            return {"mode_pairwise_mean_m": nan, "mode_pairwise_min_m": nan,
                    "mode_usage_entropy": nan,
                    "mode_pairwise_mean_m_early": nan, "mode_pairwise_min_m_early": nan}

        d, _ = self._mode_pair_distances(predicted_traj)  # (N, P)

        counts = torch.bincount(closest_indices, minlength=M).to(predicted_traj.dtype)
        p = counts / counts.sum().clamp(min=1)
        entropy = -(p * torch.log(p.clamp(min=1e-12))).sum()

        out = {
            "mode_pairwise_mean_m": float(d.mean()),
            # per-sample closest pair, averaged over the batch -- the quantity collapse
            # drives to zero, and the one to watch in the sweep.
            "mode_pairwise_min_m": float(d.min(dim=1).values.mean()),
            "mode_usage_entropy": float(entropy),
        }

        # Early-horizon separation. The full-horizon numbers above are dominated by the last
        # timesteps: position std grows ~10x from t=0 to t=9, and distances square that, so
        # t=9 contributes ~100x more than t=0. Modes could therefore look "diverse" while
        # being near-identical for the first few steps -- useless for a downstream selector
        # that has to commit to an action now. This tracks whether divergence is actionable.
        n_early = min(self.EARLY_HORIZON_STEPS, predicted_traj.shape[2])
        d_early, _ = self._mode_pair_distances(predicted_traj, n_steps=n_early)
        out["mode_pairwise_mean_m_early"] = float(d_early.mean())
        out["mode_pairwise_min_m_early"] = float(d_early.min(dim=1).values.mean())
        return out

    @staticmethod
    def select_mode(last_traj, traj):
        """
        Select the mode whose trajectory is closest (MSE over time & actions) to last_traj.

        Args:
            last_traj: (H, A) or (1, H, A) tensor – reference trajectory (e.g., previous chosen traj).
            traj:      (modes, H, A) tensor – candidate trajectories for each mode.

        Returns:
            best_mode_idx: int – index of the selected mode.
            best_traj:     (H, A) tensor – trajectory of the selected mode.
        """
        # Ensure shapes are (1, H, A) and (modes, H, A)
        if last_traj.dim() == 2:
            last_traj = last_traj.unsqueeze(0)  # (1, H, A)
        elif last_traj.dim() != 3 or last_traj.size(0) != 1:
            raise ValueError("last_traj must have shape (H, A) or (1, H, A)")

        if traj.dim() != 3:
            raise ValueError("traj must have shape (modes, H, A)")

        # Compute per‑mode MSE distance to last_traj
        # diff: (modes, H, A)
        diff = traj - last_traj  # broadcast last_traj over modes
        se_t = diff.pow(2).mean(dim=2)      # (modes, H)  MSE over actions at each timestep
        distances = se_t.mean(dim=1)        # (modes,)    mean over horizon

        # Pick closest mode
        best_mode_idx = torch.argmin(distances).item()
        best_traj = traj[best_mode_idx]     # (H, A)

        return best_mode_idx, best_traj

def build_policy_from_config(cfg: Mapping[str, Any]) -> Policy:
    """
    Convenience function to build a Policy from an already-loaded config dict.
    """
    return Policy.from_config(cfg)


def make_optimizer_from_config(model: nn.Module, cfg: Mapping[str, Any]) -> torch.optim.Optimizer:
    """
    Build optimizer from training config.
    """
    train_cfg = cfg.get("training", {})
    opt_name = str(train_cfg.get("optimizer", "adam")).lower()
    lr = float(train_cfg.get("learning_rate", 3e-4))
    wd = float(train_cfg.get("weight_decay", 0.0))

    if opt_name == "adam":
        return torch.optim.Adam(model.parameters(), lr=lr, weight_decay=wd)
    if opt_name == "adamw":
        return torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=wd)
    if opt_name == "sgd":
        momentum = float(train_cfg.get("momentum", 0.9))
        nesterov = bool(train_cfg.get("nesterov", True))
        return torch.optim.SGD(model.parameters(), lr=lr, weight_decay=wd, momentum=momentum, nesterov=nesterov)
    raise ValueError(f"Unsupported optimizer: {opt_name}")

def load_model_from_checkpoint(path_chkpt, cfg: Mapping[str, Any], device):
    """
    Load a Policy from a checkpoint saved as:
      torch.save({"model_state": model.state_dict(), "epochs": ...}, path_chkpt)

    The policy architecture is built from the provided already-loaded config dict.
    """
    ckpt = torch.load(path_chkpt, map_location=device, weights_only=True)
    if not isinstance(ckpt, dict) or "model_state" not in ckpt:
        raise ValueError("Checkpoint must be a dict with key 'model_state'.")

    model = Policy.from_config(cfg)

    state_dict = ckpt["model_state"]
    if any(k.startswith("module.") for k in state_dict.keys()):
        state_dict = {k[len("module."):]: v for k, v in state_dict.items()}

    try:
        model.load_state_dict(state_dict, strict=True)
    except Exception as e:
        # A shared_output_head mismatch must be fatal. The parameter names differ
        # ("prediction_output_head.*" vs "prediction_output_heads.j.*"), so strict=False
        # would load everything else and leave the output decoder RANDOMLY INITIALISED --
        # a model that loads without error and predicts garbage. The trailing dot matters:
        # "prediction_output_heads.0..." does not match "prediction_output_head.".
        # A dynamics_cascade mismatch must also be fatal: the cascade replaces the output head
        # with cascade_* params, so strict=False would leave whole heads randomly initialised.
        # Checked first -- a cascade checkpoint has no "prediction_output_head." key, so the
        # shared check below would otherwise fire with a misleading message.
        # A margin_conditioning mismatch must be checked FIRST and by SHAPE. It changes
        # the width of state_encoder.net.0.weight, and load_state_dict(strict=False) does
        # NOT tolerate a size mismatch -- so with cascade/ctbr/shared all matching, a
        # margin-only mismatch would otherwise fall through every guard below and surface
        # as an opaque PyTorch RuntimeError. Comparing the shape (not just key presence)
        # also catches an embed_dim change, not merely on/off.
        _w = state_dict.get("state_encoder.net.0.weight")
        if _w is not None and _w.ndim == 2:
            ckpt_in = int(_w.shape[1])
            model_in = int(model.state_encoder.state_dim)
            if ckpt_in != model_in:
                _embed = int(getattr(model, "margin_embed_dim", 0))
                _phys = int(getattr(model, "physical_state_dim", model_in))
                raise ValueError(
                    f"Checkpoint/config mismatch: the checkpoint's state encoder takes "
                    f"{ckpt_in} inputs, but this config builds one taking {model_in}. This "
                    f"config has margin_conditioning="
                    f"{bool(getattr(model, 'margin_conditioning', False))}"
                    + (f" (physical={_phys} + embed={_embed})" if _embed else "")
                    + f". Set model.policy.margin_conditioning.enabled to match the "
                    f"checkpoint (and check embed_dim) to load it."
                ) from e

        ckpt_cascade = any(k.startswith("cascade_") for k in state_dict)
        model_cascade = bool(getattr(model, "dynamics_cascade", False))
        if ckpt_cascade != model_cascade:
            raise ValueError(
                f"Checkpoint/config mismatch: checkpoint was trained with "
                f"dynamics_cascade={ckpt_cascade}, but this config specifies {model_cascade}. "
                f"These architectures are not interchangeable -- loading anyway would silently "
                f"leave heads randomly initialised. Set "
                f"model.policy.dynamics_cascade.enabled={ckpt_cascade} to load it."
            ) from e

        # A ctbr_from_positions mismatch must also be fatal (Phase 6). The derived-CTBR head
        # ("cascade_ctbr_head*") replaces the standalone per-mode CTBR heads
        # ("ctbr_prediction_*_heads.*"), so strict=False would leave one of them randomly
        # initialised. Both configs may have dynamics_cascade=True, so the cascade guard above
        # does not catch this.
        ckpt_ctbr_pos = any(k.startswith("cascade_ctbr_head") for k in state_dict)
        model_ctbr_pos = bool(getattr(model, "ctbr_from_positions", False))
        if ckpt_ctbr_pos != model_ctbr_pos:
            raise ValueError(
                f"Checkpoint/config mismatch: checkpoint was trained with "
                f"ctbr_from_positions={ckpt_ctbr_pos}, but this config specifies "
                f"{model_ctbr_pos}. These architectures are not interchangeable -- loading "
                f"anyway would silently leave a CTBR head randomly initialised. Set "
                f"model.policy.dynamics_cascade.ctbr_from_positions={ckpt_ctbr_pos} to load it."
            ) from e

        ckpt_shared = any(k.startswith("prediction_output_head.") for k in state_dict)
        model_shared = bool(getattr(model, "shared_output_head", False))
        if ckpt_shared != model_shared:
            raise ValueError(
                f"Checkpoint/config mismatch: checkpoint was trained with "
                f"shared_output_head={ckpt_shared}, but this config specifies "
                f"{model_shared}. These architectures are not interchangeable -- loading "
                f"anyway would silently leave the output head randomly initialised. Set "
                f"model.policy.prediction_head.shared_output_head={ckpt_shared} to load it."
            ) from e
        print("\n\n\nWarning: failed to load state_dict with strict=True, trying strict=False\n\n\n")
        model.load_state_dict(state_dict, strict=False)

    model.to(device)
    model.eval()
    return model

def test_load_checkpoint():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = load_model_from_checkpoint(
        "/home/mrunal/Documents/poly_fly/data/zarr/models/forests/policy.pth",
        "/home/mrunal/Documents/poly_fly/src/poly_fly/deep_poly_fly/model/config.yaml",
        device,
    )
    model.print_info()

if __name__ == "__main__":
    test_load_checkpoint()

    raise Exception("Exit after test_load_checkpoint")
    # Simple test
    import numpy as np
    with open("config.yaml", "r") as _f:
        cfg = yaml.safe_load(_f)
    policy = Policy.from_config(cfg)
    policy.print_info()

    N = 4
    C = cfg["model"]["policy"]["image_vae"]["in_channels"]
    H = cfg["model"]["policy"]["image_vae"]["input_height"]
    W = cfg["model"]["policy"]["image_vae"]["input_width"]
    state_dim = cfg["model"]["policy"]["state_encoder"]["state_dim"]
    action_dim = cfg["model"]["policy"]["action_dim"]
    ctbr_dim = cfg["model"]["policy"]["ctbr_dim"]
    horizon = cfg["model"]["policy"]["horizon"]
    modes = cfg["model"]["policy"]["n_prediction_modes"]

    if policy.use_memory:
        L = policy.history_len
        states = torch.from_numpy(np.random.randn(N, L, state_dim).astype(np.float32))
        depth_images = torch.from_numpy(np.random.randn(N, L, C, H, W).astype(np.float32))
    else:
        states = torch.from_numpy(np.random.randn(N, state_dim).astype(np.float32))
        depth_images = torch.from_numpy(np.random.randn(N, C, H, W).astype(np.float32))
    future_traj = torch.from_numpy(np.random.randn(N, horizon, action_dim).astype(np.float32))
    future_ctbr = torch.from_numpy(np.random.randn(N, horizon, ctbr_dim).astype(np.float32))

    predicted_traj, mode_probs, depth_recons, depth_input, depth_latent, depth_log_var, logits, predicted_ctbr = policy(
        states, depth_images
    )
    print(f"predicted_traj: {predicted_traj.shape}, mode_probs: {mode_probs.shape}, predicted_ctbr: {predicted_ctbr.shape}")  # (N, modes, H, A), (N, modes), (N, modes, H, ctbr_dim)

    all_losses = policy.loss_function(future_traj, predicted_traj, mode_probs, depth_recons, depth_input, depth_latent, depth_log_var, logits, predicted_ctbr, future_ctbr)
    loss = all_losses['loss']
    print(f"loss: {loss.item()}")