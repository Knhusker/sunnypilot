"""
Lane Center Assist (LCA) -- small lane-line-based correction to the model's desired curvature.

Idea ported from BluePilot's Ford "Advanced Lane Positioning" (opendbc/car/ford/carcontroller.py),
reworked for angle-steering cars: instead of sending Ford's path_angle CAN signal, we add a small
curvature correction BEFORE latcontrol_angle converts curvature to a steering angle. Everything
downstream (Hyundai carcontroller filtering, apply_steer_angle_limits_vm, panda safety) still applies.

How it works
  1. Look ahead T seconds along the model's own plan (modelV2.position) -> point (x_L, y_plan).
  2. Read the left/right lane lines (modelV2.laneLines[1], [2]) at that same distance x_L.
  3. error = lane_center_y - y_plan   (how far the model's intended position is from lane center).
     Using the plan at a look-ahead point (not just the car's current offset) is what lets this act
     on corner-cutting in curves, not only on straight-road hugging.
  4. Curvature that would close that error over distance x_L: dk = 2 * error / x_L^2, times a
     strength factor, scaled by lane-line confidence, lane-width plausibility and speed.
  5. Hard cap (equivalent lateral accel) + low-pass filter, and zero during lane changes,
     blinkers (optional), driver override, or stale model data.

Frame / sign conventions (verified against openpilot source):
  - modelV2 y is positive to the RIGHT (selfdrive/controls/lib/ldw.py: left line y[0] < 0).
  - openpilot desired curvature is positive for a RIGHT turn
    (controlsd: curvature = -VM.calc_curvature(steeringAngleDeg...), steering angle positive = left).
  => lane center to the right of the plan (error > 0) -> positive curvature correction (steer right).
  VERIFY ON THE ROAD WITH mode = "shadow" BEFORE USING mode = "on".

v2 additions (both off by default):
  - Curve-transition damping: while the lane center at the look-ahead point is shifting sideways
    quickly (curve entry/exit), the correction is scaled down, so it doesn't act on brief mismatches
    between the model's plan and the lane lines as a curve begins or ends.
  - Slow bias trim: when the plan stays on one side of center in steady conditions, a slowly building
    trim leans against that bias (e.g. left-hugging on straight 3-lane freeways). It only counts error
    beyond the deadband, is capped at a fraction of the correction cap, holds during curve transitions,
    and resets on lane changes / blinkers. Total correction is still clipped to the same cap as v1.

v2.1: no file I/O in the control loop. Log writes and config-file checks run on a background
  thread (a blocked write on a busy /data stalled controlsd ~140 ms -> "communication issue" alert),
  and the correction is recomputed only when a new modelV2 message arrives (20 Hz, not 100 Hz).

Configuration: JSON file at CONFIG_PATH (re-read every few seconds, no reboot needed).
  Missing file or mode "off" -> no effect at all.
"""
import json
import math
import os
import queue
import threading
import time

CONFIG_PATH = "/data/lane_center_assist.json"
LOG_PATH = "/data/lane_center_assist.log"
LOG_MAX_BYTES = 2_000_000

DEFAULTS = {
  "mode": "off",                  # "off" | "shadow" (compute + log, don't apply) | "on"
  "strength": 0.5,                # fraction of the error-closing curvature to apply (0..1)
  "lookahead_s": 1.0,             # look-ahead time along the plan [s]
  "min_lookahead_m": 8.0,         # minimum look-ahead distance [m]
  "deadband_m": 0.05,             # ignore errors smaller than this [m]
  "max_lat_accel": 0.15,          # cap on correction, as equivalent lateral accel [m/s^2]
  "max_curvature": 0.003,         # absolute cap on correction [1/m]
  "prob_bp": [0.5, 0.8],          # laneLineProbs -> confidence 0..1
  "width_bp": [2.4, 2.8, 4.2, 4.8],  # plausible lane width ramp [m]
  "min_speed": 4.0,               # correction starts ramping in here [m/s] (~9 mph)
  "full_speed": 8.0,              # full correction from here [m/s] (~18 mph)
  "filter_rc_s": 0.6,             # low-pass time constant [s]
  "disable_with_blinker": True,   # zero correction while a blinker is on
  "log_interval_s": 0.5,          # shadow/on logging interval; 0 disables logging
  # --- v2: curve-transition damping ---
  "transition_damping": False,    # True: ease the correction off while the lane ahead is shifting quickly
  "transition_rate_bp": [0.3, 0.6],  # lane-center shift rate at look-ahead [m/s] -> full .. zero correction
  # --- v2: slow bias trim (leans against a steady offset, e.g. left-hugging on straights) ---
  "trim_mode": "off",             # "off" | "shadow" (compute + log only) | "on" (add to correction)
  "trim_max_frac": 0.6,           # max trim, as a fraction of the correction cap
  "trim_time_s": 8.0,             # time to build to max trim at 0.1 m error beyond the deadband [s]
  "trim_decay_s": 5.0,            # trim fades with this time constant while held off (driver, weak lines)
}

T_IDXS = [10.0 * ((i / 32) ** 2) for i in range(33)]  # matches ModelConstants.T_IDXS (IDX_N=33, max 10 s)


def _interp(x, xp, fp):
  """Linear interpolation with end clamping (no numpy dependency, mirrors np.interp)."""
  if x <= xp[0]:
    return fp[0]
  if x >= xp[-1]:
    return fp[-1]
  for i in range(1, len(xp)):
    if x <= xp[i]:
      x0, x1 = xp[i - 1], xp[i]
      if x1 == x0:
        return fp[i]
      return fp[i - 1] + (fp[i] - fp[i - 1]) * (x - x0) / (x1 - x0)
  return fp[-1]


def _ramp4(x, bp):
  """Trapezoid: 0 below bp[0], 1 between bp[1] and bp[2], 0 above bp[3]."""
  return _interp(x, bp, [0.0, 1.0, 1.0, 0.0])


def compute_target_correction(cfg, v_ego, plan_t, plan_x, plan_y,
                              left_x, left_y, left_prob, right_x, right_y, right_prob):
  """
  Pure function: returns (dk_target [1/m], debug dict). Positive dk = steer right (openpilot convention).
  plan_* : modelV2.position (t, x, y) arrays; left_/right_* : laneLines[1]/[2] (x, y) arrays + probs.
  """
  dbg = {}
  x_l = max(_interp(cfg["lookahead_s"], plan_t, plan_x), cfg["min_lookahead_m"])
  # plan y at the look-ahead distance (plan is indexed by time; map via its own x)
  y_plan = _interp(x_l, plan_x, plan_y)
  y_left = _interp(x_l, left_x, left_y)
  y_right = _interp(x_l, right_x, right_y)

  width = y_right - y_left
  center = 0.5 * (y_left + y_right)
  error = center - y_plan
  if abs(error) < cfg["deadband_m"]:
    error_db = 0.0
  else:
    error_db = error - math.copysign(cfg["deadband_m"], error)

  conf = min(_interp(left_prob, cfg["prob_bp"], [0.0, 1.0]),
             _interp(right_prob, cfg["prob_bp"], [0.0, 1.0]),
             _ramp4(width, cfg["width_bp"]))
  speed_f = _interp(v_ego, [cfg["min_speed"], cfg["full_speed"]], [0.0, 1.0])

  dk = cfg["strength"] * 2.0 * error_db / (x_l ** 2) * conf * speed_f
  cap = min(cfg["max_lat_accel"] / max(v_ego, 1.0) ** 2, cfg["max_curvature"])
  dk = max(-cap, min(cap, dk))

  dbg.update(x_l=x_l, y_plan=y_plan, y_left=y_left, y_right=y_right, width=width, center=center,
             error=error, error_db=error_db, conf=conf, speed_f=speed_f, cap=cap)
  return dk, dbg


def _load_config_file():
  """Read and validate the config file (runs on the background thread)."""
  cfg = dict(DEFAULTS)
  try:
    with open(CONFIG_PATH) as f:
      user = json.load(f)
    for k, v in user.items():
      if k in DEFAULTS:
        cfg[k] = v
  except FileNotFoundError:
    return dict(DEFAULTS)
  except Exception:
    cfg["mode"] = "off"  # bad file -> fail safe
  if cfg["mode"] not in ("off", "shadow", "on"):
    cfg["mode"] = "off"
  try:
    cfg["strength"] = max(0.0, min(1.0, float(cfg["strength"])))
    if cfg["trim_mode"] not in ("off", "shadow", "on"):
      cfg["trim_mode"] = "off"
    cfg["trim_max_frac"] = max(0.0, min(1.0, float(cfg["trim_max_frac"])))
    cfg["trim_time_s"] = max(1.0, float(cfg["trim_time_s"]))
    cfg["trim_decay_s"] = max(0.5, float(cfg["trim_decay_s"]))
  except Exception:
    cfg["mode"] = "off"
  return cfg


class _Background:
  """Owns all file I/O so the 100 Hz control loop never touches the filesystem."""
  def __init__(self):
    self.q = queue.Queue(maxsize=256)
    self.new_cfg = None          # set by the thread, taken by the control loop
    self._mtime = "unset"
    self._f = None
    t = threading.Thread(target=self._run, name="lca_io", daemon=True)
    t.start()

  def log(self, line):
    try:
      self.q.put_nowait(line)
    except queue.Full:
      pass  # drop rather than block

  def _check_config(self):
    try:
      mtime = os.path.getmtime(CONFIG_PATH)
    except OSError:
      mtime = None
    if mtime != self._mtime:
      self._mtime = mtime
      self.new_cfg = _load_config_file() if mtime is not None else dict(DEFAULTS)

  def _write(self, line):
    try:
      if self._f is None:
        self._f = open(LOG_PATH, "a")
      self._f.write(line + "\n")
      self._f.flush()
      if self._f.tell() > LOG_MAX_BYTES:
        self._f.close()
        self._f = None
        os.replace(LOG_PATH, LOG_PATH + ".1")
    except OSError:
      self._f = None

  def _run(self):
    next_cfg = 0.0
    while True:
      now = time.monotonic()
      if now >= next_cfg:
        self._check_config()
        next_cfg = now + 3.0
      try:
        line = self.q.get(timeout=0.5)
      except queue.Empty:
        continue
      self._write(line)


class LaneCenterAssist:
  def __init__(self, dt=0.01):
    self.dt = dt
    self.cfg = dict(DEFAULTS)
    self._cfg_mtime = None
    self._cfg_checked = 0.0
    self.dk = 0.0          # filtered correction actually applied (or would be, in shadow)
    self._last_log = 0.0
    self.trim_frac = 0.0   # slow trim, as a fraction of the cap (signed)
    self._center_hist = []  # (time, lane center at look-ahead) for shift-rate estimate
    self.rate = 0.0
    self.tf = 1.0
    self.trim_dk = 0.0
    self._last_target = None   # (dk_target, dbg) from the latest model frame
    self.bg = None
    self.sm = None
    self._lc_off = 0
    try:
      import openpilot.cereal.messaging as messaging
      from openpilot.cereal import log
      self._lc_off = log.LaneChangeState.off
      self.sm = messaging.SubMaster(['modelV2'])
      self.bg = _Background()
    except Exception:
      self.sm = None  # off-device / unit tests

  # ---- logging (shadow / on): queued to the background thread ----
  def _log(self, now, line):
    if self.cfg["log_interval_s"] <= 0 or now - self._last_log < self.cfg["log_interval_s"]:
      return
    self._last_log = now
    if self.bg is not None:
      self.bg.log(line)

  # ---- main ----
  def update(self, active, CS):
    """Returns curvature correction [1/m] to ADD to desired_curvature (0.0 unless mode == 'on')."""
    now = time.monotonic()
    if self.bg is not None and self.bg.new_cfg is not None:
      self.cfg, self.bg.new_cfg = self.bg.new_cfg, None
    if self.cfg["mode"] == "off" or self.sm is None:
      self.dk = 0.0
      self.trim_frac = 0.0
      return 0.0
    self.sm.update(0)
    model_ok = self.sm.alive['modelV2'] and self.sm.valid['modelV2']
    return self._step(now, active, CS, self.sm['modelV2'], model_ok, self.sm.updated['modelV2'])

  def _shift_rate(self, now, center, model_new):
    """Rate at which the lane center at the look-ahead point is moving sideways [m/s], over ~0.5 s."""
    if model_new:
      self._center_hist.append((now, center))
      self._center_hist = [(t, c) for (t, c) in self._center_hist if now - t <= 0.6]
      t0, c0 = self._center_hist[0]
      if now - t0 >= 0.3:
        self.rate = abs(center - c0) / (now - t0)
    return self.rate

  def _step(self, now, active, CS, model, model_ok, model_new):
    cfg = self.cfg
    reason = ""
    dk_target, dbg = 0.0, {}
    if not active:
      reason = "inactive"
    elif not model_ok:
      reason = "model_stale"
    elif cfg["disable_with_blinker"] and (CS.leftBlinker or CS.rightBlinker):
      reason = "blinker"
    elif model.meta.laneChangeState != self._lc_off:
      reason = "lane_change"
    elif CS.steeringPressed:
      reason = "driver"
    elif len(model.position.x) < 33 or len(model.laneLines) < 3:
      reason = "no_data"
    elif model_new or self._last_target is None:
      ll, lr = model.laneLines[1], model.laneLines[2]
      dk_target, dbg = compute_target_correction(
        cfg, CS.vEgo, T_IDXS, list(model.position.x), list(model.position.y),
        list(ll.x), list(ll.y), model.laneLineProbs[1],
        list(lr.x), list(lr.y), model.laneLineProbs[2])
      self._last_target = (dk_target, dbg)
    else:
      dk_target, dbg = self._last_target   # reuse until the next model frame (<= 50 ms)
    if reason:
      self._last_target = None

    cap = min(cfg["max_lat_accel"] / max(CS.vEgo, 1.0) ** 2, cfg["max_curvature"])

    if dbg:
      # curve-transition detection: how fast the lane center ahead is shifting
      rate = self._shift_rate(now, dbg["center"], model_new)
      self.tf = _interp(rate, cfg["transition_rate_bp"], [1.0, 0.0])
      if cfg["transition_damping"]:
        dk_target *= self.tf

      # slow trim: integrate error beyond the deadband, only in steady, well-seen conditions
      steady = self.tf >= 0.9 and dbg["conf"] >= 0.8 and dbg["speed_f"] >= 1.0
      if cfg["trim_mode"] != "off" and steady:
        self.trim_frac += cfg["trim_max_frac"] * (dbg["error_db"] / 0.1) / cfg["trim_time_s"] * self.dt
        self.trim_frac = max(-cfg["trim_max_frac"], min(cfg["trim_max_frac"], self.trim_frac))
      elif cfg["trim_mode"] != "off" and dbg["conf"] < 0.5:
        self.trim_frac *= math.exp(-self.dt / cfg["trim_decay_s"])
      # (in a curve transition the trim simply holds)
    else:
      self._center_hist = []
      self.rate, self.tf = 0.0, 1.0
      if reason in ("inactive", "blinker", "lane_change", "model_stale"):
        self.trim_frac = 0.0          # new lane / new situation: start over
      else:
        self.trim_frac *= math.exp(-self.dt / cfg["trim_decay_s"])  # driver, no data: fade

    if cfg["trim_mode"] == "off":
      self.trim_frac = 0.0
    self.trim_dk = self.trim_frac * cap
    if cfg["trim_mode"] == "on" and dbg:
      dk_target += self.trim_dk
    dk_target = max(-cap, min(cap, dk_target))  # total authority unchanged by v2

    # first-order low-pass toward target (also decays smoothly to 0 when gated off)
    alpha = self.dt / (max(cfg["filter_rc_s"], 0.01) + self.dt)
    self.dk += alpha * (dk_target - self.dk)
    if not active:
      self.dk = 0.0

    if dbg:
      self._log(now, (f"{time.time():.2f} mode={cfg['mode']} v={CS.vEgo:.1f} xL={dbg['x_l']:.1f} "
                      f"yL={dbg['y_left']:+.2f} yR={dbg['y_right']:+.2f} w={dbg['width']:.2f} "
                      f"plan={dbg['y_plan']:+.2f} err={dbg['error']:+.2f} conf={dbg['conf']:.2f} "
                      f"dk_tgt={dk_target:+.5f} dk={self.dk:+.5f} ({'R' if self.dk > 0 else 'L'}) "
                      f"rate={self.rate:.2f} tf={self.tf:.2f} trim={self.trim_dk:+.5f}({cfg['trim_mode']})"))
    elif active and reason:
      self._log(now, f"{time.time():.2f} mode={cfg['mode']} gated={reason} dk={self.dk:+.5f} trim={self.trim_dk:+.5f}")

    return self.dk if cfg["mode"] == "on" else 0.0
