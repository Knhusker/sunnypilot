# Lane Center Assist: `lane_center_assist.json` reference

Lane Center Assist (LCA) adds a small correction to the driving model's desired curvature. It uses
the lane lines the model detects, and its goal is to reduce lane hugging: the model's tendency to
cut the inside of curves and to lean toward one edge on straight roads.

It is configured entirely through one JSON file. You can change settings while driving; no reboot
is needed.

- **Config file:** `/data/lane_center_assist.json`
- **Log file:** `/data/lane_center_assist.log`. At 2 MB it's renamed to `.log.1`, replacing any
  previous `.log.1`. Only one backup is kept, so the total never exceeds about 4 MB. 2 MB is
  roughly 80 minutes of steering at the default interval. Set `"log_interval_s": 0` to turn
  logging off.
- **Code:** `openpilot/selfdrive/controls/lib/lane_center_assist.py`, called from
  `openpilot/selfdrive/controls/lib/latcontrol_angle.py` (angle-steering cars only)

The config file is kept in `/data`, outside the git checkout, so your settings survive updates and
branch switches. The code files are part of the fork, so re-check them after an update.

---

## How it works

1. **Look ahead.** Follow the model's own planned path about `lookahead_s` seconds ahead
   (at least `min_lookahead_m` meters).
2. **Measure the error.** Read the left and right lane lines at that same distance and take their
   midpoint as lane center. The error is how far the plan is from lane center.
3. **Correct.** Calculate the curvature that would close that error over the look-ahead distance,
   then scale it by `strength`, lane-line confidence, lane-width plausibility and speed.
4. **Limit and smooth.** Cap the result (see `max_lat_accel` / `max_curvature`), apply a
   low-pass filter, and add it to the model's desired curvature before it becomes a steering angle.

Everything after that is unchanged: the car controller's filtering, its steering-angle limits
and panda safety all still apply.

Two optional additions:

- **Curve-transition damping** eases the correction off while a curve begins or ends. At those
  moments, small timing differences between the model's plan and the lane lines look like large
  errors.
- **Bias trim** is a slow-building correction that leans against a steady offset, such as
  left-hugging on a straight 3-lane freeway.

---

## File rules

- **No file, or `"mode": "off"`:** LCA does nothing.
- **Changes take effect within about 3 seconds.** The file is checked for changes every 3 s.
- **Invalid JSON turns LCA off.** This is deliberate, so a typo can't cause odd steering. Check
  your syntax if it stops working: lowercase `true`/`false`, a comma between entries, no comma
  after the last entry.
- **Unknown or misspelled keys are silently ignored,** and that setting keeps its default.
  If a change seems to have no effect, check the spelling.
- **Settings you leave out use their default** (see the tables below).
- **Out-of-range values are corrected:** `strength` and `trim_max_frac` are clamped to 0–1,
  `trim_time_s` to at least 1, and `trim_decay_s` to at least 0.5. An unrecognized `mode` becomes
  `"off"`, and an unrecognized `trim_mode` becomes `"off"`.

---

## Settings

Units: m = meters, m/s = meters per second (1 m/s ≈ 2.24 mph), 1/m = curvature.

### Main

| Key | Default | Range / values | What it does |
|---|---|---|---|
| `mode` | `"off"` | `"off"`, `"shadow"`, `"on"` | `"off"`: does nothing. `"shadow"`: calculates and logs the correction but doesn't steer, for testing. `"on"`: steers. |
| `strength` | `0.5` | 0–1 | Fraction of the error-closing curvature to apply. Lower is gentler. Mainly affects small errors, since larger ones hit the cap. |
| `deadband_m` | `0.05` | m, ≥ 0 | Errors smaller than this are ignored, and only the part beyond the deadband is corrected. Raising it (e.g. `0.10`) stops small corrections on straights while keeping curve correction. |
| `max_lat_accel` | `0.15` | m/s², typically 0.1–0.3 | **The main strength limit at highway speed.** Caps the correction as an equivalent sideways acceleration, so the allowed steering shrinks as speed rises. Raise in steps of 0.05 if hugging is reduced but not gone. |
| `max_curvature` | `0.003` | 1/m | Absolute cap on the correction. Only matters at low speed. |

**Steering effect at the cap** (Palisade: 2.97 m wheelbase, 13.72 steer ratio, `max_lat_accel` 0.15).
These are approximate steering-wheel degrees and scale with `max_lat_accel`:

| Speed | 20 mph | 35 mph | 50 mph | 65 mph | 80 mph |
|---|---|---|---|---|---|
| Max correction | ~4.4° | ~1.4° | ~0.7° | ~0.4° | ~0.3° |

### Look-ahead

| Key | Default | Range | What it does |
|---|---|---|---|
| `lookahead_s` | `1.0` | s, ~0.5–2 | How far ahead along the plan to measure the error. Longer reacts earlier going into curves but is less precise; shorter is more precise but reacts later. |
| `min_lookahead_m` | `8.0` | m | Minimum look-ahead distance, so the calculation stays stable at low speed. |

### When it backs off

| Key | Default | Format | What it does |
|---|---|---|---|
| `prob_bp` | `[0.5, 0.8]` | `[zero, full]` | Lane-line confidence ramp. The weaker of the two lines is used: no correction below the first value, full correction above the second. |
| `width_bp` | `[2.4, 2.8, 4.2, 4.8]` | `[zero, full, full, zero]` | Plausible lane widths in meters. Full correction between the middle two values, fading to none outside the outer two. **Tighten the upper values (e.g. `[2.4, 2.8, 3.7, 4.0]`)** so it switches off at merges, exits and gore areas, where one line jumps away and the lane looks too wide. |
| `min_speed` | `4.0` | m/s | Correction starts fading in here (~9 mph). |
| `full_speed` | `8.0` | m/s | Full correction from here (~18 mph). |
| `disable_with_blinker` | `true` | `true`/`false` | Turn the correction off while either blinker is on. |

The correction is also always off when:
- openpilot isn't steering;
- the driver is steering (the car reports steering torque above its threshold);
- a lane change is in progress;
- the model's data is missing or out of date.

### Smoothing and logging

| Key | Default | Range | What it does |
|---|---|---|---|
| `filter_rc_s` | `0.6` | s | Low-pass filter time constant. **Raising it doesn't cure wandering:** it delays the correction, which can make overshoot worse. Lower `strength` or raise `deadband_m` instead. |
| `log_interval_s` | `0.5` | s, `0` = off | How often to write a log line while openpilot is steering. |

### Curve-transition damping

| Key | Default | Format | What it does |
|---|---|---|---|
| `transition_damping` | `false` | `true`/`false` | Ease the correction off while the lane ahead is shifting sideways quickly (curve entry and exit). It only ever reduces the correction, so it's safe to turn on directly. |
| `transition_rate_bp` | `[0.3, 0.6]` | `[full, zero]` m/s | How fast the lane center at the look-ahead point is moving sideways. Full correction below the first value, none above the second. For reference: about 0.05 m/s mid-curve, 0.3–0.6 m/s at curve entry and exit. |

### Bias trim

| Key | Default | Range / values | What it does |
|---|---|---|---|
| `trim_mode` | `"off"` | `"off"`, `"shadow"`, `"on"` | `"shadow"`: calculates and logs the trim without adding it. `"on"`: adds it to the correction. |
| `trim_max_frac` | `0.6` | 0–1 | Maximum trim, as a fraction of the correction cap. Lower it (e.g. `0.4`) if the trim leans too hard. |
| `trim_time_s` | `8.0` | s, ≥ 1 | Time to reach maximum trim when the error is 0.1 m beyond the deadband. Larger errors build faster. Lower it (e.g. `5`) for a quicker response. |
| `trim_decay_s` | `5.0` | s, ≥ 0.5 | How quickly the trim fades while it's held off (driver steering, weak lane lines). |

How the trim behaves:
- It only counts error **beyond the deadband**, so it settles near the deadband edge, not dead
  center. It's a compromise between centered and the model's own path, and `deadband_m` sets how
  close.
- It only builds when conditions are steady: not in a curve transition, lane-line confidence of at
  least 0.8, and above `full_speed`. During curve transitions it holds its value.
- It **resets to zero** on a lane change, a blinker, disengagement or stale model data, so one
  lane's bias isn't carried into the next.
- The total correction (main correction plus trim) is still limited to the same cap. The trim
  makes the correction steadier; it doesn't make it stronger.

---

## Example configurations

**Off** (or just delete the file):
```json
{ "mode": "off" }
```

**First test: calculate and log only, no steering:**
```json
{ "mode": "shadow" }
```

**Tested configuration (2026 Palisade Hybrid):**
```json
{
  "mode": "on",
  "strength": 0.5,
  "lookahead_s": 1.0,
  "max_lat_accel": 0.15,
  "deadband_m": 0.10,
  "width_bp": [2.4, 2.8, 3.7, 4.0],
  "min_speed": 4.0,
  "full_speed": 8.0,
  "disable_with_blinker": true,
  "transition_damping": true,
  "trim_mode": "on"
}
```

If you're setting up the trim for the first time, start with `"trim_mode": "shadow"`, check the
log, then switch to `"on"`.

---

## Reading the log

While openpilot is steering, a line is written every `log_interval_s` seconds. Timestamps are Unix
time; to show local time on the device:

```
python3 -c "import time; [print(time.strftime('%H:%M:%S', time.localtime(float(l.split()[0]))), l.split(' ',1)[1], end='') for l in open('/data/lane_center_assist.log')]"
```

**When the correction is active:**
```
1796586503.98 mode=on v=31.6 xL=31.4 yL=-0.84 yR=+2.35 w=3.18 plan=+0.43 err=+0.32 conf=1.00 dk_tgt=+0.00015 dk=+0.00011 (R) rate=0.12 tf=1.00 trim=+0.00003(on)
```

| Field | Meaning |
|---|---|
| `mode` | Current `mode` setting |
| `v` | Speed, m/s |
| `xL` | Look-ahead distance, m |
| `yL`, `yR` | Left and right lane lines at the look-ahead point, m. **Negative = left, positive = right** |
| `w` | Measured lane width, m |
| `plan` | The model's planned position at the look-ahead point, m |
| `err` | Lane center minus plan, m. **Positive = the plan is left of center** (correction steers right) |
| `conf` | Confidence, 0–1: the lower of the lane-line confidence (`prob_bp`) and the lane-width factor (`width_bp`) |
| `dk_tgt` | Correction target before smoothing, 1/m. Positive = steer right |
| `dk` | Correction after smoothing, 1/m. In `"on"` mode this is what's applied |
| `(R)` / `(L)` | Direction of `dk` |
| `rate` | How fast the lane center ahead is shifting sideways, m/s |
| `tf` | Curve-transition factor (1 = full correction, 0 = none). Applied only when `transition_damping` is `true`, but always logged |
| `trim` | Current trim, 1/m, and `trim_mode` in parentheses |

**When the correction is held off:**
```
1796586456.77 mode=on gated=blinker dk=-0.00001 trim=+0.00000
```

| `gated=` | Meaning |
|---|---|
| `driver` | The car reports driver steering torque |
| `blinker` | A blinker is on (with `disable_with_blinker`) |
| `lane_change` | Lane change in progress |
| `model_stale` | Model data missing or invalid |
| `no_data` | Model message incomplete |

**Quick checks:**
- **Direction is right:** when the car hugs the left edge, `err` is positive and lines end `(R)`.
  When it cuts the inside of a right curve, `err` is negative and lines end `(L)`.
- **The deadband took effect:** lines with `err` between −0.09 and +0.09 show
  `dk_tgt=+0.00000` (with `deadband_m` 0.10).
- **Often at the cap:** `dk_tgt` repeatedly at its maximum (about 0.00012–0.00015 at highway
  speed with `max_lat_accel` 0.15) means `max_lat_accel` is what's limiting it.

---

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| No log file, or no effect | Missing file, invalid JSON, or `"mode": "off"`. Check the syntax. The module only logs while openpilot is steering. |
| A setting has no effect | Misspelled key (silently ignored), or the file wasn't saved to the device. |
| Hugging reduced but not gone | Raise `max_lat_accel` in steps of 0.05 (keep it at or below about 0.3). |
| Steady lean to one side on straights | Turn on the trim (`"trim_mode": "on"`). |
| Wandering or side-to-side movement | Raise `deadband_m` (e.g. 0.10–0.15), then lower `strength` (e.g. 0.3). Don't raise `filter_rc_s`. |
| Overshoot or swing as a curve ends | `"transition_damping": true`. |
| Car moves toward a merge or exit lane | Tighten `width_bp`, e.g. `[2.4, 2.8, 3.7, 4.0]`. |
| Frequent `gated=driver` with hands off | The car's driver-torque reading is above its threshold (`STEER_THRESHOLD` in `values.py`). That's a car-side setting, not LCA. |

Some side-to-side movement on straight roads, about a 5–8 second weave, is normal. It comes
from the driving model and shows up with LCA off as well.

---

## Version history

| Version | Changes |
|---|---|
| v1 | Lane-line correction with confidence and width checks, speed ramp, cap, smoothing, shadow mode. |
| v2 | Added curve-transition damping and bias trim (both off by default). |
| v2.1 | All file I/O moved to a background thread; recalculates only on new model frames (20 Hz). Fixes a "communication issue between processes" alert caused by a log write blocking the control loop. No settings changes. |

Concept adapted from BluePilot's Ford "Advanced Lane Positioning".
