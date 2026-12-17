# Multi-finger typing with arm-assisted repositioning

## Design review and current priorities

**Use three fingers by column on the shortened SO-ARM100.** The first
[angled adapter](../hardware/short_so100/columns/README.md) passes the
geometric clearance screen for all ten digits with stock shells in four
arm poses. Keep the direct mount as the control. Continuous typing passes at nominal
placement in MuJoCo. Physical fit and placement calibration remain open.

### Column assignment and arm motion

| Finger | Required digits | Role |
| --- | --- | --- |
| Index | `0147` | Left column and wide zero |
| Middle | `258` | Centre column |
| Ring | `369` | Right column |
| Thumb | — | Parked, included in clearance checks |

The arm may assist every stroke. Prefer one shared pose for each of
`789`, `456` and `123`, plus one for `0`. Each finger must press its own
key independently with the others parked. Four poses describe the set of
available positions. An arbitrary string can require many transitions.
Defer the decimal point and thumb typing for this experiment. This scope
supersedes the four-finger and eleven-key targets in the historical sections.

### Direct mount and adapter comparison

An initial 295 mm direct-mount sweep with zero roll found a candidate for
each assigned digit by moving the arm between keys. The best observed
minimum neighboring-key gaps per finger were 1.95 mm for index, 2.10 mm
for middle and 1.03 mm for ring. The tightest stroke was `6`. These are
exploratory samples. The minimum pose count remains unknown.
The earlier nine-position diagnostic alone did not cover these columns.

The new search varies the four arm joints and evaluates the three assigned
fingers at the same wrist transform. It checks multiple abduction columns
per finger, since the largest keytop margin can still clip a neighbor.
The +25° bracket with 15 mm extra reach gave the following results.
Entries are the minimum neighboring-key gaps in mm for each stroke.

| Pose | Index | Middle | Ring | Wrist X / Y / Z (mm) |
| --- | ---: | ---: | ---: | --- |
| `789` | 2.84 | 1.64 | 2.07 | −34.8 / −114.1 / 94.0 |
| `456` | 1.97 | 1.26 | 2.01 | −34.4 / −126.6 / 100.8 |
| `123` | 2.10 | 1.44 | 1.40 | −34.3 / −141.4 / 108.2 |
| `0` | 3.03 | — | — | −29.0 / −161.1 / 116.6 |

Wrist X spans only 0.52 mm across the three full rows. Key `5` now limits
both neighboring clearance (1.26 mm) and top margin (1.14 mm). These small
margins warrant sensitivity tests. Both profiles pass with matched mesh
sampling. Narrowing the rounded pad by up to 2.4 mm changed the worst
gap from 1.263 to 1.259 mm. Keep the stock shell. A different mesh of
the same stock shape dropped `4` below the top-margin threshold.
See the [saved strokes](../hardware/short_so100/columns/screen.json) and
[replay instructions](../hardware/short_so100/columns/README.md).

### Continuous column validation

**All ten digits and all 100 ordered pairs pass at nominal placement.**
The [controller](../sim/validate_columns.py) uses the angled adapter STL
for collision and inertia, the stock shells and twin extension springs at
295 mm. The arm starts above `789` with lift increased and pitch decreased
by 15° each. The fingers park at −0.86 rad flexion and zero abduction
with the thumb neutral. Only the active finger leaves park. Holding all
three at approach together caused inter-finger collisions, stray presses
and a duplicate switch event on `6`. Parking at −0.55 rad also caused
collisions.

Each run uses a single physics trajectory with no state resets or pinned
joints after initialization. Startup takes 1.561 s and is checked separately.
Each tap includes any row change, approach, press, release and return to
park. Each must produce exactly one down/up pair and only the intended
distal contact. Unexpected modeled contacts, bottom-outs, motor saturation,
finger motor limit violations and simulator warnings fail the run.

| Run | Clean taps | Typing time | Key travel | Peak arm torque |
| --- | ---: | ---: | ---: | ---: |
| [Digits in order, 1 ms](../results/short_so100/columns_digits.json) | 10/10 | 28.792 s | 2.50–2.94 mm | 0.389 N·m |
| [All pairs, 1 ms](../results/short_so100/columns_pairs.json) | 101/101 | 309.882 s | 2.50–2.94 mm | 0.414 N·m |
| [All pairs, 0.5 ms](../results/short_so100/columns_pairs_fine.json) | 101/101 | 309.852 s | 2.50–2.93 mm | 0.409 N·m |

The 101-digit sequence contains each ordered pair once, including all ten
repeats. Both runs required 73 arm moves. Pitch was the most heavily loaded
joint, with about 0.076 N·m remaining under the modeled 0.49 N·m cap at
1 ms. Finger torque peaked at 0.248 N·m. Peak finger motor tracking error
was 0.061 rad and the smallest remaining finger joint margin was 0.015 rad.
The simulation checks inter-finger shell contacts. It does not model all
internal linkage contacts, cable routing or spring hardware collisions.

The [single-finger direct mount](../results/short_so100/single_digits.json)
took 22.507 s for `0123456789` under its existing controller. The column
controller took 28% longer. Both timings exclude startup. The controllers
use different home poses, collision checks and return motions. Optimize
the long finger parking moves before claiming a speed benefit.

### Neural press correction

A [trained residual controller](../results/column_policy/README.md) now
passes all ordered pairs both at nominal placement and with the arm
raised 1 mm at a 1 ms timestep. It uses finger motor tracking errors
during the stroke. The linear and neural corrections both passed 49/50
taps across five placements. The fixed controller remains the reference
for the sensitivity measurements below.

### Randomized training and switch feedback

The [second training study](../results/column_randomized/README.md) used
240 taps across 24 simulated setups with randomized dynamics, placement,
feedback delay, noise and encoder quantization. The tuned network passed
98/100 comparison taps by itself and 100/100 with switch feedback.
At nominal height and +1 mm, both fixed and tuned switch controllers
passed every ordered pair. Learning reduced extra descents from 91 to 2
across 202 taps. A separate six-setup holdout favored fixed switch control
(60/60 versus 59/60). The ring shell brushed the decimal key during a
3 stroke. Keep the fixed switch controller as the reference and address
lateral clearance before making the neural controller the default.

### Unified residual PPO

The [unified controller](../results/column_unified/README.md) passed all
100 ordered pairs at nominal height and again at +1 mm. On 50 new simulated
setups it achieved 1,000/1,000 clean taps, 1.739 s/key and 0.416 N·m peak
arm torque with zero saturation and zero unintended contacts. A 0.5 ms
replay passed 100/100 taps. The matched zero-residual controller also passed
1,000/1,000 at 1.789 s/key and 0.407 N·m. Use PPO for the faster simulation
demo and retain zero residual as the lower-torque fallback.

The controller uses an estimated pose with synthetic noise. Measure actual
pose error and switch thresholds before transferring to hardware. Include
index–middle clearance on 1 and 4 in the next stress test because those
shells touched twice during exploratory training.

### Placement sensitivity

The [offset sweep](../results/short_so100/columns_offsets.json) changed
one dimension per ten-digit run without retuning. All eight startups passed.

| Change from nominal | Clean digits | Observation |
| --- | ---: | --- |
| Arm X or Y, ±1 mm | 10/10 each | Both directions passed on both axes |
| Arm Z, −1 mm | 10/10 | Maximum travel rose to 3.76 mm |
| Arm Z, +1 mm | 5/10 | `4`, `5`, `7`, `8` and `9` missed closure |
| Wrist along roll axis, −3.8 mm | 0/10 | Maximum travel was 0.51 mm |
| Wrist along roll axis, +3.8 mm | 0/10 | All ten bottomed out, with stray contacts |

The wrist test translates the hand while retaining nominal bracket inertia.
Measure the assembled 24.8 mm roll-face-to-wrist distance and keytop
height before powered tests. Recalculate poses for the measured geometry.
These samples do not establish a continuous tolerance range. See the
[replay commands](../hardware/short_so100/columns/README.md#continuous-simulation).

Commit `b518b4b` introduced the [short arm and spring mounts](short_so100.md).
The multifinger plan began in `b44c096`. The earlier review in `57fb404`
covered changes through `4acc9b6`.

### What the evidence supports

- **Stock reach remains open.** The original sweep passed palm-like coordinates
  to fingertip IK. A limited check on the unchanged mount found candidate
  strokes across all 11 keys. Some candidates interfere with adjacent keys.
  See the [SO-ARM100 reach review](#stock-reach-review) for details.
- **Compact-arm Stage 2 is partially complete.** The planner and individual
  taps work under fixture conditions. [The arm controller](../sim/multifinger_reach.py#L112-L154)
  overwrites joint positions and velocities after each physics step, including
  during arm moves. [Sequence execution](../sim/multifinger_plan.py#L228-L270)
  resets the scene before every tap, clears contact and event history, and
  excludes settling from the clock. The 8.31 s figure measures selected actions.
  It cannot establish a speedup over the continuous 27.472 s compact-arm run
  or demonstrate that the actuators can hold the commanded poses.
- **Count three levels of coverage separately.** [The reach map](../sim/multifinger_reach.py#L46-L64)
  screens for top margin and proximal clearance. Use `evaluate_tap` with idle
  fingers for neighboring key, desk and finger clearances. Then verify switch
  events, case and self-contact, linkage tracking and actuator limits through
  the entire transition in physics. Report keys per pose and across poses at
  each level. A union over poses says little about the cost of typing in order.
- **Keep the calibrated stroke as the control baseline.** The nominal depth
  sweep supports a simple rule on the compact arm. Recheck it for each hand
  geometry and under placement errors before deciding whether RL adds value.

### Mechanical design alternatives

Preserve the column assignment during comparisons. Report speed, reliability,
joint margins and arm travel. Count a row only when all assigned fingers
can tap from its shared pose. Keep per-key fallback poses in a separate count.

| Alternative | Evidence that would justify it | Relative complexity |
| --- | --- | --- |
| Stock fingers and direct mount | Reference for every comparison | Very low |
| Replacement narrow fingertips | Broad contact patches clip adjacent keys despite accurate tracking | Low |
| Asymmetric finger extensions | Individual fingers consistently fall short or need different offsets | Low–medium |
| Wrist adapter | A shared palm angle or height limits several fingers across the workspace | Medium |
| Redesigned finger linkage | Required strokes repeatedly change linkage branch or sweep sideways across keys | High |
| Dedicated typing finger rig | Independent vertical strokes are essential and preserving the existing hand is secondary | High |

**Replacement narrow fingertips must still resemble ordinary human fingertips.**
Preserve a rounded pad, a gently tapered contour and a smooth transition into
the distal finger. Narrow the contact area within that silhouette. A protruding
peg or stylus fails the appearance requirement even if it types accurately.
Compare front and side views with a human fingertip before accepting a design.
The [existing typing shell](../hardware/typing_finger/README.md) provides
clearance data for comparison. Its appearance has yet to be assessed.

### Revised roadmap and acceptance criteria

| Stage | Objective | Evidence required to advance |
| --- | --- | --- |
| 0 | Establish comparable baselines | Run one continuous simulation per trial with actuator control, no joint pinning or state resets after initialization. Use the same start, finish and timing rules for both controllers on each arm. |
| 1 | Characterize the stock hand | Report geometric, clearance-screened and dynamically validated coverage. Classify failures by reach, interference, tracking, linkage branch or transition. |
| 2 | Decide whether to change hardware | Compare alternatives against the same stock baseline. Retain stock geometry if it meets the goals. Document the failure each proposed change resolves and any loss of clearance or torque margin. |
| 3 | Validate continuous typing | Pass all 10 digit singles and all 100 ordered pairs including repeats in a continuous sequence. Record startup separately and check every move, press and release against the pass criteria below. |
| 4 | Optimize assignment and motion | Beat the same-arm single-finger baseline on representative strings. Report total simulated time, arm moves, finger use, peak torque, saturated steps, bottom-outs and errors. Report planning time separately. |
| 5 | Assess learning only if needed | Require a measurable gain over the calibrated controller on held-out sequences and placement offsets under the same pass criteria. |
| 6 | Validate on hardware | Measure alignment tolerances, switch force, travel and repeatability. Verify startup clearance and sustained typing on the assembled rig. |

Use `0123456789` for this stage. Keep `0123456789.` for later regression. Its row order favors clustering.
Include repeated digits, alternating distant keys and seeded
random strings. For the short arm, compare against the [295 mm extension-spring
run](../results/short_so100/extensions_string.json) under matching conditions.
The historical adapter sweep used an ideal joint spring. Verify
loaded motion with the modeled twin extension springs before drawing hardware
conclusions.

## Original compact-arm plan and experiment history

### Motivation

Today the rotary-arm controller types with **one finger**. The learned policy
(`sim/train_rotary_policy.py`, [M6 results](../results/m6/rotary-arm/README.md))
chooses only an arm **press depth** per key; scripted inverse kinematics drives
the three arm joints to put the single stock ring fingertip over every key, and
the hand holds one preset finger pose throughout. So the arm moves for every
keystroke and the other fingers never type. This is slow and wastes the hand's
eight finger servos.

The goal is the human strategy: **type with several fingers from a fixed palm
pose, and move the arm only when no finger can reach the next key.** Measure whether fewer arm
moves reduce total typing time and peak arm torque.

### What already exists (and the key constraint)

A full **fixed-palm multi-finger kinematics layer** is already built and tested,
but it is not connected to the arm or to RL:

- `sim/hand_model.py` precomputes a finger pose grid (`compute_grid` /
  `load_grid`): for every `(flex, abd)` motor pose of each of the four fingers
  it stores the shell body poses in the hand frame. Each finger has two motors
  (`m1 = abd + flex`, `m2 = abd - flex`).
- `sim/kinematics.py` turns that grid into press paths and clearances with **no
  physics**: `press_column` finds the flexion stroke that lowers a fingertip
  from hover to a commanded depth; `top_margins` scores how well a finger's tap
  lands inside a keycap top; `evaluate_tap` returns full clearances to
  neighboring keycaps, the desk, and idle fingers.
- `sim/mount_search.py` searches palm position/yaw/pitch, assigns each key to
  the finger with the largest margin, ranks mounts, and writes a per-finger key
  **assignment** and finger **home** poses to `config/sim-provisional.json`.
- `hardware/typing_finger` adds the narrow printed typing shell to
  `TYPING_FINGERS = (1, 2)` (middle and ring). Index (finger 0) and thumb
  (finger 3) currently carry only the stock shells.

**The constraint that shaped the one-finger fallback:** `mount_search.py`
already found that with the palm fixed, *no single mount reaches all of `0`–`9`
and `.`*. A finger's two joints sweep its tip along a curve, and that curve
crosses only a few keycaps. The compact numpad plus narrow shells reach at most
a handful of keys from one palm pose. That is exactly why the later rotary-arm
work fell back to one finger plus an arm move per key.

**The missing piece is the combination.** Nobody has let the arm reposition the
palm between finger presses. Fingers cover a cluster of keys cheaply; the arm
re-centers the palm over the next cluster only when needed. This plan builds
that combination and only then extends RL.

### Scope and non-goals

- **In scope:** multi-finger typing for the 11 numpad keys (`0`–`9`, `.`) on the
  **compact rotary arm** (`GEOMETRIES["compact"]`, CAD-backed scene), measured in
  MuJoCo. Fingers: start with the two existing typing shells (middle, ring);
  evaluate adding a third (index).
- **Non-goals (for now):** hardware bring-up, QWERTY/general manipulation,
  continuous learned finger control, and the SO-ARM100 or inverted arms (those
  reuse the same hand, so the Stage 1–2 primitives should transfer, but we tune
  and validate on the compact arm first).

All results are MuJoCo-only and inherit the existing scene's provisional masses,
servo model, and contact assumptions. A "pass" still means the exact key-down /
key-up switch sequence, no stray key contacts, no obstacle contacts, and no
saturated actuator steps, per the current `report()` checks.

### Staged plan

#### Stage 1 — Multi-finger typing is *possible* without RL (kinematics + scripted)

Prove the hand can press each of the 11 keys with one of the available typing
fingers from a **fixed arm/palm pose**, using scripted finger strokes, and map
which finger can reach which key from a given palm pose.

Deliverables:

1. A **per-finger reachability map**: given a palm pose (the arm's yaw/shoulder/
   elbow fixed), for each finger and key report whether that finger can tap the
   key and with what top margin and clearances. Build this on the existing
   `HandKinematics` / `column_paths` / `top_margins` / `evaluate_tap`, reusing
   the arm's palm pose instead of the free mount search.
2. A scripted **"press key K with finger F"** primitive that commands that
   finger's two servos through the approach→press→retract flexion stroke while
   the arm holds position and the other fingers stay at their home poses.
3. Probe validation: from a fixed arm pose, press every key reachable by middle
   and ring, confirming exactly one switch per key and no extra key-contact
   geoms or self-collisions (the probe's `report()` already flags these).

Gate: if two fingers cannot jointly cover enough adjacent keys from realistic
palm poses to beat one finger, decide whether to add the index typing shell
before continuing. This is the kinematic feasibility gate; do not let later
stages paper over a reach problem with deeper presses.

#### Stage 2 — Planner: assign keys to fingers, move the arm only when needed

Add a planner that, for a target string, decides for each character whether a
finger can reach it from the current palm pose (cheap, fast, no arm move) and
otherwise picks a new palm pose and repositions the arm.

Deliverables:

1. A **coverage model**: from the Stage 1 reachability map, a function from palm
   pose to the set of reachable (finger, key) taps with margins.
2. A **greedy / short-horizon planner**: walk the string; press with a reachable
   finger when possible; when the next key is unreachable, choose a palm pose
   that maximizes the run of upcoming reachable keys, move the arm there, then
   continue. Objective is total time, which rewards finger presses over arm
   moves and arm poses that cover long runs.
3. End-to-end scripted typing of `0123456789.` with the planner, reporting the
   number of arm moves, the finger used per key, total simulated time, peak arm
   torque, and the same pass checks as today.

Gate: the planner must type the nominal string with fewer arm moves and less
time than today's one-finger baseline, with zero stray contacts. Most of the
speed-up is expected here, before any RL.

#### Stage 3 — RL, narrowed to what the planner cannot do by hand

Extend learning only where a hand-written planner leaves value on the table,
keeping the current design's strength (robust switch-calibrated press depth
under hidden keypad offsets). In increasing order of risk:

1. **Per-finger press depth** — direct generalization of today's policy. Action
   becomes depth *per finger* (fingers at different extensions bottom out
   differently). Reuse the existing `QNetwork` with the feature vector extended
   by finger id. Low risk.
2. **Finger-vs-arm decision and finger assignment as a learned policy** — only
   if the Stage 2 heuristic underperforms. This is sequential (the choice for
   key *i* changes reachability for key *i+1*), so move from one-step Q-learning
   to a short-horizon method (DQN with lookahead or a small actor-critic). Add a
   **time penalty** to the reward so the policy prefers finger presses and short
   strokes.
3. **Continuous finger joint corrections** under calibration feedback — last,
   because continuous finger control raises self- and case-collision risk a lot.

### Speed improvements (largely independent of finger count)

Current timing is dominated by conservative scripted motion, so some speed is
available without RL:

- `TCP_SPEED = 60 mm/s`, `MAX_JOINT_SPEED = 1.8 rad/s`, and fixed dwells
  (`hold(0.15)` press, `hold(0.10)` retract, plus the 0.065/0.06 s dwells in the
  training stroke) are the main time sinks. Finger-only presses have far less
  inertia than swinging the arm, so they can use higher speed caps and shorter
  dwells.
- **Overlap motion:** begin the next finger/arm motion while the current finger
  retracts, instead of the strict move→tap→retract→move serialization.
- **Reward shaping:** add a time penalty so the planner/policy is pushed toward
  finger presses and shorter strokes.

### Risks and cautions

- **Reach, not press depth, is the hard limit.** The fixed-palm mount search
  already shows a single palm can't reach all keys. Validate reach (Stage 1)
  before tuning anything else.
- **Self- and case-collisions grow with active fingers.** The stock-shell run
  already recorded a thumb/proximal shell contacting the keypad case on one
  placement. Stage 1's clearance checks (`evaluate_tap`, idle-finger gaps) are
  the gate for every new finger.
- **MuJoCo-only.** All of this inherits provisional masses and contact
  assumptions; nothing here says anything about the real hand until bench
  validation, consistent with the rest of the project plan.

### Progress

#### Stage 1 — done (reachability proven, press primitive validated in physics)

Environment set up: pip bootstrapped into `.venv`, installed `mink 0.0.13`,
`mujoco 3.3.2`, `trimesh 5.2.4`, `opencv-contrib-python`, `qpsolvers`, and cloned
the pinned Pollen worktree to `../AmazingHand-enhanced-demo` at `eb78a9d`. The
one-finger baseline reproduces (`0123456789.` passes in 27.472 s with peak
shoulder/elbow 0.305/0.321 N·m).

New module `sim/multifinger_reach.py`:

- **Reachability map.** From a single fixed palm pose the two existing typing
  fingers (middle, ring) cover five numpad keys with no arm move. A reach sweep
  plus greedy set cover shows **all 11 keys reachable from just 3 palm poses**
  (`1-5` / `6-9` / `0,.`), so the full numpad needs at most ~3 arm
  repositionings instead of 11 per-key moves. Two fingers suffice; the index
  finger is not required for coverage.

      .venv/bin/python sim/multifinger_reach.py --palm-y-mm -190 -171 -152 -133

- **Scripted press primitive, validated in physics.** `--validate-press` holds
  the arm rigidly at the nominal palm pose (−36.5, −171, 40 mm, rotation matches
  the mount) and taps each reachable key by flexing one finger. **All taps pass:**
  exactly one key-down/key-up per key, only the correct finger's typing tip
  contacts (middle→3,4,5; ring→1,2,3), 2–3 mm key travel, no stray contacts.

      .venv/bin/python sim/multifinger_reach.py --validate-press

Two implementation findings worth keeping:

1. The cached finger pose grid stores **body poses**, independent of the shell,
   so it did not need regenerating. The earlier "press does nothing" symptom had
   two real causes: (a) the held arm sagged a few degrees under gravity
   compensation, swinging the fingertip; fixed by hard-pinning the arm joint
   qpos/qvel *after* each `mj_step` (pinning before the step corrupts the
   finger's parallel-linkage equality constraints and flings the tip ~200 mm).
   (b) idle fingers must sit at their mount-search **home** poses, not the
   one-finger typing pose, which rests the ring finger on a key.
2. The palm **orientation** stays `Mount.rotation()` only at the nominal (zero-
   yaw) pose; base yaw rotates the hand, so reachability off-nominal must be
   read from the live wrist rotation (handled in Stage 2).

#### Stage 2 — partial (per-pose taps validated, continuous execution pending)

New module `sim/multifinger_plan.py`:

- **Accurate palm-placement IK (solved).** The arm's wrist body is the forearm
  endpoint, so `position_ik(target, (0, 0, 0), geometry)` places the palm at any
  reachable target with **0.00 mm error**. This replaces the approximate yaw
  solve flagged at the end of Stage 1.
- **Coverage model with live rotation.** Base yaw is the only lateral DOF, so
  moving the palm in x rotates the hand; reachability is recomputed from the
  live wrist rotation at each pose. Even so, a sweep + greedy set cover confirms
  **all 11 keys reachable from 3 palm poses**.
- **Greedy run-cover planner with physics switch-closure validation.** For each
  candidate palm pose `coverage_at` now returns *every* reachable (finger,
  column) per key, ranked by top margin. Before committing a pose the planner
  physics-validates each tap (`validate_cover`): it seeds the held pose, runs the
  scripted press, and accepts the tap only if it closes exactly that key's switch
  with only the correct typing tip in contact and no stray contacts
  (`tap_passes`). Keys whose best-margin finger fails fall back to the next
  finger; poses are truncated at the first key they cannot type, so the planner
  re-routes the remainder. Validation results are cached per (pose, key).

      .venv/bin/python sim/multifinger_plan.py --sequence 0123456789. --plan-only
      .venv/bin/python sim/multifinger_plan.py --sequence 0123456789.

- **Fixture test with per-tap resets — passing.** `0123456789.` types cleanly in **4 palm
  poses / 3 arm moves** and **10.585 s** (one-finger baseline: 11 moves,
  27.472 s), every key a clean down/up with only the correct typing tip in
  contact.

      Plan: (-35,-190) '0123' [rmmm] | (-45,-160) '456' [rrr]
            | (-45,-145) '789' [rrr] | (-45,-190) '.'  [r]

**Root cause of the earlier `4`-on-second-pose failure (fixed).** It was *not*
grid undershoot. The grid predicted the middle-finger contact for `4` at a very
high abduction column (abd ≈ −0.88); at that pose the live four-bar parallel
linkage settles on the **other branch** than the continuous grid walk recorded.
Motor 2 then fails to track its command (≈0.1 rad error) and the typing tip lands
~90 mm from the grid prediction, far above and beside the keycap, so the switch
never closes and the extra-flex loop only curls the finger further away. The grid
`valid` flag does not catch this because it is set from the grid walk, which was
on the good branch. The physics switch-closure validation rejects such cells and
the planner routes `456` to the ring finger instead (`rrr`), which tracks cleanly.

**Residual (resolved below in Stage 3.1):** in the first fixture run several
taps bottomed out at ~4 mm full key travel. The per-tap re-seed shortcut (held
pose re-settled before each tap; its settle steps excluded from the reported
time) remains; sequential typing should instead return the finger to a neutral
hover.

#### Stage 3.1 — per-finger press depth: a calibrated depth rule, not RL

The Stage 2 residual (keys bottoming out at ~4 mm) came from the press
primitive, not from any hard limit. The old `finger_tap` descended to a fixed
`PRESS_MM = −4.5` (already 0.5 mm past bottom-out) and then ran an unbounded
extra-flex that drove most keys to full 4 mm travel.

Before building the planned per-finger depth RL, a depth sweep
(`sim/probe_finger_depth.py`) measured the actual press response for every
committed tap of `0123456789.`:

      .venv/bin/python sim/probe_finger_depth.py --sequence 0123456789.

The response is smooth and monotonic for every tap (≈0.7 mm travel per mm of
commanded depth), consistent across fingers and abduction. The 2.0 mm switch
closes at a commanded depth of about −4.5 to −5.0 mm with only **2.0–2.3 mm**
key travel, and **no tap needs to bottom out**. A single switch-calibrated depth
already captures the available value, so RL would add a full training loop for
no measurable gain — exactly the case the plan says to *not* learn.

Fix (in `finger_tap`): descend to a commanded `depth_mm` (default −5.0) and
settle; only if the switch has not closed (grid undershoot at off-nominal poses)
flex further, settling a few steps per increment and stopping the instant the
switch closes so the fallback does not overshoot either. Result on
`0123456789.`: still passes with 3 arm moves in 10.41 s, and **0 of 11 taps
bottom out** (travel now 2.0–3.2 mm, down from six taps at ~4 mm). Stage 1
`--validate-press` also improves (travel 2.4–3.5 mm vs 4 mm, still 5/5).

Stage 3.2 (learned finger/arm decision) and 3.3 (continuous joint corrections)
stay gated: 3.2 only "if the Stage 2 heuristic underperforms," and it currently
types the nominal string cleanly, so neither is active work.

#### Speed — shorter lift-off phases (done); overlap and sweep caching remain

A per-phase timing breakdown of the `0123456789.` run showed the 11 finger taps
cost ~8 s and the 3 arm moves ~2.25 s. The tap phases are the target, but they
are not all equally safe to cut: the *approach* phases (settle-at-hover, descend,
settle-at-depth, dwell) set how cleanly the key lands, and shortening them (or
replacing the fixed-depth press with a fast switch-stop descent) reintroduces
bottom-outs and switch bounce (double down/up). The *lift-off* phases do not
touch contact precision.

So only the safe cuts were taken: in `finger_tap`, retract 0.18 → 0.10 s and the
return-to-hover settle 0.10 → 0.03 s; in `move_palm`, the ramp 0.6 → 0.5 s and
the post-ramp hold 0.15 → 0.10 s (the next tap's `seed_held` re-settles anyway).
Result: `0123456789.` now types in **8.31 s** (down from ~10.4 s, a ~20% cut)
with the same 3 arm moves, still **0/11 taps bottom out** (max travel 3.17 mm)
and every key a clean down/up. A faster switch-stop descent and a depth-vs-
abduction rule were tried and rejected: both traded gentleness for speed
(bottom-outs, double switch events).

Still open: motion overlap (begin the next move during retract), caching/
narrowing the ~284 s grid coverage sweep in `plan`, and replacing the per-tap
re-seed with a neutral-hover return. The time-penalized reward item is moot
while there is no active RL.

#### Checklist

- [x] Stage 1 — reachability map and feasibility proven; scripted press primitive validated in MuJoCo at the nominal palm pose
- [~] Stage 2 — palm IK, coverage and greedy planning work in the fixture test (4 poses, 3 moves, 8.31 s of counted actions). Continuous actuator-driven validation remains open.
- [x] Stage 3.1 — per-finger press depth solved without RL: a switch-calibrated depth (−5.0 mm) plus a gentle switch-stop fallback replaces the fixed extra-flex; 0/11 taps bottom out (2.0–3.2 mm travel). A depth sweep (`sim/probe_finger_depth.py`) showed the response is clean, so no training loop is warranted.
- [ ] Stage 3.2/3.3 — gated: learned finger/arm decision only if the Stage 2 heuristic underperforms (it does not today); continuous joint corrections last
- [~] Speed — shorter lift-off phases done (`0123456789.` in 8.31 s, ~20% faster, still 0/11 bottom-out); still open: motion overlap, caching/narrowing the ~284 s grid coverage sweep in `plan`, and a neutral-hover return between taps

## Historical four-finger SO-ARM100 investigation (stock shells)

Target: type the numpad with all four Pollen *stock* finger shells on the
shortened SO-ARM100 arm (spring-assisted), re-centering the palm with the arm
only when needed, as on the compact arm.

### Stock reach review

[The original sweep](../sim/so100_stock_reach.py#L89-L119) reported five keys
(`0 . 1 2 3`) across sampled poses and at most four from one pose. Its Y range
of −150 to −100 mm was described as a palm position. However,
[`ShortArm.ik`](../sim/probe_short_so100.py#L229-L246) solves for the ring
fingertip reference. Reading the live wrist transform afterward is correct,
but cannot recover the missing samples over the keypad.

A limited review check used the stock direct mount at 295 mm, zero roll,
a 1 mm minimum top margin and fingertip targets in millimetres with
X in {−20, 0, 20}, Y in {0, −40, −50} and Z = −5. The sampled subset already
yielded candidate strokes for all 11 keys across poses. At (0, 0, −5), for
example, the live wrist was approximately (−22, −110, 113) mm and the reach
map included `4`, `8` and `9`. One candidate for `.` at (−20, −50, −5)
had about −0.5 mm neighboring-key clearance. This was a partial diagnostic,
with no continuous presses or proof of four-finger participation.

### Geometry decision deferred

The previous conclusion that stock fingers cannot reach `4`–`9` is withdrawn.
Retain the direct mount as the baseline and leave keypad pitch unchanged.
The compact arm's 40 mm palm height is one reference pose, not a requirement
for the short arm. Compare mounts using the same workspace, margin and
clearance criteria before selecting an adapter.

The single-finger SO-ARM100 RL depth controller (`sim/train_short_so100_policy.py`,
results in `results/short_so100_rl/`) remains the working fallback for this arm;
it does not depend on the reach gate.

### Exploratory adapter results

`sim/so100_multifinger.py` adds a `MultiFingerShortArm(ShortArm)` that mounts the
stock hand through a two-knob adapter — a bracket **drop** (extension along the
forearm) and a fixed **pitch** rotation — leaving the one-finger `ShortArm` probe
untouched. The aim is to reproduce the compact arm's measured working palm pose
(≈40 mm above the keytops, near-vertical) on the SO-ARM100.

Checks so far (reach gate, margin 0.5 mm):

- Numpad key pitch confirmed against the CAD (`Num Pad Top.STL`): a 5×4 grid of
  16 mm cutouts at exactly 19.0 mm pitch, within 0.05 mm of the sim's assumed
  19.05 mm. No numpad spacing change is warranted.
- Flat mount (no adapter) yielded 0/11 in this coarse joint sweep. Its
  [15–90 mm wrist-height filter](../sim/so100_multifinger.py#L125-L139)
  excludes the 113 mm example above, so this is not a comparable baseline.
- Stock hulls placed at the compact arm's exact working palm pose: **5 keys per
  pose, all 11 reachable** across an xy sweep. This is a geometric result only.
- Adapter search (drop × pitch) already finds strong candidates, e.g.
  **drop ≈ 20 mm, pitch ≈ −55°: 6 keys per pose, 9/11 reachable** (better
  per-pose than the compact arm). A finer search for the drop/pitch that reaches
  all 11 was paused mid-run; the per-candidate scene sweep is slow and needs
  speeding up or narrowing before the final adapter parameters are locked.

These exploratory results used a different coverage objective. The current
column study above uses a shared pose for each horizontal row.
