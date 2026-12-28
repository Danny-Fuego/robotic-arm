# Pick-up-a-mouse plan (pseudocode)

Status (Dec 27 2026): WORKING. vision/grab.py picks up a tennis ball regularly
(found by colour: `python3 kinematics/look.py` then `python3 vision/grab.py --color pinkgreen --step`).
Defaults that made it work: depth 424x240 + laser 60 (sees down to ~0.09 m), aim at the object's
centre (one radius behind the seen surface) + 12 mm further out, separate hover/grab gripper pitch
(grab ~-80 deg), grab 8 mm below mid-height, close to (width - 15 mm) and hold <= 10 s.
Reach for grabbing: ~120-170 mm from the base axis.
Camera rides on the shoulder bracket: only BASE and SHOULDER move what it sees.
Rule: look only while stopped. Once the arm reaches, the camera loses the target
("look, then reach blind"), so step 5 must be accurate.

```
TARGET = "mouse"                        # later: filled in by voice command
WHITELIST = {"mouse": {approach: TOP_DOWN, open_mm: 90, grab_frac: 0.5, max_g: 150}}
GRIP_MAX_MM = 145                       # gripper calibration, cmd 180
FOUND_HITS = 3 of 5 frames

# 1. home
move(arm straight up)

# 2. look pose (find by jogging with live_detect.py open)
move(LOOK_POSE)                         # shoulder tilted so the table is 0.25-0.5 m away,
                                        # elbow + wrist folded out of the camera's view

# 3. scan (build LAST: first tests place the mouse already in view)
for shoulder in [LOOK_NEAR, LOOK_FAR]:
    for base in [135, 115, 155, 95, 175, 75, 195]:
        move(base, shoulder); wait(0.5 s)          # settle: no blur, no stale angle
        hits = count frames (of 5) with TARGET conf > 0.5
        if hits >= FOUND_HITS: goto LOCK
say("No mouse found"); move(home); stop

# 4. lock + centre
LOCK:
track only TARGET boxes (ignore everything else, people included)
while |box_centre_x - ppx| > few px:
    nudge base toward the box (follow.py logic); wait to settle
STOP moving

# 5. measure (arm completely still)
z      = median over ~10 frames of box_depth()   # median patch + median over time
u, v   = box centre pixel
angles = base + shoulder from the POTS (actual, not commanded)
w_mm   = box_width_px * z / fx

# 6. convert
p_cam  = deproject(u, v, z)                      # camera frame
p_base = T_base_shoulder(angles) @ T_shoulder_cam @ p_cam
         # T_shoulder_cam = Daniel's 4 measurements (+ D435i left-imager offset)
         # T_base_shoulder = FK from base + shoulder angles

# 7. guardrails
if TARGET not in WHITELIST:          say("can't pick that"); home; stop
if w_mm > GRIP_MAX_MM - 20:          say("too wide");        home; stop
if IK(p_base + hover) has no solution: say("out of reach");  home; stop

# 8. hover
open gripper to WHITELIST[TARGET].open_mm
move fingertips to p_base + (0, 0, 50 mm), wrist pitch -90 (straight down)

# 9. grab
lower to object mid-height (grab_frac)
close until the gripper pot stops changing (contact); hold there, never below cmd 85
lift 50 mm
```

Object placement for now: the arm has no wrist twist, so the fingers always close
across the base->object line. Put the mouse straight out with its LONG side
pointing away from the base.

## Build order
1. Find LOOK_POSE by jogging (live_detect open).
2. Camera measurements -> T_shoulder_cam.
3. Test steps 4-6: place the mouse, print p_base, check with a ruler.
4. Hover (8).  5. Grab (9).  6. Scan (3) last.

## Camera measurements needed (base 135, shoulder straight up ~cmd 32)
1. Forward: shoulder axis -> camera front face (mm, + = in front)
2. Up: shoulder axis -> camera centre (mm)
3. Sideways: arm centreline -> camera centre (mm, which side)
4. Tilt: phone on top of camera (F) and along upper arm (G); use the difference
