# Report, agent B: sheet and bending geometry

*French original: [report_B.fr.md](report_B.fr.md)*

Figures up to date for the 400 x 300 x 2 mm blank with 60 mm flanges (master update): `BentSheet.proto` defaults and
tests adapted, `bending.py` unchanged (it reads `layout.py`). The tests now take their blank dimensions from
`layout.py`; only the PROTO defaults remain a copy, watched by a test.

## Files created
- `controllers/common/bending.py`: bending geometry (stdlib).
- `tests/test_bending.py`: 53 tests.
- `protos/BentSheet.proto`: bendable sheet.
- `worlds/test_sheet.wbt` and `controllers/test_sheet/test_sheet.py`: test supervisor.
- `docs/requests_B.md`: 9 requests to the master (number 7, angle conventions in `CLAUDE.md`, has priority).

## Interfaces: to be read by A, C and the master

| Quantity | Convention |
|---|---|
| `ram` (channel 5) | punch tip above the die top; pinch at `+SHEET_T` |
| `p` (penetration) | depth of the tip BELOW the die top, `p = -ram`; flat sheet: `p = -SHEET_T` |
| `angle` | interior angle, π = flat (`angle_from_penetration`, `penetration_for_angle`, `follow_pose`, `bend` command) |
| `bendAngles` | bend angle, 0 = flat, `θ = π - angle` (`bend_from_interior`) |
| `bend_k` | from 0; bend k is line k of `bendAngles` |

Main functions:
- `angle_from_penetration(p)`: angle UNDER LOAD; clamped to π before contact and to 88° at the die limit.
- `penetration_for_angle(a)`: penetration giving `a` AFTER springback (`springback_factor=1` gives the exact inverse).
  `ValueError` outside the range of the die.
- `angle_from_ram`, `ram_for_angle`, `released_angle`.
- `BendTracker().update(ram)`: to be used by every listener of channel 5, one instance per bend. The punch going back
  up does not unbend the sheet; it only opens by the springback.
- `follow_pose(k, angle, s or (s, dx))` → `(position, R)` of the gripping point on the TOP FACE. `s` is the flat
  distance from the bend line towards the robot, `dx` the offset along the bend from `PRESS_X`. Columns of R: x along
  the bend, y in the sheet towards the bend, z normal; identity when flat. `ValueError` outside the flat zone.
- `sheet_pose_on_press(k, angle, previous)` → `(translation, R, bendAngles)` of the `SHEET` node; `axis_angle(R)` gives
  the `rotation` field. `press_sheet_yaw(k)`: π at bend 0, 0 at bend 1 (the 180° turn).
- `flat_pattern()`, `developed_length()`, `bend_line_point()`, `press_point()`, `panel_pose()`, `sheet_point()`.

Following on the robot side (agent C), TCP rigid on the held leg:

```python
tracker = bending.BendTracker()                       # one per bend
a = tracker.update(msg["ram"])
p, R = bending.follow_pose(k, a, (s, dx))
p0, R0 = bending.follow_pose(k, math.pi, (s, dx))     # R0 = identity
# T_tcp(a) = F(a) · F(pi)^-1 · T_tcp(pi)
```

`BentSheet`:
- Origin: centre of the web (central panel), at mid-thickness; +z towards the inside of the U. Lying flat on a plane of
  height h: `translation z = h + T/2`.
- `bends`: positions from the -y edge, i.e. `[0.06, 0.24]`.
- Internal DEFs: `PANEL_0..2` (towards +y), `HINGE_0..1`, `ARC_0..1` (absent when flat).
- Fields beyond the brief: `insideRadius`, `kFactor`, `color`, `collision` (FALSE by default).
- **After each change of `bendAngles`, get the `PANEL_i` handles again with `getFromProtoDef`**: an old handle returns
  `NaN`. The `SHEET` handle and those of its fields stay valid.

## Choices with respect to the brief
- **The held leg does not pivot about the point (PRESS_BEND_Y, DIE_TOP_Z).** In air bending, both legs each rise by
  half of the bend, resting on the die shoulders, while the apex goes down. A pivot about the bend line would turn the
  held leg by the whole bend, or make it go through the die.
- **Formed inside radius** of 2.56 mm (16 % of V16), not `PUNCH_RADIUS` (0.8 mm): in air bending the radius comes mostly
  from the die opening, the punch only touches the apex.
- `BENDS.dist` is read as the position of the bend line on the blank, hence also the backgauge position (60 mm for both
  bends).

## Verified facts

Commands:
- `uv run --no-project --with pytest pytest tests/test_bending.py -q` → **53 passed**.
- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_sheet.wbt` → **TEST_SHEET PASS**, status 0.

Webots results (two bends simulated from a `ram` signal, turn between them, plus a sheet loaded already bent):
- Panel positions and free edges: maximum deviation **0.23 µm** from `bending.py` (required: 0.1 mm).
- Backgauge-side edge compared with the press section model: maximum deviation 0.23 µm.
- Bend radius meshes: exact radii, no gap with the panels (< 6 nm), closed and outward oriented (signed volume).
- Finished U measured on the nodes: web **184.06 mm**, flanges **62.03 mm**; released angle 90.000° (89.09° interior
  under load, `ram` = -4.196 mm).
- PROTO regeneration: about 12.5 ms per step with an angle change (step included), against about 0.1 ms or less
  without, no rendering.
- The only WARNING (`get_position` on a stale handle) is provoked on purpose by the test.

Computed values (model, without springback unless stated):
- At 90°, V16, 2 mm: **travel after contact 6.13 mm**, i.e. penetration `p` = 4.13 mm below the die top.
- Grippable flat zone at 90°: `s` from 2.5 to 240 mm at bend 0, **2.5 to 177.5 mm** at bend 1.
- At constant `RAM_BEND`: the leg turns at up to **1.35 rad/s**; the point at `s` = 50 mm moves at 0.057 m/s, the one at
  `s` = 150 mm at 0.19 m/s and rises by 98 mm.
- Bend 2: the edge of the first flange ends about 85 mm in front of the bend line and **165 mm** above the die.
  Clearances with A's tooling dimensions: **93 mm** from the punch body, **50 mm** from the front face of the punch
  holder (y = -33 mm in A's `check_clearance.py`). Computed on the section; the beam of the Amada CAD is not checked.
- **Space near the punch** (end of bend, half thickness 10 mm): a point of the gripper at height `n` above the held face
  must be at `s > 14.2 + 1.015·n` mm from the bend line (n = 20 mm: `s` > 34.5 mm).

## The brief's "~5.7 mm" reference: not confirmed
- I found no source giving 5.7 mm.
- Basic sharp-V geometry, `h = V / (2·tan(A/2))`, i.e. **8 mm** at 90° in V16:
  [ADH, bend depth calculation](https://www.adhmt.com/press-brake-bend-depth-calculation/). The page states that this
  ignores thickness and radius and is not a machine position.
- My model subtracts the lift due to the outside radius, `(Ri + T)(√2 - 1)` ≈ 1.9 mm, hence 6.11 mm (sharp shoulder) or
  6.13 mm (R1.6 shoulder). With `Ri` = punch radius it would be 6.86 mm. A test checks that with zero thickness and
  radii one gets 8 mm back.
- 5.7 mm is therefore close to the travel after contact (0.4 mm apart), not to `p` in the sense "below the die top"
  (4.1 mm). I did not tune the parameters to land on 5.7.
- Formed radius rule (15 to 17 % of V for cold-rolled steel): S. Benson's columns in The Fabricator
  ([predicting an air-formed radius](https://www.thefabricator.com/article/bending/how-to-predict-an-air-formed-inside-bend-radius-with-precision)).
  I only saw it through the search engine extract: the page refuses automated reading (403).

## Assumptions
- `K` = 0.33 (brief), die shoulder radius 1.6 mm, springback `Ks` = 0.99 (about 0.9° at 90°): orders of magnitude, not
  measured. Real S235 needs a test bend.
- Formed radius constant over the whole bend (in reality larger at the start of the stroke).
- Springback proportional to the angle, following the punch on its way up.

## Open points
- **Rendering not checked visually** (Webots without rendering): only the geometry is verified. To be looked at during
  integration, with the regeneration cost with rendering on.
- **Following lag**: channel 5 arrives one step late; at the maximum rotation speed that would be about 1° (a few mm at
  `s` = 150 mm). Unmeasured estimate; A broadcasts the speed `v`, which allows anticipation.
- **Vacuum gripper at bend 2 (agent C)**: the 159 mm VGP20 field fits on the flat zone (up to `s` = 177.5 mm), but its
  edge on the punch side is then at `s` ≤ 18.5 mm, where the free height is only about 4 mm. Collision risk at the end
  of the bend depending on the real shape of the cups and body, which I did not examine (request 8).
- **`collision`** is FALSE: a static geometry moved by the supervisor against the gripper would disturb the robot
  (reasoning, not tested). The TRUE variant loads without warning.
- See `docs/requests_B.md`.
