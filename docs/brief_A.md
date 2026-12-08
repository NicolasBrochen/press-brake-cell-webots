# Brief, agent A — press brake

*French original: [brief_A.fr.md](brief_A.fr.md)*

Build a compact hydraulic / electric press brake (35 t, 1250 mm), procedural for now (the manufacturer CAD will come
later and must be able to replace it without changing the interfaces).

1. `protos/PressBrake.proto`: C frame (two side plates, cross member), table with V die (`DIE_V`, `DIE_ANGLE` from
   `layout.py`, length `BEND_LENGTH`), ram (upper beam) carrying the punch (radius `PUNCH_RADIUS`), two-finger
   backgauge (axes X = depth +y, R = height), console, stylised light curtain / safety laser. Devices:
   `LinearMotor "ram motor"` (+ PositionSensor "ram sensor", position = height of the punch tip above the die top),
   `"backgauge x motor"`, `"backgauge r motor"` (+ sensors), Emitter `"press_tx"` (channel 4), Emitter `"ram_tx"`
   (channel 5), Receiver `"press_rx"` (channel 3). Fields: translation, rotation, name, controller. PROTO origin: floor,
   middle of the bending length, bend line at y = 0 of the PROTO, die top at z = `DIE_TOP_Z` (the world places the
   PROTO at (PRESS_X, PRESS_BEND_Y, 0)).
2. `controllers/press_brake/press_brake.py`: one bend cycle on command (interfaces in CLAUDE.md): fast descent to the
   pinch point (tip SHEET_T above the die) -> `pinched` -> slow descent at RAM_BEND to the penetration of the requested
   angle (use agent B's `bending.penetration_for_angle`; until it exists, a clearly marked temporary local function) ->
   `bent` -> decompression, return -> `open`. Broadcast `{"ram": ..., "k": n}` on channel 5 at every step during the
   bend. Backgauge: `backgauge`. Smooth speed profiles (no velocity jump).
3. `worlds/test_press.wbt` + a small test supervisor that sends 2 bends and checks events and timings.
4. Report `docs/report_A.md`.

## Update (master): real press CAD
The user provided the CAD: `cad/amada/Amada 100-3 Bending Machine.stp` (Amada 100 t / 3 m press brake, 942 solids,
units mm, STEP y axis = vertical, z = bending length, x = depth). Hungarian names: `Medve` = ram (with punch clamps
`Akas`), `asztal` = table (die holders `matricatartó`), `ütköző` = backgauge fingers, `X motor` / `X tengely` /
`vezető` / `z tengely` = backgauge axes, `jobb/bal oldal` = side plates, `ajtó` / `Doboz` = cabinet,
`Vezérlő konzol` = console, `plexi` = guards. Amada colours carried by the STEP.
The `PressBrake` PROTO must now be generated from this STEP by `tools/amada_to_meshes.py` (same method as
`tournage-webots/tools/haas_vf1_to_meshes.py`: rigid groups static / ram / backgauge X / R, one OBJ per group x colour,
decimation, JSON of the pivots), keeping exactly the interfaces described above (devices, fields, origin). Punch and
die are absent from the STEP: add them procedurally (V16, 88 deg). Drop the procedural frame. `BEND_LENGTH` becomes
3.10 m in `layout.py`. Community model with no known licence: publish nothing, note the source in the PROTO header.
