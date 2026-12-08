# Mission B2 (maître) — générateur de la cellule complète
Écrire `tools/gen_world.py` (stdlib, réutilise `tools/wbtgen.py`) qui génère `worlds/bending_cell.wbt`, monde
complet de production, toutes cotes lues dans `layout.py`, `controllers/robot/cell_poses.py` (poste de centrage,
pile, palette) et `bending.py`. Lire d'abord CLAUDE.md (section « Décisions du maître »), `worlds/test_robot.wbt`
(bloc robot de C, à reprendre tel quel : UR20Cad + SheetVacuumGripper + Receiver/Emitter dans toolSlot) et
`/home/nico/projets/tournage-webots/tools/gen_mixed_cell.py` (style d'atelier : sol béton, bâtiment, éclairage,
carters GuardBay, scrutateur SICK, colonne Werma DEF TOWER, armoire Rittal) — les PROTO sont déjà copiés dans
`protos/`. Contenu :
- atelier (sol, murs, éclairage, `WorldInfo basicTimeStep 8`), Viewpoint inside the building looking at the press
  and the robot (convention Webots ENU : axe avant de la caméra = +x local, haut = +z local), fieldOfView ~1.1 ;
- `PressBrake { translation PRESS_X PRESS_BEND_Y 0 controller "press_brake" }` (DEF PRESS) ;
- socle du robot (hauteur `ROBOT_BASE` z), robot DEF ROBOT avec `controller "robot"` ;
- table de pile (500 x 400) avec 6 flans `BentSheet` DEF `SHEET_0..SHEET_5` empilés (poses de
  `cell_poses.stack_sheet(n)`), `length/width/thickness/bends` depuis layout/bending, `collision TRUE` ;
- poste de centrage ajouré (4 patins + bras + pieds, demande 5 de C) ; palette Euro 1200 x 800 x 144 procédurale ;
- robot superviseur `cell_plc` (DEF PLC, `controller "cell_plc"`, Emitter canaux 1 et 3, Receiver canaux 2 et 4) ;
- carters GuardBay autour de la cellule avec accès opérateur côté pile, scrutateur SICK, colonne Werma DEF TOWER sur
  mât, armoire Rittal hors carters.
- Contrôle : le monde se charge sans erreur ni avertissement en batch sans rendu (contrôleur `<none>` pour cell_plc
  tant que C ne l'a pas livré : option `--no-plc`).
Rapport `docs/report_B2.md`.
