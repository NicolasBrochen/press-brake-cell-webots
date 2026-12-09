# Cellule de pliage robotisée (Webots R2025a)

Un robot UR20 (CAO officielle, `protos/UR20Cad.proto`) avec une ventouse prend des flans de tôle (400 x 300 x 2 mm,
acier) sur une pile, les recentre sur une table de centrage, les présente à une presse plieuse contre la butée
arrière, accompagne la tôle pendant le pliage (suivi de tôle), plie un profilé en U (deux plis à 90 deg, retournement
de 180 deg entre les deux) et dépose la pièce sur une palette.

## Organisation (lire avant de travailler)
- Session maître (Opus, volet herdr wD:p1) : coordonne, possède `controllers/common/layout.py`, `tools/gen_world.py`,
  `controllers/cell_plc/`, `worlds/`, l'intégration et la validation. Seule elle lance Webots avec le MCP ou Webots
  Windows. Les agents peuvent lancer Webots Linux en mode batch sans rendu (`webots --batch --mode=fast
  --no-rendering --stdout --stderr <monde>`) sur leurs propres mondes de test dans `worlds/test_*.wbt`.
- Agent A (wD:p5) : presse plieuse — `protos/PressBrake.proto`, `controllers/press_brake/`, `worlds/test_press.wbt`.
- Agent B (wD:p6) : tôle et géométrie du pliage — `protos/BentSheet.proto`, `controllers/common/bending.py`,
  `tests/test_bending.py`, `worlds/test_sheet.wbt`.
- Agent C (wD:p7) : robot — `controllers/robot/` (cinématique UR20, exécution des jobs, ventouse),
  `protos/SheetVacuumGripper.proto`, `tools/check_reach.py`, `worlds/test_robot.wbt`.
- Ne modifier que ses propres fichiers. Pour une cote de `layout.py` à changer ou une interface à ajuster : le
  demander au maître (fichier `docs/requests_<agent>.md`, une demande par paragraphe). Pas de commit git (le maître
  committe).
- Chaque agent termine par un rapport `docs/report_<A|B|C>.md` : faits vérifiés (commandes lancées, résultats
  chiffrés) séparés des suppositions, fichiers créés, interfaces exposées, points ouverts.

## Conventions
- Repère monde, unités, cotes : `controllers/common/layout.py` (source unique, jamais de cote recopiée en dur).
- Python 3, sans dépendance hors stdlib dans les contrôleurs (numpy autorisé dans `tools/` et `tests/` via
  `uv run --no-project --with numpy`). Docstrings et commentaires en anglais dans le code.
- Les PROTO procéduraux (presse, ventouse) doivent pouvoir être remplacés plus tard par la CAO du fabricant sans
  changer les interfaces (noms des devices, des champs et des DEF ci-dessous).

## Interfaces
Messages JSON par Emitter / Receiver (une chaîne JSON par paquet).
- Automate -> robot, canal 1 ; robot -> automate, canal 2. Même format que la cellule de tournage :
  `{"cmd": "job", "id": n, "steps": [...]}` ; étapes `joint` (cible en pose monde p/a/x ou `q`), `lin` (v en m/s),
  `vac_on`, `vac_off`, `follow` (suivi de tôle : `{"t": "follow", "bend": k}`), `req`/`evt` ; événements
  `{"evt": "job_done"|"gripped"|"released"|"error"|"ready", ...}`.
- Automate -> presse, canal 3 ; presse -> automate, canal 4 :
  `{"cmd": "backgauge", "x": m}` -> `{"evt": "backgauge_at"}` ; `{"cmd": "bend", "k": n, "angle": rad}` ->
  `{"evt": "pinched"}` (tôle pincée), `{"evt": "bent"}` (fin de descente), `{"evt": "open"}` (coulisseau remonté).
- Presse -> robot et tôle, canal 5 (diffusion à chaque pas pendant un pli) : `{"ram": z_tip_above_die, "k": n}`.
  Le robot en déduit l'angle de pli et la pose de suivi avec `bending.py` ; la tôle (supervisor) aussi.
- Tôle `BentSheet` : DEF `SHEET` ; pliée par `bending.set_sheet_fold(sheet, angles)` (rad, un par pli, 0 = plat ;
  écrit les champs exposés `foldShift<j>` / `foldStep<j>`, sans régénération du nœud, donc enregistré par l'animation
  HTML5), relue par `bending.get_sheet_fold(sheet)` ; `getFromProtoDef("PANEL_<i>")` pour les panneaux (handles stables). La ventouse « colle » la tôle par le superviseur (pas de vrai vide).
- `bending.py` (fonctions pures, testées) : `angle_from_penetration(p)`, `penetration_for_angle(a)`,
  `follow_pose(bend_k, angle, grip_offset)` -> pose monde du point de préhension, `flat_pattern()` -> cotes du flan.

## Décisions du maître (2026-12-07) — font foi
- Angles : `angle_from_penetration`, `penetration_for_angle`, `follow_pose` et la commande `bend` prennent l'angle
  INTÉRIEUR (π = plat) ; l'automate envoie `math.pi - BENDS[k]["angle"]`. angle de pli = π - angle intérieur.
  `k` commence à 0 partout (commande `bend`, canal 5, étape `follow`). `p = -ram`. Tout auditeur du canal 5 passe par
  `bending.BendTracker` (un par pli).
- Tôle : sans physique. Tant que le robot la tient, il écrit seul sa pose et son pliage ; sinon l'automate
  (pile, centrage, palette) la place par superviseur.
- Préhenseur : PROTO `SheetVacuumGripper` (OnRobot VGP20), `vac_on` avec `channels` ("ABCD", "BCD", "CD").
  Tôle tenue PAR DESSOUS à la presse ; déroulé : pile -> poste de centrage ajouré -> reprise par dessous -> pli 1 ->
  poste -> pli 2 -> pièce retournée sur palette (3 colonnes x 2 rangées x 3 couches, U fond en haut).
- `follow` se termine au paquet `phase = "open"` ; événements `following` puis `followed`. L'automate n'envoie `bend`
  à la presse qu'après `following`, et attend `open` avant le retrait. Erreur : job abandonné, robot arrêté.
- Presse : canal 4 `ready`, `error {cmd,msg}`, `k` répété ; canal 3 `backgauge` avec `r` optionnel ; canal 5 champs
  `phase` et `v`. Butée minimale pour plier : x >= 0.060. `RAM_OPEN = 0.105` (poinçon raccourci), `DIE_TOP_Z = 1.0925`.
- Maillages Amada et OnRobot : licences non vérifiées ; versionnés et publiés à la demande de l'utilisateur (2026-12-09).
