# Mission agent B — tôle et géométrie du pliage

1. `controllers/common/bending.py` (stdlib seulement) : géométrie du pliage en l'air dans une matrice en V
   (`DIE_V`, `PUNCH_RADIUS`, `SHEET_T`) : `angle_from_penetration(p)` (angle intérieur de la pièce en fonction de la
   pénétration du poinçon sous le dessus de la matrice ; 180 deg = plat), `penetration_for_angle(a)` (inverse, avec
   un retour élastique simple paramétrable), `flat_pattern()` (longueur développée avec facteur K ~0,33, positions des
   lignes de pli sur le flan, à partir de `BENDS`), et la cinématique du suivi de tôle : pendant un pli la partie
   tenue par le robot tourne autour de la ligne de pli (côté robot, -y) ; `follow_pose(bend_k, angle, grip_offset)`
   rend la pose monde (position + matrice 3x3) du point de préhension pour un angle donné, la tôle reposant sur la
   matrice en (PRESS_X, PRESS_BEND_Y, DIE_TOP_Z). Documenter les repères.
2. `tests/test_bending.py` (pytest via `uv run --no-project --with pytest`) : cas limites, inverse exact, symétrie,
   continuité de `follow_pose`, valeurs de référence connues du pliage en l'air (pénétration pour 90 deg en V16
   pour 2 mm ~ 5,7 mm, à vérifier et sourcer dans le rapport).
3. `protos/BentSheet.proto` : tôle articulée en panneaux (un panneau par zone plane, liés par des HingeJoint aux lignes
   de pli), champs `length`, `width`, `thickness`, `bends` (MFFloat : positions des lignes depuis un bord),
   `bendAngles` (MFFloat, 0 = plat), translation, rotation, name. Le superviseur (automate ou robot) pilote
   `bendAngles` ; DEF internes `PANEL_0..n`. Couleur acier galvanisé / brut. Origine : coin ou centre du panneau
   central, à documenter.
4. `worlds/test_sheet.wbt` + superviseur de test qui anime un pli de 0 à 90 deg et vérifie la géométrie (positions des
   arêtes comparées à `bending.py`).
5. Rapport `docs/report_B.md`.

## Mise à jour (maître)
Le flan passe à 400 x 300 x 2 mm, ailes de 60 mm (fond de 180 mm) : `SHEET_W` et `BENDS` changés dans `layout.py`.
Toujours lire ces valeurs dans `layout.py`, ne pas les recopier.
