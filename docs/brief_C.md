# Mission agent C — robot UR20 et ventouse

1. `controllers/robot/ur20_kin.py` : FK / IK analytique UR20 (paramètres DH officiels UR20, à sourcer ; s'inspirer de
   `ur12e_kin_reference.py`), vérifiée contre la cinématique du PROTO `protos/UR20Cad.proto` (lire ses HingeJoint).
2. `protos/VacuumGripper.proto` : préhenseur à ventouses pour tôle (cadre alu 300 x 150 mm, 4 ventouses Ø50, bride
   ISO 50-4-M6 du UR20) à monter dans `toolSlot` ; device LED d'état ; DEF `TCP` au plan des lèvres des ventouses.
   Procédural (remplaçable par la CAO plus tard).
3. `controllers/robot/robot.py` : exécuteur de jobs (format du CLAUDE.md ; reprendre le principe du contrôleur de la
   cellule de tournage : profils quintiques, `lin` avec durée allongée si une articulation dépasse sa vitesse max),
   étapes `vac_on`/`vac_off` (le superviseur attache / détache la tôle DEF SHEET au TCP), `follow` (suit la tôle
   pendant le pli : lit le canal 5, calcule la pose avec `bending.follow_pose` de l'agent B — interface dans le
   CLAUDE.md, provisoire locale tant qu'elle n'existe pas).
4. `tools/check_reach.py` : vérifie hors ligne que toutes les poses de la cellule (pile, table de centrage,
   présentation à la presse pour chaque pli, suivi de 0 à 90 deg, retournement, palette) sont atteignables, sans
   butée articulaire ni singularité, avec la base en `ROBOT_BASE`. Proposer au maître les ajustements de `layout.py`
   si besoin (docs/requests_C.md).
5. `worlds/test_robot.wbt` : UR20 + ventouse qui exécute un job de test ; rapport `docs/report_C.md`.

## Mise à jour (maître) : CAO réelle du préhenseur
L'utilisateur a fourni la CAO officielle du préhenseur : `cad/onrobot/315_vgp20_tool.step` (OnRobot VGP20, export
SolidWorks du fabricant, 839 solides, mm ; bride / changeur rapide côté y = +26 mm du STEP, lèvres des ventouses vers
y = -49 mm, 16 ventouses en 4 canaux, champ de ventouses ~159 x 239 mm). `protos/VacuumGripper.proto` doit être
généré depuis ce STEP par `tools/onrobot_vgp20_to_meshes.py` (méthode de
`/home/nico/projets/tournage-webots/tools/ur_accessories_to_meshes.py` : groupes, décimation sous ~30 k triangles,
fichiers <= 21 845 triangles), en gardant les interfaces (DEF `TCP` au plan des lèvres, LED d'état). Ajouter un
champ / un état par canal (A..D) si utile pour ne tenir la tôle qu'avec une partie des ventouses. Le flan passe à
400 x 300 mm, ailes de 60 mm, fond de 180 mm (voir `layout.py`) : vérifier dans `check_reach.py` que le champ de
ventouses reste sur une zone plane de la tôle à chaque étape. Modèle fabricant : ne rien publier.
