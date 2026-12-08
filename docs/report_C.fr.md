# Rapport agent C — robot UR20 et préhenseur OnRobot VGP20

Le robot exécute le cycle complet d'une pièce dans Webots avec la presse Amada de l'agent A : 30 vérifications,
0 échec. Deux écarts au cahier des charges, détaillés dans `docs/requests_C.md` (à lire avant `gen_world.py`) :
- le PROTO s'appelle `SheetVacuumGripper` (`VacuumGripper` est un nœud intégré de Webots) ;
- la tôle est tenue **par dessous** à la presse, avec un poste de centrage ajouré à 4 patins, décalé en x = -1,00.

## Faits vérifiés

**Cinématique** — `python3 controllers/robot/ur20_kin.py`
- DH officiels UR20 (`Universal_Robots_ROS2_Description`, `config/ur20/default_kinematics.yaml`, téléchargé et
  comparé) : identiques à l'en-tête de `UR20Cad.proto`.
- FK contre la chaîne des `HingeJoint` lue dans le PROTO, 2000 configurations : écart max 6,5e-7.
- IK analytique, 2000 poses : configuration d'origine retrouvée 2000/2000, 14 248 solutions, erreur max 1,8e-12 ;
  singularité de poignet traitée.

**Préhenseur** — `tools/onrobot_vgp20_to_meshes.py` (commande dans son en-tête)
- 16 ventouses reconnues sur la grille 4 x 4 (pas 48 mm x 74,7 mm), lèvres à 103,0 mm de la bride, centre du champ
  décalé de 36 mm de l'axe de bride ; 30 282 triangles rendus ; contrôlé sur une projection hors ligne.
- Fiche OnRobot v1.7 : 2,55 kg, ventouses 40 mm, canaux A à D = quatre lignes de 4 ventouses réparties le long du
  grand côté (figure page 3).
- Canal A à l'extrémité -x du `TCP` (déduit : sur la figure de la fiche la prise d'extrémité est du côté A, et ses
  pièces dans le STEP sont à z = -115 à -136 mm).
- Les ventouses du STEP descendent à y = -77 mm, et non -49 mm comme le dit le brief (-49 = les raccords). Le champ
  réel fait 187 x 267 mm.

**Hors ligne** — `uv run --no-project --with numpy --with scipy tools/check_reach.py` : `ALL CHECKS PASSED`
- Périmètre : cycle nominal, pile de 0, 50 et 100 flans, poste incliné de 10° (8 directions), 18 emplacements palette.
- Obstacles : presse, mobilier, bras lui-même, tôle tenue **et tôle posée** (pile, poste, palette).
- Presse lue dans `PressBrake.proto` (sha256 `11f11c86…`) : boîtes de collision et surfaces des maillages Amada,
  coulisseau compris.
- Marge de butée articulaire 0,34 rad ; sur les mouvements cartésiens |sin q5| ≥ 0,30, |sin q3| ≥ 0,46, plus petite
  valeur singulière 0,20 ; suivi : 66 % de la vitesse max au plus (poignet 1, 2,42 rad/s).
- Canaux étanches : pile ABCD, pli 1 BCD, pli 2 CD, sur zone plane pendant tout le suivi.
- Dégagements les plus faibles (hors contacts d'appui voulus) : tôle / bâti presse 4,0 mm, préhenseur / bras 4,5 mm,
  préhenseur / porte-matrice 7,0 mm, bras / patin 7,6 mm, tôle / bras 8,7 mm.
- Mouvements d'une pièce : 69,5 s.
- Prise par-dessus au pli (script jetable sur la géométrie de `check_reach.py`, 192 combinaisons prise / branche IK) :
  au mieux 53 mm de pénétration dans la presse, aux deux plis.

**Dans Webots** — `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot.wbt`
- 30 vérifications, 0 échec, 83,9 s simulées. La tôle du monde de test a `collision TRUE`.
- Suivi, aux deux plis : écart max tôle 0,67 mm et 0,47°, TCP 1,98 mm (par rapport à
  `bending.sheet_pose_on_press` à la position réelle du poinçon).
- Pose à la butée et sur la palette : conforme à la consigne, **par construction** (la tôle suit le `TCP` commandé) ;
  ce n'est pas une mesure de précision, l'affaissement ci-dessous n'y apparaît pas.
- Flan décalé de 7,2 mm / 1,5° sur la pile : posé au centrage avec ce décalage, puis recalé par le test.
- Nœud `TCP` contre la cinématique : 0,14 mm horizontal, 1,35 mm vertical (affaissement des articulations physiques
  sous la charge).
- Aucun contact physique du bras ou du préhenseur.
- Refus vérifiés : `vac_on` dans le vide, `lin` impossible, étape inconnue, `follow` hors matrice, job pendant un job.
  `hold`, `speed` et `joint` donné en `q` vérifiés.

## Suppositions et limites
- **Aspect jamais vu dans Webots** (essais sans rendu). LED jamais regardées.
- Vide non simulé : la tôle est attachée par le superviseur dès que les ventouses des canaux demandés sont sur une face
  plane. L'effort de tenue avec 8 ventouses n'est pas calculé en détail (1,9 kg pour 2,55 kg de préhenseur).
- Poste de centrage, table de pile et palette : géométrie provisoire choisie par moi.
- Dégagements calculés avec le bras en capsules, pas avec ses maillages. Pièces déjà posées sur la palette non
  prises en compte (dépose par-dessus, couche par couche).
- Le coulisseau et le poinçon n'ont pas de `boundingObject` : Webots n'y détecte rien, seul `check_reach.py` les
  couvre.
- Dans Webots, seul l'emplacement 0 de la palette a été exécuté.

## Fichiers
| Fichier | Rôle |
|---|---|
| `controllers/robot/ur20_kin.py` | FK / IK analytique, jacobienne, auto-test |
| `controllers/robot/planner.py` | trajectoires `joint` / `lin` / suivi, étanchéité par canal (partagé robot / vérif) |
| `controllers/robot/cell_poses.py` | prises, postes, points de passage, jobs d'une pièce (utilisable par l'automate) |
| `controllers/robot/vacuum_gripper.py` | géométrie du VGP20, lue dans `vgp20.json` |
| `controllers/robot/robot.py` | exécuteur de jobs |
| `controllers/robot/test_plc.py` | banc d'essai et générateur de `test_robot.wbt` |
| `protos/SheetVacuumGripper.proto`, `protos/meshes/onrobot_vgp20/` | préhenseur, **généré** ; CAO fabricant, ne pas publier |
| `tools/onrobot_vgp20_to_meshes.py` | conversion STEP |
| `tools/check_reach.py` | vérification hors ligne |
| `worlds/test_robot.wbt` | monde de test (UR20, VGP20, tôle, presse de A) |

## Interfaces exposées
- **Devices du robot** : `plc_rx` (canal 1), `robot_tx` (canal 2), `ram_rx` (canal 5), LED `vacuum led` et
  `vacuum led A` à `D`. `DEF TCP` dans le PROTO : z = aspiration, x = grand côté du champ.
- **Étapes** : `joint` (`p`/`a`/`x` + `seed`, `conf`, ou `q`), `lin` (`v`), `home`, `vac_on` (`part`, `channels`),
  `vac_off`, `follow` (`bend`, `sheet`), `req`, `evt`. Commandes : `job`, `ack`, `hold`, `release_hold`, `speed`.
- **Événements** : `ready`, `gripped` (`channels`), `released`, `following`, `followed` (`angle_deg`), `req`,
  `job_done` (`q`, `tcp_err_mm`), `error` (`id`, `step`, `msg`).
- **Jobs** (`cell_poses.cycle()`) : `load`, `present0`, `retract0`, `regrip`, `present1`, `retract1`, `deposit`.
- `ROBOT_YAW` laissé à 0.

## Points ouverts
- Les demandes 3 à 6 de `requests_C.md` attendent ta validation (déroulé, `CENTERING`, poste de centrage, palette).
- Plusieurs trajets passent à quelques millimètres (liste ci-dessus), calculés sur des enveloppes : à regarder avec
  rendu avant de considérer la cellule comme validée.
- Les points de passage ont été trouvés par recherche automatique pour la géométrie actuelle : relancer
  `check_reach.py` après tout changement de `layout.py`, de la presse ou des postes.
- Le temps de cycle n'est pas optimisé ; la reprise (18,5 s) est le poste le plus long.
