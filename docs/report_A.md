# Rapport agent A — presse plieuse (CAO Amada)

Le PROTO `PressBrake` est désormais généré depuis le STEP Amada, avec les mêmes devices, champs, DEF et origine. Le bâti
procédural est abandonné. Le test Webots passe : 78 vérifications, 0 échec. À trancher par le maître (voir
`docs/requests_A.md`) : **l'ouverture `RAM_OPEN` (200 mm demandés, 69 mm propres sur cette CAO)** et la hauteur
`DIE_TOP_Z`.

## Fichiers
| Fichier | Rôle |
|---|---|
| `tools/amada_to_meshes.py` | STEP → OBJ par groupe × couleur + `amada.json` + PROTO ; `--check` = balayage des axes |
| `protos/PressBrake.proto` | **généré**, ne pas éditer |
| `protos/meshes/amada/` | 26 OBJ (228 000 triangles, 11 Mo) et `amada.json` |
| `controllers/press_brake/press_brake.py` | contrôleur : butée arrière, cycle d'un pli, verrouillages |
| `controllers/press_brake/press_geometry.py` | cotes propres à la presse (lu aussi par `check_reach.py` et `test_plc.py`) |
| `controllers/press_brake/motion.py` | profils à rampes en demi-cosinus |
| `controllers/press_brake/check_clearance.py` | jeu tôle / presse sur les maillages (stdlib) |
| `controllers/test_press/test_press.py`, `worlds/test_press.wbt` | test |

Supprimés (caducs) : `controllers/press_brake/gen_proto.py` et `check_interference.py`.

## Ce qui vient de la CAO et ce qui est ajouté
- Source : `cad/amada/Amada 100-3 Bending Machine.stp` (modèle communautaire, sans licence connue : ne rien publier).
  942 solides, 259 gardés. Retirés : pédale, visserie, billes de roulement, pièces de moins de 25 mm.
- Groupes rigides : bâti, coulisseau (avec tiges de vérin), chariot X, poutre R et doigts. Couleurs du STEP (reconverties
  en sRGB). Pivots, axes et courses de chaque groupe dans `amada.json` (`groups`).
- Pas de décimation (demandée par le brief) : tessellation grossière des pièces peu visibles et goulotte à câbles
  remplacée par sa boîte, soit 228 000 triangles sans risque de fissurer les tôles planes.
- Les `Akas` du STEP sont une **barrière laser AKAS** et non des brides de poinçon (le brief dit l'inverse).
- **Procédural** : poinçon (150 mm, rayon `PUNCH_RADIUS`) et matrice V16 88° de 3,10 m. La matrice a un nez étroit
  (±9,5 mm sur 13 mm de haut) pour laisser passer le talon des doigts.
- **Pose CAO modifiée** (organes réglables) : les deux doigts sont ramenés à x = ±140 mm et avancés de 70 mm sur leur
  coulisse (sinon le chariot bute sur les plaques d'extrémité des rails sous X = 90 mm) ; les têtes laser sont
  descendues sous la pointe du poinçon.

## Interfaces (inchangées sauf mention)
- Placement : `PressBrake { translation PRESS_X PRESS_BEND_Y 0 }` ; champs `translation`, `rotation`, `name`,
  `controller`.
- Devices : `ram motor` / `ram sensor`, `backgauge x motor` / `sensor`, `backgauge r motor` / `sensor`, `press_tx`
  (canal 4), `ram_tx` (canal 5), `press_rx` (canal 3).
- DEF : `BEND_ORIGIN`, `DIE`, `RAM`, `PUNCH_TIP`, `BACKGAUGE_X`, `BACKGAUGE_R`, `FINGER_STOP_L`, `FINGER_STOP_R`.
- Canal 3 : `{"cmd":"backgauge","x":m[,"r":m]}` ; `{"cmd":"bend","k":n,"angle":a}`, `a` = angle **intérieur** après
  retour élastique.
- Canal 4 : `ready`, `backgauge_at {x, r}`, `pinched {k, ram}`, `bent {k, ram, angle}`, `open {k}`, `error {cmd, msg}`.
- Canal 5 : à chaque pas, de `bend` à `open` : `{"ram","k","phase","v"}` ; phases `approach, pinch, bend, hold,
  release, return, open`. Les auditeurs passent par `bending.BendTracker`.
- **Nouveaux verrouillages** : `x < 0.060` exige `r >= 0.012` (le talon passerait dans la matrice), n'est permis que
  coulisseau ouvert, et interdit tout `bend` (doigts sous le poinçon). L'axe R monte avant d'entrer dans cette zone et
  descend après en être sorti.

## Faits vérifiés
Entrées : `bending.py` sha256 `4fe3ba72…c1472ca8`, `layout.py` `f3ab6fca…3a17b` (flan 400 × 300, ailes 60 mm).

- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_press.wbt` : 78 vérifications, 0 échec, code
  de sortie 0 à 8, 16 et 32 ms. Aucun avertissement ; contre-épreuve avec un OBJ retiré : Webots le signale, donc les
  maillages sont bien chargés.
- `ram` au point bas : -4,196 mm (90°) et -1,116 mm (135° intérieur). `BendTracker` retrouve 90,011° et 135,007°.
  Cycle : 5,71 s et 5,39 s à 16 ms.
- `python3 controllers/press_brake/check_clearance.py` : 0 croisement sur les deux plis et à la remontée ; coulisseau
  CAO à 50 mm au moins de la tôle (pli 2) ; bord arrière du flan à 60,00 mm, sur la butée.
- Ouverture du coulisseau CAO (`... tools/amada_to_meshes.py <step> protos/meshes/amada --ram-top`, pas de 5 mm) :
  **propre jusqu'à `ram` = 69 mm seulement, alors que `RAM_OPEN` = 200 mm**. Au-delà, vraies pénétrations, non
  corrigées :
  - dès 74 mm, le corps du coulisseau entre dans les corps de vérin et leurs bagues (butée mécanique de cette CAO) ;
  - dès 159 mm, des pièces du coulisseau traversent les capots rouges des vérins.
  Les mouvements étant cinématiques, la simulation fonctionne quand même. Dans mon rendu hors ligne à 200 mm (une seule
  vue, extrémité gauche), rien ne traverse visiblement.
- Balayage des trois axes (`--check`, 33 poses, booléens OpenCascade, seuil 500 mm³ au-delà de la pose CAO) : 30 paires.
  - Coulisseau contre vérins et capots : voir ci-dessus.
  - Tiges de vérin contre corps et raccords : artefact de modélisation (pas d'alésage assez profond), interne au vérin.
  - Poinçon contre tête de doigt à `x = 0.030`, `ram` au point bas : état interdit par le verrouillage (testé).
  - Aucune collision entre la butée arrière et le bâti sur ses courses.

## Encombrement (repère monde, `DIE_TOP_Z` = 1,00)
- Hors tout : x -2,28 à +2,04, y 0,02 à 2,47, z -0,09 à 2,93 (pieds 93 mm sous le sol).
- Flasques en x = ±1,25 à ±1,60 ; face avant de la table y = 0,94 sous z = 0,89.
- Pupitre : x -2,28 à -1,81, y 0,02 à 0,49, z 1,14 à 1,76. Rampe d'éclairage : x -0,49 à +0,70, dès y 0,34, z ≥ 2,09.
- Pour le préhenseur (|x| < 0,6, devant la ligne de pli) : poinçon ±10 mm jusqu'à 150 mm au-dessus de la pointe ; puis
  coulisseau CAO à 25 mm (150–170 mm), 34 mm (170–190 mm) et 51 mm (190–300 mm) devant la ligne de pli.

## Suppositions et limites
- **Jamais vu dans le rendu Webots** : l'aspect n'a été contrôlé qu'avec un rendu logiciel hors ligne des mêmes
  maillages. À regarder par le maître (couleurs, transparence des plexis, ombres).
- La ligne de pli (x STEP = 7,75 mm) est déduite du centrage de la languette du porte-poinçon et de la fente du
  porte-matrice : aucune cote constructeur.
- Course, vitesses, accélérations et pauses : choix plausibles, non tirés d'Amada.
- Aucun `Physics`. `boundingObject` : bâti, table, porte-matrice, matrice, armoire, pupitre. **Rien sur le coulisseau,
  le poinçon ni la butée** : Webots ne détecte pas une collision du robot avec eux (`check_reach.py` les vérifie hors
  ligne par les maillages).
- Barrière AKAS décorative, aucune fonction de sécurité.

## Points ouverts
- Cote de butée minimale pour plier : 60 mm, exactement la valeur actuelle de `BENDS.dist` (demande 3).
- `check_reach.py` (agent C) lit la structure du PROTO : à relancer après toute régénération.
- Suivi de tôle : extrapoler avec `ram + v * retard` évite environ 0,3 mm d'erreur sur `ram`.
