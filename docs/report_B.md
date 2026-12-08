# Rapport agent B : tôle et géométrie du pliage

Chiffres à jour pour le flan 400 x 300 x 2 mm, ailes de 60 mm (mise à jour du maître) : défauts de
`BentSheet.proto` et tests adaptés, `bending.py` inchangé (il lit `layout.py`). Les tests tirent désormais leurs
cotes de flan de `layout.py` ; seuls les défauts du PROTO restent une copie, surveillée par un test.

## Fichiers créés
- `controllers/common/bending.py` : géométrie du pliage (stdlib).
- `tests/test_bending.py` : 53 tests.
- `protos/BentSheet.proto` : tôle pliable.
- `worlds/test_sheet.wbt` et `controllers/test_sheet/test_sheet.py` : superviseur de test.
- `docs/requests_B.md` : 9 demandes au maître (la 7, conventions d'angle dans `CLAUDE.md`, est prioritaire).

## Interfaces : à lire par A, C et le maître

| Grandeur | Convention |
|---|---|
| `ram` (canal 5) | pointe du poinçon au-dessus du dessus de matrice ; pincement à `+SHEET_T` |
| `p` (pénétration) | profondeur de la pointe SOUS le dessus de matrice, `p = -ram` ; tôle plate : `p = -SHEET_T` |
| `angle` | angle intérieur, π = plat (`angle_from_penetration`, `penetration_for_angle`, `follow_pose`, commande `bend`) |
| `bendAngles` | angle de pli, 0 = plat, `θ = π - angle` (`bend_from_interior`) |
| `bend_k` | à partir de 0 ; le pli k est la ligne k de `bendAngles` |

Fonctions principales :
- `angle_from_penetration(p)` : angle EN CHARGE ; borné à π avant contact et à 88° en butée de matrice.
- `penetration_for_angle(a)` : pénétration pour obtenir `a` APRÈS retour élastique (`springback_factor=1` donne
  l'inverse exact). `ValueError` hors du domaine de la matrice.
- `angle_from_ram`, `ram_for_angle`, `released_angle`.
- `BendTracker().update(ram)` : à utiliser par tout auditeur du canal 5, une instance par pli. La remontée du
  poinçon ne déplie pas la tôle ; elle s'ouvre seulement du retour élastique.
- `follow_pose(k, angle, s ou (s, dx))` → `(position, R)` du point de préhension sur la FACE SUPÉRIEURE. `s` est la
  distance à plat depuis la ligne de pli vers le robot, `dx` le décalage le long du pli depuis `PRESS_X`. Colonnes de
  R : x le long du pli, y dans la tôle vers le pli, z normale ; identité à plat. `ValueError` hors de la zone plate.
- `sheet_pose_on_press(k, angle, previous)` → `(translation, R, bendAngles)` du nœud `SHEET` ; `axis_angle(R)` donne
  le champ `rotation`. `press_sheet_yaw(k)` : π au pli 0, 0 au pli 1 (le retournement de 180°).
- `flat_pattern()`, `developed_length()`, `bend_line_point()`, `press_point()`, `panel_pose()`, `sheet_point()`.

Suivi côté robot (agent C), TCP rigide sur le brin tenu :

```python
tracker = bending.BendTracker()                       # un par pli
a = tracker.update(msg["ram"])
p, R = bending.follow_pose(k, a, (s, dx))
p0, R0 = bending.follow_pose(k, math.pi, (s, dx))     # R0 = identité
# T_tcp(a) = F(a) · F(pi)^-1 · T_tcp(pi)
```

`BentSheet` :
- Origine : centre de l'âme (panneau central), à mi-épaisseur ; +z vers l'intérieur du U. Posée à plat sur un plan
  de hauteur h : `translation z = h + T/2`.
- `bends` : positions depuis le bord -y, soit `[0.06, 0.24]`.
- DEF internes : `PANEL_0..2` (vers +y), `HINGE_0..1`, `ARC_0..1` (absent à plat).
- Champs en plus du brief : `insideRadius`, `kFactor`, `color`, `collision` (FALSE par défaut).
- **Après chaque changement de `bendAngles`, reprendre les handles `PANEL_i` par `getFromProtoDef`** : un ancien
  handle renvoie `NaN`. Le handle `SHEET` et ceux de ses champs restent valides.

## Choix par rapport au brief
- **Le brin tenu ne pivote pas autour du point (PRESS_BEND_Y, DIE_TOP_Z).** En pliage en l'air, les deux brins
  montent chacun de la moitié du pli, en appui sur les épaules de la matrice, pendant que le sommet descend. Un
  pivot autour de la ligne de pli ferait tourner le brin tenu du pli entier, ou traverser la matrice.
- **Rayon intérieur formé** de 2,56 mm (16 % de V16), et non `PUNCH_RADIUS` (0,8 mm) : en pliage en l'air, le rayon
  vient surtout de l'ouverture de la matrice, le poinçon ne touche que le sommet.
- `BENDS.dist` est lu comme la position de la ligne de pli sur le flan, donc aussi la cote de butée arrière
  (60 mm pour les deux plis).

## Faits vérifiés

Commandes :
- `uv run --no-project --with pytest pytest tests/test_bending.py -q` → **53 passed**.
- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_sheet.wbt` → **TEST_SHEET PASS**, code 0.

Résultats Webots (deux plis simulés depuis un signal `ram`, retournement entre les deux, plus une tôle chargée déjà
pliée) :
- Positions des panneaux et arêtes libres : écart max **0,23 µm** avec `bending.py` (exigé : 0,1 mm).
- Arête côté butée comparée au modèle de section de presse : écart max 0,23 µm.
- Maillage des rayons de pli : rayons exacts, aucun jour avec les panneaux (< 6 nm), fermé et orienté vers
  l'extérieur (volume signé).
- U fini mesuré sur les nœuds : âme **184,06 mm**, ailes **62,03 mm** ; angle relâché 90,000° (89,09° intérieur en
  charge, `ram` = -4,196 mm).
- Régénération du PROTO : environ 12,5 ms par pas avec changement d'angle (pas compris), contre environ 0,1 ms ou
  moins sans, sans rendu.
- Le seul WARNING (`get_position` sur un handle périmé) est provoqué exprès par le test.

Valeurs calculées (modèle, sans retour élastique sauf mention) :
- À 90°, V16, 2 mm : **course après contact 6,13 mm**, soit pénétration `p` = 4,13 mm sous le dessus de matrice.
- Zone plate saisissable à 90° : `s` de 2,5 à 240 mm au pli 0, de **2,5 à 177,5 mm** au pli 1.
- À `RAM_BEND` constant : le brin tourne jusqu'à **1,35 rad/s** ; le point à `s` = 50 mm va à 0,057 m/s, celui à
  `s` = 150 mm à 0,19 m/s et monte de 98 mm.
- Pli 2 : le bord de la première aile finit à environ 85 mm en avant de la ligne de pli et **165 mm** au-dessus de la
  matrice. Marges avec les cotes d'outillage de A : **93 mm** du corps du poinçon, **50 mm** de la face avant du
  porte-poinçon (y = -33 mm dans son `check_clearance.py`). Calcul sur la section ; le tablier de la CAO Amada n'est
  pas vérifié.
- **Encombrement près du poinçon** (fin de pli, demi-épaisseur 10 mm) : un point du préhenseur à la hauteur `n`
  au-dessus de la face tenue doit être à `s > 14,2 + 1,015·n` mm de la ligne de pli (n = 20 mm : `s` > 34,5 mm).

## Référence « ~5,7 mm » du brief : non confirmée
- Je n'ai trouvé aucune source donnant 5,7 mm.
- Géométrie de base en V aigu, `h = V / (2·tan(A/2))`, soit **8 mm** à 90° en V16 :
  [ADH, bend depth calculation](https://www.adhmt.com/press-brake-bend-depth-calculation/). La page précise que cela
  ignore l'épaisseur et le rayon et que ce n'est pas une position machine.
- Mon modèle retranche le soulèvement dû au rayon extérieur, `(Ri + T)(√2 - 1)` ≈ 1,9 mm, d'où 6,11 mm (épaule
  vive) ou 6,13 mm (épaule R1,6). Avec `Ri` = rayon du poinçon on aurait 6,86 mm. Un test vérifie qu'à épaisseur et
  rayons nuls on retrouve 8 mm.
- 5,7 mm est donc proche de la course après contact (écart 0,4 mm), pas de `p` au sens « sous le dessus de matrice »
  (4,1 mm). Je n'ai pas ajusté les paramètres pour tomber sur 5,7.
- Règle du rayon formé (15 à 17 % de V pour l'acier laminé à froid) : colonnes de S. Benson dans The Fabricator
  ([predicting an air-formed radius](https://www.thefabricator.com/article/bending/how-to-predict-an-air-formed-inside-bend-radius-with-precision)).
  Je ne l'ai vue que par l'extrait du moteur de recherche : la page refuse la lecture automatique (403).

## Suppositions
- `K` = 0,33 (brief), rayon d'épaule de matrice 1,6 mm, retour élastique `Ks` = 0,99 (environ 0,9° à 90°) : ordres de
  grandeur, non mesurés. Du S235 réel demande un pli d'essai.
- Rayon formé constant pendant tout le pli (en réalité plus grand en début de course).
- Retour élastique proportionnel à l'angle, suivant la remontée du poinçon.

## Points ouverts
- **Rendu non contrôlé visuellement** (Webots sans rendu) : seule la géométrie est vérifiée. À regarder à
  l'intégration, avec le coût de régénération rendu activé.
- **Retard de suivi** : le canal 5 arrive avec un pas de retard ; à la vitesse de rotation maximale cela ferait
  environ 1° (quelques mm à `s` = 150 mm). Estimation non mesurée ; A diffuse la vitesse `v`, qui permet d'anticiper.
- **Ventouse au pli 2 (agent C)** : le champ VGP20 de 159 mm tient sur la zone plate (jusqu'à `s` = 177,5 mm), mais
  son bord côté poinçon est alors à `s` ≤ 18,5 mm, où la hauteur libre n'est que d'environ 4 mm. Risque de collision
  en fin de pli selon la forme réelle des ventouses et du corps, que je n'ai pas examinée (demande 8).
- **`collision`** est à FALSE : une géométrie statique déplacée par le superviseur contre le préhenseur perturberait
  le robot (raisonnement, non testé). La variante TRUE se charge sans avertissement.
- Voir `docs/requests_B.md`.
