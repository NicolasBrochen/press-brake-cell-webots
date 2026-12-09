# Demandes de l'agent B au maître

1. **Paramètres de procédé dans `layout.py`.** `K_FACTOR = 0.33`, `AIR_RADIUS_RATIO = 0.16` (rayon formé 2,56 mm),
`DIE_SHOULDER_RADIUS = 0.0016` et `SPRINGBACK_FACTOR = 0.99` sont aujourd'hui des constantes de `bending.py`. Les
déplacer dans `layout.py` si tu veux qu'il reste la source unique. Après un changement : régénérer `PressBrake.proto`
(le `gen_proto.py` de A lit `bending.DIE_SHOULDER_RADIUS`) et les valeurs par défaut de `BentSheet.proto` (un test le
vérifie).

2. **Angle de la commande `bend`.** C'est l'angle INTÉRIEUR voulu après retour élastique (π = plat) ; A l'a déjà
adopté. L'automate doit envoyer `math.pi - L.BENDS[k]["angle"]` et non `L.BENDS[k]["angle"]` : les deux valent la même
chose à 90°, l'erreur ne se verrait qu'à un autre angle.

3. **Indice `k`.** `bending.py` et `BentSheet` le prennent à partir de 0 (indice dans `BENDS` et `bendAngles`). Merci
de le confirmer pour la commande `bend`, le canal 5 et l'étape `follow` (`{"t": "follow", "bend": k}`).

4. **Qui pilote le nœud `SHEET`.** Décider qu'un seul superviseur à la fois écrit pose et `bendAngles`. Proposition :
celui qui tient la tôle (le robot) pose le nœud d'après son TCP et met `bendAngles[k]` d'après un
`bending.BendTracker` ; si la tôle n'est pas tenue pendant un pli, utiliser `bending.sheet_pose_on_press`.

5. **Pas de physique sur la tôle.** `BentSheet` n'a pas de nœud `Physics` : le recentrage par gravité sur la table de
centrage, la chute et l'empilage sur la palette doivent être faits par le superviseur (poses imposées).

6. **Cotes de la pièce finie.** Avec les lignes de pli à 60 mm des bords du flan de 300 mm (lecture de `BENDS.dist`),
le U fait 184,1 mm d'âme et 62,0 mm d'ailes (cotes extérieures). Si la cible est 180 x 60 mm extérieur, il faut
`dist ≈ 57,97 mm` et `SHEET_W ≈ 291,9 mm` ; sinon rien à faire.

7. **Conventions à copier dans la section Interfaces de `CLAUDE.md`** (prioritaire, avant que C écrive `follow`). La
section ne mentionne que `bendAngles` (0 = plat), d'où un risque que le mauvais angle soit passé à `follow_pose`.
Texte proposé : « `angle_from_penetration`, `penetration_for_angle`, `follow_pose` et la commande `bend` prennent
l'angle INTÉRIEUR (π = plat) ; `bendAngles` = π - angle. `k` à partir de 0. `p = -ram` : contact avec la tôle plate à
`p = -SHEET_T`. Tout auditeur du canal 5 passe par `bending.BendTracker` (un par pli). Après chaque changement de
`bendAngles`, reprendre les handles `PANEL_i` par `getFromProtoDef`. »

8. **VGP20 contre poinçon au pli 2** (à faire vérifier par C avec la vraie géométrie). Le champ de 159 mm tient à plat
sur l'âme, mais en fin de pli un point à la hauteur `n` au-dessus de la tôle doit être à plus de `14,2 + 1,015·n` mm de
la ligne de pli. Champ poussé contre l'aile, son bord est à 18,5 mm au mieux : environ 4 mm de hauteur libre. Pistes :
retirer les ventouses côté pli (n'utiliser que les canaux éloignés) ou élargir l'âme.

9. **`gen_world.py` et la tôle.** Passer `length`, `width`, `thickness` et `bends` (`bending.bend_lines()`) à
`BentSheet` depuis `layout.py`, sans compter sur les valeurs par défaut du PROTO.

10. **Avant le premier commit : `.gitignore` incomplet.** Seuls `cad/` et les maillages Amada / OnRobot sont exclus.
Git inclurait aujourd'hui `protos/PressBrake.proto` et `protos/SheetVacuumGripper.proto` (leurs en-têtes disent de ne
pas les publier) et les maillages UR20, SICK, Werma et Rittal avec leurs PROTO. Sans conséquence pour un dépôt qui
reste local ; à trancher avant tout dépôt distant.


11. **[Tour 4, pour C — interface Z disponible dans `bending.py`]** `bendAngles` reste positif (π - angle intérieur),
comme aujourd'hui : `robot.py` et `cell_plc.py` n'ont rien à changer pour l'écrire ou le vérifier. La direction vient
de `layout.BENDS[k]["dir"]` (champ `bendDirs` de la tôle). `follow_pose`, `BendTracker`, la pénétration et la butée
sont identiques pour les deux directions. `sheet_pose_on_press(k, angle, previous)` rend la tôle RETOURNÉE
(face -z en haut) pour un pli `dir = -1` ; `press_sheet_rotation(k)`, `sheet_face_up(k)` et `bend_dirs()` sont
nouveaux ; `panel_transform` applique les directions de la pièce courante. Pour le Z, de la pose du pli 0 à celle du
pli 1 il y a un demi-tour autour de la direction des plis (x monde), et non le demi-tour en lacet du U.
`flat_pattern()` donne aussi `dirs` et `height_outer` (Z : 122,1 mm).

12. **[Tour 4, pour C et le maître — risque bloquant du Z] La prise par dessous au pli 2 ne tient pas avec le VGP20
complet.** La première aile pend sous l'âme (face intérieure à s = 180 mm de la ligne de pli 2, 60 mm sous l'âme).
Entre la matrice (demi-largeur 15 mm de 17 à 46 mm de profondeur) et cette aile il reste 165 mm, alors que le corps
mesure 172 mm en travers à cette profondeur ; et les ventouses couvrent 184 mm en travers pour environ 168 mm de face
plane utile (9,5 à 177,5 mm). Grand côté en travers du pli : 250 mm, pire encore. Calcul sur les sommets des maillages
et le profil de la matrice, à confirmer avec `check_reach.py`. Pistes : âme d'au moins 200 mm pour le Z (flan de
320 mm), moins de ventouses (rangée retirée), ou une prise par dessus au pli 2 (la face supérieure est alors libre
de toute aile, à essayer contre le poinçon).
*Suite : C a retenu une autre solution, la prise sur la face extérieure de la première aile (un canal) ; plus rien à
décider côté géométrie si sa vérification passe.*
*Tour 5 : l'âme du Z passe à 235 mm (flan de 355 mm) ; ce constat ne vaut plus que pour l'ancienne largeur.*

13. **[Tour 4, réglé par C] Sélection de la pièce.** `gen_world.py` met `controllerArgs "--part=Z"` sur `ROBOT` et
`PLC` ; `robot.py` et `cell_plc.py` le lisent, et l'automate vérifie les tôles du monde. Rien à changer dans
`layout.py`.

14. **[Tour 4, pour le maître] À copier dans la section Interfaces de `CLAUDE.md`** (A en aura besoin pour la vidéo du
Z ; un code qui ignore les directions donne encore de bons résultats sur le U). Texte proposé : « Tôle `BentSheet` :
champ `bendDirs` (MFInt32, +1 ou -1 par pli, `layout.BENDS[k]["dir"]`). `bendAngles` reste >= 0 : la direction n'est
jamais portée par son signe. Pour un pli de direction -1, la tôle est posée face -z en haut sur la matrice
(`bending.sheet_face_up`, `press_sheet_rotation`). Le monde d'une autre pièce que le U porte
`controllerArgs "--part=Z"` sur `ROBOT` et `PLC`. »


15. **[Tour 7, pour le maître] `CLAUDE.md` décrit encore la tôle qui se régénère.** Section Interfaces : remplacer
« champ `bendAngles` (MFFloat ...) piloté par le superviseur » par : « le pliage est piloté par
`bending.set_sheet_fold(sheet, bend_angles)` (theta >= 0 par pli, = pi - angle intérieur ; poses de nœuds existants
seulement, le nœud n'est jamais régénéré ; `bending.get_sheet_fold(sheet)` le relit). `BentSheet` n'a plus de champ
`bendAngles`. » Dans les décisions du maître : supprimer « Après un changement de `bendAngles`, reprendre les handles
`PANEL_i` » (les handles ne deviennent jamais périmés) et écrire « seul le robot plie la tôle » à la place de « seul le
robot écrit sa pose et `bendAngles` ». Le pli = les champs exposés `foldShift<j>` / `foldStep<j>` (ne jamais les écrire à
la main, `PANEL_i` et `ARC_<j>_<k>` sont en lecture seule pour un superviseur).
