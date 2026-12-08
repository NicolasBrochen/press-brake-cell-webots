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

