# Demandes de l'agent C (robot) à la session maître

**1. Nom du PROTO du préhenseur : `SheetVacuumGripper`, pas `VacuumGripper`.** `VacuumGripper` est un nœud intégré de
Webots : il masque le PROTO sans aucun message (vu en simulation : device `vacuum gripper`, pas de LED, pas de `TCP`).
Fichier : `protos/SheetVacuumGripper.proto`. À corriger dans `CLAUDE.md`, le brief et `gen_world.py`.

**2. Bloc robot pour `gen_world.py`** (copiable depuis `worlds/test_robot.wbt`) : `UR20Cad` avec `controller "robot"`,
`supervisor TRUE`, et dans `toolSlot`, dans cet ordre : `SheetVacuumGripper {}`, `Receiver { name "plc_rx" channel 1 }`,
`Emitter { name "robot_tx" channel 2 }`, `Receiver { name "ram_rx" channel 5 }`. Placer `BentSheet` avec `length`,
`width`, `thickness`, `bends` tirés de `layout.py`, et `collision TRUE` pour que Webots détecte les contacts avec la
tôle.

**3. La tôle doit être tenue par DESSOUS à la presse (changement du déroulé).** Avec le VGP20 droit tenant par-dessus,
l'axe du poignet 2 est à 257 mm au-dessus de la tôle et passe derrière le poinçon pendant le suivi (la tôle tenue
monte à 45°). Essayé avec la géométrie de `check_reach.py` : aucune prise par-dessus ne dégage la presse (au mieux
53 mm de pénétration, aux deux plis) ; même constat que la demande 8 de l'agent B. Par dessous, tout s'éloigne de la
presse.
Déroulé : pile (prise par-dessus, 4 canaux) → poste de centrage (pose) → reprise par dessous → pli 1 → retour au poste
(le préhenseur se déplace sous la pièce) → pli 2 → pièce retournée, dépose par-dessus sur la palette.

**4. `CENTERING` x : passer de -0,95 à -1,00.** À -0,95, l'avant-bras effleure la pièce posée à la reprise (-1,2 mm) ;
à -1,00 il reste au moins 8,7 mm. En attendant, `cell_poses.py` force `STATION_X = -1.00` : préviens-moi quand `layout.py`
est à jour, je retire la surcharge.

**5. Poste de centrage AJOURÉ (à construire dans `gen_world.py`).** Centre en (-1,00 ; `CENTERING` y, z). Quatre
patins 50 x 40 x 20 mm, dessus à `CENTERING` z, en (±0,165, ±0,065) dans le repère du poste tourné de 90° (le grand
côté du flan est donc selon y monde), chacun porté de l'extérieur par un bras et un pied fin à 45 mm au-delà du patin.
Rien au milieu ni dessous. Cotes : `PAD_X`, `PAD_Y`, `PAD_SIZE`, `POST_OUT`, `STATION` dans
`controllers/robot/cell_poses.py` ; à passer dans `layout.py` si tu veux garder la source unique. Une inclinaison de
10° pour le recentrage par gravité passe dans les 8 directions (renseigner alors `CENTERING_TILT`).

**6. Palette et pile (à confirmer).** Palette Euro 800 selon x et 1200 selon y, hauteur 144 mm ; 3 colonnes
(x = -0,22 / 0 / +0,22) x 2 rangées (y = ±0,21) x 3 couches, U posé à l'envers (fond en haut), grand côté selon y.
Pile : flan tourné de 180°, grand côté selon x, table 500 x 400.

**7. Rôle de l'automate** (voir `controllers/robot/test_plc.py`, qui le fait déjà) : jobs de `cell_poses.cycle()` ; à
`{"evt": "req", "what": "centred"}`, replacer la tôle sur `cell_poses.station_sheet(0)` puis envoyer `{"cmd": "ack"}`
(la tôle n'a pas de physique) ; régler la butée avant `present k` ; envoyer `bend` à la presse seulement après
`{"evt": "following"}` du robot ; attendre `open` avant `retract k`.

**8. À inscrire dans `CLAUDE.md` (interfaces).** Le robot écrit la pose et `bendAngles` de la tôle tant qu'il la tient
(accord avec la demande 4 de B). Étape `vac_on` : champ `channels` (« ABCD », « BCD », « CD »). Étape `follow` : se
termine au paquet `phase = "open"` du canal 5 ; événements `following` puis `followed`. Une erreur abandonne le job,
le robot s'arrête sur place et garde la pièce.

**9. Réponse à la demande 1 de A (`DIE_TOP_Z = 1,0925`).** Possible côté robot : `check_reach.py` rejoué avec cette
valeur (presse décalée en mémoire de 92,5 mm, 6 emplacements de palette) passe sans rien changer (essai refait avec
les trajectoires finales sauf les 8 inclinaisons, ajoutées ensuite).

**10. Si tu acceptes la demande 6 de B** (flan 291,9 mm, ailes à 57,97 mm), préviens-moi : le canal B ne tient plus au
pli 1. Correctif d'une ligne chez moi (`CHANNELS_AT[0] = "CD"`), vérifié avec ces cotes.

## Mission C2

**11. Étape `vac_on` : champ `sheet`** (DEF de la tôle à tenir, `SHEET` par défaut) ; les événements `gripped` et
`released` portent `sheet`. À inscrire dans `CLAUDE.md`. L'ancien nom `part` n'est plus lu.

**12. `worlds/bending_cell.wbt` : activer l'automate.** La version générée à 22:14 a `controller "<none>"` sur
`DEF PLC` : relancer `python3 tools/gen_world.py` (sans `--no-plc`). Mon essai de production a été fait sur
`worlds/test_production.wbt`, copie de ce monde construite par `gen_world.build("cell_plc")` ; tu peux la supprimer.

**13. Arrêt en fin de production.** `cell_plc` reste au repos (colonne orange) une fois la pile vide. Pour un essai en
batch qui se termine seul : `CELL_PLC_QUIT=1 webots --batch ...` (code de sortie 1 si défaut).

## Tour 3

**14. À inscrire dans `CLAUDE.md` (interfaces).** Canal 1 : `{"cmd": "reset"}` (le robot abandonne le job, coupe le
vide et rentre à l'origine en rejouant à l'envers le trajet effectué) ; canal 2 : `{"evt": "reset_done"}`.

**15. Pour le README (agent B).** Après un défaut : corriger la cause, touche **A** (acquitter), puis **R**
(redémarrer), vue 3D active. R est refusé sans A. Le flan en cours est retiré de la cellule, la production reprend avec
le suivant.

**16. Presse sans commande d'arrêt (agent A).** Sur défaut, l'automate bloque le robot mais une course de pliage déjà
lancée se termine. Pour un arrêt réaliste il faudrait `{"cmd": "stop"}` côté presse.

**17. `worlds/test_production.wbt` et `worlds/test_fault_*.wbt`** sont des essais régénérables
(`python3 controllers/test_fault/test_fault.py --write-worlds`) : à exclure du commit si tu préfères.

## Tour 4 (Z)

**18. Tenue de la prise sur l'aile au pli 2 du Z : à trancher.** C'est la seule prise géométriquement possible avec le
VGP20 (par dessous l'aile pendante gêne, par dessus le poignet rencontre le coulisseau), mais elle n'engage qu'un canal
(4 ventouses). Calculé avec la fiche (60 %, 450 mm² par ventouse) : le moment de décollement demandé atteint 0,86 fois
la capacité, soit un coefficient de 1,16 : insuffisant pour une cellule réelle. La simulation ne le montre pas (pas de
vide). Options détaillées dans `report_C4.md` : âme du Z d'environ 235 mm (prise par dessous, ma préférence), aile
d'environ 120 mm, outil étroit, ou pli 2 sans suivi.

**19. Dépose du Z (à valider).** Âme inclinée de 18°, posée sur le bord de l'aile du bas et l'angle de l'aile du haut,
pièces emboîtées âme sur âme d'une couche à l'autre, colonnes à x = +0,19 / -0,03 / -0,25 autour de `PALLET` (3 cm plus près que
le U, les emplacements éloignés étaient en limite de portée).

**20. À inscrire dans `CLAUDE.md`.** `--part=U|Z` en `controllerArgs` (déjà écrit par `gen_world.py`) est lu par le robot
et l'automate ; l'automate refuse en défaut des flans d'une autre pièce. Étape `joint` : champ facultatif `speed` (0 à
1). Déroulé du Z : pli 1 comme le U → pose au centrage → prise de l'aile par le côté (canal A) → demi-tour du poignet,
pli 2 → retour au centrage, pièce retournée → prise de l'âme par dessus (CD) → palette.

## Tour 5

**21. Âme du Z : 235 mm ne suffisent pas, passer à 275 mm.** Dans `layout.py` :
`PART_BLANK_W = {"U": 0.300, "Z": 0.395}`, puis régénérer `bending_cell_Z.wbt` (agent B). Au pli 2 le poignet, droit sous
la prise, s'enfonce de 29 mm dans la table de la presse avec 235 mm ; il faut au moins 267 mm. Aucun code à changer :
la prise et la palette du Z se calculent d'après cette largeur (validé sur une copie du projet, voir `report_C5.md`).
