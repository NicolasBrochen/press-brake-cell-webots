# Mission agent A — presse plieuse

Construire une presse plieuse hydraulique / électrique compacte (35 t, 1250 mm), procédurale pour l'instant
(la CAO du fabricant viendra plus tard et devra pouvoir la remplacer sans changer les interfaces).

1. `protos/PressBrake.proto` : bâti en C (deux flasques, traverse), table avec matrice en V (`DIE_V`, `DIE_ANGLE`
   de `layout.py`, longueur `BEND_LENGTH`), coulisseau (tablier supérieur) portant le poinçon (rayon `PUNCH_RADIUS`),
   butée arrière à deux doigts (axes X = profondeur +y, R = hauteur), pupitre, barrière immatérielle / laser de
   sécurité stylisés. Devices : `LinearMotor "ram motor"` (+ PositionSensor "ram sensor", position = hauteur de la
   pointe du poinçon au-dessus du dessus de la matrice), `"backgauge x motor"`, `"backgauge r motor"` (+ sensors),
   Emitter `"press_tx"` (canal 4), Emitter `"ram_tx"` (canal 5), Receiver `"press_rx"` (canal 3). Champs : translation,
   rotation, name, controller. Origine du PROTO : sol, au milieu de la longueur de pliage, ligne de pli en y = 0 du
   PROTO, dessus de matrice à z = `DIE_TOP_Z` (le monde placera le PROTO en (PRESS_X, PRESS_BEND_Y, 0)).
2. `controllers/press_brake/press_brake.py` : cycle d'un pli sur commande (interfaces du CLAUDE.md) : descente rapide
   jusqu'au point de pincement (pointe à SHEET_T au-dessus de la matrice) -> `pinched` -> descente lente RAM_BEND
   jusqu'à la pénétration de l'angle demandé (utiliser `bending.penetration_for_angle` de l'agent B ; tant qu'il
   n'existe pas, une fonction locale provisoire clairement marquée) -> `bent` -> décompression, remontée -> `open`.
   Diffuser `{"ram": ..., "k": n}` sur le canal 5 à chaque pas pendant le pli. Butée arrière : `backgauge`.
   Profils de vitesse sans à-coups (pas de saut de vitesse).
3. `worlds/test_press.wbt` + un petit superviseur de test qui envoie 2 plis et vérifie les événements et les temps.
4. Rapport `docs/report_A.md`.

## Mise à jour (maître) : CAO réelle de la presse
L'utilisateur a fourni la CAO : `cad/amada/Amada 100-3 Bending Machine.stp` (presse Amada 100 t / 3 m, 942 solides,
unités mm, axe y du STEP = vertical, z = longueur de pliage, x = profondeur). Noms hongrois : `Medve` = coulisseau
(ram, avec brides de poinçon `Akas`), `asztal` = table (porte-matrices `matricatartó`), `ütköző` = doigts de butée,
`X motor` / `X tengely` / `vezető` / `z tengely` = axes de la butée arrière, `jobb/bal oldal` = flasques, `ajtó` /
`Doboz` = armoire, `Vezérlő konzol` = pupitre, `plexi` = protections. Couleurs Amada portées par le STEP.
Le PROTO `PressBrake` doit maintenant être généré depuis ce STEP par `tools/amada_to_meshes.py` (même méthode que
`/home/nico/projets/tournage-webots/tools/haas_vf1_to_meshes.py` : groupes rigides static / ram / backgauge X / R,
un OBJ par groupe x couleur, décimation, JSON des pivots), en gardant exactement les interfaces décrites plus haut
(devices, champs, origine). Poinçon et matrice absents du STEP : les ajouter en procédural (V16, 88 deg). Abandonner
le bâti procédural. `BEND_LENGTH` passe à 3.10 m dans `layout.py`. Modèle communautaire sans licence connue : ne
rien publier, noter la source dans l'en-tête du PROTO.
