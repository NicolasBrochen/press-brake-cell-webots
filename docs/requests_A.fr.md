# Demandes de l'agent A (presse) à la session maître

**0. PRIORITÉ : `RAM_OPEN = 0.20` dépasse ce que la CAO permet.** Avec le poinçon de 150 mm et la matrice de 46 mm, le
coulisseau Amada ne s'ouvre proprement que jusqu'à **69 mm** ; il entre dans les corps de vérin dès 74 mm et traverse
les capots dès 159 mm. La simulation tourne quand même (axes cinématiques). Contrainte qui dimensionne le choix : après
chaque pli, l'aile arrière (environ 62 mm extérieur, demande 6 de B) doit repasser sous la pointe du poinçon à
l'évacuation, donc 69 mm ne laisse qu'environ 7 mm. À demander à C : la marge nécessaire à son dégagement. Choix :
(a) garder 0,20 et accepter les pénétrations ; (b) `RAM_OPEN = 0.068`, marge très faible ; (c) je raccourcis le poinçon
(chaque mm retiré au poinçon ou à la matrice ajoute 1 mm d'ouverture propre ; environ 110 mm de poinçon donnerait
109 mm), avec moins de place pour le préhenseur (C devra revérifier). Pour (a) ou (b) rien à reconvertir : régénération
du point 6. Pour (c), conversion complète depuis le STEP.

**1. Hauteur de matrice : `DIE_TOP_Z` à trancher.** Avec la CAO Amada, le dessus du porte-matrice est à 1,047 m du sol ;
avec la matrice (46 mm), la cote naturelle du dessus de matrice est **1,0925 m**. Avec `DIE_TOP_Z = 1.00` (valeur
actuelle, respectée), la machine est enfoncée de 93 mm dans le sol, comme en fosse. Soit tu gardes 1,00, soit tu passes
à 1,0925 (à faire valider par C), puis tu régénères le PROTO (point 6).

**2. Encombrement pour `gen_world.py` et la cellule** (repère monde, `DIE_TOP_Z = 1.00`) : hors tout x -2,28 à +2,04,
y 0,02 à 2,47, z -0,09 à 2,93. Le pupitre (x -2,28 à -1,81, y 0,02 à 0,49, z 1,14 à 1,76) avance vers le robot côté
gauche. La rampe d'éclairage (x -0,49 à +0,70, à partir de y 0,34, z 2,09 à 2,93) surplombe la zone robot : à
transmettre à C, avec la face avant de la table à y = 0,94 (sous z = 0,89). La pédale du STEP est retirée (elle tombait
sous la table de centrage).

**3. Cote de butée minimale pour un pli : 60 mm.** Le talon CAO des doigts dépasse de 50 mm devant la face d'appui. La
presse refuse un `bend` si `x < 0.060`. `BENDS.dist = 0.060` passe, tout juste. Si tu acceptes la demande 6 de l'agent B
(`dist` ≈ 57,97 mm), **préviens-moi avant** : il faudra raccourcir le talon dans le convertisseur.

**4. Angle de la commande `bend` (à confirmer, CLAUDE.md à préciser).** `{"cmd": "bend", "k": n, "angle": a}` : `a` est
l'angle **intérieur** voulu après retour élastique (pi = plat), comme dans `bending.py`. L'automate envoie
`bending.interior_from_bend(BENDS[k]["angle"])`. `k` : la presse le renvoie tel quel.

**5. Compléments d'interface à inscrire dans CLAUDE.md.** Canal 4 : `{"evt": "ready"}` au démarrage,
`{"evt": "error", "cmd", "msg"}` pour toute commande refusée, `k` répété dans `pinched` / `bent` / `open`. Canal 3 :
champ optionnel `r` de `backgauge`. Canal 5 : champs `phase` et `v` en plus ; la presse diffuse aussi à la remontée,
tout auditeur passe par `bending.BendTracker`. Verrouillages : pas de `bend` pendant un cycle, un mouvement de butée ou
avec `x < 0.060` ; pas de `backgauge` entre `bend` et `bent` ; `x < 0.060` seulement coulisseau ouvert et avec
`r >= 0.012`.

**6. Régénération.** Après un changement de `layout.py`, de `press_geometry.py` ou de `bending.DIE_SHOULDER_RADIUS` :
`python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json` (stdlib). Cette
commande remplace `gen_proto.py`, supprimé (à signaler à B, qui le cite). Si le convertisseur répond qu'une cote a
changé (`finger_x`, `punch_h`, `die_body_h`), relancer la conversion complète depuis le STEP (voir son en-tête).

**7. Licence : à faire avant ton commit.** `protos/meshes/amada/` dérive d'un modèle communautaire sans licence connue.
`.gitignore` exclut `cad/` mais **pas** ce dossier : sans ajout de la ligne `protos/meshes/amada/`, les maillages seront
committés. Ne les inclure dans aucun dépôt ou export public.

**8. (Mission A2) Verrouillage à ajouter aux « Décisions du maître ».** Avec `RAM_OPEN = 0.105`, un doigt relevé sous le
poinçon le toucherait : pour `x < 0.060`, la presse exige `0.012 <= r <= 0.0897` et répond `error` sinon. Les demandes
0 et 1 sont closes (appliquées, voir `report_A2.md`).
