# Tour 4 (maître) — vidéo du cycle et nouvelle pièce (profilé en Z)

`layout.py` a maintenant un catalogue `PARTS` ("U" actuel, "Z" nouveau) ; `BENDS = PARTS[PART]`, `PART` réglable par
la variable d'environnement `BENDING_PART`. Chaque pli porte un champ `dir` (+1 = comme le U, -1 = aile de l'autre
côté : la tôle doit être retournée entre les plis). La production en U doit rester intacte (non-régression).

## Agent A — vidéo du cycle (U)
Faire une vidéo MP4 d'un cycle complet d'une pièce en U dans Webots Windows avec rendu (tu es autorisé à lancer Webots
Windows pour ça, dans ton propre dossier de build, sans fermer la fenêtre déjà ouverte par l'utilisateur) : superviseur
d'enregistrement (`movieStartRecording`, 1920 x 1080, 25 i/s — période multiple de 8 ms —, qualité 90) avec 3 ou 4
plans de caméra fixes ou en déplacement doux (vue d'ensemble, presse de près pendant un pli avec suivi de tôle, palette),
légende discrète des étapes. Sortie : `docs/cycle_U.mp4` (+ une image `docs/cycle_U.jpg`). Vérifier la vidéo (durée,
taille, quelques images extraites et regardées). Rapport : docs/report_A4.md. Ensuite, quand B et C auront fini le Z,
même chose pour `docs/cycle_Z.mp4`.

## Agent B — géométrie et tôle pour le Z
`bending.py`, `BentSheet.proto` (angles de pli signés, ou champ `bendDirs`), `follow_pose`/`sheet_pose_on_press` pour
un pli de direction -1 (pièce retournée sur la matrice), `flat_pattern` ; tests étendus aux deux pièces ;
`gen_world.py` : générer aussi `worlds/bending_cell_Z.wbt` (BENDING_PART=Z). Rapport : docs/report_B4.md.

## Agent C — robot et automate pour le Z
Séquence du robot pour le Z (`cell_poses.py`) : retournement de la tôle entre les plis (par le poste de centrage ou
une reprise), prise par dessous ou par dessus selon ce que la géométrie permet ; `check_reach.py` sur les deux pièces ;
`cell_plc.py` piloté par `layout.PART`. Production complète en batch des deux mondes (6 pièces chacun, 0 défaut,
0 contact). Se coordonner avec B (interfaces de `bending.py`). Rapport : docs/report_C4.md.
