# 0005 : recherche d'une personne par le petit drone, évitement calculé à bord du Raspberry Pi

**Décision (08/12/2026)** : une fois largué (décision 0004), le petit drone part vers la position
signalée d'une personne immobile au sol. Il contourne les obstacles (arbres) en route, la cherche
avec sa caméra avant, puis revient se placer 2 m sous isep_vtol, qui l'attend en stationnaire.
Le contournement est calculé par le nœud `mini_mission` et non par ArduCopter.

**Déroulé** (`isep_mission/mini_state_machine.py`) :
1. `STABILIZE` : THROW reprend le petit drone après l'ouverture de la soute (au moins 3 s, vitesse
   verticale sous 0,5 m/s) ;
2. `GUIDED`, puis `DESCEND` à 2 m : sous les houppiers, où le LiDAR ne voit que les troncs ; la
   caméra (inclinée de 15° vers le bas) voit une personne debout. Premier essai à 4 m, le 08/12/2026 :
   le drone volait dans les houppiers (bas à 2,6 m), où chaque arbre fait un disque de 2 m de rayon ;
   il s'est coincé entre deux arbres, à 1,1 et 1,4 m de chacun ;
3. `TRANSIT` : vol vers la position signalée (paramètres `person_lat`, `person_lon`), en consignes de
   vitesse, nez dans la direction de vol : la caméra regarde où le drone va ;
4. personne confirmée sur 5 images de suite → `CLIMB` à la verticale jusqu'à 2 m sous isep_vtol ;
   arrivé à 6 m de la position signalée sans l'avoir vue → `SEARCH`, tour sur place par pas de 30°,
   puis `CLIMB` même sans l'avoir trouvée ;
5. `JOIN` puis `HOLD` : 2 m sous isep_vtol, qu'il suit tant qu'isep_vtol reste au-dessus de 10 m.
Toute sortie de GUIDED (pilote, failsafe) ou tout désarmement fait passer en `MANUAL` : plus aucun ordre.

**Pourquoi pas l'évitement d'ArduCopter.** Essayé d'abord : LiDAR 360° envoyé en
`OBSTACLE_DISTANCE` (`proximity_bridge`), `OA_TYPE 1` (BendyRuler), `GUID_OPTIONS 64`. La proximité
est bien reçue (ArduCopter refusait d'armer à cause des parois de la soute, d'où
`min_range_m 0.6`), mais une fois en GUIDED, le petit drone ne bougeait pas vers sa consigne : le
calcul de BendyRuler ne rendait aucun résultat dans cette simulation, sans message d'erreur.
Plutôt que de chercher la cause dans ArduCopter, l'évitement est écrit en Python
(`isep_mission/avoidance.py`), testé sans simulateur, et facile à régler :
- on part de la direction de la personne, puis on essaie des écarts de 10° en 10° jusqu'à 170°,
  alternativement à gauche et à droite, en commençant par le côté choisi au tour précédent (pas
  d'hésitation devant un obstacle large) ;
- une direction est libre si aucun point du LiDAR n'est à moins de 1,8 m du segment de 6 m devant
  le drone ; un obstacle déjà à moins de 1,8 m interdit toute direction à moins de 75° de lui ;
- 2,5 m/s en route libre, 1,2 m/s à moins de 3,5 m d'un obstacle, arrêt si tout est bouché.
Le filet de sécurité d'ArduCopter reste actif (`AVOID_ENABLE` par défaut, `AVOID_MARGIN 1.0`) :
il freine la consigne de vitesse à moins de 1 m d'un obstacle, même si `mini_mission` se trompe.

**Essais du 08/12/2026** (mission 02, sans interface) :
- personne vue à travers la rangée d'arbres, à ~35 m (gilet de 2 x 3 pixels), confirmée sur 5 images,
  montée puis `HOLD` : 2,09 m sous isep_vtol, à 2 cm près à l'horizontale (positions Gazebo) ;
- détecteur coupé : traversée des arbres en 50 s, écarts de ±10° seulement, aucun contact, tour
  complet dans la zone, puis retour sous isep_vtol ;
- premier réglage du détecteur (saturation ≥ 150) : des taches brun-orangé de la texture d'herbe
  passaient une image sur deux. Seuils relevés (saturation ≥ 215, luminosité ≥ 140) d'après les
  images enregistrées (paramètre de lancement `snapshot_dir`).

**Pourquoi une recherche par la couleur.** La personne porte un gilet orange. Le détecteur
(`isep_perception/detector.py`, `detect_person`) garde la plus grande tache orange (HSV) de l'image
et vérifie qu'elle est plus haute que large. C'est suffisant en simulation, et la même chaîne
(caméra → `/isep_mini/person` → machine à états) accueillera un détecteur de personnes appris
(YOLO ou équivalent) sur le vrai drone, sans autre changement.

**En simulation.** Six arbres (tronc de 3 m, houppier de 2,2 m de rayon) barrent la route entre
le point de largage et la personne (`isep_runway.sdf`, modèle `personne` en 55 m E, 105 m S du
départ). La position signalée au lancement (`PERSON_REPORTED`, `sim.launch.py`) est décalée de
5 m de la vraie : la caméra doit la trouver.

**Risques à lever avant le vol.**
- Un LiDAR 360° sur un quad de 70 g n'est pas réaliste : sur le vrai petit drone, il faudra des
  capteurs de distance légers (ToF), ou une détection d'obstacles par la caméra.
- La caméra et le calcul (détection, évitement) demandent une liaison vidéo et MAVLink avec le
  Raspberry Pi, ou un calculateur à bord du petit drone.
- L'évitement ne connaît que ce que le LiDAR voit à l'instant : pas de mémoire des obstacles, il
  peut tourner autour d'un obstacle en U.
- Gilet orange : la détection par la couleur ne vaut que pour cette simulation.
- 2 m, c'est la hauteur d'une tête : la recherche s'arrête à 6 m de la position signalée, mais si
  la personne est sur la route, le LiDAR (à hauteur de visage) la verra comme un obstacle sans
  garantie d'écart. Sur le vrai terrain, voler plus haut là où il n'y a pas d'arbres.
