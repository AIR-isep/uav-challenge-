# 0004 : largage du petit drone en stationnaire

**Décision (05/12/2026)** : le petit drone (quad ArduCopter) voyage dans le cône sous le fuselage d'isep_vtol,
retenu par un verrou sur `SERVO13`. isep_vtol le largue en stationnaire. Le petit drone est mis au
sol en mode `THROW` (type « Drop »), point de départ verrouillé, et reste **désarmé** dans la soute.
Juste avant d'ouvrir le verrou, `isep_mission` l'arme (moteurs arrêtés) : il démarre ses moteurs
quand il détecte sa chute, se stabilise et tient sa position sans changer de mode (`THROW_NEXTMODE 18`).

**Révision (05/12/2026, soir) : armement au largage et non plus au sol.** Armé dès le sol, le petit
drone détectait une fausse chute à chaque essai simulé : en repassant en drone, isep_vtol prend
jusqu'à 15 m puis redescend en freinant, au-dessus de 5 m/s. Le petit drone démarrait ses moteurs
dans la soute, restait plaqué dans le cône à l'ouverture du verrou et rentrait avec isep_vtol.
`THROW_ALT_MAX` ne suffit pas : le déclenchement a lieu entre 40 et 55 m, à la hauteur du
stationnaire. Conséquence pour le vrai drone : **il faut une liaison MAVLink entre le Raspberry Pi
et le petit drone** (fil ou radio), paramètre `mini_url` d'`isep_mission`. Sans `mini_url`, la soute
s'ouvre directement, comme avant. Le point de départ est verrouillé au sol (`MAV_CMD_DO_SET_HOME`) :
sinon ArduCopter le déplace à l'armement, le petit drone se croit à 0 m, sous `THROW_ALT_MIN`, et
tombe sans démarrer.

**Quand larguer.** `isep_mission` ouvre le verrou une seule fois, quand toutes ces conditions
tiennent depuis 3 s :
- le drone est déjà passé en avion pendant la mission (pas de largage pendant le décollage vertical) ;
- il est revenu en stationnaire (`ExtendedState.vtol_state` = MC) ;
- il est à 10 m au moins au-dessus du départ ;
- sa vitesse horizontale est sous 1 m/s et sa vitesse verticale sous 0,5 m/s ;
- aucun failsafe n'a pris la main.

La mission `02_largage_mini.waypoints` reprend la trajectoire A (points 2 à 5, en avion), puis
`DO_VTOL_TRANSITION` vers le stationnaire, et `LOITER_UNLIM` à 40 m à mi-chemin entre le point 5
et la base : isep_vtol attend le retour du petit drone (décision 0005), le pilote termine par RTL. Le stationnaire est placé sur le retour vers la base : en
repassant en drone, isep_vtol dépasse son point de 130 à 175 m en freinant. Placé au point 4 de A
(300 m du départ), ce dépassement sortait de la géofence (`FENCE_RADIUS 300`) et déclenchait un RTL.

**Pourquoi le mode THROW.** Il existe dans ArduCopter pour ce cas (`THROW_TYPE 1`, largage depuis
un autre aéronef). Le petit drone n'a pas besoin de liaison avec isep_vtol pour savoir qu'il est
libéré. La détection ne fonctionne qu'au-dessus de `THROW_ALT_MIN` (5 m au-dessus du départ).

**Pourquoi rester en THROW.** Essayé en simulation, largage à 17 m : en restant en THROW, le petit
drone perd 4 m puis tient son point à 3 cm près. En `GUIDED`, la consigne d'altitude part de la
vitesse de chute (7 m/s) et ne freine que lentement : 10 m perdus. En `LOITER`, sans radio, le
manche de gaz en bas le fait descendre jusqu'au sol. On passe en GUIDED depuis la station sol une
fois le petit drone stabilisé.

**En simulation.** isep_vtol porte une liaison `DetachableJoint` vers isep_mini. Le nœud
`release_sim_bridge` lit la sortie `SERVO13` sur `/mavros/rc/out` et rompt la liaison par le topic
`/isep_vtol/release/detach`. Le largage passe ainsi par la même sortie que sur le vrai drone, quel
que soit l'émetteur de l'ordre.

**Risques à lever avant le vol.**
- Liaison Raspberry Pi ↔ petit drone à choisir et à câbler (voir la révision ci-dessus).
- Le souffle des hélices d'isep_vtol sur le petit drone n'est pas simulé.
- Le verrou qui retient le petit drone dans le cône n'est pas encore dessiné dans la CAO.
