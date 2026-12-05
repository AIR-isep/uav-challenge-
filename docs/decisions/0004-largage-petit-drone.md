# 0004 : largage du petit drone en stationnaire

**Décision (05/12/2026)** : le petit drone (quad ArduCopter) voyage dans le cône sous le fuselage d'isep_vtol,
retenu par un verrou sur `SERVO13`. isep_vtol le largue en stationnaire. Le petit drone est armé
au sol en mode `THROW` (type « Drop », moteurs arrêtés) : il démarre ses moteurs quand il détecte
sa chute, se stabilise et tient sa position sans changer de mode (`THROW_NEXTMODE 18`).

**Quand larguer.** `isep_mission` ouvre le verrou une seule fois, quand toutes ces conditions
tiennent depuis 3 s :
- le drone est déjà passé en avion pendant la mission (pas de largage pendant le décollage vertical) ;
- il est revenu en stationnaire (`ExtendedState.vtol_state` = MC) ;
- il est à 10 m au moins au-dessus du départ ;
- sa vitesse horizontale est sous 1 m/s et sa vitesse verticale sous 0,5 m/s ;
- aucun failsafe n'a pris la main.

La mission `02_largage_mini.waypoints` contient ce stationnaire : `DO_VTOL_TRANSITION` vers le
stationnaire, puis `LOITER_TIME` de 20 s à 25 m.

**Pourquoi le mode THROW.** Il existe dans ArduCopter pour ce cas (`THROW_TYPE 1`, largage depuis
un autre aéronef). Le petit drone n'a pas besoin de liaison avec isep_vtol pour savoir qu'il est
libéré. La détection ne fonctionne qu'au-dessus de `THROW_ALT_MIN` (5 m).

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
- La détection de THROW s'arme aussi sur une vitesse au-dessus de 5 m/s avec une descente au-delà
  de 0,5 m/s et une accélération inférieure à 1 g. Une descente rapide en croisière pourrait donc
  démarrer les moteurs du petit drone dans la soute. À vérifier dans les logs de vol simulés
  (message `throw detected`) avant tout essai réel.
- Le souffle des hélices d'isep_vtol sur le petit drone n'est pas simulé.
- Le verrou qui retient le petit drone dans le cône n'est pas encore dessiné dans la CAO.
