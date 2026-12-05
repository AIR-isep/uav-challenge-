# Le modèle Gazebo isep_vtol

## D'où il vient

```
cad/fusion/fuselage_V1.f3d --(export STL, mm)--> isep_description/models/isep_vtol/meshes/drone_simulation.stl
                                                         |
config/isep_vtol.yaml (masses, moteurs, gouvernes, capteurs) |
                     |                                   |
        scripts/generate_model.py  --------------------->  models/isep_vtol/model.sdf
                     \------------------------------------> ardupilot/params/generated/isep_vtol_servos.param
```

Le STL sert **uniquement à l'apparence**. La physique vient de `isep_vtol.yaml` : masse et inerties,
collisions en boîtes simples, portance par le plugin `LiftDrag` (aile centrale, deux panneaux
extérieurs avec ailerons, deux panneaux du V), poussée par deux « pales » `LiftDrag` par hélice
(méthode des modèles officiels ArduPilot).

## Repères

| | Fusion 360 (le STL, `isep_vtol.yaml`) | Gazebo (`model.sdf`) |
|---|---|---|
| Unité | mm | m |
| Origine | pointe du nez | centre de gravité |
| Avant | −Y | +X |
| Gauche | +X | +Y |
| Haut | +Z | +Z |

Les positions de `isep_vtol.yaml` se lisent directement dans Fusion (Inspecter > Mesurer).

## Mettre à jour après une modification de la CAO

1. Fusion : clic droit sur le corps > Enregistrer en tant que maillage > STL, unités mm. Remplacer `meshes/drone_simulation.stl` (et `cad/export/`).
2. Si les nacelles, le moteur arrière ou les gouvernes ont bougé : mettre à jour `pivot_mm`, `hinge_mm`, `cp_mm`.
3. Si le cône du petit drone a bougé ou changé de taille : mettre à jour `payload.pos_mm` (le script refuse de générer si le petit drone touche une paroi).
4. Fusion > Inspecter > Propriétés sur l'assemblage complet : reporter masse, centre de gravité et inerties dans `mass:` (attention à l'ordre des axes, voir le tableau ci-dessus).
5. `python3 ros2_ws/src/isep_description/scripts/generate_model.py`, puis refaire la validation de [simulation.md](simulation.md#valider-le-modèle-isep_vtol).

## Petit drone largué (isep_mini)

Un petit quad (ArduCopter) voyage dans le cône sous le fuselage, une soute ouverte vers le
bas, et isep_vtol le largue en stationnaire (voir [décision 0004](decisions/0004-largage-petit-drone.md)).

```
config/isep_mini.yaml --+
                         +--> scripts/generate_model.py --> models/isep_mini/model.sdf
config/isep_vtol.yaml ---+   (section payload)         --> pose d'isep_mini dans worlds/isep_runway.sdf
                                                        --> liaison DetachableJoint dans isep_vtol/model.sdf
```

- **Taille.** Le script vérifie que le petit drone, hélices comprises et gonflé de
  `payload.margin_mm`, ne touche aucune paroi du STL d'isep_vtol, et que le couloir sous lui est
  dégagé jusque sous l'avion (il peut sortir par le bas). Sinon, il **refuse de générer**. Le cône
  du STL actuel fait environ 180 mm de diamètre à la base, 100 mm au plafond plat, 100 mm de haut,
  axe à 150 mm du nez : avec 2 mm de marge, une enveloppe carrée de 111 x 111 x 20 mm au plus
  (100 x 100 x 40 ou 89 x 89 x 60 mm). Le gabarit provisoire (quad 2", 101 x 101 x 22 mm) laisse
  4 mm de jeu.
- **Son STL.** Le déposer dans `models/isep_mini/meshes/`, puis renseigner `mesh` dans
  `isep_mini.yaml` (fichier, origine, rotation) : voir `models/isep_mini/meshes/README.md`.
  Sans STL, le drone est dessiné en formes simples.
- **Masse.** `mass.total_kg` d'isep_vtol (4,3 kg) inclut le petit drone (70 g pour le gabarit) :
  le CG visé est celui du drone chargé. Après largage, le CG bouge de moins de 2 mm.
- **Collisions.** Les boîtes de collision d'isep_vtol sont évidées sur la soute et sur toute la
  hauteur en dessous : le petit drone sort par le bas sans rien toucher.
- **Verrou.** `SERVO13` (fonction 0, 1100 fermé, 1900 ouvert), commandé par `DO_SET_SERVO`.

## Hypothèses à confirmer

| Donnée | Valeur utilisée | Pourquoi c'est important | Comment la mesurer |
|---|---|---|---|
| Centre de gravité | 200 mm du nez | Mesuré sur le STL : quart de corde moyenne à 198 mm. Avec l'empennage, le point neutre est estimé vers 220 mm. **À 285 mm (ancienne CAO), le drone serait instable en tangage.** | pesée sur deux balances, ou Fusion avec matériaux réels |
| Poussée max par moteur | 26 N (EMAX ECOII 3115 800KV, 10x6, 6S) | En stationnaire, chaque nacelle avant porte 17,4 N, soit 67 % du max : 33 % de marge pour manœuvrer | banc d'essai (`bench/`) |
| Inerties | Ixx 0,25 ; Iyy 0,27 ; Izz 0,52 kg·m² | réglage des gains de stabilisation | Fusion > Propriétés |
| Hélice arrière / empennage | en VTOL, le disque de 10" passe ~2 cm derrière et ~4 cm sous le bord de fuite du V (en croisière, il est 20 cm derrière) | risque de contact ou de perturbation | vérifier dans Fusion avec le moteur suspendu |
| Courant moteur | ESC 40 A | une 3115 sur 6S en 10" peut dépasser 40 A à pleins gaz | banc d'essai, à pleins gaz |
| Train d'atterrissage | 4 points fictifs 40 mm sous le fuselage | contact au sol en simulation | à dessiner dans la CAO |
| Verrou de la soute | aucun dans le STL : le cône est ouvert en bas | retenir le petit drone jusqu'au largage | dessiner le verrou (SERVO13) dans la CAO |
| Petit drone | gabarit quad 2", 70 g, 0,6 N par moteur ; gains de lacet réduits (`isep_mini_gz.param`) | taille, poussée, inerties, réglage | son STL, sa fiche technique, puis AUTOTUNE |
| Masse au décollage | 4,3 kg, dont 250 g prévus pour le second drone au dimensionnement | avec un petit drone de 70 g, environ 4,1 kg | pesée |

## Limites connues

- Les gouvernes ne sont pas visibles (STL d'un seul bloc). Exporter les ailerons et le V séparément pour les voir bouger.
- La traînée du plugin `LiftDrag` est proportionnelle à l'incidence, sans traînée de forme : la puissance de croisière simulée est optimiste.
- Le mixage moteur est une matrice personnalisée (`Q_FRAME_CLASS 15`) générée depuis la géométrie : voir [décision 0002](decisions/0002-tilt-tri.md). Si le CG ou la position des moteurs change, régénérer et recopier le script.

## Vérification visuelle

Positions générées (repère Gazebo) superposées au STL : nacelles en rouge, gouvernes en vert,
centres de poussée aérodynamique en triangles, capteurs en étoiles, train fictif en carrés bleus,
centre de gravité en croix.

![modèle](img/isep_vtol_repere_gazebo.png)
