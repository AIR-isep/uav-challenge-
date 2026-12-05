# STL du petit drone (isep_mini)

Déposer ici le STL du petit drone, puis dans `config/isep_mini.yaml` :

1. `mesh.file` : nom du fichier (par exemple `isep_mini.stl`) ;
2. `mesh.scale` : 0.001 si le STL est en mm ;
3. `mesh.origin_mm` : point du STL au centre du drone (croisement des bras) ;
4. `mesh.rpy_deg` : rotation qui amène l'avant du drone sur +X et le haut sur +Z ;
5. `frame` (entre-axe, hélices, hauteur du plan des hélices), `mass`, `propulsion` : valeurs du vrai drone.

Puis `python3 ros2_ws/src/isep_description/scripts/generate_model.py` : le script vérifie que la
boîte englobante du STL, réunie aux disques d'hélice décrits dans `frame`, tient dans le cône
sous isep_vtol sans toucher de paroi et peut en sortir par le bas, et refuse de générer sinon.
Place disponible (marge de 2 mm comprise) : au plus 111 x 111 x 20, 100 x 100 x 40 ou 89 x 89 x 60 mm.

Les STL sont stockés avec Git LFS (voir `.gitattributes`).
