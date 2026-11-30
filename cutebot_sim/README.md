# cutebot_sim

Simulation avec Nav2 : lidar simule, slam_toolbox, Nav2.

```
ros2 launch cutebot_sim simulation.launch.py
```

## Objectif

Le robot doit explorer la piece **tout seul** et en faire la carte, avec :

- **slam_toolbox** : construit la carte `/map` a partir du lidar ;
- **Nav2** : calcule un chemin vers un objectif en evitant les murs ;
- **explore_lite** (`m-explore-ros2`) : choisit automatiquement le prochain objectif
  (les frontieres entre zones connues et inconnues) et l'envoie a Nav2.



## Reperes

`monde` et `odom` : voir [cutebot_teleop](../cutebot_teleop/README.md).
Fonctionnement de `lidar_sim` : voir [explications_lidar_sim.md](../cutebot_teleop/explications_lidar_sim.md).

Arbre des reperes (TF) :

```
map ──► odom          (slam_toolbox : corrige la derive de l'odometrie)
odom ──► monde        (lidar_sim, fixe : ou est le coin de la piece, vu depuis le point de depart)
odom ──► base_link    (lidar_sim, bouge : position du robot depuis son demarrage)
base_link ──► laser_scan   (fixe : le lidar est au centre du robot)
```
