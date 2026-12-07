# SIMC_ROS2_LiDAR

Exploration autonome d'une pièce par un Cutebot Pro équipé d'un lidar, sous ROS 2 Humble.

```
cutebot_teleop  ──►  cutebot_sim  ──►  cutebot_irl
 (clavier)           (simulation        (vrai robot)
                      autonome)
```

| Dossier | Contenu |
|---|---|
| `cutebot_teleop` | turtlesim + lidar simulé, pilotage au clavier, nuage de points fait main |
| `cutebot_sim` | même simulation, exploration autonome : slam_toolbox (carte), Nav2 avec SmacPlanner2D (chemins), explore_lite (choix des objectifs) |
| `cutebot_irl` | vrai robot, en cours : roues par radio micro:bit (pilotage et odométrie fonctionnels), lidar LD06 par WiFi avec un ESP32 (à essayer) |
| `m-explore-ros2` | explore_lite, absent d'apt pour Humble : copie de [robo-friends/m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) (`326cf8a`), sans modification sauf `map_merge` désactivé (`COLCON_IGNORE`) |

## Lancer

Depuis le workspace (`~/Projet_ROS2`, pas depuis `src/`) :

```
colcon build
source install/setup.bash
ros2 launch cutebot_teleop simulation.launch.py   # ou cutebot_sim
```

Pour le vrai robot, voir [cutebot_irl](cutebot_irl/README.md).

## À installer

Ubuntu 22.04 (ou WSL2), ROS 2 Humble desktop, colcon, slam_toolbox, navigation2 et nav2_bringup, xterm, git.
Pour le vrai robot : python3-serial, teleop_twist_keyboard, et usbipd-win côté Windows.
