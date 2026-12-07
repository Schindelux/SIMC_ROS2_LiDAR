# cutebot_irl

Exploration et cartographie d'une pièce avec le vrai Cutebot Pro.

## Architecture

```
moteurs + encodeurs ── micro:bit R ◄──radio──► micro:bit O ◄──USB──► odom ──► /odom, TF odom → base_link
                                                                      ▲
                                                                  /cmd_vel (Nav2 ou clavier)

LD06 ──UART──► ESP32 ──WiFi (TCP)──► lidar_read ──► /scan ──► slam_toolbox ──► /map
```

| Nœud | Rôle |
|---|---|
| `odom` | lit les encodeurs, publie `/odom` et la TF, envoie `/cmd_vel` aux moteurs |
| `lidar_read` | lit le lidar par WiFi et publie `/scan` |
| `slam_toolbox` | construit la carte et corrige la dérive de l'odométrie |
| Nav2 | calcule les chemins et évite les murs |
| `explore_lite` | choisit les objectifs, comme dans `cutebot_sim` |

Repères (TF) :

```
map ──► odom          (slam_toolbox)
odom ──► base_link    (odom)
base_link ──► laser   (fixe : lidar au centre des roues, 6 cm au dessus de l'axe)
```

Messages des micro:bit (groupe radio 201, 19 caractères max, série à 115200 bauds) :

| Message | Sens | Contenu |
|---|---|---|
| `M1,M2` | robot → PC | rotation cumulée des roues gauche et droite, en degrés, environ 8 fois par seconde |
| `S,M,g,d` + `\r` | PC → robot | puissance des roues gauche et droite, de -100 à 100 % |

## Lancer

1. Brancher la micro:bit O, puis dans PowerShell (BUSID donné par `usbipd list`, ligne `0d28:0204`) :
   ```
   usbipd attach --wsl --busid <BUSID>
   ```
2. Dans Ubuntu, à refaire à chaque branchement :
   ```
   sudo chmod 666 /dev/ttyACM0
   ```
3. Allumer le robot, puis depuis `~/Projet_ROS2` :
   ```
   colcon build --symlink-install --packages-select cutebot_irl
   source install/setup.bash
   ros2 launch cutebot_irl irl.launch.py
   ```
4. Clavier (pour tester les roues), dans un autre terminal :
   ```
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=4.0
   ```

Avec le lidar et le SLAM : allumer l'ESP32, connecter Windows à son WiFi, puis ajouter `lidar:=true` au launch.

Exploration autonome (le robot part tout seul, Ctrl+C pour l'arrêter) :

```
ros2 launch cutebot_irl irl.launch.py lidar:=true explore:=true
```

## Paramètres de `odom`

| Paramètre | Valeur | Rôle |
|---|---|---|
| `port` | `/dev/ttyACM0` | port de la micro:bit O |
| `metres_par_unite` | 0.000436 | degrés vers mètres : π × diamètre / 360, roues de 5 cm (étalonné) |
| `entraxe` | 0.09 | distance entre les roues, en mètres (étalonné) |
| `vitesse_max` | 0.5 | vitesse à 100 %, en m/s (provisoire, sans doute proche de 1) |
| `puissance_min` | 0 | puissance (%) à partir de laquelle les roues démarrent, à mesurer avant Nav2 |

Le robot s'arrête si `/cmd_vel` ne reçoit plus rien pendant 0,5 s.

## À savoir

- Les encodeurs se figent parfois environ 1 s, puis rattrapent. Les totaux restent justes : avancer
  par petits coups, avec une pause de 1 à 2 s.
- Le robot dévie un peu en ligne droite, mais l'odométrie le voit.

## Reste à faire

- Essayer le vrai lidar : `lidar_read` attend du texte CSV sur le port 5000, à comparer avec ce que
  l'ESP32 envoie réellement. Le SLAM et l'exploration n'ont été essayés qu'avec un robot et un
  lidar simulés.
- Mesurer `vitesse_max` et `puissance_min` : sans ça, Nav2 risque de ne pas faire bouger le robot.
