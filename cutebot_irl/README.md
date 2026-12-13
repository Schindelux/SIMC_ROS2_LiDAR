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
| `collision_monitor` | arrêt d'urgence entre Nav2 et le robot |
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

## Lancer l'exploration (après un redémarrage du PC)

### 1. Préparer le robot
- Recharger la batterie du robot si elle a baissé (moteurs faibles = robot qui cale).
- Poser la **batterie USB** de l'ESP32 sur le robot, **sous la fenêtre du lidar**. Aucun câble ne doit
  croiser le plan du lidar : sinon Nav2 le prend pour un mur (« Starting point in lethal space »).
- Poser le robot **à au moins 30 cm de tout mur**.
- Allumer le robot et brancher la micro:bit O sur le PC.

### 2. Donner la micro:bit O à Ubuntu (WSL)
Dans **PowerShell** (Windows) :
```
usbipd list
```
Repérer la ligne `0d28:0204` (« Périphérique série USB ») et son BUSID (en général `2-1`), puis :
```
usbipd attach --wsl --busid 2-1
```
Écrire le vrai numéro, **sans les `< >`**. Si « Device busy » : fermer MakeCode et tout programme qui
utilise la micro:bit, la débrancher puis la rebrancher, et recommencer.

Puis dans **Ubuntu**, à refaire à chaque branchement :
```
sudo chmod 666 /dev/ttyACM0
```

### 3. Nettoyer (si RViz reste vide ou si un lancement a planté)
```
rm -f /dev/shm/fastrtps_*
```
Seulement quand plus aucun programme ROS ne tourne.

### 4. Lancer
Pas besoin de recompiler, sauf après un `git pull` ou l'ajout d'un fichier : dans ce cas, depuis
`~/Projet_ROS2` (jamais depuis `src/`) : `colcon build --symlink-install --packages-select cutebot_irl`.

Recopier la commande ci-dessous **avant** de passer sur le Wi-Fi du lidar (plus d'Internet dessus),
puis connecter Windows au Wi-Fi `Cutebot_Lidar` :
```
ros2 launch cutebot_irl irl.launch.py lidar:=true explore:=true
```

Ce qui est normal :
- le robot avance et tourne **par petits coups**, lentement (pas à pas) ;
- il fait parfois une pause d'environ 1 s (encodeurs figés, voir plus bas) ;
- l'erreur RViz « GLSL link result » au démarrage.

### 5. Sauvegarder la carte, puis arrêter
Dans un deuxième terminal, avant le Ctrl+C :
```
ros2 run nav2_map_server map_saver_cli -f ~/carte_piece
```
Puis Ctrl+C dans le terminal du launch. En cas de problème : Ctrl+C tout de suite, puis lire les
journaux dans `~/.ros/log/`.

### Autres lancements
- Roues seules + RViz : `ros2 launch cutebot_irl irl.launch.py`
- Lidar + SLAM sans exploration : ajouter `lidar:=true`
- Clavier (dans un autre terminal), sans le pas à pas :
  ```
  ros2 run cutebot_irl odom --ros-args -p pas_a_pas:=5
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=4.0
  ```

## Paramètres de `odom`

| Paramètre | Valeur | Rôle |
|---|---|---|
| `port` | `/dev/ttyACM0` | port de la micro:bit O |
| `metres_par_unite` | 0.000436 | degrés vers mètres : π × diamètre / 360, roues de 5 cm (étalonné) |
| `entraxe` | 0.09 | distance entre les roues, en mètres (étalonné) |
| `vitesse_max` | 1.1 | vitesse à 100 %, en m/s (mesurée au sol) |
| `puissance_min` | 14 | puissance (%) minimale pour avancer ; à 13 % ça cale déjà en marche arrière |
| `puissance_min_rotation` | 25 | idem pour tourner sur place ; à 21 % ça cale souvent |
| `vitesse_min` | 0.03 | en dessous (m/s), on n'avance pas : le robot ne sait pas rouler plus lentement |
| `pas_a_pas` | 2 | dixièmes de seconde de marche sur 5 (2 = 0,2 s de marche, 0,3 s d'arrêt ; 5 = continu) |

Sécurités : le robot s'arrête si `/cmd_vel` ne reçoit plus rien pendant 0,5 s, ou si les encodeurs
n'envoient plus rien pendant 0,3 s (sans eux, plus de position et le lidar ne sert plus à rien).
Le PC n'envoie pas plus de 10 ordres par seconde, sinon la micro:bit O se bloque (bouton pour la
relancer).

## Arrêt d'urgence

`nav2_collision_monitor` (`config/collision_monitor.yaml`) se place entre Nav2 et le robot :
`/cmd_vel` → collision_monitor → `/cmd_vel_safe` → `odom`. Il freine puis bloque tout ordre qui
amènerait un point du lidar dans un cercle de 12 cm autour du robot (rayon du robot : 10 cm).

## À savoir

- Le scan du LD06 est en miroir : corrigé par `roll = π` sur la TF `base_link → laser` (le repère
  `laser` paraît donc retourné dans RViz, c'est normal). Les points à moins de 12 cm sont ignorés
  (`range_min`), sinon le robot se voit lui-même.
- Les encodeurs se figent parfois environ 1 s, puis rattrapent. Les totaux restent justes ; le robot
  attend pendant ce temps.
- Le robot tourne **sur place** : pivoter sur une roue le décalait de ~9 cm vers les murs.
- Si le robot pousse contre un mur, la micro:bit R peut planter et la carte du Cutebot garde le
  dernier ordre : éteindre le robot.
- Nav2 : `robot_radius` 0.11, `inflation_radius` 0.25, carte à 2 cm. Si le robot démarre ou s'arrête
  trop près d'un mur, Nav2 refuse de bouger (« Starting point in lethal space ») et l'exploration
  s'arrête : le reposer plus loin.

## Reste à faire

- Retour au point de départ : `return_to_init: true` dans explore_lite (non testé).
- Réguler la vitesse de chaque roue avec les encodeurs, pour se passer du pas à pas.
