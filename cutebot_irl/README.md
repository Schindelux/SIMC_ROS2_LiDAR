# cutebot_irl

Exploration avec le vrai Cutebot Pro.

## Architecture

```
LD06 ──UART──► ESP32 ──UART──► micro:bit robot ──radio──► micro:bit passerelle ──USB──► PC (ROS 2)
                               ▲ moteurs + encodeurs ◄──────── radio ◄────────────────────┘
```

- **ESP32** : réduit le lidar à 90 secteurs de 4°, un tour par seconde.
- **micro:bit robot** : applique les vitesses, envoie les encodeurs, relaie le lidar.
- **micro:bit passerelle** : relaie USB ↔ radio.
- **PC** : un nœud lit la passerelle et publie `/scan`, `/odom` et la TF `odom → base_link`, et
  envoie `/cmd_vel` au robot. slam_toolbox, Nav2 et explore_lite sont repris de `cutebot_sim`.

Messages (une ligne texte, 19 caractères max) :

| Message | Sens | Contenu |
|---|---|---|
| `V,g,d` | PC → robot | vitesses des roues (cm/s), au moins toutes les 0,5 s |
| `E,g,d` | robot → PC | rotation cumulée des roues, 20 par seconde |
| `L,i,a,b,c` | robot → PC | distances (cm) des secteurs i, i+1, i+2 |
