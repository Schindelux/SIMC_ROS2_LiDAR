#!/usr/bin/env python3
"""Noeud ROS 2 : liaison entre le PC et le Cutebot Pro via la micro:bit passerelle O.

Lit sur le port serie les lignes "M1,M2" envoyees par le robot
    -> calcule l'odometrie, publie /odom et la TF odom -> base_link
Ecoute /cmd_vel
    -> envoie "S,M,gauche,droite" (en % de -100 a 100) au robot

Parametres (a regler apres etalonnage) :
    port              port serie de la passerelle O (/dev/ttyACM0 en general)
    metres_par_unite  conversion de read_distance (degres) en metres : pi * diametre / 360
    entraxe           distance entre les centres des deux roues, en metres
    vitesse_max       vitesse du robot en m/s quand la commande vaut 100 %
    m1_est_gauche     False si M1 est en fait la roue droite
"""

import math

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class CutebotOdom(Node):

    def __init__(self):
        super().__init__('cutebot_odom')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('metres_par_unite', 0.000436)  # degres -> metres, roues de 5 cm
        self.declare_parameter('entraxe', 0.09)
        self.declare_parameter('vitesse_max', 0.5)
        self.declare_parameter('m1_est_gauche', True)

        port = self.get_parameter('port').value
        self.k = self.get_parameter('metres_par_unite').value
        self.entraxe = self.get_parameter('entraxe').value
        self.vitesse_max = self.get_parameter('vitesse_max').value
        self.m1_est_gauche = self.get_parameter('m1_est_gauche').value

        self.serie = serial.Serial(port, 115200, timeout=0)
        self.tampon = ''
        self.get_logger().info(f'Port serie ouvert : {port}')

        # Position du robot dans le repere odom
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.precedent = None      # dernieres valeurs (gauche, droite)
        self.temps_precedent = None

        # Securite : arret si plus de /cmd_vel pendant 0,5 s
        self.derniere_cmd = self.get_clock().now()
        self.en_mouvement = False

        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.commande_recue, 10)
        self.create_timer(0.02, self.lire_serie)
        self.create_timer(0.1, self.verifier_securite)

    # ---------- Robot -> PC ----------

    def lire_serie(self):
        n = self.serie.in_waiting
        if n == 0:
            return
        self.tampon += self.serie.read(n).decode('ascii', errors='ignore')
        lignes = self.tampon.split('\n')
        self.tampon = lignes[-1]          # ligne pas encore finie
        for ligne in lignes[:-1]:
            morceaux = ligne.strip().split(',')
            if len(morceaux) != 2:
                continue
            try:
                m1 = int(morceaux[0])
                m2 = int(morceaux[1])
            except ValueError:
                continue
            if self.m1_est_gauche:
                self.mettre_a_jour(m1, m2)
            else:
                self.mettre_a_jour(m2, m1)

    def mettre_a_jour(self, gauche, droite):
        maintenant = self.get_clock().now()
        if self.precedent is None:
            self.precedent = (gauche, droite)
            self.temps_precedent = maintenant
            return

        d_gauche = (gauche - self.precedent[0]) * self.k
        d_droite = (droite - self.precedent[1]) * self.k
        dt = (maintenant - self.temps_precedent).nanoseconds * 1e-9
        self.precedent = (gauche, droite)
        self.temps_precedent = maintenant

        d = (d_gauche + d_droite) / 2.0
        d_theta = (d_droite - d_gauche) / self.entraxe

        self.x += d * math.cos(self.theta + d_theta / 2.0)
        self.y += d * math.sin(self.theta + d_theta / 2.0)
        self.theta = math.atan2(math.sin(self.theta + d_theta),
                                math.cos(self.theta + d_theta))

        v = d / dt if dt > 0 else 0.0
        w = d_theta / dt if dt > 0 else 0.0
        self.publier(maintenant, v, w)

    def publier(self, maintenant, v, w):
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        odom = Odometry()
        odom.header.stamp = maintenant.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)

    # ---------- PC -> robot ----------

    def commande_recue(self, msg):
        v = msg.linear.x
        w = msg.angular.z
        gauche = (v - w * self.entraxe / 2.0) / self.vitesse_max * 100.0
        droite = (v + w * self.entraxe / 2.0) / self.vitesse_max * 100.0
        gauche = int(max(-100, min(100, gauche)))
        droite = int(max(-100, min(100, droite)))
        self.envoyer(gauche, droite)
        self.derniere_cmd = self.get_clock().now()
        self.en_mouvement = gauche != 0 or droite != 0

    def envoyer(self, gauche, droite):
        if not self.m1_est_gauche:
            gauche, droite = droite, gauche
        self.serie.write(f'S,M,{gauche},{droite}\r'.encode('ascii'))

    def verifier_securite(self):
        age = (self.get_clock().now() - self.derniere_cmd).nanoseconds * 1e-9
        if self.en_mouvement and age > 0.5:
            self.envoyer(0, 0)
            self.en_mouvement = False


def main(args=None):
    rclpy.init(args=args)
    noeud = CutebotOdom()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        noeud.envoyer(0, 0)   # on arrete le robot en quittant
        noeud.serie.close()
        noeud.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
