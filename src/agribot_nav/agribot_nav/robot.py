"""Liaison ROS 2 avec le robot : lire la caméra et l'odométrie, envoyer des vitesses."""
import math, time
import numpy as np
import rclpy
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import Image, LaserScan

L, H = 480, 360             # taille de l'image
F, CX, CY = 240.0, 240.0, 180.0   # focale (champ de 90°) et centre
CAM = (0.21, 0.60)          # caméra : avance et hauteur par rapport au robot
RAYON = 0.33                # encombrement du robot (m)
VMAX, WMAX = 0.5, 1.0       # le petit robot du PFE roulait à 0,38 m/s


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """Pose b (exprimée dans a) ramenée dans le repère de a. Une pose = (x, y, cap)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], angle(a[2] + b[2])])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


class Robot:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node('agribot')
        self.rgb = self.prof = self.vrai = None
        self.t_rgb = self.t_prof = self.t = 0.0
        self.sonar = 9.0; self.hist = []
        st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        def rgb(m): self.rgb, self.t_rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), st(m)
        def prof(m): self.prof, self.t_prof = np.frombuffer(m.data, np.float32).reshape(m.height, m.width), st(m)
        def odo(m):
            q, p = m.pose.pose.orientation, m.pose.pose.position
            self.vrai = np.array([p.x, p.y, 2 * math.atan2(q.z, q.w)]); self.t = st(m)
            self.hist = self.hist[-60:] + [(self.t, self.vrai)]
        self.n.create_subscription(Image, '/camera/image_raw', rgb, QOS)
        self.n.create_subscription(Image, '/camera/depth/image_raw', prof, QOS)
        self.n.create_subscription(Odometry, '/odom', odo, 20)
        self.n.create_subscription(LaserScan, '/ultrason', lambda m: setattr(self, 'sonar', min(m.ranges)), QOS)
        self.cmd = self.n.create_publisher(Twist, '/cmd_vel', 5)
        self.tele = self.n.create_client(SetEntityState, '/set_entity_state')
        fin = time.time() + 30
        while self.rgb is None or self.prof is None or self.vrai is None:
            self.tourner()
            if time.time() > fin: raise SystemExit('Gazebo ne répond pas (caméra/odométrie).')

    def tourner(self): rclpy.spin_once(self.n, timeout_sec=0.1)

    def vitesse(self, v, w):
        m = Twist(); m.linear.x = float(np.clip(v, -VMAX, VMAX)); m.angular.z = float(np.clip(w, -WMAX, WMAX)); self.cmd.publish(m)

    def image(self, apres=None):
        """Image couleur + profondeur + pose de l'odométrie prises au même instant."""
        t0 = self.t if apres is None else apres
        while not (self.t_rgb > t0 and abs(self.t_rgb - self.t_prof) < .01 and self.hist and self.hist[-1][0] >= self.t_rgb): self.tourner()
        pose = min(self.hist, key=lambda h: abs(h[0] - self.t_rgb))[1]
        return self.rgb.copy(), np.nan_to_num(self.prof, nan=0, posinf=0, neginf=0), pose

    def teleporter(self, x, y, cap):
        """Déplace le robot instantanément (expériences seulement)."""
        self.vitesse(0, 0); self.tele.wait_for_service()
        r = SetEntityState.Request(); r.state.name = 'agribot'
        r.state.pose.position.x, r.state.pose.position.y, r.state.pose.position.z = float(x), float(y), .003
        r.state.pose.orientation.z, r.state.pose.orientation.w = math.sin(cap / 2), math.cos(cap / 2)
        while True:                                     # attendre que l'odométrie confirme la nouvelle position
            rclpy.spin_until_future_complete(self.n, self.tele.call_async(r)); fin = time.time() + 2
            while time.time() < fin and np.hypot(*(self.vrai[:2] - [x, y])) > .05: self.tourner()
            if np.hypot(*(self.vrai[:2] - [x, y])) <= .05: break
        t = self.t
        while self.t < t + .3: self.tourner()


def points3d(prof, pas=4):
    """Pixels de profondeur -> points (avant, gauche, haut) dans le repère du robot."""
    v, u = np.mgrid[0:H:pas, 0:L:pas]; d = prof[::pas, ::pas]; ok = (d > .1) & (d < 6)
    d, u, v = d[ok], u[ok], v[ok]
    return np.stack([d + CAM[0], -(u - CX) * d / F, -(v - CY) * d / F + CAM[1]], 1)


def vers_carte(pts, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * pts[:, 0] - s * pts[:, 1], pose[1] + s * pts[:, 0] + c * pts[:, 1], pts[:, 2]], 1)
