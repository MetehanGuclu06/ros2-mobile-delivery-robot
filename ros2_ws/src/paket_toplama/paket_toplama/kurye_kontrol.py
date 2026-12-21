#!/usr/bin/env python3
import math
from functools import partial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from kurye_interfaces.msg import Paket, PaketDizisi
from kurye_interfaces.srv import PaketAl
from rclpy.executors import ExternalShutdownException


class KuryeKontrolNode(Node):
    def __init__(self):
        super().__init__("kurye_kontrol")
        self.declare_parameter("en_yakini_once", True)
        # Gercek robota uygun hiz ayarlari
        # lineer_maks = V_MAX / UNIT_TO_M  (ESP32'deki sabitlerle ayni olmali)
        self.declare_parameter("lineer_maks", 2.0)    # birim/s
        self.declare_parameter("acisal_maks", 2.0)    # rad/s
        self.declare_parameter("lineer_kazanc", 1.0)
        self.declare_parameter("acisal_kazanc", 2.0)

        self.en_yakini_once_ = self.get_parameter("en_yakini_once").value
        self.lineer_maks_ = self.get_parameter("lineer_maks").value
        self.acisal_maks_ = self.get_parameter("acisal_maks").value
        self.lineer_kazanc_ = self.get_parameter("lineer_kazanc").value
        self.acisal_kazanc_ = self.get_parameter("acisal_kazanc").value

        self.pose_: Pose = None
        self.hedef_paket_: Paket = None
        self.son_liste_ = []          # son gelen paket listesi
        self.alinan_adlar_ = set()    # kaldirma istegi gitti, listeden henuz dusmedi

        self.cmd_vel_pub_ = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.pose_sub_ = self.create_subscription(
            Pose, "/turtle1/pose", self.callback_pose, 10)
        self.paketler_sub_ = self.create_subscription(
            PaketDizisi, "bekleyen_paketler", self.callback_bekleyen_paketler, 10)
        self.paket_al_client_ = self.create_client(PaketAl, "paket_al")
        # 100 Hz yerine 20 Hz: Wi-Fi uzerinden micro-ROS'u bogmasin
        self.kontrol_timer_ = self.create_timer(0.05, self.kontrol_dongusu)
        self.get_logger().info("Kurye kontrol baslatildi.")

    def callback_pose(self, pose: Pose):
        self.pose_ = pose

    def callback_bekleyen_paketler(self, msg: PaketDizisi):
        adlar = [paket.ad for paket in msg.paketler]
        for ad in list(self.alinan_adlar_):
            if ad not in adlar:
                self.alinan_adlar_.discard(ad)
                self.get_logger().info("Paket toplandi: " + ad)
        self.son_liste_ = msg.paketler
        self.hedef_sec()

    def hedef_sec(self):
        adaylar = [p for p in self.son_liste_ if p.ad not in self.alinan_adlar_]
        if len(adaylar) == 0:
            self.hedef_paket_ = None
            return
        if not self.en_yakini_once_ or self.pose_ is None:
            self.hedef_paket_ = adaylar[0]
            return
        en_yakin = None
        en_yakin_mesafe = None
        for paket in adaylar:
            dx = paket.x - self.pose_.x
            dy = paket.y - self.pose_.y
            mesafe = math.sqrt(dx * dx + dy * dy)
            if en_yakin is None or mesafe < en_yakin_mesafe:
                en_yakin = paket
                en_yakin_mesafe = mesafe
        self.hedef_paket_ = en_yakin

    @staticmethod
    def sinirla(deger, maks):
        return max(-maks, min(maks, deger))

    def kontrol_dongusu(self):
        if self.pose_ is None:
            return
        if self.hedef_paket_ is None:
            self.cmd_vel_pub_.publish(Twist())  # hedef yok: dur
            return
        dx = self.hedef_paket_.x - self.pose_.x
        dy = self.hedef_paket_.y - self.pose_.y
        mesafe = math.sqrt(dx * dx + dy * dy)

        cmd = Twist()
        if mesafe > 0.5:
            cmd.linear.x = self.sinirla(
                self.lineer_kazanc_ * mesafe, self.lineer_maks_)
            hedef_aci = math.atan2(dy, dx)
            fark = hedef_aci - self.pose_.theta
            if fark > math.pi:
                fark -= 2 * math.pi
            elif fark < -math.pi:
                fark += 2 * math.pi
            cmd.angular.z = self.sinirla(
                self.acisal_kazanc_ * fark, self.acisal_maks_)
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if self.call_paket_al(self.hedef_paket_.ad):
                self.hedef_sec()  # istek gitti: ad kumede, siradaki pakete gec
        self.cmd_vel_pub_.publish(cmd)

    def call_paket_al(self, ad):
        if not self.paket_al_client_.service_is_ready():
            self.get_logger().warn("Paket uretici hazir degil, bekleniyor.",
                                   throttle_duration_sec=1.0)
            return False
        request = PaketAl.Request()
        request.ad = ad
        future = self.paket_al_client_.call_async(request)
        future.add_done_callback(partial(self.callback_call_paket_al, ad=ad))
        self.alinan_adlar_.add(ad)
        return True

    def callback_call_paket_al(self, future, ad):
        response: PaketAl.Response = future.result()
        if response.basarili:
            self.get_logger().info("Kaldirma istegi kabul edildi: " + ad)
        else:
            self.alinan_adlar_.discard(ad)  # son listede duruyorsa yeniden aday olur
            self.get_logger().warn("Kaldirma istegi reddedildi: " + ad)


def main(args=None):
    rclpy.init(args=args)
    node = KuryeKontrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
