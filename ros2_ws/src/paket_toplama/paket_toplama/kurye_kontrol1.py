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
        self.en_yakini_once_ = self.get_parameter("en_yakini_once").value
        # Gerçek robotun fiziksel sınırları (turtlesim bunları bilmez, robot bilir)
        self.declare_parameter("min_acisal_hiz", 1.8)
        self.min_acisal_hiz_ = self.get_parameter("min_acisal_hiz").value
        self.declare_parameter("max_lineer_hiz", 1.0)   # birim/s
        self.declare_parameter("max_acisal_hiz", 1.5)   # rad/s
        self.declare_parameter("donus_esigi", 0.35)     # rad (~20°): üstündeyse yerinde dön
        self.declare_parameter("kp_lineer", 1.0)
        self.declare_parameter("kp_acisal", 3.0)
        self.max_lineer_hiz_ = self.get_parameter("max_lineer_hiz").value
        self.max_acisal_hiz_ = self.get_parameter("max_acisal_hiz").value
        self.donus_esigi_ = self.get_parameter("donus_esigi").value
        self.kp_lineer_ = self.get_parameter("kp_lineer").value
        self.kp_acisal_ = self.get_parameter("kp_acisal").value
        self.pose_: Pose = None
        self.hedef_paket_: Paket = None
        self.son_liste_ = []  # son gelen paket listesi
        self.alinan_adlar_ = set()  # kaldırma isteği gitti, listeden henüz düşmedi

        self.cmd_vel_pub_ = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.pose_sub_ = self.create_subscription(
            Pose, "/turtle1/pose", self.callback_pose, 10)
        self.paketler_sub_ = self.create_subscription(
            PaketDizisi, "bekleyen_paketler", self.callback_bekleyen_paketler, 10)
        self.paket_al_client_ = self.create_client(PaketAl, "paket_al")
        self.kontrol_timer_ = self.create_timer(0.01, self.kontrol_dongusu)
        self.get_logger().info("Kurye kontrol başlatıldı.")

    def callback_pose(self, pose: Pose):
        self.pose_ = pose

    def callback_bekleyen_paketler(self, msg: PaketDizisi):
        adlar = [paket.ad for paket in msg.paketler]
        for ad in list(self.alinan_adlar_):
            if ad not in adlar:
                self.alinan_adlar_.discard(ad)
                self.get_logger().info("Paket toplandı: " + ad)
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
            hedef_aci = math.atan2(dy, dx)
            fark = math.atan2(math.sin(hedef_aci - self.pose_.theta),
                              math.cos(hedef_aci - self.pose_.theta))
            # Açısal hız: orantısal, ama robotun yapabileceği sınırda kırp
            acisal = self.kp_acisal_ * fark
            acisal = max(-self.max_acisal_hiz_, min(self.max_acisal_hiz_, acisal))
            if abs(fark) > self.donus_esigi_:
                # Büyük açı farkı (U dönüşü vb.): önce yerinde dön, ilerleme
                lineer = 0.0
                acisal = math.copysign(max(abs(acisal), self.min_acisal_hiz_), acisal)
            else:
                lineer = min(self.kp_lineer_ * mesafe, self.max_lineer_hiz_)
                lineer *= math.cos(fark)  # hizalandıkça hızlan
            cmd.linear.x = lineer
            cmd.angular.z = acisal
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if self.call_paket_al(self.hedef_paket_.ad):
                self.hedef_sec()  # istek gitti: ad kümede, sıradaki pakete geç
        self.cmd_vel_pub_.publish(cmd)

    def call_paket_al(self, ad):
        if not self.paket_al_client_.service_is_ready():
            self.get_logger().warn("Paket üretici hazır değil, bekleniyor.",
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
            self.get_logger().info("Kaldırma isteği kabul edildi: " + ad)
        else:
            self.alinan_adlar_.discard(ad)  # son listede duruyorsa yeniden aday olur
            self.get_logger().warn("Kaldırma isteği reddedildi: " + ad)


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
