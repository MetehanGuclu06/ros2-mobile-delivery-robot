#!/usr/bin/env python3
import math
import random
from functools import partial

import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn, Kill
from kurye_interfaces.msg import Paket, PaketDizisi
from kurye_interfaces.srv import PaketAl
from rclpy.executors import ExternalShutdownException


class PaketUreticiNode(Node):
    def __init__(self):
        super().__init__("paket_uretici")
        self.declare_parameter("paket_on_eki", "paket")
        self.declare_parameter("uretim_frekansi", 0.5)
        self.paket_on_eki_ = self.get_parameter("paket_on_eki").value
        self.uretim_frekansi_ = self.get_parameter("uretim_frekansi").value
        self.paket_sayaci_ = 0
        self.bekleyen_paketler_ = []

        self.spawn_client_ = self.create_client(Spawn, "/spawn")
        self.kill_client_ = self.create_client(Kill, "/kill")
        self.bekleyen_pub_ = self.create_publisher(PaketDizisi, "bekleyen_paketler", 10)
        self.paket_al_service_ = self.create_service(
            PaketAl, "paket_al", self.callback_paket_al)
        self.uretim_timer_ = self.create_timer(
            1.0 / self.uretim_frekansi_, self.yeni_paket_uret)
        self.get_logger().info("Paket üretici başlatıldı.")

    def yeni_paket_uret(self):
        if not self.spawn_client_.service_is_ready():
            self.get_logger().warn("Turtlesim hazır değil, paket üretilmedi.")
            return
        self.paket_sayaci_ += 1
        ad = self.paket_on_eki_ + "_" + str(self.paket_sayaci_)
        x = random.uniform(0.5, 10.5)
        y = random.uniform(0.5, 10.5)
        theta = random.uniform(0.0, 2 * math.pi)
        self.call_spawn(ad, x, y, theta)

    def call_spawn(self, ad, x, y, theta):
        if not self.spawn_client_.service_is_ready():
            self.get_logger().warn("Turtlesim hazır değil, paket üretilmedi.")
            return
        request = Spawn.Request()
        request.x = x
        request.y = y
        request.theta = theta
        request.name = ad
        future = self.spawn_client_.call_async(request)
        future.add_done_callback(partial(self.callback_call_spawn, request=request))

    def callback_call_spawn(self, future, request: Spawn.Request):
        response: Spawn.Response = future.result()
        if response.name == "":
            return
        self.get_logger().info("Yeni paket: " + response.name)
        paket = Paket()
        paket.ad = response.name
        paket.x = request.x
        paket.y = request.y
        paket.theta = request.theta
        self.bekleyen_paketler_.append(paket)
        self.publish_bekleyen_paketler()

    def publish_bekleyen_paketler(self):
        msg = PaketDizisi()
        msg.paketler = self.bekleyen_paketler_
        self.bekleyen_pub_.publish(msg)

    def callback_paket_al(self, request: PaketAl.Request, response: PaketAl.Response):
        adlar = [paket.ad for paket in self.bekleyen_paketler_]
        if request.ad not in adlar:
            response.basarili = False
            return response
        response.basarili = self.call_kill(request.ad)  # istek gittiyse True
        return response

    def call_kill(self, ad):
        if not self.kill_client_.service_is_ready():
            self.get_logger().warn("Turtlesim hazır değil, paket kaldırılamadı.")
            return False
        request = Kill.Request()
        request.name = ad
        future = self.kill_client_.call_async(request)
        future.add_done_callback(partial(self.callback_call_kill, ad=ad))
        return True

    def callback_call_kill(self, future, ad):
        for i, paket in enumerate(self.bekleyen_paketler_):
            if paket.ad == ad:
                del self.bekleyen_paketler_[i]
                self.publish_bekleyen_paketler()
                break


def main(args=None):
    rclpy.init(args=args)
    node = PaketUreticiNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
