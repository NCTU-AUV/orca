#!/usr/bin/env python3
"""接收節點：rx1、rx2 兩顆 C01B 的串口 → ROS topic。用 ./run.sh receiver 啟動。

    /comms/rx            std_msgs/String（JSON）  每收到一包發一則：
                         {"t": 收到的時間, "port": "rx1", "kind": "text", "text": "RBY", "hex": "52 42 59", "raw": "01 8E …"}
                         kind：text、byte、bad（校驗錯或狀態異常）、other
    /comms/flare_order   std_msgs/String，transient local，例如 R-B-Y。收到合法順序才發；啟動時發空字串清掉舊的

串口每秒找一次，拔掉再插會自己接回來。只裝一顆也可以用。
"""
import json
import time

import rclpy
import serial
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import c01b

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AGREE_S = 0.5       # 收到順序後等這麼久，看另一顆是不是收到不一樣的
KINDS = {c01b.RECV_TEXT: 'text', c01b.RECV_BYTE: 'byte'}


class Port:
    def __init__(self, label, name, log):
        self.label, self.name, self.log = label, name, log
        self.dev, self.parser = None, None
        self.warned = None

    def connect(self):
        if self.dev:
            return
        path = c01b.find_port(self.name)
        problem = None if path else f'找不到 {self.name}，插上就會接'
        if path:
            try:
                self.dev = c01b.open_port(path)
                self.parser = c01b.Parser()
                self.log.info(f'{self.label} 接上（{path}）')
            except (serial.SerialException, OSError) as e:
                problem = f'打不開 {path}：{e}'
        if problem and problem != self.warned:      # 同一個問題只說一次
            self.log.warn(f'{self.label} {problem}')
        self.warned = problem

    def read(self):
        if not self.dev:
            return []
        try:
            return self.parser.feed(self.dev.read(1024))
        except (serial.SerialException, OSError) as e:
            self.log.warn(f'{self.label} 斷線：{e}')
            self.close()
            return []

    def close(self):
        if self.dev:
            try:
                self.dev.close()
            except (serial.SerialException, OSError):
                pass
        self.dev = None


class Receiver(Node):
    def __init__(self):
        super().__init__('c01b_receiver')
        self.pub_rx = self.create_publisher(String, '/comms/rx', 100)
        self.pub_order = self.create_publisher(String, '/comms/flare_order', LATCHED)
        self.pub_order.publish(String(data=''))
        names = c01b.load_ports()
        self.ports = [Port(k, v, self.get_logger()) for k, v in names.items() if k != 'tx']
        self.orders, self.orders_t = set(), 0.0
        self.connect()
        self.create_timer(1.0, self.connect)
        self.create_timer(0.02, self.poll)

    def connect(self):
        for p in self.ports:
            p.connect()

    def poll(self):
        for p in self.ports:
            for frame in p.read():
                self.on_frame(p.label, frame)
        if self.orders and time.monotonic() - self.orders_t > AGREE_S:
            if len(self.orders) == 1:
                self.pub_order.publish(String(data=next(iter(self.orders))))
            else:
                self.get_logger().warn(f'兩顆收到的順序不一樣，不採用：{sorted(self.orders)}')
            self.orders = set()

    def on_frame(self, label, f):
        good = f.ok and f.status == 0
        if good and f.type == c01b.RECV_TEXT and not f.data:
            return                                  # 開始接收的通知
        kind = KINDS.get(f.type, 'other') if good else 'bad'
        self.pub_rx.publish(String(data=json.dumps({
            't': round(time.time(), 3), 'port': label, 'kind': kind,
            'text': c01b.text_of(f.data), 'hex': c01b.hx(f.data), 'raw': c01b.hx(f.raw)})))
        order = c01b.flare_order(f.data) if kind == 'text' else None
        if order:
            if not self.orders:
                self.orders_t = time.monotonic()
            self.orders.add(order)

    def destroy_node(self):
        for p in self.ports:
            p.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Receiver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
