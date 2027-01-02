#!/usr/bin/env python3
"""RF-DETR 偵測節點：訂閱一或多台相機的彩色影像，發布偵測框。

    訂閱 image_topics                     sensor_msgs/Image（rgb8 或 bgr8），預設：
           /camera/camera/color/image_raw   前視（D435i）
           /bottom_camera/image_raw         底部
    發布 /detections                      vision_msgs/Detection2DArray（header 沿用影像的）
         /detections/raw                  std_msgs/String（JSON），同一次推論的結果，錄下來調門檻、訓練時看。只有前視相機：
           {"stamp": 拍攝時間 [s], "frame_id": 相機的 frame_id,
            "boxes": [[類別, 分數, 中心 u, 中心 v, 寬, 高], ...]}（像素）
           跟 /detections 差在分數低到 raw_threshold 的也有
         annotated_topics                 sensor_msgs/Image（畫好框，給人看），跟 image_topics 一一對應：
           /detections/image、/detections/bottom_image
         <annotated_topics>/compressed     sensor_msgs/CompressedImage（同一張畫好框的影像，JPEG；
                                          給 recorder 錄、Foxglove 看。格式同 image_transport 的 compressed）

所有相機共用同一個 /detections：用 header.frame_id 分辨是哪一台（每台相機的 frame_id 要不一樣）。
模型只載入一次，各相機的影像輪流推論；每台只處理最新的一幀（佇列深度 1），
推論比相機慢時舊幀直接丟掉，延遲不會累積。沒接的相機不會有影像，不影響其他台。

/detections/raw 和畫框的影像只在有人訂閱時才產生（原始、JPEG 各自判斷），沒人看就不花時間。畫框、壓 JPEG 在另一條執行緒做，
不佔推論的時間；來不及時每台相機只留最新的一張。

底部相機另外有一個桶子模型（ml/bottom_bucket，輸出圓心和半徑，圓心可以在畫面外）：同一支程式再開一個節點，
detections_topic 設 /detections/bucket，image_topics 只給底部相機（deploy/ 的 bucket_detector 服務）。

參數：weights（/model/checkpoint_best_total.pth）、threshold（0.4）、raw_threshold（0.1）、
      detections_topic（/detections）、
      raw_topic（/camera/camera/color/image_raw：哪一台相機要發 /detections/raw）、
      image_topics、annotated_topics、publish_image（true）、jpeg_quality（80）、
      cv_threads（1：OpenCV 用幾條執行緒。影像小，多條省不了多少時間，CPU 卻多用將近一倍）

每 5 秒印一次每台相機的幀率和各段的時間：
  wait    拍攝到開始處理（曝光、USB、相機節點、傳輸、排隊）
  infer   推論，TensorRT 時再分成前處理、GPU、後處理
  total   拍攝到 /detections 發出去，和這段時間裡最久的一次

推論後端看 weights 的副檔名：
  .pth    PyTorch（rfdetr 套件），筆電（deploy/laptop、deploy/sim）
  .onnx   TensorRT（orca_perception/rfdetr_trt.py），Jetson（deploy/jetson）。實際載入的是這台對應的引擎檔，
          要先用 build_engine 轉好（deploy/up.sh 會做）
兩種的前後處理一樣，結果只差在 FP16 的數值誤差（ml/rfdetr/check_export.py 驗證）。
.pth 旁邊有同名的 .json 時照它載入（model: small、類別、clip: false），沒有就是 8 類的 Large。
"""

import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

# 每個類別一個框色（BGR）
COLORS = [(0, 200, 0), (0, 255, 255), (0, 128, 255), (0, 0, 255),
          (0, 220, 220), (255, 80, 0), (60, 20, 220), (200, 100, 0)]


class TorchModel:
    """PyTorch 版（rfdetr 套件），介面同 rfdetr_trt.TrtModel：predict(rgb, threshold)、class_names、clip。"""

    def __init__(self, weights, meta=None):
        import rfdetr
        meta = meta or {}
        self.clip = meta.get('clip', True)
        if not self.clip:
            keep_boxes_outside()
        kind = {'large': rfdetr.RFDETRLarge, 'small': rfdetr.RFDETRSmall}[meta.get('model', 'large')]
        self.model = kind(pretrain_weights=weights, num_classes=len(meta.get('class_names', range(8))))
        self.class_names = meta.get('class_names') or self.model.class_names

    def predict(self, rgb, threshold):
        from PIL import Image as PILImage
        found = self.model.predict(PILImage.fromarray(rgb), threshold=threshold)
        return found[found.class_id < len(self.class_names)]    # 模型多一個沒在用的類別（背景），偶爾會冒出來


def keep_boxes_outside():
    """rfdetr 輸出時會把框切到畫面內，換成不切的（同 ml/bottom_bucket/train/unclip.py 的 scale）。整個程式都會換掉。"""
    from importlib.metadata import version

    import torch
    from rfdetr.models import postprocess
    from rfdetr.utilities import box_ops
    if version('rfdetr') != '1.12.0':
        raise RuntimeError('框不切到畫面內的改法只對過 rfdetr 1.12.0')

    def scale(out_bbox, topk_boxes, target_sizes):
        b = torch.gather(box_ops.box_cxcywh_to_xyxy(out_bbox), 1, topk_boxes.unsqueeze(-1).expand(-1, -1, 4))
        h, w = target_sizes.unbind(1)
        return b * torch.stack([w, h, w, h], dim=1).to(b.dtype)[:, None, :]
    postprocess.PostProcess._gather_and_scale_boxes = staticmethod(scale)


def load_model(weights):
    if weights.endswith('.onnx'):
        from orca_perception import rfdetr_trt
        engine = rfdetr_trt.engine_path(weights)
        try:
            return rfdetr_trt.TrtModel(engine)
        except FileNotFoundError:
            raise RuntimeError(f'沒有 {engine}：先跑 ros2 run orca_perception build_engine {weights}') from None
    meta = os.path.splitext(weights)[0] + '.json'
    if os.path.exists(meta):
        with open(meta) as f:
            return TorchModel(weights, json.load(f))
    return TorchModel(weights)


class Annotator:
    """在另一條執行緒做畫框、壓 JPEG、發布。每台相機只留最新的一張，不會排隊。"""

    def __init__(self, work, on_error):
        self.work, self.on_error = work, on_error
        self.jobs = {}                      # 相機 → 還沒做的那一張
        self.wake = threading.Condition()
        self.closed = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def put(self, camera, *job):
        with self.wake:
            self.jobs[camera] = job
            self.wake.notify()

    def run(self):
        while True:
            with self.wake:
                self.wake.wait_for(lambda: self.jobs or self.closed)
                if self.closed:
                    return
                job = self.jobs.pop(next(iter(self.jobs)))
            try:
                self.work(*job)
            except Exception as e:          # 畫不出來只少一張圖，偵測照跑
                self.on_error(e)

    def close(self):
        with self.wake:
            self.closed = True
            self.wake.notify()
        self.thread.join(2.0)


class Stats:
    """一台相機這 5 秒的時間統計 [s]。"""

    def __init__(self):
        self.n = 0
        self.wait = self.infer = self.total = self.worst = 0.0
        self.stages = [0.0, 0.0, 0.0]

    def add(self, wait, infer, total, stages):
        self.n += 1
        self.wait += wait
        self.infer += infer
        self.total += total
        self.worst = max(self.worst, total)
        for i, s in enumerate(stages or ()):
            self.stages[i] += s

    def line(self, seconds):
        ms = [f'{s / self.n * 1000:.0f}' for s in (self.wait, self.infer, self.total)]
        parts = ''
        if any(self.stages):
            pre, gpu, post = (f'{s / self.n * 1000:.1f}' for s in self.stages)
            parts = f' (pre {pre}, gpu {gpu}, post {post})'
        return (f'{self.n / seconds:.1f} fps, wait {ms[0]} ms, infer {ms[1]} ms{parts}, '
                f'total {ms[2]} ms, worst {self.worst * 1000:.0f} ms')


class Detector(Node):
    def __init__(self):
        super().__init__('detector')
        weights = self.declare_parameter('weights', '/model/checkpoint_best_total.pth').value
        self.threshold = self.declare_parameter('threshold', 0.4).value
        self.raw_threshold = min(self.threshold, self.declare_parameter('raw_threshold', 0.1).value)
        raw_topic = self.declare_parameter('raw_topic', '/camera/camera/color/image_raw').value
        topics = list(self.declare_parameter(
            'image_topics', ['/camera/camera/color/image_raw', '/bottom_camera/image_raw']).value)
        annotated = list(self.declare_parameter(
            'annotated_topics', ['/detections/image', '/detections/bottom_image']).value)
        if len(annotated) != len(topics):
            raise ValueError('annotated_topics 要跟 image_topics 一樣多')
        self.publish_image = self.declare_parameter('publish_image', True).value
        self.jpeg_quality = int(self.declare_parameter('jpeg_quality', 80).value)
        cv2.setNumThreads(int(self.declare_parameter('cv_threads', 1).value))

        self.get_logger().info(f'loading {weights} ...')
        self.model = load_model(weights)
        # predict() 的 class_id 是 class_names 的 0 起算索引
        self.names = list(self.model.class_names)
        self.get_logger().info(f'classes: {self.names}')

        self.pub_det = self.create_publisher(Detection2DArray, self.declare_parameter('detections_topic', '/detections').value, 10)
        self.pub_raw = self.create_publisher(String, '/detections/raw', 10)
        # 深度 1、best effort：推論比相機慢時只留最新一幀。
        # （qos_profile_sensor_data 的深度是 5，會排隊排出約 150 ms 的延遲）
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, out in zip(topics, annotated):
            pubs = (self.create_publisher(Image, out, 1),
                    self.create_publisher(CompressedImage, out + '/compressed', 1))
            self.create_subscription(Image, topic, lambda m, p=pubs, r=topic == raw_topic: self.on_image(m, p, r), qos)

        self.annotator = Annotator(self.annotate, lambda e: self.get_logger().error(
            f'annotated image: {e}', throttle_duration_sec=5))
        self.stats = {}                     # frame_id → Stats
        self.report_t = time.monotonic()
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'waiting for images on {", ".join(topics)}')

    def on_image(self, msg, pubs, raw_wanted=False):
        t0 = time.time()
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', throttle_duration_sec=5)
            return
        camera = msg.header.frame_id
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = np.ascontiguousarray(img.reshape(msg.height, msg.width, 3))
        rgb = img if msg.encoding == 'rgb8' else cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

        t1 = time.time()
        found = self.model.predict(rgb, self.raw_threshold)
        t2 = time.time()
        raw = list(zip(found.xyxy.tolist(), found.class_id.tolist(), found.confidence.tolist()))
        det = [d for d in raw if d[2] > self.threshold]     # 跟直接用這個門檻推論的結果一樣

        out = Detection2DArray()
        out.header = msg.header
        for (x1, y1, x2, y2), cid, conf in det:
            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x = (x1 + x2) / 2
            d.bbox.center.position.y = (y1 + y2) / 2
            d.bbox.size_x = x2 - x1
            d.bbox.size_y = y2 - y1
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = self.names[cid]
            h.hypothesis.score = conf
            d.results.append(h)
            out.detections.append(d)
        self.pub_det.publish(out)

        taken = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        self.stats.setdefault(camera, Stats()).add(
            t0 - taken, t2 - t1, time.time() - taken, getattr(self.model, 'stages', None))
        if raw_wanted and self.pub_raw.get_subscription_count():
            self.pub_raw.publish(String(data=json.dumps(self.raw_record(raw, taken, camera))))
        if self.publish_image and any(p.get_subscription_count() for p in pubs):
            self.annotator.put(camera, rgb, det, msg.header, pubs)

    def raw_record(self, raw, taken, camera):
        """/detections/raw 的內容，格式見檔頭。"""
        boxes = [[self.names[cid], round(conf, 3),
                  *(round(v, 1) for v in ((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1))]
                 for (x1, y1, x2, y2), cid, conf in raw]
        return {'stamp': taken, 'frame_id': camera, 'boxes': boxes}

    def annotate(self, rgb, det, header, pubs):
        """畫框的影像（原始、JPEG 各自有人訂閱才做）。在 Annotator 的執行緒跑。"""
        pub_img, pub_jpeg = pubs
        bgr = self.draw(rgb, det)
        if pub_img.get_subscription_count():
            pub_img.publish(self.to_image(bgr, header))
        if pub_jpeg.get_subscription_count():
            jpeg = self.to_jpeg(bgr, header)
            if jpeg is not None:
                pub_jpeg.publish(jpeg)

    def draw(self, rgb, det):
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for (x1, y1, x2, y2), cid, conf in det:
            c = COLORS[cid % len(COLORS)]
            p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
            if getattr(self.model, 'clip', True):
                cv2.rectangle(bgr, p1, p2, c, 2)
            else:                       # 桶子模型：畫圓和圓心，圓心可能在畫面外
                center = (int((x1 + x2) / 2), int((y1 + y2) / 2))
                cv2.circle(bgr, center, max(1, int((x2 - x1 + y2 - y1) / 4)), c, 2, cv2.LINE_AA)
                cv2.drawMarker(bgr, center, c, cv2.MARKER_CROSS, 24, 2)
            label = f'{self.names[cid]} {conf:.2f}'
            cv2.putText(bgr, label, (max(p1[0], 0), max(p1[1] - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
        return bgr

    @staticmethod
    def to_image(bgr, header):
        m = Image()
        m.header = header
        m.height, m.width = bgr.shape[:2]
        m.encoding = 'bgr8'
        m.step = m.width * 3
        m.data.frombytes(bgr.tobytes())
        return m

    def to_jpeg(self, bgr, header):
        ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return None
        m = CompressedImage()
        m.header = header
        # image_transport 的寫法：「解碼後要還原成的 encoding; jpeg compressed 壓縮時的 encoding」
        m.format = 'bgr8; jpeg compressed bgr8'
        m.data.frombytes(buf.tobytes())
        return m

    def report(self):
        now = time.monotonic()
        seconds, self.report_t = now - self.report_t, now
        stats, self.stats = self.stats, {}
        for camera, st in sorted(stats.items()):
            self.get_logger().info(f'{camera}: {st.line(seconds)}')
        if not stats:
            self.get_logger().warn('no images in the last 5 s')


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.annotator.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
