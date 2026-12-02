"""Bottle detection with YOLO / YOLOE.

Takes each image from the camera, passes it to YOLO, keeps
only the bottle detections, and publishes (1) the list of detections and
(2) the image with bounding boxes drawn to view in rqt_image_view / RViz.

    Input   : /camera/color/image_raw            sensor_msgs/Image
    Outputs : /bottles/detections                vision_msgs/Detection2DArray
              /bottles/image_annotated           sensor_msgs/Image

Parameters (change with --ros-args -p name:=value):
    model         YOLO weights. 'yolo11n.pt' = small model pre-trained on COCO,
                  which already knows the "bottle" class. Later on: your own custom weights.
    image_topic   Camera topic.
    confidence    Minimum confidence threshold (0-1). Lower = detects more, but with more false positives.
    classes       YOLOE: text prompts to look for (several descriptions of a bottle; overlapping
                  boxes from different prompts are merged into one). Closed-set YOLO: class
                  names to keep. Default: DEFAULT_CLASSES below.
    extra_class_confidence
                  Minimum confidence for every class except the FIRST one ('bottle', which
                  uses `confidence`). The extra prompts match more non-bottles (e.g. table
                  edges), so they must be surer to count.
    device        '' = automatic (GPU if available), 'cpu', or '0' for the first GPU.
"""

import os
import signal
import sys
import time

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    from cv_bridge import CvBridge

    import torch
    import torchvision
    from ultralytics import YOLO, YOLOE
except ImportError as err:
    # This needs a Python with both ROS and ultralytics: the venv from the README
    # (python3 -m venv --system-site-packages). Started under another one (e.g. conda's
    # (base), which can't load ROS, or the system one without ultralytics), restart under it.
    # Prefer SILVANUS_VENV, then common lab paths (venvs/yolo), then README default.
    candidates = []
    if os.environ.get('SILVANUS_VENV'):
        candidates.append(os.path.expanduser(os.environ['SILVANUS_VENV']))
    candidates.extend([
        os.path.expanduser('~/venvs/yolo'),
        os.path.expanduser('~/silvanus_venv'),
    ])
    for venv in candidates:
        venv_python = os.path.join(venv, 'bin', 'python3')
        if not os.path.exists(venv_python):
            continue
        if os.path.realpath(sys.prefix) == os.path.realpath(venv):
            break
        os.execv(venv_python, [venv_python] + sys.argv)
    hint = candidates[0] if candidates else '~/venvs/yolo'
    sys.exit(f'bottle_detector: {err}. It needs ROS and ultralytics in the same Python: run '
             f'"conda deactivate" and "source {hint}/bin/activate", or set SILVANUS_VENV '
             f'to your venv (e.g. export SILVANUS_VENV=$HOME/venvs/yolo).')


# Several descriptions of the same object: YOLOE scores each prompt separately, and a bottle
# lying on the floor matches 'bottle' poorly. Boxes of the same bottle from different prompts
# are merged, so every bottle still gives ONE detection. Prompts must describe ONLY the
# bottle: 'bottle lying on the floor' matched the whole floor, 'bottle on its side' matched
# tables.
DEFAULT_CLASSES = ['bottle', 'horizontal bottle']
# Overlap (IoU) above which two boxes are taken as the same bottle
MERGE_IOU = 0.5


class BottleDetector(Node):
    def __init__(self) -> None:
        super().__init__('bottle_detector')

        # --- Parameters ---------------------------------------------------
        self.declare_parameter('model', 'yoloe-11l-seg.pt')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('classes', DEFAULT_CLASSES)
        self.declare_parameter('extra_class_confidence', 0.5)
        self.declare_parameter('device', '')
        # true over Wi-Fi (the real robot): a raw 1280x720 image is hundreds of UDP fragments,
        # and best effort drops the whole image when one is lost, so almost none arrive
        self.declare_parameter('reliable', False)

        model_path = self.get_parameter('model').value
        image_topic = self.get_parameter('image_topic').value
        self.confidence = float(self.get_parameter('confidence').value)
        wanted = list(self.get_parameter('classes').value)
        self.extra_confidence = float(self.get_parameter('extra_class_confidence').value)
        self.device = self.get_parameter('device').value or None
        # Per-class minimum confidence: the first class uses `confidence`, the others
        # `extra_class_confidence` (looked up by name in model.names after loading)
        self.main_class = wanted[0] if wanted else 'bottle'

        # --- Load the model ------------------------------------------------
        self.get_logger().info(f'loading model: {model_path} ...')
        if os.path.basename(model_path).startswith('yoloe'):
            # YOLOE (open vocabulary): no fixed classes; it looks for the TEXTS in
            # 'classes' (e.g. ['bottle', 'horizontal bottle']). set_classes turns them into text embeddings once,
            # at start-up; from then on the model only knows those classes.
            self.model = YOLOE(model_path)
            self.model.set_classes(wanted, self.model.get_text_pe(wanted))
            self.class_ids = None  # it only knows the wanted classes: nothing to filter
            self.get_logger().info(
                f'YOLOE looking for {wanted}: {self.main_class!r} confidence >= '
                f'{self.confidence}, the others >= {self.extra_confidence}')
        else:
            # Closed-set YOLO (e.g. yolo11n.pt, COCO): keep only the wanted class ids
            self.model = YOLO(model_path)
            # model.names: dictionary {id: name}, e.g. {39: 'bottle', ...}
            # (descriptions like 'horizontal bottle' only exist for YOLOE: ignored here)
            self.class_ids = [i for i, name in self.model.names.items() if name in wanted]
            if not self.class_ids:
                self.get_logger().error(
                    f'none of the classes {wanted} exists in the model. '
                    f'Available classes: {list(self.model.names.values())}')
                raise SystemExit(1)
            self.get_logger().info(
                f'looking for classes {wanted} (ids {self.class_ids}), '
                f'confidence >= {self.confidence}')

        # --- ROS: inputs and outputs ---------------------------------------
        self.bridge = CvBridge()  # sensor_msgs/Image <-> OpenCV image
        # Depth 1: if YOLO is slower than the camera, always keep the MOST RECENT image and
        # drop the old ones. BEST_EFFORT by default; RELIABLE (parameter reliable) over Wi-Fi,
        # where BEST_EFFORT loses almost every image.
        reliable = bool(self.get_parameter('reliable').value)
        sensor_qos = QoSProfile(depth=1,
                                history=HistoryPolicy.KEEP_LAST,
                                reliability=(ReliabilityPolicy.RELIABLE if reliable
                                             else ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Image, image_topic, self.on_image, sensor_qos)
        self.det_pub = self.create_publisher(Detection2DArray, '/bottles/detections', 10)
        self.img_pub = self.create_publisher(Image, '/bottles/image_annotated', 10)

        self._frames = 0
        self._t0 = time.monotonic()
        self.get_logger().info(f'waiting for images on {image_topic} ...')

    def on_image(self, msg: Image) -> None:
        # 1) ROS Image -> OpenCV matrix (BGR, what YOLO expects)
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 2) Inference ([0]: one image), with the lowest of the thresholds; then
        #    per-class thresholds, THEN merge the boxes of the same bottle from different
        #    prompts (in this order, so a weak extra-prompt box cannot hide a valid
        #    'bottle' box of the same bottle)
        result = self.model.predict(frame,
                                    conf=min(self.confidence, self.extra_confidence),
                                    classes=self.class_ids,
                                    device=self.device,
                                    verbose=False)[0]
        result = self.filter_and_merge(result)

        # 3) Convert the YOLO detections to a standard ROS message
        out = Detection2DArray()
        out.header = msg.header  # same time and frame as the original image
        for xywh, conf, cls in zip(result.boxes.xywh.tolist(),
                                   result.boxes.conf.tolist(),
                                   result.boxes.cls.tolist()):
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = xywh[0]   # box centre x (pixels)
            det.bbox.center.position.y = xywh[1]   # box centre y (pixels)
            det.bbox.size_x = xywh[2]              # width (pixels)
            det.bbox.size_y = xywh[3]              # height (pixels)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self.model.names[int(cls)]
            hyp.hypothesis.score = float(conf)
            det.results.append(hyp)
            out.detections.append(det)
        self.det_pub.publish(out)

        # 4) Image with the boxes drawn, to look at
        annotated = result.plot()
        img_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        img_msg.header = msg.header
        self.img_pub.publish(img_msg)

        # 5) A log line every 2 s: FPS and how many bottles are seen
        self._frames += 1
        elapsed = time.monotonic() - self._t0
        if elapsed >= 2.0:
            fps = self._frames / elapsed
            self._frames, self._t0 = 0, time.monotonic()
            scores = ', '.join(f'{d.results[0].hypothesis.score:.2f}' for d in out.detections)
            self.get_logger().info(
                f'{fps:.1f} FPS | bottles: {len(out.detections)} [{scores}]')


    def min_confidence_for(self, name: str) -> float:
        return self.confidence if name == self.main_class else self.extra_confidence

    def filter_and_merge(self, result):
        """Drop boxes under their class's threshold, then merge overlapping boxes of
        different classes (keep the most confident one)."""
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return result
        conf = boxes.conf
        thresholds = torch.tensor(
            [self.min_confidence_for(self.model.names[int(c)]) for c in boxes.cls.tolist()],
            dtype=conf.dtype, device=conf.device)
        keep = torch.nonzero(conf >= thresholds).flatten()
        if len(keep) > 1:
            merged = torchvision.ops.nms(boxes.xyxy[keep].float(), conf[keep].float(), MERGE_IOU)
            keep = keep[merged]
        return result[keep]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BottleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C under ros2 launch delivers SIGINT twice (terminal + launch); don't let the
        # second one interrupt the cleanup
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
