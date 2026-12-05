import argparse
import csv
from pathlib import Path
import tempfile

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
import yaml


def load_matrices(path, *names):
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ValueError(f"Cannot read {path}")
    try:
        matrices = tuple(storage.getNode(name).mat() for name in names)
    finally:
        storage.release()
    for name, matrix in zip(names, matrices):
        if matrix is None:
            raise ValueError(f"Missing {name} in {path}")
    return matrices


class LabProjection:
    def __init__(self, repo):
        config = repo / "config"
        self.camera_matrix, self.distortion = load_matrices(
            config / "camera_params.yaml", "camera_matrix", "dist_coeffs"
        )
        camera_info_path = repo / "src/hik_camera_ros2_driver/config/camera_info0.yaml"
        camera_info = yaml.safe_load(camera_info_path.read_text(encoding="utf-8"))
        self.image_size = (camera_info["image_width"], camera_info["image_height"])

        rotation, translation = load_matrices(
            config / "out_matrix.yaml", "world_rvec", "world_tvec"
        )
        self.camera_to_world = cv2.Rodrigues(rotation.reshape(3))[0].T
        self.camera_center = -self.camera_to_world @ translation.reshape(3)

        field = (config / "labtest.yaml").read_text(encoding="utf-8")
        self.planes = []
        for name, corners in yaml.safe_load(field.removeprefix("%YAML:1.0\n")).items():
            vertices = np.array([[p["x"], p["y"], p["z"]] for p in corners])
            if len(vertices) < 3 or not np.allclose(vertices[:, 2], vertices[0, 2]):
                raise ValueError(f"{name} must describe a horizontal polygon")
            polygon = np.ascontiguousarray(vertices[:, :2], dtype=np.float32)
            self.planes.append((name, polygon, vertices[0, 2]))

    def intersect(self, u, v):
        pixel = np.array([[[u, v]]], dtype=np.float64)
        nx, ny = cv2.undistortPoints(pixel, self.camera_matrix, self.distortion)[0, 0]
        ray = self.camera_to_world @ np.array([nx, ny, 1.0])
        if abs(ray[2]) < 1e-9:
            return None

        nearest_distance = float("inf")
        nearest_hit = None
        for name, polygon, height in self.planes:
            distance = (height - self.camera_center[2]) / ray[2]
            if not 0 < distance < nearest_distance:
                continue
            x, y = self.camera_center[:2] + distance * ray[:2]
            if cv2.pointPolygonTest(polygon, (float(x), float(y)), False) >= 0:
                nearest_distance = distance
                nearest_hit = (name, x, y, height)
        return nearest_hit


class PointCheck(Node):
    title = "Labtest Coordinate Check"
    preview_size = (1024, 750)
    image_topic = "/camera0_rect/image"

    def __init__(self, projection, output, image):
        super().__init__("whu_labtest_point_check")
        self.projection = projection
        self.output = output
        self.preview = None
        self.clicked = None
        self.dirty = True
        self.label = f"Waiting for {self.image_topic}"
        if image is None:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscription = self.create_subscription(
                Image, self.image_topic, self.on_image, qos
            )
        else:
            self.set_preview(image)

        cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.title, *self.preview_size)
        cv2.moveWindow(self.title, 100, 75)
        cv2.setMouseCallback(self.title, self.on_click)

    def set_preview(self, image, rgb=False):
        preview = cv2.resize(image, self.preview_size, interpolation=cv2.INTER_AREA)
        if self.preview is None:
            self.label = "Left click: XYZ (m)   Q/Esc: close"
        self.preview = cv2.cvtColor(preview, cv2.COLOR_RGB2BGR) if rgb else preview
        self.dirty = True

    def on_image(self, message):
        if (message.width, message.height) != self.projection.image_size:
            self.get_logger().error(
                "Image dimensions differ from the saved calibration",
                throttle_duration_sec=5.0,
            )
            return
        if message.encoding not in ("rgb8", "bgr8"):
            self.get_logger().error(
                f"Expected rgb8 or bgr8, got {message.encoding}",
                throttle_duration_sec=5.0,
            )
            return
        row_bytes = message.width * 3
        if message.step < row_bytes or len(message.data) != message.height * message.step:
            self.get_logger().error("Invalid image buffer", throttle_duration_sec=5.0)
            return
        raw = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
        image = raw[:, :row_bytes].reshape(message.height, message.width, 3)
        self.set_preview(image, rgb=message.encoding == "rgb8")

    def on_click(self, event, x, y, _flags, _userdata):
        if event != cv2.EVENT_LBUTTONDOWN or self.preview is None:
            return
        preview_width, preview_height = self.preview_size
        if not (0 <= x < preview_width and 0 <= y < preview_height):
            return
        width, height = self.projection.image_size
        u = (x + 0.5) * width / preview_width - 0.5
        v = (y + 0.5) * height / preview_height - 0.5
        hit = self.projection.intersect(u, v)
        self.clicked = (x, y)
        self.dirty = True
        if hit is None:
            self.label = "No labtest surface at this pixel"
            return
        name, wx, wy, wz = hit
        self.label = f"{name}: X={wx:.3f}  Y={wy:.3f}  Z={wz:.3f} m"
        self.get_logger().info(self.label)
        with self.output.open("a", encoding="utf-8", newline="") as result:
            csv.writer(result).writerow([
                f"{u:.2f}", f"{v:.2f}", name, f"{wx:.4f}", f"{wy:.4f}", f"{wz:.4f}"
            ])

    def draw(self):
        if not self.dirty:
            return
        width, height = self.preview_size
        if self.preview is None:
            view = np.zeros((height, width, 3), dtype=np.uint8)
        else:
            view = self.preview.copy()
        if self.clicked is not None:
            cv2.drawMarker(view, self.clicked, (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
        cv2.rectangle(view, (0, 0), (width, 44), (20, 20, 20), -1)
        cv2.putText(view, self.label, (12, 29), cv2.FONT_HERSHEY_SIMPLEX,
                    0.75, (245, 245, 245), 2, cv2.LINE_AA)
        cv2.imshow(self.title, view)
        self.dirty = False


def main():
    parser = argparse.ArgumentParser(description="Check world coordinates using config/labtest.yaml")
    parser.add_argument("--image", type=Path, help="Saved rectified image (default: live /camera0_rect/image)")
    parser.add_argument("--output", type=Path, help="CSV destination (default: a new temporary file)")
    args = parser.parse_args()

    image = None
    if args.image is not None:
        image = cv2.imread(str(args.image))
        if image is None:
            parser.error(f"Cannot read image {args.image}")

    repo = Path(__file__).resolve().parents[3]
    projection = LabProjection(repo)
    output = args.output or Path(tempfile.mkdtemp(prefix="whu-labtest-points-")) / "points.csv"
    with output.open("a", encoding="utf-8", newline="") as result:
        if result.tell() == 0:
            csv.writer(result).writerow(["u_px", "v_px", "surface", "x_m", "y_m", "z_m"])
    print(f"Point coordinates: {output.resolve()}", flush=True)

    rclpy.init(args=[])
    viewer = PointCheck(projection, output, image)
    try:
        while rclpy.ok():
            rclpy.spin_once(viewer, timeout_sec=0.04)
            viewer.draw()
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if cv2.getWindowProperty(viewer.title, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cv2.destroyAllWindows()
        viewer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
