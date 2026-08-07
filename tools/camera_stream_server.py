#!/usr/bin/env python3
"""Serve REAL-1's cameras as MJPEG over HTTP so the laptop can see them.

Runs *on REAL-1*. The laptop cannot join the robot's DDS graph (each sandboxed
process gets its own network namespace, so discovery fails -- see CLAUDE.md),
so frames are re-published as MJPEG and pulled through an SSH tunnel instead.

Two ways to get frames, auto-selected:

  ros     subscribe to sensor_msgs/Image topics (default when a camera topic
          is live). This is the one you normally want: the bringup launch
          already owns all three cameras, so the devices are busy and only the
          ROS graph can hand out frames.
  device  open the RealSense / OAK / arm RTSP directly. Only works when the
          ROS stack is NOT running.

An ArUco overlay is drawn on colour streams and the visible marker IDs are
listed along the bottom edge, so you can tell at a glance whether a marker is
actually in frame.

    ./camera_stream_server.py                       # auto
    ./camera_stream_server.py --list                # show what it would serve
    ./camera_stream_server.py --mode ros --include-depth

Then from the laptop:  ssh -L 8420:localhost:8420 kinova@10.12.140.145
and open http://localhost:8420/   (or just run view_real1_cameras.sh)
"""

from __future__ import annotations

import argparse
import os
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Must be set before cv2 initialises its FFmpeg backend. Forces RTSP over TCP
# and bounds the connect, so an arm camera that is not serving fails fast
# instead of blocking a grab thread for minutes.
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS",
                      "rtsp_transport;tcp|stimeout;5000000")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

DEFAULT_PORT = 8420
BOUNDARY = "frameboundary"

# Both dictionaries are in use in this workspace (my_handeye_config uses
# DICT_5X5_250, ros2_aruco defaults to DICT_4X4_50), so scan both by default
# rather than making the user guess which one their tag came from.
DEFAULT_DICTS = ("DICT_4X4_50", "DICT_5X5_250")

# Nicer names for the topics this workspace actually publishes.
TOPIC_LABELS = {
    "/realsense/camera/color/image_raw": ("realsense-color", "RealSense D435i (colour)"),
    "/realsense/camera/depth/image_raw": ("realsense-depth", "RealSense D435i (depth)"),
    "/camera/color/image_raw": ("wrist-color", "Kinova wrist camera (colour)"),
    "/camera/depth/image_raw": ("wrist-depth", "Kinova wrist camera (depth)"),
    "/global_camera/color/image_raw": ("oak-color", "OAK-D global camera (colour)"),
    "/global_camera/depth/image_raw": ("oak-depth", "OAK-D global camera (depth)"),
}


# --------------------------------------------------------------------------
# Drawing
# --------------------------------------------------------------------------


def _label(frame, text, org, colour=(255, 255, 255), scale=0.6):
    """Draw text with a dark outline so it stays readable over any scene."""
    thick = max(3, int(round(scale * 6)))
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick, cv2.LINE_AA)
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)


def _wrap(items, width, scale=0.55, sep=", "):
    """Greedily pack `items` into lines that fit `width` pixels."""
    lines, current = [], ""
    for item in items:
        candidate = f"{current}{sep}{item}" if current else item
        (w, _), _ = cv2.getTextSize(candidate, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        if w > width and current:
            lines.append(current)
            current = item
        else:
            current = candidate
    if current:
        lines.append(current)
    return lines


class ArucoOverlay:
    """Detects markers from several dictionaries and annotates the frame."""

    def __init__(self, dict_names):
        self.detectors = []
        for name in dict_names:
            attr = getattr(cv2.aruco, name, None)
            if attr is None:
                print(f"[aruco] unknown dictionary {name!r}, skipping", file=sys.stderr)
                continue
            dictionary = cv2.aruco.getPredefinedDictionary(attr)
            params = cv2.aruco.DetectorParameters()
            self.detectors.append((name, cv2.aruco.ArucoDetector(dictionary, params)))

    def annotate(self, frame):
        if not self.detectors:
            return frame
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = frame.shape[:2]
        seen = []
        for name, detector in self.detectors:
            corners, ids, _ = detector.detectMarkers(gray)
            if ids is None or len(ids) == 0:
                continue
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            short = name.replace("DICT_", "").replace("_250", "").replace("_50", "")
            for marker_id, corner in zip(ids.flatten(), corners):
                seen.append(f"{name.replace('DICT_', '')}:{marker_id}")
                # Anchor above the marker's top-left corner rather than its
                # centre: markers cluster on a sheet, and centred labels from
                # two dictionaries land on top of each other.
                pts = corner.reshape(4, 2)
                x, y = pts[pts[:, 1].argmin()]
                _label(frame, f"{short}:{marker_id}",
                       (int(x), max(12, int(y) - 6)), (255, 220, 120), scale=0.45)

        if seen:
            lines = _wrap(sorted(set(seen)), w - 90)
            colour = (80, 255, 80)
        else:
            lines, colour = ["none in view"], (80, 80, 255)
        # Stack the summary upward from the bottom edge so it never runs off.
        for i, line in enumerate(reversed(lines)):
            prefix = "markers: " if i == len(lines) - 1 else "          "
            _label(frame, prefix + line, (8, h - 10 - i * 20), colour, scale=0.55)
        return frame


# --------------------------------------------------------------------------
# Sources
# --------------------------------------------------------------------------


class Source:
    """A camera feed reduced to a single latest-JPEG slot.

    Only the most recent frame is kept, so a slow HTTP client gets fresher
    frames rather than a backlog -- which is what you want when aiming a
    camera. Subclasses either push frames in (`submit`) or implement the
    open/read/close pull loop.
    """

    def __init__(self, name, description, overlay=None, jpeg_quality=80):
        self.name = name
        self.description = description
        self.overlay = overlay
        self.jpeg_quality = jpeg_quality
        self.status = "waiting for frames"
        self._jpeg = None
        self._seq = 0
        self._cond = threading.Condition()
        self._stop = threading.Event()

    # -- output side -------------------------------------------------------
    def submit(self, frame):
        """Annotate, encode and publish one BGR frame to any HTTP clients."""
        if self.overlay is not None:
            frame = self.overlay.annotate(frame)
        _label(frame, self.name, (8, 24))
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return
        with self._cond:
            self._jpeg = buf.tobytes()
            self._seq += 1
            self.status = "live"
            self._cond.notify_all()

    def latest(self, last_seq, timeout=2.0):
        """Wait briefly for a frame newer than last_seq.

        Returns (jpeg_or_None, seq). Returning on timeout rather than blocking
        forever is what lets the HTTP handler emit a status placeholder for a
        camera that has never produced a frame.
        """
        with self._cond:
            if self._seq == last_seq and not self._stop.is_set():
                self._cond.wait(timeout=timeout)
            return self._jpeg, self._seq

    def start(self):
        pass

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()


class PollingSource(Source):
    """Source that owns a device and grabs on its own thread, with retries."""

    def open(self):
        raise NotImplementedError

    def read(self):
        """Return a BGR frame, or None if this poll produced nothing."""
        raise NotImplementedError

    def close(self):
        pass

    def start(self):
        threading.Thread(target=self._run, name=self.name, daemon=True).start()

    def _run(self):
        backoff = 2.0
        while not self._stop.is_set():
            try:
                self.open()
            except Exception as exc:  # noqa: BLE001 - surface any driver error in the UI
                self._fail(f"open failed: {exc}")
                if self._stop.wait(backoff):
                    break
                backoff = min(backoff * 2, 30.0)
                continue

            backoff = 2.0
            try:
                while not self._stop.is_set():
                    frame = self.read()
                    if frame is not None:
                        self.submit(frame)
            except Exception as exc:  # noqa: BLE001 - reconnect instead of dying
                self._fail(f"stream lost: {exc}")
            finally:
                try:
                    self.close()
                except Exception:  # noqa: BLE001
                    pass

    def _fail(self, message):
        with self._cond:
            self.status = message
            self._cond.notify_all()
        print(f"[{self.name}] {message}", file=sys.stderr)


class RealSenseHub:
    """One pipeline shared by the colour and depth views of a single D435i.

    A D435i allows exactly one pipeline at a time -- a second `rs.pipeline` on
    the same device fails with VIDIOC_S_FMT EBUSY. So the hub owns the device,
    grabs framesets on its own thread, and fans the streams out.
    """

    def __init__(self, width, height, fps, want_color, want_depth):
        self.width, self.height, self.fps = width, height, fps
        self.want_color, self.want_depth = want_color, want_depth
        self.status = "starting"
        self.error = None
        self._frames = {}
        self._seq = 0
        self._cond = threading.Condition()
        self._stop = threading.Event()

    def start(self):
        threading.Thread(target=self._run, name="realsense-hub", daemon=True).start()

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()

    def _run(self):
        backoff = 2.0
        while not self._stop.is_set():
            pipeline = None
            try:
                import pyrealsense2 as rs

                cfg = rs.config()
                if self.want_color:
                    cfg.enable_stream(rs.stream.color, self.width, self.height,
                                      rs.format.bgr8, self.fps)
                if self.want_depth:
                    cfg.enable_stream(rs.stream.depth, self.width, self.height,
                                      rs.format.z16, self.fps)
                colorizer = rs.colorizer()
                pipeline = rs.pipeline()
                pipeline.start(cfg)
                self.status, self.error = "live", None
                backoff = 2.0

                while not self._stop.is_set():
                    frames = pipeline.wait_for_frames(timeout_ms=5000)
                    grabbed = {}
                    if self.want_color:
                        cf = frames.get_color_frame()
                        if cf:
                            grabbed["color"] = np.asanyarray(cf.get_data())
                    if self.want_depth:
                        df = frames.get_depth_frame()
                        if df:
                            grabbed["depth"] = np.asanyarray(colorizer.colorize(df).get_data())
                    if not grabbed:
                        continue
                    with self._cond:
                        self._frames = grabbed
                        self._seq += 1
                        self._cond.notify_all()
            except Exception as exc:  # noqa: BLE001 - report and retry the device
                self.status = f"realsense unavailable: {exc}"
                self.error = exc
                print(f"[realsense-hub] {self.status}", file=sys.stderr)
                with self._cond:
                    self._cond.notify_all()
                if self._stop.wait(backoff):
                    break
                backoff = min(backoff * 2, 30.0)
            finally:
                if pipeline is not None:
                    try:
                        pipeline.stop()
                    except Exception:  # noqa: BLE001
                        pass

    def get(self, stream, last_seq):
        """Block for a frameset newer than last_seq. Returns (frame, seq)."""
        with self._cond:
            while self._seq == last_seq and not self._stop.is_set():
                if self.error is not None:
                    raise RuntimeError(self.status)
                self._cond.wait(timeout=5.0)
            return self._frames.get(stream), self._seq


class RealSenseSource(PollingSource):
    """One stream (colour or colorized depth) off the shared RealSense hub."""

    def __init__(self, name, stream, hub, **kw):
        super().__init__(name, f"RealSense D435i {stream}", **kw)
        self.stream = stream
        self.hub = hub
        self._hub_seq = 0

    def open(self):
        if self.hub.error is not None:
            raise RuntimeError(self.hub.status)

    def read(self):
        frame, self._hub_seq = self.hub.get(self.stream, self._hub_seq)
        # copy(): the hub hands the same array to both views and each draws
        # its own overlay on top.
        return None if frame is None else frame.copy()


class OakSource(PollingSource):
    """Luxonis OAK colour camera via depthai."""

    def __init__(self, name, width, height, fps, **kw):
        super().__init__(name, "Luxonis OAK RGB", **kw)
        self.width, self.height, self.fps = width, height, fps
        self.device = None
        self.queue = None

    def open(self):
        import depthai as dai

        pipeline = dai.Pipeline()
        cam = pipeline.create(dai.node.ColorCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam.setPreviewSize(self.width, self.height)
        cam.setInterleaved(False)
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam.setFps(self.fps)
        out = pipeline.create(dai.node.XLinkOut)
        out.setStreamName("preview")
        cam.preview.link(out.input)

        self.device = dai.Device(pipeline)
        self.queue = self.device.getOutputQueue("preview", maxSize=1, blocking=False)

    def read(self):
        pkt = self.queue.get()
        return pkt.getCvFrame() if pkt is not None else None

    def close(self):
        if self.device is not None:
            self.device.close()
            self.device = None


class CaptureSource(PollingSource):
    """Anything cv2.VideoCapture can open: the arm's RTSP streams, or /dev/videoN."""

    def __init__(self, name, target, description, **kw):
        super().__init__(name, description, **kw)
        self.target = target
        self.cap = None

    def open(self):
        self.cap = cv2.VideoCapture(self.target)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {self.target}")
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("read failed")
        return frame

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


# --------------------------------------------------------------------------
# ROS mode
# --------------------------------------------------------------------------


def imgmsg_to_bgr(msg):
    """sensor_msgs/Image -> BGR ndarray, without depending on cv_bridge.

    cv_bridge is not reliably importable from every python on REAL-1, and the
    handful of encodings the cameras here emit are trivial to convert.
    """
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(msg.height, msg.step // 3, 3)[:, : msg.width]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc in ("rgba8", "bgra8"):
        img = buf.reshape(msg.height, msg.step // 4, 4)[:, : msg.width]
        code = cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc == "mono8":
        img = buf.reshape(msg.height, msg.step)[:, : msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if enc in ("16uc1", "mono16"):
        depth = buf.view(np.uint16).reshape(msg.height, msg.step // 2)[:, : msg.width]
        # Scale to the observed range so near/far structure stays visible
        # regardless of how deep the scene is.
        valid = depth[depth > 0]
        if valid.size == 0:
            return np.zeros((msg.height, msg.width, 3), np.uint8)
        lo, hi = int(valid.min()), int(valid.max())
        norm = np.clip((depth.astype(np.float32) - lo) / max(hi - lo, 1), 0, 1)
        return cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_JET)
    if enc == "32fc1":
        depth = buf.view(np.float32).reshape(msg.height, msg.step // 4)[:, : msg.width]
        finite = depth[np.isfinite(depth) & (depth > 0)]
        if finite.size == 0:
            return np.zeros((msg.height, msg.width, 3), np.uint8)
        lo, hi = float(finite.min()), float(finite.max())
        norm = np.clip((np.nan_to_num(depth) - lo) / max(hi - lo, 1e-6), 0, 1)
        return cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_JET)

    raise ValueError(f"unsupported encoding {msg.encoding!r}")


class RosImageBridge:
    """Subscribes to image topics and pushes decoded frames into Sources."""

    def __init__(self, topics_to_sources):
        self.topics_to_sources = topics_to_sources
        self._node = None
        self._executor = None

    def start(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = Node("camera_stream_server")

        for topic, source in self.topics_to_sources.items():
            # Sensor-data QoS is best-effort, which is compatible with both the
            # best-effort and reliable publishers in this workspace.
            self._node.create_subscription(
                Image, topic,
                lambda msg, s=source: self._on_image(msg, s),
                qos_profile_sensor_data,
            )
            source.status = f"subscribed to {topic}, waiting for frames"

        thread = threading.Thread(target=self._spin, name="ros-spin", daemon=True)
        thread.start()

    def _on_image(self, msg, source):
        try:
            source.submit(imgmsg_to_bgr(msg))
        except Exception as exc:  # noqa: BLE001 - one bad frame must not kill the node
            source.status = f"decode failed: {exc}"

    def _spin(self):
        import rclpy

        try:
            rclpy.spin(self._node)
        except Exception as exc:  # noqa: BLE001
            print(f"[ros] spin ended: {exc}", file=sys.stderr)

    def stop(self):
        import rclpy

        try:
            if self._node is not None:
                self._node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


def discover_ros_topics(include_depth=False, settle=3.0):
    """List live sensor_msgs/Image topics. Empty list if ROS is not reachable."""
    try:
        import rclpy
        from rclpy.node import Node
    except ImportError as exc:
        print(f"[detect] rclpy unavailable ({exc}); ROS mode not possible", file=sys.stderr)
        return []

    try:
        if not rclpy.ok():
            rclpy.init(args=None)
        node = Node("camera_stream_probe")
        try:
            # Discovery is asynchronous; without a settle the graph looks empty.
            threading.Event().wait(settle)
            found = [
                name for name, types in node.get_topic_names_and_types()
                if "sensor_msgs/msg/Image" in types
            ]
        finally:
            node.destroy_node()
            rclpy.shutdown()
    except Exception as exc:  # noqa: BLE001
        print(f"[detect] ROS graph probe failed: {exc}", file=sys.stderr)
        return []

    if not include_depth:
        found = [t for t in found if "depth" not in t.lower()]
    return sorted(found)


def topic_label(topic):
    """(short_name, description) for a topic, with a sane fallback."""
    if topic in TOPIC_LABELS:
        return TOPIC_LABELS[topic]
    name = topic.strip("/").replace("/image_raw", "").replace("/", "-")
    return name or "camera", topic


# --------------------------------------------------------------------------
# Device-mode detection
# --------------------------------------------------------------------------

KORTEX_COLOR = "kortex-color"
KORTEX_DEPTH = "kortex-depth"
DEVICE_SOURCES = ("realsense-color", "realsense-depth", "oak-color", KORTEX_COLOR, KORTEX_DEPTH)


def build_device_source(kind, args, overlay, hub=None):
    """Instantiate one device source by name. Colour streams get the overlay."""
    common = dict(jpeg_quality=args.jpeg_quality)
    if kind == "realsense-color":
        return RealSenseSource(kind, "color", hub, overlay=overlay, **common)
    if kind == "realsense-depth":
        # Depth is colorized for display only -- markers are not detectable in it.
        return RealSenseSource(kind, "depth", hub, **common)
    if kind == "oak-color":
        return OakSource(kind, args.width, args.height, args.fps, overlay=overlay, **common)
    if kind == KORTEX_COLOR:
        return CaptureSource(kind, f"rtsp://{args.arm_ip}/color",
                             "Kinova wrist camera (colour)", overlay=overlay, **common)
    if kind == KORTEX_DEPTH:
        return CaptureSource(kind, f"rtsp://{args.arm_ip}/depth",
                             "Kinova wrist camera (depth)", **common)
    raise ValueError(f"unknown source {kind!r}")


def detect_device_sources(args):
    """Pick the devices that look free, so device mode auto just works."""
    found = []

    try:
        import pyrealsense2 as rs

        if len(rs.context().query_devices()) > 0:
            found += ["realsense-color"]
            if args.include_depth:
                found.append("realsense-depth")
    except Exception as exc:  # noqa: BLE001
        print(f"[detect] realsense unavailable: {exc}", file=sys.stderr)

    try:
        import depthai as dai

        if dai.Device.getAllAvailableDevices():
            found.append("oak-color")
        else:
            print("[detect] no free OAK device (a running ROS node may already hold it)",
                  file=sys.stderr)
    except Exception as exc:  # noqa: BLE001
        print(f"[detect] depthai unavailable: {exc}", file=sys.stderr)

    # An open port is not enough: the arm answers on 554 but returns 503 SETUP
    # when its vision stream is already claimed (kinova_vision holds it while
    # the bringup launch runs), so try a real open.
    if not _port_open(args.arm_ip, 554):
        print(f"[detect] no RTSP on {args.arm_ip}:554, skipping arm camera", file=sys.stderr)
    elif _rtsp_opens(f"rtsp://{args.arm_ip}/color"):
        found.append(KORTEX_COLOR)
    else:
        print(f"[detect] {args.arm_ip} refused the colour stream (already claimed, or the "
              f"vision module is not serving). Skipping.", file=sys.stderr)

    return found


def _port_open(host, port, timeout=2.0):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _rtsp_opens(url, timeout=8.0):
    """True if the stream really yields a frame.

    OpenCV/FFmpeg retries a refused RTSP SETUP well past any socket timeout, so
    the probe runs on a throwaway thread and we simply stop waiting on it.
    """
    result = {}

    def probe():
        cap = cv2.VideoCapture(url)
        try:
            result["ok"] = cap.isOpened() and cap.read()[0]
        except Exception:  # noqa: BLE001
            result["ok"] = False
        finally:
            cap.release()

    t = threading.Thread(target=probe, daemon=True)
    t.start()
    t.join(timeout)
    return bool(result.get("ok"))


# --------------------------------------------------------------------------
# HTTP
# --------------------------------------------------------------------------

INDEX_CSS = """
body { background:#111; color:#ddd; font-family:system-ui,sans-serif; margin:0; padding:18px; }
h1 { font-size:18px; margin:0 0 4px; }
p.sub { color:#888; font-size:13px; margin:0 0 18px; }
.grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(440px,1fr)); gap:16px; }
.card { background:#1b1b1b; border:1px solid #2e2e2e; border-radius:8px; overflow:hidden; }
.card h2 { font-size:14px; margin:0; padding:10px 12px; border-bottom:1px solid #2e2e2e; }
.card h2 span { color:#888; font-weight:normal; }
.card img { width:100%; display:block; background:#000; }
"""


def make_handler(sources):
    by_name = {s.name: s for s in sources}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *a):  # quieter console
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._index()
            elif self.path.startswith("/stream/"):
                self._stream(self.path[len("/stream/"):])
            else:
                self.send_error(404)

        def _index(self):
            cards = "".join(
                f'<div class="card"><h2>{s.name} <span>&mdash; {s.description}</span></h2>'
                f'<img src="/stream/{s.name}" alt="{s.name}"></div>'
                for s in sources
            )
            body = (
                "<!doctype html><meta charset=utf-8><title>REAL-1 cameras</title>"
                f"<style>{INDEX_CSS}</style>"
                "<h1>REAL-1 cameras</h1>"
                "<p class=sub>Detected marker IDs are drawn on each colour stream and listed "
                "along the bottom edge.</p>"
                f'<div class="grid">{cards}</div>'
            ).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _stream(self, name):
            source = by_name.get(name)
            if source is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seq = 0
            try:
                while True:
                    jpeg, seq = source.latest(seq)
                    if jpeg is None:
                        # Nothing captured yet -- show why, rather than a dead box.
                        jpeg = _placeholder(source)
                    self.wfile.write(
                        b"--" + BOUNDARY.encode() + b"\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n"
                    )
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def _placeholder(source):
    img = np.full((360, 640, 3), 24, dtype=np.uint8)
    _label(img, source.name, (16, 40))
    _label(img, source.status, (16, 76), (90, 160, 255))
    ok, buf = cv2.imencode(".jpg", img)
    return buf.tobytes() if ok else b""


# --------------------------------------------------------------------------


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--mode", choices=("auto", "ros", "device"), default="auto",
                   help="frame source: ROS topics, direct device access, or auto (default)")
    p.add_argument("--topics", default="",
                   help="ROS mode: comma-separated image topics (default: discover)")
    p.add_argument("--sources", default="auto",
                   help="device mode: auto, or any of " + ", ".join(DEVICE_SOURCES))
    p.add_argument("--include-depth", action="store_true",
                   help="also serve depth streams (colorized; no marker detection)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--bind", default="127.0.0.1",
                   help="listen address; default localhost only (reach it via SSH tunnel). "
                        "Use 0.0.0.0 to expose on the LAN.")
    p.add_argument("--arm-ip", default="192.168.1.10", help="Kinova base IP for the wrist camera")
    p.add_argument("--width", type=int, default=640, help="device mode capture width")
    p.add_argument("--height", type=int, default=480, help="device mode capture height")
    p.add_argument("--fps", type=int, default=15, help="device mode capture rate")
    p.add_argument("--jpeg-quality", type=int, default=80)
    p.add_argument("--aruco-dicts", default=",".join(DEFAULT_DICTS),
                   help="ArUco dictionaries to scan for")
    p.add_argument("--no-aruco", action="store_true", help="disable the marker overlay")
    p.add_argument("--list", action="store_true", help="print what would be served, then exit")
    args = p.parse_args(argv)

    topics = [t.strip() for t in args.topics.split(",") if t.strip()]
    mode = args.mode
    if mode in ("auto", "ros") and not topics:
        topics = discover_ros_topics(args.include_depth)
    if mode == "auto":
        mode = "ros" if topics else "device"
        print(f"[mode] {mode}", file=sys.stderr)

    if args.list:
        if mode == "ros":
            for t in topics:
                print(f"{topic_label(t)[0]}\t{t}")
        else:
            for kind in (detect_device_sources(args) if args.sources == "auto"
                         else args.sources.split(",")):
                print(kind)
        return 0

    overlay = None if args.no_aruco else ArucoOverlay(
        [d.strip() for d in args.aruco_dicts.split(",") if d.strip()]
    )

    bridge = hub = None
    if mode == "ros":
        if not topics:
            print(f"no image topics found on ROS_DOMAIN_ID="
                  f"{os.environ.get('ROS_DOMAIN_ID', '0 (unset)')} -- is the bringup launch "
                  f"running? Note the stack on REAL-1 publishes on domain 0, while the rest "
                  f"of this project uses 42.", file=sys.stderr)
            return 1
        sources, mapping = [], {}
        for topic in topics:
            name, desc = topic_label(topic)
            is_depth = "depth" in topic.lower()
            src = Source(name, desc, overlay=None if is_depth else overlay,
                         jpeg_quality=args.jpeg_quality)
            sources.append(src)
            mapping[topic] = src
        bridge = RosImageBridge(mapping)
        bridge.start()
    else:
        kinds = (detect_device_sources(args) if args.sources == "auto"
                 else [s.strip() for s in args.sources.split(",") if s.strip()])
        if not kinds:
            print("no free camera devices -- if the ROS stack is running use --mode ros",
                  file=sys.stderr)
            return 1
        if any(k.startswith("realsense-") for k in kinds):
            hub = RealSenseHub(args.width, args.height, args.fps,
                               want_color="realsense-color" in kinds,
                               want_depth="realsense-depth" in kinds)
            hub.start()
        sources = [build_device_source(k, args, overlay, hub) for k in kinds]

    for s in sources:
        s.start()

    server = ThreadingHTTPServer((args.bind, args.port), make_handler(sources))
    server.daemon_threads = True
    print(f"serving {', '.join(s.name for s in sources)} "
          f"on http://{args.bind}:{args.port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nshutting down", flush=True)
    finally:
        for s in sources:
            s.stop()
        if hub is not None:
            hub.stop()
        if bridge is not None:
            bridge.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
