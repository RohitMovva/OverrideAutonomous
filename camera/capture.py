"""Live preview and recording for the overhead camera (runs on Windows).

Opens the camera with fixed exposure/gain, shows a preview with a focus score and the
AprilTags it can see, and records runs as near-lossless greyscale H.264 with a
per-frame host timestamp. Each recording is one folder:

    <out>/<YYYYMMDD-HHMMSS>_<label>/
        video.mkv     greyscale H.264 (x264 ultrafast, crf 18 by default)
        frames.csv    frame, t_ns (host perf counter, relative to the first frame), t_unix
        meta.json     camera, lens, settings, frame counts, drops

Windows (from anywhere; uv fetches the packages the first time):
    \\\\wsl.localhost\\<distro>\\...\\OverrideAutonomous\\camera\\capture.cmd [options]

Keys in the preview window:
    r  start / stop recording        s  save a full-resolution snapshot (PNG)
    [ ]  exposure down / up          - =  gain down / up
    p  driver settings dialog        q / Esc  quit

Without a camera, --fake renders a moving robot tag over the floor tags (pipeline check).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import faulthandler
import json
import platform
import queue
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np

CAMERA_DIR = Path(__file__).resolve().parent
DEFAULT_OUT = Path.home() / "Videos" / "robot_camera"
APRILTAG_DICT = cv2.aruco.DICT_APRILTAG_36h11

#: x264 constant-quality setting. Measured on synthetic frames with sensor-like noise
#: (2026-11-23): sub-pixel tag corners move 0.013 px mean / 0.021 px p99 after a crf 18
#: round trip (crf 10: 0.008 / 0.014) at 11 MB/s instead of 35 MB/s; ultrafast encodes
#: 1920x1200 grey at ~300 fps on this laptop, 6x the camera rate.
CRF = 18
#: Frames buffered between the camera and the encoder (~2.3 MB each at 1920x1200).
QUEUE_FRAMES = 200
PREVIEW_WIDTH = 960
#: Run the preview tag detector on every Nth preview frame (it is only for aiming).
DETECT_EVERY = 3


@dataclass
class Settings:
    device: int = 0
    width: int = 1920
    height: int = 1200
    fps: float = 60.0
    #: Camera stream format. MJPG: the ELP AR0234 (USB 2) only reaches 1920x1200 at
    #: 60+ fps compressed. YUY2: uncompressed, for a USB 3 camera such as the B0495.
    fourcc: str = "MJPG"
    #: Windows capture API. msmf (Media Foundation): the ELP's MJPEG at 1920x1200, 63 fps,
    #: handed over decoded as NV12 (2026-11-25). dshow (DirectShow) ignores the MJPEG
    #: request on the ELP and stays on uncompressed YUY2 at 4.9 fps.
    backend: str = "msmf"
    #: DirectShow exposure is log2(seconds): -10 = 1/1024 s (~1 ms), -9 = ~2 ms.
    exposure: float = -10.0
    gain: float = 0.0
    lens: str = "unknown"


@dataclass
class RecordingStats:
    frames: int = 0
    dropped_queue: int = 0   # encoder could not keep up (frames discarded)
    gaps: int = 0            # host interval > 1.5 frame periods (camera or USB dropped)
    first_t_ns: int | None = None
    last_t_ns: int | None = None
    intervals_ms: list = field(default_factory=list)


def has_gui() -> bool:
    """False on the headless OpenCV build (WSL tests venv): record without a preview."""
    try:
        cv2.namedWindow("__probe", cv2.WINDOW_AUTOSIZE)
        cv2.destroyWindow("__probe")
        return True
    except cv2.error:
        return False


def find_ffmpeg() -> str:
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        import shutil
        exe = shutil.which("ffmpeg")
        if exe:
            return exe
        raise SystemExit("ffmpeg not found: install imageio-ffmpeg (capture.cmd does this)")


def ffmpeg_command(exe: str, width: int, height: int, fps: float, path: Path, crf: int = CRF) -> list[str]:
    return [exe, "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "gray",
            "-s", f"{width}x{height}", "-r", f"{fps:g}", "-i", "-",
            "-c:v", "libx264", "-preset", "ultrafast", "-crf", str(crf), "-pix_fmt", "gray",
            "-y", str(path)]


# ---------------------------------------------------------------- sources

def capture_api(name: str) -> int:
    if sys.platform != "win32":
        return cv2.CAP_ANY
    return {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF}[name]


class CameraSource:
    def __init__(self, s: Settings):
        self.cap = cv2.VideoCapture(s.device, capture_api(s.backend))
        if not self.cap.isOpened():
            raise SystemExit(f"camera {s.device} did not open (try --list)")
        # Drivers differ on whether the format must come before or after the size;
        # setting it both ways round is harmless.
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*s.fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, s.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, s.height)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*s.fourcc))
        self.cap.set(cv2.CAP_PROP_FPS, s.fps)
        # Unconverted frames: the Y plane of raw YUY2, or the JPEG bytes of MJPG, which
        # to_grey decodes straight to grey (skips the colour planes, faster than BGR).
        self.raw = bool(self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0))
        self.set_exposure(s.exposure)
        self.set_gain(s.gain)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.fps = float(self.cap.get(cv2.CAP_PROP_FPS)) or s.fps
        self.backend = self.cap.getBackendName()
        self.fourcc = fourcc_name(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.bad_frames = 0

    def probe(self, n: int = 40) -> None:
        """Print what the driver really delivers: the raw frame layout, whether the bytes
        are JPEG, and the measured frame rate (the reported format and rate can be wrong)."""
        print("probing the stream...", flush=True)
        ok, frame = self.cap.read()
        if not ok or frame is None:
            raise SystemExit("camera opened but gave no frame")
        flat = frame.reshape(-1)
        jpeg = flat.size >= 2 and flat[0] == 0xFF and flat[1] == 0xD8
        print(f"raw frame {frame.shape} {frame.dtype}, {flat.size} bytes, starts {bytes(flat[:4]).hex()}"
              f" -> {'JPEG (MJPEG stream)' if jpeg else 'not JPEG'}", flush=True)
        grey = to_grey(frame, self.width, self.height)
        print(f"decoded grey {grey.shape}", flush=True)
        t0, got = time.perf_counter(), 0
        for _ in range(n):
            ok, frame = self.cap.read()
            got += bool(ok)
        dt_s = time.perf_counter() - t0
        print(f"measured {got / dt_s:.1f} fps over {got} frames", flush=True)

    def set_exposure(self, value: float) -> None:
        self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)  # DirectShow: 0.25 = manual
        self.cap.set(cv2.CAP_PROP_EXPOSURE, value)

    def set_gain(self, value: float) -> None:
        self.cap.set(cv2.CAP_PROP_GAIN, value)

    def settings_dialog(self) -> None:
        self.cap.set(cv2.CAP_PROP_SETTINGS, 1)

    def read(self) -> np.ndarray | None:
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return None
        try:
            return to_grey(frame, self.width, self.height)
        except RuntimeError:
            self.bad_frames += 1     # a damaged JPEG: skip it (shows as a gap)
            return None

    def close(self) -> None:
        self.cap.release()


def fourcc_name(code: float) -> str:
    c = int(code)
    chars = [(c >> 8 * i) & 0xFF for i in range(4)]
    if all(32 <= ch < 127 for ch in chars):
        return "".join(map(chr, chars))
    return f"0x{c & 0xFFFFFFFF:08x}"


def to_grey(frame: np.ndarray, width: int, height: int) -> np.ndarray:
    """Grey frame from whatever the driver hands back: raw YUY2 in any shape (Y plane),
    raw NV12 (Media Foundation: the Y plane, then half-size interleaved UV), an
    undecoded MJPEG buffer (decoded to grey), or BGR."""
    flat = frame.reshape(-1)
    if (flat.size >= 2 and flat[0] == 0xFF and flat[1] == 0xD8
            and flat.size not in (width * height, width * height * 3 // 2, 2 * width * height)):
        img = cv2.imdecode(flat, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise RuntimeError("corrupt MJPEG frame")
        return img
    if frame.ndim == 3 and frame.shape[2] == 3:
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if frame.ndim == 3 and frame.shape[2] == 2:
        return np.ascontiguousarray(frame[:, :, 0])
    if flat.size == width * height * 2:
        return np.ascontiguousarray(flat.reshape(height, width, 2)[:, :, 0])
    if flat.size == width * height * 3 // 2:
        return np.ascontiguousarray(flat[:width * height].reshape(height, width))
    if flat.size == width * height:
        return flat.reshape(height, width)
    raise RuntimeError(f"unexpected frame shape {frame.shape} for {width}x{height}")


class FakeSource:
    """Synthetic overhead view: floor tags on a grey floor and a robot tag driving a circle."""

    def __init__(self, s: Settings):
        import yaml
        layout = yaml.safe_load((CAMERA_DIR / "field_layout.yaml").read_text(encoding="utf-8"))
        self.width, self.height, self.fps = s.width, s.height, s.fps
        self.backend = "fake"
        self.fourcc = "fake"
        self.bad_frames = 0
        self.px_per_in = self.width / 160.0  # roughly the planned ceiling view
        d = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT)

        def tag_img(tag_id: int, size_in: float) -> np.ndarray:
            black = int(round(size_in * self.px_per_in))
            cell = max(1, black // 8)
            img = cv2.aruco.generateImageMarker(d, tag_id, black)
            return cv2.copyMakeBorder(img, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)

        self.floor = np.full((self.height, self.width), 110, np.uint8)
        fs = layout["floor_tags"]
        for t in fs["tags"]:
            img = tag_img(t["id"], fs["size_in"])
            cx, cy = self.to_px(t["x_in"] * 0.75, t["y_in"] * 0.4)  # squeeze onto one half-field view
            self.paste(self.floor, img, cx, cy)
        self.robot_tag = tag_img(layout["robot_tags"]["tags"][0]["id"], layout["robot_tags"]["size_in"])
        self.t0 = time.perf_counter()
        self.n = 0
        rng = np.random.default_rng(1)
        self.noise = [rng.integers(-4, 5, (self.height, self.width), dtype=np.int16) for _ in range(4)]

    def to_px(self, x_in: float, y_in: float) -> tuple[int, int]:
        return int(self.width / 2 + x_in * self.px_per_in), int(self.height / 2 + y_in * self.px_per_in)

    @staticmethod
    def paste(dst: np.ndarray, img: np.ndarray, cx: int, cy: int) -> None:
        h, w = img.shape
        x0, y0 = cx - w // 2, cy - h // 2
        dst[y0:y0 + h, x0:x0 + w] = img

    def read(self) -> np.ndarray:
        # pace to the nominal frame rate like a real camera
        due = self.t0 + self.n / self.fps
        delay = due - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        t = self.n / self.fps
        self.n += 1
        frame = self.floor.copy()
        a = 0.8 * t
        x, y = 18 * np.cos(a), 9 * np.sin(a)  # ellipse between the floor tags
        rot = cv2.getRotationMatrix2D((self.robot_tag.shape[1] / 2, self.robot_tag.shape[0] / 2),
                                      np.degrees(a) + 90, 1.0)
        tag = cv2.warpAffine(self.robot_tag, rot, self.robot_tag.shape[::-1], borderValue=255)
        self.paste(frame, tag, *self.to_px(x, y))
        noisy = frame.astype(np.int16) + self.noise[self.n % 4]
        return np.clip(noisy, 0, 255).astype(np.uint8)

    def set_exposure(self, value: float) -> None:
        pass

    def set_gain(self, value: float) -> None:
        pass

    def settings_dialog(self) -> None:
        pass

    def close(self) -> None:
        pass


# ---------------------------------------------------------------- recording

class Recorder:
    """Encoder process fed from a bounded queue so a slow disk never stalls the camera."""

    def __init__(self, folder: Path, src, settings: Settings, label: str, crf: int = CRF):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.src, self.settings, self.label, self.crf = src, settings, label, crf
        self.stats = RecordingStats()
        self.queue: queue.Queue = queue.Queue(maxsize=QUEUE_FRAMES)
        self.started_unix = time.time()
        self.started_ns = None
        self.proc = subprocess.Popen(ffmpeg_command(find_ffmpeg(), src.width, src.height, src.fps,
                                                    folder / "video.mkv", crf), stdin=subprocess.PIPE)
        self.csv_file = open(folder / "frames.csv", "w", newline="\n", encoding="utf-8")
        self.csv = csv.writer(self.csv_file, lineterminator="\n")
        self.csv.writerow(["frame", "t_ns", "t_unix"])
        self.thread = threading.Thread(target=self._drain, daemon=True)
        self.thread.start()

    def push(self, frame: np.ndarray, t_ns: int) -> None:
        st = self.stats
        if self.started_ns is None:
            self.started_ns = t_ns
        if st.last_t_ns is not None:
            gap_ms = (t_ns - st.last_t_ns) / 1e6
            st.intervals_ms.append(gap_ms)
            if gap_ms > 1.5 * 1000 / self.src.fps:
                st.gaps += 1
        st.last_t_ns = t_ns
        try:
            self.queue.put_nowait((frame, t_ns))
        except queue.Full:
            st.dropped_queue += 1

    def _drain(self) -> None:
        while True:
            item = self.queue.get()
            if item is None:
                return
            frame, t_ns = item
            rel = t_ns - self.started_ns
            self.proc.stdin.write(frame.tobytes())
            self.csv.writerow([self.stats.frames, rel, f"{self.started_unix + rel / 1e9:.6f}"])
            self.stats.frames += 1

    def close(self) -> dict:
        self.queue.put(None)
        self.thread.join()
        self.proc.stdin.close()
        self.proc.wait()
        self.csv_file.close()
        iv = np.array(self.stats.intervals_ms) if self.stats.intervals_ms else np.array([0.0])
        meta = {
            "label": self.label,
            "started": dt.datetime.fromtimestamp(self.started_unix).isoformat(timespec="seconds"),
            "camera": {"backend": self.src.backend, "device": self.settings.device, "width": self.src.width,
                       "height": self.src.height, "fps_reported": self.src.fps, "format": self.src.fourcc,
                       "corrupt_frames_skipped": self.src.bad_frames},
            "settings": asdict(self.settings),
            "exposure_units": "DirectShow log2(seconds) on Windows",
            "encoder": {"codec": "libx264", "preset": "ultrafast", "crf": self.crf, "pix_fmt": "gray"},
            "frames_written": self.stats.frames,
            "frames_dropped_encoder_queue": self.stats.dropped_queue,
            "frame_gaps_over_1p5_periods": self.stats.gaps,
            "interval_ms": {"mean": float(iv.mean()), "p99": float(np.percentile(iv, 99)), "max": float(iv.max())},
            "host": {"platform": platform.platform(), "python": platform.python_version(), "opencv": cv2.__version__},
        }
        (self.folder / "meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
        return meta


# ---------------------------------------------------------------- preview

def focus_score(grey: np.ndarray) -> float:
    """Variance of the Laplacian over the centre quarter: higher is sharper (compare, don't read absolutely)."""
    h, w = grey.shape
    roi = grey[h // 4:3 * h // 4, w // 4:3 * w // 4]
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


class Preview:
    def __init__(self):
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(APRILTAG_DICT))
        self.count = 0
        self.last_tags: list[tuple[int, np.ndarray]] = []
        cv2.namedWindow("overhead camera", cv2.WINDOW_NORMAL)

    def show(self, grey: np.ndarray, lines: list[str]) -> int:
        scale = PREVIEW_WIDTH / grey.shape[1]
        small = cv2.resize(grey, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        self.count += 1
        if self.count % DETECT_EVERY == 0:
            corners, ids, _ = self.detector.detectMarkers(small)
            self.last_tags = [] if ids is None else list(zip(ids.ravel().tolist(), corners))
        view = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
        for tag_id, c in self.last_tags:
            pts = c.reshape(-1, 2).astype(np.int32)
            cv2.polylines(view, [pts], True, (0, 200, 255), 2)
            cv2.putText(view, str(tag_id), tuple(pts.mean(axis=0).astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 200, 255), 2)
        lines = lines + [f"tags: {sorted(t for t, _ in self.last_tags)}"]
        for i, text in enumerate(lines):
            cv2.putText(view, text, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(view, text, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow("overhead camera", view)
        return cv2.waitKey(1) & 0xFF


# ---------------------------------------------------------------- main loop

class Grabber:
    """Reads the camera on its own thread so preview drawing never delays a frame."""

    def __init__(self, src):
        self.src = src
        self.latest: tuple[np.ndarray, int] | None = None
        self.recorder: Recorder | None = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.frames = 0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        while not self.stop.is_set():
            frame = self.src.read()
            t_ns = time.perf_counter_ns()
            if frame is None:
                continue
            self.frames += 1
            with self.lock:
                self.latest = (frame, t_ns)
                if self.recorder is not None:
                    self.recorder.push(frame, t_ns)


def list_devices(api: str = "msmf") -> None:
    """Each camera index, and what it grants for 1920x1200 in each format."""
    backend = capture_api(api)
    for i in range(6):
        for fmt in ("MJPG", "YUY2"):
            cap = cv2.VideoCapture(i, backend)
            if not cap.isOpened():
                cap.release()
                break
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1200)
            cap.set(cv2.CAP_PROP_FPS, 120)
            print(f"device {i} asked {fmt}: got {fourcc_name(cap.get(cv2.CAP_PROP_FOURCC))} "
                  f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}"
                  f" @ {cap.get(cv2.CAP_PROP_FPS):g} fps max ({cap.getBackendName()})")
            cap.release()


def run(args) -> int:
    s = Settings(device=args.device, width=args.width, height=args.height, fps=args.fps,
                 fourcc=args.fourcc.upper(), backend=args.backend, exposure=args.exposure, gain=args.gain, lens=args.lens)
    src = FakeSource(s) if args.fake else CameraSource(s)
    print(f"{src.backend}: {src.width}x{src.height} @ {src.fps:g} fps"
          + ("" if args.fake else f", format {src.fourcc}, unconverted frames: {src.raw}"))
    if (src.width, src.height) != (s.width, s.height):
        print(f"WARNING: asked for {s.width}x{s.height}, got {src.width}x{src.height}. An uncompressed "
              "(YUY2) stream over USB 2 cannot carry full size: use --fourcc MJPG, or a USB 3 port for YUY2.")
    # Media Foundation decodes MJPEG itself and hands over NV12: that is the expected result.
    if not args.fake and src.fourcc != s.fourcc and not (s.backend == "msmf" and src.fourcc == "NV12"):
        print(f"WARNING: asked for {s.fourcc}, the driver gave {src.fourcc} (see --list).")
    if not args.fake:
        src.probe()
    if src.fps + 0.5 < s.fps:
        print(f"WARNING: asked for {s.fps:g} fps, the driver reports {src.fps:g}; watch the preview's fps.")
    out = Path(args.out)
    gui = not args.no_preview and has_gui()
    if not gui and not args.record:
        raise SystemExit("no preview available (headless OpenCV): use --record with --seconds")
    grab = Grabber(src)
    preview = Preview() if gui else None

    def start_recording() -> Recorder:
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        folder = out / f"{stamp}_{args.label}"
        print(f"recording -> {folder}")
        return Recorder(folder, src, s, args.label, args.crf)

    def stop_recording(rec: Recorder) -> None:
        meta = rec.close()
        print(f"saved {meta['frames_written']} frames, encoder drops {meta['frames_dropped_encoder_queue']}, "
              f"gaps {meta['frame_gaps_over_1p5_periods']}, interval p99 {meta['interval_ms']['p99']:.1f} ms")

    if args.record:
        with grab.lock:
            grab.recorder = start_recording()
    t_start = time.perf_counter()
    last_count, last_t, fps_seen = 0, time.perf_counter(), 0.0
    try:
        while True:
            now = time.perf_counter()
            if now - last_t >= 1.0:
                fps_seen = (grab.frames - last_count) / (now - last_t)
                last_count, last_t = grab.frames, now
            if args.seconds and grab.recorder is not None and now - t_start >= args.seconds:
                break
            if preview is None:
                time.sleep(0.05)
                continue
            with grab.lock:
                latest = grab.latest
                rec = grab.recorder
            if latest is None:
                cv2.waitKey(10)
                continue
            frame, _ = latest
            status = (f"REC {rec.stats.frames} fr, drops {rec.stats.dropped_queue}, gaps {rec.stats.gaps}"
                      if rec else "preview (r = record)")
            key = preview.show(frame, [
                f"{fps_seen:4.1f} fps   exposure {s.exposure:g}   gain {s.gain:g}   lens {s.lens}",
                f"focus {focus_score(frame):7.1f}   mean level {frame.mean():5.1f}   max {int(frame.max())}",
                status,
            ])
            if key in (ord("q"), 27):
                break
            if key == ord("r"):
                with grab.lock:
                    rec, grab.recorder = grab.recorder, (None if grab.recorder else start_recording())
                if rec is not None:
                    stop_recording(rec)
            elif key == ord("s"):
                snap = out / "snapshots"
                snap.mkdir(parents=True, exist_ok=True)
                p = snap / f"{dt.datetime.now():%Y%m%d-%H%M%S-%f}_{s.lens}.png"
                cv2.imwrite(str(p), frame)
                print(f"snapshot {p}")
            elif key in (ord("["), ord("]")):
                s.exposure += -1 if key == ord("[") else 1
                src.set_exposure(s.exposure)
            elif key in (ord("-"), ord("=")):
                s.gain = max(0.0, s.gain + (-8 if key == ord("-") else 8))
                src.set_gain(s.gain)
            elif key == ord("p"):
                src.settings_dialog()
    finally:
        grab.stop.set()
        grab.thread.join(timeout=2)
        with grab.lock:
            rec, grab.recorder = grab.recorder, None
        if rec is not None:
            stop_recording(rec)
        src.close()
        if preview is not None:
            cv2.destroyAllWindows()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="probe camera indices 0-5 and exit")
    ap.add_argument("--device", type=int, default=0)
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1200)
    ap.add_argument("--fps", type=float, default=60.0)
    ap.add_argument("--backend", default="msmf", choices=["dshow", "msmf"],
                    help="Windows capture API: msmf (Media Foundation, default) or dshow (DirectShow)")
    ap.add_argument("--fourcc", default="MJPG", choices=["MJPG", "YUY2", "mjpg", "yuy2"],
                    help="stream format: MJPG (default; the USB 2 ELP) or YUY2 (uncompressed, USB 3 cameras)")
    ap.add_argument("--exposure", type=float, default=-10.0,
                    help="DirectShow log2 seconds: -10 ~ 1 ms (default), -9 ~ 2 ms")
    ap.add_argument("--gain", type=float, default=0.0)
    ap.add_argument("--lens", default="unknown", help="lens label saved with each run, e.g. elp126, stock, wide120")
    ap.add_argument("--label", default="run", help="name appended to each recording folder")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--record", action="store_true", help="start recording immediately")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (with --record)")
    ap.add_argument("--crf", type=int, default=CRF, help=f"x264 quality, lower = bigger files (default {CRF})")
    ap.add_argument("--no-preview", action="store_true")
    ap.add_argument("--fake", action="store_true", help="synthetic camera (no hardware)")
    args = ap.parse_args(argv)
    faulthandler.enable()   # a crash inside OpenCV prints where it happened instead of a silent exit
    if args.list:
        list_devices(args.backend)
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
