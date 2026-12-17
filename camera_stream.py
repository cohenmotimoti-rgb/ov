"""Send drone camera frames to a stream URL. The URL scheme picks the sender.

Supported:
    rtsp://HOST:PORT/PATH
    zmq:tcp://HOST:PORT[?format=raw|jpeg][&topic=camera/image][&quality=80]
"""

import os
import queue
import socket
import subprocess
import threading
import time
from urllib.parse import parse_qs, urlparse

import carb

MEDIAMTX = "/opt/mediamtx/mediamtx"
MEDIAMTX_CONFIG = "/opt/mediamtx/mediamtx.yml"
# MediaMTX drops a publisher that sends nothing for readTimeout (default 10 s). A stalled
# simulation (heavy swapping) easily exceeds that, so the server we start waits longer.
MEDIAMTX_READ_TIMEOUT = "60s"
# After ffmpeg dies (e.g. the server dropped it), wait this long before starting a new one.
FFMPEG_RESTART_DELAY = 2.0


def open_stream(url, width, height, fps):
    if url.startswith("rtsp://"):
        return RtspStream(url, width, height, fps)
    if url.startswith("zmq:"):
        return ZmqStream(url, width, height)
    raise ValueError(f"unsupported stream URL {url!r} (supported: rtsp://, zmq:tcp://)")


def _listening(host, port):
    try:
        socket.create_connection((host, port), timeout=1.0).close()
        return True
    except OSError:
        return False


def _is_local(host):
    """True if host resolves to an address of this machine (binding to it succeeds)."""
    try:
        addr = socket.gethostbyname(host)
        with socket.socket() as s:
            s.bind((addr, 0))
        return True
    except OSError:
        return False


class _LatestFrameSender:
    """Publishes frames from a background thread through a one-frame buffer.

    If publishing falls behind, the old frame is dropped, so the simulation
    (and PX4 lockstep) never waits on video.
    """

    def __init__(self):
        self._queue = queue.Queue(maxsize=1)
        self._dead = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _publish(self, frame):
        raise NotImplementedError

    def _shutdown(self):
        pass

    def _run(self):
        while (frame := self._queue.get()) is not None:
            try:
                self._publish(frame)
            except Exception as e:  # keep the simulation running, just stop streaming
                carb.log_error(f"[camera_stream] streaming stopped: {type(e).__name__}: {e}")
                self._dead = True
                return

    def send(self, frame):
        """frame: height x width x 4 RGBA uint8 array."""
        if self._dead:
            return
        try:
            self._queue.get_nowait()
        except queue.Empty:
            pass
        self._queue.put_nowait(frame.copy())

    def close(self):
        try:
            self._queue.get_nowait()
        except queue.Empty:
            pass
        self._queue.put_nowait(None)
        self._thread.join(timeout=2.0)
        self._shutdown()


class RtspStream(_LatestFrameSender):
    """Encodes frames to H.264 with ffmpeg and publishes them to an RTSP server.

    If nothing listens at the URL's host:port and the host is this machine,
    a MediaMTX server is started there (and stopped on close).

    If ffmpeg dies (for example the server dropped it after a stall), a new
    ffmpeg is started and streaming resumes; frames in between are dropped.
    A MediaMTX we started is restarted too if it died.
    """

    def __init__(self, url, width, height, fps):
        u = urlparse(url)
        self._url, self._width, self._height, self._fps = url, width, height, fps
        self._host, self._port = u.hostname, u.port or 8554
        self._server = None
        self._ffmpeg = None
        self._retry_at = 0.0

        if not _listening(self._host, self._port):
            if not _is_local(self._host):
                raise RuntimeError(f"no RTSP server listening at {self._host}:{self._port}")
            self._start_server()
            carb.log_warn(f"[camera_stream] started MediaMTX RTSP server on port {self._port}")

        self._start_ffmpeg()
        super().__init__()
        carb.log_warn(f"[camera_stream] streaming {width}x{height} @ {fps} fps to {url}")

    def _start_server(self):
        env = dict(os.environ, MTX_RTSPADDRESS=f":{self._port}", MTX_READTIMEOUT=MEDIAMTX_READ_TIMEOUT,
                   MTX_RTMP="no", MTX_HLS="no", MTX_WEBRTC="no", MTX_SRT="no", MTX_MOQ="no")
        self._server = subprocess.Popen([MEDIAMTX, MEDIAMTX_CONFIG], env=env)
        deadline = time.monotonic() + 10.0
        while not _listening(self._host, self._port):
            if self._server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"MediaMTX did not start on port {self._port}")
            time.sleep(0.1)

    def _start_ffmpeg(self):
        self._ffmpeg = subprocess.Popen(
            [
                "ffmpeg", "-hide_banner", "-loglevel", "warning",
                # frames arrive at whatever rate the simulation runs: stamp them with real time.
                # -framerate 1000 only sets the input time base to 1 ms: without it the stamps were
                # rounded to 1/25 s, so above 25 fps two frames could share one ("Non-monotonic DTS").
                "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{self._width}x{self._height}",
                "-use_wallclock_as_timestamps", "1", "-framerate", "1000", "-i", "-",
                "-an", "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
                "-pix_fmt", "yuv420p", "-g", str(int(self._fps)), "-fps_mode", "passthrough",
                "-enc_time_base", "-1",   # encoder keeps the 1 ms input time base (else 1/guessed fps)
                "-f", "rtsp", "-rtsp_transport", "tcp", self._url,
            ],
            stdin=subprocess.PIPE,
        )

    def _stop_ffmpeg(self):
        if self._ffmpeg is None:
            return
        try:
            self._ffmpeg.stdin.close()
        except OSError:
            pass
        _stop(self._ffmpeg)  # also reaps it, so no zombie is left behind
        self._ffmpeg = None

    def _publish(self, frame):
        if self._ffmpeg is None:
            if time.monotonic() < self._retry_at:
                return  # drop the frame until the next restart attempt
            if self._server is not None and self._server.poll() is not None:
                carb.log_warn("[camera_stream] MediaMTX exited, restarting it")
                self._start_server()
            self._start_ffmpeg()
            carb.log_warn(f"[camera_stream] ffmpeg restarted, streaming to {self._url} again")
        try:
            self._ffmpeg.stdin.write(frame.tobytes())
        except OSError as e:  # BrokenPipeError when ffmpeg died
            carb.log_warn(f"[camera_stream] ffmpeg stopped ({type(e).__name__}: {e}); "
                          f"restarting it in {FFMPEG_RESTART_DELAY:.0f} s")
            self._stop_ffmpeg()
            self._retry_at = time.monotonic() + FFMPEG_RESTART_DELAY

    def _shutdown(self):
        self._stop_ffmpeg()
        if self._server is not None:
            _stop(self._server)


def _stop(proc):
    proc.terminate()
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


class ZmqStream(_LatestFrameSender):
    """PUB socket that connects to the URL, like isaacsim.zmq.bridge's msgpack camera node.

    Each frame is a two-part message [topic, msgpack(bin)]:
      format=raw  (default): the bin is the raw BGR pixels, width*height*3 bytes, row by row
      format=jpeg:           the bin is a JPEG file (decode with cv2.imdecode)
    The size isn't in the message: raw receivers must know --stream_res.
    """

    def __init__(self, url, width, height):
        import cv2
        import msgpack
        import zmq

        u = urlparse(url[len("zmq:"):])
        if u.scheme != "tcp" or not u.hostname or not u.port:
            raise ValueError(f"expected zmq:tcp://HOST:PORT, got {url!r}")
        opts = {k: v[-1] for k, v in parse_qs(u.query).items()}
        self._format = opts.get("format", "raw")
        if self._format not in ("raw", "jpeg"):
            raise ValueError(f"format must be raw or jpeg, got {self._format!r}")
        self._topic = opts.get("topic", "camera/image").encode()
        self._jpeg_params = [cv2.IMWRITE_JPEG_QUALITY, int(opts.get("quality", 80))]
        self._cv2, self._msgpack, self._zmq = cv2, msgpack, zmq

        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.PUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SNDHWM, 1)
        endpoint = f"tcp://{u.hostname}:{u.port}"
        self._socket.connect(endpoint)
        super().__init__()
        carb.log_warn(f"[camera_stream] publishing {width}x{height} {self._format} frames "
                      f"on topic {self._topic.decode()!r} to {endpoint}")

    def _publish(self, frame):
        bgr = self._cv2.cvtColor(frame, self._cv2.COLOR_RGBA2BGR)
        if self._format == "jpeg":
            ok, data = self._cv2.imencode(".jpg", bgr, self._jpeg_params)
            if not ok:
                return
        else:
            data = bgr
        payload = self._msgpack.packb(data.tobytes(), use_bin_type=True)
        try:
            self._socket.send_multipart([self._topic, payload], flags=self._zmq.NOBLOCK)
        except self._zmq.Again:
            pass  # no receiver connected yet: drop the frame, like the bridge node

    def _shutdown(self):
        self._socket.close()
        self._context.term()
