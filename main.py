# ego_comp_motion_tracking_picam2.py
import cv2
import numpy as np
import time
import math
import serial
from glob import glob
from collections import deque

from picamera2 import Picamera2
from libcamera import controls

# ------------------ Arduino serial helper ------------------
class ArduinoSerial:
    def __init__(self, baud=115200, ports=None, min_period=0.2):
        self.baud = baud
        self._ports_hint = ports or []
        self.min_period = min_period  # small safety gate
        self.ser = None
        self._last_send = 0.0
        self._did_warmup = False

    def _candidate_ports(self):
        if self._ports_hint:
            return self._ports_hint
        return sorted(glob("/dev/ttyACM*") + glob("/dev/ttyUSB*"))

    def connect(self):
        if self.ser and self.ser.is_open:
            return True
        for port in self._candidate_ports():
            try:
                self.ser = serial.Serial(port, self.baud, timeout=0.05, write_timeout=0.05)
                try:
                    self.ser.setDTR(False)
                    self.ser.setRTS(False)
                except Exception:
                    pass
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
                if not self._did_warmup:
                    time.sleep(2.0)  # first open resets Arduino
                    self._did_warmup = True
                print(f"[arduino] connected on {port} @ {self.baud}")
                return True
            except Exception:
                continue
        return False

    def send_heading(self, heading_deg):
        # allow tuple/list like (heading, speed)
        if isinstance(heading_deg, (tuple, list)):
            if not heading_deg:
                return False
            heading_deg = heading_deg[0]
        try:
            heading = float(heading_deg)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(heading):
            return False

        now = time.monotonic()
        if now - self._last_send < self.min_period:
            return True

        if not (self.ser and self.ser.is_open) and not self.connect():
            return False

        try:
            self.ser.write(f"HDG:{heading:.0f}\n".encode("ascii"))
            self._last_send = now
            print(f"[arduino] SENT {heading:.0f}°")
            return True
        except Exception:
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
            return False

    def close(self):
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

# ------------------ Heading utilities ------------------
def heading_deg_from_velocity(vx: float, vy: float, eps: float = 1e-3):
    speed = math.hypot(vx, vy)
    if speed < eps:
        return None, speed          # too small to trust
    # 0° = up, + right, − left, range [-180, 180]
    heading = math.degrees(math.atan2(vx, -vy))
    if heading > 180:
        heading -= 360
    if heading <= -180:
        heading += 360
    return heading, speed

def heading_deg_from_points(x0, y0, x1, y1, min_dist=1.0):
    dx = (x1 - x0)
    dy = (y1 - y0)
    if math.hypot(dx, dy) < min_dist:
        return None
    h = math.degrees(math.atan2(dx, -dy))  # same convention: 0° up, + right
    if h > 180:  h -= 360
    if h <= -180: h += 360
    return h

# ------------------ Episode tracker (fire once per throw) ------------------
class ThrowEpisode:
    """
    Start when object moves 'fast', collect centroids, end when it stops or disappears.
    Then compute final heading from first -> smoothed last centroid and return it (once).
    """
    def __init__(self,
                 start_speed_px_s=80.0,   # needs tuning for your scale
                 end_speed_px_s=10.0,
                 end_stable_frames=5,
                 lost_frames=8,
                 min_travel_px=40.0,
                 tail_smooth=5,
                 cooldown_frames=8):
        self.start_speed = start_speed_px_s
        self.end_speed = end_speed_px_s
        self.end_stable_need = end_stable_frames
        self.lost_need = lost_frames
        self.min_travel = min_travel_px
        self.tail_smooth = tail_smooth
        self.cooldown_frames = cooldown_frames

        self.active = False
        self.points = deque()
        self.end_stable = 0
        self.missing = 0
        self.cooldown = 0

    def update(self, cx, cy, speed_px_s):
        """
        Call every frame. Returns a heading (float) exactly once when an episode ends,
        otherwise returns None.
        """
        # cooldown after sending to avoid immediate re-trigger on residual detections
        if self.cooldown > 0:
            self.cooldown -= 1

        # No detection this frame
        if cx is None or cy is None:
            if self.active:
                self.missing += 1
                if self.missing >= self.lost_need:
                    h = self._finish_episode()
                    return h
            return None

        # Detection present
        if not self.active:
            # wait for a "throw" (fast enough)
            if self.cooldown == 0 and (speed_px_s is not None and speed_px_s >= self.start_speed):
                self.active = True
                self.points.clear()
                self.end_stable = 0
                self.missing = 0
                self.points.append((cx, cy))
        else:
            self.points.append((cx, cy))
            self.missing = 0
            # count "slow" frames to declare end
            if speed_px_s is not None and speed_px_s <= self.end_speed:
                self.end_stable += 1
            else:
                self.end_stable = 0

            if self.end_stable >= self.end_stable_need:
                h = self._finish_episode()
                return h

        return None

    def _finish_episode(self):
        self.active = False
        self.end_stable = 0
        self.missing = 0

        if len(self.points) < 2:
            self.points.clear()
            return None

        x0, y0 = self.points[0]
        # smooth last few points
        tail = list(self.points)[-self.tail_smooth:]
        x1 = sum(p[0] for p in tail) / len(tail)
        y1 = sum(p[1] for p in tail) / len(tail)

        self.points.clear()

        if math.hypot(x1 - x0, y1 - y0) < self.min_travel:
            # too small to be a real throw
            self.cooldown = self.cooldown_frames
            return None

        h = heading_deg_from_points(x0, y0, x1, y1, min_dist=self.min_travel/2)
        self.cooldown = self.cooldown_frames
        return h

# ------------------ Tunables ------------------
USE_MOG2 = False
DIFF_THRESH = 35
MIN_MATCHES = 60
RANSAC_REPROJ = 3.0
MIN_BLOB_AREA = 400
OPEN_K = 3
CLOSE_K = 7
SHOW_DEBUG = True

# ------------------ Camera (Picamera2) ------------------
def detect_sensor_ar(picam2):
    try:
        sw, sh = picam2.sensor_resolution
        r = sw / sh
    except Exception:
        r = 16/9
    return 16/9 if abs(r - 16/9) < 0.02 else 4/3

def pick_capture_size(aspect, short_side):
    if aspect > 1:
        h = short_side
        w = int(round(h * aspect))
    else:
        w = short_side
        h = int(round(w / aspect))
    return (w & ~1, h & ~1)

picam2 = Picamera2()
SENSOR_AR = detect_sensor_ar(picam2)
W, H = pick_capture_size(SENSOR_AR, short_side=200)  # full FOV, tiny res

cfg = picam2.create_preview_configuration(
    main={"size": (W, H), "format": "RGB888"},
    buffer_count=4
)
picam2.configure(cfg)
picam2.start()
time.sleep(0.3)

# ------------------ Features / matcher ------------------
orb = cv2.ORB_create(nfeatures=1500, scaleFactor=1.2, nlevels=8)
bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

# ------------------ Background subtractor (optional) ------------------
bg = cv2.createBackgroundSubtractorMOG2(history=50, varThreshold=16, detectShadows=False) if USE_MOG2 else None

# ------------------ Kalman [x,y,vx,vy] ------------------
kf = cv2.KalmanFilter(4, 2)
kf.measurementMatrix = np.array([[1,0,0,0],[0,1,0,0]], np.float32)
kf.processNoiseCov = np.diag([1e-2, 1e-2, 5e-1, 5e-1]).astype(np.float32)
kf.measurementNoiseCov = np.diag([4.0, 4.0]).astype(np.float32)
kf.errorCovPost = np.diag([25,25,25,25]).astype(np.float32)
kf.statePost = np.array([[W/2],[H/2],[0],[0]], np.float32)

# ------------------ Helpers ------------------
def morph(mask):
    if OPEN_K > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((OPEN_K,OPEN_K), np.uint8))
    if CLOSE_K > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((CLOSE_K,CLOSE_K), np.uint8))
    return mask

# ------------------ Runtime state ------------------
prev_gray = None
prev_time = time.time()
fps_ema = None
last_H = None

# Serial once
arduino = ArduinoSerial(baud=115200, min_period=0.2)
arduino.connect()

# Episode tracker (tune thresholds to your scene scale/fps)
episode = ThrowEpisode(
    start_speed_px_s=80.0,   # start when it's clearly thrown
    end_speed_px_s=10.0,     # consider it ended when slow
    end_stable_frames=5,     # ... sustained for 5 frames
    lost_frames=8,           # or disappears this many frames
    min_travel_px=40.0,      # need real travel to count
    tail_smooth=5,           # smooth last position
    cooldown_frames=8        # ignore residual noise after send
)

print("Showing feed. Press q or Esc to quit.")
try:
    while True:
        # Capture RGB at configured size
        frame_rgb = picam2.capture_array("main")
        # Single conversion for processing
        gray = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2GRAY)

        if prev_gray is None:
            prev_gray = gray.copy()
            if SHOW_DEBUG:
                disp = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
                cv2.imshow("Tracking", disp); cv2.waitKey(1)
            k = cv2.waitKey(1) & 0xFF
            if k in (27, ord('q')):
                break
            continue

        # 1) ORB homography (ego-motion compensation)
        kp1, des1 = orb.detectAndCompute(prev_gray, None)
        kp2, des2 = orb.detectAndCompute(gray, None)
        Hwarp = None
        if des1 is not None and des2 is not None and len(kp1) > 20 and len(kp2) > 20:
            matches = bf.match(des1, des2)
            if matches:
                matches = sorted(matches, key=lambda m: m.distance)[:800]
                pts1 = np.float32([kp1[m.queryIdx].pt for m in matches])
                pts2 = np.float32([kp2[m.trainIdx].pt for m in matches])
                Hwarp, inliers = cv2.findHomography(pts1, pts2, cv2.RANSAC, ransacReprojThreshold=RANSAC_REPROJ)
                inlier_count = int(inliers.sum()) if inliers is not None else 0
                if Hwarp is None or inlier_count < MIN_MATCHES:
                    Hwarp = last_H
        Hwarp = Hwarp if Hwarp is not None else last_H
        if Hwarp is not None:
            last_H = Hwarp

        # 2) Warp prev -> current & diff
        if Hwarp is not None:
            warped_prev = cv2.warpPerspective(prev_gray, Hwarp, (W, H), flags=cv2.INTER_LINEAR)
            valid_mask = (warped_prev > 0).astype(np.uint8) * 255
            diff = cv2.absdiff(gray, warped_prev)
            _, diff_mask = cv2.threshold(diff, DIFF_THRESH, 255, cv2.THRESH_BINARY)
            diff_mask = cv2.bitwise_and(diff_mask, valid_mask)
        else:
            diff_mask = np.zeros_like(gray)

        # 3) Optional MOG2 combo
        if USE_MOG2 and Hwarp is not None:
            fg = bg.apply(gray, learningRate=0.05)
            fg = cv2.bitwise_and(fg, valid_mask)
            motion = cv2.bitwise_and(diff_mask, fg)
        else:
            motion = diff_mask

        motion = morph(motion)

        # 4) Largest blob -> centroid
        contours, _ = cv2.findContours(motion, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        measurement = None
        cx = cy = None
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > MIN_BLOB_AREA:
                M = cv2.moments(c)
                if M["m00"] > 0:
                    cx = int(M["m10"]/M["m00"]); cy = int(M["m01"]/M["m00"])
                    measurement = np.array([[np.float32(cx)], [np.float32(cy)]])

        # 5) Kalman update
        now = time.time()
        dt = max(1e-3, now - prev_time); prev_time = now
        kf.transitionMatrix = np.array([[1,0,dt,0],
                                        [0,1,0,dt],
                                        [0,0,1, 0],
                                        [0,0,0, 1]], np.float32)
        kf.predict()
        if measurement is not None:
            kf.correct(measurement)

        x, y, vx, vy = [float(v) for v in kf.statePost.flatten()]
        heading, speed = heading_deg_from_velocity(vx, vy)

        # 6) Episode logic — send once when the throw ENDS
        final_heading = episode.update(cx, cy, speed)
        if final_heading is not None:
            # flip sign if your robot expects the opposite; you had a minus before
            arduino.send_heading(-final_heading)

        # ---- HUD / preview ----
        if SHOW_DEBUG:
            disp = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            if cx is not None:
                cv2.circle(disp, (cx, cy), 8, (0,255,0), 2)
                cv2.drawContours(disp, [c], -1, (0,255,255), 2)
            cv2.arrowedLine(disp, (int(x), int(y)),
                            (int(x + 0.15*vx), int(y + 0.15*vy)),
                            (255, 0, 0), 2, tipLength=0.3)
            fps = 1.0 / dt
            fps_ema = fps if fps_ema is None else 0.9*fps_ema + 0.1*fps
            cv2.putText(disp, f"FPS {fps_ema:.1f}  Vx {vx:.1f} Vy {vy:.1f}",
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
            txt = f"dir {heading:.1f}°" if heading is not None else "dir n/a"
            cv2.putText(disp, txt, (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)
            if episode.active:
                cv2.putText(disp, "EPISODE: ACTIVE", (10, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,200,255), 2)
            cv2.imshow("Tracking", disp)
            cv2.imshow("MotionMask", motion)

        prev_gray = gray

        k = cv2.waitKey(1) & 0xFF
        if k in (27, ord('q')):
            break

except KeyboardInterrupt:
    print("\nInterrupted by user")

finally:
    try:
        picam2.stop()
    except Exception:
        pass
    cv2.destroyAllWindows()
    arduino.close()
    print("Cleanup complete.")
