#!/usr/bin/env python3
"""
============================================================================
Jetson Nano 4GB - 자율주행 + 이더넷 영상 송신 (v8)

변경점:
1. 직진성 필터 (median trim + EMA + deadzone + rate limit)
2. lookahead 0.5 → 0.7
3. 횡단보도 정면 판정 + 서보 좌우 스캔 시퀀스
4. 각도 기반 속도 매핑 (4단계)
5. 송신 패킷 5바이트 → 7바이트 (angle + speed + mode + stop)
6. YOLO conf 기본값 0.5 → 0.25
7. imgsz 기본값 320 → 416
============================================================================
"""

import cv2
import os
import numpy as np
import time
import argparse
import socket
import struct
import threading
from collections import deque
from pathlib import Path
from ultralytics import YOLO
from scipy.interpolate import CubicSpline


# ============================================================
# 사용자 설정
# ============================================================

CAMERA_INDEX = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
PROCESS_EVERY_N_FRAMES = 3  

MODEL_PATH = 'best.pt'
CONF_THRESHOLD = 0.25      # v3: 0.5 → 0.25
INFER_IMGSZ = 416          # v3: 320 → 416

PATH_CLASSES = ['sidewalk', 'crosswalk', 'temp']
CROSSWALK_CLASS = 'crosswalk'
PEDESTRIAN_CLASS = 'pedestrian'

# v4: STM 합의 ROAD 값 (주행 환경, Jetson이 YOLO로 판단)
ROAD_PEDESTRIAN  = 0   # 보행자 감지 → STM 무조건 정지
ROAD_CROSSWALK_1 = 1   # 횡단보도 도달, 틸팅 중 → 멈춤
ROAD_CROSSWALK_2 = 2   # 틸팅 완료, 주행 → STM 속도 1 강제
ROAD_NORMAL      = 3   # 일반 도로 주행
MIN_PEDESTRIAN_AREA = 1500   # YOLO pedestrian 이 픽셀 이상이면 보행자 감지

CLASS_COLORS = {
    'sidewalk':   (0, 255, 0),
    'crosswalk':  (0, 255, 255),
    'temp':       (255, 0, 255),
    'pedestrian': (0, 0, 255),
}
PATH_COLOR = (0, 165, 255)
TARGET_POINT_COLOR = (255, 255, 255)
MASK_ALPHA = 0.4

# ── 서보 설정 ──
SERVO_GPIO_PIN = 33
SERVO_PWM_FREQ = 50
SERVO_ANGLE_MIN = 0
SERVO_ANGLE_MAX = 180
SERVO_ANGLE_CENTER = 90
SERVO_DUTY_MIN = 3.0
SERVO_DUTY_MAX = 12.5

# ── 횡단보도 정면 스캔 ──
CROSSWALK_FRONT_CHECK_N = 3      # 경로 아래쪽 N개 점 검사
CROSSWALK_FRONT_HITS_REQ = 1     # N개 중 1개 이상 crosswalk 위면 정면 판정
SERVO_SCAN_LEFT_ANGLE = 60       # 좌측 (중앙 90에서 -30)
SERVO_SCAN_RIGHT_ANGLE = 120     # 우측 (중앙 90에서 +30)
SERVO_SCAN_CENTER_ANGLE = 90
SERVO_SCAN_HOLD_SEC = 5.0        # 3.0 → 5.0 (서보 틸팅 여유: 각 방향 정지 더 길게)
SERVO_SCAN_CENTER_HOLD = 1.5     # 1.0 → 1.5

# ── 횡단보도 추적 ──
TRACKING_DEAD_ZONE = 40
TRACKING_KP = 0.05
TRACKING_MAX_STEP = 5
TRACKING_SETTLE_FRAMES = 3
MIN_CROSSWALK_AREA = 2000

# ── 이더넷 ──
LISTEN_IP = "0.0.0.0"
CMD_PORT = 5000
VIDEO_UDP_PORT = 5001          # v3: TCP → UDP 전환 (TCP 재전송 latency 우회)
STEERING_PORT = 5002
JPEG_QUALITY = 80
TARGET_FPS = 30
STEERING_SEND_PERIOD = 0.1
STEERING_LOOKAHEAD_RATIO = 0.7   # v3: 0.5 → 0.7

# ── UDP 영상 청크 ──
UDP_CHUNK_SIZE = 1400            # MTU 1500 - IP/UDP 헤더 여유
UDP_HEADER_FORMAT = "!IHHd"      # frame_id(4) + chunk_idx(2) + total(2) + ts(8) = 16B

# ── 직진성 필터 ──
STEERING_EMA_ALPHA = 0.4         # EMA 가중치 (낮을수록 부드러움, 높을수록 반응 빠름)
STEERING_DEADZONE_DEG = 2.0      # ±2도 이내는 0으로
STEERING_MAX_STEP_DEG = 8.0      # 프레임당 최대 변화량 (3→8: 각도 반영 빠르게)
CENTERLINE_X_TRIM_PCT = 0.05     # 각 라인 양쪽 5% trim 후 median

# ── 속도 매핑 ──
SPEED_STRAIGHT_THRESH = 2.0
SPEED_LIGHT_THRESH   = 10.0
SPEED_MID_THRESH     = 20.0
SPEED_STRAIGHT_PCT = 100
SPEED_LIGHT_PCT    = 80
SPEED_MID_PCT      = 60
SPEED_HARD_PCT     = 40


# ============================================================
# 전역 상태
# ============================================================

ethernet_running = True
ethernet_streaming = False
ethernet_state_lock = threading.Lock()

latest_send_frame = None
latest_send_lock = threading.Lock()
latest_steering_angle = 0.0
latest_crosswalk_mode = 0
latest_speed = 0              # v3: 0~100 % (v4.0: 미사용, 호환용)
latest_stop_flag = 0          # v3: 1=정지(스캔 중 등)
latest_road = 3               # v4: ROAD (0=보행자,1=횡단1,2=횡단2,3=일반)

# v3: UDP 영상 송신 대상 (cmd 연결 시 peer ip 추출해서 설정됨)
udp_video_target = None       # (ip, port) 튜플
udp_target_lock = threading.Lock()


# ============================================================
# TCP 유틸리티 및 통신 스레드
# ============================================================

def recv_exact(sock, size):
    data = b""
    while len(data) < size:
        packet = sock.recv(size - len(data))
        if not packet: return None
        data += packet
    return data

def recv_message(sock):
    header = recv_exact(sock, 4)
    if header is None: return None
    length = struct.unpack("!I", header)[0]
    return recv_exact(sock, length)

def send_message(sock, msg_bytes):
    sock.sendall(struct.pack("!I", len(msg_bytes)))
    sock.sendall(msg_bytes)

def command_handler(cmd_conn):
    """
    v3.3: PING/PONG 핸드셰이크 추가.
    PING <orin_time>  →  PONG <orin_time> <jetson_time>
    Orin이 RTT 기반 시계 오프셋 계산에 사용.
    """
    global ethernet_running, ethernet_streaming
    while ethernet_running:
        try:
            data = recv_message(cmd_conn)
            if data is None: break
            cmd_raw = data.decode("utf-8", errors="ignore").strip()
            cmd = cmd_raw.upper()
            
            # v3.3: PING 처리 (대소문자 보존, 숫자 echo back)
            if cmd.startswith("PING"):
                parts = cmd_raw.split()
                server_t = time.time()
                if len(parts) >= 2:
                    client_t = parts[1]
                    send_message(cmd_conn, f"PONG {client_t} {server_t!r}".encode())
                else:
                    send_message(cmd_conn, f"PONG 0.0 {server_t!r}".encode())
                continue
            
            if cmd == "START":
                with ethernet_state_lock: ethernet_streaming = True
                send_message(cmd_conn, b"OK START")
            elif cmd == "STOP":
                with ethernet_state_lock: ethernet_streaming = False
                send_message(cmd_conn, b"OK STOP")
            elif cmd == "STATUS":
                with ethernet_state_lock: s = ethernet_streaming
                send_message(cmd_conn, b"STATUS streaming" if s else b"STATUS idle")
            elif cmd == "QUIT":
                send_message(cmd_conn, b"OK QUIT")
                ethernet_running = False
                break
        except Exception: break
    try: cmd_conn.close()
    except Exception: pass

def udp_video_sender_thread():
    """
    v3.3: UDP 영상 송신 (TCP 재전송 latency 우회).
    v3.6: monotonic 기반 timing (frame drift 방지).
             - 이전: imencode/sendto에 X ms 걸린 후 추가로 33ms sleep → 실 송신 ~25Hz
             - 변경: 절대 시간 기준으로 다음 frame 송신 시각 계산
             - catch-up cap 둠 (처리가 너무 오래 걸렸으면 즉시 시작, 누적 catch-up 방지)
    
    JPEG → UDP_CHUNK_SIZE(1400B) 청크 split, 각 청크에 16B 헤더 [frame_id, chunk_idx, total, ts].
    Orin 수신 측은 모든 청크 도착 시 재조립, 누락 청크 있으면 frame 자체 폐기.
    OS 단 backup 없음 → 데이터 손실은 허용하지만 latency spike 없음.
    """
    global ethernet_running, ethernet_streaming, latest_send_frame
    global udp_video_target
    
    encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)
    except Exception: pass
    
    frame_id = 0
    frame_period = 1.0 / TARGET_FPS
    next_send_time = time.monotonic()      # v3.6: 다음 송신 시각 (monotonic)
    
    print("[UDP] 영상 송신 스레드 시작 (cmd 연결 대기)")
    
    while ethernet_running:
        with udp_target_lock: target = udp_video_target
        if target is None:
            time.sleep(0.1)
            next_send_time = time.monotonic()  # 연결 끊긴 동안엔 reset
            continue
        
        with ethernet_state_lock: s = ethernet_streaming
        if not s:
            time.sleep(0.05)
            next_send_time = time.monotonic()
            continue
        
        # v3.3: lock 안에선 reference만 (copy 없음, lock 점유 nanosec)
        with latest_send_lock:
            frame_ref = latest_send_frame
        if frame_ref is None:
            time.sleep(0.05)
            next_send_time = time.monotonic()
            continue
        
        try:
            ok, buffer = cv2.imencode(".jpg", frame_ref, encode_param)
        except Exception:
            time.sleep(0.05)
            continue
        if not ok:
            continue
        payload = buffer.tobytes()
        ts = time.time()
        
        chunk_size = UDP_CHUNK_SIZE
        total_chunks = (len(payload) + chunk_size - 1) // chunk_size
        if total_chunks == 0 or total_chunks > 65535:
            continue
        
        for chunk_idx in range(total_chunks):
            start = chunk_idx * chunk_size
            end = min(start + chunk_size, len(payload))
            chunk_data = payload[start:end]
            header = struct.pack(UDP_HEADER_FORMAT,
                                 frame_id, chunk_idx, total_chunks, ts)
            try:
                sock.sendto(header + chunk_data, target)
            except Exception:
                break
        
        frame_id = (frame_id + 1) & 0xFFFFFFFF
        
        # v3.6: monotonic 기반 timing — 처리 시간 누적 안 됨
        next_send_time += frame_period
        sleep_for = next_send_time - time.monotonic()
        if sleep_for > 0:
            time.sleep(sleep_for)
        else:
            # 처리 시간이 frame_period 초과 → catch-up 안 함 (drift 방지)
            # 다음 송신 시각을 현재로 reset해서 끝없이 즉시 송신 폭주 막음
            next_send_time = time.monotonic()
    
    try: sock.close()
    except Exception: pass

def steering_sender(steering_conn):
    """
    v3: 7바이트 패킷 송신
    v4.0: [4B float angle] [1B ROAD 0~3] [1B reserved] [1B reserved]
            speed/mode/stop 대신 ROAD 전송. 속도는 Orin이 ROAD+각도로 결정.
    """
    global ethernet_running, latest_steering_angle, latest_crosswalk_mode
    global latest_speed, latest_stop_flag, latest_road
    while ethernet_running:
        try:
            payload = struct.pack(
                "!fBBB",
                float(latest_steering_angle),
                int(latest_road) & 0xFF,        # v4.0: ROAD (0/1/2/3)
                0,                               # reserved
                0,                               # reserved
            )
            steering_conn.sendall(payload)
            time.sleep(STEERING_SEND_PERIOD)
        except Exception: break
    try: steering_conn.close()
    except Exception: pass

def ethernet_server_thread():
    """
    v3.3: cmd 채널 전용 (TCP video accept 제거).
    cmd 연결의 peer IP를 udp_video_target으로 설정 → UDP sender가 그쪽으로 영상 송신.
    """
    global ethernet_running, udp_video_target
    cmd_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    cmd_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    cmd_server.bind((LISTEN_IP, CMD_PORT))
    cmd_server.listen(1)

    while ethernet_running:
        try:
            cmd_conn, addr = cmd_server.accept()
            peer_ip = addr[0]
            # v3.3: UDP 영상은 cmd 연결 peer로 자동 송신
            with udp_target_lock:
                udp_video_target = (peer_ip, VIDEO_UDP_PORT)
            print(f"[NET] cmd 연결 from {peer_ip}, UDP 영상 → {peer_ip}:{VIDEO_UDP_PORT}")
            command_handler(cmd_conn)
            # 연결 끊기면 udp target 해제 (다음 연결까지 송신 중지)
            with udp_target_lock:
                udp_video_target = None
        except OSError: break
    try: cmd_server.close()
    except Exception: pass

def steering_server_thread():
    global ethernet_running
    steering_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    steering_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        steering_server.bind((LISTEN_IP, STEERING_PORT))
        steering_server.listen(1)
        while ethernet_running:
            try:
                steering_conn, _ = steering_server.accept()
                steering_sender(steering_conn)
            except OSError: break
    except Exception: pass
    finally:
        try: steering_server.close()
        except Exception: pass


# ============================================================
# C270 카메라
# ============================================================

def open_camera_c270(index=CAMERA_INDEX, width=FRAME_WIDTH, height=FRAME_HEIGHT):
    print(f"[카메라] Logitech C270 열기 시도")
    # 일부 OpenCV 빌드는 VideoCapture(index, backend) 미지원 → fallback
    try:
        cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    except TypeError:
        print("[카메라] 백엔드 인자 미지원 빌드 → 기본 백엔드로 재시도")
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise IOError(f"❌ 장치 /dev/video{index} 를 열 수 없습니다. 연결을 확인하세요.")

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
    fourcc_str = "".join([chr((fourcc_int >> 8 * i) & 0xFF) for i in range(4)])
    actual_w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
    actual_h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)

    print(f"[카메라] 설정 확인: {actual_w}x{actual_h}, 포맷: {fourcc_str}")
    if "MJPG" not in fourcc_str:
        print("[경고] MJPG 포맷 설정 실패. 장치가 불안정해질 수 있습니다.")
    time.sleep(1.0)
    return cap


# ============================================================
# 서보 / 경로 / 조향
# ============================================================

class ServoController:
    """
    v3.4: SW PWM + HW PWM 옵션 지원.
    
    HW PWM 사용 조건 (Jetson Nano):
    - 핀 32 또는 33 (보드 PIN 번호) — 다른 핀은 자동으로 SW PWM fallback
    - sysfs pwmchip 노출 확인: `ls /sys/class/pwm/`
    - 미노출 시 `sudo /opt/nvidia/jetson-io/jetson-io.py`로 PWM 활성화 필요
    - 초기화 실패 시 SW PWM으로 자동 fallback (안전)
    """
    HW_PWM_CHIPS = {
        # Jetson Nano JP4.x 기준 (보드 버전에 따라 다를 수 있음)
        32: ("/sys/class/pwm/pwmchip0", 0),
        33: ("/sys/class/pwm/pwmchip2", 0),
    }
    
    def __init__(self, pin=SERVO_GPIO_PIN, freq=SERVO_PWM_FREQ, hw_pwm=False):
        self.pin = pin
        self.freq = freq
        self.current_angle = SERVO_ANGLE_CENTER
        self.hw_pwm = False  # 실제 활성화된 모드
        self.pwm = None
        self.GPIO = None
        self.chip_path = None
        self.channel = None
        self.pwm_path = None
        
        # v3.4: HW PWM 시도 → 실패 시 SW로 fallback
        if hw_pwm:
            if pin not in self.HW_PWM_CHIPS:
                print(f"[SERVO] ⚠️ PIN {pin}은 HW PWM 미지원 → SW PWM 사용")
            elif self._try_init_hw_pwm():
                self.hw_pwm = True
                print(f"[SERVO] ✅ HW PWM 활성화 ({self.pwm_path})")
            else:
                print(f"[SERVO] ⚠️ HW PWM 초기화 실패 → SW PWM fallback")
        
        if not self.hw_pwm:
            self._init_sw_pwm()
    
    def _init_sw_pwm(self):
        try:
            import Jetson.GPIO as GPIO
            self.GPIO = GPIO
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BOARD)
            GPIO.setup(self.pin, GPIO.OUT, initial=GPIO.LOW)
            self.pwm = GPIO.PWM(self.pin, self.freq)
            self.pwm.start(SERVO_DUTY_MIN)
            time.sleep(0.1)
        except Exception as e:
            print(f"[SERVO] SW PWM 초기화 실패: {e}")
            self.pwm = None
    
    def _try_init_hw_pwm(self):
        try:
            self.chip_path, self.channel = self.HW_PWM_CHIPS[self.pin]
            self.pwm_path = f"{self.chip_path}/pwm{self.channel}"
            if not os.path.exists(self.chip_path):
                print(f"[SERVO] {self.chip_path} 없음 - jetson-io.py 설정 필요")
                return False
            # export (이미 되어있으면 OSError, 무시)
            if not os.path.exists(self.pwm_path):
                try:
                    with open(f"{self.chip_path}/export", "w") as f:
                        f.write(str(self.channel))
                    time.sleep(0.05)
                except OSError as e:
                    print(f"[SERVO] export 실패: {e}")
                    return False
            # period: 50Hz = 20ms = 20,000,000 ns
            with open(f"{self.pwm_path}/period", "w") as f:
                f.write("20000000")
            # duty: 1.5ms = 1,500,000 ns (center 90°)
            with open(f"{self.pwm_path}/duty_cycle", "w") as f:
                f.write("1500000")
            with open(f"{self.pwm_path}/enable", "w") as f:
                f.write("1")
            return True
        except (OSError, IOError) as e:
            print(f"[SERVO] HW PWM 초기화 에러: {e}")
            return False
    
    def _angle_to_duty(self, angle):
        # SW PWM용: percentage duty cycle
        angle = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        return SERVO_DUTY_MIN + (angle / 180.0) * (SERVO_DUTY_MAX - SERVO_DUTY_MIN)
    
    def _angle_to_duty_ns(self, angle):
        # HW PWM용: nanoseconds (1ms~2ms for 0°~180°)
        angle = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        duty_us = 1000 + (angle / 180.0) * 1000
        return int(duty_us * 1000)
    
    def set_angle(self, angle):
        angle = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        self.current_angle = angle
        if self.hw_pwm:
            # HW PWM: sysfs duty_cycle 쓰기 (jitter 없음)
            try:
                with open(f"{self.pwm_path}/duty_cycle", "w") as f:
                    f.write(str(self._angle_to_duty_ns(angle)))
            except (OSError, IOError) as e:
                print(f"[SERVO] HW PWM 쓰기 실패: {e}")
        elif self.pwm:
            # SW PWM: 기존 동작 유지
            self.pwm.ChangeDutyCycle(self._angle_to_duty(angle))
            time.sleep(0.02)
            self.pwm.ChangeDutyCycle(0)
    
    def move_relative(self, delta_angle): self.set_angle(self.current_angle + delta_angle)
    def reset_to_center(self): self.set_angle(SERVO_ANGLE_CENTER)
    
    def sweep_test(self):
        if self.hw_pwm:
            for a in range(0, 181, 5):
                self.set_angle(a)
                time.sleep(0.05)
            self.reset_to_center()
            time.sleep(0.5)
        elif self.pwm:
            for t_high in range(30, 125):
                self.pwm.ChangeDutyCycle(t_high / 10.0); time.sleep(0.02)
            self.pwm.ChangeDutyCycle(self._angle_to_duty(SERVO_ANGLE_CENTER))
            time.sleep(1.0); self.pwm.ChangeDutyCycle(0)
            self.current_angle = SERVO_ANGLE_CENTER
    
    def cleanup(self):
        if self.hw_pwm:
            try:
                with open(f"{self.pwm_path}/enable", "w") as f: f.write("0")
                with open(f"{self.chip_path}/unexport", "w") as f: f.write(str(self.channel))
            except (OSError, IOError): pass
        elif self.pwm:
            try:
                self.pwm.stop()
                self.GPIO.cleanup()
            except Exception: pass


def extract_class_mask(result, target_classes, image_shape):
    h, w = image_shape[:2]; combined = np.zeros((h, w), dtype=np.uint8)
    if result.masks is None: return combined
    names = result.names; class_ids = result.boxes.cls.cpu().numpy().astype(int)
    masks = result.masks.data.cpu().numpy()
    for cls_id, mask in zip(class_ids, masks):
        if names[cls_id] in target_classes:
            m = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
            combined = np.maximum(combined, (m * 255).astype(np.uint8))
    return combined

def get_class_info(result, class_name, image_shape):
    h, w = image_shape[:2]
    if result.masks is None: return np.zeros((h, w), dtype=np.uint8), None, 0
    names = result.names; class_ids = result.boxes.cls.cpu().numpy().astype(int)
    masks = result.masks.data.cpu().numpy()
    target_mask = np.zeros((h, w), dtype=np.uint8)
    for cls_id, mask in zip(class_ids, masks):
        if names[cls_id] == class_name:
            m = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
            target_mask = np.maximum(target_mask, (m * 255).astype(np.uint8))
    M = cv2.moments(target_mask)
    if M['m00'] == 0: return target_mask, None, 0
    return target_mask, (int(M['m10'] / M['m00']), int(M['m01'] / M['m00'])), int(M['m00'] / 255)

def draw_class_masks(image, result, target_classes=None, alpha=MASK_ALPHA):
    if result.masks is None: return image
    if target_classes is None: target_classes = PATH_CLASSES
    overlay = image.copy(); h, w = image.shape[:2]
    names = result.names; class_ids = result.boxes.cls.cpu().numpy().astype(int)
    masks = result.masks.data.cpu().numpy()
    for cls_id, mask in zip(class_ids, masks):
        cls_name = names[cls_id]
        if cls_name not in target_classes and cls_name not in CLASS_COLORS: continue
        color = CLASS_COLORS.get(cls_name, (200, 200, 200))
        m = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
        overlay[m > 0.5] = color
    return cv2.addWeighted(overlay, alpha, image, 1 - alpha, 0)


def get_centerline_points(mask, num_points=15, min_pixels=20):
    """
    v3: 각 라인에서 양쪽 trim 후 median으로 outlier 영향 감소.
    """
    h, w = mask.shape; y_start = int(h * 0.30); y_end = h - 5
    y_samples = np.linspace(y_start, y_end, num_points).astype(int)
    points = []
    for y in y_samples:
        x_coords = np.where(mask[y, :] > 0)[0]
        if len(x_coords) >= min_pixels:
            x_sorted = np.sort(x_coords)
            trim = max(1, int(len(x_sorted) * CENTERLINE_X_TRIM_PCT))
            if len(x_sorted) > 2 * trim:
                x_trimmed = x_sorted[trim:-trim]
            else:
                x_trimmed = x_sorted
            points.append((int(np.median(x_trimmed)), int(y)))
    return points

def smooth_path_with_spline(points, num_smooth_points=80):
    if len(points) < 3: return points
    ys = np.array([p[1] for p in points], dtype=float)
    xs = np.array([p[0] for p in points], dtype=float)
    sorted_idx = np.argsort(ys)
    ys, xs = ys[sorted_idx], xs[sorted_idx]
    unique_ys, unique_idx = np.unique(ys, return_index=True)
    if len(unique_ys) < 3: return list(zip(xs.astype(int), ys.astype(int)))
    try:
        cs = CubicSpline(unique_ys, xs[unique_idx], bc_type='natural')
        y_new = np.linspace(unique_ys.min(), unique_ys.max(), num_smooth_points)
        return list(zip(cs(y_new).astype(int), y_new.astype(int)))
    except Exception: return list(zip(xs.astype(int), ys.astype(int)))

def draw_path(image, smooth_points, raw_points=None):
    output = image.copy(); h, w = image.shape[:2]
    if len(smooth_points) >= 2:
        for i in range(len(smooth_points) - 1):
            x1, y1 = smooth_points[i]; x2, y2 = smooth_points[i + 1]
            if 0 <= x1 < w and 0 <= x2 < w:
                cv2.line(output, (x1, y1), (x2, y2), PATH_COLOR, 4, cv2.LINE_AA)
    if raw_points is not None:
        for x, y in raw_points:
            if 0 <= x < w and 0 <= y < h:
                cv2.circle(output, (x, y), 5, TARGET_POINT_COLOR, -1, cv2.LINE_AA)
                cv2.circle(output, (x, y), 5, (0, 0, 0), 1, cv2.LINE_AA)
    return output


# ============================================================
# 조향 / 속도 / 횡단보도
# ============================================================

def calculate_steering_angle_raw(smooth_points, frame_width, frame_height, crosswalk_mode=False):
    """
    조향각 추정
    - 일반 주행(crosswalk_mode=False): v8.1 아래쪽 3점 구간을 제외한
        나머지 전 구간의 각도 평균. (차 바로 앞 마스크 경계 떨림 제거 — 직진/완만한 커브에 적합)
    - 횡단보도 진입/탈출(crosswalk_mode=True): 2번째 점 ~ 더 먼 점(약 1/3 지점)까지의
        넓은 구간 방향. 큰 방향 전환을 미리 크게 잡아서 바퀴가 제때 꺾이게 함.
       points[-1]=1번째(가장 가까운) ... points[0]=맨 위(가장 먼).
       (angle, valid) 반환.
    """
    if len(smooth_points) < 5:
        return 0.0, False
    import math
    n = len(smooth_points)

    if crosswalk_mode:
        # ── 횡단보도 진입/탈출: 먼 점까지 봐서 큰 커브 미리 잡기 ──
        # 가까운 끝 = 2번째 점(points[-2]), 먼 끝 = 위쪽 약 1/3 지점
        near_x, near_y = smooth_points[-2]
        far_idx = max(0, n // 3)              # 위(먼)쪽 1/3 지점 (맨 끝 노이즈 회피)
        far_x,  far_y  = smooth_points[far_idx]
        dx = far_x - near_x                   # 위로 갈수록 오른쪽/왼쪽
        dy = near_y - far_y                   # near 아래(y큼) - far 위(y작음) → dy>0
        if dy <= 0:
            return 0.0, False
        # 부호 반전: 왼쪽 +, 오른쪽 -
        angle = -math.degrees(math.atan2(dx, dy))
        return float(max(-45.0, min(45.0, angle))), True

    # ── 일반 주행 (v8.1): 아래쪽 점 3개 구간을 제외하고 나머지 전 구간 각도 평균 ──
    #    기존 [-2]~[-5]는 80점 보간 기준 baseline이 ~12px밖에 안 되어,
    #    차 바로 앞 마스크 경계가 1~2px만 떨려도 각도가 크게 튀었다.
    #    draw_path로 화면에 찍히는 raw 점 15개 기준 아래 3개만큼을 잘라내고
    #    (80점 보간 기준 16개) 남은 위쪽 전부를 사용 → baseline 약 265px.
    cut = max(1, int(round(n * 3.0 / 15.0)))   # raw 15점 중 아래 3점 비율
    cut = min(cut, n - 2)                      # 최소 2점은 남긴다
    p = smooth_points[:n - cut]                # p[0]=맨 위(먼) ... p[-1]=아래(가까운)
    angles = []
    for i in range(len(p) - 1):
        far_x,  far_y  = p[i]       # 먼(위)
        near_x, near_y = p[i + 1]   # 가까운(아래)
        dx = far_x - near_x         # 위로 갈수록 오른쪽/왼쪽
        dy = near_y - far_y         # near 아래(y큼) - far 위(y작음) → dy>0
        if dy > 0:
            # 부호 반전: 왼쪽 +, 오른쪽 -
            angles.append(-math.degrees(math.atan2(dx, dy)))
    if not angles:
        return 0.0, False
    avg = sum(angles) / len(angles)   # 아래 3점 제외, 나머지 전 구간 평균
    return float(max(-45.0, min(45.0, avg))), True


class SteeringFilter:
    """
    v3:   직진성 보장용 3단 필터 (rate limit → EMA → deadzone).
    v3.1: 첫 입력값으로 EMA 초기화 (초기 jerk 방지).
    v3.2: raw_angle==0(=경로 부족) 시 시드 보류.  ← v3.4에서 valid flag로 대체
    v3.3: 시드 단계는 rate limit만 적용한 ramp (액추에이터 step input 방지).
    v3.4: valid flag 도입.
        - raw_angle=0.0과 "경로 무효"를 분리 (차선 정중앙 정렬 시 영구 시드 대기 버그 해결)
        - 정상 모드에서 valid=False면 self.prev 유지 (이전 명령 유지)
    """
    def __init__(self):
        self.prev = 0.0
        self.initialized = False
    def _out(self, val):
        # deadzone은 출력에만 적용 (내부 상태 self.prev는 오염시키지 않음)
        return 0.0 if abs(val) < STEERING_DEADZONE_DEG else val
    def update(self, raw_angle, valid=True):
        if not self.initialized:
            if not valid:
                return 0.0  # 경로 무효, 시드 보류
            # ramp 모드 — rate limit만
            delta = raw_angle - self.prev
            delta = max(-STEERING_MAX_STEP_DEG, min(STEERING_MAX_STEP_DEG, delta))
            self.prev = self.prev + delta
            if abs(raw_angle - self.prev) < STEERING_MAX_STEP_DEG:
                self.initialized = True
            return self._out(self.prev)
        # 정상 모드 - 경로 무효 시 이전 명령 유지
        if not valid:
            return self._out(self.prev)
        # 정상 필터: rate limit + EMA (deadzone은 출력에서만)
        delta = raw_angle - self.prev
        delta = max(-STEERING_MAX_STEP_DEG, min(STEERING_MAX_STEP_DEG, delta))
        candidate = self.prev + delta
        smoothed = STEERING_EMA_ALPHA * candidate + (1.0 - STEERING_EMA_ALPHA) * self.prev
        self.prev = smoothed   # deadzone 적용 전 값 저장 (0에 갇히는 버그 해결)
        return self._out(smoothed)
    def reset(self):
        self.prev = 0.0
        self.initialized = False


def calc_speed_from_angle(angle, scanning=False, stopped=False):
    """v3: 각도 기반 속도 매핑."""
    if stopped or scanning:
        return 0
    a = abs(angle)
    if a <= SPEED_STRAIGHT_THRESH: return SPEED_STRAIGHT_PCT
    if a <= SPEED_LIGHT_THRESH:    return SPEED_LIGHT_PCT
    if a <= SPEED_MID_THRESH:      return SPEED_MID_PCT
    return SPEED_HARD_PCT


def is_crosswalk_front(smooth_points, crosswalk_mask):
    """
    v3: 경로 아래쪽 N개 점이 crosswalk 마스크 위에 있는지 검사.
    smooth_points는 spline 후 y 오름차순(위→아래)이므로 마지막 N개가 가장 가까움.
    """
    if len(smooth_points) < CROSSWALK_FRONT_CHECK_N: return False
    if crosswalk_mask is None or crosswalk_mask.size == 0: return False
    h, w = crosswalk_mask.shape
    bottom_pts = smooth_points[-CROSSWALK_FRONT_CHECK_N:]
    hits = 0
    for x, y in bottom_pts:
        if 0 <= y < h and 0 <= x < w:
            if crosswalk_mask[y, x] > 0:
                hits += 1
    return hits >= CROSSWALK_FRONT_HITS_REQ


class CrosswalkScanner:
    """
    v3: 횡단보도 정면 감지 시 서보를 좌→우→중앙으로 회전시키는 상태머신.
    스캔 동안 차량은 정지(stop_flag=1).
    """
    STATE_IDLE = 0
    STATE_LEFT = 1
    STATE_RIGHT = 2
    STATE_CENTER = 3
    STATE_DONE = 4

    def __init__(self, servo):
        self.servo = servo
        self.state = self.STATE_IDLE
        self.state_start = 0.0
        self.last_trigger_time = 0.0
        self.cooldown = 5.0  # 한 번 스캔 후 5초간 재트리거 차단
        self.post_scan = False  # v4.0: 틸팅 완료 후 횡단보도 주행 단계 (ROAD=2)

    def can_trigger(self):
        return self.state == self.STATE_IDLE and not self.post_scan and \
               (time.time() - self.last_trigger_time) > self.cooldown

    def start(self):
        if not self.can_trigger(): return
        self.state = self.STATE_LEFT
        self.state_start = time.time()
        if self.servo: self.servo.set_angle(SERVO_SCAN_LEFT_ANGLE)
        print("[SCAN] 횡단보도 정면 감지 - 좌측 확인")

    def clear_post_scan(self):
        """횡단보도를 다 지나면 호출 → ROAD=2 단계 종료."""
        self.post_scan = False
        self.last_trigger_time = time.time()

    def update(self):
        """매 프레임 호출. 스캔 중이면 True (정지 필요)."""
        if self.state == self.STATE_IDLE:
            return False
        now = time.time()
        elapsed = now - self.state_start

        if self.state == self.STATE_LEFT:
            if elapsed >= SERVO_SCAN_HOLD_SEC:
                if self.servo: self.servo.set_angle(SERVO_SCAN_RIGHT_ANGLE)
                self.state = self.STATE_RIGHT
                self.state_start = now
                print("[SCAN] 우측 확인")
            return True
        if self.state == self.STATE_RIGHT:
            if elapsed >= SERVO_SCAN_HOLD_SEC:
                if self.servo: self.servo.set_angle(SERVO_SCAN_CENTER_ANGLE)
                self.state = self.STATE_CENTER
                self.state_start = now
                print("[SCAN] 중앙 복귀")
            return True
        if self.state == self.STATE_CENTER:
            if elapsed >= SERVO_SCAN_CENTER_HOLD:
                self.state = self.STATE_DONE
                self.state_start = now
                print("[SCAN] 완료 - VLM 안전 확인 단계 (ROAD=2)")
            return True
        if self.state == self.STATE_DONE:
            # v4.0: 틸팅 완료 → post_scan=True (ROAD=2 주행 단계 진입)
            # 횡단보도 다 지나면 메인 루프가 clear_post_scan() 호출
            self.state = self.STATE_IDLE
            self.last_trigger_time = now
            self.post_scan = True
            return False
        return False

    def is_scanning(self):
        return self.state in (self.STATE_LEFT, self.STATE_RIGHT, self.STATE_CENTER)


def draw_overlay(image, info):
    lines = [
        f"Frame: {info.get('frame_num', 0)}",
        f"FPS: {info.get('fps', 0):.1f}",
        f"Angle: {info.get('angle', 0):+.1f} deg",
        f"Speed: {info.get('speed', 0)} %",
        f"Mode: {'CROSSWALK' if info.get('mode',0) else 'NORMAL'}{' [STOP]' if info.get('stop',0) else ''}",
        f"Scan: {info.get('scan_state', 'IDLE')}",
        f"Points: {info.get('num_points', 0)}",
    ]
    overlay = image.copy()
    cv2.rectangle(overlay, (5, 5), (350, 25 * len(lines) + 10), (0, 0, 0), -1)
    image = cv2.addWeighted(overlay, 0.6, image, 0.4, 0)
    for i, line in enumerate(lines):
        cv2.putText(image, line, (15, 25 + i * 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return image


# ============================================================
# 메인 루프
# ============================================================

def main():
    global latest_send_frame, latest_steering_angle, ethernet_running
    global latest_crosswalk_mode, latest_speed, latest_stop_flag, latest_road

    parser = argparse.ArgumentParser()
    parser.add_argument('--model', default=MODEL_PATH)
    parser.add_argument('--camera-index', type=int, default=CAMERA_INDEX)
    parser.add_argument('--conf', type=float, default=CONF_THRESHOLD)
    parser.add_argument('--imgsz', type=int, default=INFER_IMGSZ)
    parser.add_argument('--no-show', action='store_true')
    parser.add_argument('--no-servo', action='store_true', default=False)
    parser.add_argument('--hw-pwm', action='store_true', default=False,
                        help='v3.4: Hardware PWM 사용 (jitter 제거, PIN 32/33만 지원)')
    parser.add_argument('--save', default=None)
    parser.add_argument('--test-servo', action='store_true')
    parser.add_argument('--no-ethernet', action='store_true')
    parser.add_argument('--send-original', action='store_true')
    args = parser.parse_args()
    
    print("=" * 60)
    print("Jetson Nano v3 - 직진성 필터 + 횡단보도 스캔 + 속도 신호")
    print("=" * 60)
    
    if args.test_servo:
        servo = ServoController(hw_pwm=args.hw_pwm)
        try: servo.sweep_test()
        finally: servo.cleanup()
        return

    if not args.no_ethernet:
        threading.Thread(target=ethernet_server_thread, daemon=True).start()
        threading.Thread(target=udp_video_sender_thread, daemon=True).start()
        threading.Thread(target=steering_server_thread, daemon=True).start()
    
    print("[정보] YOLO 모델 로드 중...")
    model = YOLO(args.model)
    print(f"[정보] conf={args.conf}, imgsz={args.imgsz}")
    
    try:
        cap = open_camera_c270(args.camera_index, FRAME_WIDTH, FRAME_HEIGHT)
    except Exception as e:
        print(e)
        return

    servo = None if args.no_servo else ServoController(hw_pwm=args.hw_pwm)
    if servo: servo.reset_to_center()
    scanner = CrosswalkScanner(servo)
    steer_filter = SteeringFilter()
    
    writer = None
    if args.save:
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        writer = cv2.VideoWriter(args.save, fourcc, 15.0, (FRAME_WIDTH, FRAME_HEIGHT))

    fps_count, fps_start, fps_value = 0, time.time(), 0.0
    frame_idx = 0
    fail_count = 0
    
    print("\n[정보] 주행 시작 (Q 키로 종료)\n")
    
    try:
        while True:
            ret, frame = cap.read()
            
            if not ret or frame is None or frame.size == 0:
                fail_count += 1
                time.sleep(0.1) 
                if fail_count >= 30: 
                    print(f"\n[오류] 프레임 연속 30회 읽기 실패.")
                    break
                continue
            
            fail_count = 0
            frame_idx += 1
            
            if frame_idx % PROCESS_EVERY_N_FRAMES != 0:
                continue

            if args.send_original:
                with latest_send_lock: latest_send_frame = frame.copy()
            
            display = frame.copy()
            raw_angle = 0.0
            smoothed_angle = 0.0
            num_points = 0
            crosswalk_front = False
            
            try:
                results = model.predict(source=frame, conf=args.conf, imgsz=args.imgsz, verbose=False, stream=False)
                result = results[0]
                
                path_mask = extract_class_mask(result, PATH_CLASSES, frame.shape)
                raw_points = get_centerline_points(path_mask, 15, 20)
                smooth_points = smooth_path_with_spline(raw_points, 80)
                num_points = len(raw_points)
                
                crosswalk_mask, crosswalk_center, crosswalk_area = get_class_info(
                    result, CROSSWALK_CLASS, frame.shape)
                
                # v4.0: 보행자(pedestrian) 감지
                ped_mask, ped_center, ped_area = get_class_info(
                    result, PEDESTRIAN_CLASS, frame.shape)
                pedestrian_detected = (ped_area >= MIN_PEDESTRIAN_AREA)
                
                # v3: 횡단보도 정면 판정
                crosswalk_front = is_crosswalk_front(smooth_points, crosswalk_mask)
                
                # v3: 정면이면 스캔 시작 (cooldown 내면 무시됨)
                if crosswalk_front:
                    scanner.start()
                
                big_crosswalk = (crosswalk_center is not None and 
                                 crosswalk_area >= MIN_CROSSWALK_AREA)
                latest_crosswalk_mode = 1 if (crosswalk_front or big_crosswalk) else 0
                
                # 조향각: raw → filter
                # 횡단보도 진입(횡단보도 보임)/탈출(post_scan) 구간에서는 먼 점까지 봐서 큰 커브 대응
                try:
                    cw_steer = bool(latest_crosswalk_mode) or scanner.post_scan
                except NameError:
                    cw_steer = scanner.post_scan
                raw_angle, angle_valid = calculate_steering_angle_raw(
                    smooth_points, FRAME_WIDTH, FRAME_HEIGHT, crosswalk_mode=cw_steer)
                smoothed_angle = steer_filter.update(raw_angle, angle_valid)
                latest_steering_angle = smoothed_angle

                # 조향각 확인 — mode(NORM=2~5점평균 / CW=먼점) + 부호(가운데0/좌-/우+)
                if frame_idx % 15 == 0:
                    _n = len(smooth_points)
                    _md = "CW" if cw_steer else "NORM"
                    if _n >= 5:
                        _p2x, _p2y = smooth_points[-2]   # 2번째 (가까운)
                        _fi = max(0, _n // 3) if cw_steer else 0   # v8.1: NORM은 맨 위(가장 먼) 점
                        _fx, _fy = smooth_points[_fi]    # 먼 끝 (모드별)
                        print("[ANGLE] mode=%s raw=%+.1f smooth=%+.1f valid=%s | near=(%.0f,%.0f) far=(%.0f,%.0f) dx=%+.0f | pts=%d"
                              % (_md, raw_angle, smoothed_angle, angle_valid,
                                 _p2x, _p2y, _fx, _fy, _fx - _p2x, _n))
                    else:
                        print("[ANGLE] mode=%s 점 부족(pts=%d) → 각도 0 유지" % (_md, _n))
                
                display = draw_class_masks(frame, result)
                display = draw_path(display, smooth_points, raw_points)
                
                if crosswalk_center and crosswalk_area >= MIN_CROSSWALK_AREA:
                    cv2.drawMarker(display, crosswalk_center, (0, 255, 255), cv2.MARKER_CROSS, 30, 3)
                
                # 정면 점 강조
                if crosswalk_front:
                    for x, y in smooth_points[-CROSSWALK_FRONT_CHECK_N:]:
                        cv2.circle(display, (x, y), 8, (0, 0, 255), 2)
                if pedestrian_detected and ped_center:
                    cv2.drawMarker(display, ped_center, (0, 0, 255), cv2.MARKER_TRIANGLE_UP, 30, 3)
            
            except Exception as e:
                pedestrian_detected = False
                big_crosswalk = False
                pass  # 인식 실패해도 영상 송신은 계속
            
            # v3: 스캔 상태 업데이트
            scanning = scanner.update()
            latest_stop_flag = 1 if scanning else 0
            latest_speed = calc_speed_from_angle(
                smoothed_angle, scanning=scanning, stopped=False)
            
            # v4.0: ROAD 상태머신 (STM 합의)
            # 우선순위: 보행자(0) > 틸팅중(1) > 틸팅완료주행(2) > 일반(3)
            # 횡단보도 다 지나면(crosswalk 안 보임) post_scan 해제 → 일반(3)
            try:
                cw_visible = big_crosswalk
            except NameError:
                cw_visible = False
            if not cw_visible and not scanning:
                scanner.clear_post_scan()   # 횡단보도 벗어남 → ROAD=2 종료

            if pedestrian_detected:
                latest_road = ROAD_PEDESTRIAN       # 0
            elif scanning:
                latest_road = ROAD_CROSSWALK_1      # 1 (틸팅 중, 멈춤)
            elif scanner.post_scan:
                latest_road = ROAD_CROSSWALK_2      # 2 (틸팅 완료, 주행)
            else:
                latest_road = ROAD_NORMAL           # 3 (일반)
            
            # 서보: 스캔 중이 아니면 정면 유지 (조향은 차량 측에서 처리)
            if servo and not scanner.is_scanning():
                # 일반 주행 모드: 서보 정면 (실제 조향은 Orin/차체에서)
                if servo.current_angle != SERVO_ANGLE_CENTER:
                    servo.reset_to_center()
            
            fps_count += 1
            if fps_count >= 10:
                fps_value = fps_count / (time.time() - fps_start)
                fps_count, fps_start = 0, time.time()
            
            scan_state_str = ['IDLE','LEFT','RIGHT','CENTER','DONE'][scanner.state]
            display = draw_overlay(display, {
                'frame_num': frame_idx, 'fps': fps_value, 'num_points': num_points,
                'angle': smoothed_angle, 'speed': latest_speed,
                'mode': latest_crosswalk_mode, 'stop': latest_stop_flag,
                'scan_state': scan_state_str,
            })
            
            if not args.send_original:
                with latest_send_lock: latest_send_frame = display.copy()
            
            if writer:
                writer.write(display)

            if not args.no_show:
                cv2.imshow('Jetson Path Tracker v3', display)
                if cv2.waitKey(1) & 0xFF == ord('q'): break
    
    except KeyboardInterrupt:
        print("\n[정보] 사용자에 의한 종료")
    
    finally:
        print("[종료] 시스템 자원을 정리합니다...")
        ethernet_running = False
        try:
            latest_steering_angle = 0.0
            latest_speed = 0
            latest_stop_flag = 1
            time.sleep(0.3)
        except Exception: pass
        
        try:
            if 'cap' in locals() and cap.isOpened():
                cap.release()
                print("[종료] 카메라 연결 해제 완료")
        except Exception as e:
            print(f"[종료] 카메라 해제 중 오류: {e}")
            
        if writer:
            writer.release()

        cv2.destroyAllWindows()
        
        if servo:
            try:
                servo.reset_to_center(); time.sleep(0.5); servo.cleanup()
            except Exception: pass
            
        print("[종료] 완료되었습니다.")


if __name__ == '__main__':
    main()
