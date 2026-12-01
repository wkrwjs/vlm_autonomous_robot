#!/usr/bin/env python3
"""
============================================================================
[v11] 재실행 시 "Address already in use" 해결
  - 시작 시 이전 orin_integrated 프로세스(구버전 포함) 자동 종료 → 포트(5001/5003/5005/5006/8080) 확보
      ORIN_KILL_OLD=0 이면 끔
  - 포트 bind 실패 시 스레드가 죽지 않고 최대 10초 재시도 (이전 프로세스 종료 대기)
  - Ctrl+Z(일시정지)·터미널 닫기(SIGHUP)·kill(SIGTERM)도 q/Ctrl+C와 같은 안전 종료로 처리
  - 종료 정리(조향 정면 복귀 → CAN 정지 → 로그 flush) 후 프로세스 강제 종료 → 남는 스레드가 포트 점유 안 함
  - 카메라 탐색: 실제 존재하는 /dev/video* 만 V4L2로 확인 → "Camera index out of range" 경고 제거
      USB_CAM_INDEX=N 으로 고정 가능
============================================================================
[v10] IMU 방향(heading) API + USB 카메라 16:9
  - /api/telemetry 에 heading{deg, src} 추가 (북=0°, 시계방향, 나침반 기준)
      imu_mag     : WT901C485 9축 자북 yaw + 자편각(MAP_DECLINATION_DEG, 기본 -8.5) [기본]
      imu_aligned : MAP_HEADING_SRC=aligned 일 때 route_runner 시작 정렬값 사용
      MAP_HEADING_OFFSET_DEG : 장착 방향 등 남은 오차 수동 보정
  - USB 카메라(APC850) 640x480(4:3, 좌우 잘림) → 1280x720(16:9, 110° 전체) + MJPG
      USB_CAM_WIDTH / USB_CAM_HEIGHT 환경변수로 변경 가능
  - VLM 입력 리사이즈를 고정 320x240 → 가로 320 기준 원본 비율 유지 (16:9 → 320x180)
  - 지도 화살표 표시는 노트북 Tailscaleserver_gps.py 에서 heading.deg 사용
============================================================================
[v7] 영수증 출력(OPEN) 시 도어 안 열리던 문제 수정
  - OPEN 수신 시 service_mode=True 함께 설정 → ARRIVED 없이도 CAN D[1]=4, D[5]=1 송신
  - 베이스: orin_integrated_v7_naver_tracking.py (지도 /map, GPS·IMU Nano UDP 수신 유지)
  - 추가: orin_integrated_v7_encoder.py의 MD200T PID188 위치 조회 + MDH80 거리 계산
  - read_encoder()의 가짜 0.02m 제거 → 실제 엔코더 값 (MD_ODOM_USE_FOR_ROUTE=1일 때만 경로에 반영)
============================================================================
[v6] 논문용 데이터 로깅 추가 (제어 로직은 v5와 동일, 기록만 추가)
  - logs/<YYYYmmdd_HHMMSS>/ 세션 폴더에 CSV + 이미지 자동 저장
      drive.csv   : CAN 0x103 송신마다(10Hz) — 최종 제어 출력 + 판단 근거
      steer.csv   : Jetson YOLO 각도/ROAD 패킷 수신마다
      vlm.csv     : VLM 추론마다 — 원문 응답, 추론시간, 판정, 입력 이미지 파일명
      route.csv   : route_runner 루프(20Hz) — 경로 인덱스, 이탈거리, heading 오차
      gps.csv     : NMEA 문장마다 — 위경도, fix, 위성수, HDOP, 속도, 진행방위
      imu.csv     : Nano IMU 패킷마다 — roll/pitch/yaw
      frames.csv  : 저장된 카메라 프레임 목록 + 그 순간의 YOLO 각도/GPS
      net.csv     : UDP 영상 통계(5초), RTT/시계 오프셋
      events.csv  : 모드 전환, 정지/재개, 횡단보도, 도착, 수동 마커 등
      meta.json   : 실행 당시 파라미터(프롬프트, confirm 수, 임계값 등)
      frames/eth, frames/usb : 카메라 원본 프레임 (기본 2fps)
      vlm_inputs/ : VLM에 실제로 들어간 입력 이미지 (추론마다 1장)
  - 수동 마커 (정답값 기록용)
      키보드(영상 창 포커스): [m] 체크포인트 [p] 보행자 등장 [o] 보행자 사라짐 [i] 수동 개입
      웹: http://<Orin IP>:8080/mark/cp | /mark/ped | /mark/clear | /mark/int
  - 환경변수: LOG_DISABLE=1(끔), LOG_DIR=경로, LOG_FRAME_FPS=2(0이면 프레임 저장 끔)
============================================================================
[v5] 관리자 웹 수동 도어 개폐 추가
  - 8080 웹 서버에 /door/open, /door/close 추가
  - 수동 열기: 서비스 정차(VS_SERVICE) 강제 → 속도 0 + 도어 열기 (카메라 전환 없음)
  - 수동 닫기: 도어 닫기 → 27초 뒤 수동으로 들어간 서비스 정차만 해제
  - ARRIVED / RESET 시 수동 정차 플래그 초기화 (도착 정차 유지)
============================================================================
"""

import os
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
import cv2
import errno
import threading
import time
import socket
import struct
import os
import base64
import numpy as np
import requests

import argparse
import csv
import json
import math
from enum import Enum
from http.server import BaseHTTPRequestHandler, HTTPServer

# v6: 로깅용 import
import queue
import shutil
import atexit
import signal

try:
    import can
    CAN_AVAILABLE = True
except ImportError:
    CAN_AVAILABLE = False

# ═══════════════════════════════════════════════════════
# 로깅: CAN 상태 / 추론 연결·중단 / 웹 신호 수신 / 장애물 정지
# 태그는 고정폭으로 맞춰 정렬 (가독성)
# 나머지 디버그 print()는 전부 무음화 (아래 _mute_debug_prints() 참고)
# ═══════════════════════════════════════════════════════
import builtins as _builtins
_real_print = _builtins.print
_log_lock = threading.Lock()


def log(tag, msg):
    with _log_lock:
        _real_print(f"[{time.strftime('%H:%M:%S')}] {tag:<6} | {msg}", flush=True)


def _mute_debug_prints():
    """지정한 4가지 범주(log() 호출) 외의 모든 print()를 무음화.
    되돌리려면 이 함수 호출을 지우면 전체 디버그 로그가 그대로 복원됨."""
    global print
    print = lambda *a, **k: None


_mute_debug_prints()


# ═══════════════════════════════════════════════════════
# v6: 논문용 데이터 로거
# ═══════════════════════════════════════════════════════
LOG_ENABLE    = os.environ.get("LOG_DISABLE") != "1"
LOG_ROOT      = os.environ.get("LOG_DIR", "logs")
try:
    LOG_FRAME_FPS = float(os.environ.get("LOG_FRAME_FPS", "2"))
except ValueError:
    LOG_FRAME_FPS = 2.0
LOG_FLUSH_SEC = 1.0
LOG_JPEG_QUALITY = 85

LOG_SCHEMAS = {
    "encoder": ["t", "raw1", "raw2", "delta1", "delta2", "counts1", "counts2",
                "calibrated", "fresh", "valid", "age_s", "reason",
                "motor1_net_m", "motor2_net_m", "net_m", "travel_m", "rebases",
                "pair_ok", "pid46", "motor_type", "enc_ppr", "use_for_route", "distance_ready", "scale_source",
                "motor1_travel_m", "motor2_travel_m", "wheel_mean_travel_m"],
    "drive": ["t", "yolo_angle", "road_jetson", "road_used", "servo_state", "steer_age",
              "risk_level", "vlm_mode", "src", "estop", "service", "door_cmd",
              "d1", "d2", "d5", "angle_x10", "stm_spd", "cause", "can_ok",
              "gps_lat", "gps_lon", "gps_valid",
              "route_state", "route_idx", "route_dev", "heading_err"],
    "steer": ["t", "angle", "road", "dt"],
    "vlm":   ["t_start", "t", "seq", "mode", "src", "frame_age_ms", "infer_s", "status",
              "detected", "detect_cnt", "miss_cnt", "confirm", "risk_before", "risk_after",
              "book_stat", "img", "raw_text"],
    "route": ["t", "state", "cw_state", "idx", "cum", "remain", "dev", "trigger",
              "gps_lat", "gps_lon", "gps_valid", "path_yaw", "robot_yaw", "yaw_src",
              "heading_err", "imu_valid", "imu_raw_yaw", "imu_enu_corr", "imu_offset",
              "heading_bad", "deviation_bad", "heading_stop", "active_cw", "rr_target_speed"],
    "gps":   ["t", "sentence", "lat", "lon", "valid", "fix_q", "sats", "hdop",
              "rmc_status", "speed_mps", "course_deg"],
    "imu":   ["t", "raw_roll", "raw_pitch", "raw_yaw", "roll_deg", "pitch_deg", "yaw_deg"],
    "frames": ["t", "src", "file", "frame_id", "frame_age_ms", "yolo_angle", "road",
               "risk_level", "vlm_mode", "gps_lat", "gps_lon", "gps_valid"],
    "net":   ["t", "kind", "ok", "drop", "incomplete", "pending", "rtt_ms", "offset_ms"],
    "events": ["t", "type", "detail"],
}

_LOG_STOP = object()


class DataLogger:
    def __init__(self):
        self.enabled = LOG_ENABLE
        self.dir = None
        self.q = queue.Queue(maxsize=50000)
        self.fq = queue.Queue(maxsize=60)
        self.dropped = 0
        self.frame_dropped = 0
        self.rows = {}
        self._files = {}
        self._writers = {}
        self._threads = []
        self._closed = False
        if not self.enabled:
            log("LOG", "LOG_DISABLE=1 → 데이터 기록 안 함")
            return
        try:
            self.dir = os.path.join(LOG_ROOT, time.strftime("%Y%m%d_%H%M%S"))
            for sub in ("frames/eth", "frames/usb", "vlm_inputs"):
                os.makedirs(os.path.join(self.dir, sub), exist_ok=True)
            for name, fields in LOG_SCHEMAS.items():
                f = open(os.path.join(self.dir, f"{name}.csv"), "w", newline="", encoding="utf-8")
                w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
                w.writeheader()
                self._files[name] = f
                self._writers[name] = w
        except Exception as e:
            log("LOG", f"⚠️ 초기화 실패 → 기록 비활성: {e}")
            self.enabled = False
            return
        for target in (self._csv_worker, self._frame_worker):
            th = threading.Thread(target=target, daemon=True)
            th.start()
            self._threads.append(th)
        try:
            free_gb = shutil.disk_usage(self.dir).free / 1e9
            warn = "  ⚠️ 여유 공간 부족!" if free_gb < 2.0 else ""
            log("LOG", f"기록 시작 → {self.dir} (여유 {free_gb:.1f}GB){warn}")
        except Exception:
            log("LOG", f"기록 시작 → {self.dir}")

    # ── 기록 API ──
    def write(self, name, **row):
        if not self.enabled:
            return
        if "t" not in row:
            row["t"] = time.time()
        self.rows[name] = self.rows.get(name, 0) + 1
        try:
            self.q.put_nowait((name, row))
        except queue.Full:
            self.dropped += 1

    def event(self, etype, detail=""):
        self.write("events", type=etype, detail=detail)

    def save_frame(self, src, frame, **meta):
        """카메라 원본 프레임 저장 + frames.csv 기록."""
        if not self.enabled or frame is None:
            return ""
        now = time.time()
        rel = os.path.join("frames", src, f"{src}_{int(now * 1000)}.jpg")
        try:
            self.fq.put_nowait(("img", rel, frame))
        except queue.Full:
            self.frame_dropped += 1
            return ""
        self.write("frames", t=now, src=src, file=rel, **meta)
        return rel

    def save_bytes(self, subdir, filename, data):
        """이미 인코딩된 JPEG 바이트 저장 (VLM 입력 이미지)."""
        if not self.enabled or data is None:
            return ""
        rel = os.path.join(subdir, filename)
        try:
            self.fq.put_nowait(("bytes", rel, data))
        except queue.Full:
            self.frame_dropped += 1
            return ""
        return rel

    def write_meta(self, meta):
        if not self.enabled:
            return
        try:
            with open(os.path.join(self.dir, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(meta, f, ensure_ascii=False, indent=2, default=str)
        except Exception as e:
            log("LOG", f"⚠️ meta.json 저장 실패: {e}")

    # ── 워커 ──
    def _csv_worker(self):
        last_flush = time.time()
        while True:
            try:
                item = self.q.get(timeout=0.5)
            except queue.Empty:
                item = None
            if item is _LOG_STOP:
                break
            if item is not None:
                name, row = item
                try:
                    self._writers[name].writerow(row)
                except Exception:
                    pass
            if time.time() - last_flush >= LOG_FLUSH_SEC:
                for f in self._files.values():
                    try:
                        f.flush()
                    except Exception:
                        pass
                last_flush = time.time()
        for f in self._files.values():
            try:
                f.flush()
                f.close()
            except Exception:
                pass

    def _frame_worker(self):
        while True:
            item = self.fq.get()
            if item is _LOG_STOP:
                break
            kind, rel, data = item
            path = os.path.join(self.dir, rel)
            try:
                if kind == "img":
                    cv2.imwrite(path, data, [int(cv2.IMWRITE_JPEG_QUALITY), LOG_JPEG_QUALITY])
                else:
                    with open(path, "wb") as f:
                        f.write(data)
            except Exception:
                pass

    def close(self):
        if not self.enabled or self._closed:
            return
        self._closed = True
        self.event("SHUTDOWN", f"csv_drop={self.dropped} frame_drop={self.frame_dropped}")
        self.enabled = False
        for qq in (self.q, self.fq):
            try:
                qq.put(_LOG_STOP, timeout=2.0)
            except Exception:
                pass
        for th in self._threads:
            th.join(timeout=5.0)
        log("LOG", f"기록 종료 → {self.dir} (csv drop={self.dropped}, frame drop={self.frame_dropped})")


DATA_LOG = DataLogger()
atexit.register(DATA_LOG.close)

# 수동 마커
MARKER_TYPES = {
    "cp": "CHECKPOINT",       # 측정 지점 통과/정지 (줄자 측정 위치 등)
    "ped": "PED_APPEAR",      # 보행자가 전방에 등장한 순간 (정지 지연 측정 기준)
    "clear": "PED_GONE",      # 보행자가 사라진 순간
    "int": "INTERVENTION",    # 사람이 개입(수동 정지/밀어줌 등)
}
_marker_lock = threading.Lock()
_marker_count = 0


def add_marker(kind, source="key"):
    global _marker_count
    etype = MARKER_TYPES.get(kind, f"MARK_{kind.upper()}")
    with _marker_lock:
        _marker_count += 1
        n = _marker_count
    DATA_LOG.event(etype, f"#{n} via {source}")
    log("MARK", f"#{n} {etype} ({source})")
    return n


def _f(s):
    """NMEA 등 문자열 → float (실패 시 None)."""
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def _clean_text(s, limit=300):
    return str(s).replace("\r", " ").replace("\n", " ")[:limit]


# ═══════════════════════════════════════════════════════
#  설정
# ═══════════════════════════════════════════════════════

NANO_IP = "192.168.100.2"
CMD_PORT = 5000
VIDEO_UDP_PORT = 5001       # v3.3: TCP → UDP 전환
STEERING_PORT = 5002
ARRIVAL_PORT = 5003         # Jetson route_runner의 '최종 도착' 신호 수신 (book 모드 전환)
IMU_RECV_PORT = 5005        # Nano 통합 송신기에서 IMU raw registers 수신
GPS_RECV_PORT = 5006        # Nano 통합 송신기에서 GPS JSON 수신
GPS_SERIAL_PORT = "/dev/ttyTHS1"   # 구버전 직결 GPS 설정(현재 UDP 수신에서는 미사용)
GPS_SERIAL_BAUD = 9600
pending_print_books_orin = None

# IMU 이더넷 수신 (Nano → Orin 5005)
imu_recv_registers = None          # [raw_roll, raw_pitch, raw_yaw]
imu_recv_time = 0.0
imu_recv_lock = threading.Lock()

# GPS (Orin 직결, gps_read NMEA 파싱)
gps_latest = {"lat": 0.0, "lon": 0.0, "valid": False, "speed_mps": None, "course_deg": None}
gps_lock = threading.Lock()

# GPS용 pyserial (없으면 GPS 비활성)
try:
    import serial as _pyserial
    _SERIAL_AVAILABLE = True
except ImportError:
    _SERIAL_AVAILABLE = False



# ── UDP 영상 청크 ──
UDP_HEADER_SIZE = 16
UDP_HEADER_FORMAT = "!IHHd"
UDP_RECV_BUFSIZE = 2048

# ── RTT 시계 오프셋 ──
RTT_MEASURE_COUNT = 5

# ── VLM ──
ANALYSIS_INTERVAL_MIN = 0.3        # 최소 대기 (이전 추론 끝나자마자 다음)
ANALYSIS_INTERVAL_MAX = 2.5        # 최대 대기
MIN_RESPONSE_LEN = 3               # 응답 글자 수 미만이면 무시
VLM_TIMEOUT_FALLBACK = 3.0         # v3.2: 7.0 → 3.0초 (1m/s 서행 시 3m 이내 정지)
VLM_STARTUP_GRACE = 15.0           # 시작 후 N초까지는 페일세이프 비활성 (모델 로딩)

# ── Ollama HTTP ──
OLLAMA_URL = "http://127.0.0.1:11434/api/chat"
OLLAMA_MODEL = "riven/smolvlm"
INFERENCE_TIMEOUT = 8.0            # 추론 강제 timeout (초)

# ── 영상 stale 프레임 drop ──
STALE_FRAME_MS = 300               # 300ms 이상 지난 프레임은 디코딩하지 않고 폐기

# ── Socket timeout ──
SOCKET_TIMEOUT_CMD = 30.0
SOCKET_TIMEOUT_VIDEO = 5.0
SOCKET_TIMEOUT_STEER = 3.0

# ── CAN ──
CAN_CHANNEL = 'can0'
CAN_ID_SERV  = 0x104
CAN_ID_DRIVE = 0x103
PID_BOOK  = 0x30
PID_DRIVE = 0x20

# v4.0: STM 합의 ICD (0x103)
# data[0]: PID = 0x20
# data[1]: ROAD (0~3) — 주행 환경
#          0=보행자(정지), 1=횡단1(틸팅중 정지), 2=횡단2(주행), 3=일반
# data[2]: SPEED (0~2) — 속도
#          0=정지, 1=서행, 2=중속  (3=고속은 STM 정의상 존재하나 현재 미사용)
# data[3]: Target Ang LOW BYTE  (INT16 little-endian)
# data[4]: Target Ang HIGH BYTE (scale x10, -1800~+1800 = -180.0°~+180.0°)
# data[5]: IMU_HEADING (FLOAT) — IMU 없으니 0
# data[6]: Reserved
# data[7]: Reserved
#
# 규칙: 보행자(VLM or YOLO) 감지 → ROAD=0 AND SPEED=0.
#       STM은 D[1], D[2] 둘 다 읽다가 하나라도 0이면 정지.
ROAD_PEDESTRIAN  = 0   # 보행자
ROAD_CROSSWALK_1 = 1   # 횡단1 (틸팅 중, 멈춤)
ROAD_CROSSWALK_2 = 2   # 횡단2 (틸팅 완료, 주행 → STM 속도 1)
ROAD_NORMAL      = 3   # 일반 주행

# 서보 (Orin에서 제어) — road_jetson==1(횡단1) 받으면 틸팅 스캔
SERVO_ENABLE       = True   # 서보 사용 여부 (False면 비활성)
SERVO_PIN          = 33     # 물리 핀 번호 (BOARD 모드). servo_test에서 검증된 핀
SERVO_FREQ         = 50     # 50Hz
SERVO_DUTY_MIN     = 2.5    # 0도 duty%. 서보가 끝에서 떨면 3.0으로
SERVO_DUTY_MAX     = 12.5   # 180도 duty%. 떨면 12.0으로
SERVO_SCAN_LEFT    = 60     # 좌측 (중앙 90 - 30)
SERVO_SCAN_RIGHT   = 120    # 우측 (중앙 90 + 30)
SERVO_SCAN_CENTER  = 90     # 중앙
SERVO_SCAN_HOLD    = 5.0    # 3.0 → 5.0 (각 방향 유지, Jetson ROAD=1 유지시간과 맞춤)
SERVO_CENTER_HOLD  = 1.5    # 1.0 → 1.5 (중앙 복귀 유지)

SPEED_STOP = 0   # 정지
SPEED_SLOW = 1   # 서행
SPEED_MID  = 2   # 중속

# STM 차량상태 (0x103 D[1] = speed_flag1, VS_*) — STM main.c와 일치
VS_NONE      = 0   # 명령없음 → 정지
VS_STOP      = 1   # 일반 정지 (일시정지/신호대기) → 도어 개폐 불가
VS_SPEED_25  = 2   # 주행 25 (D[2] 무관) — 본 코드는 VS_SPEED_VAR로 통일
VS_SPEED_VAR = 3   # 주행 (D[2]: 1=25, 2=50)
VS_SERVICE   = 4   # 서비스 정차 → 도어 개폐 허용 (도착 후 대출/반납)

# STM 도어 명령 (0x103 D[5] = door_cmd) — STM main.c와 일치
DOOR_CMD_NONE  = 0   # 아무 동작 없음
DOOR_CMD_OPEN  = 1   # 열기(상승)
DOOR_CMD_CLOSE = 2   # 닫기(하강)
# SPEED_HIGH = 3 (고속) — 현재 코드는 0/1/2만 송신. STM 정의상 3 존재하나 미사용.

CAN_DRIVE_PERIOD = 0.10  # 100ms: STM RX_TIMEOUT(200ms)의 절반. 한 패킷 드롭돼도 워치독 안 걸림
CAN_BOOK_PERIOD  = 0.5   # 500ms (0x104는 ICD 명세에 없음, 별도 채널 유지)
STEERING_TIMEOUT_SEC = 0.5  # v3.6: 5회 미수신 시 정지

# ── 카메라 토글 ──
TOGGLE_KEY = ord('b')

# ── v10: USB 카메라 해상도 (APC850 = 16:9 센서, 110°) ──
try:
    USB_CAM_WIDTH  = int(os.environ.get("USB_CAM_WIDTH", "1280"))
    USB_CAM_HEIGHT = int(os.environ.get("USB_CAM_HEIGHT", "720"))
except ValueError:
    USB_CAM_WIDTH, USB_CAM_HEIGHT = 1280, 720
VLM_INPUT_WIDTH = 320   # VLM 입력 가로 폭. 세로는 원본 비율 유지


def vlm_input_size(frame):
    """가로 VLM_INPUT_WIDTH 기준, 원본 비율 유지한 (w, h). 16:9 → 320x180, 4:3 → 320x240."""
    h, w = frame.shape[:2]
    return VLM_INPUT_WIDTH, max(1, int(round(VLM_INPUT_WIDTH * h / w)))


def find_available_camera(limit=5):
    """v11: 실제 존재하는 /dev/video* 만 V4L2로 확인 (없는 번호 열 때 나던 FFMPEG/obsensor 에러 제거)."""
    env_idx = os.environ.get("USB_CAM_INDEX", "").strip()
    if env_idx.isdigit():
        candidates = [int(env_idx)]
    else:
        try:
            candidates = sorted(int(n[5:]) for n in os.listdir("/dev")
                                if n.startswith("video") and n[5:].isdigit())
        except OSError:
            candidates = list(range(limit))
    for index in candidates:
        cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if cap.isOpened():
            ret, _ = cap.read()
            cap.release()
            if ret:
                print(f"[시스템] 사용 가능한 카메라 발견: /dev/video{index}")
                return index
    return None


# ═══════════════════════════════════════════════════════
#  VLM 프롬프트
# ═══════════════════════════════════════════════════════

PROMPTS = {
    'book': {
        'system': 'You are an object detection assistant. Answer ONLY in English with a clear yes or no.',
        'user':   'Is there a book clearly visible in this image? Answer with "yes" or "no" first, then briefly describe.'
    },
    'drive_normal': {
        'system': (
            'You are an EXTREMELY STRICT pedestrian detector for an autonomous vehicle. '
            'Safety is critical. False positives are bad. '
            'You must answer "yes" ONLY IF you clearly see a REAL, PHYSICAL human (real legs, feet, or body) actually present in the scene. '
            'DO NOT answer "yes" if it is just a shadow, a pole, a tree, a pillar, a road marking, or a reflection. '
            'CRITICAL: DO NOT answer "yes" for a person shown on a SCREEN, MONITOR, LAPTOP, TV, PHOTO, POSTER, or PRINTED IMAGE. '
            'A person displayed on a digital screen or in a picture is NOT a real pedestrian. '
            'If the image looks like a photo of a screen/monitor, or has screen glare, pixels, or display bezels, answer "no". '
            'If you are not 100% sure it is a REAL physical human, you MUST answer "no".'
        ),
        'user':   (
            'Is there a REAL, PHYSICAL person (not on a screen, monitor, or in a photo) actually standing in front of the vehicle? '
            'Start your answer with exactly "yes" or "no". '
            'If it is a pole, tree, shadow, or a person shown on a display/screen/photo, answer "no".'
        )
    },
    'drive_crosswalk': {
        'system': (
            'You are a STRICT vehicle and pedestrian detector for an autonomous vehicle. '
            'Answer "yes" ONLY IF there is a REAL, PHYSICAL car, truck, motorcycle, or real human body/legs actually present in the scene. '
            'Do NOT answer yes for shadows, traffic cones, trees, or empty roads. '
            'CRITICAL: DO NOT answer "yes" for a car or person shown on a SCREEN, MONITOR, LAPTOP, TV, PHOTO, or PRINTED IMAGE. '
            'Anything displayed on a digital screen or in a picture is NOT real. '
            'If the image looks like a photo of a screen (glare, pixels, display bezel), answer "no". '
            'If unsure, answer "no".'
        ),
        'user':   (
            'Is there a REAL, PHYSICAL vehicle or person (not on a screen or in a photo) actually present? '
            'Start with exactly "yes" or "no".'
        )
    }
}

MODE_CONFIG = {
    'book': {
        'keywords': ['book', 'textbook', 'novel', 'manual', 'paperback', 'notebook'],
        'source': 'usb', 'confirm_count': 2,
    },
    'drive_normal': {
        'keywords': [
            #'pedestrian', 'person', 'human', 'people',
            #'legs', 'leg', 'feet', 'foot', 'shoes', 'shoe',
            #'pants', 'jeans', 'walking', 'standing'
        ],
        'source': 'eth', 'confirm_count': 5,
    },
    'drive_crosswalk': {
        'keywords': [
            'car', 'vehicle', 'truck', 'bus', 'motorcycle',
            'pedestrian', 'person', 'human', 'legs', 'shoes'
        ],
        'source': 'eth', 'confirm_count': 1,
    }
}

NEGATIVE_KEYWORDS = [
    'no person', 'no people', 'no one', 'nobody',
    'no pedestrian', 'no human', 'no vehicle', 'no car',
    'empty', 'no obstacle', 'no obstacles',
    'not sure', 'unclear', 'cannot see', "can't see",
    'only sidewalk', 'only road', 'just a road',
]


# ═══════════════════════════════════════════════════════
#  공유 상태
# ═══════════════════════════════════════════════════════

# v3.3: GIL 보장으로 ndarray reference 단일 대입은 atomic.
#         frame은 producer 1 / consumer N 구조라 lock 없이 안전.
#         (multi-field 일관성 필요한 조향값 등은 lock 유지)
usb_frame = None
eth_frame = None

# v6: 프레임 촬영 시각(Orin 시계 기준) / Jetson frame_id — 지연·동기화 분석용
usb_frame_ts = 0.0
eth_frame_ts = 0.0
eth_frame_id = -1

# v6: route_runner 최신 상태 스냅샷 (drive.csv에 같이 기록)
route_snap = {}

# v3.3: Jetson 시계 - Orin 시계 오프셋 (RTT 측정 후 결정)
#         corrected_jetson_ts = jetson_ts - jetson_time_offset
jetson_time_offset = 0.0

is_running = True
inference_lock = threading.Lock()       # 추론 중복 방지

book_stat  = 0
book_lock  = threading.Lock()

# 대출/반납 판정 (book 모드) — 오감지 방지
# 책 있음→없음 = 대출(CHECKOUT), 없음→있음 = 반납(RETURN)
# book_stat 자체가 confirm_count(2)로 1차 안정화 + 전환에 추가 확정(2차)
BOOK_TRANSITION_CONFIRM = 3   # 상태 전환이 N회 연속 확정돼야 대출/반납 인정
book_present_state = None     # 안정된 책 존재 상태 (None=미정/True=있음/False=없음)
book_transition_count = 0     # 전환 후보 누적 카운트
WEB_IP = "127.0.0.1"          # 웹 서버 IP (대출/반납 이벤트 전송 대상)
WEB_EVENT_PORT = 5006         # 웹 이벤트 수신 UDP 포트
DOOR_CLOSE_WAIT_SEC = 30.0    # 대출/반납 후 도어 닫힘 완료까지 대기 → 주행 복귀

# 서보 틸팅 게이트: 'idle'(틸팅 전) / 'busy'(틸팅 중→정지) / 'done'(완료→출발)
servo_state = 'idle'

# route_runner heading 오차 정지 신호 ('STOP'→True 정지, 'RESUME'→False 재개)
# 시작 시 True = 출발 대기(정지). route_runner의 웹 /start → 'START'로 해제.
emergency_stop = True

# 서비스 정차/도어 (도착 후 대출/반납)
service_mode = False     # True = VS_SERVICE (도착·정차, 도어 개폐 허용)
door_cmd     = 0         # 도어 명령 (DOOR_CMD_NONE/OPEN/CLOSE)
service_lock = threading.Lock()

risk_level = 0   # v4.1: 속도 레벨 (0=정지/사람, 1=서행, 2=고속). 시작 시 0=정지가 안전
risk_lock  = threading.Lock()
last_inference_success = 0.0   # v3.6: 마지막 정상 추론 완료 시각

detect_counter = 0
miss_counter   = 0

roi_mode      = 'full'
roi_lock      = threading.Lock()

active_source = 'eth'
source_lock   = threading.Lock()
vlm_mode      = 'drive_normal'
mode_lock     = threading.Lock()

manual_mode_lock_until = 0.0
MANUAL_LOCK_DURATION = 10.0

# ── Jetson 7바이트 패킷 상태 ──
latest_angle = 0.0
latest_road = 3            # v4.0: ROAD (0=보행자,1=횡단1,2=횡단2,3=일반)
latest_speed = 0           # (v4.0 미사용, 호환용)
latest_mode_flag = 0       # (v4.0 미사용, road로 대체)
latest_stop_flag = 0       # (v4.0 미사용, road로 대체)
last_steer_update = 0.0
steer_lock = threading.Lock()


# ═══════════════════════════════════════════════════════
#  CAN 버스
# ═══════════════════════════════════════════════════════

if CAN_AVAILABLE:
    try:
        can_bus = can.interface.Bus(channel=CAN_CHANNEL, bustype='socketcan')
        log("CAN", f"{CAN_CHANNEL} 초기화 성공")
    except Exception as e:
        log("CAN", f"⚠️ 초기화 실패. 시뮬레이션 모드. ({e})")
        can_bus = None
else:
    can_bus = None


# ═══════════════════════════════════════════════════════
#  유틸리티
# ═══════════════════════════════════════════════════════

BIND_RETRY_SEC = 10.0   # v11: 포트 사용 중이면 이전 프로세스 종료를 이 시간만큼 기다림


def bind_with_retry(sock, port, name):
    """v11: UDP bind. 포트 사용 중(EADDRINUSE)이면 BIND_RETRY_SEC 동안 재시도. 실패 시 False."""
    deadline = time.time() + BIND_RETRY_SEC
    warned = False
    while True:
        try:
            sock.bind(("0.0.0.0", port))
            if warned:
                log("NET", f"{name} 포트 {port} 확보")
            return True
        except OSError as e:
            if e.errno != errno.EADDRINUSE or time.time() > deadline or not is_running:
                log("NET", f"⚠️ {name} 포트 {port} bind 실패: {e} "
                           f"→ 'pgrep -af orin_integrated'로 남은 프로세스 확인")
                DATA_LOG.event("BIND_FAIL", f"{name} port={port} {e}")
                return False
            if not warned:
                log("NET", f"{name} 포트 {port} 사용 중 → 해제 대기 (최대 {BIND_RETRY_SEC:.0f}초)")
                warned = True
            time.sleep(0.5)


def _ancestor_pids():
    """자기 자신과 부모 프로세스들(sudo, 셸 등) — 종료 대상에서 제외."""
    pids, pid = set(), os.getpid()
    while pid > 1 and pid not in pids:
        pids.add(pid)
        try:
            with open(f"/proc/{pid}/stat") as f:
                pid = int(f.read().rsplit(")", 1)[1].split()[1])
        except Exception:
            break
    return pids


def kill_previous_instances(wait_sec=5.0):
    """v11: 이전에 실행된 orin_integrated(구버전 포함)가 남아 있으면 종료 → 포트 확보.
    ORIN_KILL_OLD=0 이면 건너뜀."""
    if os.environ.get("ORIN_KILL_OLD", "1") != "1":
        return
    import signal as _sig
    skip = _ancestor_pids()
    targets = {}
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) in skip:
            continue
        try:
            with open(f"/proc/{d}/cmdline", "rb") as f:
                argv = [a.decode("utf-8", "ignore") for a in f.read().split(b"\0") if a]
        except Exception:
            continue
        # 실행 파일이 python 이고, 인자 중 orin_integrated*.py 스크립트가 있는 경우만 (셸·sudo·편집기 제외)
        if (argv and os.path.basename(argv[0]).startswith("python")
                and any(os.path.basename(a).startswith("orin_integrated") and a.endswith(".py")
                        for a in argv[1:])):
            targets[int(d)] = " ".join(argv)
    if not targets:
        return
    for pid, cmd in targets.items():
        log("SYS", f"이전 실행 프로세스 종료 (PID {pid}): {cmd[:80]}")
        try:
            os.kill(pid, _sig.SIGCONT)   # Ctrl+Z로 멈춘 프로세스도 종료 신호를 처리하도록
            os.kill(pid, _sig.SIGTERM)
        except ProcessLookupError:
            pass
        except PermissionError:
            log("SYS", f"⚠️ PID {pid} 종료 권한 없음 (sudo로 실행된 듯) → 'sudo kill {pid}' 필요")
    deadline = time.time() + wait_sec
    while time.time() < deadline and any(os.path.exists(f"/proc/{p}") for p in targets):
        time.sleep(0.2)
    for pid in targets:
        if os.path.exists(f"/proc/{pid}"):
            try:
                os.kill(pid, _sig.SIGKILL)
                log("SYS", f"PID {pid} 강제 종료(SIGKILL)")
            except Exception:
                pass
    time.sleep(0.5)   # 커널이 소켓 정리할 시간
    DATA_LOG.event("KILL_OLD", ",".join(str(p) for p in targets))


def recv_exact(sock, size):
    """v3.2: socket.timeout 처리 추가 - 블로킹 행 방지."""
    data = b""
    while len(data) < size:
        try:
            packet = sock.recv(size - len(data))
        except socket.timeout:
            return None  # 타임아웃 시 None → 호출측에서 재연결 결정
        except OSError:
            return None
        if not packet: return None
        data += packet
    return data

def send_message(sock, msg_bytes):
    sock.sendall(struct.pack("!I", len(msg_bytes)))
    sock.sendall(msg_bytes)


def get_active_frame():
    """v3.3: lock 없는 atomic reference 읽기. GIL이 단일 대입 보장."""
    with source_lock: src = active_source
    if src == 'usb':
        f = usb_frame    # atomic reference (CPython GIL)
        if f is not None: f = f.copy()
        return f, 'USB'
    else:
        f = eth_frame
        if f is not None: f = f.copy()
        return f, 'ETH'


def get_roi_frame(frame):
    h, w = frame.shape[:2]
    with mode_lock: cur_vlm_mode = vlm_mode
    if cur_vlm_mode == 'drive_normal':
        src_pts = np.array([[w*0.0, h*0.2], [w*1.0, h*0.2], [w*1.0, h*1.0], [w*0.0, h*1.0]], dtype=np.float32)
        dst_pts = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
        return cv2.warpPerspective(frame, cv2.getPerspectiveTransform(src_pts, dst_pts), (w, h))
    with roi_lock: mode = roi_mode
    if mode == 'left': return frame[:, :w // 2]
    elif mode == 'right': return frame[:, w // 2:]
    return frame


def draw_roi_overlay(frame, src_label):
    h, w = frame.shape[:2]
    with mode_lock: m = vlm_mode
    with source_lock: src = active_source
    with risk_lock: rl = risk_level
    with steer_lock:
        ang = latest_angle; road_j = latest_road

    # v4.1: 실제 CAN 송신값 미리보기 (risk=0 사람, 2 안전)
    vlm_pedestrian = (int(rl) == 0)
    road_disp = 0 if vlm_pedestrian else max(0, min(3, int(road_j)))
    vlm_speed = max(0, min(2, int(rl)))
    cw_speed = 0 if road_j == 1 else 2
    speed_disp = 0 if road_disp == 0 else min(vlm_speed, cw_speed)
    angle_x10 = max(-1800, min(1800, int(round(ang * 10))))
    road_name = {0: 'PED', 1: 'CW1', 2: 'CW2', 3: 'NORMAL'}.get(road_disp, '?')

    label = f"[{src.upper()}] MODE: {m}"
    color = (0, 255, 0) if m != 'book' else (0, 165, 255)
    cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    cv2.putText(frame, f"angle={ang:+.1f}° road_jetson={road_j} vlm_risk={rl}",
                (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
    cv2.putText(frame, f"[CAN] ROAD={road_disp}({road_name}) SPEED={speed_disp} Ang_x10={angle_x10:+d}",
                (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

    # v6: 기록 상태 표시
    if DATA_LOG.dir is not None:
        rec_color = (0, 0, 255) if DATA_LOG.enabled else (128, 128, 128)
        rec_txt = (f"REC {os.path.basename(DATA_LOG.dir)}  vlm={DATA_LOG.rows.get('vlm', 0)} "
                   f"frames={DATA_LOG.rows.get('frames', 0)} marks={_marker_count} "
                   f"drop={DATA_LOG.dropped}/{DATA_LOG.frame_dropped}")
        cv2.putText(frame, rec_txt, (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.45, rec_color, 1)

    cv2.putText(frame, "[m] checkpoint  [p] ped appear  [o] ped gone  [i] intervention",
                (10, h - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
    cv2.putText(frame, "[b] toggle book/drive  [d/n/c] mode  [a] auto  [q] quit",
                (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    return frame


def apply_mode_change(new_mode):
    global vlm_mode, active_source, book_present_state, book_transition_count
    if new_mode not in MODE_CONFIG: return False
    with mode_lock:
        if vlm_mode == new_mode: return False
        old_mode = vlm_mode
        vlm_mode = new_mode
    with source_lock:
        active_source = MODE_CONFIG[new_mode]['source']
    # book 모드로 새로 진입하면 대출/반납 상태 초기화
    if new_mode == 'book':
        book_present_state = None
        book_transition_count = 0
    print(f"[MODE] → {new_mode} (source={MODE_CONFIG[new_mode]['source']})")
    DATA_LOG.event("MODE", f"{old_mode}->{new_mode}")
    return True


def handle_book_event(event):
    """대출(CHECKOUT)/반납(RETURN) 확정 → 영수증 출력 → 도어 닫기 + 웹 전송 + 주행 복귀."""
    global door_cmd, pending_print_books_orin
    label = "대출 완료 (책 가져감)" if event == "CHECKOUT" else "반납 완료 (책 놓음)"
    print(f"[BOOK] 📚 {label} [{event}]")
    DATA_LOG.event(f"BOOK_{event}", label)

    # 1. 영수증 출력 실행 (도어 닫기 전에 수행)
    if pending_print_books_orin:
        # 내장 8080 서버로 요청이 들어왔던 경우
        from library_receipt2 import print_library_receipt_bulk
        print("[BOOK] 🖨️ 내장 서버 영수증 출력 실행...")
        try:
            print_library_receipt_bulk(pending_print_books_orin)
            pending_print_books_orin = None
        except Exception as e:
            print(f"[BOOK] ❌ 영수증 출력 실패: {e}")
    else:
        # app_print.py (5000 포트) 플라스크 서버로 요청이 들어왔던 경우
        print("[BOOK] 🖨️ app_print.py에 영수증 출력 실행 요청...")
        try:
            requests.post("http://127.0.0.1:5000/execute_pending_print", timeout=5.0)
        except Exception as e:
            print(f"[BOOK] ❌ app_print.py 영수증 출력 요청 실패: {e}")

    # 2. 출력 완료 후 도어 닫기
    print(f"[BOOK] 🚪 도어 닫기 (닫힘까지 ~{DOOR_CLOSE_WAIT_SEC:.0f}초)")
    with service_lock:
        door_cmd = DOOR_CMD_CLOSE

    # 3. 웹 서버에 대출/반납 이벤트 전송
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.sendto(event.encode("utf-8"), (WEB_IP, WEB_EVENT_PORT))
        s.close()
    except Exception as e:
        print(f"[BOOK] 웹 전송 실패: {e}")

    # 4. 도어가 다 닫힌 후 주행 복귀
    threading.Thread(target=_resume_drive_after_close, daemon=True).start()


def _resume_drive_after_close():
    """도어 닫힘(약 30초) 대기 → 주행 카메라 복귀 + 주행 재개 신호."""
    global door_cmd, service_mode, emergency_stop
    print(f"[BOOK] 도어 닫힘 대기 {DOOR_CLOSE_WAIT_SEC:.0f}초 후 주행 복귀 예정...")
    time.sleep(DOOR_CLOSE_WAIT_SEC)
    apply_mode_change('drive_normal')     # 카메라 주행(전방) 복귀
    with service_lock:
        service_mode = False              # VS_SERVICE 해제 → 주행 상태
        door_cmd = DOOR_CMD_NONE
    emergency_stop = False                # 주행 재개 (경로 따라 달려도 됨)
    print(f"[BOOK] ✅ 도어 닫힘 완료 → 주행 카메라 복귀 + 주행 재개")
    DATA_LOG.event("RESUME_AFTER_BOOK", "도어 닫힘 대기 완료 → 주행 재개")


def toggle_camera():
    """'b' 키 토글: USB(book) ↔ ETH(drive_normal)."""
    with source_lock: cur = active_source
    if cur == 'usb':
        apply_mode_change('drive_normal')
    else:
        apply_mode_change('book')


# ═══════════════════════════════════════════════════════
#  자동 모드 전환 (Jetson 패킷 mode 플래그 기반)
# ═══════════════════════════════════════════════════════

def auto_mode_switch_thread():
    """
    v4.0: Jetson에서 받은 ROAD로 drive_normal ↔ drive_crosswalk 자동 전환.
    - ROAD 1(횡단1) 또는 2(횡단2) → drive_crosswalk (차/사람 검사)
    - ROAD 3(일반) 또는 0(보행자) → drive_normal
    book 모드(USB) 중에는 무시.
    """
    global is_running, manual_mode_lock_until
    prev_cw = -1
    while is_running:
        time.sleep(0.3)
        if time.time() < manual_mode_lock_until:
            continue
        with steer_lock: cur_road = latest_road
        with mode_lock: m = vlm_mode
        if m == 'book': continue  # 책 모드 중엔 자동 전환 비활성

        # 횡단보도 단계(1,2)면 crosswalk, 아니면 normal
        cur_cw = 1 if cur_road in (ROAD_CROSSWALK_1, ROAD_CROSSWALK_2) else 0
        if cur_cw == prev_cw: continue

        if cur_cw == 1:
            apply_mode_change('drive_crosswalk')
        else:
            apply_mode_change('drive_normal')
        prev_cw = cur_cw


# ═══════════════════════════════════════════════════════
#  카메라 캡처 스레드
# ═══════════════════════════════════════════════════════

def usb_capture_thread():
    global usb_frame, usb_frame_ts, is_running
    idx = find_available_camera()
    if idx is None:
        print("[USB] 카메라 없음 - book 모드 비활성")
        DATA_LOG.event("USB_CAM", "카메라 없음")
        return
    # v10: 16:9 캡처 → APC850 110° 화각 전체 사용 (4:3은 센서 좌우가 잘림)
    cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(idx)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))   # USB2에서 720p/1080p 30fps용
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, USB_CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, USB_CAM_HEIGHT)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (real_w, real_h) != (USB_CAM_WIDTH, USB_CAM_HEIGHT):
        log("CAM", f"⚠️ USB 카메라 {USB_CAM_WIDTH}x{USB_CAM_HEIGHT} 미지원 → {real_w}x{real_h}로 동작")
    else:
        log("CAM", f"USB 카메라 /dev/video{idx} {real_w}x{real_h} (16:9)")
    DATA_LOG.event("USB_CAM", f"/dev/video{idx} {real_w}x{real_h}")
    while is_running and cap.isOpened():
        ret, frame = cap.read()
        if ret:
            usb_frame = frame  # v3.3: atomic reference 대입
            usb_frame_ts = time.time()
        else: time.sleep(0.05)
    cap.release()


def measure_time_offset(cmd_sock):
    """
    v3.3: RTT 기반 Jetson 시계 오프셋 측정 (NTP 의존 제거).
    PING <t1>  →  PONG <t1> <t2>
    Orin 응답 받은 시각 t3 → RTT = t3 - t1, offset = t2 - (t1 + RTT/2)
    Jetson 시각이 Orin보다 offset만큼 빠름.
    여러 번 측정 후 median 사용.
    """
    offsets = []
    rtts = []
    for i in range(RTT_MEASURE_COUNT):
        try:
            t1 = time.time()
            send_message(cmd_sock, f"PING {t1!r}".encode())
            resp_header = recv_exact(cmd_sock, 4)
            if not resp_header: break
            resp_len = struct.unpack("!I", resp_header)[0]
            resp = recv_exact(cmd_sock, resp_len)
            if not resp: break
            t3 = time.time()
            parts = resp.decode("utf-8", errors="ignore").split()
            if len(parts) >= 3 and parts[0].upper() == "PONG":
                try:
                    server_t = float(parts[2])
                    rtt = t3 - t1
                    offset = server_t - (t1 + rtt / 2.0)
                    offsets.append(offset)
                    rtts.append(rtt)
                    # 개별 RTT 샘플
                    DATA_LOG.write("net", kind="rtt_sample",
                                   rtt_ms=round(rtt * 1000, 2), offset_ms=round(offset * 1000, 2))
                except ValueError: pass
            time.sleep(0.05)
        except Exception as e:
            print(f"[RTT] 측정 중 에러: {e}")
            break
    if not offsets:
        print("[RTT] ⚠️ 오프셋 측정 실패 - offset=0 사용 (시각 비교 부정확 가능)")
        DATA_LOG.event("RTT", "측정 실패 → offset=0")
        return 0.0
    offsets.sort()
    median_offset = offsets[len(offsets) // 2]
    median_rtt = sorted(rtts)[len(rtts) // 2] if rtts else 0
    print(f"[RTT] 측정 완료: n={len(offsets)}, median offset={median_offset*1000:.1f}ms, "
          f"median RTT={median_rtt*1000:.1f}ms")
    # 최종 RTT/오프셋
    DATA_LOG.write("net", kind="rtt_median",
                   rtt_ms=round(median_rtt * 1000, 2), offset_ms=round(median_offset * 1000, 2))
    return median_offset


def cmd_thread():
    """
    v3.3: TCP cmd 채널 (구 eth_capture_thread의 cmd 부분).
    - 연결 후 RTT 측정 → jetson_time_offset 계산
    - START 송신 → 영상 수신 시작 시그널
    - 이후 keep-alive (영상은 별도 UDP)
    """
    global is_running, jetson_time_offset
    print(f"[CMD] {NANO_IP}:{CMD_PORT} 연결 시도")
    while is_running:
        cmd_sock = None
        try:
            cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            cmd_sock.settimeout(SOCKET_TIMEOUT_CMD)
            cmd_sock.connect((NANO_IP, CMD_PORT))
            print(f"[CMD] ✅ 연결 성공")
            DATA_LOG.event("CMD_CONNECT", f"{NANO_IP}:{CMD_PORT}")
            
            # v3.3: RTT 기반 시계 오프셋 측정
            jetson_time_offset = measure_time_offset(cmd_sock)
            
            send_message(cmd_sock, b"START")
            resp_header = recv_exact(cmd_sock, 4)
            if resp_header:
                resp_len = struct.unpack("!I", resp_header)[0]
                resp = recv_exact(cmd_sock, resp_len)
                if resp:
                    print(f"[CMD] START 응답: {resp.decode('utf-8', errors='ignore')}")
            
            # cmd 채널 유지 (영상은 별도 UDP로 수신)
            while is_running:
                time.sleep(5.0)
                # 주기적 STATUS로 연결 살아있는지 확인
                try:
                    send_message(cmd_sock, b"STATUS")
                    h = recv_exact(cmd_sock, 4)
                    if not h: break
                    l = struct.unpack("!I", h)[0]
                    recv_exact(cmd_sock, l)
                except Exception:
                    break
            DATA_LOG.event("CMD_LOST", "cmd 채널 끊김")
        except socket.timeout:
            print("[CMD] 연결 타임아웃")
        except Exception as e:
            print(f"[CMD] 에러: {e}, 3초 후 재시도")
        finally:
            if cmd_sock:
                try: cmd_sock.close()
                except: pass
        time.sleep(3)


def _frame_id_newer_or_equal(a, b, mask=0xFFFFFFFF):
    """v3.4: 32-bit wrap-around 안전한 sequence number 비교.
    
    a >= b 인지 판별. 두 수의 차이가 sequence space 절반(2^31) 안이면 정상 비교,
    아니면 wrap-around 케이스로 해석. b=-1이면 (초기 상태) 무조건 True.
    """
    if b < 0: return True
    diff = (a - b) & mask
    return diff < (mask >> 1) + 1  # diff < 2^31


def udp_video_receiver_thread():
    """
    v3.3: UDP 영상 수신 + 청크 재조립.
    v3.4: Out-of-Order 청크 처리 (multi-frame buffer + last_displayed_id 추적).
    
    설계:
    - chunk_buffer: dict[frame_id] = {chunk_idx: data}    (최대 MAX_PENDING_FRAMES개)
    - chunk_meta:   dict[frame_id] = (total, ts, first_seen)
    - last_displayed_id: 마지막으로 디코딩까지 성공한 frame_id
    - 도착한 frame_id가 last_displayed_id보다 과거 → 즉시 drop (OOO 잔여 청크)
    - 신 frame이고 buffer 가득 차면 가장 오래된 미완성 폐기
    - 조립 직전 다시 한 번 newer 체크 (조립 도중 더 신 frame이 완성됐을 수 있음)
    - 청크 모이지 않은 frame은 FRAME_BUF_TTL 후 GC (recvfrom timeout 분기에서)
    """
    global is_running, eth_frame, eth_frame_ts, eth_frame_id
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
    except Exception: pass
    if not bind_with_retry(sock, VIDEO_UDP_PORT, "영상(UDP)"):
        sock.close()
        return
    sock.settimeout(0.5)  # v3.4: GC 주기적 호출 위해 짧게
    print(f"[UDP-VIDEO] 포트 {VIDEO_UDP_PORT} bind 완료 (OOO-safe)")
    
    chunk_buffer = {}                # frame_id → {chunk_idx: data}
    chunk_meta = {}                  # frame_id → (total_chunks, ts, first_seen)
    last_displayed_id = -1
    
    MAX_PENDING_FRAMES = 5
    FRAME_BUF_TTL = 1.0              # 미완성 frame 폐기 임계 (초)
    GC_PERIOD = 0.5                  # v3.5: GC 검사 주기
    
    drop_count = 0          # OOO 또는 stale로 폐기된 frame
    recv_count = 0
    incomplete_count = 0    # 청크 누락으로 폐기
    last_log = time.time()
    last_gc = time.time()
    
    while is_running:
        # v3.5: GC를 매 loop iteration에서 검사 (timeout 분기 의존 제거)
        # 30FPS 안정 환경에서 socket.timeout이 안 떨어져도 미완성 frame이 무한히 쌓이지 않게.
        now = time.time()
        if now - last_gc > GC_PERIOD:
            expired = [fid for fid, m in chunk_meta.items() if now - m[2] > FRAME_BUF_TTL]
            for fid in expired:
                chunk_buffer.pop(fid, None)
                chunk_meta.pop(fid, None)
                incomplete_count += 1
            last_gc = now
        
        try:
            packet, _ = sock.recvfrom(UDP_RECV_BUFSIZE)
        except socket.timeout:
            # 영상이 아예 안 들어와도 5초 통계는 남김
            if time.time() - last_log > 5.0:
                DATA_LOG.write("net", kind="udp_video", ok=recv_count, drop=drop_count,
                               incomplete=incomplete_count, pending=len(chunk_buffer))
                recv_count = drop_count = incomplete_count = 0
                last_log = time.time()
            continue
        except OSError:
            time.sleep(0.5)
            continue
        
        if len(packet) < UDP_HEADER_SIZE:
            continue
        try:
            frame_id, chunk_idx, total_chunks, ts = struct.unpack(
                UDP_HEADER_FORMAT, packet[:UDP_HEADER_SIZE])
        except struct.error:
            continue
        chunk_data = packet[UDP_HEADER_SIZE:]
        
        # v3.4: 과거 frame의 OOO 잔여 청크는 즉시 drop
        if not _frame_id_newer_or_equal(frame_id, last_displayed_id):
            drop_count += 1
            continue
        
        # 새 frame이면 등록 (buffer 가득 차면 가장 오래된 미완성 폐기)
        if frame_id not in chunk_buffer:
            if len(chunk_buffer) >= MAX_PENDING_FRAMES:
                oldest = min(chunk_meta.items(), key=lambda kv: kv[1][2])[0]
                chunk_buffer.pop(oldest, None)
                chunk_meta.pop(oldest, None)
                incomplete_count += 1
            chunk_buffer[frame_id] = {}
            chunk_meta[frame_id] = (total_chunks, ts, time.time())
        
        chunk_buffer[frame_id][chunk_idx] = chunk_data
        
        # 완성 체크
        total = chunk_meta[frame_id][0]
        if len(chunk_buffer[frame_id]) >= total:
            try:
                payload = b"".join(chunk_buffer[frame_id][i] for i in range(total))
            except KeyError:
                chunk_buffer.pop(frame_id, None)
                chunk_meta.pop(frame_id, None)
                continue
            
            _, frame_ts, _ = chunk_meta[frame_id]
            chunk_buffer.pop(frame_id, None)
            chunk_meta.pop(frame_id, None)
            
            # v3.4: 조립 도중 더 신 frame이 먼저 완성됐을 수도 있음 - 재확인
            if not _frame_id_newer_or_equal(frame_id, last_displayed_id):
                drop_count += 1
                continue
            
            # 시계 오프셋 보정 stale 체크
            corrected_ts = frame_ts - jetson_time_offset
            age_ms = (time.time() - corrected_ts) * 1000.0
            if age_ms > STALE_FRAME_MS:
                drop_count += 1
                continue
            
            img = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                eth_frame = img
                eth_frame_ts = corrected_ts
                eth_frame_id = frame_id
                last_displayed_id = frame_id
                recv_count += 1
        
        # 통계 로그
        now = time.time()
        if now - last_log > 5.0:
            # 매 5초 통계 기록 (drop 여부와 무관하게)
            DATA_LOG.write("net", kind="udp_video", ok=recv_count, drop=drop_count,
                           incomplete=incomplete_count, pending=len(chunk_buffer))
            total_seen = recv_count + drop_count
            if total_seen > 0:
                drop_pct = 100.0 * drop_count / total_seen
                if drop_pct > 5.0 or incomplete_count > 5:
                    print(f"[UDP-VIDEO] ⚠️  최근 5s: ok={recv_count}, "
                          f"drop={drop_count}({drop_pct:.1f}%), incomplete={incomplete_count}, "
                          f"pending={len(chunk_buffer)}")
            recv_count = drop_count = incomplete_count = 0
            last_log = now


# ═══════════════════════════════════════════════════════
# Jetson 7바이트 패킷 수신 스레드
# ═══════════════════════════════════════════════════════

def steering_receiver_thread():
    """
    Jetson 5002 포트에서 7바이트 수신:
    v4.0: [4 float angle] [1 uint8 ROAD] [1 reserved] [1 reserved]
    """
    global is_running
    global latest_angle, latest_road, last_steer_update

    print(f"[STEER] {NANO_IP}:{STEERING_PORT} 7바이트 수신 대기")
    while is_running:
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(SOCKET_TIMEOUT_STEER)  # 3초 timeout
            sock.connect((NANO_IP, STEERING_PORT))
            print("[STEER] ✅ Jetson 연결")
            DATA_LOG.event("STEER_CONNECT", f"{NANO_IP}:{STEERING_PORT}")
            prev_rx = 0.0
            while is_running:
                pkt = recv_exact(sock, 7)
                if not pkt:
                    print("[STEER] 수신 실패 (타임아웃 또는 끊김) - 재연결")
                    DATA_LOG.event("STEER_LOST", "수신 실패/타임아웃")
                    break
                angle, road, _r1, _r2 = struct.unpack("!fBBB", pkt)
                rx_t = time.time()
                with steer_lock:
                    latest_angle = float(angle)
                    latest_road = int(road)
                    last_steer_update = rx_t
                # YOLO 각도 원본 기록
                DATA_LOG.write("steer", t=rx_t, angle=round(float(angle), 3), road=int(road),
                               dt=round(rx_t - prev_rx, 4) if prev_rx > 0 else "")
                prev_rx = rx_t
        except socket.timeout:
            print("[STEER] 연결 타임아웃 - 재시도")
        except Exception as e:
            print(f"[STEER] 에러: {e}, 3초 후 재시도")
            time.sleep(3)
        finally:
            if sock:
                try: sock.close()
                except: pass


# ═══════════════════════════════════════════════════════
#  CAN 통합 송신 스레드
# ═══════════════════════════════════════════════════════

def can_sender_thread():
    """
    0x103 (Drive): [PID_DRIVE, status_flag, speed, final_stop, 0, 0, 0, 0]  매 100ms
    0x104 (Serv):  [PID_BOOK,  book_stat,   0, 0, 0, 0, 0, 0]                매 500ms

    final_stop = (Jetson stop_flag) OR (VLM risk_level == 2)
    """
    global is_running
    last_drive = 0.0
    prev_log = None

    while is_running:
        now = time.time()

        # ── 주행+서비스 채널 (0x103) —
        #    STM은 0x103만 받음(필터). 주행(VS_*)·도어(door_cmd)를 한 메시지에 통합.
        if now - last_drive >= CAN_DRIVE_PERIOD:
            with steer_lock:
                angle = latest_angle
                road_j = latest_road        # Jetson이 계산한 ROAD (0/1/2/3)
                age = now - last_steer_update if last_steer_update > 0 else 999.0
            road_j_raw = road_j   # 서보 게이트 적용 전 원본

            # 서보 틸팅 게이트: 타이머가 아니라 서보 실제 완료로 출발 결정
            # - busy(틸팅 중): ROAD=1 강제 → 차 정지 유지 (Jetson이 2를 보내도 무시)
            # - done(틸팅 완료) & 아직 횡단1: ROAD=2로 → 출발 신호
            if servo_state == 'busy':
                road_j = ROAD_CROSSWALK_1
            elif servo_state == 'done' and road_j == ROAD_CROSSWALK_1:
                road_j = ROAD_CROSSWALK_2
            with risk_lock: rl = risk_level

            # ── VLM 정지 여부 ──
            # risk_level=0은 VLM 추론 끊김(페일세이프)·시작 직후뿐. 장애물 감지로는 0이 되지 않음.
            vlm_pedestrian = (int(rl) == 0)

            # ── D[1] ROAD 최종 결정 ──
            # 기본은 Jetson ROAD 그대로. 단:
            #  - 통신 단절 → 0 (보행자 취급, 정지)
            #  - VLM 추론 끊김 → 0 (정지)
            if age > STEERING_TIMEOUT_SEC:
                road_val = ROAD_PEDESTRIAN   # 통신 끊김 → 안전 정지
            elif vlm_pedestrian:
                road_val = ROAD_PEDESTRIAN   # VLM 추론 끊김 → 0 (정지)
            else:
                road_val = max(0, min(3, int(road_j)))

            # ── D[2] SPEED 결정 — min(우선순위, 낮은 값이 우선) ──
            # v4.1: 여러 출처의 속도 레벨 중 가장 제약적인(낮은) 값 채택
            # VLM:      사람 → 0, 안전 → 2
            # 횡단보도: 횡단1(틸팅) → 0, 그 외(횡단2 포함) → 2
            # 커브(조향각) 감속 없음 → 주행 중에는 항상 50
            if age > STEERING_TIMEOUT_SEC:
                speed_val = SPEED_STOP       # 통신 단절 → 정지
            else:
                # VLM 속도 레벨 (risk_level 그대로, 0~2)
                vlm_speed = max(0, min(2, int(rl)))
                if road_j == ROAD_CROSSWALK_1:
                    cw_speed = SPEED_STOP    # 틸팅 중 정지
                else:
                    cw_speed = SPEED_MID
                # 최종 = 가장 낮은 값
                speed_val = min(vlm_speed, cw_speed)

            # 보행자/단절이면 SPEED도 0 보장 (ROAD=0과 함께 이중 안전)
            if road_val == ROAD_PEDESTRIAN:
                speed_val = SPEED_STOP

            # route_runner heading 오차 비상정지 → 무조건 속도 0
            if emergency_stop:
            	pass
                #speed_val = SPEED_STOP

            # ── D[3-4] Target Ang (INT16 little-endian, scale x10) ──
            try:
                angle_clipped = max(-180.0, min(180.0, float(angle)))
                angle_x10 = int(round(angle_clipped * 10))
                angle_x10 = max(-1800, min(1800, angle_x10))
            except (ValueError, TypeError):
                angle_clipped = 0.0
                angle_x10 = 0
            angle_unsigned = angle_x10 & 0xFFFF
            angle_low  = angle_unsigned & 0xFF
            angle_high = (angle_unsigned >> 8) & 0xFF

            # ── STM 형식 매핑 ──
            # D[1] = ROAD 그대로 (STM VS_*와 숫자 일치):
            #   0(보행자)=VS_NONE→정지 / 1(횡단1)=VS_STOP→정지
            #   2(횡단2)=VS_SPEED_25→25 / 3(일반)=VS_SPEED_VAR→D[2]로 25·50
            # 서비스 정차일 때만 D[1]=VS_SERVICE(4) + D[5]=door_cmd
            # D[2] = speed_val 그대로 (0=정지/1=서행25/2=중속50)
            with service_lock:
                svc = service_mode
                dcmd = door_cmd
            if svc:
                d1_state = VS_SERVICE        # 4: 서비스 정차 (도어 개폐 허용)
                d2_level = 0                 # 속도 0
                d5_door  = dcmd              # 0/1/2
            else:
                # STM은 D[1]=2(VS_SPEED_25)면 D[2]와 무관하게 25로 고정 → 횡단2도 VS_SPEED_VAR로 보내 50 적용
                d1_state = VS_SPEED_VAR if road_val == ROAD_CROSSWALK_2 else road_val
                d2_level = speed_val         # 0/1/2 (STM: 0=정지,1=25,2=50)
                d5_door  = DOOR_CMD_NONE

            # ── 송신 (0x103 단일: 주행+도어 통합) ──
            can_ok = "sim"   # CAN 없음(시뮬레이션)
            if can_bus is not None:
                try:
                    can_bus.send(can.Message(
                        arbitration_id=CAN_ID_DRIVE,
                        data=[PID_DRIVE,           # D[0] PID = 0x20
                              d1_state,            # D[1] 차량상태 VS_* (1/3/4)
                              d2_level,            # D[2] 속도단계 (0/1/2)
                              angle_low,           # D[3] 각도 LOW (STM 미사용, 향후 조향)
                              angle_high,          # D[4] 각도 HIGH
                              d5_door,             # D[5] 도어 명령 (0/1/2)
                              0,                   # D[6] reserved
                              0],                  # D[7] reserved
                        is_extended_id=False))
                    can_ok = 1
                except can.CanError:
                    can_ok = 0

            # ── 정지/주행 사유 ──
            stm_spd = (0 if d1_state in (VS_STOP, VS_SERVICE) or d2_level == 0
                       else (25 if d2_level == 1 else 50))
            if age > STEERING_TIMEOUT_SEC:   cause = "조향수신끊김"
            elif emergency_stop:             cause = "estop"
            elif svc:                        cause = "서비스정차"
            elif vlm_pedestrian:              cause = "VLM추론중단"
            elif road_j == ROAD_CROSSWALK_1: cause = "횡단1(틸팅중)"
            elif road_j == ROAD_CROSSWALK_2: cause = "횡단2"
            else:                            cause = "정상주행"

            # drive.csv — 최종 제어 출력 + 판단 근거 (10Hz)
            with gps_lock:
                g = gps_latest
            rs = route_snap
            with mode_lock: m_now = vlm_mode
            with source_lock: src_now = active_source
            DATA_LOG.write(
                "drive", t=now,
                yolo_angle=round(float(angle), 3), road_jetson=road_j_raw, road_used=road_j,
                servo_state=servo_state, steer_age=round(age, 3) if age < 999 else "",
                risk_level=rl, vlm_mode=m_now, src=src_now,
                estop=int(bool(emergency_stop)), service=int(bool(svc)), door_cmd=dcmd,
                d1=d1_state, d2=d2_level, d5=d5_door, angle_x10=angle_x10,
                stm_spd=stm_spd, cause=cause, can_ok=can_ok,
                gps_lat=g.get("lat"), gps_lon=g.get("lon"), gps_valid=int(bool(g.get("valid"))),
                route_state=rs.get("state", ""), route_idx=rs.get("idx", ""),
                route_dev=rs.get("dev", ""), heading_err=rs.get("heading_err", ""),
            )

            log_key = (d1_state, d2_level, d5_door, angle_x10)
            if log_key != prev_log:
                vs_name = {1: 'STOP', 3: 'DRIVE', 4: 'SERVICE'}.get(d1_state, str(d1_state))
                door_name = {0: '-', 1: 'OPEN', 2: 'CLOSE'}.get(d5_door, '?')
                icon = "🛑" if stm_spd == 0 else ("⚠️" if stm_spd == 25 else "➡️")
                # 필드 폭 고정: VS명 7칸 / 속도 2칸 / 도어 5칸 / 각도 6칸 → 값이 바뀌어도 줄마다 열이 맞음
                log("CAN", f"{icon} VS={d1_state}({vs_name:<7}) spd={stm_spd:>2} "
                           f"door={door_name:<5} ang={angle_clipped:+6.1f}° (사유: {cause})")
                prev_log = log_key
            last_drive = now

        time.sleep(0.005)


def call_ollama_http(system_prompt, user_prompt, image_bytes,
                     model=OLLAMA_MODEL, timeout=INFERENCE_TIMEOUT):
    """
    v3.4: ollama 직접 HTTP 호출 + 강제 timeout.
    
    ollama 공식 클라이언트는 내부 timeout이 명확하지 않아 데몬 hang 시 영구 멈춤.
    requests로 직접 호출하면 timeout=N 강제 가능. 초과 시 None 반환 → 호출측 페일세이프.
    
    반환: 모델 응답 텍스트 (성공) 또는 None (timeout/에러)
    """
    image_b64 = base64.b64encode(image_bytes).decode('ascii')
    payload = {
        "model": model,
        "messages": [
            {"role": "system", "content": system_prompt},
            {"role": "user",   "content": user_prompt, "images": [image_b64]}
        ],
        "stream": False,
        "options": {"temperature": 0.0, "num_predict": 150}
    }
    try:
        r = requests.post(OLLAMA_URL, json=payload, timeout=timeout)
        r.raise_for_status()
        return r.json().get('message', {}).get('content', '')
    except requests.exceptions.Timeout:
        return None
    except Exception as e:
        log("VLM", f"⚠️ ollama 연결 에러: {e}")
        return None


# ═══════════════════════════════════════════════════════
#  AI 추론 스레드 (안정화)
# ═══════════════════════════════════════════════════════

_safety_prev_state = None   # None/True(감지)/False(해소) — 바뀔 때만 로그


def _log_safety_transition(obstacle):
    """장애물(사람/차) 감지 상태가 바뀔 때만 1줄. 감지돼도 정지하지 않음."""
    global _safety_prev_state
    if obstacle == _safety_prev_state:
        return
    if obstacle:
        log("SAFETY", "🚶 장애물 감지 (정지 안 함)")
        DATA_LOG.event("VLM_DETECT", "장애물 감지, 정지 비활성")
    else:
        log("SAFETY", "✅ 장애물 해소")
        DATA_LOG.event("VLM_CLEAR", "장애물 해소")
    _safety_prev_state = obstacle


def _vlm_write(base_row, status, **kw):
    """vlm.csv 한 줄 기록 (base_row + 결과)."""
    if base_row is None:
        return
    row = dict(base_row)
    row["status"] = status
    row.update(kw)
    row["t"] = time.time()
    DATA_LOG.write("vlm", **row)


def ai_analysis_thread():
    """
    v3.5: lock 점유 시간 최소화.
    - 락 안에선 (1) frame 캡처 (2) ollama_http 호출 만 수행
    - sleep, print, 결과 후처리, 모드 변경 감지는 모두 락 밖
    - 결과를 로컬 변수에 담아 락 풀린 후 분기 처리
    """
    global is_running
    global book_stat, risk_level, detect_counter, miss_counter, last_inference_success, book_present_state, book_transition_count

    log("VLM", "추론 스레드 시작")
    last_analysis_time = 0.0
    vlm_seq = 0

    while is_running:
        now = time.time()
        if now - last_analysis_time < ANALYSIS_INTERVAL_MIN:
            time.sleep(0.05)
            continue

        # ── 락 안: frame 캡처 + 추론만 (최소 점유) ──
        raw_text = None
        inference_time = 0.0
        mode_at_call = None
        skip_reason = None      # 'no_frame' | 'exception' | None
        exception_msg = None
        jpg_bytes = None            # VLM 입력 이미지
        frame_ts_at_call = 0.0      # 입력 프레임 촬영 시각
        t_call_start = time.time()  # 추론 시작 시각

        with inference_lock:
            try:
                with mode_lock: mode_at_call = vlm_mode
                config = MODE_CONFIG[mode_at_call]
                prompt = PROMPTS[mode_at_call]

                if config['source'] == 'usb':
                    f = usb_frame    # atomic reference
                    frame_ts_at_call = usb_frame_ts
                else:
                    f = eth_frame
                    frame_ts_at_call = eth_frame_ts
                frame_copy = None if f is None else f.copy()

                if frame_copy is None:
                    skip_reason = 'no_frame'
                else:
                    roi_frame = get_roi_frame(frame_copy)
                    frame_resized = cv2.resize(roi_frame, vlm_input_size(roi_frame))
                    _, buffer = cv2.imencode('.jpg', frame_resized,
                                             [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                    jpg_bytes = buffer.tobytes()
                    t_call_start = time.time()
                    t0 = time.time()
                    # v3.4: ollama 라이브러리 → requests HTTP 호출 (timeout 강제)
                    raw_text = call_ollama_http(
                        prompt['system'], prompt['user'], jpg_bytes)
                    inference_time = time.time() - t0
            except Exception as e:
                skip_reason = 'exception'
                exception_msg = str(e)

        # ─── sleep/print/상태 갱신 ───

        if skip_reason == 'no_frame':
            last_analysis_time = time.time()
            time.sleep(0.1)
            continue

        vlm_row = None
        if mode_at_call in MODE_CONFIG:
            vlm_seq += 1
            img_rel = ""
            if jpg_bytes is not None:
                img_rel = DATA_LOG.save_bytes(
                    "vlm_inputs", f"vlm_{vlm_seq:06d}_{mode_at_call}.jpg", jpg_bytes)
            with risk_lock: rb = risk_level
            vlm_row = dict(
                t_start=t_call_start, seq=vlm_seq, mode=mode_at_call,
                src=MODE_CONFIG[mode_at_call]['source'],
                frame_age_ms=(round((t_call_start - frame_ts_at_call) * 1000, 1)
                              if frame_ts_at_call > 0 else ""),
                infer_s=round(inference_time, 3),
                confirm=MODE_CONFIG[mode_at_call]['confirm_count'],
                risk_before=rb, img=img_rel,
            )

        # 예외
        if skip_reason == 'exception':
            log("VLM", f"⚠️ 추론 에러: {exception_msg}")
            _vlm_write(vlm_row, "exception", raw_text=_clean_text(exception_msg))
            time.sleep(1.0)
            continue

        # timeout 또는 ollama HTTP 에러 (지속되면 risk_fallback_thread가 [VLM] 중단으로 보고)
        if raw_text is None:
            _vlm_write(vlm_row, "timeout")
            # last_analysis_time 갱신 안 함 → risk_fallback_thread가 정지 결정
            time.sleep(0.5)
            continue

        raw_text = str(raw_text).strip().lower()

        # 응답 부족
        if len(raw_text) < MIN_RESPONSE_LEN:
            _vlm_write(vlm_row, "short", raw_text=_clean_text(raw_text))
            last_analysis_time = time.time()
            continue

        # 추론 도중 모드가 바뀌었으면 결과 폐기 (stale)
        with mode_lock: current_mode = vlm_mode
        if current_mode != mode_at_call:
            _vlm_write(vlm_row, "stale", raw_text=_clean_text(raw_text))
            last_analysis_time = time.time()
            continue

        config = MODE_CONFIG[mode_at_call]
        confirm = config['confirm_count']

        is_negative = any(nk in raw_text for nk in NEGATIVE_KEYWORDS)
        starts_no   = raw_text.startswith('no')
        starts_yes  = raw_text.startswith('yes')

        if starts_no or is_negative:
            detected = False
        elif starts_yes:
            detected = True
        else:
            # 애매한 응답 (yes/no로 시작 안 함) - 이전 상태 유지, 다음 추론에서 자연 복구
            _vlm_write(vlm_row, "ambiguous", raw_text=_clean_text(raw_text))
            last_analysis_time = time.time()
            continue

        if detected:
            detect_counter += 1
            miss_counter = 0
        else:
            miss_counter += 1
            detect_counter = 0

        if mode_at_call == 'drive_normal':
            # 연속 confirm회 감지해야 사람 확정 (중간에 1회라도 no면 위 detect_counter=0)
            # 미감지는 1회로 즉시 주행 복귀 → 오판 정지 최소화
            detect_confirmed = detect_counter >= confirm
            miss_confirmed   = miss_counter >= 1
        else:
            detect_confirmed = detect_counter >= confirm
            miss_confirmed   = miss_counter >= confirm

        if mode_at_call == 'book':
            with book_lock:
                if detect_confirmed: book_stat = 1
                elif miss_confirmed: book_stat = 0
                cur_present = (book_stat == 1)
            # 대출/반납 판정 (전환 디바운스로 오감지 방지)
            if book_present_state is None:
                book_present_state = cur_present   # 첫 상태 (이벤트 아님)
                book_transition_count = 0
            elif cur_present != book_present_state:
                book_transition_count += 1
                if book_transition_count >= BOOK_TRANSITION_CONFIRM:
                    if book_present_state and not cur_present:
                        handle_book_event("CHECKOUT")   # 있음→없음 = 대출
                    else:
                        handle_book_event("RETURN")     # 없음→있음 = 반납
                    book_present_state = cur_present
                    book_transition_count = 0
            else:
                book_transition_count = 0   # 같은 상태 유지 → 후보 리셋
        elif mode_at_call in ('drive_normal', 'drive_crosswalk'):
            # 장애물(사람/차) 감지로는 정지하지 않음 — 감지는 로그만 남김.
            # 추론이 정상 완료됐으므로 risk=2. risk=0은 risk_fallback_thread(추론 끊김)만 설정.
            with risk_lock:
                risk_level = 2
            if detect_confirmed:
                _log_safety_transition(True)
            elif miss_confirmed:
                _log_safety_transition(False)

        # v3.6: 정상 추론 완료 시 무조건 갱신 (confirm 못 채워도)
        # 페일세이프는 "추론 자체가 안 됨"을 감지하는 거라, risk 변경 여부와 무관해야 함
        last_inference_success = time.time()

        # 정상 추론 기록
        with risk_lock: ra = risk_level
        _vlm_write(vlm_row, "ok", raw_text=_clean_text(raw_text), detected=int(detected),
                   detect_cnt=detect_counter, miss_cnt=miss_counter,
                   risk_after=ra, book_stat=book_stat)

        # 동적 interval: 추론이 오래 걸렸으면 즉시, 짧았으면 약간 대기
        last_analysis_time = time.time()
        if inference_time < ANALYSIS_INTERVAL_MAX:
            time.sleep(max(0, ANALYSIS_INTERVAL_MIN - 0.05))


def risk_fallback_thread():
    """
    v3.1: VLM 타임아웃 페일세이프 (Fail-safe = Fail to STOP).
    v3.6: last_risk_update → last_inference_success 의미 명확화.
             confirm 못 채운 정상 추론에도 갱신되어, book 모드(confirm=2)에서
             의도치 않은 페일세이프 정지 발동되던 잠재 버그 해결.
    
    설계 포인트:
    - 시스템 시작 후 VLM_STARTUP_GRACE(15초)는 모델 로딩/첫 추론 시간 확보 → 페일세이프 비활성
    - 그 이후엔 last_inference_success에서 VLM_TIMEOUT_FALLBACK(3초) 경과 시 발동
    - fallback_active 플래그 별도 관리 (페일세이프 자가참조 방지)
    - AI thread가 정상 응답하면 다음 사이클에서 risk_level이 자연히 덮어써짐
    """
    global is_running, risk_level
    SYSTEM_START = time.time()
    fallback_active = False
    
    while is_running:
        time.sleep(1.0)
        now = time.time()
        elapsed_since_start = now - SYSTEM_START
        
        # ── 시작 직후 grace period ──
        if last_inference_success == 0:
            # 아직 첫 추론도 못 함
            if elapsed_since_start > VLM_STARTUP_GRACE and not fallback_active:
                with risk_lock: risk_level = 0   # v4.1: 0=정지
                fallback_active = True
                log("VLM", f"⚠️ 시작 후 {elapsed_since_start:.0f}초간 추론 연결 안 됨 → 정지")
                DATA_LOG.event("VLM_FALLBACK", f"startup {elapsed_since_start:.0f}s 추론 없음")
            continue
        
        # ── 마지막 정상 추론으로부터 경과시간 ──
        age = now - last_inference_success
        
        if age > VLM_TIMEOUT_FALLBACK and not fallback_active:
            with risk_lock:
                risk_level = 0   # v4.1: 추론 끊김 → 정지 (0)
            fallback_active = True
            log("VLM", f"⚠️ 추론 중단({age:.1f}초) → 페일세이프 정지")
            DATA_LOG.event("VLM_FALLBACK", f"추론 중단 {age:.1f}s")
        elif age <= VLM_TIMEOUT_FALLBACK and fallback_active:
            # 추론 복귀: 플래그만 해제 (실제 risk_level은 다음 AI 사이클이 덮어씀)
            fallback_active = False
            log("VLM", "✅ 추론 연결 복귀")
            DATA_LOG.event("VLM_RECOVER", "추론 연결 복귀")


# ═══════════════════════════════════════════════════════
#  v6: 카메라 프레임 저장 스레드 (라벨링/정답값 생성용)
# ═══════════════════════════════════════════════════════
def frame_logger_thread():
    """LOG_FRAME_FPS 주기로 주행(ETH) 프레임 저장. 도서 카메라(USB)는 book 모드일 때만.
    frames.csv에 저장 순간의 YOLO 각도·ROAD·GPS를 같이 남겨 각도 정답 라벨링과 바로 짝지음."""
    if not DATA_LOG.enabled or LOG_FRAME_FPS <= 0:
        return
    period = 1.0 / LOG_FRAME_FPS
    last_obj = {"eth": None, "usb": None}
    while is_running:
        time.sleep(period)
        with steer_lock:
            ang = latest_angle
            road = latest_road
        with risk_lock: rl = risk_level
        with mode_lock: m = vlm_mode
        with source_lock: src_now = active_source
        with gps_lock: g = gps_latest
        now = time.time()

        candidates = [("eth", eth_frame, eth_frame_ts, eth_frame_id)]
        if src_now == "usb":
            candidates.append(("usb", usb_frame, usb_frame_ts, ""))
        for src, f, fts, fid in candidates:
            if f is None or f is last_obj[src]:
                continue   # 새 프레임이 없으면(영상 끊김) 중복 저장 안 함
            last_obj[src] = f
            DATA_LOG.save_frame(
                src, f, frame_id=fid,
                frame_age_ms=round((now - fts) * 1000, 1) if fts > 0 else "",
                yolo_angle=round(float(ang), 3), road=road, risk_level=rl, vlm_mode=m,
                gps_lat=g.get("lat"), gps_lon=g.get("lon"), gps_valid=int(bool(g.get("valid"))),
            )


# ═══════════════════════════════════════════════════════
#  메인
# ═══════════════════════════════════════════════════════

# ═══════════════════════════════════════════════════════
#  서보 제어 (Orin) — 횡단1(ROAD=1) 받으면 틸팅 스캔
# ═══════════════════════════════════════════════════════
class ServoController:
    """servo_test 와 동일한 Jetson.GPIO SW PWM 방식 (Orin에서 검증됨)."""
    def __init__(self, pin=SERVO_PIN, freq=SERVO_FREQ):
        self.ok = False
        self.pin = pin
        try:
            import Jetson.GPIO as GPIO
            self.GPIO = GPIO
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BOARD)
            GPIO.setup(pin, GPIO.OUT)
            self.pwm = GPIO.PWM(pin, freq)
            self.pwm.start(0)
            self.ok = True
            print(f"[SERVO] 초기화 OK (핀 {pin}, {freq}Hz)")
        except Exception as e:
            print(f"[SERVO] 초기화 실패 → 서보 비활성: {e}")

    def _duty(self, angle):
        angle = max(0, min(180, angle))
        return SERVO_DUTY_MIN + (angle / 180.0) * (SERVO_DUTY_MAX - SERVO_DUTY_MIN)

    def set_angle(self, angle):
        if self.ok:
            self.pwm.ChangeDutyCycle(self._duty(angle))

    def release(self):
        """PWM 신호 끔 → 서보 힘 풀림 (가열 방지)."""
        if self.ok:
            self.pwm.ChangeDutyCycle(0)

    def cleanup(self):
        if self.ok:
            try:
                self.pwm.stop(); self.GPIO.cleanup()
            except Exception:
                pass


def servo_thread():
    """
    road_jetson(latest_road) 모니터링.
    ROAD=1(횡단1, 틸팅) 진입 시 서보 좌→우→중앙 스캔.
    틸팅 중에는 servo_state='busy'(→정지 유지), 완료하면 'done'(→출발 신호).
    타이머가 아니라 서보 실제 완료로 출발을 결정 → 틸팅 끝날 때까지 확실히 정지.
    """
    global servo_state
    if not SERVO_ENABLE:
        print("[SERVO] SERVO_ENABLE=False → 서보 스레드 종료")
        return
    servo = ServoController()
    if not servo.ok:
        DATA_LOG.event("SERVO", "초기화 실패 → 비활성")
        return

    # 시작 시 중앙 정렬 후 신호 끔
    servo.set_angle(SERVO_SCAN_CENTER)
    time.sleep(0.5)
    servo.release()

    scanned = False   # 현재 횡단보도에 대해 이미 틸팅했는지
    while is_running:
        road = latest_road
        if road == ROAD_CROSSWALK_1 and not scanned:
            # ── 틸팅 스캔: 좌 → 우 → 중앙 (이 동안 servo_state='busy' → 정지 게이트) ──
            servo_state = 'busy'
            print("[SERVO] 횡단1(ROAD=1) 감지 → 틸팅 시작 (정지 유지)")
            DATA_LOG.event("SERVO_BUSY", "횡단1 → 틸팅 시작")
            servo.set_angle(SERVO_SCAN_LEFT);   print("[SERVO] 좌측 확인");  time.sleep(SERVO_SCAN_HOLD)
            servo.set_angle(SERVO_SCAN_RIGHT);  print("[SERVO] 우측 확인");  time.sleep(SERVO_SCAN_HOLD)
            servo.set_angle(SERVO_SCAN_CENTER); print("[SERVO] 중앙 복귀");  time.sleep(SERVO_CENTER_HOLD)
            servo.release()   # 신호 끔 (가열 방지)
            scanned = True
            servo_state = 'done'   # 틸팅 완료 → 출발 신호
            print("[SERVO] 틸팅 완료 → 출발 신호(ROAD=2)")
            DATA_LOG.event("SERVO_DONE", "틸팅 완료 → 출발")
        elif road != ROAD_CROSSWALK_1:
            # 횡단보도 벗어남 → 다음 횡단보도 대비 리셋
            if scanned:
                scanned = False
            servo_state = 'idle'   # 게이트 리셋
        time.sleep(0.1)

    servo.cleanup()


# ═══════════════════════════════════════════════════════
#  v5: 관리자 수동 도어 (웹 /door/open, /door/close)
# ═══════════════════════════════════════════════════════
MANUAL_DOOR_HOLD_SEC = 27.0   # STM ACT_OPEN(10s)+ACT_CLOSE(15s)+여유 → 닫힘 완료 전 주행 재개 방지
manual_service = False        # 수동 개폐 때문에 서비스 정차에 들어갔는지


def manual_door(action):
    global service_mode, door_cmd, manual_service
    if action not in ("open", "close"):
        return False
    with service_lock:
        if action == "open":
            if not service_mode:
                manual_service = True
                service_mode = True          # D[1]=4 → 속도 0 + 개폐 허용
            door_cmd = DOOR_CMD_OPEN
        else:
            door_cmd = DOOR_CMD_CLOSE
    if action == "close" and manual_service:
        threading.Thread(target=_release_manual_service, daemon=True).start()
    log("WEB", f"관리자 수동 {action.upper()} 수신")
    DATA_LOG.event("DOOR_MANUAL", action.upper())
    return True


def _release_manual_service():
    """수동으로 들어간 서비스 정차만 해제 (도착 후 정차는 유지)."""
    global service_mode, door_cmd, manual_service
    time.sleep(MANUAL_DOOR_HOLD_SEC)
    with service_lock:
        if manual_service and door_cmd == DOOR_CMD_CLOSE:   # 그 사이 다시 열었으면 유지
            service_mode = False
            door_cmd = DOOR_CMD_NONE
            manual_service = False
            log("WEB", "수동 닫힘 완료 → 서비스 정차 해제")
            DATA_LOG.event("DOOR_MANUAL", "수동 서비스 정차 해제")


# ═══════════════════════════════════════════════════════
# 최종 도착 신호 수신 (Jetson route_runner → book 모드)
# ═══════════════════════════════════════════════════════
def arrival_receiver_thread():
    """
    Jetson route_runner / 웹 서비스가 보내는 UDP 신호 수신.
       'START'   → 출발 (정지 해제) — 웹 /start 시 route_runner가 전송.
       'ARRIVED' → 도착: book 모드(USB) + 서비스 정차(VS_SERVICE).
       'OPEN'    → 프린터 출력 시 도어 열기 (door_cmd=1).
       'CLOSE'   → 도어 닫기 (door_cmd=2).
       'RESET'   → 주행 모드 복귀 + 도어 닫힘 + 정지 해제.
       'STOP'    → 비상 정지 (heading 오차/경로 이탈) → CAN 속도 0.
       'RESUME'  → 비상 정지 해제 → 주행 속도 복귀.
    """
    global emergency_stop, service_mode, door_cmd, manual_service
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if not bind_with_retry(sock, ARRIVAL_PORT, "신호수신(UDP)"):
        sock.close()
        return
    sock.settimeout(1.0)
    log("WEB", f"신호 수신 대기 (UDP :{ARRIVAL_PORT})")
    while is_running:
        try:
            data, addr = sock.recvfrom(64)
        except socket.timeout:
            continue
        except Exception:
            continue
        msg = data.decode('utf-8', errors='ignore').strip().upper()
        if msg == "START":
            if emergency_stop:
                log("WEB", f"START 수신({addr[0]}) → 주행 시작")
                DATA_LOG.event("SIG_START", addr[0])
            emergency_stop = False
        elif msg == "ARRIVED":
            log("WEB", f"ARRIVED 수신({addr[0]}) → 서비스 정차")
            DATA_LOG.event("SIG_ARRIVED", addr[0])
            # 카메라 전환은 영수증(OPEN) 시점에 — 정지하는 동안 전방 안전 감지 유지
            with service_lock:
                service_mode = True       # VS_SERVICE (정차)
                door_cmd = DOOR_CMD_NONE  # 아직 닫힘 (프린터 출력 시 OPEN)
                manual_service = False    # v5: 도착 정차는 수동 해제 대상 아님
        elif msg == "OPEN":
            with service_lock:
                service_mode = True       # v7: ARRIVED 못 받았어도 영수증 시점에 서비스 정차 보장 (STM 인터록)
                manual_service = False    # v7: 서비스 흐름 정차 → 수동 해제 대상 아님
                door_cmd = DOOR_CMD_OPEN  # 프린터 출력 → 도어 열기
            apply_mode_change('book')     # 영수증 시점에 카메라 전환(book/USB)
            log("WEB", f"OPEN 수신({addr[0]}) → 도어 열기")
            DATA_LOG.event("SIG_OPEN", addr[0])
        elif msg == "CLOSE":
            with service_lock:
                door_cmd = DOOR_CMD_CLOSE
            log("WEB", f"CLOSE 수신({addr[0]}) → 도어 닫기")
            DATA_LOG.event("SIG_CLOSE", addr[0])
        elif msg == "RESET":
            log("WEB", f"RESET 수신({addr[0]}) → 주행 모드 복귀")
            DATA_LOG.event("SIG_RESET", addr[0])
            apply_mode_change('drive_normal')
            with service_lock:
                service_mode = False
                door_cmd = DOOR_CMD_CLOSE  # 복귀 전 도어 닫힘 보장
                manual_service = False
            emergency_stop = False
        elif msg == "STOP":
            if not emergency_stop:
                log("WEB", f"STOP 수신({addr[0]}) → 비상 정지")
                DATA_LOG.event("SIG_STOP", addr[0])
            emergency_stop = True
        elif msg == "RESUME":
            if emergency_stop:
                log("WEB", f"RESUME 수신({addr[0]}) → 비상 정지 해제")
                DATA_LOG.event("SIG_RESUME", addr[0])
            emergency_stop = False
    sock.close()

# ============================================================
# Default Config
# ============================================================

OUTBOUND_PATH_CSV = "outbound_waypoints_enu_0p5m.csv"
RETURN_PATH_CSV = "return_waypoints_enu_0p5m.csv"

OUTBOUND_TRIGGER_CSV = "outbound_trigger_map.csv"
RETURN_TRIGGER_CSV = "return_trigger_map.csv"

CROSSWALK_CSV = "crosswalks.csv"

NORMAL_SPEED = 1.0
ROUGH_SPEED = 0.6
CROSSWALK_APPROACH_SPEED = 0.30
CROSSWALK_CRUISE_SPEED = 0.25
ROAD_ENTRY_SPEED = 0.20
ARRIVAL_SPEED = 0.20
STOP_SPEED = 0.0

CROSSWALK_MAX_TIME = 4.0
ROAD_ENTRY_MAX_TIME = 5.0
STOP_HOLD_TIME = 1.0

LOOP_HZ = 20.0

USE_GPS_FOR_ROUTE_INDEX = True

CROSSWALK_ROUTE_LOOKAHEAD_M = 20.0
CROSSWALK_ROUTE_BACK_MARGIN_M = 3.0

DEBUG_PRINT_PERIOD = 1.0

ARRIVAL_DISTANCE_M = 1.0

VIA_DETECTION_RADIUS_M = 3.5
VIA_LOG_ONCE = True

VIA_LAT = 35.8910832
VIA_LON = 128.6132517


# ============================================================
# Orin 통신 설정 (최종 도착 → 책 모드 전환)
# ============================================================
# Jetson Nano = 192.168.100.2 (vlm_unified의 NANO_IP).
# Orin Nano는 그와 다른 IP. 환경에 맞게 수정하거나 --orin-ip로 지정.
ORIN_IP = "192.168.100.1"
ARRIVAL_PORT = 5003           # vlm_unified의 ARRIVAL_PORT와 반드시 일치
ARRIVAL_MSG = "ARRIVED"       # 최종 도착 → book 모드
RESET_MSG = "RESET"           # (옵션) 다음 미션 출발 → 주행 모드 복귀
ARRIVAL_SEND_COUNT = 5        # UDP 유실 대비 반복 전송 횟수
ARRIVAL_SEND_INTERVAL = 0.1   # 반복 전송 간격(초)

# ============================================================
# 웹 명령 수신 (출발 / 대출·반납 완료) — 웹은 다른 팀이 제작
# ============================================================
# 웹(백엔드)이 아래 HTTP 엔드포인트로 요청을 보내면 route_runner가 받는다.
#   GET/POST  /start     → 도서관 출발 (모터 정지 → 주행 시작)
#   GET/POST  /complete  → 대출/반납 완료 (책 모드 → 카메라 주행 복귀)
#   GET/POST  /status    → 생존 확인
#   GET    /mark/<cp|ped|clear|int> → 실험용 수동 마커 기록
WEB_CMD_PORT = 8080


# ============================================================
# IMU Config
# ============================================================

IMU_PORT = "/dev/ttyUSB0"
IMU_BAUDRATE = 115200
IMU_SLAVE_ID = 0x50
IMU_RPY_ADDR = 0x3D
IMU_TIMEOUT = 0.05

HEADING_WARN_DEG = 35.0

# heading 오차가 이 이상으로 HEADING_STOP_HOLD_SEC 동안 지속되면 모터 정지
# (경로 이탈/IMU 이상 안전장치). Orin에 'STOP' 전송 → CAN 속도 0.
HEADING_STOP_DEG = 60.0
HEADING_STOP_HOLD_SEC = 1.0      # 순간 노이즈 무시용 지속 시간

# 현재 위치가 경로(최근접점)에서 이 이상 벗어나 STOP_HOLD 동안 지속되면 정지
ROUTE_DEVIATION_STOP_M = 5.0

USE_IMU_YAW_FOR_POSE = True

# 시작 시 현재 IMU 방향을 현재 path yaw에 맞추는 자동 보정
DEFAULT_IMU_AUTO_ALIGN = True
IMU_ALIGN_WAIT_SEC = 3.0
IMU_ALIGN_SAMPLE_COUNT = 10
IMU_ALIGN_SAMPLE_INTERVAL_SEC = 0.05

# ============================================================
# app_print 통합 상수 (프린터 + 도어 OPEN)
# ============================================================
ORIN_DOOR_IP   = "127.0.0.1"   # 통합: 같은 프로세스 vlm arrival_receiver(5003)로
ORIN_DOOR_PORT = 5003          # vlm_unified ARRIVAL_PORT
DOOR_OPEN_SEND_COUNT = 3       # UDP 유실 대비 반복 횟수


# ============================================================
# Enums
# ============================================================

class DriveState(Enum):
    WAIT_START = 6              # 출발 대기 (모터 정지, 웹 /start 대기)
    DRIVE_ROUTE = 0
    APPROACH_CROSSWALK = 1
    STOPPED_FOR_CROSSWALK = 2
    CROSSWALK = 3
    ROUTE_RESUME = 4
    MISSION_DONE = 5
    WAIT_COMPLETE = 7           # 도착 후 대출/반납 완료 대기 (책 모드, 모터 정지)


class CrosswalkState(Enum):
    CW_NONE = 0
    CW_READY = 1
    CW_STOPPING = 2
    CW_CROSSING = 3
    CW_DONE = 4


# ============================================================
# Math / Geometry Helpers
# ============================================================

def deg_to_rad(deg):
    return deg * math.pi / 180.0


def rad_to_deg(rad):
    return rad * 180.0 / math.pi


def haversine_m(lat1, lon1, lat2, lon2):
    R = 6378137.0
    dlat = deg_to_rad(lat2 - lat1)
    dlon = deg_to_rad(lon2 - lon1)

    a = (
        math.sin(dlat / 2.0) ** 2
        + math.cos(deg_to_rad(lat1))
        * math.cos(deg_to_rad(lat2))
        * math.sin(dlon / 2.0) ** 2
    )

    return 2.0 * R * math.asin(math.sqrt(a))


def wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def wrap_deg_180(deg):
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def wrap_deg_360(deg):
    while deg >= 360.0:
        deg -= 360.0
    while deg < 0.0:
        deg += 360.0
    return deg


def mean_angle_deg(angle_list):
    """
    각도 평균. -180/180 경계 문제 방지.
    """
    if not angle_list:
        return 0.0

    sx = 0.0
    sy = 0.0

    for a in angle_list:
        r = math.radians(a)
        sx += math.cos(r)
        sy += math.sin(r)

    return wrap_deg_180(math.degrees(math.atan2(sy, sx)))


def to_int16(value):
    if value >= 32768:
        value -= 65536
    return value


def imu_yaw_to_enu_deg(imu_yaw_deg):
    """
    사용자 IMU 기준:
        North = 0 deg
        West  = +90 deg
        South = +180 deg
        East  = +270 deg 또는 -90 deg
        증가 방향 = 반시계방향

    ENU/path yaw 기준:
        East  = 0 deg
        North = +90 deg
        West  = +180 deg
        South = -90 deg 또는 +270 deg

    변환:
        raw_enu_yaw_deg = imu_yaw_deg + 90
    """
    return wrap_deg_180(imu_yaw_deg + 90.0)


# ============================================================
# Orin 도착 신호 전송 (최종 도착 → 책 모드)
# ============================================================

def send_arrival_to_orin(orin_ip, arrival_port, message=ARRIVAL_MSG,
                         count=ARRIVAL_SEND_COUNT, interval=ARRIVAL_SEND_INTERVAL):
    """
    최종 목적지 도착 시 Orin(vlm_unified)에 UDP 신호를 보낸다.
        'ARRIVED' → Orin이 book(USB 카메라) 모드로 전환
        'RESET'   → Orin이 주행 모드로 복귀 (다음 미션 출발 시)
        'START'   → Orin이 주행 시작 (정지 대기 해제)
        'STOP'/'RESUME' → 비상 정지 / 해제
    UDP는 유실될 수 있으므로 count회 반복 전송한다.
    """
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        payload = message.encode("utf-8")
        for _ in range(max(1, count)):
            s.sendto(payload, (orin_ip, arrival_port))
            time.sleep(interval)
        s.close()
        log("WEB", f"'{message}' 신호 전송 → {orin_ip}:{arrival_port}")
        return True
    except Exception as e:
        log("WEB", f"⚠️ '{message}' 신호 전송 실패: {e}")
        return False


# ============================================================
# 웹 명령 서버 (출발 / 대출·반납 완료)
# ============================================================
# 웹에서 받은 명령을 메인 루프로 넘기기 위한 공유 플래그
_web_lock = threading.Lock()
_web_start_flag = False       # /start 수신 (도서관 출발)
_web_complete_flag = False    # /complete 수신 (대출/반납 완료)


def send_door_open_to_orin():
    """프린터 출력 후 Orin에 OPEN 전송 → 도어 열기."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for _ in range(DOOR_OPEN_SEND_COUNT):
            s.sendto(b"OPEN", (ORIN_DOOR_IP, ORIN_DOOR_PORT))
        s.close()
        log("WEB", f"프린터 출력 완료 → OPEN 전송 ({ORIN_DOOR_IP}:{ORIN_DOOR_PORT})")
    except Exception as e:
        log("WEB", f"⚠️ OPEN 전송 실패: {e}")


def web_consume_start():
    """출발 플래그를 읽고 소비(False로)."""
    global _web_start_flag
    with _web_lock:
        v = _web_start_flag
        _web_start_flag = False
    return v


def web_consume_complete():
    """완료 플래그를 읽고 소비(False로)."""
    global _web_complete_flag
    with _web_lock:
        v = _web_complete_flag
        _web_complete_flag = False
    return v


# 지도 화면(관리자/사용자)은 노트북 서버(Tailscaleserver.py)에서 제공.
# Orin은 /api/telemetry 로 위치·상태 데이터만 제공.


class _WebCmdHandler(BaseHTTPRequestHandler):
    def _route(self):
        global _web_start_flag, _web_complete_flag
        path = self.path.lower().split("?")[0].rstrip("/")

        # ── 지도 프론트엔드용 최신 센서 API ───────────────────
        if path == "/api/telemetry":
            with gps_lock:
                g = dict(gps_latest)
            with imu_recv_lock:
                regs = list(imu_recv_registers) if imu_recv_registers is not None else None
                imu_age = (time.time() - imu_recv_time) if imu_recv_time else None

            imu = None
            if regs is not None:
                try:
                    rr, rp, ry = [to_int16(int(v)) for v in regs[:3]]
                    imu = {
                        "roll_deg": rr / 32768.0 * 180.0,
                        "pitch_deg": rp / 32768.0 * 180.0,
                        "yaw_deg": ry / 32768.0 * 180.0,
                        "age_sec": imu_age,
                    }
                except Exception:
                    imu = None

            heading_deg, heading_src = compute_map_heading(imu, imu_age)

            valid = bool(g.get("valid", False))
            body = {
                "gps": {
                    "valid": valid,
                    "lat": g.get("lat") if valid else None,
                    "lon": g.get("lon") if valid else None,
                    "speed_mps": g.get("speed_mps"),
                    "course_deg": g.get("course_deg"),
                    "age_sec": (time.time() - g.get("rx_time", time.time())) if g.get("rx_time") else None,
                },
                "imu": imu,
                "heading": {"deg": heading_deg, "src": heading_src},
                "encoder": md200t_odom.snapshot(time.monotonic()),
                "status": {
                    "route": route_snap.get("state", ""),
                    "service": bool(service_mode),
                    "stopped": bool(emergency_stop),
                },
                "server_time": time.time(),
            }
            self._json(json.dumps(body, ensure_ascii=False))
            return

        # ── OPTIONS (CORS preflight) ──────────────────────────
        if self.command == "OPTIONS":
            self.send_response(200)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization")
            self.end_headers()
            return

        # ── v6: 실험용 수동 마커 (/mark/cp, /mark/ped, /mark/clear, /mark/int) ──
        if "/mark" in path:
            kind = path.rsplit("/", 1)[-1]
            if kind == "mark":
                kind = "cp"
            n = add_marker(kind, source="web")
            self._json(f'{{"status":"success","marker":{n},"kind":"{kind}"}}')
            return

        # ── 기존 route_runner 엔드포인트 ─────────────────────
        if path.endswith("/start"):
            with _web_lock:
                _web_start_flag = True
            self._json('{"result":"start"}')
            log("WEB", "/start 수신 → 도서관 출발 요청")
            DATA_LOG.event("WEB_START", "/start")
        elif path.endswith("/complete"):
            with _web_lock:
                _web_complete_flag = True
            self._json('{"result":"complete"}')
            log("WEB", "/complete 수신 → 대출/반납 완료")
            DATA_LOG.event("WEB_COMPLETE", "/complete")
        elif path.endswith("/status"):
            self._json('{"result":"alive"}')

        # ── app_print 통합: 프린터 출력 ────────────────────
        elif path.endswith("/local_print_bulk"):
            try:
                body = self._read_body()
                req_data = json.loads(body) if body else {}
                books_list = req_data.get("books")
                if not books_list:
                    self._json('{"status":"error","message":"books 데이터가 없습니다."}', code=400)
                    return
                
                global pending_print_books_orin
                pending_print_books_orin = books_list
                DATA_LOG.event("WEB_PRINT", f"books={len(books_list)}")
                
                send_door_open_to_orin()   # 🚪 도어 열기 신호 송신
                self._json('{"status":"success","message":"도어 오픈 완료, 인쇄 대기중"}')
            except Exception as e:
                log("WEB", f"⚠️ 프린터 서버 오류: {e}")
                self._json(f'{{"status":"error","message":"{e}"}}', code=500)

        # ── app_print 통합: 출발 버튼 ──────────────────────
        elif "/api/robot_start" in path:
            try:
                # rental_id 파싱 (경로 마지막 숫자)
                parts = [p for p in path.split("/") if p.isdigit()]
                rental_id = int(parts[-1]) if parts else 0
                log("WEB", f"/api/robot_start 수신 (대출/반납 ID: {rental_id}) → 주행 시작")
                DATA_LOG.event("WEB_START", f"/api/robot_start id={rental_id}")
                with _web_lock:
                    _web_start_flag = True
                self._json(
                    f'{{"status":"success","message":"{rental_id}번 건 출발 신호 송신 성공!"}}')
            except Exception as e:
                self._json(f'{{"status":"error","message":"{e}"}}', code=500)

        # ── v5: 관리자 수동 도어 개폐 ──────────────────────
        elif path.endswith("/door/open") or path.endswith("/door/close"):
            action = path.rsplit("/", 1)[-1]
            manual_door(action)
            self._json(f'{{"status":"success","message":"도어 {action} 명령 전송"}}')

        else:
            self.send_response(404)
            self.end_headers()

    def _read_body(self):
        try:
            length = int(self.headers.get("Content-Length", 0))
            return self.rfile.read(length).decode("utf-8") if length > 0 else ""
        except Exception:
            return ""

    def do_GET(self):
        self._route()

    def do_POST(self):
        self._route()

    def do_OPTIONS(self):
        self._route()

    def _json(self, body, code=200):
        data = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def _html(self, body, code=200):
        data = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass  # 기본 액세스 로그 억제


def start_web_server(port):
    """웹 명령 HTTP 서버를 데몬 스레드로 시작."""
    deadline = time.time() + BIND_RETRY_SEC
    warned = False
    while True:
        try:
            srv = HTTPServer(("0.0.0.0", port), _WebCmdHandler)
            break
        except OSError as e:
            if e.errno != errno.EADDRINUSE or time.time() > deadline or not is_running:
                log("WEB", f"⚠️ 서버 시작 실패(port {port}): {e} "
                           f"→ 'pgrep -af orin_integrated'로 남은 프로세스 확인")
                return None
            if not warned:
                log("WEB", f"포트 {port} 사용 중 → 해제 대기 (최대 {BIND_RETRY_SEC:.0f}초)")
                warned = True
            time.sleep(0.5)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    log("WEB", f"명령 서버 시작 (HTTP 0.0.0.0:{port})")
    return srv


# ============================================================
# Modbus IMU
# ============================================================

class ModbusIMU:
    def __init__(
        self,
        port=IMU_PORT,
        baudrate=IMU_BAUDRATE,
        slave_id=IMU_SLAVE_ID,
        address=IMU_RPY_ADDR,
        timeout=IMU_TIMEOUT,
        enabled=True,
        yaw_offset_deg=0.0,
    ):
        self.port = port
        self.baudrate = baudrate
        self.slave_id = slave_id
        self.address = address
        self.timeout = timeout
        self.enabled = enabled

        self.yaw_offset_deg = wrap_deg_180(yaw_offset_deg)

        self.client = None
        self.connected = False

        self.last_roll_deg = 0.0
        self.last_pitch_deg = 0.0
        self.last_imu_yaw_deg = 0.0
        self.last_enu_yaw_raw_deg = 0.0
        self.last_enu_yaw_deg = 0.0
        self.last_enu_yaw_rad = 0.0

        # IMU는 Nano에서 이더넷(5005)으로 수신 → 시리얼 client 불필요
        # raw registers는 IMU 수신 스레드가 imu_recv_registers에 저장.

    def set_yaw_offset_deg(self, yaw_offset_deg):
        self.yaw_offset_deg = wrap_deg_180(yaw_offset_deg)
        print(f"[IMU] yaw_offset_deg set to {self.yaw_offset_deg:.2f} deg")

    def connect(self):
        if not self.enabled:
            print("[INFO] IMU disabled")
            return False
        # IMU는 Nano에서 이더넷(5005)으로 수신 → 시리얼 연결 개념 없음
        self.connected = True
        print(f"[OK] IMU(ethernet) ready — Nano에서 UDP {IMU_RECV_PORT}로 수신 대기")
        return self.connected

    def close(self):
        pass

    def _invalid_result(self, error_msg):
        return {
            "valid": False,
            "error": error_msg,
            "roll_deg": self.last_roll_deg,
            "pitch_deg": self.last_pitch_deg,
            "imu_yaw_deg": self.last_imu_yaw_deg,
            "imu_yaw_360_deg": wrap_deg_360(self.last_imu_yaw_deg),
            "enu_yaw_raw_deg": self.last_enu_yaw_raw_deg,
            "enu_yaw_raw_360_deg": wrap_deg_360(self.last_enu_yaw_raw_deg),
            "enu_yaw_deg": self.last_enu_yaw_deg,
            "enu_yaw_360_deg": wrap_deg_360(self.last_enu_yaw_deg),
            "yaw_offset_deg": self.yaw_offset_deg,
            "yaw_rad": self.last_enu_yaw_rad,
        }

    def _build_valid_result(self, registers):
        raw_roll = to_int16(registers[0])
        raw_pitch = to_int16(registers[1])
        raw_yaw = to_int16(registers[2])

        roll_deg = raw_roll / 32768.0 * 180.0
        pitch_deg = raw_pitch / 32768.0 * 180.0
        imu_yaw_deg = raw_yaw / 32768.0 * 180.0

        enu_yaw_raw_deg = imu_yaw_to_enu_deg(imu_yaw_deg)
        enu_yaw_deg = wrap_deg_180(enu_yaw_raw_deg + self.yaw_offset_deg)
        enu_yaw_rad = math.radians(enu_yaw_deg)

        self.last_roll_deg = roll_deg
        self.last_pitch_deg = pitch_deg
        self.last_imu_yaw_deg = imu_yaw_deg
        self.last_enu_yaw_raw_deg = enu_yaw_raw_deg
        self.last_enu_yaw_deg = enu_yaw_deg
        self.last_enu_yaw_rad = enu_yaw_rad

        return {
            "valid": True,
            "error": "",
            "roll_deg": roll_deg,
            "pitch_deg": pitch_deg,
            "imu_yaw_deg": imu_yaw_deg,
            "imu_yaw_360_deg": wrap_deg_360(imu_yaw_deg),
            "enu_yaw_raw_deg": enu_yaw_raw_deg,
            "enu_yaw_raw_360_deg": wrap_deg_360(enu_yaw_raw_deg),
            "enu_yaw_deg": enu_yaw_deg,
            "enu_yaw_360_deg": wrap_deg_360(enu_yaw_deg),
            "yaw_offset_deg": self.yaw_offset_deg,
            "yaw_rad": enu_yaw_rad,
            "raw_roll": raw_roll,
            "raw_pitch": raw_pitch,
            "raw_yaw": raw_yaw,
        }

    def read(self):
        if not self.enabled:
            return self._invalid_result("imu disabled")

        # Nano에서 이더넷(5005)으로 받은 raw registers 사용
        with imu_recv_lock:
            regs = imu_recv_registers
            ts = imu_recv_time

        if regs is None:
            return self._invalid_result("no imu data from nano yet")

        # 수신 타임아웃 (0.5초 이상 미수신 → invalid)
        if time.time() - ts > 0.5:
            return self._invalid_result("imu nano timeout")

        try:
            return self._build_valid_result(regs)
        except Exception as e:
            return self._invalid_result(str(e))


IMU_SENSOR = None

# v10: 지도용 방위각 설정 (WT901C485 9축)
# MAP_HEADING_SRC       : mag(기본, 자북 yaw+자편각) / aligned(시작 시 경로 정렬값)
# MAP_DECLINATION_DEG   : 자편각, 서편이 -. 대구 약 -8.5° (NOAA 계산기로 확인 후 조정)
# MAP_HEADING_OFFSET_DEG: 남은 오차. 화살표가 실제보다 θ만큼 시계방향이면 -θ
try:
    MAP_HEADING_OFFSET_DEG = float(os.environ.get("MAP_HEADING_OFFSET_DEG", "0"))
except ValueError:
    MAP_HEADING_OFFSET_DEG = 0.0
try:
    MAP_DECLINATION_DEG = float(os.environ.get("MAP_DECLINATION_DEG", "-8.5"))
except ValueError:
    MAP_DECLINATION_DEG = -8.5
MAP_HEADING_SRC = os.environ.get("MAP_HEADING_SRC", "mag").strip().lower()


def compute_map_heading(imu, imu_age):
    """/api/telemetry용 나침반 방위(북=0°, 시계방향). 반환 (deg|None, src|None)."""
    heading_deg, heading_src = None, None
    try:
        if MAP_HEADING_SRC == "aligned" and IMU_SENSOR is not None:
            r = IMU_SENSOR.read()
            if r.get("valid", False):
                heading_deg = 90.0 - float(r["enu_yaw_deg"])   # 이미 진북 경로 기준
                heading_src = "imu_aligned"
        if heading_deg is None and imu is not None and imu_age is not None and imu_age < 0.5:
            # IMU 규약 북=0/반시계+ → 부호 반전, 자북 → 진북
            heading_deg = -float(imu["yaw_deg"]) + MAP_DECLINATION_DEG
            heading_src = "imu_mag"
    except Exception:
        return None, None
    if heading_deg is None:
        return None, None
    return round(wrap_deg_360(heading_deg + MAP_HEADING_OFFSET_DEG), 1), heading_src


# ============================================================
# CSV Loaders
# ============================================================

def load_path_csv(path_csv):
    raw = []

    if not os.path.exists(path_csv):
        _real_print(f"[ERROR] path csv not found: {path_csv}")
        return raw

    with open(path_csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames or []

        for i, r in enumerate(reader):
            if "index" in fieldnames:
                idx = int(float(r["index"]))
            elif "sample_idx" in fieldnames:
                idx = int(float(r["sample_idx"]))
            elif "shape_index" in fieldnames:
                idx = int(float(r["shape_index"]))
            else:
                idx = i

            lat = float(r["lat"])
            lon = float(r["lon"])
            cum = float(r["cum_dist_m"])

            if "x_m" in fieldnames and "y_m" in fieldnames:
                x = float(r["x_m"])
                y = float(r["y_m"])
            elif "east_m" in fieldnames and "north_m" in fieldnames:
                x = float(r["east_m"])
                y = float(r["north_m"])
            else:
                x = None
                y = None

            if "yaw_rad" in fieldnames and r.get("yaw_rad", "") != "":
                yaw = float(r["yaw_rad"])
            else:
                yaw = None

            raw.append({
                "sample_idx": idx,
                "lat": lat,
                "lon": lon,
                "x_m": x,
                "y_m": y,
                "cum_dist_m": cum,
                "yaw_rad": yaw,
            })

    if not raw:
        return []

    if raw[0]["x_m"] is None or raw[0]["y_m"] is None:
        R = 6378137.0
        lat0 = raw[0]["lat"]
        lon0 = raw[0]["lon"]
        lat0_rad = math.radians(lat0)

        for r in raw:
            r["x_m"] = math.radians(r["lon"] - lon0) * R * math.cos(lat0_rad)
            r["y_m"] = math.radians(r["lat"] - lat0) * R

    for i in range(len(raw)):
        if raw[i]["yaw_rad"] is not None:
            continue

        if i < len(raw) - 1:
            dx = raw[i + 1]["x_m"] - raw[i]["x_m"]
            dy = raw[i + 1]["y_m"] - raw[i]["y_m"]
            raw[i]["yaw_rad"] = math.atan2(dy, dx)
        elif len(raw) >= 2:
            raw[i]["yaw_rad"] = raw[i - 1]["yaw_rad"]
        else:
            raw[i]["yaw_rad"] = 0.0

    yaw_abs_sum = sum(abs(r["yaw_rad"]) for r in raw)
    if yaw_abs_sum < 1e-9 and len(raw) >= 2:
        for i in range(len(raw)):
            if i < len(raw) - 1:
                dx = raw[i + 1]["x_m"] - raw[i]["x_m"]
                dy = raw[i + 1]["y_m"] - raw[i]["y_m"]
                raw[i]["yaw_rad"] = math.atan2(dy, dx)
            else:
                raw[i]["yaw_rad"] = raw[i - 1]["yaw_rad"]

    return raw


def load_triggers(trigger_csv):
    rows = []

    if not trigger_csv:
        return rows

    if not os.path.exists(trigger_csv):
        print(f"[WARN] {trigger_csv} not found. Running without trigger_map.")
        return rows

    with open(trigger_csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)

        for r in reader:
            rows.append({
                "trigger_type": r.get("trigger_type", ""),
                "start_sample_idx": int(float(r["start_sample_idx"])) if r.get("start_sample_idx", "") != "" else None,
                "end_sample_idx": int(float(r["end_sample_idx"])) if r.get("end_sample_idx", "") != "" else None,
            })

    return rows


def load_crosswalks(crosswalk_csv):
    rows = []

    if not os.path.exists(crosswalk_csv):
        print(f"[WARN] {crosswalk_csv} not found. Running without crosswalk events.")
        return rows

    with open(crosswalk_csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)

        for r in reader:
            rows.append({
                "cw_id": int(r["cw_id"]),
                "lat": float(r["lat"]),
                "lon": float(r["lon"]),
                "radius_m": float(r.get("radius_m", 8.0)),
                "approach_speed_mps": float(r.get("approach_speed_mps", CROSSWALK_APPROACH_SPEED)),
                "stop_required": bool(int(r.get("stop_required", 1))),
                "event_type": r.get("event_type", "crosswalk"),
                "note": r.get("note", ""),
                "nearest_idx": None,
                "nearest_dist_m": None,
                "cum_dist_m": None,
            })

    return rows


# ============================================================
# Route Attachment / Mapping
# ============================================================

def attach_crosswalks_to_path(crosswalks, path_rows):
    if not path_rows:
        return crosswalks

    for cw in crosswalks:
        best_idx = 0
        best_d = float("inf")

        for i, p in enumerate(path_rows):
            d = haversine_m(cw["lat"], cw["lon"], p["lat"], p["lon"])
            if d < best_d:
                best_d = d
                best_idx = i

        cw["nearest_idx"] = best_idx
        cw["nearest_dist_m"] = best_d
        cw["cum_dist_m"] = path_rows[best_idx]["cum_dist_m"]

    crosswalks.sort(key=lambda x: x["cum_dist_m"] if x["cum_dist_m"] is not None else 1e9)
    return crosswalks


def find_via_nearest(path_rows):
    if not path_rows:
        return None

    best_idx = 0
    best_d = float("inf")

    for i, p in enumerate(path_rows):
        d = haversine_m(VIA_LAT, VIA_LON, p["lat"], p["lon"])
        if d < best_d:
            best_d = d
            best_idx = i

    return {
        "idx": best_idx,
        "dist_m": best_d,
        "cum_dist_m": path_rows[best_idx]["cum_dist_m"],
    }


def print_crosswalk_mapping(crosswalks):
    print()
    print("===== Crosswalk/Event Mapping to Current Route =====")

    if not crosswalks:
        print("(none)")

    for cw in crosswalks:
        print(
            f"cw_id={cw['cw_id']:2d}, "
            f"type={cw['event_type']:<10s}, "
            f"nearest_idx={cw['nearest_idx']}, "
            f"route_cum_m={cw['cum_dist_m']:.2f}, "
            f"nearest_dist_m={cw['nearest_dist_m']:.2f}, "
            f"radius_m={cw['radius_m']:.1f}, "
            f"note={cw['note']}"
        )

    print("===================================================")
    print()


def maybe_export_crosswalk_mapping(crosswalks, output_csv):
    if not output_csv:
        return

    with open(output_csv, "w", newline="", encoding="utf-8") as f:
        fieldnames = [
            "cw_id",
            "event_type",
            "lat",
            "lon",
            "radius_m",
            "approach_speed_mps",
            "stop_required",
            "nearest_idx",
            "route_cum_m",
            "nearest_dist_m",
            "note",
        ]

        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for cw in crosswalks:
            writer.writerow({
                "cw_id": cw["cw_id"],
                "event_type": cw["event_type"],
                "lat": f"{cw['lat']:.8f}",
                "lon": f"{cw['lon']:.8f}",
                "radius_m": f"{cw['radius_m']:.2f}",
                "approach_speed_mps": f"{cw['approach_speed_mps']:.2f}",
                "stop_required": int(cw["stop_required"]),
                "nearest_idx": cw["nearest_idx"],
                "route_cum_m": f"{cw['cum_dist_m']:.3f}",
                "nearest_dist_m": f"{cw['nearest_dist_m']:.3f}",
                "note": cw["note"],
            })

    print(f"[OK] wrote crosswalk mapping: {output_csv}")


# ============================================================
# Route Index Search
# ============================================================

def find_nearest_path_index_xy(x, y, path_rows, last_idx=0, window=80):
    if not path_rows:
        return 0

    start = max(0, last_idx - 20)
    end = min(len(path_rows), last_idx + window)

    best_idx = start
    best_d2 = float("inf")

    for i in range(start, end):
        dx = path_rows[i]["x_m"] - x
        dy = path_rows[i]["y_m"] - y
        d2 = dx * dx + dy * dy

        if d2 < best_d2:
            best_d2 = d2
            best_idx = i

    return best_idx


def find_nearest_path_index_gps(lat, lon, path_rows, last_idx=0, window=120):
    if not path_rows:
        return 0

    start = max(0, last_idx - 30)
    end = min(len(path_rows), last_idx + window)

    best_idx = start
    best_d = float("inf")

    for i in range(start, end):
        d = haversine_m(lat, lon, path_rows[i]["lat"], path_rows[i]["lon"])

        if d < best_d:
            best_d = d
            best_idx = i

    return best_idx


def find_active_trigger(sample_idx, trigger_rows):
    for t in trigger_rows:
        s = t["start_sample_idx"]
        e = t["end_sample_idx"]

        if s is None or e is None:
            continue

        if s <= sample_idx <= e:
            return t["trigger_type"]

    return None


# ============================================================
# Speed Decision
# ============================================================

def decide_route_speed(trigger_type, remaining_dist):
    if remaining_dist < 5.0:
        return ARRIVAL_SPEED

    if trigger_type == "rough_path":
        return ROUGH_SPEED

    if trigger_type == "arrival_prepare":
        return ARRIVAL_SPEED

    return NORMAL_SPEED


def decide_crosswalk_speed(active_crosswalk):
    if active_crosswalk is None:
        return CROSSWALK_CRUISE_SPEED

    event_type = active_crosswalk.get("event_type", "crosswalk")

    if event_type == "road_entry":
        return ROAD_ENTRY_SPEED

    return CROSSWALK_CRUISE_SPEED


def get_crosswalk_duration(active_crosswalk):
    if active_crosswalk is None:
        return CROSSWALK_MAX_TIME

    event_type = active_crosswalk.get("event_type", "crosswalk")

    if event_type == "road_entry":
        return ROAD_ENTRY_MAX_TIME

    return CROSSWALK_MAX_TIME


# ============================================================
# Sensor / Actuator Stubs
# ============================================================

class SimGpsPlayer:
    def __init__(self, path_rows, speed_mps=1.0):
        self.path_rows = path_rows
        self.speed_mps = speed_mps
        self.sim_cum_m = 0.0
        self.last_time = time.time()

    def read(self):
        if not self.path_rows:
            return {"lat": 0.0, "lon": 0.0, "valid": False}

        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        self.sim_cum_m += self.speed_mps * dt
        if self.sim_cum_m > self.path_rows[-1]["cum_dist_m"]:
            self.sim_cum_m = self.path_rows[-1]["cum_dist_m"]

        idx = 0
        for i, p in enumerate(self.path_rows):
            if p["cum_dist_m"] >= self.sim_cum_m:
                idx = i
                break

        return {
            "lat": self.path_rows[idx]["lat"],
            "lon": self.path_rows[idx]["lon"],
            "valid": True,
            "sim_idx": idx,
            "sim_cum_m": self.sim_cum_m,
        }


# MD200T feedback: CAN spec Ver.2.0, pages 6, 9, 29, 48, 69.
# Read-only PID requests; never writes motor settings or speed commands.
MD200T_FEEDBACK_ENABLE = os.environ.get('MD200T_FEEDBACK_ENABLE', '1') == '1'
MD200T_CONTROLLER_ID = int(os.environ.get('MD200T_CONTROLLER_ID', '1'), 0)
MD200T_FEEDBACK_HZ = float(os.environ.get('MD200T_FEEDBACK_HZ', '5'))
MD200T_REPLY_TIMEOUT = 0.08
# PID 188(PNT_POSI_DATA)은 이 제어기(fw V6.9e)가 응답하지 않음.
# PID 197(POSI_DATA)이 같은 형식 [PID, 모터번호(0/1), 위치 4B]로 두 패킷을 돌려줌 (실측 확인).
MD200T_POSI_PID = 197
MD200T_FEEDBACK_TIMEOUT = 0.75
MD_WHEEL_DIAMETER_M = float(os.environ.get('MD_WHEEL_DIAMETER_M', '0.107'))
MD_COUNTS_PER_WHEEL_REV_1 = float(os.environ.get(
    'MD_COUNTS_PER_WHEEL_REV_1', os.environ.get('MD_COUNTS_PER_WHEEL_REV', '0')))
MD_COUNTS_PER_WHEEL_REV_2 = float(os.environ.get(
    'MD_COUNTS_PER_WHEEL_REV_2', os.environ.get('MD_COUNTS_PER_WHEEL_REV', '0')))
MD_MOTOR1_SIGN = int(os.environ.get('MD_MOTOR1_SIGN', '1'))
MD_MOTOR2_SIGN = int(os.environ.get('MD_MOTOR2_SIGN', '1'))
MD_ODOM_CALIBRATED = os.environ.get('MD_ODOM_CALIBRATED', '0') == '1'
MD_ODOM_AUTO_METERS = os.environ.get('MD_ODOM_AUTO_METERS', '1') == '1'
MD_ODOM_USE_FOR_ROUTE = os.environ.get('MD_ODOM_USE_FOR_ROUTE', '0') == '1'
# Optional discontinuity rejection, in returned counts per paired sample.
# Zero disables this check. A reset can otherwise be indistinguishable from motion.
MD_MAX_COUNT_STEP = int(os.environ.get('MD_MAX_COUNT_STEP', '0'))


class MD200TOdometry:
    """Pair-based odometry. No dependency on CAN or other application threads.

    Uncalibrated samples still accumulate signed raw count changes.
    Distance is session-only; a stale interval causes a new baseline and omits
    motion during that interval. Hardware counter reset cannot always be detected.
    """
    def __init__(self, diameter, counts1, counts2, sign1, sign2,
                 calibrated=False, timeout=0.75, max_step=0):
        values = (diameter, counts1, counts2, timeout)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('odometry settings must be finite')
        if diameter <= 0 or counts1 < 0 or counts2 < 0 or timeout <= 0:
            raise ValueError('invalid odometry scale or timeout')
        if sign1 not in (-1, 1) or sign2 not in (-1, 1) or max_step < 0:
            raise ValueError('sign must be +/-1; max_step must be nonnegative')
        if calibrated and (counts1 <= 0 or counts2 <= 0):
            raise ValueError('calibration requires counts per wheel revolution')
        self.calibrated = calibrated
        self.distance_ready = calibrated
        self.scale_source = 'measured' if calibrated else 'not_configured'
        self.diameter = diameter
        self.wheel_travel = [0.0, 0.0]
        self.scale = [math.pi * diameter / n if n > 0 else 0.0
                      for n in (counts1, counts2)]
        self.signs = (sign1, sign2)
        self.timeout, self.max_step = timeout, max_step
        self.lock = threading.Lock()
        self.previous = None
        self.last_pair = None
        self.raw = [None, None]
        self.total_counts = [0, 0]
        self.wheel_net = [0.0, 0.0]
        self.net_m = self.travel_m = self.pending_m = 0.0
        self.last_delta = [0, 0]
        self.reason = 'no_data'
        self.rebases = 0

    def configure_nominal(self, counts, source):
        """Nominal display only. Never marks odometry as route-calibrated.

        MDH80: 1024 CPR per PDF p35; Hall: 20 poles * 3 per PDF p4.
        Explicit measured calibration takes precedence. No extra x4 multiplier.
        """
        if not math.isfinite(counts) or counts <= 0:
            raise ValueError('nominal counts must be positive and finite')
        with self.lock:
            if self.calibrated:
                return
            if self.previous is not None:
                raise RuntimeError('nominal scale must be set before first position sample')
            self.scale = [math.pi * self.diameter / counts] * 2
            self.distance_ready = True
            self.scale_source = source

    @staticmethod
    def delta32(current, previous):
        return ((current - previous + (1 << 31)) % (1 << 32)) - (1 << 31)

    def update_pair(self, pos1, pos2, now):
        current = [pos1, pos2]
        with self.lock:
            baseline = self.previous is None
            gap = self.last_pair is not None and now - self.last_pair > self.timeout
            delta = [0, 0] if baseline or gap else [
                self.delta32(c, p) * s
                for c, p, s in zip(current, self.previous, self.signs)]
            jump = bool(self.max_step and any(abs(d) > self.max_step for d in delta))
            self.raw = current
            self.previous = current[:]
            self.last_pair = now
            self.last_delta = [0, 0] if jump else delta
            if baseline or gap or jump:
                self.pending_m = 0.0
                self.reason = ('baseline' if baseline else
                               'gap_rebaseline' if gap else 'jump_rebaseline')
                self.rebases += 1
                return self.reason
            self.total_counts = [a + b for a, b in zip(self.total_counts, delta)]
            self.reason = 'ok' if self.calibrated else 'nominal' if self.distance_ready else 'uncalibrated'
            if self.distance_ready:
                distances = [d * scale for d, scale in zip(delta, self.scale)]
                self.wheel_net = [a + b for a, b in zip(self.wheel_net, distances)]
                self.wheel_travel = [a + abs(b) for a, b in zip(self.wheel_travel, distances)]
                center = sum(distances) / 2.0
                self.net_m += center
                self.travel_m += abs(center)
                self.pending_m += center
            return self.reason

    def snapshot(self, now):
        with self.lock:
            age = None if self.last_pair is None else max(0.0, now - self.last_pair)
            fresh = age is not None and age <= self.timeout
            usable = fresh and self.calibrated and self.reason == 'ok'
            return dict(raw1=self.raw[0], raw2=self.raw[1],
                        delta1=self.last_delta[0], delta2=self.last_delta[1],
                        counts1=self.total_counts[0], counts2=self.total_counts[1],
                        calibrated=self.calibrated, fresh=fresh, valid=usable,
                        age_s=age, reason=self.reason if fresh else 'stale' if age is not None else 'no_data',
                        motor1_net_m=self.wheel_net[0] if self.distance_ready else None,
                        motor2_net_m=self.wheel_net[1] if self.distance_ready else None,
                        net_m=self.net_m if self.distance_ready else None,
                        travel_m=self.travel_m if self.distance_ready else None,
                        motor1_travel_m=self.wheel_travel[0] if self.distance_ready else None,
                        motor2_travel_m=self.wheel_travel[1] if self.distance_ready else None,
                        wheel_mean_travel_m=sum(self.wheel_travel)/2 if self.distance_ready else None,
                        scale_source=self.scale_source, distance_ready=self.distance_ready,
                        rebases=self.rebases)

    def consume(self, now, use_for_route=False):
        with self.lock:
            fresh = self.last_pair is not None and now - self.last_pair <= self.timeout
            usable = fresh and self.calibrated and self.reason == 'ok'
            delta = self.pending_m if usable and use_for_route else 0.0
            self.pending_m = 0.0  # Exactly one route reader; never replay a sample.
            return dict(delta_dist_m=delta, valid=usable,
                        used_for_route=usable and use_for_route,
                        calibrated=self.calibrated, fresh=fresh)


md200t_odom = MD200TOdometry(
    MD_WHEEL_DIAMETER_M, MD_COUNTS_PER_WHEEL_REV_1, MD_COUNTS_PER_WHEEL_REV_2,
    MD_MOTOR1_SIGN, MD_MOTOR2_SIGN, MD_ODOM_CALIBRATED,
    MD200T_FEEDBACK_TIMEOUT, MD_MAX_COUNT_STEP)
md200t_feedback_stop = threading.Event()


def md200t_parse_position(msg, controller_id):
    if (getattr(msg, 'is_extended_id', False)
            or getattr(msg, 'is_remote_frame', False)
            or getattr(msg, 'is_error_frame', False)
            or msg.arbitration_id != (0x700 | controller_id)):
        return None
    data = msg.data
    if len(data) < 6 or data[0] != MD200T_POSI_PID or data[1] not in (0, 1):
        return None
    return data[1], int.from_bytes(data[2:6], 'little', signed=True)


def md200t_feedback_thread():
    """Separate socket: does not steal frames or change existing TX filters.

    Send standard CAN PID4/PID188 requests at 5Hz by default. Each request
    requires BOTH channels inside the response window; partial pairs discarded.
    This protocol has no request sequence field, so late replies cannot always
    be distinguished. No hardware writes, position reset or automatic calibration.
    """
    if not MD200T_FEEDBACK_ENABLE or not CAN_AVAILABLE or can_bus is None:
        log('ENC', 'MD200T 피드백 비활성 또는 CAN 연결 없음')
        DATA_LOG.event('ENC_DISABLED', 'disabled or CAN unavailable')
        return
    if not 1 <= MD200T_CONTROLLER_ID <= 253:
        log('ENC', 'MD200T_CONTROLLER_ID 범위 오류: 1~253 필요')
        return
    if not math.isfinite(MD200T_FEEDBACK_HZ) or not 0 < MD200T_FEEDBACK_HZ <= 10:
        log('ENC', 'MD200T_FEEDBACK_HZ 범위 오류: 0 초과 10 이하 필요')
        return
    period = 1.0 / MD200T_FEEDBACK_HZ
    bus = None
    last_console = 0.0
    settings = {}
    try:
        bus = can.interface.Bus(channel=CAN_CHANNEL, bustype='socketcan',
            can_filters=[{'can_id': 0x700 | MD200T_CONTROLLER_ID,
                          'can_mask': 0x7FF, 'extended': False}])
        log('ENC', f'MDH80 직경={MD_WHEEL_DIAMETER_M}m, '
            f'거리보정={MD_ODOM_CALIBRATED}, 경로사용={MD_ODOM_USE_FOR_ROUTE}; '
            '설정값 쓰기 없이 위치 조회 시작')
        # Read settings (no writes). 제어기가 늦게 켜질 수 있으므로 PID46 응답까지 1초마다 재시도.
        attempt = 0
        while 46 not in settings:
            for pid in (1, 46, 79, 156):
                if pid in settings:
                    continue
                if not is_running or md200t_feedback_stop.is_set():
                    return
                bus.send(can.Message(arbitration_id=MD200T_CONTROLLER_ID,
                    data=[4, pid, 0, 0, 0, 0, 0, 0], is_extended_id=False), timeout=0.05)
                deadline = time.monotonic() + MD200T_REPLY_TIMEOUT
                while not md200t_feedback_stop.is_set():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    msg = bus.recv(timeout=remaining)
                    if msg is not None and not msg.is_extended_id and not msg.is_remote_frame and not msg.is_error_frame:
                        data = msg.data
                        length = 3 if pid == 156 else 2
                        if msg.arbitration_id == (0x700 | MD200T_CONTROLLER_ID) and len(data) >= length and data[0] == pid:
                            value = int.from_bytes(data[1:length], 'little')
                            settings[pid] = value
                            DATA_LOG.event('ENC_SETTING', f'PID={pid}, value={value}')
                            log('ENC', f'현재 PID {pid} = {value} (읽기 전용)')
                            break
                if md200t_feedback_stop.wait(0.03):
                    return
            if 46 in settings:
                break
            attempt += 1
            if attempt == 1 or attempt % 30 == 0:
                log('ENC', f'PID46 응답 없음: 모터 컨트롤러 응답 대기 중 (재시도 {attempt}회)')
            if md200t_feedback_stop.wait(1.0) or not is_running:
                return
        if settings.get(46) != 1:
            log('ENC', 'PID46=1 확인 안 됨: 홀센서 기준일 수 있음. 반환 단위 실측 필요')
        if MD_ODOM_AUTO_METERS and not md200t_odom.calibrated:
            if settings.get(46) == 1:
                md200t_odom.configure_nominal(1024, 'MDH80_encoder_1024CPR_nominal')
                log('ENC', 'MDH80 공칭 1024CPR로 m 표시 활성 (추가 x4 없음)')
            elif settings.get(46) == 0:
                md200t_odom.configure_nominal(60, 'MDH80_hall_20p_60CPR_nominal')
                log('ENC', '홀센서 기준: MDH80 20극/60카운트로 m 표시 활성')
            if settings.get(79) not in (None, 0, 9):
                log('ENC', f"PID79={settings[79]}: MDH80 타입(9)과 다름. 실제 모터 설정 확인 필요")
        DATA_LOG.event('ENC_CONFIG', json.dumps(settings))
        while is_running and not md200t_feedback_stop.is_set():
            started = time.monotonic()
            # Drain prior responses; bounded so traffic cannot stall polling.
            for _ in range(64):
                if bus.recv(timeout=0.0) is None:
                    break
            bus.send(can.Message(arbitration_id=MD200T_CONTROLLER_ID,
                data=[4, MD200T_POSI_PID, 0, 0, 0, 0, 0, 0], is_extended_id=False), timeout=0.05)
            pair = {}
            deadline = started + min(MD200T_REPLY_TIMEOUT, period * 0.8)
            while len(pair) < 2 and is_running and not md200t_feedback_stop.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                msg = bus.recv(timeout=remaining)
                if msg is None:
                    break
                parsed = md200t_parse_position(msg, MD200T_CONTROLLER_ID)
                if parsed is not None and parsed[0] not in pair:
                    pair[parsed[0]] = parsed[1]
            now = time.monotonic()
            if len(pair) == 2:
                reason = md200t_odom.update_pair(pair[0], pair[1], now)
                if reason in ('gap_rebaseline', 'jump_rebaseline'):
                    DATA_LOG.event('ENC_REBASELINE', reason)
            snap = md200t_odom.snapshot(now)
            if len(pair) != 2:
                # Do not repeat the previous sample's delta in CSV timeout rows.
                snap['delta1'] = snap['delta2'] = 0
            DATA_LOG.write('encoder', **snap, pair_ok=int(len(pair) == 2),
                pid46=settings.get(46), motor_type=settings.get(79), enc_ppr=settings.get(156),
                use_for_route=int(MD_ODOM_USE_FOR_ROUTE))
            if now - last_console >= 2.0:
                if snap['travel_m'] is None:
                    distance = 'm 환산 대기(위치 기준 미확인)'
                elif snap['calibrated']:
                    distance = f"누적={snap['travel_m']:.3f}m (실측보정)"
                else:
                    distance = (f"바퀴평균누적={snap['wheel_mean_travel_m']:.3f}m "
                                f"중심이동추정={snap['travel_m']:.3f}m (공칭)")
                log('ENC', f"M1={snap['raw1']} M2={snap['raw2']} "
                    f"카운트변화합=({snap['counts1']},{snap['counts2']}) "
                    f"{distance} state={snap['reason']}")
                last_console = now
            md200t_feedback_stop.wait(max(0.0, period - (time.monotonic() - started)))
    except Exception as e:
        log('ENC', f'MD200T 위치 조회 중단: {e}')
        DATA_LOG.event('ENC_ERROR', str(e))
    finally:
        if bus is not None:
            bus.shutdown()


def read_encoder():
    """No fake motion. Route opt-in requires calibrated, fresh paired samples."""
    return md200t_odom.consume(time.monotonic(), MD_ODOM_USE_FOR_ROUTE)

atexit.register(md200t_feedback_stop.set)


def read_imu():
    global IMU_SENSOR

    if IMU_SENSOR is None:
        return {
            "valid": False,
            "error": "IMU_SENSOR is None",
            "yaw_rad": 0.0,
            "imu_yaw_deg": 0.0,
            "imu_yaw_360_deg": 0.0,
            "enu_yaw_raw_deg": 0.0,
            "enu_yaw_raw_360_deg": 0.0,
            "enu_yaw_deg": 0.0,
            "enu_yaw_360_deg": 0.0,
            "yaw_offset_deg": 0.0,
        }

    return IMU_SENSOR.read()


def read_gps_real():
    # GPS 읽기 스레드(gps_reader_thread)가 갱신한 최신값 반환
    with gps_lock:
        return dict(gps_latest)


# ============================================================
# GPS 직결 수신 (gps_read.py NMEA 파싱 통합)
# ============================================================
def _nmea_to_decimal(raw_value, direction):
    if not raw_value or not direction:
        return None
    value = float(raw_value)
    degrees = int(value // 100)
    minutes = value - degrees * 100
    decimal = degrees + minutes / 60.0
    if direction in ("S", "W"):
        decimal *= -1
    return decimal


def gps_reader_thread():
    """Nano 통합 송신기에서 GPS JSON(UDP 5006)을 수신해 gps_latest 갱신."""
    global gps_latest

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if not bind_with_retry(sock, GPS_RECV_PORT, "GPS(UDP)"):
        sock.close()
        return

    sock.settimeout(1.0)
    log("GPS", f"UDP 수신 대기 0.0.0.0:{GPS_RECV_PORT} (Nano → Orin)")
    DATA_LOG.event("GPS", f"UDP 수신 대기 port={GPS_RECV_PORT}")

    last_status_log = 0.0
    rx_count = 0

    while is_running:
        try:
            packet, addr = sock.recvfrom(4096)
        except socket.timeout:
            continue
        except Exception as e:
            if is_running:
                log("GPS", f"UDP 수신 오류: {e}")
            continue

        try:
            obj = json.loads(packet.decode("utf-8"))

            # Nano gps_send.py / sensor_send.py 전송 포맷
            fix = bool(obj.get("fix", False))
            lat = _f(obj.get("latitude"))
            lon = _f(obj.get("longitude"))
            speed_kmh = _f(obj.get("speed_kmh"))
            speed_knots = _f(obj.get("speed_knots"))
            course = _f(obj.get("course"))

            valid = fix and lat is not None and lon is not None
            speed_mps = (
                speed_kmh / 3.6 if speed_kmh is not None
                else (speed_knots * 0.514444 if speed_knots is not None else None)
            )

            with gps_lock:
                gps_latest = {
                    "lat": lat if valid else 0.0,
                    "lon": lon if valid else 0.0,
                    "valid": valid,
                    "speed_mps": speed_mps,
                    "course_deg": course,
                    "rx_time": time.time(),
                }

            DATA_LOG.write(
                "gps",
                sentence="UDP_RMC",
                lat=lat if lat is not None else "",
                lon=lon if lon is not None else "",
                valid=int(valid),
                fix_q="",
                sats="",
                hdop="",
                rmc_status="A" if valid else "V",
                speed_mps=round(speed_mps, 3) if speed_mps is not None else "",
                course_deg=course if course is not None else "",
            )

            rx_count += 1
            now = time.time()
            if now - last_status_log >= 1.0:
                if valid:
                    log(
                        "GPS",
                        f"RX#{rx_count} FIX lat={lat:.7f}, lon={lon:.7f}, "
                        f"speed={speed_mps if speed_mps is not None else 0.0:.2f}m/s, "
                        f"course={course if course is not None else 0.0:.1f}° "
                        f"from={addr[0]}"
                    )
                else:
                    log("GPS", f"RX#{rx_count} NO FIX (Nano GPS 수신 중) from={addr[0]}")
                last_status_log = now

        except (json.JSONDecodeError, UnicodeDecodeError, TypeError, ValueError) as e:
            log("GPS", f"패킷 파싱 오류: {e}")
            DATA_LOG.event("GPS", f"패킷 파싱 오류: {e}")

    sock.close()
    log("GPS", "UDP 수신 스레드 종료")


def imu_receiver_thread():
    """Nano imu_read.py가 보내는 raw registers(5005) 수신 → imu_recv_registers 갱신."""
    global imu_recv_registers, imu_recv_time
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if not bind_with_retry(sock, IMU_RECV_PORT, "IMU(UDP)"):
        sock.close()
        return
    sock.settimeout(1.0)
    log("IMU", f"UDP 수신 대기 0.0.0.0:{IMU_RECV_PORT} (Nano → Orin)")
    DATA_LOG.event("IMU", f"UDP 수신 대기 port={IMU_RECV_PORT}")
    last_status_log = 0.0
    rx_count = 0
    while is_running:
        try:
            data, _ = sock.recvfrom(256)
        except socket.timeout:
            continue
        except Exception:
            continue
        try:
            obj = json.loads(data.decode("utf-8"))
            regs = obj.get("regs")
            if isinstance(regs, list) and len(regs) >= 3:
                r0, r1, r2 = int(regs[0]), int(regs[1]), int(regs[2])
                with imu_recv_lock:
                    imu_recv_registers = [r0, r1, r2]
                    imu_recv_time = time.time()
                # IMU 원본 (보정 전 각도)
                rr, rp, ry = to_int16(r0), to_int16(r1), to_int16(r2)
                roll_deg = rr / 32768.0 * 180.0
                pitch_deg = rp / 32768.0 * 180.0
                yaw_deg = ry / 32768.0 * 180.0
                DATA_LOG.write("imu", raw_roll=rr, raw_pitch=rp, raw_yaw=ry,
                               roll_deg=round(roll_deg, 3),
                               pitch_deg=round(pitch_deg, 3),
                               yaw_deg=round(yaw_deg, 3))

                rx_count += 1
                now = time.time()
                if now - last_status_log >= 1.0:
                    log(
                        "IMU",
                        f"RX#{rx_count} roll={roll_deg:.2f}°, "
                        f"pitch={pitch_deg:.2f}°, yaw={yaw_deg:.2f}° "
                        f"raw={[r0, r1, r2]}"
                    )
                    last_status_log = now
        except Exception as e:
            log("IMU", f"패킷 처리 오류: {e}")
            continue
    sock.close()
    log("IMU", "UDP 수신 스레드 종료")


def read_yolo():
    return {
        "steer_cmd": 0.0,
        "crosswalk_detected": False,
        "stop_line_detected": False,
        "pedestrian_detected": False,
        "traffic_light_state": "unknown",
    }


def estimate_pose(prev_x, prev_y, prev_yaw, enc, imu):
    ds = enc.get("delta_dist_m", 0.0)

    if USE_IMU_YAW_FOR_POSE and imu.get("valid", False):
        yaw = imu.get("yaw_rad", prev_yaw)
    else:
        yaw = prev_yaw

    x = prev_x + ds * math.cos(yaw)
    y = prev_y + ds * math.sin(yaw)

    return x, y, yaw


def yolo_to_steer(yolo_output):
    return yolo_output.get("steer_cmd", 0.0)


def send_can_state(drive_state, crosswalk_state, dry_run=False):
    if dry_run:
        return


def send_to_stm(target_speed, steer_cmd, dry_run=False):
    if dry_run:
        return


# ============================================================
# Crosswalk / Event Logic
# ============================================================

def detect_crosswalk_nearby(gps, crosswalks, done_set, current_cum_dist):
    if not gps.get("valid", False):
        return None

    lat = gps["lat"]
    lon = gps["lon"]

    candidate = None
    candidate_d = float("inf")

    for cw in crosswalks:
        if cw["cw_id"] in done_set:
            continue

        cw_cum = cw.get("cum_dist_m")

        if cw_cum is not None:
            lower = current_cum_dist - CROSSWALK_ROUTE_BACK_MARGIN_M
            upper = current_cum_dist + CROSSWALK_ROUTE_LOOKAHEAD_M

            if not (lower <= cw_cum <= upper):
                continue

        d = haversine_m(lat, lon, cw["lat"], cw["lon"])

        if d <= cw["radius_m"] and d < candidate_d:
            candidate = cw
            candidate_d = d

    return candidate


def crosswalk_entry_condition(active_crosswalk=None, gps=None, yolo=None):
    if active_crosswalk is None:
        return True

    event_type = active_crosswalk.get("event_type", "crosswalk")

    if event_type == "road_entry":
        return True

    return True


def run_crosswalk_logic(active_crosswalk=None, gps=None, yolo=None, elapsed_time=0.0):
    target_speed = decide_crosswalk_speed(active_crosswalk)
    max_time = get_crosswalk_duration(active_crosswalk)
    finished = elapsed_time >= max_time

    return {
        "finished": finished,
        "target_speed": target_speed,
    }


# ============================================================
# IMU Startup Auto Alignment
# ============================================================

def auto_align_imu_to_path(
    imu_sensor,
    target_path_yaw_rad,
    wait_sec=IMU_ALIGN_WAIT_SEC,
    sample_count=IMU_ALIGN_SAMPLE_COUNT,
    sample_interval_sec=IMU_ALIGN_SAMPLE_INTERVAL_SEC,
):
    """
    시작 시 현재 IMU 방향을 현재 path_yaw와 같다고 보고 offset을 계산한다.

    계산:
        target_path_yaw_deg = path yaw
        imu_enu_raw_deg = imu_yaw_to_enu_deg(imu_raw_yaw)
        offset = target_path_yaw_deg - imu_enu_raw_deg

    적용:
        corrected_enu_yaw = imu_enu_raw_deg + offset

    결과:
        시작 시 yaw_err = path_yaw - corrected_enu_yaw ~= 0
    """

    if imu_sensor is None:
        print("[ALIGN] skipped: IMU sensor is None")
        return 0.0

    if not imu_sensor.enabled:
        print("[ALIGN] skipped: IMU disabled")
        return 0.0

    if not imu_sensor.connected:
        print("[ALIGN] skipped: IMU not connected")
        return 0.0

    target_path_yaw_deg = wrap_deg_180(rad_to_deg(target_path_yaw_rad))

    print("==============================================")
    print("[ALIGN] Startup IMU auto-alignment")
    print("[ALIGN] 현재 IMU 방향을 현재 경로 yaw와 같다고 간주합니다.")
    print("[ALIGN] IMU를 움직이지 말고 잠시 기다리세요.")
    print(f"[ALIGN] target_path_yaw = {target_path_yaw_deg:.2f} deg")
    print("==============================================")

    start_time = time.time()
    samples_raw_enu = []
    samples_imu_raw = []

    while time.time() - start_time <= wait_sec:
        imu = imu_sensor.read()

        if imu.get("valid", False):
            samples_raw_enu.append(imu.get("enu_yaw_raw_deg", 0.0))
            samples_imu_raw.append(imu.get("imu_yaw_deg", 0.0))

            print(
                f"[ALIGN] sample {len(samples_raw_enu):02d}/{sample_count}: "
                f"imu_raw={imu.get('imu_yaw_deg', 0.0):.2f} deg, "
                f"enu_raw={imu.get('enu_yaw_raw_deg', 0.0):.2f} deg"
            )

            if len(samples_raw_enu) >= sample_count:
                break

        time.sleep(sample_interval_sec)

    if not samples_raw_enu:
        print("[ALIGN] failed: no valid IMU samples. yaw_offset_deg remains 0.0")
        DATA_LOG.event("IMU_ALIGN", "실패: 유효 샘플 없음 → offset=0")
        imu_sensor.set_yaw_offset_deg(0.0)
        return 0.0

    imu_enu_raw_avg_deg = mean_angle_deg(samples_raw_enu)
    imu_raw_avg_deg = mean_angle_deg(samples_imu_raw)

    offset_deg = wrap_deg_180(target_path_yaw_deg - imu_enu_raw_avg_deg)

    imu_sensor.set_yaw_offset_deg(offset_deg)

    corrected_enu_deg = wrap_deg_180(imu_enu_raw_avg_deg + offset_deg)
    initial_error_deg = wrap_deg_180(target_path_yaw_deg - corrected_enu_deg)

    print("==============================================")
    print("[ALIGN] Result")
    print(f"[ALIGN] imu_raw_avg       = {imu_raw_avg_deg:.2f} deg")
    print(f"[ALIGN] imu_enu_raw_avg   = {imu_enu_raw_avg_deg:.2f} deg")
    print(f"[ALIGN] target_path_yaw   = {target_path_yaw_deg:.2f} deg")
    print(f"[ALIGN] yaw_offset_deg    = {offset_deg:.2f} deg")
    print(f"[ALIGN] corrected_enu_yaw = {corrected_enu_deg:.2f} deg")
    print(f"[ALIGN] initial_yaw_error = {initial_error_deg:.2f} deg")
    print("==============================================")

    # 정렬 결과
    DATA_LOG.event("IMU_ALIGN",
                   f"n={len(samples_raw_enu)} imu_raw_avg={imu_raw_avg_deg:.2f} "
                   f"target_path_yaw={target_path_yaw_deg:.2f} offset={offset_deg:.2f}")

    return offset_deg


# ============================================================
# CLI
# ============================================================

def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="KNU autonomous route runner for Valhalla generated waypoints."
    )

    parser.add_argument(
        "--leg",
        choices=["outbound", "return"],
        default="outbound",
        help="Route leg selection: outbound=START->VIA->GOAL, return=GOAL->VIA->START",
    )

    parser.add_argument(
        "--path-csv",
        default=None,
        help="Override path CSV file.",
    )

    parser.add_argument(
        "--trigger-csv",
        default=None,
        help="Override trigger CSV file.",
    )

    parser.add_argument(
        "--crosswalk-csv",
        default=CROSSWALK_CSV,
        help="Crosswalk/event CSV file.",
    )

    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Use simulated GPS along route and do not send actuator commands.",
    )

    parser.add_argument(
        "--sim-speed",
        type=float,
        default=1.0,
        help="Simulated GPS speed in m/s for dry-run.",
    )

    parser.add_argument(
        "--export-event-map",
        action="store_true",
        help="Export crosswalk mapping CSV for selected leg.",
    )

    parser.add_argument(
        "--disable-imu",
        action="store_true",
        help="Disable Modbus IMU (실내 테스트 시 사용).",
    )

    parser.add_argument(
        "--disable-gps",
        action="store_true",
        help="Disable GPS (실내 테스트 시 사용). 경로이탈/헤딩 안전정지 비활성.",
    )

    parser.add_argument(
        "--imu-port",
        default=IMU_PORT,
        help="Modbus IMU serial port.",
    )

    parser.add_argument(
        "--imu-baudrate",
        type=int,
        default=IMU_BAUDRATE,
        help="Modbus IMU baudrate.",
    )

    parser.add_argument(
        "--imu-slave-id",
        type=lambda x: int(x, 0),
        default=IMU_SLAVE_ID,
        help="Modbus IMU slave id. Example: 0x50",
    )

    parser.add_argument(
        "--imu-timeout",
        type=float,
        default=IMU_TIMEOUT,
        help="Modbus IMU timeout seconds.",
    )

    parser.add_argument(
        "--heading-warn-deg",
        type=float,
        default=HEADING_WARN_DEG,
        help="Heading mismatch warning threshold in degrees.",
    )

    parser.add_argument(
        "--heading-stop-deg",
        type=float,
        default=HEADING_STOP_DEG,
        help="Heading error (deg) that STOPS the motor when sustained. Sends 'STOP' to Orin.",
    )

    parser.add_argument(
        "--route-deviation-stop-m",
        type=float,
        default=ROUTE_DEVIATION_STOP_M,
        help="Distance(m) off the route that STOPS the motor when sustained. Sends 'STOP' to Orin.",
    )

    parser.add_argument(
        "--imu-yaw-offset-deg",
        type=float,
        default=0.0,
        help="Manual IMU yaw offset in deg. corrected_enu = raw_enu + offset. Auto-align can overwrite this.",
    )

    parser.add_argument(
        "--imu-auto-align",
        dest="imu_auto_align",
        action="store_true",
        default=DEFAULT_IMU_AUTO_ALIGN,
        help="Enable startup IMU auto-alignment. Default: enabled.",
    )

    parser.add_argument(
        "--no-imu-auto-align",
        dest="imu_auto_align",
        action="store_false",
        help="Disable startup IMU auto-alignment.",
    )

    parser.add_argument(
        "--imu-align-wait-sec",
        type=float,
        default=IMU_ALIGN_WAIT_SEC,
        help="Max wait time for startup IMU alignment samples.",
    )

    parser.add_argument(
        "--imu-align-samples",
        type=int,
        default=IMU_ALIGN_SAMPLE_COUNT,
        help="Number of valid IMU samples used for startup alignment.",
    )

    # Orin 도착 신호 (최종 도착 → 책 모드)
    parser.add_argument(
        "--orin-ip",
        default=ORIN_IP,
        help="Orin Nano IP for arrival(book-mode) signal. Default: %(default)s",
    )

    parser.add_argument(
        "--arrival-port",
        type=int,
        default=ARRIVAL_PORT,
        help="Orin arrival UDP port (must match vlm_unified ARRIVAL_PORT).",
    )

    parser.add_argument(
        "--no-arrival-signal",
        dest="send_arrival",
        action="store_false",
        default=True,
        help="Do NOT send arrival(book-mode) signal to Orin on mission done.",
    )

    # 웹 명령 서버 (출발 / 대출·반납 완료)
    parser.add_argument(
        "--web-port",
        type=int,
        default=WEB_CMD_PORT,
        help="HTTP port to receive web commands (/start, /complete). Default: %(default)s",
    )

    parser.add_argument(
        "--auto-start",
        action="store_true",
        default=False,
        help="Skip waiting for web /start (start driving immediately). For testing.",
    )

    return parser.parse_args(argv)


def resolve_files(args):
    if args.path_csv:
        path_csv = args.path_csv
    else:
        if args.leg == "outbound":
            path_csv = OUTBOUND_PATH_CSV
        else:
            path_csv = RETURN_PATH_CSV

    if args.trigger_csv:
        trigger_csv = args.trigger_csv
    else:
        if args.leg == "outbound":
            trigger_csv = OUTBOUND_TRIGGER_CSV
        else:
            trigger_csv = RETURN_TRIGGER_CSV

    crosswalk_csv = args.crosswalk_csv

    if args.leg == "outbound":
        event_map_csv = "outbound_event_map.csv"
    else:
        event_map_csv = "return_event_map.csv"

    return path_csv, trigger_csv, crosswalk_csv, event_map_csv


# ============================================================
# Main
# ============================================================

def run_route_mission(args):
    global IMU_SENSOR, route_snap

    path_csv, trigger_csv, crosswalk_csv, event_map_csv = resolve_files(args)

    print("==============================================")
    print(" KNU Autonomous Route Runner")
    print("==============================================")
    print(f"[CFG] leg             : {args.leg}")
    print(f"[CFG] path_csv        : {path_csv}")
    print(f"[CFG] trigger_csv     : {trigger_csv}")
    print(f"[CFG] crosswalk_csv   : {crosswalk_csv}")
    print(f"[CFG] dry_run         : {args.dry_run}")
    print(f"[CFG] sim_speed       : {args.sim_speed:.2f} m/s")
    print(f"[CFG] imu_disabled    : {args.disable_imu}")
    print(f"[CFG] imu_port        : {args.imu_port}")
    print(f"[CFG] imu_baudrate    : {args.imu_baudrate}")
    print(f"[CFG] imu_slave_id    : {hex(args.imu_slave_id)}")
    print(f"[CFG] imu_yaw_offset  : {args.imu_yaw_offset_deg:.2f} deg")
    print(f"[CFG] imu_auto_align  : {args.imu_auto_align}")
    print(f"[CFG] heading_warn    : {args.heading_warn_deg:.1f} deg")
    print(f"[CFG] orin_ip         : {args.orin_ip}")
    print(f"[CFG] arrival_port    : {args.arrival_port}")
    print(f"[CFG] send_arrival    : {args.send_arrival}")
    print("==============================================")

    path_rows = load_path_csv(path_csv)
    trigger_rows = load_triggers(trigger_csv)
    crosswalks = load_crosswalks(crosswalk_csv)

    if not path_rows:
        _real_print("[ERROR] path_rows is empty")
        DATA_LOG.event("ROUTE", f"경로 CSV 없음/비어있음: {path_csv}")
        return

    crosswalks = attach_crosswalks_to_path(crosswalks, path_rows)

    print(f"[OK] loaded path: {path_csv}, points={len(path_rows)}, length_m={path_rows[-1]['cum_dist_m']:.2f}")
    print(f"[OK] loaded triggers: {len(trigger_rows)}")
    print(f"[OK] loaded crosswalk/events: {len(crosswalks)}")
    # 경로 정보
    DATA_LOG.event("ROUTE", f"path={path_csv} points={len(path_rows)} "
                            f"length_m={path_rows[-1]['cum_dist_m']:.2f} crosswalks={len(crosswalks)}")

    print_crosswalk_mapping(crosswalks)

    if args.export_event_map:
        maybe_export_crosswalk_mapping(crosswalks, event_map_csv)

    via_info = find_via_nearest(path_rows)
    via_logged = False

    if via_info is not None:
        print(
            f"[OK] VIA nearest on {args.leg}: "
            f"idx={via_info['idx']}, "
            f"cum_m={via_info['cum_dist_m']:.2f}, "
            f"dist_m={via_info['dist_m']:.2f}"
        )

    # --------------------------------------------------------
    # IMU initialize
    # --------------------------------------------------------
    IMU_SENSOR = ModbusIMU(
        port=args.imu_port,
        baudrate=args.imu_baudrate,
        slave_id=args.imu_slave_id,
        address=IMU_RPY_ADDR,
        timeout=args.imu_timeout,
        enabled=(not args.disable_imu),
        yaw_offset_deg=args.imu_yaw_offset_deg,
    )

    if not args.disable_imu:
        IMU_SENSOR.connect()
        print(
            "[INFO] IMU yaw convention: "
            "IMU North=0, West=+90, East=+270 -> raw ENU yaw = IMU yaw + 90 deg"
        )
        print("[INFO] corrected ENU yaw = raw ENU yaw + yaw_offset_deg")
    else:
        print("[INFO] IMU disabled by CLI")

    # --------------------------------------------------------
    # GPS simulator initialize
    # --------------------------------------------------------
    if args.dry_run:
        gps_player = SimGpsPlayer(path_rows, speed_mps=args.sim_speed)
    else:
        gps_player = None

    x, y, yaw = 0.0, 0.0, 0.0
    nearest_idx = 0

    # --------------------------------------------------------
    # Startup route index decision for alignment target
    # --------------------------------------------------------
    if args.dry_run and gps_player is not None:
        gps0 = gps_player.read()

        if gps0.get("valid", False):
            nearest_idx = find_nearest_path_index_gps(
                gps0["lat"],
                gps0["lon"],
                path_rows,
                last_idx=0,
            )
            print(
                f"[INIT] initial dry-run GPS idx={nearest_idx}, "
                f"cum={path_rows[nearest_idx]['cum_dist_m']:.2f}m"
            )
    else:
        gps0 = read_gps_real()

        if USE_GPS_FOR_ROUTE_INDEX and gps0.get("valid", False):
            nearest_idx = find_nearest_path_index_gps(
                gps0["lat"],
                gps0["lon"],
                path_rows,
                last_idx=0,
            )
            print(
                f"[INIT] initial real GPS idx={nearest_idx}, "
                f"cum={path_rows[nearest_idx]['cum_dist_m']:.2f}m"
            )
        else:
            nearest_idx = 0
            print("[INIT] no valid initial GPS. Using path idx=0 for IMU alignment")

    nearest_idx = max(0, min(nearest_idx, len(path_rows) - 1))
    initial_path_yaw_rad = path_rows[nearest_idx]["yaw_rad"]

    print(
        f"[INIT] alignment target idx={nearest_idx}, "
        f"cum={path_rows[nearest_idx]['cum_dist_m']:.2f}m, "
        f"path_yaw={rad_to_deg(initial_path_yaw_rad):.2f}deg"
    )

    # --------------------------------------------------------
    # IMU Startup Auto Alignment
    # --------------------------------------------------------
    if args.imu_auto_align and not args.disable_imu:
        auto_align_imu_to_path(
            imu_sensor=IMU_SENSOR,
            target_path_yaw_rad=initial_path_yaw_rad,
            wait_sec=args.imu_align_wait_sec,
            sample_count=args.imu_align_samples,
            sample_interval_sec=IMU_ALIGN_SAMPLE_INTERVAL_SEC,
        )
    elif not args.disable_imu:
        print(
            f"[ALIGN] auto-align disabled. "
            f"Using manual yaw_offset_deg={args.imu_yaw_offset_deg:.2f} deg"
        )

    # --------------------------------------------------------
    # FSM initialize
    # --------------------------------------------------------
    # 처음에는 출발 대기(모터 정지). 웹 /start 또는 --auto-start 로 주행 시작.
    if args.auto_start:
        drive_state = DriveState.DRIVE_ROUTE
        print("[INIT] --auto-start → 즉시 주행 시작")
        DATA_LOG.event("ROUTE_START", "auto-start")
        if args.send_arrival:
            # vlm emergency_stop 해제 (모터 기동)
            send_arrival_to_orin(args.orin_ip, args.arrival_port, "START")
            print("[INIT] vlm에 START 전송 (estop 해제)")
    else:
        drive_state = DriveState.WAIT_START
        print("[INIT] 출발 대기 상태 (웹 /start 신호를 기다립니다, 모터 정지)")
    crosswalk_state = CrosswalkState.CW_NONE

    active_crosswalk = None
    completed_crosswalks = set()
    crosswalk_start_time = None
    stop_start_time = None

    dt = 1.0 / LOOP_HZ
    last_debug_time = 0.0
    last_heading_warn_time = 0.0
    heading_warn_period = 1.0

    # 정지(heading 오차 + 경로 이탈) 상태 추적
    stop_bad_start = None        # 정지 조건이 시작된 시각
    heading_stop_sent = False    # Orin에 STOP을 보냈는지
    heading_stop = False         # 현재 정지 상태

    # 웹 명령 서버 시작
    web_srv = start_web_server(args.web_port)

    print("[RUN] mission started")

    try:
        while True:
            now = time.time()

            enc = read_encoder()
            imu = read_imu()

            if args.disable_gps:
                gps = {"valid": False}          # GPS 비활성 → 항상 invalid
            elif args.dry_run:
                gps = gps_player.read()
            else:
                gps = read_gps_real()

            yolo = read_yolo()

            # ----------------------------------------------------
            # 출발 대기: 모터 정지, 웹 /start 수신 시 주행 시작
            # ----------------------------------------------------
            if drive_state == DriveState.WAIT_START:
                route_snap = {"state": "WAIT_START"}
                send_can_state(drive_state, crosswalk_state, dry_run=args.dry_run)
                send_to_stm(0.0, 0.0, dry_run=args.dry_run)
                if web_consume_start():
                    if args.send_arrival:
                        send_arrival_to_orin(args.orin_ip, args.arrival_port, "START")
                    drive_state = DriveState.DRIVE_ROUTE
                    log("WEB", "출발 신호 수신 → 주행 시작")
                    DATA_LOG.event("ROUTE_START", "web start")
                else:
                    time.sleep(dt)
                    continue

            # ----------------------------------------------------
            # 대출/반납 완료 대기: 책 모드 + 모터 정지, /complete 시 복귀
            # ----------------------------------------------------
            if drive_state == DriveState.WAIT_COMPLETE:
                route_snap = {"state": "WAIT_COMPLETE"}
                send_can_state(drive_state, crosswalk_state, dry_run=args.dry_run)
                send_to_stm(0.0, 0.0, dry_run=args.dry_run)
                if web_consume_complete():
                    if args.send_arrival:
                        # 카메라 주행 전환 + 일반도로 모드 복귀
                        send_arrival_to_orin(args.orin_ip, args.arrival_port, "RESET")
                    log("WEB", "대출/반납 완료 수신 → 주행 복귀")
                    break
                else:
                    time.sleep(dt)
                    continue

            x, y, yaw = estimate_pose(x, y, yaw, enc, imu)

            # ----------------------------------------------------
            # Update nearest route index
            # ----------------------------------------------------
            if drive_state in [
                DriveState.DRIVE_ROUTE,
                DriveState.APPROACH_CROSSWALK,
                DriveState.ROUTE_RESUME,
            ]:
                if USE_GPS_FOR_ROUTE_INDEX and gps.get("valid", False):
                    nearest_idx = find_nearest_path_index_gps(
                        gps["lat"],
                        gps["lon"],
                        path_rows,
                        last_idx=nearest_idx,
                    )
                else:
                    nearest_idx = find_nearest_path_index_xy(
                        x,
                        y,
                        path_rows,
                        last_idx=nearest_idx,
                    )

            nearest_idx = max(0, min(nearest_idx, len(path_rows) - 1))

            current_cum_dist = path_rows[nearest_idx]["cum_dist_m"]
            remaining_dist = path_rows[-1]["cum_dist_m"] - current_cum_dist
            trigger_type = find_active_trigger(nearest_idx, trigger_rows)

            # 경로 이탈 거리(cross-track): 현재 GPS와 경로 최근접점의 거리
            if gps.get("valid", False):
                route_dev_m = haversine_m(
                    gps["lat"], gps["lon"],
                    path_rows[nearest_idx]["lat"], path_rows[nearest_idx]["lon"],
                )
            else:
                route_dev_m = 0.0

            # ----------------------------------------------------
            # Heading check using corrected IMU yaw vs path yaw
            # ----------------------------------------------------
            path_yaw_rad = path_rows[nearest_idx]["yaw_rad"]

            if imu.get("valid", False):
                robot_yaw_rad = imu.get("yaw_rad", yaw)
                robot_yaw_source = "IMU"
            else:
                robot_yaw_rad = yaw
                robot_yaw_source = "ODOM"

            heading_error_rad = wrap_pi(path_yaw_rad - robot_yaw_rad)
            heading_error_deg = rad_to_deg(heading_error_rad)

            if (
                imu.get("valid", False)
                and abs(heading_error_deg) >= args.heading_warn_deg
                and now - last_heading_warn_time >= heading_warn_period
            ):
                last_heading_warn_time = now
                print(
                    f"[WARN] heading mismatch, "
                    f"err={heading_error_deg:.1f}deg, "
                    f"path_yaw={rad_to_deg(path_yaw_rad):.1f}deg, "
                    f"robot_enu_yaw={rad_to_deg(robot_yaw_rad):.1f}deg, "
                    f"imu_raw={imu.get('imu_yaw_deg', 0.0):.1f}deg, "
                    f"imu_enu_raw={imu.get('enu_yaw_raw_deg', 0.0):.1f}deg, "
                    f"offset={imu.get('yaw_offset_deg', 0.0):.1f}deg, "
                    f"idx={nearest_idx}, "
                    f"cum={current_cum_dist:.1f}m"
                )

            # ----------------------------------------------------
            # 정지 판정: heading 오차가 크거나 / 경로에서 많이 벗어나면
            # HEADING_STOP_HOLD_SEC 동안 지속 시 → Orin에 STOP → 모터 0
            # ----------------------------------------------------
            heading_bad = (
                not args.disable_imu
                and imu.get("valid", False)
                and abs(heading_error_deg) >= args.heading_stop_deg
            )
            deviation_bad = (
                not args.disable_gps
                and gps.get("valid", False)
                and route_dev_m >= args.route_deviation_stop_m
            )
            stop_bad = heading_bad or deviation_bad

            if stop_bad:
                if stop_bad_start is None:
                    stop_bad_start = now
                if now - stop_bad_start >= HEADING_STOP_HOLD_SEC:
                    heading_stop = True
                    if not heading_stop_sent:
                        if args.send_arrival:
                            send_arrival_to_orin(args.orin_ip, args.arrival_port, "STOP")
                        heading_stop_sent = True
                        reasons = []
                        if heading_bad:
                            reasons.append(f"heading {heading_error_deg:.1f}°")
                        if deviation_bad:
                            reasons.append(f"경로이탈 {route_dev_m:.1f}m")
                        print(f"[SAFETY] {' + '.join(reasons)} "
                              f"{HEADING_STOP_HOLD_SEC}s 지속 → 모터 정지(STOP)")
                        DATA_LOG.event("ROUTE_SAFETY_STOP", " + ".join(reasons))
            else:
                stop_bad_start = None
                if heading_stop_sent:
                    if args.send_arrival:
                        send_arrival_to_orin(args.orin_ip, args.arrival_port, "RESUME")
                    heading_stop_sent = False
                    print("[SAFETY] heading/경로 오차 정상 복귀 → 주행 재개(RESUME)")
                    DATA_LOG.event("ROUTE_SAFETY_RESUME", "heading/경로 오차 정상 복귀")
                heading_stop = False

            # ----------------------------------------------------
            # VIA detection log
            # ----------------------------------------------------
            if via_info is not None:
                via_gap = abs(current_cum_dist - via_info["cum_dist_m"])

                if via_gap <= VIA_DETECTION_RADIUS_M:
                    if (not VIA_LOG_ONCE) or (not via_logged):
                        print(
                            f"[EVENT] VIA reached/near, leg={args.leg}, "
                            f"idx={nearest_idx}, "
                            f"cum={current_cum_dist:.2f}m, "
                            f"via_idx={via_info['idx']}, "
                            f"via_cum={via_info['cum_dist_m']:.2f}m"
                        )
                        DATA_LOG.event("VIA", f"idx={nearest_idx} cum={current_cum_dist:.2f}m")
                        via_logged = True

            # ----------------------------------------------------
            # Default outputs
            # ----------------------------------------------------
            steer_cmd = yolo_to_steer(yolo)
            target_speed = decide_route_speed(trigger_type, remaining_dist)

            # ----------------------------------------------------
            # FSM
            # ----------------------------------------------------
            if drive_state == DriveState.DRIVE_ROUTE:
                cw = detect_crosswalk_nearby(
                    gps=gps,
                    crosswalks=crosswalks,
                    done_set=completed_crosswalks,
                    current_cum_dist=current_cum_dist,
                )

                if cw is not None:
                    active_crosswalk = cw
                    drive_state = DriveState.APPROACH_CROSSWALK
                    crosswalk_state = CrosswalkState.CW_READY

                    print(
                        f"[EVENT] approach cw_id={cw['cw_id']}, "
                        f"type={cw['event_type']}, "
                        f"note={cw['note']}, "
                        f"route_cum_m={cw['cum_dist_m']:.2f}, "
                        f"idx={cw['nearest_idx']}"
                    )
                    # GPS 기반 횡단보도 트리거 (트리거 순간 위치·실제 횡단보도까지 거리)
                    d_cw = haversine_m(gps["lat"], gps["lon"], cw["lat"], cw["lon"])
                    DATA_LOG.event("CW_APPROACH",
                                   f"cw_id={cw['cw_id']} type={cw['event_type']} "
                                   f"dist_to_cw={d_cw:.2f}m gps={gps['lat']:.7f},{gps['lon']:.7f}")

            elif drive_state == DriveState.APPROACH_CROSSWALK:
                if active_crosswalk is not None:
                    target_speed = active_crosswalk.get(
                        "approach_speed_mps",
                        CROSSWALK_APPROACH_SPEED,
                    )
                else:
                    target_speed = CROSSWALK_APPROACH_SPEED

                if crosswalk_entry_condition(active_crosswalk, gps, yolo):
                    if active_crosswalk is not None and active_crosswalk.get("stop_required", True):
                        drive_state = DriveState.STOPPED_FOR_CROSSWALK
                        crosswalk_state = CrosswalkState.CW_STOPPING
                        stop_start_time = now

                        print(f"[EVENT] stop for cw_id={active_crosswalk['cw_id']}")
                        DATA_LOG.event("CW_STOP", f"cw_id={active_crosswalk['cw_id']}")
                    else:
                        drive_state = DriveState.CROSSWALK
                        crosswalk_state = CrosswalkState.CW_CROSSING
                        crosswalk_start_time = now

                        if active_crosswalk is not None:
                            print(f"[EVENT] crossing start without stop cw_id={active_crosswalk['cw_id']}")
                        else:
                            print("[EVENT] crossing start without stop")
                        DATA_LOG.event("CW_CROSS",
                                       f"cw_id={active_crosswalk['cw_id'] if active_crosswalk else None} no-stop")

            elif drive_state == DriveState.STOPPED_FOR_CROSSWALK:
                target_speed = STOP_SPEED
                steer_cmd = 0.0

                if stop_start_time is None:
                    stop_start_time = now

                if now - stop_start_time >= STOP_HOLD_TIME:
                    drive_state = DriveState.CROSSWALK
                    crosswalk_state = CrosswalkState.CW_CROSSING
                    crosswalk_start_time = now

                    print(
                        f"[EVENT] crossing start cw_id="
                        f"{active_crosswalk['cw_id'] if active_crosswalk else 'None'}"
                    )
                    DATA_LOG.event("CW_CROSS",
                                   f"cw_id={active_crosswalk['cw_id'] if active_crosswalk else None}")

            elif drive_state == DriveState.CROSSWALK:
                if crosswalk_start_time is None:
                    crosswalk_start_time = now

                elapsed_time = now - crosswalk_start_time

                result = run_crosswalk_logic(
                    active_crosswalk=active_crosswalk,
                    gps=gps,
                    yolo=yolo,
                    elapsed_time=elapsed_time,
                )

                target_speed = result["target_speed"]
                steer_cmd = yolo_to_steer(yolo)

                if result["finished"]:
                    crosswalk_state = CrosswalkState.CW_DONE

                    if active_crosswalk is not None:
                        completed_crosswalks.add(active_crosswalk["cw_id"])
                        print(f"[EVENT] done cw_id={active_crosswalk['cw_id']}")
                        DATA_LOG.event("CW_DONE", f"cw_id={active_crosswalk['cw_id']}")

                    active_crosswalk = None
                    crosswalk_start_time = None
                    stop_start_time = None
                    drive_state = DriveState.ROUTE_RESUME

            elif drive_state == DriveState.ROUTE_RESUME:
                if USE_GPS_FOR_ROUTE_INDEX and gps.get("valid", False):
                    nearest_idx = find_nearest_path_index_gps(
                        gps["lat"],
                        gps["lon"],
                        path_rows,
                        last_idx=nearest_idx,
                    )
                else:
                    nearest_idx = find_nearest_path_index_xy(
                        x,
                        y,
                        path_rows,
                        last_idx=nearest_idx,
                    )

                crosswalk_state = CrosswalkState.CW_NONE
                drive_state = DriveState.DRIVE_ROUTE

            # ----------------------------------------------------
            # Mission done check
            # ----------------------------------------------------
            if remaining_dist < ARRIVAL_DISTANCE_M:
                drive_state = DriveState.MISSION_DONE
                crosswalk_state = CrosswalkState.CW_NONE
                target_speed = 0.0
                steer_cmd = 0.0

            # ----------------------------------------------------
            # heading 오차 정지: 모든 판단보다 우선해서 속도 0
            # ----------------------------------------------------
            if heading_stop:
                target_speed = 0.0
                steer_cmd = 0.0

            # ----------------------------------------------------
            # Output commands
            # ----------------------------------------------------
            send_can_state(drive_state, crosswalk_state, dry_run=args.dry_run)
            send_to_stm(target_speed, steer_cmd, dry_run=args.dry_run)

            # ----------------------------------------------------
            # route.csv (20Hz) + drive.csv용 스냅샷
            # ----------------------------------------------------
            active_id = active_crosswalk["cw_id"] if active_crosswalk else None
            route_snap = {
                "state": drive_state.name,
                "idx": nearest_idx,
                "dev": round(route_dev_m, 3),
                "heading_err": round(heading_error_deg, 2),
            }
            DATA_LOG.write(
                "route", t=now,
                state=drive_state.name, cw_state=crosswalk_state.name,
                idx=nearest_idx, cum=round(current_cum_dist, 3), remain=round(remaining_dist, 3),
                dev=round(route_dev_m, 3), trigger=trigger_type or "",
                gps_lat=gps.get("lat", ""), gps_lon=gps.get("lon", ""),
                gps_valid=int(bool(gps.get("valid", False))),
                path_yaw=round(rad_to_deg(path_yaw_rad), 2),
                robot_yaw=round(rad_to_deg(robot_yaw_rad), 2), yaw_src=robot_yaw_source,
                heading_err=round(heading_error_deg, 2),
                imu_valid=int(bool(imu.get("valid", False))),
                imu_raw_yaw=round(imu.get("imu_yaw_deg", 0.0), 2),
                imu_enu_corr=round(imu.get("enu_yaw_deg", 0.0), 2),
                imu_offset=round(imu.get("yaw_offset_deg", 0.0), 2),
                heading_bad=int(bool(heading_bad)), deviation_bad=int(bool(deviation_bad)),
                heading_stop=int(bool(heading_stop)),
                active_cw=active_id if active_id is not None else "",
                rr_target_speed=round(target_speed, 3),
            )

            # ----------------------------------------------------
            # Debug print
            # ----------------------------------------------------
            if now - last_debug_time >= DEBUG_PRINT_PERIOD:
                last_debug_time = now

                gps_text = "invalid"
                if gps.get("valid", False):
                    gps_text = f"{gps['lat']:.7f},{gps['lon']:.7f}"

                imu_text = "invalid"
                if imu.get("valid", False):
                    imu_text = (
                        f"raw={imu.get('imu_yaw_deg', 0.0):.1f}deg/"
                        f"{imu.get('imu_yaw_360_deg', 0.0):.1f}deg360, "
                        f"enu_raw={imu.get('enu_yaw_raw_deg', 0.0):.1f}deg, "
                        f"offset={imu.get('yaw_offset_deg', 0.0):.1f}deg, "
                        f"enu_corr={imu.get('enu_yaw_deg', 0.0):.1f}deg"
                    )

                print(
                    f"[DBG] leg={args.leg}, "
                    f"state={drive_state.name}, "
                    f"cw_state={crosswalk_state.name}, "
                    f"idx={nearest_idx}, "
                    f"cum={current_cum_dist:.1f}m, "
                    f"remain={remaining_dist:.1f}m, "
                    f"dev={route_dev_m:.1f}m, "
                    f"speed={target_speed:.2f}, "
                    f"steer={steer_cmd:.3f}, "
                    f"active_cw={active_id}, "
                    f"done={sorted(list(completed_crosswalks))}, "
                    f"gps={gps_text}, "
                    f"yaw_src={robot_yaw_source}, "
                    f"path_yaw={rad_to_deg(path_yaw_rad):.1f}deg, "
                    f"robot_yaw={rad_to_deg(robot_yaw_rad):.1f}deg, "
                    f"yaw_err={heading_error_deg:.1f}deg, "
                    f"imu={imu_text}"
                )

            # ----------------------------------------------------
            # Exit condition
            # ----------------------------------------------------
            if drive_state == DriveState.MISSION_DONE:
                send_to_stm(0.0, 0.0, dry_run=args.dry_run)

                # 도착 판정 순간 기록 (실제 정지 위치는 줄자로 따로 측정)
                end_gps = (f"{gps['lat']:.7f},{gps['lon']:.7f}"
                           if gps.get("valid", False) else "invalid")
                DATA_LOG.event("MISSION_DONE",
                               f"remain={remaining_dist:.2f}m idx={nearest_idx} "
                               f"goal={path_rows[-1]['lat']:.7f},{path_rows[-1]['lon']:.7f} "
                               f"gps={end_gps}")
                log("ROUTE", f"도착 판정 (remain={remaining_dist:.2f}m) — route.csv 기록 종료")

                # 최종 도착 → Orin(vlm_unified)에 'ARRIVED' 전송 → 책 모드 전환
                if args.send_arrival:
                    send_arrival_to_orin(args.orin_ip, args.arrival_port, ARRIVAL_MSG)

                print("[DONE] Mission complete")
                route_snap = {"state": "MISSION_DONE"}
                break

            time.sleep(dt)

    except KeyboardInterrupt:
        print()
        print("[STOP] KeyboardInterrupt")
        send_to_stm(0.0, 0.0, dry_run=args.dry_run)

    finally:
        if IMU_SENSOR is not None:
            IMU_SENSOR.close()
        print("[INFO] shutdown complete")


def _build_meta(route_args):
    """meta.json — 실험 재현용 파라미터 스냅샷."""
    return {
        "script": os.path.basename(__file__),
        "start_time_local": time.strftime("%Y-%m-%d %H:%M:%S"),
        "start_time_epoch": time.time(),
        "env": {k: os.environ.get(k) for k in
                ("DISABLE_GPS", "DISABLE_IMU", "AUTO_START", "LOG_DIR", "LOG_FRAME_FPS")},
        "route_args": vars(route_args),
        "vlm": {
            "model": OLLAMA_MODEL,
            "inference_timeout_s": INFERENCE_TIMEOUT,
            "analysis_interval_min_s": ANALYSIS_INTERVAL_MIN,
            "analysis_interval_max_s": ANALYSIS_INTERVAL_MAX,
            "fallback_timeout_s": VLM_TIMEOUT_FALLBACK,
            "startup_grace_s": VLM_STARTUP_GRACE,
            "min_response_len": MIN_RESPONSE_LEN,
            "input_size": f"width {VLM_INPUT_WIDTH}, keep aspect",
            "usb_cam_request": [USB_CAM_WIDTH, USB_CAM_HEIGHT],
            "map_heading": {"src": MAP_HEADING_SRC, "declination_deg": MAP_DECLINATION_DEG,
                            "offset_deg": MAP_HEADING_OFFSET_DEG},
            "confirm_count": {m: c["confirm_count"] for m, c in MODE_CONFIG.items()},
            "book_transition_confirm": BOOK_TRANSITION_CONFIRM,
            "negative_keywords": NEGATIVE_KEYWORDS,
            "prompts": PROMPTS,
        },
        "control": {
            "can_drive_period_s": CAN_DRIVE_PERIOD,
            "steering_timeout_s": STEERING_TIMEOUT_SEC,
            "stm_speed_levels": {"1": 25, "2": 50},
            "servo_scan_hold_s": SERVO_SCAN_HOLD,
            "servo_center_hold_s": SERVO_CENTER_HOLD,
        },
        "route": {
            "arrival_distance_m": ARRIVAL_DISTANCE_M,
            "heading_stop_deg": HEADING_STOP_DEG,
            "heading_stop_hold_s": HEADING_STOP_HOLD_SEC,
            "route_deviation_stop_m": ROUTE_DEVIATION_STOP_M,
            "loop_hz": LOOP_HZ,
        },
        "video": {"stale_frame_ms": STALE_FRAME_MS, "udp_port": VIDEO_UDP_PORT},
        "md200t_encoder": {
            "enabled": MD200T_FEEDBACK_ENABLE, "controller_id": MD200T_CONTROLLER_ID,
            "response_id": 0x700 | MD200T_CONTROLLER_ID,
            "poll_hz": MD200T_FEEDBACK_HZ, "wheel_model": "MDH80",
            "wheel_diameter_m": MD_WHEEL_DIAMETER_M,
            "counts_per_wheel_rev": [MD_COUNTS_PER_WHEEL_REV_1, MD_COUNTS_PER_WHEEL_REV_2],
            "signs": [MD_MOTOR1_SIGN, MD_MOTOR2_SIGN],
            "calibrated": MD_ODOM_CALIBRATED, "use_for_route": MD_ODOM_USE_FOR_ROUTE,
            "max_count_step": MD_MAX_COUNT_STEP,
        },
        "gps": {"source": "Nano UDP", "recv_port": GPS_RECV_PORT, "format": "JSON"},
        "log": {"frame_fps": LOG_FRAME_FPS, "jpeg_quality": LOG_JPEG_QUALITY},
    }


# ═══════════════════════════════════════════════════════
# 종료 시 조향 정면 복귀 (q / Ctrl+C)
# - 실행 시작 시 바퀴가 정면(0°)으로 정렬돼 있다고 가정
# ═══════════════════════════════════════════════════════
STEER_CENTER_HOLD_SEC = 3.0   # 0° 명령 유지 시간 (끝까지 못 돌아오면 늘릴 것)


def center_steering_on_exit():
    """속도 0 + 조향 0°를 유지 송신. STM 워치독(200ms) 때문에 1회 송신으로는 부족."""
    global is_running
    is_running = False      # can_sender_thread가 이전 각도를 다시 보내지 않도록 중단
    if can_bus is None:
        return
    prev_handler = signal.signal(signal.SIGINT, signal.SIG_IGN)   # 복귀 중 Ctrl+C 연타 무시
    try:
        log("CAN", f"종료 → 조향 정면 복귀 중 ({STEER_CENTER_HOLD_SEC:.0f}초)")
        msg = can.Message(arbitration_id=CAN_ID_DRIVE,
                          data=[PID_DRIVE, ROAD_PEDESTRIAN, SPEED_STOP, 0, 0, 0, 0, 0],
                          is_extended_id=False)
        sent = 0
        end_t = time.monotonic() + STEER_CENTER_HOLD_SEC
        while time.monotonic() < end_t:
            try:
                can_bus.send(msg, timeout=0.05)
                sent += 1
            except Exception:
                pass   # 일시적 송신 실패 → 다음 주기에 재시도
            time.sleep(CAN_DRIVE_PERIOD)
        log("CAN", "조향 0° 송신 완료" if sent else "⚠️ 조향 0° 송신 실패")
        DATA_LOG.event("STEER_CENTER", f"sent={sent}")
    finally:
        signal.signal(signal.SIGINT, prev_handler)


_shutdown_done = False
_md200t_worker = None


def _graceful_signal(signum, frame):
    """v11: SIGTERM/SIGHUP/SIGTSTP(Ctrl+Z) → q와 같은 안전 종료 (메인 스레드에서 실행됨)."""
    try:
        name = signal.Signals(signum).name
    except Exception:
        name = str(signum)
    log("SYS", f"{name} 수신 → 안전 종료")
    raise KeyboardInterrupt


def shutdown_all():
    """v11: 종료 정리를 한 번만 수행 (조향 정면 → CAN 정지 → 엔코더 → 로그)."""
    global _shutdown_done
    if _shutdown_done:
        return
    _shutdown_done = True
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP):
        try:
            signal.signal(sig, signal.SIG_IGN)   # 정리 도중 재진입 방지
        except Exception:
            pass
    try:
        center_steering_on_exit()   # CAN 닫기 전에 정면 복귀
    except Exception as e:
        log("SYS", f"조향 복귀 중 오류: {e}")
    if can_bus is not None:
        try:
            # v4.0: 안전 정지 - ROAD=0(보행자), SPEED=0(정지), Angle=0
            msg = can.Message(arbitration_id=CAN_ID_DRIVE,
                              data=[PID_DRIVE, ROAD_PEDESTRIAN, SPEED_STOP, 0, 0, 0, 0, 0],
                              is_extended_id=False)
            for _ in range(10):
                can_bus.send(msg); time.sleep(0.005)
        except Exception:
            pass
        try:
            can_bus.shutdown()
        except Exception:
            pass
    md200t_feedback_stop.set()
    if _md200t_worker is not None:
        _md200t_worker.join(timeout=1.0)
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass
    DATA_LOG.close()
    log("SYS", "종료 완료")


def main():
    global is_running, roi_mode, manual_mode_lock_until, _md200t_worker

    # v11: 이전 실행이 남아 포트를 잡고 있으면 정리 + 종료 신호 처리
    kill_previous_instances()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP):
        signal.signal(sig, _graceful_signal)

    print("=" * 60)
    print(" Orin Nano 통합 (VLM + CAN + GPS + 미션 + 웹)")
    print("=" * 60)

    # route_runner 미션용 인자 (자기 자신 vlm로 신호 → 127.0.0.1)
    route_args = parse_args([])
    route_args.orin_ip = "127.0.0.1"     # 같은 프로세스 vlm arrival_receiver(5003)
    # 실내 테스트: 환경변수로 GPS/IMU/자동출발 제어
    # DISABLE_GPS=1  → GPS 끔 (경로이탈 안전정지 비활성)
    # DISABLE_IMU=1  → IMU 끔 (헤딩 안전정지 비활성)
    # AUTO_START=1   → 웹 /start 없이 즉시 출발 (모터 바로 굴림)
    route_args.disable_imu = (os.environ.get("DISABLE_IMU") == "1")
    route_args.disable_gps = (os.environ.get("DISABLE_GPS") == "1")
    if os.environ.get("AUTO_START") == "1":
        route_args.auto_start = True

    if route_args.disable_imu:
        log("CFG", "⚠️ IMU 주행 활용 비활성 (DISABLE_IMU=1) — 헤딩 안전정지 꺼짐")
    else:
        log("CFG", f"IMU 주행 활용 활성 — UDP {IMU_RECV_PORT}")
    if route_args.disable_gps:
        log("CFG", "⚠️ GPS 주행 활용 비활성 (DISABLE_GPS=1) — 경로이탈 안전정지 꺼짐")
    else:
        log("CFG", f"GPS 주행 활용 활성 — UDP {GPS_RECV_PORT}")
    if getattr(route_args, "auto_start", False):
        print("[CFG] ⚠️ 자동 출발 (AUTO_START=1) — 웹 /start 없이 즉시 주행")

    # 실행 파라미터 저장
    DATA_LOG.write_meta(_build_meta(route_args))
    DATA_LOG.event("STARTUP", f"disable_gps={route_args.disable_gps} "
                              f"disable_imu={route_args.disable_imu} "
                              f"auto_start={getattr(route_args, 'auto_start', False)}")

    threads = [
        usb_capture_thread,
        cmd_thread,                     # v3.3: TCP cmd + RTT 측정
        udp_video_receiver_thread,      # v3.3: UDP 영상 수신
        steering_receiver_thread,       # TCP 조향 (Nano path_tracker)
        ai_analysis_thread,
        can_sender_thread,
        auto_mode_switch_thread,
        risk_fallback_thread,
        servo_thread,                   # 서보 틸팅
        arrival_receiver_thread,        # 도착/출발/도어 신호 수신 (5003)
        imu_receiver_thread,            # Nano IMU raw registers 수신 (UDP 5005)
        gps_reader_thread,              # Nano GPS JSON 수신 (UDP 5006)
        frame_logger_thread,            # v6: 카메라 프레임 저장
    ]
    for t in threads:
        threading.Thread(target=t, daemon=True).start()

    _md200t_worker = threading.Thread(target=md200t_feedback_thread,
                                      name="md200t_feedback", daemon=True)
    _md200t_worker.start()

    # route_runner 미션 로직(GPS 경로/웹/안전정지)을 스레드로
    threading.Thread(target=run_route_mission, args=(route_args,), daemon=True).start()

    while is_running:
        frame, src_label = get_active_frame()
        if frame is None:
            time.sleep(0.05); continue

        display = draw_roi_overlay(frame.copy(), src_label)
        display_small = cv2.resize(display, (800, int(frame.shape[0] * (800/frame.shape[1]))))
        cv2.imshow('Orin VLM Unified', display_small)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("\n🚨 [종료] 사용자 종료 요청")
            is_running = False
            break
        elif key == TOGGLE_KEY:   # 'b' 카메라+모드 토글
            toggle_camera()
            manual_mode_lock_until = time.time() + MANUAL_LOCK_DURATION
        elif key in (ord('d'), ord('n'), ord('c')):
            new_mode = {ord('d'): 'book',
                        ord('n'): 'drive_normal',
                        ord('c'): 'drive_crosswalk'}[key]
            if apply_mode_change(new_mode):
                manual_mode_lock_until = time.time() + MANUAL_LOCK_DURATION
        elif key == ord('a'):
            manual_mode_lock_until = 0.0
            print("[MODE] 자동 모드 복귀")
        elif key == ord('1'):
            with roi_lock: roi_mode = 'left'
        elif key == ord('2'):
            with roi_lock: roi_mode = 'right'
        elif key == ord('3'):
            with roi_lock: roi_mode = 'full'
        # v6: 실험용 수동 마커
        elif key == ord('m'):
            add_marker("cp")
        elif key == ord('p'):
            add_marker("ped")
        elif key == ord('o'):
            add_marker("clear")
        elif key == ord('i'):
            add_marker("int")

    # v11: 종료 정리는 shutdown_all()에서 (q / Ctrl+C / Ctrl+Z / kill 공통)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass   # Ctrl+C / 종료 신호
    finally:
        shutdown_all()
        # v11: 남은 데몬 스레드(HTTP 서버, 소켓 등)가 포트를 붙잡지 않도록 프로세스 즉시 종료
        os._exit(0)
