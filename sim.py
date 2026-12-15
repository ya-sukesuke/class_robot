#!/usr/bin/env python3
"""
sim.py - パソコンだけで board_vision.py と main_haku.py を動かすシミュレータ（ロボット不要）

  何をするか
    - 天井カメラの代わりに「盤面の絵」を作って board_vision.py に渡す
      → board_vision はいつも通り認識して、UDP で座標を送る
    - ラズパイの代わりに robot_hat（モーター・サーボ・ラインセンサ）のニセモノを用意して
      main_haku.py をそのまま動かす → 出たモーター指令で、絵の中の車を動かす
    ＝ ふだんと同じ2つのプログラムが、そのまま動いているのを画面で確かめられる

  使い方
      pip install opencv-python numpy
      python3 sim.py                   ふつうのフィールド
      python3 sim.py --flip            180度回って写るフィールド（反転の確認用）
      python3 sim.py --mode field      main_haku を field モードで動かす
      python3 sim.py --no-car          main_haku を動かさない（認識だけ試す）
      python3 sim.py --selftest        画面を出さずに自己チェックだけする（認識・向きの判定）
      python3 sim.py --drivetest       画面を出さずに、物体へ近づけるか確かめる（--flip と一緒にも使える）
      python3 sim.py --port 8101 --vision-port 8001    ポートが使われているとき
      python3 sim.py --no-open         ブラウザを自動で開かない

    → ブラウザで  http://localhost:8100   シミュレータの操作画面（物体を引く・ライトを変える）
                  http://localhost:8000   board_vision の画面（認識の確認。いつもと同じもの）

  操作画面でできること
    - スタート / ストップ … main_haku.main() を動かす・止める
    - 「○○ を引く」      … 相手が綱を引いたことにして、ブロックを相手側へ 35px 動かす
    - 白飛び / 色ずれ      … 黄色のブロックにライトが当たった状態を作る（形で追えるかの確認）
    - 180度回す          … 反転フィールドにする（物体の方へ進めるかの確認）

  注意（本物と違うところ）
    - 設定ファイル（board_config.json など）は sim_data/ の中に作るので、本番の設定は書き換えない
    - 盤の四隅は自動で入れてあるので、クリックしなくてよい
    - 白線は「中央の白線（HOME_Y）」と「レーン3本」だけ。自陣の奥には線が無い
    - 相手のロボットはいない。綱は無く、ブロックはボタンでだけ動く
    - モーターは指令どおりに動く（すべり・電池の減り・左右差は無い）
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import webbrowser
import types
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np

# ===================== 設定 =====================
BOARD_W, BOARD_H = 600, 300     # 盤面（自陣側半分）の大きさ[px]。board_vision / main_haku と同じ
PX_PER_CM = BOARD_W / 180       # 盤の実寸 180cm のとき
HOME_Y = 143                    # 中央の白線（レーンの付け根）の y[px]（自陣の奥 = y 0 から数えた「本当の」位置）
LANES = [100, 300, 500]         # レーン（縦の白線）の x[px]
LINE_W = 5                      # 白線の太さ[px]

FRAME_W, FRAME_H = 1280, 720    # カメラ画像の大きさ[px]
CAM_QUAD = [(190, 95), (1085, 120), (1055, 620), (215, 585)]   # カメラ画像の中の盤の四隅（左上,右上,右下,左下）
CAM_LAG = 0.12                  # カメラの遅れ[秒]（この時間前の位置が写る）
CAM_FPS = 20                    # カメラのフレームレート

CAR_START = (240, 55, 90)       # 車の初期位置と向き (x, y, 角度[度]。右=0, 下=+90)
CAR_MARK_CM = 10                # 車に貼るArUcoマーカーの一辺[cm]
CAR_L_CM, CAR_W_CM = 20, 15     # 車の大きさ[cm]（表示と壁の判定に使う）
ARM_CM = 15                     # 車の中心から爪までの長さ[cm]（main_haku の ARM_LEN_CM と同じ）
SENSOR_AHEAD_CM = 7             # ラインセンサが車の中心より前にある距離[cm]
SENSOR_GAP_CM = 1.5             # ラインセンサ同士の間隔[cm]

SPEED_PX = 1.5                  # モーター1%あたりの速さ[px/秒]（100% で 150px/秒 ≒ 45cm/秒）
TURN_DEG = 3.0                  # 左右の速度差1%あたりの回転の速さ[度/秒]
GRAB_CATCH = 22                 # 爪の位置からこの距離[px]以内の物体をつかめる
PULL_STEP = 35                  # 「相手が引く」ボタン1回で物体が相手側へ動く距離[px]
SIM_PORT = 8100                 # 操作画面のポート

# 物体（名前は board_vision が色＋番号で自動で付ける。形をわざと変えてある）
BLOCKS = [
    {"name": "green1",  "color": (10, 130, 101), "x": 100, "y": 235, "w": 42, "h": 42},
    {"name": "yellow1", "color": (220, 194, 11), "x": 300, "y": 235, "w": 72, "h": 26},
    {"name": "red1",    "color": (200, 32, 35),  "x": 500, "y": 235, "w": 46, "h": 46},
]
YELLOW_PALE = (255, 252, 215)   # ライトを最大にしたときの黄色（白飛び）
YELLOW_SHIFT = (213, 148, 11)   # 色ずれを最大にしたときの黄色（オレンジ色）
# ================================================


def cm(v):
    """cm を px に直す"""
    return v * PX_PER_CM


class World:
    """シミュレータの中の「本当の」世界。
    座標は実物の向き（自陣の奥が y=0、相手との仕切りが y=BOARD_H）で持つ。
    カメラに 180度回って写るフィールドのときは、絵を作るときだけ上下左右をひっくり返す"""

    def __init__(self, flip=False):
        self.flip = flip
        self.light = 0          # 黄色に当たるライトの強さ 0〜100（100 で白飛びしてマスクから外れる）
        self.shift = 0          # 黄色の色ずれ 0〜100（100 でオレンジ色に分類される）
        self.left = self.right = 0.0    # モーターの指令[%]
        self.servo = 0.0        # サーボの角度[度]
        self.held = None        # つかんでいる物体の名前
        self.msg = ""
        self.hist = deque(maxlen=200)   # カメラの遅れ用の履歴 (時刻, x, y, 角度)
        self.mark = None
        self.reset()

    # ---------- 状態 ----------
    def reset(self):
        self.x, self.y, self.ang = CAR_START
        self.blocks = [dict(b) for b in BLOCKS]
        self.held, self.msg = None, ""
        self.hist.clear()
        self.t0 = time.time()

    def block(self, name):
        return next((b for b in self.blocks if b["name"] == name), None)

    def claw(self):
        """爪の位置（車の中心から向いている方向へ ARM_CM）"""
        a = math.radians(self.ang)
        return self.x + cm(ARM_CM) * math.cos(a), self.y + cm(ARM_CM) * math.sin(a)

    def gripping(self):
        return self.servo > 40          # main_haku: はなす 0°, つかむ 80°

    # ---------- 時間を進める ----------
    def step(self, dt):
        v = (self.left + self.right) / 2 * SPEED_PX             # 前へ進む速さ[px/秒]
        w = (self.left - self.right) / 2 * TURN_DEG             # 右回りの速さ[度/秒]
        self.ang = (self.ang + w * dt + 180) % 360 - 180
        a = math.radians(self.ang)
        nx = self.x + v * dt * math.cos(a)
        ny = self.y + v * dt * math.sin(a)
        m = cm(CAR_L_CM) / 2
        self.msg = ""
        if not (m <= nx <= BOARD_W - m and m <= ny <= BOARD_H - m):
            self.msg = "壁に当たっています"
        self.x = min(max(nx, m), BOARD_W - m)
        self.y = min(max(ny, m), BOARD_H - m)

        cx, cy = self.claw()
        if self.gripping():
            if self.held is None:                               # つかむ
                for b in self.blocks:
                    if math.hypot(b["x"] - cx, b["y"] - cy) <= GRAB_CATCH:
                        self.held = b["name"]
                        break
            else:                                               # つかんだまま運ぶ
                b = self.block(self.held)
                b["x"], b["y"] = min(max(cx, 20), BOARD_W - 20), min(max(cy, 20), BOARD_H - 20)
        else:
            self.held = None
        self.hist.append((time.time(), self.x, self.y, self.ang))

    def pose(self):
        """カメラに写る位置（CAM_LAG 秒前の位置）"""
        t = time.time() - CAM_LAG
        for rec in reversed(self.hist):
            if rec[0] <= t:
                return rec[1:]
        return (self.x, self.y, self.ang)

    # ---------- ラインセンサ ----------
    def on_white(self, x, y):
        if abs(y - HOME_Y) <= LINE_W / 2 and 0 <= x <= BOARD_W:
            return True
        return any(abs(x - lx) <= LINE_W / 2 and y >= HOME_Y - LINE_W / 2 for lx in LANES)

    def sensors(self):
        """[左, 左中, 右中, 右] 白=1, 黒=0（車の前に横1列に並んでいる）"""
        a = math.radians(self.ang)
        fx, fy = math.cos(a), math.sin(a)
        sx, sy = -fy, fx                        # 車から見て右の向き
        out = []
        for k in (-1.5, -0.5, 0.5, 1.5):        # 中心から左右へ SENSOR_GAP_CM ずつ
            px = self.x + cm(SENSOR_AHEAD_CM) * fx + cm(SENSOR_GAP_CM) * k * sx
            py = self.y + cm(SENSOR_AHEAD_CM) * fy + cm(SENSOR_GAP_CM) * k * sy
            out.append(1 if self.on_white(px, py) else 0)
        return out

    # ---------- 絵を作る ----------
    def yellow_rgb(self):
        """ライトと色ずれを当てはめた黄色の RGB"""
        base = np.array(BLOCKS[1]["color"], float)
        base = base + (np.array(YELLOW_SHIFT, float) - base) * (self.shift / 100)
        base = base + (np.array(YELLOW_PALE, float) - base) * (self.light / 100)
        return [int(v) for v in base]

    def board_image(self, s=2, annotate=False):
        """盤面を真上から見た絵（実物の向き）。s は拡大率"""
        img = np.full((BOARD_H * s, BOARD_W * s, 3), 26, np.uint8)
        w = max(2, int(LINE_W * s * 0.8))
        cv2.line(img, (0, HOME_Y * s), (BOARD_W * s, HOME_Y * s), (235, 235, 235), w)
        for lx in LANES:
            cv2.line(img, (lx * s, HOME_Y * s), (lx * s, BOARD_H * s), (235, 235, 235), w)
        for b in self.blocks:
            rgb = self.yellow_rgb() if b["name"] == "yellow1" else b["color"]
            bgr = (rgb[2], rgb[1], rgb[0])
            p1 = (int((b["x"] - b["w"] / 2) * s), int((b["y"] - b["h"] / 2) * s))
            p2 = (int((b["x"] + b["w"] / 2) * s), int((b["y"] + b["h"] / 2) * s))
            cv2.rectangle(img, p1, p2, bgr, -1)
        x, y, ang = self.pose() if not annotate else (self.x, self.y, self.ang)
        self.draw_body(img, s, x, y, ang)
        self.draw_marker(img, s, x, y, ang)
        if annotate:
            self.annotate(img, s)
        return img

    def draw_body(self, img, s, x, y, ang):
        """車の本体と爪（灰色。彩度が無いので物体としては拾われない）"""
        a = math.radians(ang)
        c, sn = math.cos(a), math.sin(a)
        px, py = x * s, y * s
        L, Wd = cm(CAR_L_CM) * s / 2, cm(CAR_W_CM) * s / 2
        pts = [(px + dx * c - dy * sn, py + dx * sn + dy * c)
               for dx, dy in ((L, Wd), (L, -Wd), (-L, -Wd), (-L, Wd))]
        cv2.fillPoly(img, [np.int32(pts)], (58, 58, 58))
        cv2.polylines(img, [np.int32(pts)], True, (95, 95, 95), max(1, s // 2), cv2.LINE_AA)
        cx, cy = px + cm(ARM_CM) * s * c, py + cm(ARM_CM) * s * sn
        cv2.line(img, (int(px), int(py)), (int(cx), int(cy)), (95, 95, 95), max(2, s), cv2.LINE_AA)
        g = cm(3) * s
        cv2.line(img, (int(cx - g * sn), int(cy + g * c)), (int(cx + g * sn), int(cy - g * c)),
                 (140, 200, 140) if self.gripping() else (95, 95, 95), max(2, s), cv2.LINE_AA)

    def draw_marker(self, img, s, x, y, ang):
        """車の ArUcoマーカー（白い余白つき）を、進行方向に合わせて回して貼る"""
        if self.mark is None:
            import board_vision as bv
            px = int(cm(CAR_MARK_CM) * s)
            m = cv2.resize(cv2.aruco.generateImageMarker(bv._adict, bv.ARUCO_ID, 240), (px, px),
                           interpolation=cv2.INTER_NEAREST)
            m = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
            pad = max(3, px // 5)
            self.mark = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        mk = self.mark
        d = int(math.hypot(*mk.shape[:2]) + 2)
        canvas, mask = np.zeros((d, d, 3), np.uint8), np.zeros((d, d), np.uint8)
        o = (d - mk.shape[0]) // 2
        canvas[o:o + mk.shape[0], o:o + mk.shape[1]] = mk
        mask[o:o + mk.shape[0], o:o + mk.shape[1]] = 255
        # マーカーの「上辺」が車の前を向くように回す（board_vision はこの向きで角度を出す）
        R = cv2.getRotationMatrix2D((d / 2, d / 2), -(ang + 90), 1.0)
        canvas = cv2.warpAffine(canvas, R, (d, d), flags=cv2.INTER_NEAREST)
        mask = cv2.warpAffine(mask, R, (d, d), flags=cv2.INTER_NEAREST)
        paste(img, canvas, mask, x * s, y * s)

    def annotate(self, img, s):
        """確認用の書き込み（車の向き・爪・センサ・白線の名前）"""
        def P(x, y):
            return (int(x * s), int(y * s))
        a = math.radians(self.ang)
        cv2.arrowedLine(img, P(self.x, self.y),
                        P(self.x + cm(14) * math.cos(a), self.y + cm(14) * math.sin(a)),
                        (255, 0, 255), 2, cv2.LINE_AA, tipLength=0.3)
        cx, cy = self.claw()
        cv2.circle(img, P(cx, cy), int(GRAB_CATCH * s * 0.5), (0, 255, 255) if self.gripping() else (120, 120, 120),
                   2, cv2.LINE_AA)
        fx, fy = math.cos(a), math.sin(a)
        sx, sy = -fy, fx
        for k, v in zip((-1.5, -0.5, 0.5, 1.5), self.sensors()):
            px = self.x + cm(SENSOR_AHEAD_CM) * fx + cm(SENSOR_GAP_CM) * k * sx
            py = self.y + cm(SENSOR_AHEAD_CM) * fy + cm(SENSOR_GAP_CM) * k * sy
            cv2.circle(img, P(px, py), 4, (255, 255, 255) if v else (0, 0, 255), -1, cv2.LINE_AA)
        for b in self.blocks:
            cv2.putText(img, b["name"], P(b["x"] - 25, b["y"] - b["h"] / 2 - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45 * s / 2, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img, "center line (HOME_LINE_Y=%d)" % HOME_Y, P(8, HOME_Y - 7),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4 * s / 2, (180, 180, 180), 1, cv2.LINE_AA)
        cv2.putText(img, "opponent side ->", P(BOARD_W - 150, BOARD_H - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4 * s / 2, (120, 120, 255), 1, cv2.LINE_AA)

    def camera_frame(self):
        """天井カメラが撮った絵（盤を斜め上から見た形にゆがめる。反転フィールドなら180度回す）"""
        board = self.board_image(2)
        if self.flip:
            board = cv2.rotate(board, cv2.ROTATE_180)
        h, w = board.shape[:2]
        src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        M = cv2.getPerspectiveTransform(src, np.float32(CAM_QUAD))
        frame = np.full((FRAME_H, FRAME_W, 3), 70, np.uint8)
        cv2.warpPerspective(board, M, (FRAME_W, FRAME_H), dst=frame, borderMode=cv2.BORDER_TRANSPARENT)
        cv2.putText(frame, "simulated camera", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
        return frame


def paste(img, patch, mask, cx, cy):
    """patch を img の (cx, cy) 中心に、mask の所だけ貼る（はみ出す分は切る）"""
    d = patch.shape[0]
    x0, y0 = int(cx - d / 2), int(cy - d / 2)
    sx0, sy0 = max(0, -x0), max(0, -y0)
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(img.shape[1], x0 + d - sx0), min(img.shape[0], y0 + d - sy0)
    if x1 <= x0 or y1 <= y0:
        return
    sub = patch[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0)]
    sm = mask[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0)]
    np.copyto(img[y0:y1, x0:x1], sub, where=sm[:, :, None].astype(bool))


W = World()


# ---------------- robot_hat のニセモノ（ラズパイの代わり）----------------
class SimPWM:
    def __init__(self, ch, *a, **k):
        self.ch, self.percent = ch, 0

    def pulse_width_percent(self, p):
        self.percent = p

    def angle(self, a):
        W.servo = a                 # Servo として使われたとき


class SimPin:
    IN = "in"
    OUT = "out"

    def __init__(self, pin, mode=None, *a, **k):
        self.pin, self.mode, self.v = pin, mode, 0

    def high(self):
        self.v = 1

    def low(self):
        self.v = 0

    def value(self, *a):
        if self.mode == SimPin.IN:          # ラインセンサ：白=0（main_haku の WHITE_VALUE = 0）
            idx = LINE_ORDER.index(self.pin) if self.pin in LINE_ORDER else 0
            return 0 if W.sensors()[idx] else 1
        return self.v


class SimServo(SimPWM):
    pass


LINE_ORDER = [17, 27, 22, 4]        # main_haku の LINE_PINS（起動時に合わせ直す）


def install_stubs():
    """import robot_hat でニセモノが読まれるようにする（base.py / main_haku.py は書き換えない）"""
    rh = types.ModuleType("robot_hat")
    rh.PWM, rh.Pin, rh.Servo, rh.ADC = SimPWM, SimPin, SimServo, SimPWM
    utils = types.ModuleType("robot_hat.utils")
    utils.reset_mcu = lambda: None
    rh.utils = utils
    sys.modules["robot_hat"] = rh
    sys.modules["robot_hat.utils"] = utils


def motor_watch(base, mh):
    """base.py に出たモーター指令を読んで、世界のモーターに反映し続ける"""
    while True:
        for pwm, dpin, sign, side in ((base.m1_pwm, base.m1_dir, base.M1_SIGN, "left"),
                                      (base.m2_pwm, base.m2_dir, base.M2_SIGN, "right")):
            v = pwm.percent * (1 if dpin.v else -1) * sign
            setattr(W, side, v)
        time.sleep(0.01)


# ---------------- 操作画面 ----------------
PAGE = r"""<!doctype html><html lang=ja><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>ロボット綱引き シミュレータ</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--fg:#1d2330;--sub:#6b7385;--line:#e3e6ec;--accent:#2f6fed;
  --ok:#1f9d55;--ng:#d64545;--warn:#c98a00;--shadow:0 1px 2px rgba(0,0,0,.05),0 2px 8px rgba(0,0,0,.04)}
@media (prefers-color-scheme:dark){:root{--bg:#14161b;--card:#1d2027;--fg:#e7e9ee;--sub:#9198a8;--line:#2d313b;
  --shadow:0 1px 2px rgba(0,0,0,.3)}}
*{box-sizing:border-box}
body{margin:0;padding:14px 16px 28px;background:var(--bg);color:var(--fg);
  font:14px/1.6 -apple-system,BlinkMacSystemFont,"Hiragino Sans","Noto Sans JP",sans-serif}
header{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:12px}
h1{font-size:17px;margin:0}
.badge{font-size:12px;padding:2px 9px;border-radius:999px;border:1px solid var(--line);background:var(--card);color:var(--sub)}
.badge.on{background:var(--ok);border-color:var(--ok);color:#fff}
.badge.flip{background:var(--warn);border-color:var(--warn);color:#fff}
.wrap{display:grid;grid-template-columns:minmax(520px,1fr) 320px;gap:14px;align-items:start}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;margin-bottom:14px;
  box-shadow:var(--shadow)}
.card h2{font-size:12px;letter-spacing:.04em;color:var(--sub);margin:0 0 8px;font-weight:600}
.card h2 small{font-weight:400;letter-spacing:0}
img{width:100%;border-radius:8px;display:block;background:#0c0d10}
.two{display:grid;grid-template-columns:1fr 1fr;gap:14px}
button{font:inherit;padding:7px 12px;border:1px solid var(--line);border-radius:8px;background:var(--card);
  color:var(--fg);cursor:pointer;margin:0 4px 6px 0}
button:hover{border-color:var(--accent);color:var(--accent)}
button.go{background:var(--accent);color:#fff;border-color:var(--accent)}
button.go:hover{opacity:.88;color:#fff}
button.sm{padding:4px 9px;font-size:13px}
table{width:100%;border-collapse:collapse;font-size:13px}
th{text-align:left;font-weight:600;color:var(--sub);font-size:11px;padding:0 4px 3px}
td{padding:3px 4px;border-top:1px solid var(--line);vertical-align:top}
td.k{color:var(--sub);white-space:nowrap;width:40%}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12.5px}
.note{color:var(--sub);font-size:12px;margin-top:6px}
.row{display:flex;align-items:center;gap:8px}
input[type=range]{flex:1}
.sw{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px;vertical-align:-1px}
.tag{font-size:11px;padding:1px 6px;border-radius:999px;background:var(--line);color:var(--sub)}
.tag.shape{background:var(--warn);color:#fff}
.tag.miss{background:var(--ng);color:#fff}
a{color:var(--accent)}
</style>
<header>
  <h1>ロボット綱引き シミュレータ</h1>
  <span class=badge id=b_field>-</span>
  <span class=badge id=b_run>-</span>
  <span class=badge id=b_side>-</span>
  <span class=note>認識の画面（いつもの board_vision）→
    <a href="http://localhost:__VPORT__" target=_blank>localhost:__VPORT__</a></span>
</header>
<div class=wrap>
<div>
  <div class=card><h2>シミュレータの世界 <small>上=自陣の奥 / 下=相手との仕切り。矢印=車の向き、丸=爪、点=ラインセンサ（白/赤）</small></h2>
    <img id=truth src="/stream/truth"></div>
  <div class=two>
    <div class=card><h2>カメラに写っている絵 <small>board_vision に渡しているもの</small></h2>
      <img src="/stream/cam"></div>
    <div class=card><h2>board_vision が認識した結果</h2>
      <img id=vis src="http://localhost:__VPORT__/stream/board"></div>
  </div>
</div>
<div>
  <div class=card><h2>main_haku</h2>
    <button class=go onclick="go('/start')">▶ スタート</button>
    <button onclick="go('/stop')">■ ストップ</button>
    <button onclick="go('/reset')">置き直す</button>
    <div class=note>「置き直す」は車とブロックを最初の位置に戻します（止めてからどうぞ）</div>
  </div>
  <div class=card><h2>相手が綱を引く</h2>
    <div id=pulls></div>
    <div class=note>1回で 35px 相手側へ動きます。25px 以上動くと「引かれた」と判定されます</div>
  </div>
  <div class=card><h2>ライトのいたずら（黄色のブロック）</h2>
    <div class=row><span>白飛び</span><input type=range id=light min=0 max=100 value=0>
      <span class=mono id=lv>0</span></div>
    <div class=row><span>色ずれ</span><input type=range id=shift min=0 max=100 value=0>
      <span class=mono id=sv>0</span></div>
    <div class=note>白飛び=100 → 彩度が落ちてふつうのマスクから外れる／色ずれ=100 → orange に分類される。
      右の表の「一致」が <span class="tag shape">形</span> になれば、形で追えています</div>
  </div>
  <div class=card><h2>フィールド</h2>
    <button onclick="go('/flip')">180度回す</button>
    <div class=note>カメラから見て盤が逆さに写る方のフィールドにします。回すと登録をやり直します
      （少し待ってから「置き直す」→「スタート」）</div>
  </div>
  <div class=card><h2>車のようす</h2>
    <table>
      <tr><td class=k>位置 / 向き</td><td class=mono id=s_car>-</td></tr>
      <tr><td class=k>モーター 左 / 右</td><td class=mono id=s_mot>-</td></tr>
      <tr><td class=k>サーボ</td><td class=mono id=s_servo>-</td></tr>
      <tr><td class=k>つかんでいる</td><td class=mono id=s_held>-</td></tr>
      <tr><td class=k>ラインセンサ</td><td class=mono id=s_line>-</td></tr>
    </table>
    <div class=note id=s_msg></div>
  </div>
  <div class=card><h2>認識している物体</h2>
    <table><thead><tr><th>名前</th><th>一致</th><th>座標</th></tr></thead><tbody id=objs></tbody></table>
    <div class=note id=o_note></div>
  </div>
</div>
</div>
<script>
const $ = id => document.getElementById(id);
const COL = {red:'#d64545',orange:'#e08a1e',yellow:'#d9b800',green:'#1f9d55',blue:'#2f6fed'};
function go(p) { fetch(p).then(() => setTimeout(tick, 120)); }

function tick() {
  fetch('/state').then(r => r.json()).then(j => {
    $('b_field').textContent = j.flip ? 'フィールド: 180度回って写る' : 'フィールド: ふつう';
    $('b_field').className = 'badge' + (j.flip ? ' flip' : '');
    $('b_run').textContent = j.running ? 'main_haku 動作中' : 'main_haku 停止中';
    $('b_run').className = 'badge' + (j.running ? ' on' : '');
    $('b_side').textContent = j.side;
    $('s_car').textContent = `(${j.x}, ${j.y})  ${j.ang}°`;
    $('s_mot').textContent = `${j.left}% / ${j.right}%`;
    $('s_servo').textContent = `${j.servo}°  ${j.servo > 40 ? '（つかむ）' : '（はなす）'}`;
    $('s_held').textContent = j.held || '-';
    $('s_line').textContent = j.sensors.map(v => v ? '■' : '□').join(' ') + '   (■=白線の上)';
    $('s_msg').textContent = j.msg;
    $('pulls').innerHTML = j.blocks.map(b =>
      `<button class=sm onclick="go('/pull?name=${b.name}')">${b.name} を引く</button>`).join('');
  }).catch(() => {});

  fetch('/vision').then(r => r.json()).then(j => {
    const rows = (j.objects || []).map(o => {
      const t = o.by == '色' ? `<span class=tag>色</span>` : `<span class="tag shape">${o.by}</span>`;
      return `<tr><td><span class=sw style="background:${COL[o.color] || '#888'}"></span>${o.id}</td>
        <td>${t}</td><td class=mono>(${o.x}, ${o.y})</td></tr>`;
    });
    for (const m of (j.missing || [])) rows.push(
      `<tr><td>${m}</td><td><span class="tag miss">見えない</span></td><td class=mono>-</td></tr>`);
    $('objs').innerHTML = rows.join('') || '<tr><td colspan=3 class=note>まだありません</td></tr>';
    $('o_note').textContent = j.car ? `車: (${j.car.x}, ${j.car.y}) ${j.car.angle}°`
                                    : '車が見えていません';
  }).catch(() => {});
}
for (const k of ['light', 'shift']) {
  $(k).addEventListener('input', e => {
    $(k == 'light' ? 'lv' : 'sv').textContent = e.target.value;
    fetch(`/set?${k}=${e.target.value}`);
  });
}
tick(); setInterval(tick, 400);
</script>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def stream(self, make):
        """画像を次々に送り続ける（<img> にそのまま入れると動画になる）"""
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
        self.end_headers()
        try:
            while True:
                j = cv2.imencode(".jpg", make(), [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                 % len(j) + j + b"\r\n")
                self.wfile.flush()
                time.sleep(1 / 15)
        except OSError:                 # ブラウザを閉じた・再読み込みした
            return

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            bv = sys.modules.get("board_vision")
            page = PAGE.replace("__VPORT__", str(bv.PORT if bv else 8000))
            return self.send(page.encode(), "text/html; charset=utf-8")
        if u.path == "/stream/truth":
            return self.stream(lambda: W.board_image(2, annotate=True))
        if u.path == "/stream/cam":
            return self.stream(lambda: cv2.resize(W.camera_frame(), (640, 360)))
        if u.path == "/vision":
            bv = sys.modules.get("board_vision")
            r = {} if bv is None else bv.result
            return self.send(json.dumps({k: r.get(k) for k in ("objects", "missing", "car")}).encode(),
                             "application/json")
        if u.path == "/truth.jpg":
            img = W.board_image(2, annotate=True)
            return self.send(cv2.imencode(".jpg", img)[1].tobytes(), "image/jpeg")
        if u.path == "/cam.jpg":
            img = cv2.resize(W.camera_frame(), (640, 360))
            return self.send(cv2.imencode(".jpg", img)[1].tobytes(), "image/jpeg")
        if u.path == "/state":
            return self.send(json.dumps(state()).encode(), "application/json")
        if u.path == "/pull":
            b = W.block(q.get("name", [""])[0])
            if b is not None:
                b["y"] = min(b["y"] + PULL_STEP, BOARD_H - 20)
                print(f"[sim] 相手が {b['name']} を引いた → y={b['y']}")
        elif u.path == "/set":
            for k in ("light", "shift"):
                if k in q:
                    setattr(W, k, int(q[k][0]))
        elif u.path == "/flip":
            W.flip = not W.flip
            print(f"[sim] フィールドを{'180度回した' if W.flip else '元に戻した'}")
            threading.Thread(target=re_register, daemon=True).start()
        elif u.path == "/reset":
            W.reset()
            print("[sim] 置き直した")
        elif u.path in ("/start", "/stop"):
            control(u.path == "/start")
        return self.send(b"ok", "text/plain")


def re_register():
    """物体の登録をやり直す（フィールドを回すと位置が大きく変わり、名前が付かなくなるため）"""
    bv = sys.modules.get("board_vision")
    if bv is None:
        return
    time.sleep(0.8)                     # 新しい絵が何枚か流れるのを待つ
    with bv.tlock:
        bv.tracker.forget()
        bv.cfg["objects"] = []
    time.sleep(0.4)
    n = bv.register_all()
    time.sleep(0.5)                     # 次のフレームで名前が付くのを待つ
    print(f"[sim] 物体を登録し直しました（{n}個）: {[o['name'] for o in bv.cfg['objects']]}")


def state():
    mh = sys.modules.get("main_haku")
    side = "-"
    if mh is not None:
        side = (f"自陣は画像の{'上' if mh.OUR_SIDE == 'top' else '下'}側 / OPP={mh.OPP} / "
                f"白線 y={mh.HOME_LINE_Y}")
    run = bool(_ctrl["thread"] and _ctrl["thread"].is_alive())
    return {"x": round(W.x), "y": round(W.y), "ang": round(W.ang), "left": round(W.left),
            "right": round(W.right), "servo": round(W.servo), "held": W.held, "running": run,
            "sensors": W.sensors(), "side": side, "flip": W.flip, "msg": W.msg,
            "blocks": [{"name": b["name"], "y": round(b["y"])} for b in W.blocks]}


# ---------------- main_haku の開始／停止 ----------------
_ctrl = {"thread": None, "mode": "auto"}


def control(start):
    if "robot_hat" not in sys.modules:          # --no-car で起動した
        print("[sim] --no-car で起動しているので main_haku は動かせません")
        return
    import main_haku as mh
    if not start:
        mh.t_end = time.time() - 1          # time_up() を True にして、どのループからも抜けさせる
        print("[sim] main_haku を止めます")
        return
    if _ctrl["thread"] is not None and _ctrl["thread"].is_alive():
        print("[sim] main_haku はもう動いています")
        return
    mh.t_end = None
    mh.watch = mh.Watcher()
    mh.grab_try["n"] = 0
    mh.lf.reset()
    mh.closing.reset()
    fn = {"auto": mh.main, "field": mh.field_check, "watch": mh.watch_check}[_ctrl["mode"]]
    _ctrl["thread"] = threading.Thread(target=_run, args=(fn,), daemon=True)
    _ctrl["thread"].start()
    print(f"[sim] main_haku の {_ctrl['mode']} モードを開始")


def _run(fn):
    try:
        fn()
    except Exception:
        import traceback
        traceback.print_exc()
    W.left = W.right = 0


# ---------------- 起動 ----------------
class FakeCapture:
    """cv2.VideoCapture のふり（board_vision に渡す）"""
    def read(self):
        time.sleep(1 / CAM_FPS)
        return True, W.camera_frame()

    def set(self, *a):
        return True

    def get(self, *a):
        return 0

    def release(self):
        pass

    def isOpened(self):
        return True


def start_vision(port=None):
    """board_vision を、カメラの代わりにシミュレータの絵で動かす"""
    import board_vision as bv
    if port:
        bv.PORT = port
    bv.PI_IP = "127.0.0.1"                      # 自分あてに送る（car_receiver が受け取る）
    bv.cfg["corners"] = [list(p) for p in CAM_QUAD]     # 四隅は自動で入れる（クリック不要）
    bv.cfg["frame_size"] = [FRAME_W, FRAME_H]           # この解像度で指定した四隅、と教える
    bv.cfg["objects"] = []
    bv.open_cam = lambda i: (FakeCapture(), W.camera_frame())
    bv.probe_cams = lambda: [{"id": 0, "name": "sim", "thumb": None}]
    threading.Thread(target=bv.loop, daemon=True).start()
    threading.Thread(target=serve, args=(bv.PORT, bv.Handler, "board_vision の画面"), daemon=True).start()
    return bv


def serve(port, handler, what):
    """ポートを開く（すでに使われていたら、分かるように表示して諦める）"""
    try:
        ThreadingHTTPServer(("127.0.0.1", port), handler).serve_forever()
    except OSError as ex:
        print(f"！！ {what}（ポート {port}）を開けません: {ex}\n"
              f"   すでに board_vision.py や sim.py が動いていないか確かめてください。\n"
              f"   そのまま別のポートで動かすなら: python3 sim.py --port 8101 --vision-port 8001")


def start_control(mode):
    """robot_hat のニセモノを入れてから main_haku を読み込む"""
    install_stubs()
    import base
    import main_haku as mh
    global LINE_ORDER
    LINE_ORDER = list(mh.LINE_PINS)
    mh.car_receiver.start()             # board_vision からの UDP を受け取り始める
    threading.Thread(target=motor_watch, args=(base, mh), daemon=True).start()
    time.sleep(0.5)
    _ctrl["mode"] = mode
    return mh


def physics():
    t = time.time()
    while True:
        time.sleep(0.02)
        now = time.time()
        W.step(min(now - t, 0.1))
        t = now


def selftest():
    """画面を出さずに、絵 → 認識 → 座標 が合っているか確かめる"""
    bv = start_vision()
    ok = True
    for ang in (90, 0, -90, 180, 45):
        W.reset()
        W.ang = ang
        W.hist.clear()
        time.sleep(0.4)
        car = bv.result.get("car")
        objs = {o["id"]: o for o in bv.result.get("objects", [])}
        if not objs and bv.result.get("corners") == 4:
            n = bv.register_all()
            print(f"  物体を {n} 個 登録した")
            time.sleep(0.4)
            car = bv.result.get("car")
        if car is None:
            print(f"  角度 {ang}: 車が見つからない"); ok = False; continue
        d = (car["angle"] - ang + 180) % 360 - 180
        pos = math.hypot(car["x"] - W.x, car["y"] - W.y)
        print(f"  角度 {ang:4}: 認識 ({car['x']},{car['y']}) {car['angle']:+.0f}° "
              f"→ 位置のずれ {pos:.0f}px, 向きのずれ {d:+.0f}°")
        ok &= abs(d) < 8 and pos < 15
    objs = {o["id"]: o for o in bv.result.get("objects", [])}
    print("  見えている物体:", {k: (v["x"], v["y"], v["by"]) for k, v in objs.items()})
    ok &= set(objs) == {"green1", "yellow1", "red1"}
    # ライトのいたずら
    for light, shift, label in ((0, 100, "色ずれ100（オレンジに分類される）"), (100, 0, "白飛び100（マスクから外れる）")):
        W.light, W.shift = light, shift
        time.sleep(0.6)
        o = {x["id"]: x for x in bv.result.get("objects", [])}.get("yellow1")
        print(f"  {label}: yellow1 → {'見つからない' if o is None else o['by'] + 'で一致'}")
        ok &= o is not None
    W.light = W.shift = 0
    # 反転フィールド（180度回って写る）
    W.flip = True
    re_register()
    c = bv.result.get("car")
    o = {x["id"]: x for x in bv.result.get("objects", [])}
    print(f"  反転: 車 ({c['x']},{c['y']}) {c['angle']:+.0f}°（本当は ({W.x:.0f},{W.y:.0f}) {W.ang:+.0f}°）")
    print("        物体:", {k: (v["x"], v["y"]) for k, v in o.items()})
    ok &= abs(c["y"] - (BOARD_H - W.y)) < 15 and abs(c["x"] - (BOARD_W - W.x)) < 15
    ok &= abs(((c["angle"] - (W.ang + 180)) + 180) % 360 - 180) < 8
    ok &= set(o) == {"green1", "yellow1", "red1"}
    # main_haku が反転を見抜けるか
    mh = start_control("auto")
    mh.detect_field()
    print(f"  main_haku の判定: 自陣={mh.OUR_SIDE} OPP={mh.OPP} 白線 y={mh.HOME_LINE_Y}")
    ok &= mh.OUR_SIDE == "bottom"
    W.flip = False
    re_register()
    mh.detect_field()
    print(f"  もどしたときの判定: 自陣={mh.OUR_SIDE} OPP={mh.OPP} 白線 y={mh.HOME_LINE_Y}")
    ok &= mh.OUR_SIDE == "top"
    print("\n自己チェック:", "OK" if ok else "！！ 合っていないところがあります")
    return 0 if ok else 1


def drivetest(seconds=30):
    """画面を出さずに、main_haku を動かして「物体へ近づけているか」を1秒ごとに表示する"""
    bv = start_vision()
    time.sleep(1.2)
    print(f"物体を {bv.register_all()} 個 登録した")
    time.sleep(0.6)
    mh = start_control("auto")
    print(f"\n=== フィールド: {'180度回って写る' if W.flip else 'ふつう'} / FIELD={mh.FIELD} ===")
    control(True)
    t0, first = time.time(), None
    while time.time() - t0 < seconds:
        time.sleep(1.0)
        b = W.block(mh.START_TARGET) or W.blocks[0]
        d = math.hypot(W.x - b["x"], W.y - b["y"])
        first = d if first is None else first
        print(f"  t={time.time()-t0:3.0f}s 車({W.x:3.0f},{W.y:3.0f}){W.ang:+4.0f}° "
              f"{b['name']}({b['x']:3.0f},{b['y']:3.0f}) 距離{d:3.0f}px つかんでいる={W.held or '-'} {W.msg}")
        if not (_ctrl["thread"] and _ctrl["thread"].is_alive()):
            print("  （main_haku が終わった）")
            break
    print(f"\n{mh.START_TARGET} との距離: 最初 {first:.0f}px → 今 {d:.0f}px "
          f"（近づいていれば、物体の方へ進めています）")


def main():
    global SIM_PORT
    ap = argparse.ArgumentParser()
    ap.add_argument("--flip", action="store_true", help="180度回って写るフィールドにする")
    ap.add_argument("--mode", default="auto", choices=("auto", "field", "watch"), help="main_haku のモード")
    ap.add_argument("--no-car", action="store_true", help="main_haku を動かさない（認識だけ）")
    ap.add_argument("--start", action="store_true", help="起動と同時に main_haku を開始する")
    ap.add_argument("--selftest", action="store_true", help="画面を出さずに自己チェックする")
    ap.add_argument("--drivetest", action="store_true", help="画面を出さずに、物体へ近づけるか確かめる")
    ap.add_argument("--port", type=int, default=SIM_PORT, help=f"操作画面のポート（初期値 {SIM_PORT}）")
    ap.add_argument("--vision-port", type=int, default=8000, help="board_vision の画面のポート（初期値 8000）")
    ap.add_argument("--no-open", action="store_true", help="ブラウザを自動で開かない")
    a = ap.parse_args()
    SIM_PORT = a.port

    here = os.path.dirname(os.path.abspath(__file__))
    data = os.path.join(here, "sim_data")
    os.makedirs(data, exist_ok=True)
    os.chdir(data)                  # 設定ファイルは sim_data/ に作る（本番の設定を書き換えない）
    sys.path.insert(0, here)
    W.flip = a.flip

    threading.Thread(target=physics, daemon=True).start()
    if a.selftest:
        sys.exit(selftest())
    if a.drivetest:
        drivetest()
        return

    bv = start_vision(a.vision_port)
    print("盤面の四隅を自動で設定しました。物体を登録します…")
    time.sleep(1.2)
    n = bv.register_all()
    print(f"物体を {n} 個 登録しました: {[o['name'] for o in bv.cfg['objects']]}")
    if not a.no_car:
        start_control(a.mode)
        if a.start:
            control(True)
    print(f"\n  操作画面   http://localhost:{SIM_PORT}\n  認識の画面 http://localhost:{bv.PORT}\n"
          "  Ctrl+C で終了\n")
    if not a.no_open:       # 操作画面を自動で開く（認識の画面はこの中に埋め込まれている）
        threading.Timer(1.0, lambda: webbrowser.open(f"http://localhost:{SIM_PORT}")).start()
    try:
        serve(SIM_PORT, Handler, "シミュレータの操作画面")
    except KeyboardInterrupt:
        print("\n終了します")


if __name__ == "__main__":
    main()
