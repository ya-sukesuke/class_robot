#!/usr/bin/env python3
"""
board_vision.py - 天井Webカメラで盤面を認識（ノートPCで実行）

  - Webカメラは ノートPC に USB 接続
  - 盤の四隅をブラウザ上でクリック → 真上視点に射影変換
  - 色の濃い領域（彩度が高い所）を物体として拾う
    （黒い盤・白線・ロープは彩度がほぼ0なので自動で除外される）
  - 物体を1個ずつクリックして「色」と「名前」を登録 → 以後その名前で追跡
    （ライトで色が変わって見えた物体は「形」（大きさ・細長さ・四角らしさ）でも探すので、
      黄色が黄色に見えなくなっても名前を付けられる）
  - 車に貼った ArUcoマーカー（または QRコード）で車の位置と向きを検出
  - 結果を UDP でラズパイ（car_receiver.py）へ送信

使い方:  pip install opencv-python numpy   （ArUco を使うなら OpenCV 4.7 以降。古い場合は opencv-contrib-python）
         python board_vision.py
         python board_vision.py --marker   ← 印刷用の ArUcoマーカー画像 aruco_marker.png を作る
         python board_vision.py --cam 1    ← 1番のカメラを使う（ブラウザの「カメラを切り替え」でも選べる）
         python board_vision.py --no-open  ← ブラウザを自動で開かない
         起動すると http://localhost:8000 がブラウザで自動的に開く
"""
import cv2
import numpy as np
import json, threading, time, os, socket, sys, traceback, base64, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

# ===== 設定 =====
PI_IP = "192.168.96.201"      # ラズパイのIPアドレス
PI_PORT = 5005                # car_receiver.py と合わせる
SEND_HZ = 10                  # ラズパイへ送る頻度[回/秒]
CAM_ID = 2                    # 最初に使うカメラの番号。ブラウザの「カメラを切り替え」で選び直せる
                              # 最後に開いたカメラの番号は CAM_FILE に保存され、次回はそれを最初に開く
                              # 起動時に指定するなら  python board_vision.py --cam 1
CAM_SCAN = 6                  # 「カメラを切り替え」で 0〜この数−1 番のカメラを探す
CAP_W, CAP_H = 1920, 1080     # カメラの解像度（高いほどQRが読みやすい。非対応なら自動で下がる）
RAW_VIEW_W = 960              # ブラウザに表示するカメラ映像の横幅[px]（表示用に縮小するだけ）
BOARD_W, BOARD_H = 600, 300   # 補正後の盤面画像サイズ[px]。盤の実寸の縦横比に合わせる（main_haku.py と同じ値にする）
LINE_Y = 300                  # 補正後画像でこの y を超えた物体を「ライン越え」とする（表示用）
                              # 四隅を中央の仕切りでクリックしているので、仕切り = 下端(BOARD_H)
MIN_AREA = 150                # これより小さい色領域はノイズとして無視
CAR_HOLD = 0.3                # QRを一瞬見失っても、この秒数は直前の位置を保持
CAR_MARKER = "auto"           # 車の目印: "aruco"（推奨・小さくても読める） / "qr" / "auto"（両方探す）
ARUCO_ID = 0                  # 車に貼る ArUcoマーカーの ID（DICT_4X4_50）。これ以外のIDは無視する
CAR_ANGLE_OFFSET = 0          # マーカー(QR)の上辺が車のどちらを向いているか: 前=0, 左=90, 右=-90, 後ろ=180
                              # （QRの中身は何でもOK。読んだ文字列は "text" として送るだけ）
CAR_IGNORE = (45, 35, 40)     # 車の上の色（モーター・配線など）を物体と間違えないよう、車のまわりの長方形は無視する
                              # （車の中心から 後ろ[px], 前[px], 左右の半分の幅[px]）。補正後の盤面に紫の細い枠で表示
                              # ※ 前は、爪でつかむ物体を消さないよう 腕の長さ（約50px）より短くする
CAR_IGNORE_HOLD = 2.0         # 車のマーカーを見失っても、この秒数は最後の位置のまわりを無視し続ける
EDGE_IGNORE = 4               # 盤の端からこの距離[px]以内に中心がある色領域は、盤の外の物とみなして無視する
MAX_OBJECTS = 7               # 登録できる物体の数。登録した物体以外（8個目以降・ノイズ・他の色の物）は無視する
TRACK_DIST = 100              # 登録物体の最後の位置からこの距離[px]より遠い色領域には、その名前を付けない
                              # （物体が車の陰に隠れたとき、遠くの別の物に名前が移るのを防ぐ）
SELECT_DIST = 40              # 未登録の物体を選択中、この距離[px]以内に動いたものは同じ物体として選択し続ける

# --- 形で見分ける（ライトの当たり方で色が変わって見えても追えるように）---
SHAPE_MATCH = True            # True: 色が違って見えた物体も、形が似ていれば登録した名前を付ける
SHAPE_TOL = 0.5               # 形の違いがこれ以下なら「同じ形」とみなす
                              # （0 = そっくり。大きくすると別の物にも名前が付いてしまう）
SHAPE_RGB_TOL = 0.22          # ただし色がこれ以上違うものには名前を付けない（2段目「形」で使う）
                              # （0.1 = 少し違う / 0.2 = 黄↔橙くらい / 0.4 = 全然違う色）
SHAPE_RGB_TOL_PALE = 0.45     # 白っぽく写った物体を探すとき（3段目・探し直し）の色のゆるさ。
                              # 白飛びすると色は元からかなり離れるのでゆるくするが、
                              # 無制限にすると「形が似ているだけの別の色の物」に名前が移ってしまう
SHAPE_LEARN = 0.2             # 色で見つかったとき、覚えている形をこの割合だけ今の形に近づける（0 で覚え直さない）
RESCUE_MISSING = True         # True: 見えなくなった登録物体を、色の濃さの条件をゆるめて
                              # 「最後に見えた位置のまわり」だけで探し直す
                              # （強いライトが当たると色がうすく写り、ふつうのマスクから外れてしまうため）
RESCUE_CHROMA = 0.5           # ゆるめる割合（0.5 なら chroma_min の半分の濃さでも拾う）
RESCUE_DIST = 60              # 色を無視して「形」だけで探すときに、最後に見えた位置から探す距離[px]
                              # （色が全然違って見えた物体・マスクから外れた物体の探し直しに使う）
PORT = 8000
OPEN_BROWSER = True           # 起動したらブラウザで画面を自動で開く（--no-open で開かない）
CONF = "board_config.json"    # 四隅・登録物体の保存先
CAM_FILE = "camera.json"      # 最後に開いたカメラの番号の保存先（Git で管理しないので pull で消えない）
SNAP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapshots")   # 画像保存ボタンの保存先
MAX_UPSCALE_PX = 2600         # マーカー探索で拡大するときの画像の長辺の上限[px]（大きいと遅い）

# 色の初期お手本(RGB)。盤の写真から測った値。物体を登録すると、その物体の実測色もお手本に加わる
DEFAULT_COLORS = {
    "red":    [200, 32, 35],
    "orange": [213, 148, 11],
    "yellow": [220, 194, 11],
    "green":  [10, 130, 101],
    "blue":   [15, 78, 190],
}
BGR_DRAW = {"red": (0, 0, 255), "orange": (0, 140, 255), "yellow": (0, 220, 255),
            "green": (0, 160, 0), "blue": (255, 80, 0)}
BY_MARK = {"形": "shape", "形(色ちがい)": "shape?", "形(うすい色)": "pale"}   # 映像に描く印（日本語は描けないため）

#   flip: 盤が 180度 回って写るカメラ位置のとき True。補正後の画像を180度回して
#         「自陣が上(y=0側) / 中央の仕切りが下端(y=BOARD_H)」にそろえる
#         （こうしておけば main_haku.py は FIELD = "top" に固定でき、向きの推測が要らない）
cfg = {"corners": [], "chroma_min": 60, "colors": DEFAULT_COLORS, "objects": [], "flip": False,
       "first": None}        # "first": 最初に狙う物体の名前（main.py が必ず最初に引きに行く）
if os.path.exists(CONF):
    cfg.update(json.load(open(CONF)))
    for k in ("rgb_lo", "rgb_hi"):            # 旧形式の設定は無視
        cfg.pop(k, None)

def save():
    json.dump(cfg, open(CONF, "w"), ensure_ascii=False, indent=1)

qr = cv2.QRCodeDetector()
QR_DETECTORS = ([cv2.QRCodeDetectorAruco()] if hasattr(cv2, "QRCodeDetectorAruco") else []) + [qr]
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
# ArUco（OpenCV 4.7以降/以前の両方に対応）。印刷用マーカーは `python board_vision.py --marker` で作る
# （DICT_4X4_50 の ARUCO_ID 番）。aruco モジュールが無い OpenCV では QR だけで動く
_adict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50) if hasattr(cv2, "aruco") else None
detect_aruco = None
if CAR_MARKER in ("aruco", "auto") and _adict is not None:
    if hasattr(cv2.aruco, "ArucoDetector"):
        _adet = cv2.aruco.ArucoDetector(_adict, cv2.aruco.DetectorParameters())
        detect_aruco = lambda g: _adet.detectMarkers(g)
    else:
        _ap = cv2.aruco.DetectorParameters_create()
        detect_aruco = lambda g: cv2.aruco.detectMarkers(g, _adict, parameters=_ap)
elif CAR_MARKER in ("aruco", "auto"):
    print("この OpenCV には aruco モジュールがありません。QRコードだけで車を探します"
          "（ArUco を使うなら pip install -U opencv-python で 4.7 以降に）")
    CAR_MARKER = "qr"
latest_frame = None           # 画像保存ボタン用
qr_state = {"c": None, "size": 0, "text": "", "text_t": 0, "found": False, "kind": None}   # 前回見つけたQR（カメラ画像の座標）
raw_scale = 1.0               # カメラ画像 ÷ ブラウザ表示 の倍率（クリック座標の換算用）
def load_cam_id():
    """最後に開いたカメラの番号（無ければ board_config.json の古い値 → CAM_ID）"""
    try:
        return int(json.load(open(CAM_FILE))["id"])
    except (OSError, ValueError, KeyError, TypeError):
        return cfg.get("cam_id", CAM_ID)

def save_cam_id(i):
    try:
        json.dump({"id": i}, open(CAM_FILE, "w"))
    except OSError as e:
        print("カメラ番号を保存できませんでした:", e)

cam = {"id": load_cam_id(), "req": None, "open": False, "fallback": False}   # 使っているカメラ / 切り替えの要求
lock = threading.Lock()
tlock = threading.Lock()       # 追跡データ（tracker・登録）用
jpgs = {"raw": None, "board": None, "mask": None}
jpg_ver = [0]                 # 画像を更新するたびに増やす（同じ画像を何度も送らないため）
result = {}
latest_dets = []              # クリック登録用（直近フレームの物体と輪郭）
# ブラウザで選択中の物体（映像に白丸で表示）。登録済みなら id に名前、未登録なら id=None で位置 x, y で追う
selected = {"id": None, "x": None, "y": None}

def order(pts):
    """4点を 左上, 右上, 右下, 左下 の順に並べる（クリック順は自由）"""
    pts = np.array(pts, np.float32)
    s, d = pts.sum(1), np.diff(pts, axis=1).ravel()
    return np.array([pts[s.argmin()], pts[d.argmin()],
                     pts[s.argmax()], pts[d.argmax()]], np.float32)

def rgb_diff(a, b):
    """色の違い（0 = 同じ色）。明るさの影響を減らすため r:g:b の比率で比べる"""
    v = np.array(a, float); v = v / (v.sum() + 1e-6)
    w = np.array(b, float); w = w / (w.sum() + 1e-6)
    return float(np.linalg.norm(v - w))

def classify(rgb):
    """平均RGBを一番近いお手本の色に分類。
    お手本 = 初期の5色 + 登録した各物体の実測色"""
    refs = list(cfg["colors"].items()) + [(o["color"], o["rgb"]) for o in cfg["objects"]]
    best, bd = None, 1e9
    for name, ref in refs:
        d = rgb_diff(rgb, ref)
        if d < bd:
            best, bd = name, d
    return best

def shape_of(cnt):
    """輪郭の「形」を3つの数字にする（物体が回っても変わらないものを選んである）
      area   : 面積[px]
      aspect : 長辺 ÷ 短辺（細長さ。正方形・円なら 1）
      fill   : 面積 ÷ それを囲む長方形の面積（四角なら約1.0 / 円なら約0.79）"""
    area = float(cv2.contourArea(cnt))
    (_, _), (w, h), _ = cv2.minAreaRect(cnt)
    long_, short = max(w, h), max(min(w, h), 1.0)
    return {"area": area, "aspect": long_ / short, "fill": area / max(long_ * short, 1.0)}

def shape_diff(a, b):
    """形の違い（0 = そっくり / SHAPE_TOL より大きければ別の形とみなす）。
    面積と細長さは「何倍ちがうか」で比べる（カメラの高さや写り方が変わっても使えるように）"""
    if not a or not b:
        return 9.9
    def times(x, y):                 # 1.0倍 → 0, 1.5倍 → 0.5, 2倍 → 1.0
        x, y = max(float(x), 1e-6), max(float(y), 1e-6)
        return max(x / y, y / x) - 1.0
    return (0.5 * times(a["area"], b["area"])
            + 1.0 * times(a["aspect"], b["aspect"])
            + 1.0 * abs(a["fill"] - b["fill"]))

def blend_shape(old, new, k=SHAPE_LEARN):
    """覚えている形を、今見えている形に少しだけ近づける（影やライトで毎回少し変わるため）"""
    if not old:
        return dict(new)
    return {key: old[key] * (1 - k) + new[key] * k for key in new}

def sort_dets(dets, names):
    """画面の並びをそろえる：登録済みは登録順、未登録は左から"""
    dets.sort(key=lambda d: (0, names.index(d["id"]), 0) if d["registered"] else (1, d["x"], d["y"]))

class Tracker:
    """登録した物体（名前つき）を追跡する。対応づけは3段階
      1段目: 色が同じで、最後に見えた位置に一番近いもの（いちばん確かな手がかり）
      2段目: 色が少し違って見えた物体を「形」で探す（黄↔橙など）
      3段目: 色が全然違って見えた物体を、すぐ近くだけ「形」で探す（ライトで白っぽく写ったとき）
    未登録の物体には名前を付けない（id=None。画面に表示するだけで、ラズパイには送らない）"""
    def __init__(self):
        self.pos = {}          # 登録物体の最後に見えた位置  name -> (x, y)
        self.shape = {}        # 登録物体の形（色で見つかるたびに少しずつ覚え直す）  name -> shape

    def obj(self, name):
        """名前から登録情報を取り出す"""
        return next((o for o in cfg["objects"] if o["name"] == name), None)

    def last(self, o):
        """その物体が最後に見えた位置（まだ見えていなければ登録したときの位置）"""
        return self.pos.get(o["name"], (o["x"], o["y"]))

    def ref_shape(self, o):
        """覚えている形（無ければ登録したときの形。古い設定には形が無いので None になる）"""
        return self.shape.get(o["name"]) or o.get("shape")

    def learnable(self, o, shape):
        """今見えている形を覚えてよいか。登録したときの形からかけ離れていたら覚えない
        （他の物体とくっついて1つの輪郭に写ったときなどに、覚えている形が本物からずれていくのを防ぐ）"""
        base = o.get("shape")
        return not base or shape_diff(shape, base) <= SHAPE_TOL

    def take(self, d, o, by):
        """検出した領域 d に、登録物体 o の名前を付けて位置（と形）を覚える"""
        d["id"], d["registered"], d["by"] = o["name"], True, by
        self.pos[o["name"]] = (d["x"], d["y"])
        if by == "色" and d.get("shape") and SHAPE_LEARN > 0 and self.learnable(o, d["shape"]):
            self.shape[o["name"]] = blend_shape(self.ref_shape(o), d["shape"])

    def update(self, dets):
        for d in dets:
            d["id"], d["registered"], d["by"] = None, False, ""
        used_d, seen = set(), set()

        # --- 1段目: 色が同じで、最後の位置に近いもの ---
        pairs = []
        for i, d in enumerate(dets):
            for o in cfg["objects"]:
                if o["color"] == d["color"]:
                    px, py = self.last(o)
                    dist = np.hypot(d["x"] - px, d["y"] - py)
                    if dist <= TRACK_DIST:          # 遠すぎるものは同じ物体とみなさない（無視する）
                        pairs.append((dist, i, o["name"]))
        for _, i, name in sorted(pairs):            # 近い順に 1対1 で確定
            if i in used_d or name in seen:
                continue
            used_d.add(i); seen.add(name)
            self.take(dets[i], self.obj(name), "色")

        # --- 2段目・3段目: 色で見つからなかった物体を「形」で探す ---
        #   2段目「形」        … 色が少し違って見えた（黄↔橙など）→ TRACK_DIST まで探す
        #   3段目「形(色ちがい)」… 色が全然違って見えた（白っぽく写った）→ すぐ近く（RESCUE_DIST）だけ探す
        for by, rgb_tol, max_dist in (("形", SHAPE_RGB_TOL, TRACK_DIST),
                                     ("形(色ちがい)", SHAPE_RGB_TOL_PALE, RESCUE_DIST)):
            if not SHAPE_MATCH:
                break
            cands = []
            for i, d in enumerate(dets):
                if i in used_d:
                    continue
                for o in cfg["objects"]:
                    if o["name"] in seen:
                        continue
                    sd = shape_diff(d.get("shape"), self.ref_shape(o))
                    cd = rgb_diff(d["rgb"], o["rgb"])       # 登録したときの実測色と比べる
                    px, py = self.last(o)
                    dist = np.hypot(d["x"] - px, d["y"] - py)
                    if sd <= SHAPE_TOL and cd <= rgb_tol and dist <= max_dist:
                        cands.append((sd + min(cd, 1.0) + dist / max(max_dist, 1), i, o["name"]))
            for _, i, name in sorted(cands):        # 形・色・距離を合わせて、よく似ている順に確定
                if i in used_d or name in seen:
                    continue
                used_d.add(i); seen.add(name)
                self.take(dets[i], self.obj(name), by)

        names = [o["name"] for o in cfg["objects"]]
        missing = [n for n in names if n not in seen]
        sort_dets(dets, names)
        return dets, missing

    def forget(self, name=None):
        if name is None:
            self.pos.clear(); self.shape.clear()
        else:
            self.pos.pop(name, None); self.shape.pop(name, None)

tracker = Tracker()

def rescue_missing(missing, chroma, blur, dets, ign_car):
    """見えなくなった登録物体を、色の濃さの条件をゆるめて「最後に見えた位置のまわり」だけで探し直す。
    形が似ていればその名前を付ける（強いライトで色がうすく写り、ふつうのマスクから外れた物体を拾い直す）"""
    if not (RESCUE_MISSING and missing):
        return []
    lo = max(8, int(cfg["chroma_min"] * RESCUE_CHROMA))
    m = ((chroma > lo) * 255).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cands = []
    for c in cnts:
        if cv2.contourArea(c) < MIN_AREA:
            continue
        mm = cv2.moments(c)
        if mm["m00"] == 0:
            continue
        cx, cy = int(mm["m10"] / mm["m00"]), int(mm["m01"] / mm["m00"])
        if on_car(ign_car, cx, cy) or not on_board(cx, cy):
            continue
        if any(np.hypot(d["x"] - cx, d["y"] - cy) < 20 for d in dets):
            continue                        # ふつうのマスクでもう拾っている物体
        inner = np.zeros(m.shape, np.uint8)
        cv2.drawContours(inner, [c], -1, 255, -1)
        bb, gg, rr = cv2.mean(blur, inner)[:3]
        cands.append({"cnt": c, "x": cx, "y": cy, "shape": shape_of(c),
                      "rgb": [int(rr), int(gg), int(bb)]})
    # 形・色・距離を合わせて「よく似ている順」に 1対1 で確定する（Tracker.update と同じやり方）。
    # 名前の順に早い者勝ちで決めると、あとの名前にもっと合う候補を先の名前が取ってしまう
    pairs = []
    for i, cd in enumerate(cands):
        for name in missing:
            o = tracker.obj(name)
            if o is None:
                continue
            px, py = tracker.last(o)
            dist = np.hypot(cd["x"] - px, cd["y"] - py)
            if dist > RESCUE_DIST:
                continue                    # 最後に見えた所から遠いものは別の物
            sd = shape_diff(cd["shape"], tracker.ref_shape(o))
            if sd <= SHAPE_TOL and rgb_diff(cd["rgb"], o["rgb"]) <= SHAPE_RGB_TOL_PALE:
                pairs.append((sd + dist / RESCUE_DIST, i, name))
    found, used_c, seen = [], set(), set()
    for _, i, name in sorted(pairs):
        if i in used_c or name in seen:
            continue
        used_c.add(i); seen.add(name)
        o, best = tracker.obj(name), cands[i]
        d = {"color": o["color"], "x": best["x"], "y": best["y"], "crossed": best["y"] > LINE_Y,
             "rgb": best["rgb"], "_cnt": best["cnt"], "shape": best["shape"]}
        tracker.take(d, o, "形(うすい色)")
        found.append(d)
    return found

def _find_aruco(gray):
    """ID が ARUCO_ID の ArUcoマーカーの4隅を探す（等倍→2倍に拡大）。戻り値: (4隅, ID) または None"""
    if detect_aruco is None:
        return None
    h, w = gray.shape[:2]
    for s in (1, 2):
        if s > 1 and max(h, w) * s > MAX_UPSCALE_PX:   # 拡大しすぎると遅いので上限
            break
        g = gray if s == 1 else cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = detect_aruco(g)
        if ids is None:
            continue
        for c, i in zip(corners, np.asarray(ids).ravel()):
            if int(i) == ARUCO_ID:                     # 他のIDのマーカーや誤検出は無視
                return np.asarray(c).reshape(4, 2) / s, int(i)
    return None

def _find_marker(gray):
    """戻り値: (4隅, 種類, QRを見つけた画像, 倍率) または None
    auto のときは前回見つかった種類を先に試す（毎フレーム無駄な探索をしないため）"""
    kinds = []
    if CAR_MARKER in ("aruco", "auto"):
        kinds.append("aruco")
    if CAR_MARKER in ("qr", "auto"):
        kinds.append("qr")
    if qr_state["kind"] == "qr" and kinds == ["aruco", "qr"]:
        kinds = ["qr", "aruco"]
    for k in kinds:
        if k == "aruco":
            hit = _find_aruco(gray)
            if hit:
                return hit[0], f"aruco{hit[1]}", None, 1
        else:
            hit = _find_qr(gray)
            if hit:
                return hit[0], "qr", hit[1], hit[2]
    return None

def _find_qr(gray):
    """白黒画像からQRの4隅を探す。小さいQRのため、拡大・コントラスト強調・2種類の検出器を順に試す。
    戻り値: (4隅[元画像の座標], 見つけた画像, 倍率) または None"""
    h, w = gray.shape[:2]
    for s in (1, 2, 3):
        if s > 1 and max(h, w) * s > MAX_UPSCALE_PX:   # 拡大しすぎると遅いので上限
            break
        g = gray if s == 1 else cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
        for im in (g, clahe.apply(g)):
            for det in QR_DETECTORS:
                try:
                    ok, p = det.detect(im)
                except cv2.error:
                    continue
                if ok and p is not None and p.size == 8:
                    return p.reshape(4, 2) / s, im, s
    return None

def detect_car(frame, M, corners):
    """車のマーカー（ArUco/QR）を元のカメラ画像（高解像度）で探し、盤面座標に変換する"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    H, W = gray.shape
    found = None
    # 1) 前回見つけた場所の周辺だけを拡大して探す（速くて小さいQRにも強い）
    if qr_state["c"] is not None:
        cx, cy = qr_state["c"]
        r = int(max(qr_state["size"] * 2.5, 80))
        x0, y0 = max(0, int(cx) - r), max(0, int(cy) - r)
        x1, y1 = min(W, int(cx) + r), min(H, int(cy) + r)
        hit = _find_marker(gray[y0:y1, x0:x1])
        if hit:
            found = (hit[0] + [x0, y0], hit[1], hit[2], hit[3], (x0, y0))
    # 2) 見つからなければ盤の範囲全体を探す
    if found is None:
        c = np.array(corners)
        x0, y0 = np.maximum(c.min(0).astype(int) - 20, 0)
        x1, y1 = np.minimum(c.max(0).astype(int) + 20, [W, H])
        hit = _find_marker(gray[y0:y1, x0:x1])
        if hit:
            found = (hit[0] + [x0, y0], hit[1], hit[2], hit[3], (x0, y0))
    if found is None:
        qr_state["c"], qr_state["found"] = None, False
        return None
    pts, kind, im, sc, (ox, oy) = found
    qr_state["c"] = pts.mean(0)
    qr_state["size"] = float(np.linalg.norm(pts[0] - pts[2]) / 1.414)
    qr_state["found"] = True
    if ("qr" if kind == "qr" else "aruco") != qr_state["kind"]:   # 種類が変わったら前の文字列は使わない
        qr_state["text"], qr_state["text_t"] = "", 0
    qr_state["kind"] = "qr" if kind == "qr" else "aruco"
    # 中身の文字列は1秒に1回だけ読む（位置と向きには不要で、読むのは重いため）
    if kind != "qr":
        qr_state["text"] = kind                      # ArUco は "aruco0" のようにIDを入れる
    elif time.time() - qr_state["text_t"] > 1.0:
        qr_state["text_t"] = time.time()
        try:
            t, _ = qr.decode(im, ((pts - [ox, oy]) * sc).astype(np.float32).reshape(1, 4, 2))
            if t:
                qr_state["text"] = t
        except cv2.error:
            pass
    # 4隅は マーカー自身の向きで 左上,右上,右下,左下 の順に返る（ArUco・QRとも）
    p = cv2.perspectiveTransform(pts.reshape(-1, 1, 2).astype(np.float32), M).reshape(-1, 2)
    center = p.mean(0)
    top = (p[0] + p[1]) / 2             # QRの上辺の中点
    ang = float(np.degrees(np.arctan2(top[1] - center[1], top[0] - center[0])))
    ang = (ang + CAR_ANGLE_OFFSET + 180) % 360 - 180    # 貼った向きの補正（-180〜180に）
    L = np.linalg.norm(top - center) * 1.5
    front = center + L * np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
    return {"text": qr_state["text"], "x": int(center[0]), "y": int(center[1]),
            "angle": round(ang, 1), "pts": p, "front": front, "raw_pts": pts,
            "qr_px": round(qr_state["size"]), "kind": kind}

def car_box(car):
    """CAR_IGNORE の長方形の4隅（補正後の盤面の座標）"""
    back, front, half = CAR_IGNORE
    a = np.radians(car["angle"])
    f, l = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
    c = np.array([car["x"], car["y"]], float)
    return np.array([c + front * f + half * l, c + front * f - half * l,
                     c - back * f - half * l, c - back * f + half * l], np.float32)

def on_car(car, x, y):
    """点(x, y) が車のまわりの無視する長方形の中か"""
    if not car:
        return False
    back, front, half = CAR_IGNORE
    a = np.radians(car["angle"])
    dx, dy = x - car["x"], y - car["y"]
    along = dx * np.cos(a) + dy * np.sin(a)          # 前が +
    side = -dx * np.sin(a) + dy * np.cos(a)
    return -back <= along <= front and abs(side) <= half

def on_board(x, y):
    """点(x, y) が盤の端から EDGE_IGNORE 以上内側か"""
    m = EDGE_IGNORE
    return m <= x <= BOARD_W - m and m <= y <= BOARD_H - m

def put_label(img, text, org, fg=(255, 255, 255), bg=(30, 30, 30), scale=0.5, thick=1):
    """背景つきの文字（映像の上でも読みやすいように）"""
    font = cv2.FONT_HERSHEY_SIMPLEX
    (w, h), b = cv2.getTextSize(text, font, scale, thick)
    x, y = int(org[0]), int(org[1])
    x = max(0, min(img.shape[1] - w - 6, x))
    y = max(h + 4, min(img.shape[0] - b - 2, y))
    cv2.rectangle(img, (x - 3, y - h - 4), (x + w + 3, y + b + 1), bg, -1)
    cv2.putText(img, text, (x, y), font, scale, fg, thick, cv2.LINE_AA)


def follow_selected(dets):
    """未登録の物体を選択中なら、動いても近い物体を追って選択し続ける。選択中の物体を返す"""
    if selected["id"] is not None:
        return next((d for d in dets if d["id"] == selected["id"]), None)
    if selected["x"] is None:
        return None
    cand = [d for d in dets if not d["registered"]]
    if not cand:
        return None
    d = min(cand, key=lambda d: np.hypot(d["x"] - selected["x"], d["y"] - selected["y"]))
    if np.hypot(d["x"] - selected["x"], d["y"] - selected["y"]) > SELECT_DIST:
        return None
    selected["x"], selected["y"] = d["x"], d["y"]
    return d


def _video_capture(i):
    if sys.platform.startswith("win"):
        return cv2.VideoCapture(i, cv2.CAP_DSHOW)   # Windowsは起動が速いDirectShow
    return cv2.VideoCapture(i)


def _first_frame(cap, tries=30):
    """開いた直後は読めないことがあるので、少し待ちながら最初の1枚を読む"""
    for _ in range(tries):
        ok, f = cap.read()
        if ok and f is not None:
            return f
        time.sleep(0.05)
    return None


def open_cam(i):
    """カメラ i を高解像度で開く。戻り値: (cap, 最初の画像) または None"""
    cap = _video_capture(i)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 高解像度でもコマ落ちしにくい形式
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAP_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAP_H)
    f = _first_frame(cap)
    if f is None:
        cap.release()
        return None
    return cap, f


def _thumb(i, f, current):
    h, w = f.shape[:2]
    t = cv2.resize(f, (240, int(240 * h / w)))
    b = base64.b64encode(cv2.imencode(".jpg", t, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()).decode()
    return {"id": i, "w": w, "h": h, "current": current, "img": "data:image/jpeg;base64," + b}


def probe_cams():
    """0〜CAM_SCAN−1 番のカメラを開いてみて、映ったものの番号と縮小画像を返す（切り替えの画面用）"""
    res = []
    for i in range(CAM_SCAN):
        if i == cam["id"] and cam["open"]:          # 使用中のカメラは開き直さず、今の画像を使う
            with lock:
                f = latest_frame
            if f is not None:
                res.append(_thumb(i, f, True))
            continue
        cap = _video_capture(i)
        try:
            if not cap.isOpened():
                continue
            f = _first_frame(cap, 20)
            if f is not None:
                res.append(_thumb(i, f, False))
        finally:
            cap.release()
    return res


def no_camera_view(msg):
    """カメラが無いときにブラウザへ出す画像"""
    img = np.full((BOARD_H, BOARD_W, 3), (70, 60, 55), np.uint8)
    put_label(img, msg, (20, BOARD_H // 2), scale=0.55, bg=(40, 40, 200))
    j = cv2.imencode(".jpg", img)[1].tobytes()
    with lock:
        jpgs["raw"] = jpgs["board"] = jpgs["mask"] = j
        jpg_ver[0] += 1
        result.clear()
        result.update({"objects": [], "missing": [], "car": None, "unregistered": [], "selected": None,
                       "corners": len(cfg["corners"])})


def setup_cam(frame):
    """カメラを開いた（切り替えた）ときの準備：表示の倍率と、四隅の座標の解像度換算"""
    global raw_scale
    fh, fw = frame.shape[:2]
    print(f"カメラ {cam['id']} を使います  解像度: {fw}x{fh}")
    raw_scale = fw / RAW_VIEW_W
    ow, oh = cfg.get("frame_size", [640, 480])      # 四隅を指定したときの解像度（旧設定は640x480）
    if cfg["corners"] and (ow, oh) != (fw, fh):
        if abs(ow / oh - fw / fh) < 0.03:            # 縦横比が同じ → 四隅を換算
            cfg["corners"] = [[x * fw / ow, y * fh / oh] for x, y in cfg["corners"]]
            print(f"四隅の座標を {ow}x{oh} → {fw}x{fh} に換算しました")
        else:                                        # 縦横比が違う → 写る範囲が変わるので指定し直し
            cfg["corners"] = []
            print("解像度の縦横比が変わったので、ブラウザで四隅を指定し直してください")
    cfg["frame_size"] = [fw, fh]
    save()
    if not cam["fallback"]:              # 自分で選んだ（保存してある）カメラが開けたときだけ保存し直す
        save_cam_id(cam["id"])


def loop():
    global latest_dets, latest_frame
    dst = np.float32([[0, 0], [BOARD_W, 0], [BOARD_W, BOARD_H], [0, BOARD_H]])
    # 盤が180度回って写るとき用。出力の四隅を入れ替えるだけで、物体の位置も車の角度も
    # （どちらも M を通して盤面座標に直すので）まとめて「自陣が上」にそろう
    dst_flip = np.float32([[BOARD_W, BOARD_H], [0, BOARD_H], [0, 0], [BOARD_W, 0]])
    font = cv2.FONT_HERSHEY_SIMPLEX
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    last_print = last_send = 0
    last_car, last_car_t = None, 0
    last_err_t = 0
    cap, fails, warned = None, 0, None
    last_dark_t = 0

    while True:
        if cam["req"] is not None:                  # ブラウザでカメラを切り替えた
            if cap is not None:
                cap.release()
            cap, cam["id"], cam["req"], cam["open"] = None, cam["req"], None, False
            cam["fallback"] = False
            save_cam_id(cam["id"])                  # 選んだカメラを次回も最初に開く
        if cap is None:
            r = open_cam(cam["id"])
            if r is None and not cam["fallback"] and warned is None:
                # 保存してあるカメラが開けない → ほかの番号を順に試す（保存した番号は変えない）
                for i in range(CAM_SCAN):
                    if i != cam["id"]:
                        r = open_cam(i)
                        if r is not None:
                            print(f"カメラ {cam['id']} が開けないので、代わりにカメラ {i} を使います"
                                  "（違うなら「カメラを切り替え」で選ぶと、次回からそれを使います）")
                            cam["id"], cam["fallback"] = i, True
                            break
            if r is None:
                if warned != cam["id"]:
                    warned = cam["id"]
                    print(f"カメラ {cam['id']} が開けません。ブラウザの「カメラを切り替え」で選んでください")
                no_camera_view(f"Camera {cam['id']} not available - choose another camera")
                time.sleep(1)
                continue
            cap, frame = r
            cam["open"], fails, warned = True, 0, None
            setup_cam(frame)
        ok, frame = cap.read()
        if not ok:
            fails += 1
            if fails > 60:                           # 3秒くらい読めない → 抜かれた？ 開き直す
                print("カメラの画像が来ません。開き直します")
                cap.release()
                cap, cam["open"] = None, False
            time.sleep(0.05)
            continue
        fails = 0
        if time.time() - last_dark_t > 5 and frame.mean() < 3:     # 真っ黒な画像が来ている
            last_dark_t = time.time()
            print(f"カメラ {cam['id']} の画像が真っ黒です（レンズのふた／カメラの使用許可／"
                  "別のアプリがカメラを使っていないか確かめる。違うカメラなら「カメラを切り替え」）")
        try:      # 1フレームの処理でエラーが出ても、映像を止めずに次のフレームへ進む
            corners4 = list(cfg["corners"])
            chroma_min = cfg["chroma_min"]

            raw = cv2.resize(frame, (RAW_VIEW_W, int(frame.shape[0] / raw_scale)))   # 表示用に縮小
            pts = [(int(x / raw_scale), int(y / raw_scale)) for x, y in corners4]
            if len(pts) == 4:
                cv2.polylines(raw, [np.array(order(pts), np.int32)], True, (80, 220, 120), 1, cv2.LINE_AA)
            for i, (x, y) in enumerate(pts):
                cv2.circle(raw, (x, y), 7, (255, 255, 255), -1, cv2.LINE_AA)
                cv2.circle(raw, (x, y), 5, (60, 60, 230), -1, cv2.LINE_AA)
                put_label(raw, str(i + 1), (x + 10, y - 8), bg=(60, 60, 230))

            out = {"objects": [], "missing": [], "car": None, "unregistered": [], "selected": None,
                   "corners": len(corners4)}
            dets = []
            if len(corners4) == 4:
                M = cv2.getPerspectiveTransform(order(corners4), dst_flip if cfg.get("flip") else dst)
                board = cv2.warpPerspective(frame, M, (BOARD_W, BOARD_H))
                blur = cv2.GaussianBlur(board, (5, 5), 0)
                vis = board.copy()
                cv2.line(vis, (0, LINE_Y - 1), (BOARD_W, LINE_Y - 1), (0, 220, 255), 2)

                # --- QRで車検出（物体より先に。車の上の色を物体と間違えないため）---
                try:
                    car = detect_car(frame, M, corners4)
                except Exception:                      # 検出で予期しないエラーが出ても認識ループは止めない
                    if time.time() - last_err_t > 5:   # 毎フレーム出すと読めないので5秒に1回
                        last_err_t = time.time()
                        print("車の検出でエラー（プログラムの不具合の可能性）:")
                        traceback.print_exc()
                    car = None
                    qr_state["c"], qr_state["found"] = None, False
                now = time.time()
                if car:
                    last_car, last_car_t = car, now
                elif last_car and now - last_car_t < CAR_HOLD:
                    car = last_car
                out["car_found"] = bool(qr_state["found"])
                out["car_info"] = None
                if qr_state["found"]:
                    cv2.polylines(raw, [(car["raw_pts"] / raw_scale).astype(np.int32)], True, (255, 0, 255), 2,
                                  cv2.LINE_AA)
                    out["car_info"] = {"kind": car["kind"], "px": car["qr_px"]}
                if car:
                    out["car"] = {k: car[k] for k in ("text", "x", "y", "angle")}
                    box = car_box(car).astype(np.int32)       # 無視する範囲（紫の細線）
                    cv2.polylines(vis, [box], True, (200, 80, 200), 1, cv2.LINE_AA)
                    cv2.polylines(vis, [car["pts"].astype(np.int32)], True, (255, 0, 255), 2, cv2.LINE_AA)
                    cv2.arrowedLine(vis, (car["x"], car["y"]), (int(car["front"][0]), int(car["front"][1])),
                                    (255, 0, 255), 2, cv2.LINE_AA, tipLength=0.3)
                    put_label(vis, f"{car['angle']:.0f} deg", (car["x"] + 10, car["y"] + 22), bg=(160, 0, 160))
                # --- 色の濃い領域 = 物体 ---
                ign_car = car or (last_car if last_car and now - last_car_t < CAR_IGNORE_HOLD else None)
                b16 = blur.astype(np.int16)
                chroma = b16.max(2) - b16.min(2)          # RGBの最大-最小（白・黒・灰色は小さい）
                mask = ((chroma > chroma_min) * 255).astype(np.uint8)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
                cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for c in cnts:
                    if cv2.contourArea(c) < MIN_AREA:
                        continue
                    m = cv2.moments(c)
                    cx, cy = int(m["m10"] / m["m00"]), int(m["m01"] / m["m00"])
                    if on_car(ign_car, cx, cy) or not on_board(cx, cy):
                        continue                    # 車の上（モーターなど）や盤の外の色は物体にしない
                    inner = np.zeros(mask.shape, np.uint8)
                    cv2.drawContours(inner, [c], -1, 255, -1)
                    bb, gg, rr = cv2.mean(blur, inner & mask)[:3]
                    rgb = [int(rr), int(gg), int(bb)]
                    dets.append({"color": classify(rgb), "x": cx, "y": cy,
                                 "crossed": cy > LINE_Y, "rgb": rgb, "_cnt": c,
                                 "shape": shape_of(c)})

                # --- 登録した名前を付ける（色 → 形 の順。それでも見つからなければ探し直す）---
                with tlock:
                    dets, missing = tracker.update(dets)
                    extra = rescue_missing(missing, chroma, blur, dets, ign_car)
                    if extra:
                        dets += extra
                        got = {d["id"] for d in extra}
                        missing = [n for n in missing if n not in got]
                        sort_dets(dets, [o["name"] for o in cfg["objects"]])
                out["missing"] = missing
                sel = follow_selected(dets)
                for d in dets:
                    c = d["_cnt"]
                    cx, cy = d["x"], d["y"]
                    col = BGR_DRAW.get(d["color"], (255, 255, 255))
                    if d["registered"]:                      # 登録済み：色の太枠＋名前
                        by = d.get("by", "色")
                        cv2.drawContours(vis, [c], -1, col, 2, cv2.LINE_AA)
                        put_label(vis, d["id"] + ("" if by == "色" else "~") + (" !" if d["crossed"] else ""),
                                  (cx + 8, cy - 6), bg=col,
                                  fg=(0, 0, 0) if d["color"] in ("yellow", "orange") else (255, 255, 255))
                        if by != "色":                       # 形で見つけた（色が変わって見えた）
                            put_label(vis, BY_MARK.get(by, "shape"), (cx + 8, cy + 12),
                                      bg=(60, 60, 60), scale=0.4)
                    else:                                    # 未登録：細い灰色の枠だけ（送信しない）
                        cv2.drawContours(vis, [c], -1, (170, 170, 170), 1, cv2.LINE_AA)
                        put_label(vis, "?", (cx + 8, cy - 6), fg=(220, 220, 220), scale=0.45)
                    cv2.circle(vis, (cx, cy), 3, (255, 255, 255), -1, cv2.LINE_AA)
                    if d["registered"]:
                        out["objects"].append(dict({k: d[k] for k in
                                                   ("id", "color", "x", "y", "crossed", "registered", "rgb")},
                                                   by=d.get("by", "色")))
                    else:
                        out["unregistered"].append({k: d[k] for k in ("color", "x", "y")})
                if sel is not None:
                    cv2.circle(vis, (sel["x"], sel["y"]), 26, (255, 255, 255), 2, cv2.LINE_AA)
                    cv2.circle(vis, (sel["x"], sel["y"]), 29, (0, 0, 0), 1, cv2.LINE_AA)
                out["selected"] = None if sel is None else {k: sel[k] for k in ("id", "color", "x", "y", "registered")}
                # 向きの確認用。board_vision は「自陣が上 / 仕切りが下端」で出す約束
                put_label(vis, "our back wall (y=0)", (8, 20), bg=(45, 45, 45), scale=0.45)
                put_label(vis, f"center line / opponent (y={BOARD_H})", (8, BOARD_H - 8),
                          bg=(45, 45, 45), scale=0.45)

            else:
                vis = np.zeros((BOARD_H, BOARD_W, 3), np.uint8)
                mask = vis[:, :, 0]
                vis[:] = (32, 28, 26)
                put_label(vis, f"Click 4 board corners on camera view  ({len(corners4)}/4)",
                          (30, BOARD_H // 2), scale=0.6, bg=(32, 28, 26))

            with lock:
                latest_frame = frame
                latest_dets = dets
                jpgs["raw"] = cv2.imencode(".jpg", raw)[1].tobytes()
                jpgs["board"] = cv2.imencode(".jpg", vis)[1].tobytes()
                jpgs["mask"] = cv2.imencode(".jpg", mask)[1].tobytes()
                jpg_ver[0] += 1
                result.clear()
                result.update(out)
            if time.time() - last_send > 1 / SEND_HZ:
                send = {k: out[k] for k in ("objects", "missing", "car")}   # 登録した物体と車だけ送る
                send["first"] = cfg.get("first")    # 最初に狙う物体の名前（指定なしなら None）
                send["t"] = time.time()
                try:
                    sock.sendto(json.dumps(send).encode(), (PI_IP, PI_PORT))
                except OSError as e:
                    print("送信エラー:", e)
                last_send = time.time()
            if time.time() - last_print > 1:
                print({k: out[k] for k in ("objects", "missing", "car")})
                last_print = time.time()
        except Exception:
            if time.time() - last_err_t > 5:   # 毎フレーム出すと読めないので5秒に1回
                last_err_t = time.time()
                print("映像の処理でエラー（このフレームは飛ばします）:")
                traceback.print_exc()
            time.sleep(0.05)

def find_hit(x, y):
    """クリック位置の物体を返す（外していても 30px 以内なら一番近い物体）"""
    with lock:
        dets = list(latest_dets)
    for d in dets:
        if cv2.pointPolygonTest(d["_cnt"], (float(x), float(y)), False) >= 0:
            return d
    if dets:
        d = min(dets, key=lambda d: np.hypot(d["x"] - x, d["y"] - y))
        if np.hypot(d["x"] - x, d["y"] - y) < 30:
            return d
    return None

def selected_det():
    """今選択している物体（見えていなければ None）"""
    with lock:
        dets = list(latest_dets)
    return follow_selected(dets)

def register(color, name):
    """選択中の物体を、指定の色・名前で登録（登録済みなら名前・色を変更）"""
    if color not in DEFAULT_COLORS:
        return "色を選んでください"
    hit = selected_det()
    if hit is None:
        return "選択中の物体が見えていません。もう一度物体を選び直してください"
    names = {o["name"] for o in cfg["objects"]}
    if not hit["registered"] and name not in names and len(names) >= MAX_OBJECTS:
        return f"登録できるのは {MAX_OBJECTS} 個までです。いらない物体を削除してから登録してください"
    with tlock:
        _register(hit, color, name)
    selected.update(id=name, x=None, y=None)
    return "ok"

def next_name(color, taken):
    """色の名前＋空いている一番小さい番号（例: green1 が使われていれば green2）"""
    n = 1
    while f"{color}{n}" in taken:
        n += 1
    return f"{color}{n}"

def register_all():
    """今見えている未登録の物体を、左から順に 色＋番号 の名前で登録する（合わせて MAX_OBJECTS 個まで）。登録した数を返す"""
    with lock:
        dets = [d for d in latest_dets if not d["registered"]]
    with tlock:
        taken = {o["name"] for o in cfg["objects"]}
        dets = sorted(dets, key=lambda d: (d["x"], d["y"]))[:max(0, MAX_OBJECTS - len(taken))]
        for d in dets:
            name = next_name(d["color"], taken)
            taken.add(name)
            _register(d, d["color"], name)
    selected.update(id=None, x=None, y=None)
    return len(dets)

def _register(hit, color, name):
    old = hit["id"] if hit["registered"] else None     # 登録済みの物体の名前・色を変更
    objs = [o for o in cfg["objects"] if o["name"] not in (name, old)]
    for o in cfg["objects"]:
        if o not in objs:
            tracker.forget(o["name"])
    objs.append({"name": name, "color": color, "rgb": hit["rgb"], "x": hit["x"], "y": hit["y"],
                 "shape": hit.get("shape")})
    cfg["objects"] = objs
    tracker.pos[name] = (hit["x"], hit["y"])
    tracker.shape[name] = dict(hit["shape"]) if hit.get("shape") else None
    save()
    sh = hit.get("shape")
    print(f"登録: {name} = {color}  RGB={hit['rgb']}  位置=({hit['x']},{hit['y']})"
          + (f"  形=面積{sh['area']:.0f}px 細長さ{sh['aspect']:.2f} 四角らしさ{sh['fill']:.2f}" if sh else ""))

PAGE = r"""<!doctype html><html lang=ja><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Board Vision</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--fg:#1d2330;--sub:#6b7385;--line:#e3e6ec;--accent:#2f6fed;
  --ok:#1f9d55;--ng:#d64545;--warn:#c98a00;--chip:#eef1f6;--shadow:0 1px 2px rgba(0,0,0,.05),0 2px 8px rgba(0,0,0,.04)}
@media (prefers-color-scheme:dark){:root{--bg:#14161b;--card:#1d2027;--fg:#e7e9ee;--sub:#9198a8;--line:#2d313b;
  --accent:#5b8cff;--chip:#272b34;--shadow:none}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,-apple-system,"Hiragino Sans","Noto Sans JP",sans-serif}
header{display:flex;align-items:center;gap:16px;flex-wrap:wrap;padding:12px 20px;background:var(--card);
  border-bottom:1px solid var(--line);position:sticky;top:0;z-index:5}
header h1{font-size:17px;margin:0;font-weight:700;letter-spacing:.02em}
.pills{display:flex;gap:8px;flex-wrap:wrap;margin-left:auto}
.pill{display:inline-flex;align-items:center;gap:6px;padding:3px 10px;border-radius:999px;background:var(--chip);
  font-size:12.5px;color:var(--sub);white-space:nowrap}
.pill b{color:var(--fg);font-weight:600}
.dot{width:8px;height:8px;border-radius:50%;background:var(--sub)}
.dot.ok{background:var(--ok)} .dot.ng{background:var(--ng)} .dot.warn{background:var(--warn)}
main{display:grid;grid-template-columns:minmax(0,1.7fr) minmax(300px,1fr);gap:16px;padding:16px 20px;max-width:1500px;margin:0 auto}
@media (max-width:900px){main{grid-template-columns:1fr;padding:12px}}
.col{display:flex;flex-direction:column;gap:16px;min-width:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;box-shadow:var(--shadow);padding:14px 16px}
.card h2{font-size:14px;margin:0 0 10px;display:flex;align-items:center;gap:8px}
.card h2 .n{display:inline-grid;place-items:center;width:20px;height:20px;border-radius:50%;background:var(--accent);
  color:#fff;font-size:12px}
.card h2 .r{margin-left:auto;display:flex;gap:6px}
.hint{color:var(--sub);font-size:12.5px;margin:6px 0 0}
.view{position:relative;border-radius:8px;overflow:hidden;background:#000;line-height:0}
.view img{width:100%;display:block;cursor:crosshair}
.mask{position:absolute;right:8px;bottom:8px;width:28%;border:1px solid rgba(255,255,255,.5);border-radius:6px;
  display:none;cursor:default}
.view.showmask .mask{display:block}
button{font:inherit;border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:8px;
  padding:5px 12px;cursor:pointer}
button:hover{border-color:var(--sub)}
button.primary{background:var(--accent);border-color:var(--accent);color:#fff;font-weight:600;padding:7px 18px}
button.danger{color:var(--ng)}
button.small{padding:2px 8px;font-size:12.5px}
.step{margin-top:12px}
.step .lab{font-size:12px;color:var(--sub);margin-bottom:6px}
.chips{display:flex;flex-wrap:wrap;gap:6px}
.chip{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;background:var(--chip);
  border:2px solid transparent;cursor:pointer;font-size:13px}
.chip.unreg{color:var(--sub);border-style:dashed;border-color:var(--line)}
.chip.on{border-color:var(--accent);border-style:solid;color:var(--fg)}
.sw{width:12px;height:12px;border-radius:50%;display:inline-block;flex:none}
.colors{display:flex;gap:8px;flex-wrap:wrap}
.cb{width:40px;height:40px;border-radius:50%;border:3px solid var(--card);box-shadow:0 0 0 1px var(--line);padding:0}
.cb.on{box-shadow:0 0 0 3px var(--accent)}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
input[type=text]{font:inherit;padding:6px 10px;border:1px solid var(--line);border-radius:8px;background:var(--bg);
  color:var(--fg);width:160px}
.sel{padding:8px 10px;border-radius:8px;background:var(--chip);font-size:13px;min-height:36px}
.msg{font-size:13px;min-height:20px;margin-top:6px}
.msg.err{color:var(--ng)} .msg.ok{color:var(--ok)}
table{width:100%;border-collapse:collapse;font-size:13px}
th{text-align:left;color:var(--sub);font-weight:500;font-size:12px}
th,td{padding:6px 4px;border-bottom:1px solid var(--line)}
tr:last-child td{border-bottom:0}
td.mono{font-variant-numeric:tabular-nums;color:var(--sub)}
.miss{color:var(--ng);font-size:12px}
.empty{color:var(--sub);font-size:13px;padding:4px 0}
input[type=range]{width:100%;accent-color:var(--accent)}
.lab{font-size:12px;color:var(--sub);margin-bottom:6px}
#campanel{margin-bottom:12px;padding:10px;border-radius:8px;background:var(--chip)}
.cams{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px}
.cam{border:2px solid transparent;border-radius:8px;overflow:hidden;cursor:pointer;background:var(--card);font-size:12.5px}
.cam img{width:100%;display:block}
.cam div{padding:4px 8px}
.cam.on{border-color:var(--accent)}
.cam:hover{border-color:var(--sub)}
.guide{display:flex;align-items:center;gap:10px;flex-wrap:wrap;padding:10px 12px;border-radius:8px;
  background:var(--chip);font-size:13.5px;border-left:4px solid var(--sub)}
.guide.todo{border-left-color:var(--warn)} .guide.done{border-left-color:var(--ok)}
.guide b{font-size:15px}
.guide button{margin-left:auto}
.chip .cnt{font-size:11px;color:var(--sub)}
.tabs{display:flex;gap:4px;background:var(--chip);padding:3px;border-radius:10px}
.tab{border:0;background:transparent;color:var(--sub);padding:6px 14px;border-radius:8px;display:flex;align-items:center;gap:6px;font-weight:600}
.tab .n{display:inline-grid;place-items:center;width:18px;height:18px;border-radius:50%;background:var(--sub);color:var(--card);font-size:11px}
.tab.on{background:var(--card);color:var(--fg);box-shadow:var(--shadow)}
.tab.on .n{background:var(--accent);color:#fff}
main[hidden]{display:none}
details summary{cursor:pointer;color:var(--sub);font-size:13px}
pre{font-size:11.5px;max-height:260px;overflow:auto;background:var(--bg);padding:8px;border-radius:8px;margin:8px 0 0}
</style>

<header>
  <h1>Board Vision</h1>
  <nav class=tabs>
    <button class=tab data-tab=corner><span class=n>1</span>四隅の指定</button>
    <button class=tab data-tab=reg><span class=n>2</span>物体の登録</button>
  </nav>
  <div class=pills>
    <span class=pill><span class=dot id=d_cam></span>カメラ <b id=p_cam>-</b></span>
    <span class=pill><span class=dot id=d_corner></span>四隅 <b id=p_corner>-</b></span>
    <span class=pill><span class=dot id=d_car></span>車 <b id=p_car>-</b></span>
    <span class=pill><span class=dot id=d_obj></span>登録物体 <b id=p_obj>-</b></span>
    <span class=pill>送信先 <b>__PI__</b></span>
  </div>
</header>

<!-- ① 四隅の指定 -->
<main id=page-corner hidden>
<div class=col>
  <section class=card>
    <h2>カメラ映像 — 盤の四隅をクリック</h2>
    <div class=view><img id=raw alt="カメラ映像"></div>
    <p class=hint>盤の四隅を4回クリック（順番は自由）。4点そろったら、それ以上クリックしても変わりません。</p>
  </section>
</div>
<div class=col>
  <section class=card>
    <h2>四隅</h2>
    <div class=guide id=cguide></div>
    <div class="row" style="margin-top:10px">
      <button id=resetbtn>四隅リセット（やり直す）</button>
      <button id=flipbtn>自陣が下に写っている → 180度回す</button>
    </div>
    <p class=hint id=fliphint></p>
    <div class=msg id=cmsg></div>
  </section>
  <section class=card>
    <h2>補正後の盤面（確認用）</h2>
    <div class=view><img id=board2 alt="補正後の盤面" style="cursor:default"></div>
    <p class=hint>盤がまっすぐ長方形に写っていればOK。終わったら「② 物体の登録」へ。</p>
  </section>
  <section class=card>
    <h2>カメラ<span class=r>
      <button class=small id=cambtn>カメラを切り替え</button>
      <button class=small id=snapbtn>画像を保存</button></span></h2>
    <div id=campanel hidden>
      <div class=lab id=camlab>カメラを探しています…</div>
      <div class=cams id=cams></div>
    </div>
    <p class=hint>天井のカメラが映っていないときは「カメラを切り替え」で選び直す。</p>
  </section>
</div>
</main>

<!-- ② 物体の登録 -->
<main id=page-reg hidden>
<div class=col>
  <section class=card>
    <h2>盤面<span class=r>
      <button class=small id=maskbtn>マスク表示</button></span></h2>
    <div class=view id=boardview>
      <img id=board alt="補正後の盤面">
      <img class=mask id=mask alt="マスク">
    </div>
    <p class=hint>物体をクリックすると選択できます。登録済みは色つきの枠と名前、未登録は灰色の枠と「?」で表示されます（未登録はラズパイへ送りません）。</p>
  </section>
  <section class=card>
    <h2>設定</h2>
    <div class=row style="justify-content:space-between"><span>彩度しきい値</span><b id=cmv></b></div>
    <input type=range id=cm min=10 max=200>
    <p class=hint>白線や影まで拾うなら上げる／物体が欠けるなら下げる（「マスク表示」で白く写る所が物体）</p>
    <details style="margin-top:10px"><summary>送信データ（確認用）</summary><pre id=out></pre></details>
  </section>
</div>

<div class=col>
  <section class=card>
    <h2>物体を登録</h2>
    <div class=guide id=guide></div>
    <div class=step>
      <div class=lab>① 物体を選ぶ（盤面の映像をクリックしても選べます）</div>
      <div class=chips id=dets></div>
    </div>
    <div class=step>
      <div class=lab>選択中</div>
      <div class=sel id=sel>なし</div>
    </div>
    <div class=step>
      <div class=lab>② 色（自動で選ばれます。違っていたら押し直す）</div>
      <div class=colors>
        <button class=cb data-c=red style="background:#d63a3a" title=red></button>
        <button class=cb data-c=orange style="background:#f08a1c" title=orange></button>
        <button class=cb data-c=yellow style="background:#f2cc1d" title=yellow></button>
        <button class=cb data-c=green style="background:#1c9a6c" title=green></button>
        <button class=cb data-c=blue style="background:#2a62d4" title=blue></button>
      </div>
    </div>
    <div class=step>
      <div class=lab>③ 名前（自動で入ります。変えてもOK・半角英数字）</div>
      <div class=row>
        <input type=text id=objname placeholder="例: green1" autocomplete=off>
        <button class=primary id=regbtn>登録</button>
      </div>
      <p class=hint>Enter キーでも登録できます。登録すると次の未登録の物体が自動で選ばれます。</p>
      <div class=msg id=msg></div>
    </div>
  </section>

  <section class=card>
    <h2>登録済み<span class=r><button class="small danger" id=clearbtn>全部消す</button></span></h2>
    <div id=tbl></div>
  </section>
</div>
</main>

<script>
const $ = id => document.getElementById(id);
const COLORS = {red:'#d63a3a', orange:'#f08a1c', yellow:'#f2cc1d', green:'#1c9a6c', blue:'#2a62d4'};
let sel = null;          // 選択中 {id, color, x, y, registered}
let firstName = null;    // 最初に狙う物体の名前
let selColor = null;
let lastJ = null, regObjs = [];
const MAX_OBJ = __MAX_OBJ__;   // 登録できる物体の数（これ以外は無視）

function pos(img, e) {
  const b = img.getBoundingClientRect();
  return [(e.clientX - b.left) * img.naturalWidth / b.width, (e.clientY - b.top) * img.naturalHeight / b.height];
}
function msg(t, cls) { $('msg').textContent = t || ''; $('msg').className = 'msg ' + (cls || ''); }
function setColor(c) {
  if (c != selColor && autoName && sel && !sel.registered) {
    selColor = c; $('objname').value = suggest(c);     // 色を変えたら、提案する名前も変える
  }
  selColor = c;
  document.querySelectorAll('.cb').forEach(b => b.classList.toggle('on', b.dataset.c == c));
}
let autoName = true;      // 名前欄が自動の提案のままか（自分で書き換えたら false）
function suggest(color) {  // 色の名前＋空いている一番小さい番号
  const taken = new Set(regObjs.map(o => o.name));
  let n = 1; while (taken.has(color + n)) n++;
  return color + n;
}
function showSel(d, keepMsg) {
  if (d.error) { msg(d.error, 'err'); return; }
  sel = d;
  setColor(d.color);
  $('objname').value = d.registered ? d.id : suggest(d.color);
  autoName = !d.registered;
  if (!keepMsg) msg('');
  renderSel(); renderDets();
  $('objname').focus(); $('objname').select();
}
$('objname').oninput = () => { autoName = false; };
function selectNext(keepMsg) {   // 一番左の未登録の物体を選ぶ（無ければ選択を外す）
  const u = lastJ && lastJ.unregistered.slice().sort((a, b) => a.x - b.x)[0];
  if (u) fetch(`/select?x=${u.x}&y=${u.y}`).then(r => r.json()).then(d => showSel(d, keepMsg));
  else { sel = null; renderSel(); renderDets(); fetch('/unselect'); }
}
function registerAll() {
  const n = Math.min(lastJ ? lastJ.unregistered.length : 0, MAX_OBJ - regObjs.length);
  if (n <= 0) return;
  if (!confirm(`未登録の物体 ${n} 個を（左から順に）、色＋番号（例: green1）の名前でまとめて登録しますか？`)) return;
  fetch('/register_all').then(r => r.json()).then(r => {
    msg(`${r.n} 個を登録しました。色と名前が合っているか一覧で確かめてください`, 'ok');
    sel = null; renderSel(); load();
  });
}
function renderGuide() {   // 中身が変わったときだけ書き換える（ボタンを押している最中に消えないように）
  const g = {className: '', innerHTML: ''};
  _guide(g);
  const key = g.className + g.innerHTML;
  if (key != renderGuide.key) {
    renderGuide.key = key; $('guide').className = g.className; $('guide').innerHTML = g.innerHTML;
  }
}
function _guide(g) {
  if (!lastJ || lastJ.corners < 4) {
    g.className = 'guide todo'; g.innerHTML = '<span>まず <b>①</b> のカメラ映像で盤の四隅を指定してください</span>'; return;
  }
  const n = lastJ.unregistered.length, m = (lastJ.missing || []).length;
  if (regObjs.length >= MAX_OBJ) {
    g.className = 'guide done';
    g.innerHTML = (m ? `<span>${MAX_OBJ} 個登録済み。ただし <b>${m} 個</b> が今見えていません</span>`
                     : `<span>✓ ${MAX_OBJ} 個登録済み。ラズパイへ送信中</span>`)
                + (n ? `<span>（ほかの ${n} 個の「?」は無視します）</span>` : '');
  } else if (n) {
    g.className = 'guide todo';
    g.innerHTML = `<span>未登録の物体が <b>${n} 個</b> あります（映像の「?」）</span>
      <button class=small onclick="registerAll()">まとめて登録</button>`;
  } else if (regObjs.length) {
    g.className = 'guide done';
    g.innerHTML = m ? `<span>すべて登録済み（${regObjs.length} 個）。ただし <b>${m} 個</b> が今見えていません</span>`
                    : `<span>✓ すべて登録済み（${regObjs.length} 個）。ラズパイへ送信中</span>`;
  } else {
    g.className = 'guide'; g.innerHTML = '<span>物体が見えていません。盤に物体を置いてください</span>';
  }
}
function renderSel() {
  if (!sel) { $('sel').textContent = 'なし'; return; }
  const sw = `<span class=sw style="background:${COLORS[sel.color]}"></span>`;
  $('sel').innerHTML = sel.registered
    ? `${sw} <b>${sel.id}</b>（登録済み・名前や色を変更できます）`
    : `${sw} 未登録の物体（${sel.color}）　位置 (${sel.x}, ${sel.y})`;
}
function selectAt(x, y) { fetch(`/select?x=${x}&y=${y}`).then(r => r.json()).then(showSel); }
function selectId(id) { fetch(`/select?id=${encodeURIComponent(id)}`).then(r => r.json()).then(showSel); }

document.querySelectorAll('.cb').forEach(b => b.onclick = () => setColor(b.dataset.c));
$('raw').onclick = e => {
  if (lastJ && lastJ.corners >= 4) {
    $('cmsg').className = 'msg err'; $('cmsg').textContent = '4点とも指定済みです。やり直すときは「四隅リセット」を押してください';
    return;
  }
  const [x, y] = pos($('raw'), e); fetch(`/click?x=${x}&y=${y}`); $('cmsg').textContent = '';
};
$('resetbtn').onclick = () => { fetch('/reset'); $('cmsg').textContent = ''; };
// --- タブ ---
let tab = null;
function setTab(t) {
  tab = t;
  document.querySelectorAll('.tab').forEach(b => b.classList.toggle('on', b.dataset.tab == t));
  $('page-corner').hidden = t != 'corner'; $('page-reg').hidden = t != 'reg';
  try { localStorage.setItem('bv_tab', t); } catch (e) {}
  connectAll();
}
document.querySelectorAll('.tab').forEach(b => b.onclick = () => setTab(b.dataset.tab));
function renderCGuide() {
  const n = lastJ ? lastJ.corners : 0, g = $('cguide');
  const html = n >= 4 ? '<span>✓ 四隅を指定済み。次は <b>② 物体の登録</b></span>'
                      : `<span>カメラ映像で盤の角をクリック（<b>${n} / 4</b>）</span>`;
  if (g.dataset.h != html) { g.dataset.h = html; g.innerHTML = html; g.className = 'guide ' + (n >= 4 ? 'done' : 'todo'); }
}
$('board').onclick = e => { const [x, y] = pos($('board'), e); selectAt(x, y); };
// --- 映像の受信 ---
// ・マスクは表示しているときだけ受け取る（ブラウザは同じサーバーへの同時接続が6本までなので、本数を減らす）
// ・タブを裏にしたら止める（タブを複数開いても接続が足りなくならないように）
// ・切れた／止まったら自動でつなぎ直す
// 表示しているタブの映像だけ受け取る
const SRC = {raw: 'raw', board2: 'board', board: 'board', mask: 'mask'};
let showMask = false;
function wanted(k) {
  if (document.hidden || !tab) return false;
  if (tab == 'corner') return k == 'raw' || k == 'board2';
  return k == 'board' || (k == 'mask' && showMask);
}
const streams = SRC;
function connect(k) {
  const on = wanted(k), img = $(k);
  if (on && !img.dataset.on) img.src = `/stream/${SRC[k]}?t=${Date.now()}`;
  if (!on && img.dataset.on) img.src = '';
  img.dataset.on = on ? '1' : '';
}
function connectAll() { Object.keys(streams).forEach(connect); }
Object.keys(streams).forEach(k => {
  $(k).onerror = () => { if (wanted(k)) setTimeout(() => { $(k).dataset.on = ''; connect(k); }, 1000); };
});
let serverDown = false;   // サーバーとの通信が途切れたら、戻ったときに映像もつなぎ直す
document.addEventListener('visibilitychange', connectAll);
$('maskbtn').onclick = () => {
  const v = $('boardview').classList.toggle('showmask');
  showMask = v; connect('mask');
  $('maskbtn').textContent = v ? 'マスクを隠す' : 'マスク表示';
};
$('snapbtn').onclick = () => fetch('/snapshot').then(r => r.text()).then(t => alert(t));
$('clearbtn').onclick = () => { if (confirm('登録した物体を全部消しますか？')) fetch('/clear').then(() => { sel = null; renderSel(); load(); }); };
$('regbtn').onclick = doRegister;
$('objname').onkeydown = e => { if (e.key == 'Enter') doRegister(); };

function doRegister() {
  if (!sel) return msg('先に物体を選んでください', 'err');
  if (!selColor) return msg('色を選んでください', 'err');
  const n = $('objname').value.trim();
  if (!/^[A-Za-z0-9_-]+$/.test(n)) return msg('名前は半角英数字で入力してください', 'err');
  fetch(`/register?color=${selColor}&name=${encodeURIComponent(n)}`).then(r => r.text()).then(t => {
    if (t == 'ok') {
      msg(`✓ ${n}（${selColor}）を登録しました`, 'ok');
      regObjs = regObjs.concat([{name: n}]);          // 次の名前の提案にすぐ反映する
      // 次の未登録の物体を自動で選ぶ（今登録した物体が一覧から消えるのを少し待つ）
      setTimeout(() => fetch('/result').then(r => r.json()).then(j => { lastJ = j; selectNext(true); }), 300);
    } else msg(t, 'err');
    load();
  });
}

function renderDets() {
  if (!lastJ) return;
  if (lastJ.corners < 4) { $('dets').innerHTML = '<span class=empty>先に ① で盤の四隅を指定してください</span>'; return; }
  const isSel = o => sel && (o.registered ? sel.registered && sel.id == o.id
                                          : !sel.registered && lastJ.selected && !lastJ.selected.registered
                                            && lastJ.selected.x == o.x && lastJ.selected.y == o.y);
  const reg = lastJ.objects.map(o =>
    `<span class="chip${isSel(o) ? ' on' : ''}" onclick="selectId('${o.id}')">
      <span class=sw style="background:${COLORS[o.color]}"></span>${o.id}</span>`);
  const un = lastJ.unregistered.map(o =>
    `<span class="chip unreg${isSel({...o, registered:false}) ? ' on' : ''}" onclick="selectAt(${o.x},${o.y})">
      <span class=sw style="background:${COLORS[o.color]}"></span>未登録</span>`);
  $('dets').innerHTML = reg.concat(un).join('') || '<span class=empty>物体が見えていません</span>';
}

function renderTable() {
  if (!regObjs.length) { $('tbl').innerHTML = '<div class=empty>まだありません。上で物体を登録してください</div>'; return; }
  const miss = new Set(lastJ ? lastJ.missing : []);
  const by = {};
  if (lastJ) lastJ.objects.forEach(o => { by[o.id] = o.by; });
  $('tbl').innerHTML = '<table><tr><th>名前</th><th>色</th><th>実測色</th><th>形(面積/細長さ)</th><th>位置</th><th>最初に狙う</th><th></th></tr>' +
    regObjs.map(o => `<tr><td><b>${o.name}</b>${miss.has(o.name) ? ' <span class=miss>見えない</span>'
        : (by[o.name] && by[o.name] != '色' ? ` <span class=miss>${by[o.name]}で一致</span>` : '')}</td>
      <td><span class=sw style="background:${COLORS[o.color]}"></span> ${o.color}</td>
      <td><span class=sw style="background:rgb(${o.rgb})"></span></td>
      <td class=mono>${o.shape ? Math.round(o.shape.area) + ' / ' + o.shape.aspect.toFixed(2) : '-'}</td>
      <td class=mono>(${o.x}, ${o.y})</td>
      <td style="text-align:center"><button class="small" title="main.py が最初に必ず引きに行く物体"
        onclick="setFirst('${o.name}')">${o.name == firstName ? '\u2605' : '\u2606'}</button></td>
      <td style="text-align:right"><button class="small danger" onclick="del('${o.name}')">削除</button></td></tr>`).join('') +
    '</table>' +
    (firstName ? `<div class=hint>最初に狙う物体: <b>${firstName}</b>（★をもう一度押すと指定を消せます）</div>`
               : '<div class=hint>★ を押すと「最初に必ず引きに行く物体」を決められます（未指定なら車の正面にある物体）</div>');
}
function setFirst(name) { fetch('/first?name=' + encodeURIComponent(name)).then(load); }
function del(name) { fetch('/delete?name=' + encodeURIComponent(name)).then(() => {
  if (sel && sel.id == name) { sel = null; renderSel(); } load(); }); }

function load() {
  fetch('/cfg').then(r => r.json()).then(c => {
    regObjs = c.objects; firstName = c.first; renderTable(); renderGuide();
    if (document.activeElement != $('cm')) { $('cm').value = c.chroma_min; $('cmv').textContent = c.chroma_min; }
    $('fliphint').textContent = c.flip
      ? '✓ 180度回して表示中。下の盤面で「自陣（ブロックが無い奥の壁）が上」になっていればOK'
      : '回転なし。下の盤面で自陣が下に写っているなら、上のボタンを押す';
  });
}
$('flipbtn').onclick = () => fetch('/flip').then(load);
$('cm').oninput = () => { $('cmv').textContent = $('cm').value; fetch('/chroma?v=' + $('cm').value); };

$('cambtn').onclick = () => {
  const p = $('campanel');
  if (!p.hidden) { p.hidden = true; return; }
  p.hidden = false; $('cams').innerHTML = ''; $('camlab').textContent = 'カメラを探しています…（数秒かかります）';
  fetch('/cameras').then(r => r.json()).then(list => {
    $('camlab').textContent = list.length ? '使うカメラをクリック（天井のUSBカメラを選ぶ）' : 'カメラが見つかりません。USBの接続を確かめてください';
    $('cams').innerHTML = list.map(c => `<div class="cam${c.current ? ' on' : ''}" onclick="useCam(${c.id})">
      <img src="${c.img}"><div><b>カメラ ${c.id}</b> ${c.w}×${c.h}${c.current ? '（使用中）' : ''}</div></div>`).join('');
  });
};
function useCam(i) { fetch('/camera?id=' + i).then(() => { $('campanel').hidden = true; }); }
function pill(dot, txt, cls, t) { $(dot).className = 'dot ' + cls; $(txt).textContent = t; }
function poll() {
  fetch('/result').then(r => r.json()).then(j => {
    lastJ = j;
    $('out').textContent = JSON.stringify({objects: j.objects, missing: j.missing, car: j.car}, null, 1);
    pill('d_cam', 'p_cam', j.cam_open ? 'ok' : 'ng', `${j.cam}${j.cam_open ? '' : '（開けない）'}`);
    pill('d_corner', 'p_corner', j.corners == 4 ? 'ok' : 'warn', `${j.corners}/4`);
    if (j.corners < 4) pill('d_car', 'p_car', '', '-');
    else if (j.car_found && j.car) pill('d_car', 'p_car', 'ok', `${j.car_info ? j.car_info.kind : ''} ${Math.round(j.car.angle)}°`);
    else if (j.car) pill('d_car', 'p_car', 'warn', '保持中');
    else pill('d_car', 'p_car', 'ng', '見えない');
    const n = j.objects.length, m = (j.missing || []).length;
    pill('d_obj', 'p_obj', n + m == 0 ? '' : m ? 'warn' : 'ok', m ? `${n}（見えない ${m}）` : `${n}`);
    // 選択中の未登録物体の位置を更新
    if (sel && !sel.registered && j.selected && !j.selected.registered) { sel.x = j.selected.x; sel.y = j.selected.y; renderSel(); }
    const key = JSON.stringify([j.corners, j.objects.map(o => o.id + o.color + o.by), j.unregistered.map(o => o.color + Math.round(o.x / 20)), j.selected && [j.selected.x, j.selected.y], j.missing]);
    if (key != poll.key) { poll.key = key; renderDets(); renderTable(); }
    renderGuide();
    if (serverDown) {      // サーバーが戻った → 映像をつなぎ直す
      serverDown = false;
      Object.keys(SRC).forEach(k => { $(k).dataset.on = ''; connect(k); });
    }
    if (!tab) {            // 最初に開くタブ：前回のタブ。無ければ四隅が未指定なら①、指定済みなら②
      let t = null; try { t = localStorage.getItem('bv_tab'); } catch (e) {}
      setTab(t || (j.corners < 4 ? 'corner' : 'reg'));
    }
    renderCGuide();
  }).catch(() => { serverDown = true; }).finally(() => setTimeout(poll, 500));
}
load(); poll();
</script>"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, body, ctype="text/plain; charset=utf-8"):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            page = PAGE.replace("__PI__", f"{PI_IP}:{PI_PORT}").replace("__MAX_OBJ__", str(MAX_OBJECTS))
            return self.reply(page.encode(), "text/html; charset=utf-8")
        if u.path.startswith("/stream/"):
            key = u.path.split("/")[-1]
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            sent, t_sent = -1, 0
            try:
                while True:
                    with lock:
                        j, ver = jpgs.get(key), jpg_ver[0]
                    # 新しい画像が来たら送る。来なくても1秒に1回は送る（ブラウザ側で切れたと思われないように）
                    if j and (ver != sent or time.time() - t_sent > 1):
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                         % len(j) + j + b"\r\n")
                        self.wfile.flush()
                        sent, t_sent = ver, time.time()
                    time.sleep(0.03)
            except OSError:          # ブラウザを閉じた・再読み込みした（Windows の ConnectionAbortedError も含む）
                return
        if u.path == "/click":
            if len(cfg["corners"]) >= 4:            # 4点そろったら、リセットするまで変えない（うっかりクリック対策）
                return self.reply(b"full")
            cfg["corners"] = cfg["corners"] + [[float(q["x"][0]) * raw_scale, float(q["y"][0]) * raw_scale]]
            save()
        elif u.path == "/snapshot":
            with lock:
                f = None if latest_frame is None else latest_frame.copy()
            if f is None:
                return self.reply("まだ画像がありません".encode())
            now = time.time()
            fn = os.path.join(SNAP_DIR, time.strftime("snapshot_%Y%m%d_%H%M%S", time.localtime(now))
                              + f"_{int(now * 1000) % 1000:03d}.png")
            try:
                os.makedirs(SNAP_DIR, exist_ok=True)
                ok = cv2.imwrite(fn, f)
            except (OSError, cv2.error):
                ok = False
            if not ok:
                print("保存に失敗:", fn)
                return self.reply(f"{fn} に保存できませんでした".encode())
            print("保存:", fn)
            return self.reply(f"{fn} に保存しました".encode())
        elif u.path == "/reset":
            cfg["corners"] = []
            save()
        elif u.path == "/select":
            if "id" in q:                                   # 一覧のボタンから選択（登録済み）
                with lock:
                    d = next((d for d in latest_dets if d["id"] == q["id"][0]), None)
            else:                                           # 映像のクリック／未登録のボタンで選択
                d = find_hit(float(q["x"][0]), float(q["y"][0]))
            if d is None:
                body = {"error": "物体が見つかりません。物体の上をクリックしてください"}
            else:
                if d["registered"]:
                    selected.update(id=d["id"], x=None, y=None)
                else:
                    selected.update(id=None, x=d["x"], y=d["y"])
                body = {k: d[k] for k in ("id", "color", "x", "y", "registered")}
            return self.reply(json.dumps(body).encode(), "application/json")
        elif u.path == "/register_all":
            return self.reply(json.dumps({"n": register_all()}).encode(), "application/json")
        elif u.path == "/unselect":
            selected.update(id=None, x=None, y=None)
        elif u.path == "/register":
            msg = register(q["color"][0], q["name"][0])
            return self.reply(msg.encode())
        elif u.path == "/first":
            name = q["name"][0]
            with tlock:
                cfg["first"] = None if cfg.get("first") == name else name
            save()
            print("最初に狙う物体:", cfg["first"] or "指定なし")
        elif u.path == "/delete":
            name = q["name"][0]
            with tlock:
                cfg["objects"] = [o for o in cfg["objects"] if o["name"] != name]
                tracker.forget(name)
                if cfg.get("first") == name:
                    cfg["first"] = None
            if selected["id"] == name:
                selected.update(id=None, x=None, y=None)
            save()
        elif u.path == "/clear":
            with tlock:
                cfg["objects"] = []
                cfg["first"] = None
                tracker.forget()
            selected.update(id=None, x=None, y=None)
            save()
        elif u.path == "/flip":
            with tlock:
                cfg["flip"] = not cfg.get("flip")
                for o in cfg["objects"]:    # 登録した位置も180度回す（登録し直さなくてよいように）
                    o["x"], o["y"] = BOARD_W - o["x"], BOARD_H - o["y"]
                tracker.forget()            # 追跡中の位置は使えなくなるので忘れる
            save()
            print("補正後の盤面を" + ("180度回して出します（自陣が上になるようそろえる）"
                                      if cfg["flip"] else "カメラに写ったままの向きで出します"))
        elif u.path == "/chroma":
            cfg["chroma_min"] = int(q["v"][0])
            save()
        elif u.path == "/cfg":
            return self.reply(json.dumps(cfg).encode(), "application/json")
        elif u.path == "/cameras":
            return self.reply(json.dumps(probe_cams()).encode(), "application/json")
        elif u.path == "/camera":
            cam["req"] = int(q["id"][0])
            print(f"カメラ {cam['req']} に切り替えます")
        elif u.path == "/result":
            with lock:
                body = json.dumps({**result, "cam": cam["id"], "cam_open": cam["open"]}).encode()
            return self.reply(body, "application/json")
        self.reply(b"ok")

def make_marker(fn="aruco_marker.png", px=600):
    """印刷用の ArUcoマーカー（DICT_4X4_50 の ARUCO_ID 番、周りに白い余白つき）を画像で保存する"""
    if _adict is None:
        sys.exit("この OpenCV には aruco モジュールがありません（pip install -U opencv-python）")
    if hasattr(cv2.aruco, "generateImageMarker"):
        img = cv2.aruco.generateImageMarker(_adict, ARUCO_ID, px)
    else:
        img = cv2.aruco.drawMarker(_adict, ARUCO_ID, px)
    img = cv2.copyMakeBorder(img, px // 6, px // 6, px // 6, px // 6, cv2.BORDER_CONSTANT, value=255)
    if not cv2.imwrite(fn, img):
        sys.exit(f"{fn} に保存できませんでした")
    print(f"{os.path.abspath(fn)} を保存しました（DICT_4X4_50, ID {ARUCO_ID}）。白い余白ごと印刷して車に貼ってください")

if __name__ == "__main__":
    if "--marker" in sys.argv:
        make_marker()
        sys.exit()
    if "--cam" in sys.argv:
        cam["id"] = int(sys.argv[sys.argv.index("--cam") + 1])
        save_cam_id(cam["id"])
    threading.Thread(target=loop, daemon=True).start()
    url = f"http://localhost:{PORT}"
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    except OSError as e:
        sys.exit(f"！！ ポート {PORT} を開けません: {e}\n"
                 "   board_vision.py がもう動いていないか確かめてください"
                 f"（調べ方: lsof -nP -iTCP:{PORT} -sTCP:LISTEN）")
    print(f"画面: {url} （送信先 {PI_IP}:{PI_PORT}）")
    if OPEN_BROWSER and "--no-open" not in sys.argv:
        # サーバを開いた後に少し待ってから開く（開いた直後だと真っ白になることがある）
        t = threading.Timer(0.8, lambda: webbrowser.open(url))
        t.daemon = True     # Ctrl+C ですぐ終われるように（ふつうのスレッドだと発火まで終了を待つ）
        t.start()
    srv.serve_forever()
