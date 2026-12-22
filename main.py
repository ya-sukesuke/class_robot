#!/usr/bin/env python3
"""
main.py - ロボット綱引き 自動制御「ライントレース優先」版（ラズパイで実行）

  main_haku.py との違い
    main_haku.py … カメラで位置を見ながら走るのが主役。ラインは補助
    main.py（これ）… ラインセンサで走るのが主役。カメラは補助
      ・ハンドル（左右の曲がり）は ラインセンサ だけで決める
      ・カメラは「どのブロックが引かれたか」と「どこで止まるか」の判断だけに使う
      ・速度は遅め。そのかわり確実に動くことを優先する

  流れ
    HOME     スタート地点（ホームポジション）で停止して、相手が引くのを見張る
      ↓ ブロックが PULLED_DIST 以上 相手側へ動いた
    GO_LANE  中央の白線をライントレースで横移動し、そのブロックのレーンまで行く
             （止まる判断だけカメラの x を見る）
      ↓
    FACE     その場で相手の方（レーンの方向）を向く
      ↓
    APPROACH レーンをライントレースで まっすぐ前進。
             止まる判断はカメラの y（物体の y − 腕の長さ）
      ↓
    GRAB     サーボでつかむ
      ↓
    PULL     向きを保ったまま まっすぐ後退。引き切るまで下がる
             （動かなくなった／中央の白線まで来た／PULL_TIME で終わり）
      ↓
    RELEASE  はなして少し下がる
      ↓
    GO_HOME  ホームポジションへ戻る → HOME に戻って次を待つ

  ※ board_vision.py 側で「自陣が上」にそろえてから使う
    （ブラウザ①の「自陣が下に写っている → 180度回す」を押す）。
    そろえてあれば OUR_SIDE = "top" のままでよい

使い方
  python3 main.py           自動制御
  python3 main.py check     モーターを動かさず、センサ・車・ブロックの状態を表示（まずこれ）
  python3 main.py line      ライントレースだけを試す（カメラ不要）
  python3 main.py servo     サーボの角度を確かめる
  python3 main.py home      ホームポジションへ戻る動きだけを試す

  1. ノートPC で board_vision.py を動かし、四隅の指定とブロックの登録をしておく
  2. check モードで、ブロックが「相手側」と表示されるか確かめる
  3. line モードでライントレースがフラフラしないか確かめる
  4. 自動制御へ
"""
import math
import sys
import time

import base             # モーター（import 時に reset_mcu() される。サーボより先に import すること）
import car_receiver
from robot_hat import Pin, Servo

# ===================== 設定 =====================
DRY_RUN = False         # True: モーター・サーボを動かさず、判断の結果だけ表示する

# --- 盤面（board_vision.py と合わせる）---
BOARD_W, BOARD_H = 600, 300   # 補正後の盤面画像サイズ[px]。board_vision.py と必ず同じにする
LINE_Y = 300                  # 中央の仕切り（相手との境目）の y[px]。四隅を仕切りでクリックしているので下端
HOME_LINE_Y = 143             # 自陣の「中央の白線」（レーンの付け根になっている横線）の y[px]
OUR_SIDE = "top"              # 自陣が盤面画像の 上(y が小さい方) なら "top"、下なら "bottom"
                              # ※ board_vision の「180度回す」で上にそろえておけば "top" のままでよい
LANE_XS = []                  # レーン（縦の白線）の x 座標[px]。例: [100, 300, 500]
                              # 空ならブロックの x をそのままレーンの x として使う
SAFE_MARGIN = 30              # 盤の端からこの距離[px]より外へは進まない
LINE_MARGIN = 10              # 車の先端はラインからこの距離[px]より相手側へ出さない（反則防止）

BOARD_W_CM = 180              # 盤面（画像の横 BOARD_W[px]）の実際の横幅[cm]。測って書く
PX_PER_CM = BOARD_W / BOARD_W_CM
ARM_LEN_CM = 15               # 車の中心（マーカーの中心）から爪までの長さ[cm]。測って書く
ARM_LEN = ARM_LEN_CM * PX_PER_CM
TIP_LEN_CM = 18               # 車の中心から爪の「先端」までの長さ[cm]（ARM_LEN_CM 以上）
TIP_LEN = TIP_LEN_CM * PX_PER_CM
FRONT_OFFSET = 40             # 車の中心から車体の先端（後端）までの距離[px]
FRONT_REACH = max(FRONT_OFFSET, TIP_LEN)   # 前に一番出ている所までの距離[px]

# --- 速度（遅くてよい。確実に動くことを優先する）---
LINE_SPEED = 40         # 中央の白線に沿って横へ動く速度[%]
APPROACH_SPEED = 35     # レーンを前進してブロックへ近づく速度[%]
APPROACH_SLOW = 30      # 近づいたときの速度[%]（APPROACH_SLOW_DIST 以内）
                        # ※ MIN_SPEED と同じまで下げると、内側の車輪が MIN_SPEED で底打ちして
                        #   ラインセンサの補正がほとんど効かなくなる。少し上にしておく
APPROACH_SLOW_DIST = 60 # つかむ位置までこの距離[px]以内で APPROACH_SLOW に落とす
PULL_SPEED = 45         # つかんだブロックを引いて後退する速度[%]
RETURN_SPEED = 40       # 何も持たずに後退・移動する速度[%]
TURN_SPEED = 35         # その場旋回の速度[%]
MIN_SPEED = 25          # これより遅いとTTモーターが回らない[%]

# --- 向きの補正 ---
KP_HEAD = 0.5           # 向きのずれ[度] → 左右の速度差[%]（前進中。線が無いときだけ使う）
KP_BACK = 0.6           # 後退中の向きの補正（後退はこれが主役）
HEAD_DEADBAND = 4       # 向きのずれがこれ以下[度]なら補正しない（カメラの揺れで蛇行しないように）
TURN_TOL = 10           # その場旋回で「向けた」とみなすずれ[度]
TURN_TIMEOUT = 4.0      # その場旋回でこの秒数たっても向けなければ諦める
SPIN_SLOW_DEG = 10      # ずれがこれ以下[度]なら「少し回して止まる」をくり返す（行き過ぎ防止）
SPIN_PULSE = 0.08       # 少しずつ回すときの1回の回転時間[秒]

# --- ラインセンサ（ハンドルの主役）---
LINE_PINS = [17, 27, 22, 4]    # GPIO番号を「左から順」に（check モードで確認する）
WHITE_VALUE = 0         # 白線の上でセンサが出す値（check モードで白線の上が □ なら 1 にする）
LINE_WEIGHTS = [-3, -1, 1, 3]  # 各センサの位置（左が −、右が +）
LINE_KP = 8             # 線のずれ → 左右の速度差[%]（曲がり切れないなら上げる）
LINE_KP_REF = 35        # LINE_KP はこの速度のときの値。速度を上げたら同じ割合で左右差も大きくする
LINE_DIFF_MAX = 0.6     # 横移動のときの左右差の上限（速度に対する割合）
STRAIGHT_DIFF_MAX = 0.25    # 前進（y 合わせ）のときの上限。小さいほど「まっすぐ」進む
                            # ※ ここを大きくすると蛇行して、カメラの y がブレて止まりにくくなる
LINE_BACK_KP = 1.0      # 後退中のラインセンサの補正（0 にすると使わない）
LINE_LOST_TIME = 0.5    # 線を見失ってもこの秒数は直前の曲がり方を続ける
CROSS_COUNT = 3         # 白のセンサがこの個数以上なら「横線（中央の白線）の上」
LINE_TEST_TIME = 5.0    # line モードで走る時間[秒]
LINE_PRINT = 0.5        # 走行中、この秒数ごとに状態を表示する

# --- つかむ ---
GRAB_GAP = 10           # つかむ位置を、物体のこれだけ[px]手前にする（車体側へずらす）
                        # ※ ぶつかってからアームを下ろすなら上げる／爪が届かないなら下げる（1cm ≒ 3.3px）
GRAB_TOL = 10           # つかむ位置までの残りがこれ以下[px]で止まる
GRAB_SIDE_TOL = 18      # 物体が爪の真ん中から左右にこれ以下[px]ずれていればつかむ
CAM_DELAY = 0.35        # カメラの遅れ＋止まるまでの惰性[秒]。この時間に進む分だけ早めに止める
LEAD_MAX = 40           # 早めに止める距離の上限[px]
SETTLE = 0.15           # 止まってからカメラの位置が落ち着くまで待つ時間[秒]
SIDE_TRIES = 2          # 左右のずれを直す「ちょい旋回」の最大回数
SIDE_PULSE = 0.05       # ちょい旋回1回の時間[秒]
SERVO_PIN = "P0"
SERVO_RANGE = 180       # サーボが回れる角度の幅[度]（servo_test.py と同じにする）
SERVO_MIN, SERVO_MAX = -90, 90   # サーボを動かしてよい範囲[度]
SERVO_OPEN = 0          # はなす（腕が直立する）角度[度]
SERVO_CLOSE = 80        # つかむ（腕を下ろす）角度[度]
SERVO_WAIT = 0.4        # サーボが動き終わるまで待つ時間[秒]

# --- 引く（後退）---
PULL_TIME = 8.0         # 引くのをやめる最大時間[秒]
STALL_TIME = 0.8        # 引いている途中、この秒数ほとんど動かなければ「引き切った」とみなす
STALL_PX = 3            # この距離[px]以下しか動いていなければ「止まっている」とみなす
BACK_OFF_CM = 5         # はなした後、旋回しても爪で物体を払わないようにこの距離[cm]下がる
BACK_OFF_DIST = BACK_OFF_CM * PX_PER_CM
BACK_TIME = 6.0         # 後退の最大時間[秒]
BLIND_BACK_TIME = 1.0   # 後退中、カメラで車がこの秒数見えなければ止まる

# --- ホームポジション（スタート地点）---
HOME_TOL = 20           # ホームの x からこの距離[px]以内なら「戻った」
HOME_WAIT_TIME = 10.0   # 起動時、車が見えるのをこの秒数まで待つ
X_TOL = 15              # レーンの x とのずれがこれ以下[px]なら「x が合った」
ALIGN_TIME = 10.0       # 横移動・前進のそれぞれ、この秒数で諦める

# --- ブロックの見張り ---
PULLED_DIST = 25        # 一番自陣寄りにあった位置から、これ以上[px]相手側へ動いたら「引かれた」
BLOCK_LINE_MARGIN = 20  # ラインからこの距離[px]以内のブロックは狙わない
COOLDOWN = 3.0          # 失敗した後、同じブロックをこの秒数は狙わない
WATCH_X_TOL = 40        # x のずれがこれ以内[px]で同じ色なら「同じブロック」とみなす
SKIP_NAMES = []         # 狙わないブロックの名前（例: ["red2"]）

# --- その他 ---
MATCH_TIME = 120        # 競技時間[秒]。これを過ぎたら止まる
LOST_TIME = 1.0         # 狙ったブロックがこの秒数見えなければ諦める
LOOP_DT = 0.05          # 制御の周期[秒]
# ================================================

OPP = 1 if OUR_SIDE == "top" else -1        # 相手側へ向かうときの y が増える向き
FACE_LINE_ANGLE = 90 * OPP                  # 相手の方（ラインの方）を向いたときの車の角度
HOME_Y = HOME_LINE_Y if OUR_SIDE == "top" else BOARD_H - HOME_LINE_Y
LINE_EDGE_Y = LINE_Y if OUR_SIDE == "top" else BOARD_H - LINE_Y


# ---------------- モーター・サーボ ----------------
servo = None if DRY_RUN else Servo(SERVO_PIN)


def clamp(v, lim):
    return max(-lim, min(lim, v))


def drive_lr(left, right):
    """左右のモーターを別々の速さで回す（+:前進, -:後退, 単位[%]）
    base.py の M1 = 左, M2 = 右。MIN_SPEED 未満は、半分未満なら 0、それ以上なら MIN_SPEED にする"""
    if DRY_RUN:
        return
    for pwm, dir_pin, sign, v in ((base.m1_pwm, base.m1_dir, base.M1_SIGN, left),
                                  (base.m2_pwm, base.m2_dir, base.M2_SIGN, right)):
        v = max(-100, min(100, v))
        if abs(v) < MIN_SPEED * 0.5:
            base.set_motor(pwm, dir_pin, 0, 0)
        else:
            d = 1 if v > 0 else -1
            base.set_motor(pwm, dir_pin, d * sign, max(abs(v), MIN_SPEED))


def stop():
    if not DRY_RUN:
        base.stop()


def spin(err):
    """その場旋回（err が + なら右へ回る）"""
    t = TURN_SPEED if err > 0 else -TURN_SPEED
    drive_lr(t, -t)


def turn_step(err):
    """向きを合わせる1回分。ずれが小さいときは「少し回して止める」
    （カメラの遅れで回りすぎるのを防ぐ）"""
    spin(err)
    if abs(err) <= SPIN_SLOW_DEG:
        time.sleep(SPIN_PULSE)
        stop()


def servo_to(a):
    """サーボを角度 a[度] にする"""
    a = max(SERVO_MIN, min(SERVO_MAX, a))
    if DRY_RUN or servo is None:
        print(f"  [サーボ] {a}°")
        return
    # servo.angle() は ±90° までなので、パルス幅[µs] に直してから渡す
    us = max(500, min(2500, 1500 + a / (SERVO_RANGE / 2) * 1000))
    servo.angle((us - 1500) / 1000 * 90)


def servo_off():
    """サーボを開いてから信号を止める（力を抜く）。終了時に必ず呼ぶ"""
    if DRY_RUN or servo is None:
        return
    try:
        servo_to(SERVO_OPEN)
        time.sleep(SERVO_WAIT)
        servo.pulse_width_percent(0)
    except Exception as e:
        print("サーボを止められませんでした:", e)


def gripper(close):
    """つかむ／はなす（動き終わるまで待つ）"""
    print("  アームを" + ("下ろす（つかむ）" if close else "上げる（はなす）"))
    servo_to(SERVO_CLOSE if close else SERVO_OPEN)
    time.sleep(SERVO_WAIT)


# ---------------- ラインセンサ ----------------
# active_state=True を付けないと「floating, but active_state is not defined」エラーになる
line_sensors = [Pin(p, Pin.IN, active_state=True) for p in LINE_PINS]


def line_read():
    """[左, 左中, 右中, 右]  白=1, 黒=0"""
    return [1 if s.value() == WHITE_VALUE else 0 for s in line_sensors]


class LineFollower:
    """ラインセンサで線に沿って走る（この版ではハンドルの主役）"""

    def __init__(self):
        self.last_pos = 0.0     # 最後に見えた線のずれ（左 −, 右 +）
        self.t_seen = 0.0       # 最後に線が見えた時刻
        self.cross = False      # 今、横線（中央の白線）の上か
        self.status = ""        # 最後の動作の説明（表示用）
        self.n = self.n_line = 0

    def reset(self):
        self.last_pos, self.t_seen = 0.0, time.time()
        self.n = self.n_line = 0

    def summary(self):
        if self.n == 0:
            return "ライントレースしていない"
        return f"ラインが見えていた割合 {100 * self.n_line / self.n:.0f}%（{self.n_line}/{self.n}）"

    def read(self):
        """線のずれを返す。見えなければ None"""
        w = line_read()
        n = sum(w)
        self.cross = n >= CROSS_COUNT
        if n == 0:
            return None
        pos = 0.0 if self.cross else sum(k * v for k, v in zip(LINE_WEIGHTS, w)) / n
        self.last_pos, self.t_seen = pos, time.time()
        return pos

    def forward(self, speed, diff_max=LINE_DIFF_MAX, hold_err=None):
        """前進しながら線に沿う。ハンドルはラインセンサが決める。
        hold_err: 線を見失って LINE_LOST_TIME を過ぎたときだけ使う「保ちたい向きとのずれ」[度]
        diff_max: 左右の速度差の上限（速度に対する割合）。小さいほど まっすぐ進む"""
        pos = self.read()
        self.n += 1
        if pos is not None:
            self.n_line += 1
            self.status = f"ライン ずれ{pos:+.1f}"
        elif time.time() - self.t_seen < LINE_LOST_TIME:
            pos = self.last_pos             # 一瞬の見失い → 直前の曲がり方を続ける
            self.status = "ライン見失い（直前の曲がり方のまま）"
        elif hold_err is not None:          # しばらく見えない → 向きを保って直進
            e = 0 if abs(hold_err) < HEAD_DEADBAND else hold_err
            diff = clamp(KP_HEAD * e, speed * diff_max)
            drive_lr(speed + diff, speed - diff)
            self.status = f"ラインなし→向きを保って直進 ずれ{hold_err:+.0f}°"
            return self.status
        else:
            pos = 0.0
            self.status = "ラインなし→そのまま直進"
        diff = clamp(LINE_KP * pos * speed / LINE_KP_REF, speed * diff_max)
        drive_lr(speed + diff, speed - diff)
        return self.status

    def backward(self, speed, head_err=None, use_line=True):
        """後退しながら まっすぐ下がる。head_err は「保ちたい向き」とのずれ[度]
        ※ センサは車の前側にあるので、後退中に線だけで曲がると不安定になる。
          カメラの向きを主に使い、線は弱く（前進と逆向きに）補正する"""
        pos = self.read()                   # cross の更新のため、使わなくても読む
        diff = 0.0
        if head_err is not None:
            diff = KP_BACK * (0 if abs(head_err) < HEAD_DEADBAND else head_err)
            if pos is not None and use_line:
                diff -= LINE_BACK_KP * pos
        diff = clamp(diff, speed * 0.6)
        drive_lr(-speed + diff, -speed - diff)


lf = LineFollower()


class CrossStop:
    """後退中に「ラインセンサが横線（中央の白線）をまたいだ」のを見つける。
    始めから横線の上にいるときに即止まらないよう、一度 横線から外れてから有効にする"""

    def __init__(self):
        self.armed = False

    def hit(self):
        if not lf.cross:
            self.armed = True
            return False
        return self.armed


# ---------------- 競技時間 ----------------
t_end = None


def start_clock():
    global t_end
    if t_end is None:
        t_end = time.time() + MATCH_TIME
        print(f"計測開始（{MATCH_TIME}秒）")


def time_up():
    return t_end is not None and time.time() > t_end


# ---------------- 位置の計算 ----------------
def wrap180(a):
    """角度を -180〜180 に収める"""
    return (a + 180) % 360 - 180


def face_err(car):
    """相手の方（ラインの方）を向くための、向きのずれ[度]"""
    return wrap180(FACE_LINE_ANGLE - car["angle"])


def point_ahead(car, d):
    """車の中心から向いている方向へ d[px] 進んだ点（d が − なら後ろ）"""
    a = math.radians(car["angle"])
    return car["x"] + d * math.cos(a), car["y"] + d * math.sin(a)


def in_board(x, y):
    """左右の壁と自陣の後ろの壁から SAFE_MARGIN 以上内側か"""
    m = SAFE_MARGIN
    back_ok = y >= m if OPP == 1 else y <= BOARD_H - m
    return m <= x <= BOARD_W - m and back_ok


def our_side(y, margin):
    """y がラインから margin[px] 以上 自陣側にあるか"""
    return (y - LINE_EDGE_Y) * OPP <= -margin


def safe_ahead(car):
    """このまま前に進んでも、壁にも相手コートにも出ないか"""
    x, y = point_ahead(car, FRONT_REACH)
    return in_board(x, y) and our_side(y, LINE_MARGIN)


def lane_of(x):
    """ブロックの x に一番近いレーンの x（LANE_XS が空ならそのまま）"""
    return min(LANE_XS, key=lambda lx: abs(lx - x)) if LANE_XS else x


def grab_rest(car, obj):
    """つかむ位置まで、あと何[px]前進するか。0 以下なら着いた（行き過ぎ）
    この版はレーンに沿ってまっすぐ進むので、y の差だけで見る"""
    car_pos_obj = obj["y"] - OPP * (ARM_LEN + GRAB_GAP)
    return (car_pos_obj - car["y"]) * OPP


def claw_offset(car, obj):
    """物体が爪からどれだけずれているか → (前後[px], 左右[px])
    前後: + ならまだ手前 / 左右: + なら車から見て右"""
    a = math.radians(car["angle"])
    dx, dy = obj["x"] - car["x"], obj["y"] - car["y"]
    along = dx * math.cos(a) + dy * math.sin(a)
    side = -dx * math.sin(a) + dy * math.cos(a)
    return along - ARM_LEN - GRAB_GAP, side


def at_home_line(car):
    """車の中心が中央の白線まで下がったか"""
    return (car["y"] - HOME_Y) * OPP <= 0


class Closing:
    """残りの距離の減り方から近づく速さ[px/秒]を求め、カメラの遅れの間に進む距離を返す
    → 残りが「止める距離 + これ」になった時点で止めれば行き過ぎない"""

    def __init__(self):
        self.prev, self.v = None, 0.0

    def reset(self):
        self.prev, self.v = None, 0.0

    def lead(self, rest):
        now = time.time()
        if self.prev is None:
            self.prev = (rest, now)
        elif rest != self.prev[0]:
            r0, t0 = self.prev
            dt = now - t0
            if dt > 0.02:
                self.v = 0.5 * self.v + 0.5 * max(0.0, (r0 - rest) / dt)
            self.prev = (rest, now)
        return min(LEAD_MAX, self.v * CAM_DELAY)


# ---------------- ブロックの見張り ----------------
class Watcher:
    """各ブロックの「一番自陣寄りにあった位置」を覚え、相手側へ動いた量を調べる
    ※ 同じ色のブロックは board_vision で名前が入れ替わることがあるので、
      名前ではなく「色 ＋ x 座標」で見分ける（ブロックはレーンに沿って y 方向に動く前提）"""

    def __init__(self):
        self.tracks = []
        self.by_id = {}

    def update(self, objs):
        pairs = []
        for o in objs.values():
            for i, t in enumerate(self.tracks):
                dx = abs(o["x"] - t["x"])
                if t["color"] == o.get("color") and dx <= WATCH_X_TOL:
                    pairs.append((dx, o["id"], i))
        by_id, used = {}, set()
        for _, oid, i in sorted(pairs):
            if oid in by_id or i in used:
                continue
            by_id[oid] = self.tracks[i]
            used.add(i)
        for o in objs.values():
            t = by_id.get(o["id"])
            if t is None:                   # 初めて見たブロック
                t = {"color": o.get("color"), "x": o["x"], "best": o["y"], "cool": 0}
                self.tracks.append(t)
                by_id[o["id"]] = t
            t["x"], t["id"] = o["x"], o["id"]
            if (o["y"] - t["best"]) * OPP < 0:
                t["best"] = o["y"]          # もっと自陣寄りにあった位置を覚え直す
        self.by_id = by_id

    def loss(self, o):
        """一番自陣寄りだった位置から、相手側へ動いた量[px]"""
        t = self.by_id.get(o["id"])
        return 0 if t is None else (o["y"] - t["best"]) * OPP

    def set_cool(self, oid, until):
        t = self.by_id.get(oid)
        if t is not None:
            t["cool"] = until

    def reason(self, o, now):
        """このブロックを狙わない理由（狙うなら None）"""
        loss = self.loss(o)
        t = self.by_id.get(o["id"])
        if loss < PULLED_DIST:
            return f"動いた量が足りない {loss:.0f}/{PULLED_DIST}px"
        if o["id"] in SKIP_NAMES:
            return "SKIP_NAMES に入っている"
        if t is not None and now < t["cool"]:
            return f"クールダウン中 あと{t['cool'] - now:.1f}s"
        if not in_board(o["x"], o["y"]):
            return "盤の端に近すぎる"
        if not our_side(o["y"], BLOCK_LINE_MARGIN):
            return "ラインに近すぎる／越えた"
        return None

    def pulled(self, objs, now):
        """相手に引かれているブロック（引かれた量が多い順）"""
        res = [o for o in objs.values() if self.reason(o, now) is None]
        return sorted(res, key=self.loss, reverse=True)

    def report(self, objs, now):
        lines = []
        for o in sorted(objs.values(), key=self.loss, reverse=True):
            t = self.by_id.get(o["id"])
            best = "-" if t is None else f"{t['best']:.0f}"
            side = "相手側（前）" if (o["y"] - HOME_Y) * OPP > 0 else "自陣側（後ろ）"
            lines.append(f"  {o['id']:>9} {o.get('color', ''):>6} x={o['x']:>3} y={o['y']:>3} {side} "
                         f"自陣寄りの最高 y={best:>3} 引かれた量 {self.loss(o):+4.0f}px  "
                         f"{self.reason(o, now) or '★ 狙う'}")
        return lines


watch = Watcher()


def sense():
    """最新の (車, ブロック) を取り、見張りも更新する"""
    car, objs = car_receiver.get_location()
    watch.update(objs)
    return car, objs


# ---------------- 動きの部品 ----------------
def turn_to(ang, tol=TURN_TOL):
    """その場で角度 ang[度] を向く（右=0, 下=+90, 上=-90）。向けたら True"""
    t0 = time.time()
    while time.time() - t0 < TURN_TIMEOUT and not time_up():
        car, _ = sense()
        if car is None:
            stop()
        else:
            e = wrap180(ang - car["angle"])
            if abs(e) <= tol:
                stop()
                return True
            turn_step(e)
        time.sleep(LOOP_DT)
    stop()
    print(f"  {ang:+.0f}° を向けなかった")
    return False


def back_straight(duration, stop_fn=None, hold_angle=None, speed=PULL_SPEED, use_line=True):
    """向きを保って まっすぐ後退する。stop_fn(car) が True で止める
    hold_angle: 保つ角度[度]（None なら相手の方を向いた角度）"""
    t0 = t_seen = time.time()
    while time.time() - t0 < duration and not time_up():
        car, _ = sense()
        now = time.time()
        if car is not None:
            t_seen = now
            if not in_board(*point_ahead(car, -FRONT_OFFSET)):
                print("  後ろが壁に近いので止まる")
                break
        elif now - t_seen > BLIND_BACK_TIME:
            print("  車が見えないので止まる")
            break
        if stop_fn is not None and stop_fn(car):
            break
        err = None
        if car is not None:
            ang = FACE_LINE_ANGLE if hold_angle is None else hold_angle
            err = wrap180(ang - car["angle"])
        lf.backward(speed, err, use_line=use_line)
        time.sleep(LOOP_DT)
    stop()


def trace_to_x(target_x, timeout=ALIGN_TIME, tol=X_TOL):
    """中央の白線をライントレースで横移動し、カメラの x が target_x に届いたら止まる。
    ハンドルはラインセンサ、止まる判断だけカメラ"""
    car, _ = sense()
    if car is None:
        print("  車が見えない")
        return False
    if abs(target_x - car["x"]) <= tol:
        return True
    ang = 0 if target_x > car["x"] else 180      # 右へ行くなら 0°、左なら 180°
    sgn = 1 if ang == 0 else -1
    print(f"  横移動: x={car['x']:.0f} → {target_x:.0f}（{'右' if sgn > 0 else '左'}へ）")
    if not turn_to(ang):
        return False
    lf.reset()
    close = Closing()
    t0 = last = time.time()
    while not time_up() and time.time() - t0 < timeout:
        car, _ = sense()
        if car is None:
            stop()
            time.sleep(LOOP_DT)
            continue
        rest = (target_x - car["x"]) * sgn
        lead = close.lead(rest)
        if rest <= tol + lead:
            stop()
            print(f"  x が合った（残り {rest:.0f}px, 早め {lead:.0f}px）/ {lf.summary()}")
            return True
        if not in_board(*point_ahead(car, FRONT_REACH)):
            stop()
            print("  前方が壁に近い")
            return False
        lf.forward(LINE_SPEED, hold_err=wrap180(ang - car["angle"]))
        if time.time() - last > LINE_PRINT:
            print(f"    [ライン] {lf.status}  残り {rest:.0f}px")
            last = time.time()
        time.sleep(LOOP_DT)
    stop()
    print(f"  横移動 失敗 / {lf.summary()}")
    return False


def approach(target):
    """レーンをライントレースで まっすぐ前進し、カメラの y でつかむ位置に止まる。
    「どこまで進むか」はカメラが決め、「まっすぐ進む」ことをラインセンサが受け持つ"""
    print("  前進してブロックへ近づく（止まる判断はカメラの y）")
    lf.reset()
    close = Closing()
    t0 = t_lost = last = time.time()
    last_obj = None
    while not time_up() and time.time() - t0 < ALIGN_TIME:
        car, objs = sense()
        obj = objs.get(target) or last_obj      # 車の陰で見えなくなったら最後の位置を使う
        if objs.get(target) is not None:
            last_obj, t_lost = objs[target], time.time()
        elif time.time() - t_lost > LOST_TIME and last_obj is None:
            stop()
            print("  ブロックが見えない")
            return False
        if car is None or obj is None:
            stop()
            time.sleep(LOOP_DT)
            continue
        rest = grab_rest(car, obj)
        lead = close.lead(rest)
        if rest <= GRAB_TOL + lead:
            stop()
            print(f"  つかむ位置に到着（残り {rest:.0f}px, 早め {lead:.0f}px）")
            return True
        if not safe_ahead(car):
            stop()
            print("  前方がラインに近く、これ以上進めない")
            return rest <= GRAB_TOL + 20        # ぎりぎり届くならつかんでみる
        speed = APPROACH_SPEED if rest - lead > APPROACH_SLOW_DIST else APPROACH_SLOW
        # まっすぐ前進させたいので、曲げる量の上限を小さくする
        lf.forward(speed, diff_max=STRAIGHT_DIFF_MAX, hold_err=face_err(car))
        if time.time() - last > LINE_PRINT:
            print(f"    [ライン] {lf.status}  残り {rest:.0f}px 速度 {speed}%")
            last = time.time()
        time.sleep(LOOP_DT)
    stop()
    print(f"  前進 失敗 / {lf.summary()}")
    return False


def ready_to_grab(target):
    """止まった状態で「つかめる位置か」を確かめる。左右にずれていれば少しだけ直す"""
    for i in range(SIDE_TRIES + 1):
        time.sleep(SETTLE)
        car, objs = sense()
        obj = objs.get(target)
        if car is None or obj is None:
            print("  車かブロックが見えないので、つかめるか確かめられない")
            return False
        rest, side = claw_offset(car, obj)
        if abs(side) <= GRAB_SIDE_TOL:
            print(f"  つかめる位置（前後 {rest:+.0f}px, 左右 {side:+.0f}px）")
            return True
        if i == SIDE_TRIES:
            break
        print(f"  左右に {side:+.0f}px ずれている → 少し旋回（{i + 1}/{SIDE_TRIES}）")
        spin(side)
        time.sleep(SIDE_PULSE)
        stop()
    print("  左右のずれを直しきれなかった")
    return False


def pull_back():
    """引き切るまで まっすぐ後退する。
    終わる条件は「動かなくなった（引き切った）」「中央の白線まで来た」「PULL_TIME」"""
    print("  引き切るまで まっすぐ後退")
    car, _ = sense()
    hold = car["angle"] if car is not None else None     # つかんだときの向きを保つ
    st = {"x": None, "y": None, "t": time.time()}
    cross = CrossStop()
    done = {"why": f"{PULL_TIME:.0f}秒たった"}

    def stop_fn(c):
        if c is None:
            if cross.hit():
                done["why"] = "白線をセンサで見つけた"
                return True
            return False
        now = time.time()
        if at_home_line(c):
            done["why"] = "中央の白線まで引いた"
            return True
        if st["x"] is None or math.hypot(c["x"] - st["x"], c["y"] - st["y"]) > STALL_PX:
            st.update(x=c["x"], y=c["y"], t=now)        # まだ動いている
        elif now - st["t"] > STALL_TIME:
            done["why"] = "動かなくなった（引き切った）"
            return True
        return False

    back_straight(PULL_TIME, stop_fn, hold, speed=PULL_SPEED)
    print(f"  引き終わり: {done['why']}")


def back_off(hold_angle=None):
    """はなした後、爪で物体を払わないように少しだけ下がる"""
    c0, _ = sense()
    if c0 is None:
        back_straight(0.6, hold_angle=hold_angle, speed=RETURN_SPEED)
        return
    back_straight(2.0, lambda c: c is not None and
                  math.hypot(c["x"] - c0["x"], c["y"] - c0["y"]) >= BACK_OFF_DIST,
                  hold_angle if hold_angle is not None else c0["angle"], speed=RETURN_SPEED)


def back_to_home_line():
    """中央の白線まで まっすぐ後退する（横移動できるようにするため）"""
    car, _ = sense()
    if car is not None and at_home_line(car):
        return True
    print("  中央の白線まで後退")
    cross = CrossStop()
    back_straight(BACK_TIME, lambda c: at_home_line(c) if c is not None else cross.hit(),
                 speed=RETURN_SPEED)
    car, _ = sense()
    return car is None or at_home_line(car)


# ---------------- ホームポジション ----------------
home = {"x": None, "y": None, "angle": None}


def set_home():
    """起動したときの場所をホームポジションとして覚える"""
    print(f"ホームポジションを決めます（車が見えるのを {HOME_WAIT_TIME:.0f}秒まで待つ）")
    t0 = time.time()
    while time.time() - t0 < HOME_WAIT_TIME:
        car, _ = sense()
        if car is not None:
            home.update(x=car["x"], y=car["y"], angle=car["angle"])
            print(f"ホームポジション = ({car['x']}, {car['y']}) 向き {car['angle']:.0f}°")
            return True
        time.sleep(0.1)
    home.update(x=BOARD_W // 2, y=HOME_Y, angle=FACE_LINE_ANGLE)
    print(f"！！ 車が見えないので、仮のホームポジション ({home['x']}, {home['y']}) にします")
    print("   board_vision.py・マーカー・通信を確かめてください")
    return False


def go_home():
    """ホームポジションへ戻って停止する。
      1. 中央の白線まで まっすぐ後退
      2. 白線に沿ってライントレースでホームの x まで横移動
      3. 相手の方を向いて止まる"""
    print("ホームポジションへ戻る")
    back_to_home_line()
    trace_to_x(home["x"], tol=HOME_TOL)
    turn_to(FACE_LINE_ANGLE)
    stop()
    car, _ = sense()
    if car is not None:
        print(f"  ホームに戻った（{car['x']}, {car['y']}）向き {car['angle']:.0f}°")


def hold_home():
    """ホームで止まって待つ。ずれていたら向きだけ直す"""
    car, _ = sense()
    if car is None:
        stop()
        return
    if abs(face_err(car)) > TURN_TOL * 2:
        turn_step(face_err(car))
    else:
        stop()


# ---------------- 1サイクル ----------------
def do_one(target):
    """引かれたブロック1個を取り返す。うまくいったら True"""
    print(f"=== {target} を取り返しに行く ===")
    car, objs = sense()
    obj = objs.get(target)
    if car is None or obj is None:
        print("  車かブロックが見えない")
        return False
    lane = lane_of(obj["x"])

    if not back_to_home_line():             # 横移動はレーンの付け根（白線の上）から
        print("  白線まで下がれなかった")
        return False
    if not trace_to_x(lane):                # ① レーンまで横移動（ライントレース）
        return False
    if not turn_to(FACE_LINE_ANGLE):        # ② 相手の方（レーンの方向）を向く
        return False
    if not approach(target):                # ③ まっすぐ前進（止まるのはカメラの y）
        return False
    if not ready_to_grab(target):           # ④ つかめる位置か確かめる
        return False
    gripper(True)                           # ⑤ つかむ
    pull_back()                             # ⑥ 引き切るまで まっすぐ後退
    gripper(False)                          # ⑦ はなす
    back_off()
    return True


# ---------------- 自動制御 ----------------
def main():
    car_receiver.start()
    print(f"自陣 = 盤面画像の{'上' if OUR_SIDE == 'top' else '下'}側 / "
          f"相手側 = y が{'増える' if OPP == 1 else '減る'}方向 / 中央の白線 y={HOME_Y}")
    gripper(False)
    set_home()
    start_clock()
    last_print = 0.0

    while not time_up():
        car, objs = sense()
        now = time.time()

        if car is None:
            stop()
            if now - last_print > 1.0:
                print("[HOME] 車が見えません（マーカー・通信を確認）")
                last_print = now
            time.sleep(LOOP_DT)
            continue

        pulled = watch.pulled(objs, now)
        if not pulled:
            hold_home()                     # やることがない → ホームで停止して見張る
            if now - last_print > 1.0:
                print(f"[HOME] 待機中（見えているブロック {len(objs)} 個 / 引かれたものなし）")
                last_print = now
            time.sleep(LOOP_DT)
            continue

        target = pulled[0]["id"]
        print(f"[HOME] {target} が {watch.loss(pulled[0]):.0f}px 引かれた")
        ok = do_one(target)
        if not ok:
            watch.set_cool(target, time.time() + COOLDOWN)
            print(f"=== {target} は失敗。{COOLDOWN:.0f}秒あけて次をさがす ===")
        go_home()                           # 成功しても失敗してもホームに戻る
        last_print = 0.0

    stop()
    print("競技時間終了。停止します")


# ---------------- 確認用モード ----------------
def check():
    """モーターを動かさず、センサ・車・ブロックの状態を表示する"""
    car_receiver.start()
    print(f"自陣 = 盤面画像の{'上' if OUR_SIDE == 'top' else '下'}側 / 中央の白線 y={HOME_Y}")
    print("白線の上 = ■ になるか / 車を右へずらすと ■ が左へ動くか を確かめる。Ctrl+C で終了")
    while True:
        car, objs = sense()
        w = line_read()
        print(f"--- {time.strftime('%H:%M:%S')}  ライン 左→右: "
              f"{' '.join('■' if v else '□' for v in w)}  横線={'はい' if sum(w) >= CROSS_COUNT else 'いいえ'}")
        if car is None:
            print("  車が見えません（board_vision.py・マーカーを確認）")
        else:
            print(f"  車 ({car['x']},{car['y']}) 向き {car['angle']:.0f}°  "
                  f"相手の方へのずれ {face_err(car):+.0f}°  "
                  f"白線まで {(car['y'] - HOME_Y) * OPP:+.0f}px")
        for line in watch.report(objs, time.time()):
            print(line)
        time.sleep(0.5)


def line_test():
    """ライントレースだけを試す（カメラ不要）"""
    print(f"{LINE_TEST_TIME}秒 ライントレースします（速度 {APPROACH_SPEED}%, LINE_KP {LINE_KP}, "
          f"曲げる上限 {STRAIGHT_DIFF_MAX}）")
    lf.reset()
    t0 = last = time.time()
    while time.time() - t0 < LINE_TEST_TIME:
        st = lf.forward(APPROACH_SPEED, diff_max=STRAIGHT_DIFF_MAX)
        if time.time() - last > 0.2:
            print("  ", st)
            last = time.time()
        time.sleep(0.02)
    stop()
    print(lf.summary())


def home_test():
    """ホームポジションへ戻る動きだけを試す"""
    car_receiver.start()
    time.sleep(1)
    set_home()
    input("車を動かしてから Enter を押すと、ホームに戻ります > ")
    go_home()


def servo_check():
    """サーボの角度を確かめる。o=はなす / c=つかむ / 数字=その角度 / q=終了"""
    print(f"範囲 {SERVO_MIN}〜{SERVO_MAX}°  o: はなす({SERVO_OPEN}°)  c: つかむ({SERVO_CLOSE}°)  q: 終了")
    while True:
        k = input("> ").strip()
        if k == "q":
            return
        if k in ("o", "c"):
            gripper(k == "c")
        else:
            try:
                servo_to(float(k))
            except ValueError:
                print("o / c / 数字 / q を入力")


if __name__ == "__main__":
    import signal
    # kill などで止められたときも finally を通して、モーターとサーボを止める
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    modes = {"auto": main, "check": check, "line": line_test,
             "home": home_test, "servo": servo_check}
    mode = sys.argv[1] if len(sys.argv) > 1 else "auto"
    if mode not in modes:       # 先に名前を確かめる（中の処理が出す KeyError と取り違えないため）
        sys.exit(f"そんなモードはありません: {mode}\n使えるモード: " + " / ".join(modes))
    try:
        modes[mode]()
    except KeyboardInterrupt:
        print("\n中断されました。")
    finally:
        stop()          # どの経路で抜けても必ずモーターを止める
        servo_off()     # サーボも開いて力を抜く
