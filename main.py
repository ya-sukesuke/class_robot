#!/usr/bin/env python3
"""
main.py - ロボット綱引き 自動制御（ラズパイで実行）

  考え方
    ・直線を走るのは ラインセンサ（速くて、まっすぐ）
    ・白線が無い所・どこで止まるかは カメラ（board_vision.py）
    ・向きは 右(0度) / 相手側(90度) / 左(180度) の3つだけを使い分ける
      → 斜めを使わないので向きのズレがたまらない。
        物体がアームに入りきらないときだけ、例外として少しずらす

  1個ぶんの流れ
    ① x 合わせ   中央の白線をライントレースで横へ走る        ラインセンサが主役
                  （止まる判断だけカメラの x）
    ② 向き直し   相手側(90度)を向く
    ③ y 合わせ   レーンをまっすぐ前進                        ラインセンサ＋カメラ
                  （白線が無いレーンでもカメラでまっすぐ進む／止まる判断はカメラの y）
    ④ つかむ     アームに入るか確かめる → 入らなければ少しずらす → つかむ
    ⑤ 引く       向きはそのままで まっすぐ後退（引き切るまで）
    ⑥ はなす     引けたか確かめる。引けていなければ①からやり直す

  最初に狙う物体
    board_vision.py の「② 物体の登録」の一覧で ★ を押して指定する。
    指定した物体は、引けるまで FIRST_TRIES 回までやり直す（必ず引く）。
    指定が無ければ、車の正面に一番近い物体を狙う。

使い方
  python3 main.py           自動制御
  python3 main.py check     モーターを動かさず、センサ・車・物体を表示（まずこれ）
  python3 main.py line      ライントレースだけ試す（カメラ不要）
  python3 main.py turn      0度 / 90度 / 180度 の向き直しを試す
  python3 main.py servo     アームの角度を試す

  ※ board_vision.py 側で「自陣が上」にそろえてから使う
    （ブラウザ①の「自陣が下に写っている → 180度回す」）
"""
import math
import sys
import time

import base             # モーター（import 時に reset_mcu() される。サーボより先に import すること）
import car_receiver
from robot_hat import Pin, Servo

# ============================================================
#  設定　①盤面の大きさ（board_vision.py と同じ値にする）
# ============================================================
BOARD_WIDTH_PX = 600        # 補正後の盤面画像の横[px]
BOARD_HEIGHT_PX = 300       # 補正後の盤面画像の縦[px]
BOARD_WIDTH_CM = 180        # 盤面の実際の横幅[cm]（画像の横 BOARD_WIDTH_PX ぶん）
PX_PER_CM = BOARD_WIDTH_PX / BOARD_WIDTH_CM     # 1cm が何 px か（= 3.33）

OUR_SIDE_IS_TOP = True      # 自陣が盤面画像の上(y が小さい方)なら True、下なら False
CENTER_LINE_Y = 300         # 相手との境目（中央の仕切り）の y[px]。四隅を仕切りで取るので下端
HOME_LINE_Y = 143           # 自陣の「中央の白線」（レーンの付け根の横線）の y[px]
LANE_X_LIST = []            # レーン（縦の白線）の x[px]。例 [100, 300, 500]
                            # 空なら物体の x をそのままレーンの x として使う
WALL_MARGIN_PX = 30         # 盤の端からこの距離[px]より外へは行かない
FOUL_MARGIN_PX = 10         # 車の先端を、仕切りからこの距離[px]より相手側へ出さない

# ============================================================
#  設定　②車とアームの大きさ（定規で測って書きかえる）
# ============================================================
CAR_LENGTH_CM = 20          # 車体の全長[cm]
CAR_WIDTH_CM = 15           # 車体の幅[cm]
ARM_LENGTH_CM = 15          # 車の中心（マーカーの中心）から、つかんだとき物体の中心が来る所まで[cm]
ARM_TIP_CM = 18             # 車の中心から、アームの先端まで[cm]（ARM_LENGTH_CM 以上）
CLAW_INSIDE_CM = 9          # アームを開いたときの、つかめる内側の幅[cm]
BLOCK_WIDTH_CM = 5          # ブロックの幅[cm]
SENSOR_AHEAD_CM = 12        # 車の中心から、ラインセンサまで[cm]（前向きが +）

# ↓ ここから計算で決まる（書きかえなくてよい）
ARM_LENGTH_PX = ARM_LENGTH_CM * PX_PER_CM
ARM_TIP_PX = ARM_TIP_CM * PX_PER_CM
SENSOR_AHEAD_PX = SENSOR_AHEAD_CM * PX_PER_CM
CLAW_CATCH_PX = max(6.0, (CLAW_INSIDE_CM - BLOCK_WIDTH_CM) / 2 * PX_PER_CM)
                            # 左右にこれ以上ずれるとアームに入らない[px]
CAR_FRONT_PX = max(CAR_LENGTH_CM / 2 * PX_PER_CM, ARM_TIP_PX)
                            # 車の中心から、一番前に出ている所まで[px]
CAR_MARGIN_PX = WALL_MARGIN_PX + CAR_WIDTH_CM / 2 * PX_PER_CM
                            # 車の中心がここまでしか壁に寄れない距離[px]（車体の幅ぶん足す）

# ============================================================
#  設定　③速さ（なるべく速く。回らない・曲がりすぎるなら下げる）
# ============================================================
TRACE_SPEED = 85            # ①x 合わせ：白線を横へ走る速さ[%]
FORWARD_SPEED = 75          # ③y 合わせ：レーンを前進する速さ[%]
FORWARD_SLOW_SPEED = 45     # ③つかむ位置が近いときの速さ[%]
FORWARD_SLOW_PX = 70        # 残りこの距離[px]から FORWARD_SLOW_SPEED に落とす
PULL_SPEED = 75             # ⑤物体を引いて後退する速さ[%]
BACK_SPEED = 70             # 何も持たずに後退する速さ[%]
TURN_SPEED = 55             # その場で回る速さ[%]
MIN_SPEED = 25              # これより遅いとモーターが回らない[%]

# ============================================================
#  設定　④ラインセンサ（直線を速くまっすぐ走るための主役）
# ============================================================
SENSOR_PINS = [17, 27, 22, 4]       # GPIO番号を「左から順」に（check モードで確かめる）
WHITE_VALUE = 0                     # 白線の上でセンサが出す値（check で白が □ なら 1 にする）
SENSOR_POSITIONS = [-3, -1, 1, 3]   # 各センサの左右の位置（左が −、右が +）
LINE_GAIN = 9               # 線のずれ → 左右の速度差[%]。曲がり切れないなら上げる
GAIN_REF_SPEED = 70         # LINE_GAIN はこの速さのときの値（速くすれば左右差も比例して増える）
TRACE_TURN_MAX = 0.60       # ①x 合わせでの左右差の上限（速さに対する割合）
FORWARD_TURN_MAX = 0.30     # ③y 合わせでの左右差の上限。小さいほど まっすぐ進む
BACK_LINE_GAIN = 1.0        # 後退中にラインセンサを使う強さ（0 で使わない）
LINE_HOLD_TIME = 0.4        # 線を見失っても、この秒数は直前の曲がり方を続ける[秒]
CROSS_SENSORS = 3           # 白いセンサがこの数以上なら「横線（中央の白線）の上」

# ============================================================
#  設定　⑤向きの合わせ方（0度 / 90度 / 180度 だけを使う）
# ============================================================
TURN_SIGN = 1               # 回る向きが逆なら -1 にする（turn モードで確かめる）
HEAD_GAIN = 0.55            # 向きのずれ[度] → 左右の速度差[%]（走りながら直す）
HEAD_DEADBAND_DEG = 3       # ずれがこれ以下[度]なら直さない（カメラの揺れで蛇行しないように）
TURN_DONE_DEG = 8           # その場で回って「向けた」とみなすずれ[度]
TURN_CREEP_DEG = 12         # 残りがこれ以下[度]なら「少し回して止まる」をくり返す（行き過ぎ防止）
TURN_CREEP_TIME = 0.07      # 少しだけ回す1回の時間[秒]
TURN_TIMEOUT = 4.0          # その場で回るのを諦めるまでの時間[秒]

# ============================================================
#  設定　⑥つかむ・引く
# ============================================================
GRAB_GAP_PX = 10            # つかむ位置を、物体のこれだけ[px]手前にする
                            # ぶつかるなら上げる／届かないなら下げる（1cm ≒ 3.3px）
GRAB_STOP_PX = 10           # つかむ位置までの残りがこれ以下[px]で止まる
CAMERA_DELAY = 0.30         # カメラの遅れ＋止まるまでの惰性[秒]。この間に進む分だけ早めに止める
OVERRUN_MAX_PX = 60         # 早めに止める距離の上限[px]
SETTLE_TIME = 0.15          # 止まってからカメラの位置が落ち着くまで待つ[秒]
CLAW_FIX_TRIES = 2          # アームに入らないときに「少しずらす」最大回数
CLAW_FIX_TIME = 0.06        # 少しずらす1回の時間[秒]

ARM_PIN = "P0"
ARM_RANGE_DEG = 180         # サーボが回れる角度の幅[度]（servo_test.py と同じ値）
ARM_OPEN_DEG = 0            # はなす（腕が立つ）角度[度]
ARM_CLOSE_DEG = 80          # つかむ（腕を下ろす）角度[度]
ARM_WAIT = 0.4              # サーボが動き終わるまで待つ[秒]

PULL_TIME = 8.0             # 引くのをやめる最大時間[秒]
PULL_STALL_TIME = 0.7       # この秒数ほとんど動かなければ「引き切った」とみなす[秒]
PULL_STALL_PX = 3           # この距離[px]以下しか動いていなければ「止まっている」
PULL_OK_PX = 20             # 物体がこれだけ[px]自陣側へ動いていれば「引けた」
BACK_OFF_PX = 20            # はなした後、アームで物体を払わないように下がる距離[px]
BACK_TIME = 6.0             # 後退の最大時間[秒]
BLIND_TIME = 1.0            # 後退中、車がこの秒数見えなければ止まる[秒]

# ============================================================
#  設定　⑦狙い方・時間
# ============================================================
FIRST_TRIES = 4             # 「最初に狙う物体」を引けるまでやり直す回数（必ず引くため多め）
RETRY_TRIES = 2             # 2個目以降のやり直し回数
PULLED_PX = 25              # 一番自陣寄りだった位置から、これ以上[px]相手側へ動いたら「引かれた」
BLOCK_LINE_MARGIN_PX = 20   # 仕切りからこの距離[px]以内の物体は狙わない
COOLDOWN_TIME = 3.0         # 失敗した物体をしばらく狙わない時間[秒]
SAME_BLOCK_X_PX = 40        # x がこれ以内[px]で同じ色なら「同じ物体」とみなす
X_TOLERANCE_PX = 15         # ①x 合わせで「合った」とする ずれ[px]
                            # 残りの小さなずれは ④でアームに入るか見てから直す
X_GIVEUP_PX = 40            # ①が時間切れでも、ずれがこれ以内[px]なら先へ進む
WAIT_CAMERA_TIME = 20.0     # 起動時、車と物体が見えるのを待つ時間[秒]
MATCH_TIME = 120            # 競技時間[秒]
OBJECT_LOST_TIME = 1.0      # 狙った物体がこの秒数見えなければ諦める[秒]
ALIGN_TIMEOUT = 10.0        # ①x 合わせ・③y 合わせ それぞれの制限時間[秒]
LOOP_WAIT = 0.05            # 制御1周ぶんの待ち[秒]
PRINT_WAIT = 0.5            # 走行中に状態を表示する間隔[秒]

DRY_RUN = False             # True ならモーターとサーボを動かさず、判断だけ表示する

# ============================================================
#  計算で決まる値（書きかえなくてよい）
# ============================================================
TOWARD_OPP = 1 if OUR_SIDE_IS_TOP else -1       # 相手側へ進むと y が増えるなら +1
HEAD_TO_OPP = 90 * TOWARD_OPP                   # 相手側を向いたときの車の角度[度]
HEAD_RIGHT = 0                                  # 右(+x)を向いたときの角度[度]
HEAD_LEFT = 180                                 # 左(-x)を向いたときの角度[度]
HOME_LINE = HOME_LINE_Y if OUR_SIDE_IS_TOP else BOARD_HEIGHT_PX - HOME_LINE_Y
CENTER_LINE = CENTER_LINE_Y if OUR_SIDE_IS_TOP else BOARD_HEIGHT_PX - CENTER_LINE_Y


# ============================================================
#  モーターとアーム
# ============================================================
arm_servo = None if DRY_RUN else Servo(ARM_PIN)


def clamp(value, limit):
    """value を ±limit の間に収める"""
    return max(-limit, min(limit, value))


def drive(left, right):
    """左右のモーターを別々の速さで回す（+ 前進 / − 後退、単位[%]）"""
    if DRY_RUN:
        return
    wheels = ((base.m1_pwm, base.m1_dir, base.M1_SIGN, left),      # M1 = 左
              (base.m2_pwm, base.m2_dir, base.M2_SIGN, right))     # M2 = 右
    for pwm, dir_pin, sign, speed in wheels:
        speed = max(-100, min(100, speed))
        if abs(speed) < MIN_SPEED * 0.5:
            base.set_motor(pwm, dir_pin, 0, 0)
        else:
            forward = 1 if speed > 0 else -1
            base.set_motor(pwm, dir_pin, forward * sign, max(abs(speed), MIN_SPEED))


def stop():
    if not DRY_RUN:
        base.stop()


def arm_to(degree):
    """アームのサーボを degree[度] にする"""
    degree = max(-90, min(90, degree))
    if DRY_RUN or arm_servo is None:
        print(f"  [アーム] {degree}度")
        return
    # Servo.angle() は ±90度 までなので、パルス幅[マイクロ秒]に直してから渡す
    pulse = max(500, min(2500, 1500 + degree / (ARM_RANGE_DEG / 2) * 1000))
    arm_servo.angle((pulse - 1500) / 1000 * 90)


def arm_grab(close):
    """アームでつかむ(True)／はなす(False)。動き終わるまで待つ"""
    print("  アームを" + ("下ろす（つかむ）" if close else "上げる（はなす）"))
    arm_to(ARM_CLOSE_DEG if close else ARM_OPEN_DEG)
    time.sleep(ARM_WAIT)


def arm_release_power():
    """アームを開いてから信号を止める（力を抜く）。終了時に必ず呼ぶ"""
    if DRY_RUN or arm_servo is None:
        return
    try:
        arm_to(ARM_OPEN_DEG)
        time.sleep(ARM_WAIT)
        arm_servo.pulse_width_percent(0)
    except Exception as error:
        print("アームを止められませんでした:", error)


# ============================================================
#  ラインセンサ
# ============================================================
# active_state=True を付けないと「floating, but active_state is not defined」エラーになる
sensor_pins = [Pin(number, Pin.IN, active_state=True) for number in SENSOR_PINS]


def read_sensors():
    """[左, 左中, 右中, 右] を返す。白線の上 = 1、黒 = 0"""
    return [1 if pin.value() == WHITE_VALUE else 0 for pin in sensor_pins]


class Line:
    """ラインセンサの状態。1周に1回 update() して、ずれと横線の両方を見る"""

    def __init__(self):
        self.values = [0, 0, 0, 0]  # 最後に読んだセンサの値
        self.offset = None          # 線のずれ（左 −, 右 +）。見えなければ None
        self.on_cross = False       # 横線（中央の白線）の上か
        self.held_offset = 0.0      # 最後に見えたときのずれ
        self.seen_at = 0.0          # 最後に見えた時刻
        self.total = 0              # 走った周の数（見えていた割合の表示用）
        self.seen = 0

    def reset(self):
        self.held_offset, self.seen_at = 0.0, time.time()
        self.total = self.seen = 0

    def update(self):
        """センサを読んで offset と on_cross を更新する"""
        values = self.values = read_sensors()
        white = sum(values)
        self.on_cross = white >= CROSS_SENSORS
        if white == 0:
            self.offset = None
        elif self.on_cross:
            self.offset = 0.0       # 横線の上は左右のずれが分からないので まっすぐ
        else:
            self.offset = sum(pos * on for pos, on in zip(SENSOR_POSITIONS, values)) / white
        if self.offset is not None:
            self.held_offset, self.seen_at = self.offset, time.time()
        return self.offset

    def offset_for_steering(self):
        """ハンドルに使うずれ。少しの見失いなら直前の曲がり方を続ける。
        ずっと見えないときは None（カメラにまかせる）"""
        if self.offset is not None:
            return self.offset
        if time.time() - self.seen_at < LINE_HOLD_TIME:
            return self.held_offset
        return None

    def count(self, used):
        self.total += 1
        self.seen += 1 if used else 0

    def summary(self):
        if self.total == 0:
            return "ラインは使っていない"
        return f"ラインが見えていた割合 {100 * self.seen / self.total:.0f}%（{self.seen}/{self.total}）"


line = Line()


class CrossLineStop:
    """後退中にラインセンサが横線をまたいだのを見つける。
    はじめから横線の上にいるとき即止まらないよう、一度 横線から離れてから有効にする"""

    def __init__(self):
        self.left_cross = False

    def hit(self):
        if not line.on_cross:
            self.left_cross = True
            return False
        return self.left_cross


class OverrunGuess:
    """残りの距離の減り方から近づく速さ[px/秒]を出し、
    カメラの遅れ＋惰性の間に進んでしまう距離を見積もる（速く走っても行き過ぎないように）"""

    def __init__(self):
        self.last = None
        self.speed_px = 0.0

    def reset(self):
        self.last, self.speed_px = None, 0.0

    def extra(self, rest):
        """今 止めたら、あと何 px 進んでしまうか"""
        now = time.time()
        if self.last is None:
            self.last = (rest, now)
        elif rest != self.last[0]:
            before, before_t = self.last
            span = now - before_t
            if span > 0.02:
                self.speed_px = 0.5 * self.speed_px + 0.5 * max(0.0, (before - rest) / span)
            self.last = (rest, now)
        return min(OVERRUN_MAX_PX, self.speed_px * CAMERA_DELAY)


overrun = OverrunGuess()


# ============================================================
#  カメラから見た位置の計算
# ============================================================
def wrap180(degree):
    """角度を -180〜180 に収める"""
    return (degree + 180) % 360 - 180


def heading_error(car, want_heading):
    """今の向きから want_heading[度] までのずれ。+ なら右へ回れば合う"""
    return wrap180(want_heading - car["angle"]) * TURN_SIGN


def deadband(value, width):
    """小さすぎるずれは 0 にする（カメラの揺れで蛇行しないように）"""
    return 0.0 if abs(value) < width else value


def point_ahead(car, distance):
    """車の中心から、向いている方へ distance[px] 進んだ点（− なら後ろ）"""
    heading = math.radians(car["angle"])
    return car["x"] + distance * math.cos(heading), car["y"] + distance * math.sin(heading)


def inside_board(x, y, margin=WALL_MARGIN_PX):
    """点(x, y) が 左右の壁・自陣の奥の壁から margin[px] 以上 内側か。
    車の位置を見るときは margin=CAR_MARGIN_PX（車体の幅ぶん広い）を使う"""
    back_ok = y >= margin if TOWARD_OPP == 1 else y <= BOARD_HEIGHT_PX - margin
    return margin <= x <= BOARD_WIDTH_PX - margin and back_ok


def on_our_side(y, margin):
    """y が仕切りから margin[px] 以上 自陣側にあるか"""
    return (y - CENTER_LINE) * TOWARD_OPP <= -margin


def can_go_forward(car):
    """このまま前に進んでも、壁にも相手コートにも出ないか"""
    front_x, front_y = point_ahead(car, CAR_FRONT_PX)
    return (inside_board(front_x, front_y, CAR_MARGIN_PX)
            and on_our_side(front_y, FOUL_MARGIN_PX))


def lane_x_for(obj):
    """物体のレーンの x[px]。LANE_X_LIST が空なら物体の x をそのまま使う"""
    if not LANE_X_LIST:
        return obj["x"]
    return min(LANE_X_LIST, key=lambda lane: abs(lane - obj["x"]))


def grab_stop_y(obj):
    """つかむとき、車の中心が来るべき y[px]"""
    return obj["y"] - TOWARD_OPP * (ARM_LENGTH_PX + GRAB_GAP_PX)


def forward_rest(car, obj):
    """つかむ位置まで、あと何 px 前進するか。0 以下なら着いた（行き過ぎ）"""
    return (grab_stop_y(obj) - car["y"]) * TOWARD_OPP


def side_offset(car, obj):
    """物体がアームの中心から左右にどれだけずれているか[px]（+ = 車から見て右）"""
    heading = math.radians(car["angle"])
    return (-(obj["x"] - car["x"]) * math.sin(heading)
            + (obj["y"] - car["y"]) * math.cos(heading))


def reached_home_line(car):
    """車の中心が中央の白線まで下がったか"""
    return (car["y"] - HOME_LINE) * TOWARD_OPP <= 0


def look():
    """最新の (車, 物体) を取り、物体の見張りも更新する"""
    car, objs = car_receiver.get_location()
    watcher.update(objs)
    return car, objs


# ============================================================
#  走り方（ハンドルの決め方）
# ============================================================
def steer_forward(speed, want_heading, turn_max, use_line=True):
    """前進する。ハンドルは「ラインセンサのずれ」と「カメラの向きのずれ」を足して決める。
    白線が無いレーンでは自動的にカメラだけになり、まっすぐ進む"""
    line.update()
    turn = 0.0
    offset = line.offset_for_steering() if use_line else None
    if offset is not None:
        turn += LINE_GAIN * offset * speed / GAIN_REF_SPEED
    if want_heading is not None:
        turn += HEAD_GAIN * deadband(want_heading, HEAD_DEADBAND_DEG)
    turn = clamp(turn, speed * turn_max)
    drive(speed + turn, speed - turn)
    line.count(line.offset is not None)         # 今まさに見えているかを数える
    head_text = "" if want_heading is None else f" / 向き {want_heading:+.0f}度"
    if offset is None:
        return "ラインが無いのでカメラだけで直進" + head_text
    return f"ライン ずれ{offset:+.1f}" + head_text


def steer_back(speed, want_heading, use_line=True):
    """まっすぐ後退する。向きはカメラが主役。
    ※ センサは車の前側にあるので、後退中は線のずれが逆向きに効く。弱く引くだけにする"""
    line.update()
    turn = 0.0
    if want_heading is not None:
        turn = HEAD_GAIN * deadband(want_heading, HEAD_DEADBAND_DEG)
        if line.offset is not None and use_line and not line.on_cross:
            turn -= BACK_LINE_GAIN * line.offset
    turn = clamp(turn, speed * 0.6)
    drive(-speed + turn, -speed - turn)


def turn_to(want_heading):
    """その場で want_heading[度] を向く（0 / ±90 / 180 のどれか）。向けたら True"""
    started = time.time()
    while time.time() - started < TURN_TIMEOUT and not out_of_time():
        car, _ = look()
        if car is None:
            stop()
        else:
            error = heading_error(car, want_heading)
            if abs(error) <= TURN_DONE_DEG:
                stop()
                return True
            spin = TURN_SPEED if error > 0 else -TURN_SPEED
            drive(spin, -spin)
            if abs(error) <= TURN_CREEP_DEG:    # 残りわずか → 少しだけ回して止める
                time.sleep(TURN_CREEP_TIME)
                stop()
        time.sleep(LOOP_WAIT)
    stop()
    print(f"  {want_heading:+.0f}度 を向けなかった（走りながらカメラで直す）")
    return False


# ============================================================
#  ①x 合わせ：中央の白線をライントレースで横へ走る
# ============================================================
def align_x(target_x, tolerance):
    """白線をライントレースして、車の x が target_x になるまで横へ走る。
    ハンドルはラインセンサが主役なので、まっすぐ速く走れる。止まる判断だけカメラ"""
    car, _ = look()
    if car is None:
        print("  車が見えない")
        return False
    if abs(target_x - car["x"]) <= tolerance:
        print(f"  x はもう合っている（x={car['x']:.0f}）")
        return True

    going_right = target_x > car["x"]
    want_heading = HEAD_RIGHT if going_right else HEAD_LEFT
    print(f"  ①x 合わせ: x={car['x']:.0f} → {target_x:.0f}（{'右' if going_right else '左'}へ）")
    turn_to(want_heading)                       # 向けなくても、走りながら直すので進む
    line.reset()
    overrun.reset()

    started = printed = time.time()
    while not out_of_time() and time.time() - started < ALIGN_TIMEOUT:
        car, _ = look()
        if car is None:
            stop()
            time.sleep(LOOP_WAIT)
            continue
        rest = (target_x - car["x"]) * (1 if going_right else -1)
        extra = overrun.extra(rest)
        if rest <= tolerance + extra:
            stop()
            print(f"  x が合った（残り {rest:.0f}px, 早め {extra:.0f}px）/ {line.summary()}")
            return True
        if not can_go_forward(car):
            stop()
            print("  横の壁に近いので止まる")
            return False
        status = steer_forward(TRACE_SPEED, heading_error(car, want_heading), TRACE_TURN_MAX)
        if time.time() - printed > PRINT_WAIT:
            print(f"    {status}  残り {rest:.0f}px")
            printed = time.time()
        time.sleep(LOOP_WAIT)
    stop()
    car, _ = look()
    gap = 999.0 if car is None else abs(target_x - car["x"])
    print(f"  x 合わせ 時間切れ（ずれ {gap:.0f}px）/ {line.summary()}")
    return gap <= X_GIVEUP_PX       # 近ければ、残りは④のアーム合わせで直す


# ============================================================
#  ③y 合わせ：レーンをまっすぐ前進してつかむ位置まで行く
# ============================================================
def align_y(target_name):
    """レーンを前進して、つかむ位置で止まる。
    ハンドルはラインセンサ＋カメラの併用（白線が無いレーンならカメラだけでまっすぐ）。
    どこで止まるかはカメラの y が決める"""
    print("  ③y 合わせ: レーンをまっすぐ前進")
    line.reset()
    overrun.reset()
    started = printed = time.time()
    seen_at = time.time()
    last_obj = None

    while not out_of_time() and time.time() - started < ALIGN_TIMEOUT:
        car, objs = look()
        obj = objs.get(target_name)
        if obj is not None:
            last_obj, seen_at = obj, time.time()
        elif time.time() - seen_at > OBJECT_LOST_TIME:
            if last_obj is None:
                stop()
                print("  物体が見えない")
                return False
            obj = last_obj                      # 車の陰で見えなくなった → 最後の位置で進む
        else:
            obj = last_obj
        if car is None or obj is None:
            stop()
            time.sleep(LOOP_WAIT)
            continue

        rest = forward_rest(car, obj)
        extra = overrun.extra(rest)
        if rest <= GRAB_STOP_PX + extra:
            stop()
            print(f"  つかむ位置に到着（残り {rest:.0f}px, 早め {extra:.0f}px）/ {line.summary()}")
            return True
        if not can_go_forward(car):
            stop()
            print(f"  これ以上前に出られない（残り {rest:.0f}px）")
            return rest <= GRAB_STOP_PX + CLAW_CATCH_PX     # ぎりぎり届くならつかんでみる

        speed = FORWARD_SPEED if rest - extra > FORWARD_SLOW_PX else FORWARD_SLOW_SPEED
        status = steer_forward(speed, heading_error(car, HEAD_TO_OPP), FORWARD_TURN_MAX)
        if time.time() - printed > PRINT_WAIT:
            print(f"    {status}  残り {rest:.0f}px 速さ {speed}%")
            printed = time.time()
        time.sleep(LOOP_WAIT)
    stop()
    print(f"  y 合わせ 時間切れ / {line.summary()}")
    return False


# ============================================================
#  ④つかむ：アームに入るか確かめ、入らなければ少しずらす
# ============================================================
def fit_into_claw(target_name):
    """アームに物体が入る位置かどうか確かめる。
    入らないときだけ、例外として少し向きを変えてずらす（ふだんは 0/90/180 しか使わない）"""
    for remaining in range(CLAW_FIX_TRIES, -1, -1):
        time.sleep(SETTLE_TIME)
        car, objs = look()
        obj = objs.get(target_name)
        if car is None or obj is None:
            print("  車か物体が見えないので、つかめるか確かめられない")
            return False
        rest = forward_rest(car, obj)
        side = side_offset(car, obj)
        if abs(side) <= CLAW_CATCH_PX:
            print(f"  アームに入る（前後 {rest:+.0f}px / 左右 {side:+.0f}px"
                  f" ≦ 入る幅 {CLAW_CATCH_PX:.0f}px）")
            return True
        if remaining == 0:
            break
        print(f"  左右に {side:+.0f}px ずれていてアームに入らない → 少し回してずらす"
              f"（残り{remaining}回）")
        # その場で少し回すと、アームは車の中心より前にあるので左右にずれる。
        # 90度に戻すと せっかくのずれも戻ってしまうので、傾けたままつかむ
        # （ここが「向きのズレが大きくてアームに入りきらないときの調整」）
        spin = TURN_SPEED if side > 0 else -TURN_SPEED
        drive(spin, -spin)
        time.sleep(CLAW_FIX_TIME)
        stop()
    print(f"  ずらしきれなかった（左右 {side:+.0f}px）")
    return False


# ============================================================
#  ⑤引く：向きはそのままで まっすぐ後退（引き切るまで）
# ============================================================
def back_straight(limit_time, should_stop=None, want_heading=None, speed=BACK_SPEED):
    """向きを保って まっすぐ後退する。should_stop(car) が True になったら止める"""
    started = seen_at = time.time()
    while time.time() - started < limit_time and not out_of_time():
        car, _ = look()
        now = time.time()
        if car is not None:
            seen_at = now
            if not inside_board(*point_ahead(car, -CAR_FRONT_PX), CAR_MARGIN_PX):
                print("  後ろが壁に近いので止まる")
                break
        elif now - seen_at > BLIND_TIME:
            print("  車が見えないので止まる")
            break
        if should_stop is not None and should_stop(car):
            break
        hold = HEAD_TO_OPP if want_heading is None else want_heading
        steer_back(speed, None if car is None else heading_error(car, hold))
        time.sleep(LOOP_WAIT)
    stop()


def pull_straight():
    """つかんだ物体を引き切るまで、向きを保って まっすぐ後退する。
    終わる条件：動かなくなった（引き切った）／中央の白線まで来た／PULL_TIME"""
    print("  ⑤引く: 向きはそのままで まっすぐ後退")
    car, _ = look()
    hold_heading = car["angle"] if car is not None else HEAD_TO_OPP
    moving = {"x": None, "y": None, "at": time.time()}
    cross = CrossLineStop()
    finished = {"why": f"{PULL_TIME:.0f}秒たった"}

    def should_stop(car):
        if car is None:
            if cross.hit():
                # センサは中心より SENSOR_AHEAD_PX だけ前にあるので、
                # 下がってセンサが白線に乗った時点では中心はもう白線を過ぎている
                finished["why"] = ("白線をセンサで見つけた（車の中心は白線より"
                                   f"{SENSOR_AHEAD_PX:.0f}px 自陣寄り）")
                return True
            return False
        if reached_home_line(car):
            finished["why"] = "中央の白線まで引いた"
            return True
        now = time.time()
        if (moving["x"] is None
                or math.hypot(car["x"] - moving["x"], car["y"] - moving["y"]) > PULL_STALL_PX):
            moving.update(x=car["x"], y=car["y"], at=now)       # まだ動いている
        elif now - moving["at"] > PULL_STALL_TIME:
            finished["why"] = "動かなくなった（引き切った）"
            return True
        return False

    back_straight(PULL_TIME, should_stop, hold_heading, PULL_SPEED)
    print(f"  引き終わり: {finished['why']}")


def back_off():
    """はなした後、アームで物体を払わないように少しだけ下がる"""
    car, _ = look()
    if car is None:
        back_straight(0.6)
        return
    start_x, start_y, heading = car["x"], car["y"], car["angle"]
    back_straight(2.0, lambda now_car: now_car is not None and math.hypot(
        now_car["x"] - start_x, now_car["y"] - start_y) >= BACK_OFF_PX, heading)


def back_to_home_line():
    """中央の白線まで まっすぐ後退する（横移動できるようにするため）"""
    car, _ = look()
    if car is not None and reached_home_line(car):
        return True
    print("  中央の白線まで後退")
    cross = CrossLineStop()
    back_straight(BACK_TIME,
                  lambda now_car: reached_home_line(now_car) if now_car else cross.hit())
    car, _ = look()
    return car is None or reached_home_line(car)


# ============================================================
#  物体の見張り（相手に引かれたかを見る）
# ============================================================
class Watcher:
    """物体ごとに「一番自陣寄りにあった y」を覚えて、相手側へ動いた量を見る。
    ※ 同じ色は board_vision で名前が入れ替わることがあるので、色と x で見分ける"""

    def __init__(self):
        self.tracks = []
        self.by_name = {}

    def update(self, objs):
        matches = []
        for obj in objs.values():
            for index, track in enumerate(self.tracks):
                gap = abs(obj["x"] - track["x"])
                if track["color"] == obj.get("color") and gap <= SAME_BLOCK_X_PX:
                    matches.append((gap, obj["id"], index))
        by_name, used = {}, set()
        for _, name, index in sorted(matches):
            if name in by_name or index in used:
                continue
            by_name[name] = self.tracks[index]
            used.add(index)
        for obj in objs.values():
            track = by_name.get(obj["id"])
            if track is None:                   # はじめて見た物体
                track = {"color": obj.get("color"), "x": obj["x"], "best": obj["y"], "cool": 0.0}
                self.tracks.append(track)
                by_name[obj["id"]] = track
            track["x"] = obj["x"]
            if (obj["y"] - track["best"]) * TOWARD_OPP < 0:
                track["best"] = obj["y"]        # もっと自陣寄りだった位置を覚え直す
        self.by_name = by_name

    def pulled_px(self, obj):
        """一番自陣寄りだった位置から、相手側へ動いた量[px]"""
        track = self.by_name.get(obj["id"])
        return 0.0 if track is None else (obj["y"] - track["best"]) * TOWARD_OPP

    def set_cooldown(self, name, until):
        track = self.by_name.get(name)
        if track is not None:
            track["cool"] = until

    def skip_reason(self, obj, now):
        """この物体を狙わない理由。狙えるなら None"""
        track = self.by_name.get(obj["id"])
        if track is not None and now < track["cool"]:
            return f"少し前に失敗した（あと{track['cool'] - now:.1f}秒）"
        if not inside_board(obj["x"], obj["y"]):
            return "盤の端に近すぎる"
        if not on_our_side(obj["y"], BLOCK_LINE_MARGIN_PX):
            return "仕切りに近すぎる／越えた"
        return None

    def pulled_list(self, objs, now):
        """相手に引かれている物体（引かれた量が多い順）"""
        ready = [obj for obj in objs.values()
                 if self.skip_reason(obj, now) is None and self.pulled_px(obj) >= PULLED_PX]
        return sorted(ready, key=self.pulled_px, reverse=True)

    def lines(self, objs, now):
        """check モード用の一覧"""
        rows = []
        for obj in sorted(objs.values(), key=self.pulled_px, reverse=True):
            track = self.by_name.get(obj["id"])
            best = "-" if track is None else f"{track['best']:.0f}"
            where = "相手側(前)" if (obj["y"] - HOME_LINE) * TOWARD_OPP > 0 else "自陣側(後ろ)"
            reason = self.skip_reason(obj, now) or (
                "★ 引かれている" if self.pulled_px(obj) >= PULLED_PX
                else f"まだ引かれていない {self.pulled_px(obj):.0f}/{PULLED_PX}px")
            rows.append(f"  {obj['id']:>9} {obj.get('color', ''):>6} "
                        f"({obj['x']:>3},{obj['y']:>3}) {where:>10} 最高 y={best:>3}  {reason}")
        return rows


watcher = Watcher()


# ============================================================
#  競技時間
# ============================================================
finish_at = None


def start_clock():
    global finish_at
    if finish_at is None:
        finish_at = time.time() + MATCH_TIME
        print(f"計測開始（{MATCH_TIME}秒）")


def out_of_time():
    return finish_at is not None and time.time() > finish_at


# ============================================================
#  1個ぶんの動き
# ============================================================
def try_once(target_name):
    """①〜⑥を1回だけ通す。物体を引けたら True"""
    car, objs = look()
    obj = objs.get(target_name)
    if car is None or obj is None:
        print("  車か物体が見えない")
        return False
    before_y = obj["y"]

    if not back_to_home_line():                 # 横移動は白線の上から
        print("  白線まで下がれなかった")
        return False
    if not align_x(lane_x_for(obj), X_TOLERANCE_PX):        # ① ラインセンサ
        return False
    print("  ②向き直し: 相手側(90度)を向く")
    turn_to(HEAD_TO_OPP)                        # ② 向けなくても走りながら直す
    if not align_y(target_name):                # ③ ラインセンサ＋カメラ
        return False
    if not fit_into_claw(target_name):          # ④
        return False
    arm_grab(True)
    pull_straight()                             # ⑤
    arm_grab(False)                             # ⑥
    back_off()

    _, objs = look()                            # 本当に引けたか確かめる
    obj = objs.get(target_name)
    if obj is None:
        print("  引いた後に物体が見えない（引けたものとして次へ）")
        return True
    moved = (before_y - obj["y"]) * TOWARD_OPP
    if moved >= PULL_OK_PX:
        print(f"  引けた（自陣側へ {moved:.0f}px 動いた）")
        return True
    print(f"  引けていない（動いたのは {moved:+.0f}px / {PULL_OK_PX}px 必要）")
    return False


def get_object(target_name, tries, label):
    """target_name を引けるまで tries 回までやり直す"""
    print(f"=== {label}: {target_name} を引きに行く（最大 {tries} 回）===")
    for attempt in range(1, tries + 1):
        if out_of_time():
            return False
        print(f"--- {target_name} {attempt}回目 ---")
        if try_once(target_name):
            print(f"=== {target_name} 成功（{attempt}回目）===")
            return True
        back_to_home_line()
    print(f"=== {target_name} は {tries} 回やって引けなかった ===")
    watcher.set_cooldown(target_name, time.time() + COOLDOWN_TIME)
    return False


def choose_first(car, objs):
    """最初に狙う物体の名前。board_vision で ★ を付けたものを優先する"""
    chosen = car_receiver.get_first()
    if chosen and chosen in objs:
        print(f"board_vision で指定された「{chosen}」を最初に狙う")
        return chosen
    if chosen:
        print(f"board_vision で指定された「{chosen}」が見えないので、正面の物体を狙う")
    reachable = [obj for obj in objs.values() if watcher.skip_reason(obj, time.time()) is None]
    if not reachable:
        return None
    nearest = min(reachable, key=lambda obj: abs(obj["x"] - car["x"]))
    print(f"指定が無いので、正面に一番近い「{nearest['id']}」を最初に狙う")
    return nearest["id"]


# ============================================================
#  メイン
# ============================================================
def main():
    car_receiver.start()
    print(f"自陣 = 盤面画像の{'上' if OUR_SIDE_IS_TOP else '下'}側 / "
          f"相手側を向く = {HEAD_TO_OPP:+.0f}度 / 中央の白線 y={HOME_LINE} / "
          f"アームに入る幅 ±{CLAW_CATCH_PX:.0f}px")
    arm_grab(False)

    print(f"車と物体が見えるのを待っています…（{WAIT_CAMERA_TIME:.0f}秒まで）")
    waited = time.time()
    while time.time() - waited < WAIT_CAMERA_TIME:
        car, objs = look()
        if car is not None and objs:
            break
        time.sleep(0.2)
    else:
        print("車か物体が見えないまま時間切れ。"
              "board_vision.py・マーカー・物体の登録・通信を確認してください")
        return
    start_clock()

    first_name = choose_first(car, objs)        # 最初の1個は必ず引く
    if first_name is not None:
        get_object(first_name, FIRST_TRIES, "最初に狙う物体")

    printed = 0.0
    while not out_of_time():                    # 2個目以降は、引かれた物体を取り返す
        car, objs = look()
        now = time.time()
        if car is None:
            stop()
            if now - printed > 1.0:
                print("車が見えません（マーカー・board_vision.py・通信を確認）")
                printed = now
            time.sleep(LOOP_WAIT)
            continue
        pulled = watcher.pulled_list(objs, now)
        if not pulled:
            stop()
            if now - printed > 1.0:
                print(f"待機中（見えている物体 {len(objs)} 個 / 引かれたものなし）")
                printed = now
            time.sleep(LOOP_WAIT)
            continue
        target = pulled[0]
        print(f"{target['id']} が {watcher.pulled_px(target):.0f}px 引かれた")
        get_object(target["id"], RETRY_TRIES, "引かれた物体")
        back_to_home_line()
        printed = 0.0

    stop()
    print("競技時間終了。停止します")


# ============================================================
#  確認モード
# ============================================================
def check():
    """モーターを動かさず、センサ・車・物体を表示する"""
    car_receiver.start()
    print(f"自陣 = 盤面画像の{'上' if OUR_SIDE_IS_TOP else '下'}側 / 中央の白線 y={HOME_LINE}")
    print(f"アームに入る左右の幅 = ±{CLAW_CATCH_PX:.0f}px"
          f"（アーム内側 {CLAW_INSIDE_CM}cm − ブロック {BLOCK_WIDTH_CM}cm）")
    print("白線の上が ■ になるか / 車を右へずらすと ■ が左へ動くか を確かめる。Ctrl+C で終了")
    while True:
        car, objs = look()
        line.update()
        print(f"--- {time.strftime('%H:%M:%S')}  ライン 左→右: "
              f"{' '.join('■' if on else '□' for on in line.values)}  "
              f"ずれ={'-' if line.offset is None else f'{line.offset:+.1f}'}  "
              f"横線={'はい' if line.on_cross else 'いいえ'}")
        print(f"  最初に狙う物体（board_vision の ★）: {car_receiver.get_first() or '指定なし'}")
        if car is None:
            print("  車が見えません")
        else:
            print(f"  車 ({car['x']},{car['y']}) 向き {car['angle']:.0f}度  "
                  f"相手側まで {heading_error(car, HEAD_TO_OPP):+.0f}度  "
                  f"白線まで {(car['y'] - HOME_LINE) * TOWARD_OPP:+.0f}px"
                  f" / センサ位置は中心より {SENSOR_AHEAD_PX:.0f}px 前")
        for row in watcher.lines(objs, time.time()):
            print(row)
        time.sleep(0.5)


def line_test():
    """ライントレースだけ試す（カメラ不要）"""
    print(f"5秒 ライントレースします（速さ {TRACE_SPEED}%, LINE_GAIN {LINE_GAIN}, "
          f"左右差の上限 {TRACE_TURN_MAX}）")
    line.reset()
    started = printed = time.time()
    while time.time() - started < 5.0:
        status = steer_forward(TRACE_SPEED, None, TRACE_TURN_MAX)
        if time.time() - printed > 0.2:
            print("  ", status)
            printed = time.time()
        time.sleep(0.02)
    stop()
    print(line.summary())


def turn_test():
    """0度 / 90度 / 180度 の向き直しを試す"""
    car_receiver.start()
    time.sleep(1)
    for want in (HEAD_TO_OPP, HEAD_RIGHT, HEAD_LEFT, HEAD_TO_OPP):
        label = {HEAD_RIGHT: "右", HEAD_LEFT: "左", HEAD_TO_OPP: "相手側"}[want]
        input(f"Enter を押すと {label}（{want:+.0f}度）を向きます > ")
        ok = turn_to(want)
        car, _ = look()
        now = "見えない" if car is None else f"{car['angle']:.0f}度"
        print(f"  結果: {'向けた' if ok else '向けなかった'} / 今の向き {now}")
        if car is not None and abs(heading_error(car, want)) > TURN_DONE_DEG * 2:
            print("  → 行き過ぎ／逆に回るなら TURN_SIGN を -1 にしてみる")


def servo_test():
    """アームの角度を試す。o=はなす / c=つかむ / 数字=その角度 / q=終了"""
    print(f"o: はなす({ARM_OPEN_DEG}度)  c: つかむ({ARM_CLOSE_DEG}度)  数字: その角度  q: 終了")
    while True:
        key = input("> ").strip()
        if key == "q":
            return
        if key in ("o", "c"):
            arm_grab(key == "c")
        else:
            try:
                arm_to(float(key))
            except ValueError:
                print("o / c / 数字 / q を入力してください")


MODES = {"auto": main, "check": check, "line": line_test,
         "turn": turn_test, "servo": servo_test}

if __name__ == "__main__":
    import signal
    # kill などで止められたときも finally を通して、モーターとアームを止める
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    mode = sys.argv[1] if len(sys.argv) > 1 else "auto"
    if mode not in MODES:
        sys.exit(f"そんなモードはありません: {mode}\n使えるモード: " + " / ".join(MODES))
    try:
        MODES[mode]()
    except KeyboardInterrupt:
        print("\n中断されました。")
    finally:
        stop()                  # どの抜け方でも必ずモーターを止める
        arm_release_power()     # アームも開いて力を抜く
