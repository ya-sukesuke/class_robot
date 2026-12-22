"""
main_haku.py - ロボット綱引き 自動制御「後引き」作戦（ラズパイで実行）

  ノートPC の board_vision.py が天井カメラで「車の位置・向き」と「ブロックの位置」を送る
  → car_receiver.py で受け取る → このプログラムが車を動かす

  作戦：相手が綱を引いてブロックが相手側へ動いたら、取りに行って引き返す
    （最初）  line_start（USE_LINE_START = True のとき）
               1. 最初の物体（緑）へカメラで進む → car_pos_obj で止まる → サーボでつかむ
                  → 中央の白線(HOME_LINE_Y)まで後退して引く（途中で止まったらOK）→ はなす
               2. 白線の上で、相手に引かれた物体をカメラで見つける
               3. 90度回って、白線に沿ってライントレースで進み、x 座標を物体に合わせる
               4. 90度回って、ライントレース＋カメラで car_pos_obj まで進む → つかむ
                  → 白線まで引く → はなす → 2 に戻る
               ※ car_pos_obj = 物体の y − 腕の長さ（ARM_LEN_CM）
               （LINE_LOOP = True なら 2〜4 を競技終了までくり返す。False なら下のカメラ制御へ）
    STANDBY  : ラインの方を向いて待つ。各ブロックの位置を見張る
               → ブロックが「一番自陣寄りにあった位置」から PULLED_DIST 以上
                 相手側へ動いたら「相手に引かれた」と判断
    APPROACH : MOVE  … カメラで、ブロックの白線（レーン）の自陣側の点へ移動
               FACE  … その場でラインの方を向く（少しずつ回して行き過ぎを防ぐ）
               LINE  … ライントレースでブロックへ一直線に進む
    GRAB     : つかむ → 後退して自陣側へ引く → はなして下がる → その場で STANDBY
               （後退中は カメラの向き＋ラインセンサ で真っすぐ下がる）
    2分（MATCH_TIME）たったら全停止

  ※ ブロックは「ラインに垂直な白線（レーン）」の上にある前提。
    レーンの x 座標が分かっていれば LANE_XS に書く（空ならブロックの x を使う）
  ※ フィールドは2種類あり、カメラから見ると盤が 180度 回って写ることがある。
    FIELD = "auto" なら、起動時に「車から見て物体がある方＝相手側」として向きを自動で合わせる
    （間違えると物体と真逆へ進むので、まず python3 main_haku.py field で確かめる）

使い方
  python3 main_haku.py          自動制御
  python3 main_haku.py sensor   ラインセンサの値を表示するだけ（まずこれで確認！）
  python3 main_haku.py line     ライントレースだけを LINE_TEST_TIME 秒試す（ゲイン調整用）
  python3 main_haku.py back     後退だけを LINE_TEST_TIME 秒試す（カメラ必要）
  python3 main_haku.py watch    「引かれた」判定だけを表示する（モーターは動かさない。カメラ必要）
  python3 main_haku.py field    自陣の向き（フィールドが180度回って写っていないか）の判定を表示する
  python3 main_haku.py servo    サーボの角度を確かめる（o=はなす / c=つかむ / 数字=その角度）

  1. ノートPC で board_vision.py を起動し、四隅の指定とブロックの登録をしておく
  2. sensor モードで「白線の上 = ■」「左右の順番」が正しいか確かめる
  3. line モードでライントレースがフラフラしないか確かめる
  4. 最初は DRY_RUN = True で、モーターを回さずに表示だけ確認するのがおすすめ
"""
import math
import sys
import time

import base             # モーター（import 時に reset_mcu() される。サーボより先に import すること）
import car_receiver
from robot_hat import Pin, Servo
# ※ linetrace.py は使わない（ラインセンサの処理はこのファイルの中にある）

# ===================== 設定 =====================
DRY_RUN = False         # True: モーター・サーボを動かさず、判断の結果だけ表示する

# --- 盤面（board_vision.py と合わせる）---
BOARD_W, BOARD_H = 600, 300   # 補正後の盤面画像サイズ[px]。board_vision.py の BOARD_W, BOARD_H と必ず同じにする
LINE_Y = 300                  # 中央のライン（仕切り）の y[px]。
                              # 四隅を「自陣の端」と「中央の仕切り」でクリックしているので、仕切りは補正後の画像の下端(=BOARD_H)
                              # ※ board_vision と BOARD_H が違うと、自陣の物体がすべて「相手側」扱いになり、何も狙わない
FIELD = "auto"                # フィールドは2種類あり、カメラから見ると盤が 180度 回って写ることがある。
                              #   "auto"   … 起動時に自動で判定する
                              #   "top"    … 自陣は必ず画像の上側（y が小さい方）に写る
                              #   "bottom" … 自陣は必ず画像の下側（y が大きい方）に写る
                              # ★おすすめ： board_vision.py の「① 四隅の指定」にある
                              #   「自陣が下に写っている → 180度回す」を押して、補正後の盤面を
                              #   「自陣が上」にそろえてから、ここを "top" に固定する。
                              #   カメラは試合中に動かないので、1回決めれば二度と迷わない。
                              #   "auto" は推測なので、置き方しだいで外すことがある
OUR_SIDE = "top"              # 自陣が補正後の盤面画像の 上(y < LINE_Y) なら "top"、下なら "bottom"
                              # （FIELD = "auto" のときは起動時に上書きされる。判定できなければこの値を使う）
SAFE_MARGIN = 30              # 盤の端からこの距離[px]より外へは進まない（外周壁に当てない）
LINE_MARGIN = 10              # 車の先端はラインからこの距離[px]より相手側へ出さない（反則防止）
LANE_XS = []                  # ブロックが乗っている白線（レーン）の x 座標[px]。例: [150, 300, 450]
                              # 空なら、ブロックの x をそのままレーンとして使う
#   ※ LINE_Y・HOME_LINE_Y・LANE_XS・STANDBY_X は「自陣が上側に写るとき」の値を書く。
#     自陣が下側に写るとき（180度回って見えるフィールド）は、盤ごと 180度 回って写るので
#     y は BOARD_H − 値、x は BOARD_W − 値 に自動で直して使われる

# --- 自陣の向きの自動判定（FIELD = "auto" のとき）---
#   手がかり： ① 車から見て物体がある方が相手側（物体は自分と相手の間にあるため）
#              ② 物体が見えなければ、車がいる方が自陣（自陣の奥に置いてスタートするため）
FIELD_FIND_TIME = 4.0         # 車と物体が見えるのをこの秒数まで待つ
FIELD_MIN_DIST = 20           # 車と物体の y の差がこれ[px]未満のときは、どちらが相手側か決めない
FIELD_SAMPLES = 5             # この回数ぶん見て、多かった方を採用する（カメラの揺れ・誤検出の対策）
FIELD_ANGLE_MIN = 0.5         # 車の向きを手がかりにしてよい範囲。真横（0°/180°）に近いと
                              # どちらが相手側か分からないので、sin がこれ未満なら使わない（0.5 = 30度）

# --- 相手に引かれたかの判断 ---
PULLED_DIST = 25        # 一番自陣寄りにあった位置から、これ以上[px]相手側へ動いたら「引かれた」
BLOCK_LINE_MARGIN = 20  # ラインからこの距離[px]以内のブロックは、相手コートに入る恐れがあるので狙わない
COOLDOWN = 3.0          # 引き返した後、同じブロックをこの秒数は狙わない
SKIP_NAMES = []         # 狙わないブロックの名前（例: ["red2"]）
WATCH_X_TOL = 40        # x のずれがこれ以内[px]で同じ色なら「同じブロック」とみなす（番号が変わっても追える）
WATCH_PRINT = 1.0       # 見張り中、この秒数ごとに一番動いたブロックとその判定を表示する

# --- 最初の待機位置 ---
STANDBY_X = BOARD_W // 2                 # 最初に待機する場所[px]（自陣の真ん中あたり）
STANDBY_DEPTH = 90                       # ラインから自陣側へこの距離[px]の所で待つ
STANDBY_TOL = 30                         # 待機位置からこの距離[px]以内なら「着いた」

# --- カメラで走る（レーンの手前まで移動するとき）---
FWD_SPEED = 75          # 前進の基本速度[%]
TURN_SPEED = 45         # その場旋回の速度[%]
KP = 0.5                # 向きのずれ[度] → 左右の速度差[%]（大きいとフラフラする）
HEAD_DEADBAND = 4       # 向きのずれがこれ以下[度]なら補正しない（カメラの揺れで蛇行しないように）
TURN_IN_PLACE_DEG = 30  # 向きのずれがこれより大きければ、その場で旋回してから進む
SPIN_SLOW_DEG = 10      # ずれがこれ以下[度]なら、旋回を「少し回して止まる」をくり返す（行き過ぎ防止。大きいと遅い）
SPIN_PULSE = 0.06       # 少しずつ回すときの1回の回転時間[秒]
FACE_TOL = 10           # ラインの方を向いたとみなす向きのずれ[度]（走りながらライン／カメラで直すので厳しくしない）
TURN_ROUGH_TOL = 25     # 「だいたい向いた」とみなすずれ[度]。ここまで向けたら進み始め、
                        # 残りは走りながらカメラで直す（その場でぴったり向くのを待たない）
STRAIGHT_DIFF_MAX = 0.35    # y 合わせで前進するときの左右差の上限（速度に対する割合）。
                            # 小さいほど まっすぐ進む。大きいと蛇行してカメラの y がブレる
LINE_ASSIST_KP = 3      # y 合わせ中、レーンの白線で横ずれを直す強さ（カメラが主役なので弱く。0 で使わない）
AIM_AT_OBJ = True       # True: 「ラインの方」ではなく「物体の方」を向いて進む（物体めがけて動く）
AIM_MAX_DEG = 25        # ただし、ラインの方向からこの角度[度]までしか傾けない
                        # （レーンのライントレースから外れないように。0 にすると今まで通りラインの方を向く）
TURN_SIGN = 1           # 目標と逆向きに曲がっていく場合は -1 にする

# --- 回り込み・つかむ ---
STAGE_DIST = 110        # ブロックの自陣側、この距離[px]のレーン上の点にまず移動する
                        # ※ 短くすると下がる量は減るが、ここから車の中心が car_pos_obj に着くまで
                        #   (STAGE_DIST − ARM_LEN − GRAB_GAP) px しかライントレースできない。
                        #   80 以下にするとレーンに乗る前に着いてしまう
STAGE_TOL = 25          # その点からこの距離[px]以内なら「着いた」
                        # （ただの通過点なので厳しくしない。厳しいと行き過ぎて何度も回り込み直す）
LANE_TOL = 55           # ライントレース中、車がレーンから横にこれ以上[px]ずれたら移動し直す
RELANE_MIN_REST = 90    # ただし、つかむ位置まで残りこれ以下[px]ならやり直さない（ラインを見失うたびに
                        # レーンの手前まで下がり直していると遅いので、途中まで来ていたら微調整で済ませる）
BOARD_W_CM = 180       # 盤面（補正後の画像の横 BOARD_W[px]）の実際の横幅[cm]。測って書く
PX_PER_CM = BOARD_W / BOARD_W_CM
ARM_LEN_CM = 15         # 車の中心（QRの中心）から腕（つかむ所）までの長さ[cm]。測って書く
ARM_LEN = ARM_LEN_CM * PX_PER_CM
TIP_LEN_CM = 18         # 車の中心から爪の「先端」までの長さ[cm]（ARM_LEN_CM 以上）。測って書く
TIP_LEN = TIP_LEN_CM * PX_PER_CM
#   car_pos_obj = 物体の y − 腕の長さ（自陣側へ）。車の中心の y がここに来たらつかむ
#   ※ レーンで狙えるのは、物体がラインから (LINE_MARGIN + TIP_LEN − ARM_LEN)[px] 以上離れているとき。
#     BLOCK_LINE_MARGIN はこれ以上にしておく
GRAB_GAP = 10           # つかむ位置を、物体のこれだけ[px]手前にする（車体側へずらす）
                        # ※ ARM_LEN_CM の測り違いを、測り直さずに直すためのつまみ（1cm ≒ 3.3px）
                        #   物体にぶつかってからアームを下ろすなら上げる／爪が届かないなら下げる
GRAB_TOL = 10           # car_pos_obj までの残りがこれ以下[px]で止まってつかむ（y はていねいに合わせる）
GRAB_AIM_DEG = 10       # カメラで近づくとき、物体がこの角度[度]以内で正面になければ向き直してからつかむ
GRAB_SLOW_DIST = 90     # car_pos_obj までこの距離[px]以内になったら、近づくほど減速する
                        # （y 合わせは遅くてよいので、早めに減速を始めて確実に止める）
APPROACH_MIN_SPEED = 30 # ただし落とすのはこの速度[%]まで
CAM_DELAY = 0.3         # カメラの位置が届くまでの遅れ＋止まるまでの惰性[秒]。この時間に進む分だけ早めに止める
                        # （物体の前で行き過ぎる・ぶつかるなら上げる、手前で止まりすぎるなら下げる）
LEAD_MAX = 60           # 早めに止める距離の上限[px]
FINE_TRIES = 4          # 止まった後の「ちょい前進／ちょい後退／ちょい旋回」で位置を合わせる最大回数
FINE_PULSE = 0.08       # ちょい動かす1回の時間[秒]
FINE_SETTLE = 0.12      # 止まってから、カメラの位置が落ち着くまで待つ時間[秒]
# つかめる状態か（これを全部満たしたときだけアームを下ろす）
GRAB_SIDE_TOL = 16      # 物体が爪の真ん中から左右にこれ以下[px]ずれていればOK（約5cm）
GRAB_CONFIRM = 1        # 止まった状態で、続けてこの回数「つかめる」と確かめてから下ろす（カメラの揺れ対策）
                        # （2 にすると確実だが、確かめ直すたびに 0.1〜0.15秒ずつ遅くなる）
CONFIRM_WAIT = 0.08     # 2回目以降の確認の待ち時間[秒]（カメラの次の位置が届くまで。1回目は FINE_SETTLE）
GRAB_RETRIES = 2        # つかめる状態にできなかったとき、少し下がって近づき直す最大回数（超えたら諦める）
GRAB_RETRY_BACK = 15    # 近づき直すときに下がる距離[px]
SIDE_PULSE = 0.04       # 左右のずれを直す「ちょい旋回」1回の時間[秒]
FRONT_OFFSET = 40       # 車の中心から車体の先端（後端）までの距離[px]
FRONT_REACH = max(FRONT_OFFSET, TIP_LEN)   # 前に一番出ている所（爪の先）までの距離[px]。ライン越え判定に使う
SERVO_PIN = "P0"
SERVO_RANGE = 180       # サーボが回れる角度の幅[度]。180 にすると、下の角度の数字が実際に回る角度と同じになる
                        # servo_test.py の「サーボの種類」も同じ（普通のサーボ 180°）にして角度を決める
SERVO_MIN, SERVO_MAX = -90, 90   # サーボを動かしてよい範囲[度]（servo_test.py の角度）。どの命令でもこの外へは回さない
SERVO_OPEN = 0          # はなす（腕が直立する）角度[度]
SERVO_CLOSE = 80        # つかむ（腕を下ろす）角度[度]
#   ※ 直立と下ろすが逆なら、SERVO_OPEN と SERVO_CLOSE を入れ替える（python3 main_haku.py servo で確かめる）
SERVO_WAIT = 0.4        # サーボが動き終わるまで待つ時間[秒]（つかむ・はなすたびに必ず待つので効く。
                        #   アームが下りきる前に動き出すなら上げる）

# --- 引き返す（後退）---
PULL_SPEED = 65         # 後退して引く速度[%]（物体をつかんでいるとき）
RETURN_SPEED = 70       # 物体を持っていないときの後退の速度[%]（白線へ戻る・やり直しで下がる）
                        # （速いほど白線を行き過ぎて下がりすぎ、前進して戻る分むだになる）
PULL_TIME = 6.0         # 白線に着かなくても、この秒数で引くのをやめる
STALL_TIME = 0.6        # 引いている途中、この秒数ほとんど動かなければ「止まった → OK」として、はなす
STALL_PX = 3            # この距離[px]以下しか動いていなければ「止まっている」とみなす
BACK_OFF_CM = 5         # はなした後、旋回しても爪で物体を払わないようにこの距離[cm]下がる
                        # （下がった分は次の x 合わせで前進して戻ることになるので、払わない範囲で短く）
BACK_OFF_DIST = BACK_OFF_CM * PX_PER_CM
BACK_OFF_TIME = 1.5     # 下がるのにこの秒数かかったらやめる
BACK_OFF_BLIND = 0.6    # はなした時に車が見えなければ、この秒数だけ下がる
BLIND_BACK_TIME = 1.0   # 後退中、カメラで車がこの秒数見えなければ止まる（見えないまま下がり続けない）
KP_BACK = 0.6           # 後退中、向きのずれ[度] → 左右の速度差[%]（後退はこれが主役）
LINE_BACK_KP = 2        # 後退中のラインセンサの補正（0 にすると使わない。大きくすると不安定になる）

# --- スタート直後（line_start）---
#   1. 最初の物体（START_COLOR）へカメラで進む → car_pos_obj で止まる → つかむ
#      → 中央の白線まで後退して引く → はなす
#   2. 相手に引かれた物体をカメラで見つける
#   3. 90度回って、中央の白線に沿ってライントレースで進み、x 座標を物体に合わせる
#   4. 90度回って、ライントレース＋カメラで car_pos_obj まで進む → つかむ
#      → 中央の白線まで後退して引く → はなす → 2 に戻る
USE_LINE_START = True   # True: 上の流れで動く（False なら最初からカメラだけの制御）
START_TARGET = "green1"       # 最初に引く物体の名前（board_vision で登録した名前。例: "green1"）。空なら START_COLOR で選ぶ
START_COLOR = "green"   # 最初に引く物体の色（START_TARGET が空のとき。見つからなければ正面の一番近い物体）
START_USE_LINE = True   # True: レーンの付け根（中央の白線）までカメラで進み、そこからレーンをライントレースして取る
                        # False: カメラだけで物体へ進む（前の動き）
HOME_LINE_Y = 143       # 自陣の「中央の白線」（ループの下側の横線。レーンの付け根）の y[px]。
                        # 動画からの推定値（BOARD_H=300 のとき）→ 盤面画像で確かめる。BOARD_H を変えたらこれも変える
HOME_TOL = 4            # 白線よりこれ以上[px]後ろにいたら、前進して白線に戻る（大きいとセンサが白線に乗らない）
BACK_LINE_STOP = 10     # 白線まで下がるとき、この距離[px]手前で止める（行き過ぎて下がりすぎないように）
LINE_LOOP = True        # True: 2〜4 を競技終了までくり返す / False: 1回やったらカメラだけの制御へ
START_SPEED = 70        # 正面の物体へ進む速度[%]
FRONT_CONE_DEG = 25     # 車の正面からこの角度[度]以内にある物体を「正面の物体」とする
START_FIND_TIME = 5.0   # 最初の物体をこの秒数探しても見つからなければ、つかむのを飛ばす
START_GO_TIME = 8.0     # 最初の物体（またはレーンの付け根）へ進むのにこの秒数かかったら諦める
BACK_LINE_TIME = 5.0    # 中央の白線まで後退する最大時間[秒]
LINE_SPEED = 90         # 中央の白線に沿って横へ動く速度[%]（x 合わせはアタリをつけるだけなので速く）
X_TOL = 20              # レーンの x とのずれがこれ以下[px]なら「x が合った」
                        # （ここはアタリでよい。残りのずれは y 合わせのライントレースと微調整で寄せる）
X_SLOW_DIST = 30        # レーンまでこの距離[px]以内になったら、近づくほど X_MIN_SPEED へ減速する
X_MIN_SPEED = 60        # x 合わせで落とす下限の速度[%]（y 合わせと違い、ここは速さ優先）
X_TURN_TOL = 12         # 白線に沿って横へ動くために回るときの、向きの許容[度]
                        # （横へ走る間はラインセンサが直してくれるので、厳しく向けても時間の無駄）
ALIGN_TIME = 6.0        # x 合わせ・y 合わせのそれぞれ、この秒数で諦める
TURN_TIMEOUT = 4.0      # その場旋回でこの秒数たっても向けなければ諦める
JUNCTION_TOL = 7        # 分かれ目（白線→レーン）で曲がるときは、この角度[度]以内まで向きを合わせる
JUNCTION_CHECKS = 1     # 分かれ目で「止まる→カメラが落ち着くのを待つ→確認」をする回数（1 = 確かめ直さない。増やすと正確だが遅い）
JUNCTION_LINE_TRIES = 0 # 向いた後、ラインセンサの真ん中2つがレーンに乗るまで少しずつ回す最大回数（0 で使わない）
                        # ※ y 合わせはカメラ主役にしたので既定で 0。レーンに乗せてから進みたいなら 2 に

# --- ラインセンサ ---
LINE_PINS = [17, 27, 22, 4]   # GPIO番号を「左から順」に（sensor モードで確認する）
WHITE_VALUE = 0         # 白線の上でセンサが出す値（sensor モードで白線の上が □ なら 1 にする）
LINE_WEIGHTS = [-3, -1, 1, 3]  # 各センサの位置（左が −、右が +）
LINE_KP = 10            # 線のずれ → 左右の速度差[%]（強めにして「蛇行しながら線に戻る」。曲がり切れないなら上げる）
LINE_KP_REF = 35        # LINE_KP はこの速度のときの値。速度を上げたら同じ割合で左右差も大きくする
LINE_CAM_KP = 0.3       # ライントレース中もカメラの向き[度]で少し補正する（蛇行しても平均して真っすぐ進むように。0 で使わない）
LINE_DIFF_MAX = 0.7     # 左右の速度差の上限（速度に対する割合）。1.0 だと内側の車輪が止まるまで曲げるので、
                        # 速いときに振りすぎて線から外れる。下げると線から外れにくいが曲がり切れなくなる
LINE_APPROACH_SPEED = 65    # ブロックへライントレースで近づく速度[%]（y 合わせは確実さ優先で控えめ）
LINE_LOST_TIME = 0.5    # 線を見失ってもこの秒数は直前の曲がり方を続ける。過ぎたらカメラの向きで直進
CROSS_COUNT = 3         # 白のセンサがこの個数以上なら「横線（交差点）」→ 真っすぐ進む
MIN_SPEED = 25          # これより遅いとTTモーターが回らない[%]
LINE_TEST_TIME = 4.0    # line / back モードで走る時間[秒]
LINE_PRINT = 0.5        # ライントレース中、この秒数ごとに「ラインが見えているか」を表示する

# --- その他 ---
MATCH_TIME = 120        # 競技時間[秒]。これを過ぎたら止まる
LOST_TIME = 1.0         # 狙ったブロックがこの秒数見えなければ、待機に戻る
LOOP_DT = 0.05          # 制御の周期[秒]
# ================================================

LINE_Y_CFG, HOME_LINE_Y_CFG = LINE_Y, HOME_LINE_Y   # 設定に書いた値（自陣が上側に写るときの y）
LANE_XS_CFG, STANDBY_X_CFG = list(LANE_XS), STANDBY_X   # 設定に書いた値（自陣が上側に写るときの x）
OUR_SIDE_CFG = OUR_SIDE                 # 設定に書いた値（自動判定できなかったときはこれを使う）
OPP = 1                                 # 相手側へ向かうときの y の増える向き（apply_side で決まる）
FACE_LINE_ANGLE = 90                    # ラインの方を向いたときの車の角度（下=+90, 上=-90）


def apply_side(side, why="", show=True):
    """自陣が盤面画像のどちら側に写るかを決めて、場所に関わる設定を合わせる。
    "bottom"（盤ごと180度回って写っている）なら、設定の y を上下反転（BOARD_H − y）、
    x を左右反転（BOARD_W − x）して使う"""
    global OUR_SIDE, OPP, FACE_LINE_ANGLE, LINE_Y, HOME_LINE_Y, LANE_XS, STANDBY_X
    OUR_SIDE = side
    OPP = 1 if side == "top" else -1
    FACE_LINE_ANGLE = 90 * OPP
    LINE_Y = LINE_Y_CFG if side == "top" else BOARD_H - LINE_Y_CFG
    HOME_LINE_Y = HOME_LINE_Y_CFG if side == "top" else BOARD_H - HOME_LINE_Y_CFG
    LANE_XS = list(LANE_XS_CFG) if side == "top" else [BOARD_W - x for x in LANE_XS_CFG]
    STANDBY_X = STANDBY_X_CFG if side == "top" else BOARD_W - STANDBY_X_CFG
    if show:
        print(f"自陣 = 盤面画像の{'上' if side == 'top' else '下'}側 / "
              f"相手側 = y が{'増える' if OPP == 1 else '減る'}方向 / "
              f"ライン y={LINE_Y} / 中央の白線 y={HOME_LINE_Y}"
              f"{'' if not LANE_XS else f' / レーン x={LANE_XS}'} {why}")


apply_side(OUR_SIDE, show=False)


# ---------------- モーター・サーボ ----------------
servo = None if DRY_RUN else Servo(SERVO_PIN)


def drive_lr(left, right):
    """左右のモーターを別々の速さで回す（+:前進, -:後退, 単位[%]）
    base.py の M1 = 左, M2 = 右（base.py の「右回転 = (1, -1)」より）
    MIN_SPEED 未満の値は、半分未満なら 0、それ以上なら MIN_SPEED にする
    （小さい値を全部 MIN_SPEED に上げると左右差がなくなり、曲がれなくなるため）"""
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
    """その場旋回（err + なら右へ）"""
    t = TURN_SPEED if err > 0 else -TURN_SPEED
    drive_lr(t, -t)


def turn_step(err):
    """向きを合わせる1回分。ずれが小さいときは「少し回して止める」
    （カメラの遅れで回りすぎるのを防ぐ。止まっている間に次の位置が届く）"""
    spin(err)
    if abs(err) <= SPIN_SLOW_DEG:
        time.sleep(SPIN_PULSE)
        stop()


def servo_to(a):
    """サーボを角度 a[度] にする（SERVO_MIN〜SERVO_MAX に収める）"""
    a = max(SERVO_MIN, min(SERVO_MAX, a))
    if DRY_RUN or servo is None:
        print(f"  [サーボ] {a}°")
        return
    # servo.angle() は ±90° までしか受け付けないので、servo_test.py と同じ計算でパルス幅[µs] に直して送る
    #   500〜2500µs を SERVO_RANGE の幅に割り当てる（0° = 真ん中の 1500µs）
    us = max(500, min(2500, 1500 + a / (SERVO_RANGE / 2) * 1000))
    servo.angle((us - 1500) / 1000 * 90)            # servo.angle は −90〜90° → 500〜2500µs（pulse_width_percent だと動かない角度があった）


def servo_off():
    """サーボを開いてから信号を止める（力を抜く）
    ※ PWM はロボットHAT のマイコンが出し続けるので、プログラムが終わっても
      最後の角度で力が入ったままになる。終了時に必ず呼ぶ"""
    if DRY_RUN or servo is None:
        return
    try:
        servo_to(SERVO_OPEN)                # つかんだまま終わらないよう、先に腕を上げる
        time.sleep(SERVO_WAIT)
        servo.pulse_width_percent(0)        # パルスを出さない → サーボが止まって力が抜ける
    except Exception as e:                  # 終了処理なので、失敗しても止まらずに表示だけ
        print("サーボの停止に失敗:", e)


def gripper(close):
    if DRY_RUN:
        print("  [サーボ]", "閉じる" if close else "開く")
        return
    servo_to(SERVO_CLOSE if close else SERVO_OPEN)
    time.sleep(SERVO_WAIT)


def clamp(v, lim):
    return max(-lim, min(lim, v))


# ---------------- ラインセンサ ----------------
# active_state=True を付けないと「floating, but active_state is not defined」エラーになる
line_sensors = [Pin(p, Pin.IN, active_state=True) for p in LINE_PINS]


def line_read():
    """[左, 左中, 右中, 右]  白=1, 黒=0"""
    return [1 if s.value() == WHITE_VALUE else 0 for s in line_sensors]


class LineFollower:
    """ラインセンサで線に沿って走る。見失ったときはカメラの向きで真っすぐ進む"""

    def __init__(self):
        self.last_pos = 0.0     # 最後に見えた線のずれ（左 −, 右 +）
        self.t_seen = 0.0       # 最後に線が見えた時刻
        self.cross = False      # 今、横線の上か
        self.status = ""        # 最後の動作の説明（表示用）
        self.n = self.n_line = 0    # forward を呼んだ回数 / そのうちラインが見えていた回数

    def reset(self):
        self.last_pos, self.t_seen = 0.0, time.time()
        self.n = self.n_line = 0

    def summary(self):
        """ライントレース中、実際にラインが見えていた割合（ライントレースが効いているかの目安）"""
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
        if self.cross:                      # 横線 → ずれ 0 として真っすぐ
            pos = 0.0
        else:
            pos = sum(k * v for k, v in zip(LINE_WEIGHTS, w)) / n
        self.last_pos, self.t_seen = pos, time.time()
        return pos

    def forward(self, speed, cam_err=None):
        """前進しながら線に沿う。cam_err はカメラで見た目標へのずれ[度]（無ければ None）
        戻り値: 状態の説明"""
        pos = self.read()
        self.n += 1
        if pos is not None:
            self.n_line += 1
            st = f"ライン ずれ{pos:+.1f}"
        elif time.time() - self.t_seen < LINE_LOST_TIME or cam_err is None:
            pos = self.last_pos             # 一瞬の見失い → 直前の曲がり方を続ける
            st = "ライン見失い（直前の向きで）"
        else:                               # しばらく見えない → カメラの向きで直進
            e = 0 if abs(cam_err) < HEAD_DEADBAND else cam_err
            diff = clamp(KP * e, speed)
            drive_lr(speed + diff, speed - diff)
            self.status = f"ラインなし→カメラで直進 ずれ{cam_err:+.0f}°"
            return self.status
        # 蛇行してよいので強めに線へ戻す（速いほど左右差も大きく）。
        # カメラの向きも少し足して、蛇行しても平均すると真っすぐ進むようにする
        # 内側の車輪も回したまま曲げる（LINE_DIFF_MAX）。止まるまで曲げると振りすぎて線から外れる
        diff = LINE_KP * pos * speed / LINE_KP_REF
        if cam_err is not None and abs(cam_err) >= HEAD_DEADBAND:
            diff += LINE_CAM_KP * cam_err
        diff = clamp(diff, speed * LINE_DIFF_MAX)
        drive_lr(speed + diff, speed - diff)
        self.status = st
        return st

    def backward(self, speed, head_err=None, use_line=True):
        """後退しながら真っすぐ下がる。head_err は「保ちたい向き」とのずれ[度]
        use_line=False ならラインセンサでは補正しない（レーンの上にいないとき）
        ※ センサは車の前側にあるので、後退中に線だけで曲がると不安定になる。
          カメラの向きを主に使い、線は弱く（前進と逆向きに）補正する。"""
        pos = self.read()                   # cross（横線）の更新のため、使わなくても読む
        diff = 0.0
        if head_err is not None:
            diff = KP_BACK * (0 if abs(head_err) < HEAD_DEADBAND else head_err)
            if pos is not None and use_line:
                diff -= LINE_BACK_KP * pos
        diff = clamp(diff, speed * 0.6)
        drive_lr(-speed + diff, -speed - diff)


lf = LineFollower()


class CrossStop:
    """後退中に「ラインセンサが横線（＝中央の白線）をまたいだ」のを見つける。
    ※ 始めから横線の上にいるときに即止まらないよう、一度 横線から外れてから有効にする
    ※ ラインセンサは車体の前側にあるので、後退中にセンサが横線を見つけた時点では
      車の中心はもう白線を通り過ぎている（その分 下がりすぎる）。
      そのため本番の後退では「カメラで止める」を主にして、これは
      カメラで車が見えないときの頼りとして使う。
      通り過ぎる量は back モード（python3 main_haku.py back）で測れる"""

    def __init__(self):
        self.armed = False

    def hit(self):
        """今、横線に着いたか（lf.read() が呼ばれるたびに lf.cross が更新される）"""
        if not lf.cross:
            self.armed = True       # 横線から外れた → 次に横線が来たら止める
            return False
        return self.armed


# ---------------- 競技時間 ----------------
t_end = None            # この時刻を過ぎたら止まる（start_clock() で決まる）


def start_clock():
    global t_end
    if t_end is None:
        t_end = time.time() + MATCH_TIME
        print("スタート")


def time_up():
    return t_end is not None and time.time() > t_end


# ---------------- 位置の計算 ----------------
def wrap180(a):
    """角度を -180〜180 に収める"""
    return (a + 180) % 360 - 180


def aim(car, x, y):
    """点(x, y) までの距離[px] と、向きのずれ[度]（+ = 右側, - = 左側）"""
    dx, dy = x - car["x"], y - car["y"]
    bearing = math.degrees(math.atan2(dy, dx))       # 画面座標（右=0, 下=+90）
    return math.hypot(dx, dy), wrap180(bearing - car["angle"]) * TURN_SIGN


def aim_angle(car, obj=None):
    """向きたい角度[度]。基本はラインの方向だが、物体が横にずれていれば
    AIM_MAX_DEG まで物体の方へ傾ける（＝物体めがけて進む）"""
    if obj is None or car is None or not AIM_AT_OBJ:
        return FACE_LINE_ANGLE
    bearing = math.degrees(math.atan2(obj["y"] - car["y"], obj["x"] - car["x"]))
    d = wrap180(bearing - FACE_LINE_ANGLE)
    return FACE_LINE_ANGLE + max(-AIM_MAX_DEG, min(AIM_MAX_DEG, d))


def face_err(car, obj=None):
    """向きたい方向（物体の方／ラインの方）とのずれ[度]（+ なら右へ回る）"""
    return wrap180(aim_angle(car, obj) - car["angle"]) * TURN_SIGN


def point_ahead(car, d):
    """車の中心から向いている方向へ d[px] 進んだ点（d が − なら後ろ）"""
    a = math.radians(car["angle"])
    return car["x"] + d * math.cos(a), car["y"] + d * math.sin(a)


def in_board(x, y):
    """左右の壁と自陣の後ろの壁から SAFE_MARGIN 以上内側か
    （ライン側は壁ではないので見ない。ラインを越えないかは our_side で調べる）"""
    m = SAFE_MARGIN
    back_ok = y >= m if OPP == 1 else y <= BOARD_H - m
    return m <= x <= BOARD_W - m and back_ok


def our_side(y, margin):
    """y がラインから margin[px] 以上 自陣側にあるか"""
    return (y - LINE_Y) * OPP <= -margin


def safe_ahead(car):
    """このまま前に進んでも、壁にも相手コートにも出ないか"""
    x, y = point_ahead(car, FRONT_REACH)    # 爪の先で判定する（腕が車体より前に出ているため）
    return in_board(x, y) and our_side(y, LINE_MARGIN)


def clamp_point(x, y):
    """目標点を、盤の内側かつ自陣側に収める"""
    m = SAFE_MARGIN
    x = max(m, min(BOARD_W - m, x))
    y = max(m, min(BOARD_H - m, y))
    if not our_side(y, LINE_MARGIN + FRONT_REACH):
        y = LINE_Y - OPP * (LINE_MARGIN + FRONT_REACH)
    return x, y


def lane_of(x):
    """ブロックの x に一番近いレーンの x（LANE_XS が空ならそのまま）"""
    return min(LANE_XS, key=lambda lx: abs(lx - x)) if LANE_XS else x


def grab_rest(car, obj, line=True):
    """つかめる位置まで、あと何[px]進むか。0 以下なら着いた（行き過ぎ）
    line=True : レーンに沿ってラインの方を向いて進む → car_pos_obj（= 物体の y − 腕の長さ）までの y の差
    line=False: カメラで物体へ（斜めにも）進む → 物体までの距離 − 腕の長さ
               （y だけで判定すると、斜めに近づいたとき腕が物体に届かないため）"""
    if not line:
        return math.hypot(obj["x"] - car["x"], obj["y"] - car["y"]) - ARM_LEN - GRAB_GAP
    car_pos_obj = obj["y"] - OPP * (ARM_LEN + GRAB_GAP)
    return (car_pos_obj - car["y"]) * OPP


def steer_to(car, x, y):
    """点(x, y) へカメラを見ながら向かう。戻り値は (距離, ずれ, 動作の説明)
    ※ 着いたかどうかは呼ぶ側で判定する（近すぎると方向がブレて蛇行するため）"""
    dist, err = aim(car, x, y)
    if abs(err) > TURN_IN_PLACE_DEG:
        turn_step(err)
        return dist, err, "旋回"
    if not safe_ahead(car):
        stop()
        return dist, err, "前方が壁/ラインに近い"
    e = 0 if abs(err) < HEAD_DEADBAND else err
    diff = clamp(KP * e, FWD_SPEED)         # ずれに比例して左右の速さを変える
    drive_lr(FWD_SPEED + diff, FWD_SPEED - diff)
    return dist, err, "前進"


# ---------------- ブロックの見張り ----------------
class Watcher:
    """各ブロックの「一番自陣寄りにあった位置」を覚えておき、相手側へ動いた量を調べる
    ※ 同じ色の物体が近づくと、board_vision で名前が入れ替わることがある。
      名前で覚えると動いた量が 0 に戻ってしまうので、
      名前ではなく「色 ＋ x 座標」で同じブロックを見分ける（ブロックはレーンに沿って y 方向に動く前提）"""

    def __init__(self):
        self.tracks = []      # 1ブロック1つ: {"color", "x", "best"（一番自陣寄りだった y）, "id"（今の番号）, "cool"}
        self.by_id = {}       # 今の番号 -> track

    def update(self, objs):
        # 同じ色で x が近い記録と 1対1 で対応づける（近い順に確定）
        pairs = []
        for o in objs.values():
            for i, t in enumerate(self.tracks):
                dx = abs(o["x"] - t["x"])
                if t["color"] == o.get("color") and dx <= WATCH_X_TOL:
                    pairs.append((dx, o["id"], i))
        by_id, used_t = {}, set()
        for _, oid, i in sorted(pairs):
            if oid in by_id or i in used_t:
                continue
            by_id[oid] = self.tracks[i]
            used_t.add(i)
        for o in objs.values():
            t = by_id.get(o["id"])
            if t is None:                       # 初めて見たブロック
                t = {"color": o.get("color"), "x": o["x"], "best": o["y"], "cool": 0}
                self.tracks.append(t)
                by_id[o["id"]] = t
            t["x"], t["id"] = o["x"], o["id"]
            if (o["y"] - t["best"]) * OPP < 0:
                t["best"] = o["y"]
        self.by_id = by_id

    def loss(self, o):
        """一番自陣寄りだった位置から、相手側へ動いた量[px]"""
        t = self.by_id.get(o["id"])
        return 0 if t is None else (o["y"] - t["best"]) * OPP

    def set_cool(self, oid, until):
        """このブロックを until の時刻まで狙わない"""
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
            return f"盤の端に近すぎる（SAFE_MARGIN={SAFE_MARGIN}px）"
        if not our_side(o["y"], BLOCK_LINE_MARGIN):
            return f"ラインに近すぎる／越えた（BLOCK_LINE_MARGIN={BLOCK_LINE_MARGIN}px）"
        return None

    def pulled(self, objs, now):
        """相手に引かれているブロック（引かれた量が多い順）"""
        res = [o for o in objs.values() if self.reason(o, now) is None]
        return sorted(res, key=self.loss, reverse=True)

    def report(self, objs, now):
        """各ブロックの状態を 1 行ずつ（確認用）"""
        lines = []
        for o in sorted(objs.values(), key=self.loss, reverse=True):
            t = self.by_id.get(o["id"])
            best = "-" if t is None else f"{t['best']:.0f}"
            r = self.reason(o, now) or "★ 狙う"
            lines.append(f"  {o['id']:>9} {o.get('color', ''):>6} x={o['x']:>3} y={o['y']:>3} "
                         f"自陣寄りの最高 y={best:>3} 引かれた量 {self.loss(o):+4.0f}px  {r}")
        return lines


watch = Watcher()


_size_warned = False


def sense():
    """最新の (車, 物体) を取り、ブロックの見張りも更新する"""
    global _size_warned
    car, objs = car_receiver.get_location()
    if not _size_warned and any(o["y"] > BOARD_H or o["x"] > BOARD_W for o in objs.values()):
        _size_warned = True             # 盤面サイズの設定違いは「何も狙わない」原因になるので一度だけ警告
        print(f"！！ 盤面の外 (y > {BOARD_H}) の物体が届いた。board_vision.py と main_haku.py の "
              f"BOARD_W, BOARD_H が同じか確かめる")
    watch.update(objs)
    return car, objs


# ---------------- つかむ → 引き返す ----------------
def back_straight(duration, stop_fn=None, hold_angle=None, on_lane=True, speed=PULL_SPEED):
    """カメラの向き＋ラインセンサで真っすぐ後退する。stop_fn(car, objs) が True で止める
    hold_angle: この角度[度]を保って下がる（None なら「ラインの方を向く角度」）
    on_lane   : True ならラインセンサでも補正する（レーンの上を下がるとき）
    カメラで車が BLIND_BACK_TIME 秒見えなければ止まる（壁の判定ができないため）"""
    t0 = t_seen = time.time()
    while time.time() - t0 < duration and not time_up():
        c, objs = sense()
        now = time.time()
        if c is not None:
            t_seen = now
            if not in_board(*point_ahead(c, -FRONT_OFFSET)):
                print("  後ろが壁に近いので止まる")
                break
        elif now - t_seen > BLIND_BACK_TIME:
            print("  車が見えないので止まる")
            break
        if stop_fn is not None and stop_fn(c, objs):
            break
        err = None
        if c is not None:
            ang = FACE_LINE_ANGLE if hold_angle is None else hold_angle
            err = wrap180(ang - c["angle"]) * TURN_SIGN
        lf.backward(speed, err, use_line=on_lane)
        time.sleep(LOOP_DT)
    stop()


def back_off(hold_angle=None, on_lane=True):
    """はなした後、BACK_OFF_DIST だけ真っすぐ下がる
    （物体が爪のすぐ前にあるので、このまま旋回すると開いた爪で払いのけてしまうため）"""
    c0, _ = sense()
    if c0 is None:
        back_straight(BACK_OFF_BLIND, hold_angle=hold_angle, on_lane=on_lane)
        return

    def far_enough(c, objs):
        return c is not None and math.hypot(c["x"] - c0["x"], c["y"] - c0["y"]) >= BACK_OFF_DIST

    back_straight(BACK_OFF_TIME, far_enough, hold_angle, on_lane)


def claw_offset(car, obj):
    """物体が爪からどれだけずれているか → (前後[px], 左右[px])
    前後: + ならまだ手前（進む）、− なら行き過ぎ / 左右: + なら車から見て右"""
    a = math.radians(car["angle"])
    dx, dy = obj["x"] - car["x"], obj["y"] - car["y"]
    along = dx * math.cos(a) + dy * math.sin(a)
    side = -dx * math.sin(a) + dy * math.cos(a)
    return along - ARM_LEN - GRAB_GAP, side


def fine_adjust(target, last_obj=None, line=True):
    """止まった後、カメラが落ち着くのを待ってから、ちょい前進／後退／旋回で「しっかりつかめる位置」に合わせる。
    前後のずれ GRAB_TOL 以内・左右のずれ GRAB_SIDE_TOL 以内を GRAB_CONFIRM 回続けて確かめられたら True
    （True のときだけアームを下ろす。走りながらだとカメラの遅れで位置がずれるため、必ず止まって確かめる）
    物体が車の陰で見えないときは、最後に見えた位置 last_obj を使う"""
    ok_count = 0
    for _ in range(FINE_TRIES + GRAB_CONFIRM):
        time.sleep(CONFIRM_WAIT if ok_count else FINE_SETTLE)   # 合っていた直後は短く待って確かめ直す
        car, objs = sense()
        obj = objs.get(target) or last_obj
        if car is None or obj is None:
            print("  車か物体が見えないので、つかめるか確かめられない")
            return False
        last_obj = obj
        rest, side = claw_offset(car, obj)
        if abs(rest) <= GRAB_TOL and abs(side) <= GRAB_SIDE_TOL:
            ok_count += 1
            if ok_count >= GRAB_CONFIRM:
                print(f"  つかめる位置（前後 {rest:+.0f}px, 左右 {side:+.0f}px）")
                return True
            continue
        ok_count = 0
        if abs(side) > GRAB_SIDE_TOL:       # 左右にずれている → 物体の方へ少しだけ旋回
            print(f"  [微調整] 左右に {side:+.0f}px ずれている → 少し旋回")
            spin(side * TURN_SIGN)
            time.sleep(SIDE_PULSE)
            stop()
            continue
        if rest > 0 and not safe_ahead(car):
            print("  前方がラインに近く、これ以上進めない")
            return False
        print(f"  [微調整] 前後に {rest:+.0f}px ずれている → 少し{'前進' if rest > 0 else '後退'}")
        s = MIN_SPEED if rest > 0 else -MIN_SPEED
        drive_lr(s, s)
        time.sleep(FINE_PULSE)
        stop()
    print("  つかめる位置に合わせられなかった")
    return False


def back_dist(d, on_lane=True):
    """向きを保ったまま d[px] 真っすぐ下がる（つかむのをやり直すとき）"""
    c0, _ = sense()
    if c0 is None:
        back_straight(0.3, on_lane=on_lane)
        return

    def far_enough(c, objs):
        return c is not None and math.hypot(c["x"] - c0["x"], c["y"] - c0["y"]) >= d

    back_straight(1.5, far_enough, None if on_lane else c0["angle"], on_lane, RETURN_SPEED)


grab_try = {"n": 0}     # 同じ物体で、つかむのをやり直した回数


def pull_and_release(target, on_lane=True):
    """サーボでつかむ → 中央の白線まで真っすぐ後退して引く（途中で止まったらそこでOK）→ はなす → 少し下がる
    on_lane=True : レーンの上（ラインの方を向いている）→ ラインの方を向いたまま、ラインセンサも使って下がる
    on_lane=False: カメラで斜めに近づいた → つかんだ時の向きのまま下がる（引きながら曲がらないように）"""
    print(f"{target} をつかむ")
    gripper(True)
    print("中央の白線まで引く（真っすぐ後退）")
    st = {"x": None, "y": None, "t": time.time()}
    c0, _ = sense()
    hold = c0["angle"] if (c0 is not None and not on_lane) else None
    # つかんだ時点で白線より後ろなら、白線では止めない（止まるか時間切れまで引く）
    use_line = c0 is None or not at_home_line(c0)
    pull_close = Closing()
    cross = CrossStop()

    def pulled_enough(c, objs):
        if c is None:                       # カメラで車が見えない → センサの横線だけが頼り
            return use_line and cross.hit()
        now = time.time()
        rest = (c["y"] - HOME_LINE_Y) * OPP     # 白線までの残り[px]
        if use_line and rest <= pull_close.lead(rest) + BACK_LINE_STOP:   # 手前で止める（下がりすぎない）
            print("  白線まで引いた")
            return True
        if st["x"] is None or math.hypot(c["x"] - st["x"], c["y"] - st["y"]) > STALL_PX:
            st.update(x=c["x"], y=c["y"], t=now)        # 動いている
        elif now - st["t"] > STALL_TIME:
            print("  途中で止まった → OK")
            return True
        return False

    back_straight(PULL_TIME, pulled_enough, hold, on_lane)
    print("はなす")
    gripper(False)
    back_off(hold, on_lane)
    watch.set_cool(target, time.time() + COOLDOWN)


# ---------------- スタート直後：中央の白線を使う作戦 ----------------
def at_home_line(c):
    """車の中心が中央の白線（HOME_LINE_Y）まで下がったか"""
    return (c["y"] - HOME_LINE_Y) * OPP <= 0


def back_to_line(fix_overshoot=True):
    """中央の白線まで真っすぐ後退する（fix_overshoot=True なら、下がりすぎていたら前進して戻る）"""
    print("中央の白線まで後退")

    back_close = Closing()
    cross = CrossStop()

    def reached(c, objs):
        if c is None:                   # カメラで車が見えない → センサの横線だけが頼り
            return cross.hit()
        rest = (c["y"] - HOME_LINE_Y) * OPP     # 白線までの残り[px]
        # カメラの遅れの分 + BACK_LINE_STOP だけ手前で止める（行き過ぎると前進して戻る分むだになる）
        return rest <= back_close.lead(rest) + BACK_LINE_STOP

    back_straight(BACK_LINE_TIME, reached, speed=RETURN_SPEED)
    if fix_overshoot:
        forward_to_line()


def behind_line(c):
    """車の中心が中央の白線より HOME_TOL 以上 後ろ（自陣の奥側）にいるか"""
    return (c["y"] - HOME_LINE_Y) * OPP < -HOME_TOL


def forward_to_line():
    """白線より後ろにいたら、ラインの方を向いたまま前進して白線に戻る
    （白線に沿って横へライントレースするには、車の中心が白線の上にいる必要がある）"""
    t0 = time.time()
    while not time_up() and time.time() - t0 < BACK_LINE_TIME:
        c, _ = sense()
        if c is None:                   # 一瞬見えないだけなら止まって待つ
            stop()
            time.sleep(LOOP_DT)
            continue
        if not behind_line(c):
            break
        e = face_err(c)
        diff = clamp(KP * (0 if abs(e) < HEAD_DEADBAND else e), MIN_SPEED)
        drive_lr(MIN_SPEED + diff, MIN_SPEED - diff)
        time.sleep(LOOP_DT)
    stop()


class Closing:
    """残りの距離の減り方から近づく速さ[px/秒]を求め、カメラの遅れの間に進む距離（lead）を返す
    → 残りが「止める距離 + lead」になった時点で止めれば、行き過ぎない"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.prev, self.v = None, 0.0

    def lead(self, rest):
        now = time.time()
        if self.prev is None:
            self.prev = (rest, now)
        elif rest != self.prev[0]:              # 新しい位置が届いたときだけ速さを更新
            r0, t0 = self.prev
            dt = now - t0
            if dt > 0.02:
                v = max(0.0, (r0 - rest) / dt)
                self.v = 0.5 * self.v + 0.5 * v
            self.prev = (rest, now)
        return min(LEAD_MAX, self.v * CAM_DELAY)


closing = Closing()


def ramp_speed(rest, lead, base, slow_dist, min_speed):
    """目標までの残り[px]に合わせた速度[%]。遠いうちは base、
    残り slow_dist から近づくほど min_speed までなめらかに落とす"""
    k = min(1.0, max(0.0, (rest - lead) / slow_dist))
    return min_speed + (base - min_speed) * k


def approach_speed(rest, lead, base):
    """y 合わせ（物体へ近づく）の速度[%]。確実に止めたいので早めに・低くまで落とす"""
    return ramp_speed(rest, lead, base, GRAB_SLOW_DIST, APPROACH_MIN_SPEED)


def align_speed(rest, lead):
    """x 合わせ（白線に沿って横へ動く）の速度[%]。アタリをつけるだけなので速いまま寄せる"""
    return ramp_speed(rest, lead, LINE_SPEED, X_SLOW_DIST, X_MIN_SPEED)


def reach_and_pull(target, car, obj, e, line):
    """car_pos_obj へ1ステップ近づく。着いたら つかむ→引く→はなす→白線まで後退 して "done"。
    進めないときは "fail"、進んだら None。line=True ならライントレース、False ならカメラで進む"""
    rest = grab_rest(car, obj, line)
    lead = closing.lead(rest)                   # カメラの遅れの間に進んでしまう距離
    if not line and rest <= GRAB_TOL + lead and abs(e) > GRAB_AIM_DEG:
        turn_step(e)                            # 届く距離だが物体が正面にない → 向き直してからつかむ
        return None
    if rest <= GRAB_TOL + lead or (not safe_ahead(car) and rest <= GRAB_TOL + 20):
        stop()
        closing.reset()
        print(f"  つかむ位置に到着（残り {rest:.0f}px, 早め {lead:.0f}px）→ 位置を微調整")
        if not fine_adjust(target, obj, line):
            grab_try["n"] += 1
            if grab_try["n"] > GRAB_RETRIES:
                print("  しっかりつかめる位置にできないので諦める（アームは下ろさない）")
                return "fail"
            print(f"  アームは下ろさず、少し下がって近づき直す（{grab_try['n']}/{GRAB_RETRIES}）")
            back_dist(GRAB_RETRY_BACK, on_lane=line)
            return None
        grab_try["n"] = 0
        pull_and_release(target, on_lane=line)
        # 途中で止まったときだけ白線まで下がる（はなした物体を押さないよう前進はしない）
        back_to_line(fix_overshoot=False)
        return "done"
    if not safe_ahead(car):
        print("  前方がラインに近く届かない")
        return "fail"
    speed = approach_speed(rest, lead, LINE_APPROACH_SPEED if line else START_SPEED)
    if line:
        # y 合わせ：カメラで向きを直しながら まっすぐ前進（向きがずれていても走りながら直す）
        drive_straight(speed, face_err(car, obj))
    elif abs(e) > TURN_IN_PLACE_DEG:
        turn_step(e)
    else:
        diff = clamp(KP * (0 if abs(e) < HEAD_DEADBAND else e), speed)
        drive_lr(speed + diff, speed - diff)
    return None


def drive_straight(speed, err):
    """カメラで見た向きのずれ err[度] を直しながら まっすぐ前進する（y 合わせ用）。
    ハンドルはカメラが主役。レーンの白線が見えていれば弱く足して横ずれも直す。
    ※ ラインセンサを主役にすると、線を見失った瞬間に曲がってしまい、
      カメラで見ている y がブレて「どこで止まるか」が決まらなくなる。
      そのため y 合わせはカメラ主役、x 合わせ（横移動）はラインセンサ主役にしてある"""
    pos = lf.read()                     # 横線の判定も更新されるので、使わなくても読む
    e = 0 if abs(err) < HEAD_DEADBAND else err
    diff = KP * e
    if pos is not None and not lf.cross and LINE_ASSIST_KP:
        diff += LINE_ASSIST_KP * pos    # レーンから横にずれている分を少しだけ足す
    diff = clamp(diff, speed * STRAIGHT_DIFF_MAX)
    drive_lr(speed + diff, speed - diff)
    lf.n += 1
    if pos is not None:
        lf.n_line += 1
    lf.status = f"カメラ ずれ{err:+.0f}°" + ("" if pos is None else f" / ライン {pos:+.1f}")
    return lf.status


def turn_to(ang, tol=FACE_TOL, checks=1):
    """その場で角度 ang[度]（右=0, 下=+90, 上=-90, 左=180）を向く。向けたら True
    checks > 1 なら、向いた後に止まってカメラが落ち着くのを待ち、まだずれていれば回し直す
    （回っている最中のカメラは遅れるので、止まってから確かめる）"""
    t0 = time.time()
    while time.time() - t0 < TURN_TIMEOUT and not time_up():
        car, _ = sense()
        if car is None:
            stop()
        else:
            e = wrap180(ang - car["angle"]) * TURN_SIGN
            if abs(e) <= tol:
                stop()
                checks -= 1
                if checks <= 0:
                    return True
                time.sleep(FINE_SETTLE)
                continue
            turn_step(e)
        time.sleep(LOOP_DT)
    stop()
    print(f"  {ang}° を向けなかった")
    return False


def center_on_line():
    """分かれ目で曲がった後、ラインセンサの真ん中2つがレーンに乗るまで少しずつ回す
    （カメラの角度は数度ずれることがあるので、最後はセンサで「レーンの真正面」に合わせる）"""
    for _ in range(JUNCTION_LINE_TRIES):
        w = line_read()
        n = sum(w)
        if n == 0 or n >= CROSS_COUNT:      # 線が見えない／横線の上 → センサでは合わせられない
            return
        if w[1] and w[2]:
            return                          # 真ん中に乗った
        pos = sum(k * v for k, v in zip(LINE_WEIGHTS, w)) / n
        spin(pos)                           # 線が右(+)なら右へ回る
        time.sleep(SPIN_PULSE)
        stop()
        time.sleep(0.03)


def track(target, t_lost, hold=None):
    """target を取り出す。見失って LOST_TIME 過ぎた／相手コートに入ったら "lost" を返す
    hold: 見えないときに代わりに使う最後の位置（つかむ直前に車の陰に隠れたとき用）"""
    _, objs = car_receiver.get_location()
    obj = objs.get(target)
    if obj is None:
        if hold is not None:
            return hold, time.time()
        return ("lost" if time.time() - t_lost > LOST_TIME else None), t_lost
    if not our_side(obj["y"], 0):
        return "lost", t_lost
    return obj, time.time()


def hold_if_near(car, last_obj, line):
    """つかむ位置の近く（GRAB_SLOW_DIST 以内）なら、見えなくなっても最後の位置を使い続ける"""
    if car is None or last_obj is None:
        return None
    return last_obj if grab_rest(car, last_obj, line) < GRAB_SLOW_DIST else None


def pick_first(car, objs):
    """最初に引く物体を選ぶ。START_TARGET（名前）→ START_COLOR（色）→ 正面の物体 の順に探す
    ※ 名前・色で選ぶときは車が見えていなくてもよい（車の検出が不安定でも、まず目標を決められるように）"""
    cands = [o for o in objs.values() if o["id"] not in SKIP_NAMES and our_side(o["y"], 0)]
    if START_TARGET:
        return START_TARGET if any(o["id"] == START_TARGET for o in cands) else None

    def near(o):        # 車が見えていれば車に近い順、見えなければ自陣寄り（取りやすい）順
        return aim(car, o["x"], o["y"])[0] if car is not None else (o["y"] - LINE_Y) * OPP

    color = [o for o in cands if o.get("color") == START_COLOR]
    if color:
        return min(color, key=near)["id"]
    if car is not None:
        front = [o for o in cands if abs(aim(car, o["x"], o["y"])[1]) <= FRONT_CONE_DEG]
        if front:
            return min(front, key=near)["id"]
    return None


def go_to(x, y, timeout):
    """点(x, y) へカメラで進む。STAGE_TOL 以内に着いたら True"""
    t0 = last = time.time()
    while not time_up() and time.time() - t0 < timeout:
        car, _ = sense()
        if car is None:
            stop()
            if time.time() - last > 1:
                print("  車が見えないので待つ")
                last = time.time()
            time.sleep(LOOP_DT)
            continue
        d, _ = aim(car, x, y)
        if d <= STAGE_TOL:
            stop()
            return True
        _, _, act = steer_to(car, x, y)
        if time.time() - last > 1:
            print(f"  ({x:.0f},{y:.0f}) へ 残り {d:.0f}px {act}")
            last = time.time()
        time.sleep(LOOP_DT)
    stop()
    return False


def grab_front():
    """1. 最初の物体へ進み、つかむ→引く→はなす→中央の白線まで後退
    START_USE_LINE=True : レーンの付け根（中央の白線の上）までカメラで進み、そこからレーンをライントレース
    START_USE_LINE=False: カメラだけで物体へ進む"""
    want = START_TARGET or START_COLOR
    print(f"最初の物体（{want}）を探す")
    target, t0, last = None, time.time(), 0
    while target is None and time.time() - t0 < START_FIND_TIME and not time_up():
        car, objs = sense()
        target = pick_first(car, objs)
        if target is None and time.time() - last > 1:   # 見つからない理由が分かるように表示
            last = time.time()
            seen = ", ".join(f"{o['id']}({o.get('color')}, y={o['y']})" for o in objs.values()) or "なし"
            print(f"  見えている物体: {seen}  車: {'なし' if car is None else '見えている'}")
        time.sleep(LOOP_DT)
    if target is None:
        print("最初の物体が見つからない → 中央の白線へ")
        back_to_line()
        return

    if START_USE_LINE:
        _, objs = sense()
        obj = objs.get(target)
        if obj is not None:
            lane = lane_of(obj["x"])
            print(f"{target} のレーンの付け根 ({lane:.0f},{HOME_LINE_Y}) へカメラで進む")
            if go_to(lane, HOME_LINE_Y, START_GO_TIME) and align_y(target):
                return
            print("  ライントレースで取れなかった → カメラだけで近づく")

    print(f"{target} へカメラで進む")
    closing.reset()
    grab_try["n"] = 0
    t0 = t_lost = time.time()
    last_obj = None
    while not time_up():
        if time.time() - t0 > START_GO_TIME:
            print("  時間切れ")
            break
        car, _ = sense()
        obj, t_lost = track(target, t_lost, hold_if_near(car, last_obj, False))
        if obj == "lost":
            print(f"  {target} を見失った")
            break
        if car is None or obj is None:
            stop()
            time.sleep(LOOP_DT)
            continue
        last_obj = obj
        _, e = aim(car, obj["x"], obj["y"])
        r = reach_and_pull(target, car, obj, e, line=False)
        if r == "done":
            return
        if r == "fail":
            break
        time.sleep(LOOP_DT)
    stop()
    back_to_line()


def wait_pulled():
    """2. 中央の白線の上で、相手に引かれた物体が出るまで待つ。物体の名前を返す（時間切れなら None）"""
    print("相手に引かれた物体を見張り中")
    turn_to(FACE_LINE_ANGLE)
    last_print = 0
    while not time_up():
        _, objs = sense()
        now = time.time()
        pulled = watch.pulled(objs, now)
        if pulled:
            o = pulled[0]
            print(f"{o['id']} が {watch.loss(o):.0f}px 引かれた → 取り返しに行く")
            return o["id"]
        if now - last_print > WATCH_PRINT:      # 反応しない理由が分かるように、一番動いたブロックを表示
            last_print = now
            if not objs:
                print("  物体のデータが来ていない（board_vision.py を確認）")
            else:
                print(watch.report(objs, now)[0])
        time.sleep(LOOP_DT)
    return None


def align_x(target):
    """3. 中央の白線に沿ってライントレースし、ブロックのレーンの x に合わせる"""
    car, objs = sense()
    obj = objs.get(target)
    if car is None or obj is None:
        return False
    if behind_line(car):        # はなした後に下がった分、白線へ戻る（横を向いたときセンサが白線に乗るように）
        print("  白線まで前進して戻る")
        forward_to_line()
        car, objs = sense()
        obj = objs.get(target)
        if car is None or obj is None:
            return False
    lane = lane_of(obj["x"])
    if abs(lane - car["x"]) <= X_TOL:
        return True
    ang = 0 if lane > car["x"] else 180             # 右へ行くなら 0°、左なら 180°
    sgn = 1 if ang == 0 else -1
    print(f"x 合わせ: x={car['x']:.0f} → レーン x={lane:.0f}")
    # 横へ走る間はラインセンサが線に乗せ続けるので、ざっくり向けば足りる。
    # 向けなくても、走りながらカメラ（cam_err）とラインセンサで直すのでこのまま進む
    if not turn_to(ang, X_TURN_TOL):
        print("  ぴったり向けなかったが、ラインセンサに乗せながら直すのでこのまま進む")
    lf.reset()
    closing.reset()
    t0 = t_lost = time.time()
    last = 0
    while not time_up() and time.time() - t0 < ALIGN_TIME:
        car, _ = sense()
        obj, t_lost = track(target, t_lost)
        if obj == "lost":
            break
        if car is None:
            stop()
            time.sleep(LOOP_DT)
            continue
        if obj is not None:
            lane = lane_of(obj["x"])
        rest = (lane - car["x"]) * sgn                  # レーンまでの残り[px]（− なら行き過ぎ）
        lead = closing.lead(rest)
        if rest <= X_TOL + lead:                        # カメラの遅れの分だけ早めに止める
            stop()
            print(f"  x が合った（早め {lead:.0f}px）/", lf.summary())
            return True
        if not safe_ahead(car):
            print("  前方が壁に近い")
            break
        lf.forward(align_speed(rest, lead), cam_err=wrap180(ang - car["angle"]) * TURN_SIGN)
        if time.time() - last > LINE_PRINT:
            print(f"  [ライン] {lf.status}  残り {rest:.0f}px")
            last = time.time()
        time.sleep(LOOP_DT)
    stop()
    print("  x 合わせ失敗 /", lf.summary())
    return False


def align_y(target):
    """4. ラインの方を向き、レーンをライントレース＋カメラで car_pos_obj まで進む
    → つかむ → 引く → はなす → 中央の白線まで後退"""
    print("y 合わせ: カメラで向きを直しながら、まっすぐ car_pos_obj まで進む")
    # だいたい物体の方を向けたら進み始める。残りのずれは走りながらカメラで直す
    car, objs = sense()
    if not turn_to(aim_angle(car, objs.get(target)), TURN_ROUGH_TOL):
        print("  ぴったり向けなかったが、走りながらカメラで直すのでこのまま進む")
    center_on_line()        # JUNCTION_LINE_TRIES = 0 なら何もしない
    lf.reset()
    closing.reset()
    grab_try["n"] = 0
    t0 = t_lost = time.time()
    last_obj, last = None, 0
    while not time_up() and time.time() - t0 < ALIGN_TIME:
        car, _ = sense()
        obj, t_lost = track(target, t_lost, hold_if_near(car, last_obj, True))
        if obj == "lost":
            break
        if car is None or obj is None:
            stop()
            time.sleep(LOOP_DT)
            continue
        last_obj = obj
        _, e = aim(car, obj["x"], obj["y"])
        line_info = lf.summary()                # つかむ前の時点のライン使用状況
        r = reach_and_pull(target, car, obj, e, line=True)
        if r == "done":
            print("  y 合わせ完了 /", line_info)
            return True
        if r == "fail":
            break
        if time.time() - last > LINE_PRINT:
            print(f"  [前進] {lf.status}  残り {grab_rest(car, obj):.0f}px")
            last = time.time()
        time.sleep(LOOP_DT)
    stop()
    print("  y 合わせ失敗 /", lf.summary())
    return False


def field_vote(car, objs):
    """1フレーム分の「自陣は画像のどちら側か」の判断 → (side, 理由) / 決められなければ (None, 理由)

    手がかりは3つあるが、あてになる順に使う。
      ① 車の向き … スタート時はかならず相手の方を向いている（前進して取りに行くため）
      ② 車の位置 … スタート時はかならず自陣の奥にいる
      ③ 物体の位置 … 物体は自分と相手の間にあるので、物体がある方が相手側
    ①②は「スタート時の置き方」から決まるので確か。①と②が一致すればそれを採る。
    ③は車が物体を追い越した後だと逆になるので、①②で決まらないときだけ使う
    （以前は③を最優先にしていたため、車が前に出ていると判定を外していた）"""
    s = math.sin(math.radians(car["angle"]))
    by_angle = ("top" if s > 0 else "bottom") if abs(s) >= FIELD_ANGLE_MIN else None
    by_pos = None
    if abs(car["y"] - BOARD_H / 2) >= FIELD_MIN_DIST:
        by_pos = "top" if car["y"] < BOARD_H / 2 else "bottom"
    if by_angle is not None and by_angle == by_pos:
        return by_angle, "車は自陣の奥にいて相手の方を向いている"
    if objs:
        ys = sorted(o["y"] for o in objs.values())
        mid = ys[len(ys) // 2]              # 物体の y の真ん中（1個だけ外れていても大丈夫なように）
        if abs(mid - car["y"]) >= FIELD_MIN_DIST:
            return ("top" if mid > car["y"] else "bottom"), "車から見て物体がある方を相手側にした"
    if by_angle is not None:
        return by_angle, "車が向いている方を相手側にした"
    if by_pos is not None:
        return by_pos, "車がいる方を自陣にした"
    return None, "手がかりなし（車が盤の真ん中で真横を向いている）"


def detect_field():
    """「自陣が盤面画像のどちら側に写っているか」を起動時に決める（FIELD = "auto" のとき）。
    フィールドは2種類あり、カメラから見ると盤が 180度 回って写ることがある。
    これを間違えると、y の向きが逆になって物体と真逆へ進んでしまう。
    ※ 確実にしたいなら board_vision 側で向きをそろえて FIELD を "top" に固定する（FIELD の説明を参照）"""
    if FIELD in ("top", "bottom"):
        apply_side(FIELD, "（FIELD で固定）")
        return
    print("自陣の向きを判定中…（車が見えるのを待つ）")
    votes, whys, last_t = [], {}, 0.0
    t0 = time.time()
    while len(votes) < FIELD_SAMPLES and time.time() - t0 < FIELD_FIND_TIME:
        car, objs, recv_t = car_receiver.get_location_t()
        # 同じデータは何回数えても1枚の写真なので、新しく届いた分だけ数える（1フレーム1票）
        if recv_t != last_t and car is not None:
            last_t = recv_t
            side, why = field_vote(car, objs)
            print(f"  車 ({car['x']},{car['y']}) 向き {car['angle']:.0f}° 物体 {len(objs)}個"
                  f" → {side or '判定できない'}（{why}）")
            if side:
                votes.append(side)
                whys[side] = why
        time.sleep(0.03)
    if not votes:
        apply_side(OUR_SIDE_CFG, "（車が見えないので設定のまま。board_vision.py を確認）")
        return
    side = max(("top", "bottom"), key=votes.count)
    apply_side(side, f"（{whys[side]}: {votes.count(side)}/{len(votes)}回）")
    if len(set(votes)) > 1:
        print(f"！！ 判定が割れました {votes}")
        print('   board_vision の「自陣が下に写っている → 180度回す」で向きをそろえて、')
        print('   FIELD = "top" に固定するのが確実です')


def line_start():
    """スタート直後の作戦。正面の物体を引く → 引かれた物体を中央の白線を使って取り返す"""
    grab_front()
    while not time_up():
        target = wait_pulled()
        if target is None:
            return
        if not (align_x(target) and align_y(target)):
            watch.set_cool(target, time.time() + COOLDOWN)     # 失敗したらしばらく狙わない
            back_to_line()
        if not LINE_LOOP:
            return


# ---------------- メイン（状態遷移） ----------------
def main():
    car_receiver.start()
    detect_field()                      # フィールドの向き（180度回って写っていないか）を先に決める
    gripper(False)                      # 最初は開いておく

    if USE_LINE_START:
        start_clock()                   # 動き出した時点から2分を数える
        line_start()

    print("カメラの制御に切り替え（データが来なければ board_vision.py を確認）")
    state, phase, target, lane = "STANDBY", "", None, 0
    standby = clamp_point(STANDBY_X, LINE_Y - OPP * STANDBY_DEPTH)
    if USE_LINE_START:
        c, _ = car_receiver.get_location()
        if c is not None:
            standby = clamp_point(c["x"], c["y"])   # 今いる場所で待つ
    t_lost = time.time()
    last_print = 0

    while True:
        car, objs = sense()
        now = time.time()

        if car is not None:
            start_clock()
        if time_up():
            stop()
            print("競技時間終了。停止します")
            return

        msg = ""

        # ---- 車が見えない／通信が切れた → その場で止まる ----
        if car is None:
            stop()
            msg = "車が見えません（QR・通信を確認）"

        # ---- 待機：引かれたブロックが出るまで待つ ----
        elif state == "STANDBY":
            pulled = watch.pulled(objs, now)
            if pulled:
                o = pulled[0]
                target, lane, t_lost = o["id"], lane_of(o["x"]), now
                state, phase = "APPROACH", "MOVE"
                stop()
                msg = f"{target} が {watch.loss(o):.0f}px 引かれた → レーン x={lane:.0f} から取り返しに行く"
            else:
                dist, _ = aim(car, *standby)
                if dist > STANDBY_TOL:
                    _, _, act = steer_to(car, *standby)
                    msg = f"待機位置へ（残り {dist:.0f}px）{act}"
                else:
                    fe = face_err(car)
                    if abs(fe) > FACE_TOL * 2:
                        turn_step(fe)               # ラインの方を向く
                        msg = "待機：向きを合わせる"
                    else:
                        stop()
                        msg = "待機中（相手が引くのを見張り中）"

        # ---- レーンの手前へ移動 → ラインの方を向く → ライントレースで一直線 ----
        elif state == "APPROACH":
            obj = objs.get(target)
            if obj is None or not our_side(obj["y"], 0):     # ラインを越えたら諦める
                stop()
                if obj is not None or now - t_lost > LOST_TIME:
                    state = "STANDBY"               # 見失った／相手コートに入った → 諦めて待機
                    standby = clamp_point(car["x"], car["y"])
                msg = f"{target} を見失い中"
            else:
                t_lost = now
                dist_b, err_b = aim(car, obj["x"], obj["y"])
                behind = (car["y"] - obj["y"]) * OPP     # − なら車がブロックより自陣側
                # 追い越した／（まだ遠いのに）レーンから外れた → レーンの手前へ移動し直す。
                # 近くまで来ているなら下がり直さず、ライントレースと微調整で寄せる
                if phase != "MOVE" and (behind > 0 or (abs(car["x"] - lane) > LANE_TOL
                                                       and grab_rest(car, obj) > RELANE_MIN_REST)):
                    phase = "MOVE"

                if phase == "MOVE":
                    sx, sy = clamp_point(lane, obj["y"] - OPP * STAGE_DIST)
                    d, _ = aim(car, sx, sy)
                    if d <= STAGE_TOL:
                        stop()
                        phase = "FACE"
                        msg = "レーンの手前に到着"
                    else:
                        _, _, act = steer_to(car, sx, sy)
                        msg = f"レーンの手前へ（残り {d:.0f}px）{act}"

                elif phase == "FACE":
                    fe = face_err(car, obj)         # 物体の方（ほぼラインの方）を向く
                    # ぴったり向くのは待たない。だいたい向けたら進み、残りは走りながら直す
                    if abs(fe) <= TURN_ROUGH_TOL:
                        stop()
                        lf.reset()
                        closing.reset()
                        phase = "LINE"
                        msg = f"だいたい物体の方を向いた（ずれ{fe:+.0f}°）→ 前進開始"
                    else:
                        turn_step(fe)
                        msg = f"物体の方へ回転 ずれ{fe:+.0f}°"

                elif phase == "LINE":
                    rest = grab_rest(car, obj)
                    lead = closing.lead(rest)       # カメラの遅れの分だけ早めに止める
                    if rest <= GRAB_TOL + lead:
                        stop()
                        closing.reset()
                        state = "GRAB"
                        msg = f"car_pos_obj に到着（残り {rest:.0f}px, 早め {lead:.0f}px）"
                    elif not safe_ahead(car):
                        stop()
                        if rest <= GRAB_TOL + 20:
                            state = "GRAB"
                            msg = "前方がラインに近いのでここでつかむ"
                        else:
                            watch.set_cool(target, now + COOLDOWN)
                            state = "STANDBY"
                            standby = clamp_point(car["x"], car["y"])
                            msg = "前方がラインに近く届かない → 諦める"
                    else:
                        speed = approach_speed(rest, lead, LINE_APPROACH_SPEED)
                        # カメラで向きを直しながら まっすぐ前進（y 合わせはカメラが主役）
                        msg = drive_straight(speed, face_err(car, obj))
                msg = f"<{phase}> {target}: 距離 {dist_b:.0f}px  {msg}"

        # ---- つかむ → 引き返す → はなす → その場で待機 ----
        elif state == "GRAB":
            if not fine_adjust(target, objs.get(target)):
                grab_try["n"] += 1
                if grab_try["n"] > GRAB_RETRIES:
                    grab_try["n"] = 0
                    watch.set_cool(target, now + COOLDOWN)
                    state = "STANDBY"
                    standby = clamp_point(car["x"], car["y"])
                    print(f"[GRAB] {target} をしっかりつかめる位置にできない → 諦める（アームは下ろさない）")
                else:
                    back_dist(GRAB_RETRY_BACK)
                    state, phase = "APPROACH", "LINE"
                    lf.reset()
                    print(f"[GRAB] アームは下ろさず、少し下がって近づき直す（{grab_try['n']}/{GRAB_RETRIES}）")
                time.sleep(LOOP_DT)
                continue
            grab_try["n"] = 0
            pull_and_release(target)        # はなした後に少し下がるところまで含む
            c, _ = car_receiver.get_location()
            c = c or car
            standby = clamp_point(c["x"], c["y"])   # 下がった場所で次を待つ（次のレーンへ近い）
            state = "STANDBY"

        if msg and now - last_print > 0.5:
            print(f"[{state}] {msg}")
            last_print = now
        time.sleep(LOOP_DT)


# ---------------- 確認用モード ----------------
def sensor_check():
    """ラインセンサの値を表示するだけ。白線の上で ■ になるか、左右の順番が合っているか確かめる"""
    print("白線の上 = ■ になるか確認。逆なら WHITE_VALUE を変える")
    print("車を右へずらすと、■ が左へ動けば順番OK。逆なら LINE_PINS の順を逆にする")
    while True:
        raw = [s.value() for s in line_sensors]
        w = line_read()
        pos = lf.read()
        p = "なし" if pos is None else f"{pos:+.1f}"
        print("左→右:", " ".join("■" if v else "□" for v in w), f"  生の値 {raw}  ずれ {p}")
        time.sleep(0.2)


def line_test():
    """ライントレースだけを試す（カメラ不要）"""
    print(f"{LINE_TEST_TIME}秒 ライントレースします（速度 {LINE_APPROACH_SPEED}, LINE_KP {LINE_KP}）")
    lf.reset()
    t0 = last = time.time()
    while time.time() - t0 < LINE_TEST_TIME:
        st = lf.forward(LINE_APPROACH_SPEED)
        if time.time() - last > 0.2:
            print(" ", st)
            last = time.time()
        time.sleep(0.02)
    stop()
    print(lf.summary())


def back_test():
    """後退だけを試す（カメラ必要）。レーンの上に、ラインの方を向けて置いてから実行する。
      ・置いたときの向きを保ったまま下がる（曲がる量をそのまま測れるように）
      ・ラインセンサが横線（中央の白線）を見つけたら止まる
    曲がるなら KP_BACK（カメラの向きの補正）/ LINE_BACK_KP（ラインセンサの補正）を調整する。
    LINE_BACK_KP = 0 にして真っすぐ下がるなら、ラインセンサの補正が逆向きに効いている"""
    car_receiver.start()
    time.sleep(1)
    detect_field()
    c0, _ = sense()
    if c0 is None:
        print("車が見えません（board_vision.py・マーカーを確認）")
        return
    hold = c0["angle"]
    cross = CrossStop()
    print(f"向き {hold:+.0f}° を保って下がります（最大 {BACK_LINE_TIME}秒 / 横線を見つけたら止まる）")
    print(f"  KP_BACK={KP_BACK}  LINE_BACK_KP={LINE_BACK_KP}  速度={RETURN_SPEED}%")
    last = {"t": 0.0}

    def reached(c, objs):
        if cross.hit():
            print("  横線（中央の白線）をセンサで見つけた → 止まる")
            return True
        if c is not None and time.time() - last["t"] > LINE_PRINT:
            last["t"] = time.time()
            print(f"  向きのずれ {wrap180(hold - c['angle']):+.0f}°  "
                  f"横へのずれ {c['x'] - c0['x']:+.0f}px  ライン {line_read()}")
        return False

    back_straight(BACK_LINE_TIME, reached, hold_angle=hold, speed=RETURN_SPEED)
    c, _ = sense()
    if c is None:
        print("結果: 車が見えないので測れません")
        return
    print(f"結果: 横へ {c['x'] - c0['x']:+.0f}px ずれ / "
          f"向きが {wrap180(c['angle'] - hold):+.0f}° 変わった / "
          f"下がった距離 {math.hypot(c['x'] - c0['x'], c['y'] - c0['y']):.0f}px")
    # センサが白線を見つけて止まった所で、車の中心が白線からどれだけ奥にいるかを測る
    # （ラインセンサは車体の前側にあるため。HOME_LINE_Y が合っているかの確認にもなる）
    over = (HOME_LINE_Y - c["y"]) * OPP
    print(f"  車の中心の y = {c['y']:.0f} / HOME_LINE_Y = {HOME_LINE_Y}"
          f" → 白線より {over:+.0f}px 奥（+ なら通り過ぎている）")
    if abs(over) > 10:
        print(f"  ※ 本番の後退はカメラ（HOME_LINE_Y）で止めるので、ここが大きくずれているなら")
        print(f"     HOME_LINE_Y を {c['y']:.0f} 寄りに直すか、BACK_LINE_STOP（今 {BACK_LINE_STOP}px）で調整する")


def servo_check():
    """サーボの角度を確かめる。o=はなす(直立) / c=つかむ / 数字=その角度 / q=終了"""
    print(f"範囲 {SERVO_MIN}〜{SERVO_MAX}°  o: はなす({SERVO_OPEN}°)  c: つかむ({SERVO_CLOSE}°)  数字: その角度  q: 終了")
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


def field_check():
    """自陣の向きの判定だけを確かめる（モーターは動かさない）。
    表示された「相手側（前）／自陣側（後ろ）」が実際と合っているか見る"""
    car_receiver.start()
    detect_field()
    print("この向きで合っているか確かめる（違うなら FIELD を \"top\" / \"bottom\" に固定する）。Ctrl+C で終了")
    while True:
        car, objs = sense()
        if car is None:
            print("車が見えません（board_vision.py・マーカーを確認）")
        else:
            print(f"車 ({car['x']},{car['y']}) 向き {car['angle']:.0f}°  "
                  f"ラインの方 {FACE_LINE_ANGLE}°  ずれ {face_err(car):+.0f}°")
            for o in objs.values():
                r = (o["y"] - car["y"]) * OPP       # + なら車より相手側
                print(f"  {o['id']}: ({o['x']},{o['y']}) {'相手側（前）' if r > 0 else '自陣側（後ろ）'} "
                      f"{abs(r):.0f}px  向きのずれ {aim(car, o['x'], o['y'])[1]:+.0f}°")
        time.sleep(0.5)


def watch_check():
    """引かれた判定の確認（モーターは動かさない）。ブロックを手で動かして「★ 狙う」になるか見る"""
    car_receiver.start()
    detect_field()
    print(f"ブロックを相手側へ {PULLED_DIST}px 以上動かすと「★ 狙う」になるはず。Ctrl+C で終了")
    while True:
        _, objs = sense()
        now = time.time()
        print(f"--- {time.strftime('%H:%M:%S')}  見えている物体 {len(objs)} 個")
        for line in watch.report(objs, now):
            print(line)
        time.sleep(0.5)


if __name__ == "__main__":
    import signal
    # kill などで止められたときも finally を通して、モーターとサーボを止める
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    mode = sys.argv[1] if len(sys.argv) > 1 else "auto"
    try:
        {"auto": main, "sensor": sensor_check, "line": line_test, "back": back_test,
         "watch": watch_check, "servo": servo_check, "field": field_check}[mode]()
    except KeyboardInterrupt:
        print("\n中断されました。")
    finally:
        stop()          # どの経路で抜けても必ずモーターを止める
        servo_off()     # サーボも開いて力を抜く（しないと終了後も力が入ったまま）
