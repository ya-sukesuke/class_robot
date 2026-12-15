#!/usr/bin/env python3
"""
servo_test.py - サーボの角度をブラウザのスライダーで調整する

  ラズパイで動かす → 本物のサーボが動く。ノートPC（Mac）のブラウザから操作できる
      python3 servo_test.py
      → 表示された http://<ラズパイのIP>:8001 を Mac のブラウザで開く
  Mac で動かす（robot_hat が無い）→ 画面の腕の絵だけ動く「お試しモード」
      python3 servo_test.py
      → http://localhost:8001 を開く

  画面でできること
    ・スライダー / 数字 / ←→キー で角度を変える（ゆっくり動かす速さも変えられる）
    ・−360〜360° まで選べる。普通のサーボは ±90° まで。270/360度サーボは「サーボの種類」を変えると広く回る
    ・「今の角度を はなす / つかむ にする」か、数字を直接入れて2つの角度を決める → 「はなす⇄つかむ テスト」で確かめる
    ・「動かしてよい範囲」で SERVO_MIN / SERVO_MAX を数字で入れる（テストもこの範囲の中だけで動かす）
    ・決めた角度は main_haku.py に貼る形で表示される（SERVO_OPEN / SERVO_CLOSE）
    ・「力を抜く」でサーボの信号を止める（手で動かせるようになる）

  ※ main_haku.py と同時に動かさない（同じサーボを取り合うため）
"""
import json
import math
import os
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# ===================== 設定 =====================
PORT = 8001
PIN = "P0"              # サーボをつないだピン（画面でも変えられる）
SPEED = 120             # 動かす速さ[度/秒]（画面でも変えられる。0 = 一気に動かす）
LIMIT_MIN, LIMIT_MAX = -90, 90   # 画面で動かせる範囲[度]（−360〜360 まで。腕が何かに当たるなら狭める）
SERVO_RANGE = 180       # サーボが回れる角度の幅[度]（普通のサーボ 180 / 270度サーボ 270 / 360度サーボ 360）
                        # パルス幅 PULSE_MIN〜PULSE_MAX がこの幅に対応する（0° = 真ん中 1500µs）
PULSE_MIN, PULSE_MAX = 500, 2500   # サーボに送るパルス幅の範囲[µs]（これより外は送らない）
ABS_LIMIT = 360         # 画面で選べる角度の最大[度]
# ================================================

HERE = os.path.dirname(os.path.abspath(__file__))
SAVE = os.path.join(HERE, "servo_test.json")       # 決めた角度の保存先

try:                                                # ラズパイ（Robot HAT）なら本物のサーボ
    from robot_hat import Servo
    from robot_hat.utils import reset_mcu
    REAL = True
except ImportError:                                 # Mac など → お試しモード
    REAL = False


def main_haku_value(name, default):
    """main_haku.py に今書いてある値（例: SERVO_OPEN）を読む"""
    try:
        src = open(os.path.join(HERE, "main_haku.py"), encoding="utf-8").read()
        m = re.search(rf"^{name}\s*=\s*(-?\d+(?:\.\d+)?)", src, re.M)
        return float(m.group(1)) if m else default
    except OSError:
        return default


def main_haku_limits(default):
    """main_haku.py の SERVO_MIN, SERVO_MAX = a, b を読む"""
    try:
        src = open(os.path.join(HERE, "main_haku.py"), encoding="utf-8").read()
        m = re.search(r"^SERVO_MIN,\s*SERVO_MAX\s*=\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)", src, re.M)
        return (float(m.group(1)), float(m.group(2))) if m else default
    except OSError:
        return default


_smin, _smax = main_haku_limits((0, 90))
SAVE_KEYS = ("pin", "speed", "open", "close", "min", "max", "range", "smin", "smax")
state = {
    "smin": _smin, "smax": _smax,     # main_haku の SERVO_MIN, SERVO_MAX（はなす⇄つかむ テストもこの中だけで動かす）
    "save_err": "",         # 保存できなかったときの理由（画面に出す）
    "pin": PIN, "speed": SPEED, "min": LIMIT_MIN, "max": LIMIT_MAX, "range": SERVO_RANGE,
    "open": main_haku_value("SERVO_OPEN", 0), "close": main_haku_value("SERVO_CLOSE", 90),
    "target": None, "angle": None, "on": False, "real": REAL, "busy": "",
    "resend": True,         # True なら、今の角度をもう一度サーボに送る（起動時・ピンを変えたとき）
    "released": False,      # 力を抜いた → 次に角度を変えるまで信号を出さない
}
if os.path.exists(SAVE):
    try:
        state.update({k: v for k, v in json.load(open(SAVE)).items() if k in SAVE_KEYS})
    except (OSError, ValueError):
        pass
state["target"] = state["angle"] = state["open"]   # 最初は「はなす」の角度から
lock = threading.Lock()
servo = None


def save():
    """決めた値を servo_test.json に保存する。保存できなければ理由を画面に出す
    （前に sudo で起動したことがあると、ファイルが root のものになって書き込めないことがある）"""
    try:
        with open(SAVE, "w") as f:
            json.dump({k: state[k] for k in SAVE_KEYS}, f, indent=1)
        state["save_err"] = ""
    except OSError as e:
        state["save_err"] = f"{SAVE} に保存できません（{e}）。sudo rm {SAVE} で消してから起動し直す"
        print(state["save_err"])


def open_servo(pin):
    """サーボを用意する（ピンを変えたときも呼ぶ）"""
    global servo
    if not REAL:
        return
    release()
    servo = Servo(pin)


def write(a):
    """サーボに角度を送る。Robot HAT の servo.angle() は ±90° までしか受け付けないので、
    角度 → パルス幅[µs] に自分で直して送る（360度サーボなどの広い範囲も動かせるように）"""
    if REAL and servo is not None:
        # pulse_width_percent() だと一部の角度で動かないことがあったので、
        # 動作が確かめられている servo.angle() で送る（angle は −90〜90° → 500〜2500µs なので、µs を角度に直して渡す）
        servo.angle((pulse_us(a) - 1500) / 1000 * 90)
    state["on"] = True


def release():
    """信号を止めて力を抜く（PWM はロボットHAT が出し続けるので、止めないと力が入ったまま）"""
    if REAL and servo is not None:
        try:
            servo.pulse_width_percent(0)
        except Exception as e:
            print("力を抜けませんでした:", e)
    state["on"] = False


def mover():
    """目標の角度へ SPEED[度/秒] で少しずつ動かす（一気に動かすと腕が暴れる・電源が落ちることがあるため）"""
    last = time.time()
    while True:
        time.sleep(0.02)
        now, dt = time.time(), time.time() - last
        last = now
        with lock:
            t, a, sp = state["target"], state["angle"], state["speed"]
            if t is None or state["released"] or (a == t and not state["resend"]):
                continue
            state["resend"] = False
            if sp <= 0:
                a = t
            else:
                step = sp * dt
                a = t if abs(t - a) <= step else a + math.copysign(step, t - a)
            state["angle"] = round(a, 1)
            try:
                write(state["angle"])
            except Exception as e:                  # 一度失敗しても止めずに、次の周期でもう一度送る
                print("サーボを動かせませんでした（もう一度送ります）:", e)
                state["resend"] = True


def go(a, lo=None, hi=None):
    """目標の角度を a にする（lo〜hi に収める。省略なら画面の「範囲」）"""
    with lock:
        lo = state["min"] if lo is None else lo
        hi = state["max"] if hi is None else hi
        state["target"] = max(lo, min(hi, float(a)))
        if state["released"]:               # 力を抜いていた → もう一度信号を出す
            state["released"], state["resend"] = False, True


def wait_reach(timeout=5):
    t0 = time.time()
    while time.time() - t0 < timeout and state["angle"] != state["target"]:
        time.sleep(0.02)


def toggle_test(times=3, pause=0.6):
    """はなす ⇄ つかむ を数回くり返す（main_haku の gripper と同じ動き）"""
    state["busy"] = "はなす⇄つかむ テスト中"
    try:
        for _ in range(times):
            for a in (state["close"], state["open"]):
                go(a, state["smin"], state["smax"])     # main_haku と同じく SERVO_MIN〜SERVO_MAX に収める
                wait_reach()
                time.sleep(pause)
    finally:
        state["busy"] = ""


def raw_us(a):
    """角度 → パルス幅[µs]（範囲で切る前）。SERVO_RANGE=180 なら −90°=500µs, 0°=1500µs, +90°=2500µs"""
    mid, half = (PULSE_MIN + PULSE_MAX) / 2, (PULSE_MAX - PULSE_MIN) / 2
    return mid + a / (state["range"] / 2) * half


def pulse_us(a):
    """角度 → サーボに送るパルス幅[µs]（PULSE_MIN〜PULSE_MAX に収める）"""
    return round(max(PULSE_MIN, min(PULSE_MAX, raw_us(a))))


def reachable(a):
    """その角度がサーボの回れる範囲の中か"""
    return PULSE_MIN <= round(raw_us(a)) <= PULSE_MAX


def local_ip():
    """この機械の LAN の IP（どこにも送信しない）"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


PAGE = r"""<!doctype html><html lang=ja><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Servo Test</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--fg:#1d2330;--sub:#6b7385;--line:#e3e6ec;--accent:#2f6fed;--ok:#1f9d55;--ng:#d64545;
  --warn:#c98a00;--chip:#eef1f6;--open:#1f9d55;--close:#d64545}
@media (prefers-color-scheme:dark){:root{--bg:#14161b;--card:#1d2027;--fg:#e7e9ee;--sub:#9198a8;--line:#2d313b;
  --accent:#5b8cff;--chip:#272b34}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,-apple-system,"Hiragino Sans",sans-serif}
header{display:flex;align-items:center;gap:12px;flex-wrap:wrap;padding:12px 20px;background:var(--card);border-bottom:1px solid var(--line)}
header h1{font-size:17px;margin:0}
.pill{display:inline-flex;align-items:center;gap:6px;padding:3px 10px;border-radius:999px;background:var(--chip);font-size:12.5px;color:var(--sub)}
.pill b{color:var(--fg)}
.dot{width:8px;height:8px;border-radius:50%;background:var(--sub)} .dot.ok{background:var(--ok)} .dot.warn{background:var(--warn)}
.pills{display:flex;gap:8px;margin-left:auto;flex-wrap:wrap}
main{display:grid;grid-template-columns:minmax(0,1fr) minmax(280px,360px);gap:16px;padding:16px 20px;max-width:1100px;margin:0 auto}
@media (max-width:800px){main{grid-template-columns:1fr;padding:12px}}
.col{display:flex;flex-direction:column;gap:16px;min-width:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px}
.card h2{font-size:14px;margin:0 0 10px}
.big{display:flex;align-items:baseline;gap:10px;flex-wrap:wrap}
.big .v{font-size:44px;font-weight:700;font-variant-numeric:tabular-nums}
.big .u{color:var(--sub)}
input[type=range]{width:100%;accent-color:var(--accent)}
.ticks{display:flex;justify-content:space-between;color:var(--sub);font-size:11.5px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
button{font:inherit;border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:8px;padding:6px 12px;cursor:pointer}
button:hover{border-color:var(--sub)}
button.open{border-color:var(--open);color:var(--open);font-weight:600}
button.close{border-color:var(--close);color:var(--close);font-weight:600}
button.primary{background:var(--accent);border-color:var(--accent);color:#fff;font-weight:600}
input[type=number],select{font:inherit;padding:5px 8px;border:1px solid var(--line);border-radius:8px;background:var(--bg);color:var(--fg);width:84px}
.hint{color:var(--sub);font-size:12.5px;margin:6px 0 0}
.presets{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.preset{border:1px solid var(--line);border-radius:10px;padding:10px}
.preset .n{font-size:12px;color:var(--sub)} .preset .a{font-size:24px;font-weight:700}
.preset.o .a{color:var(--open)} .preset.c .a{color:var(--close)}
.preset button{width:100%;margin-top:6px}
.preset input.a{width:100%;font-size:22px;font-weight:700;padding:2px 8px}
.preset.o input.a{color:var(--open)} .preset.c input.a{color:var(--close)}
pre{background:var(--bg);padding:10px;border-radius:8px;margin:0;font-size:13px}
svg{width:100%;height:auto;display:block}
.banner{padding:8px 12px;border-radius:8px;background:var(--chip);font-size:13px;border-left:4px solid var(--warn)}
</style>
<header>
  <h1>Servo Test</h1>
  <div class=pills>
    <span class=pill><span class=dot id=d_mode></span><b id=mode>-</b></span>
    <span class=pill>ピン <b id=p_pin>-</b></span>
    <span class=pill><span class=dot id=d_on></span><b id=p_on>-</b></span>
  </div>
</header>
<main>
<div class=col>
  <section class=card>
    <div id=sim class=banner hidden>お試しモード：robot_hat が無いので、絵だけ動きます。本物を動かすにはラズパイで servo_test.py を起動してください。</div>
    <div class=big><span class=v id=ang>-</span><span class=u>°</span>
      <span class=u id=us></span><span class=u id=busy></span></div>
    <div id=over class=banner hidden></div>
    <div id=serr class=banner hidden></div>
    <input type=range id=sl min=-90 max=90 step=1>
    <div class=ticks><span id=tmin>-90°</span><span>0°</span><span id=tmax>90°</span></div>
    <div class=row style="margin-top:10px">
      <button data-d=-10>−10</button><button data-d=-5>−5</button><button data-d=-1>−1</button>
      <input type=number id=num step=1>
      <button data-d=1>+1</button><button data-d=5>+5</button><button data-d=10>+10</button>
    </div>
    <p class=hint>←→ キーで 1°、Shift+←→ で 5° 動きます。</p>
  </section>
  <section class=card>
    <h2>腕の向き（イメージ）</h2>
    <svg viewBox="0 0 300 200" aria-label="サーボの角度">
      <line x1=150 y1=150 x2=150 y2=40 stroke="currentColor" stroke-opacity=".15" stroke-width=2 stroke-dasharray="4 4"/>
      <g id=arcs></g>
      <circle cx=150 cy=150 r=12 fill="currentColor" fill-opacity=".2"/>
      <line id=arm x1=150 y1=150 x2=150 y2=50 stroke="#2f6fed" stroke-width=10 stroke-linecap=round/>
      <circle cx=150 cy=150 r=5 fill="#fff"/>
      <text x=150 y=190 text-anchor=middle font-size=12 fill="currentColor" fill-opacity=".6">0° = 真上 / ＋ は時計回り（イメージ）</text>
    </svg>
  </section>
</div>
<div class=col>
  <section class=card>
    <h2>はなす / つかむ の角度を決める</h2>
    <div class=presets>
      <div class="preset o"><div class=n>はなす（SERVO_OPEN）</div><input type=number class=a id=v_open step=1 min=-360 max=360 title="数字を入れて Enter">
        <button class=open onclick="go(S.open)">この角度へ</button>
        <button onclick="setp('open')">今の角度にする</button></div>
      <div class="preset c"><div class=n>つかむ（SERVO_CLOSE）</div><input type=number class=a id=v_close step=1 min=-360 max=360 title="数字を入れて Enter">
        <button class=close onclick="go(S.close)">この角度へ</button>
        <button onclick="setp('close')">今の角度にする</button></div>
    </div>
    <div class=row style="margin-top:10px">動かしてよい範囲（SERVO_MIN〜SERVO_MAX）
      <input type=number id=smn step=1 min=-360 max=360> 〜 <input type=number id=smx step=1 min=-360 max=360> °</div>
    <div class=row style="margin-top:6px"><button onclick="fitS()">はなす〜つかむ に合わせる</button></div>
    <p class=hint id=pres></p>
    <p class=hint id=sres></p>
    <p class=hint>数字を入れたら Enter か、欄の外をクリックで反映。テストも main_haku も、この範囲の外へは回さない</p>
    <div class=row style="margin-top:10px">
      <button class=primary onclick="fetch('/toggle')">はなす⇄つかむ テスト（3回）</button>
    </div>
    <p class=hint>決まったら下を main_haku.py の同じ行と置きかえる</p>
    <pre id=code></pre>
    <div class=row style="margin-top:8px"><button onclick="copyCode()">コピー</button><span class=hint id=copied></span></div>
  </section>
  <section class=card>
    <h2>設定</h2>
    <div class=row style="justify-content:space-between"><span>動かす速さ</span><b id=spv></b></div>
    <input type=range id=sp min=0 max=360 step=10>
    <p class=hint>0 = 一気に動かす。腕が暴れる・ラズパイが落ちるなら遅くする</p>
    <div class=row style="margin-top:10px">サーボの種類 <select id=rng style="width:auto">
      <option value=180>普通のサーボ（180°）</option><option value=270>270度サーボ</option><option value=360>360度サーボ</option>
    </select></div>
    <p class=hint>サーボが回れる幅。500〜2500µs をこの角度に割り当てる（0° = 真ん中）</p>
    <div class=row style="margin-top:10px">ピン <select id=pin></select></div>
    <div class=row style="margin-top:10px">範囲 <input type=number id=mn step=1 min=-360 max=360> 〜 <input type=number id=mx step=1 min=-360 max=360> °</div>
    <div class=row style="margin-top:6px">
      <button onclick="lim(-90,90)">±90</button><button onclick="lim(-180,180)">±180</button><button onclick="lim(-360,360)">±360</button>
    </div>
    <p class=hint>腕が何かに当たる角度まで行かないように狭める</p>
    <div class=row style="margin-top:10px"><button onclick="fetch('/release')">力を抜く</button></div>
    <p class=hint>信号を止めて、手で動かせるようにする（もう一度角度を変えると力が入る）</p>
  </section>
</div>
</main>
<script>
const $ = id => document.getElementById(id);
let S = {}, dragging = false;
for (let i = 0; i <= 11; i++) $('pin').insertAdjacentHTML('beforeend', `<option>P${i}</option>`);
function go(a) { a = Math.max(S.min, Math.min(S.max, Math.round(a))); $('sl').value = a; $('num').value = a; fetch('/set?a=' + a); }
function setp(k, a = S.angle) {    // はなす / つかむ の角度を a にする（省略なら今の角度）
  if (a === '') { $('pres').textContent = '数字を入れてください'; return; }
  fetch(`/preset?k=${k}&a=${a}`).then(r => r.text())
    .then(t => { $('pres').textContent = t; poll(); })
    .catch(e => { $('pres').textContent = 'ラズパイに届きませんでした: ' + e; });
}
$('v_open').onchange = () => setp('open', $('v_open').value);
$('v_close').onchange = () => setp('close', $('v_close').value);
$('v_open').onkeydown = $('v_close').onkeydown = e => { if (e.key == 'Enter') e.target.blur(); };
function copyCode() { navigator.clipboard.writeText($('code').textContent).then(() => { $('copied').textContent = 'コピーしました'; }); }
$('sl').oninput = () => { dragging = true; go(+$('sl').value); };
$('sl').onchange = () => { dragging = false; };
$('num').onchange = () => go(+$('num').value);
document.querySelectorAll('[data-d]').forEach(b => b.onclick = () => go((S.target ?? 0) + +b.dataset.d));
document.addEventListener('keydown', e => {
  if (e.target.tagName == 'INPUT' && e.target.type == 'number') return;
  const d = e.key == 'ArrowRight' ? 1 : e.key == 'ArrowLeft' ? -1 : 0;
  if (d) { e.preventDefault(); go((S.target ?? 0) + d * (e.shiftKey ? 5 : 1)); }
});
$('sp').oninput = () => { $('spv').textContent = $('sp').value + ' °/秒'; fetch('/speed?v=' + $('sp').value); };
function lim(a, b) { fetch(`/limits?min=${a}&max=${b}`).then(poll); }
$('rng').onchange = () => fetch('/range?v=' + $('rng').value).then(poll);
$('pin').onchange = () => fetch('/pin?p=' + $('pin').value).then(poll);
function setS(lo, hi) {
  if (lo === '' || hi === '') { $('sres').textContent = '数字を入れてください'; return; }
  fetch(`/slimits?min=${lo}&max=${hi}`).then(r => r.text())
    .then(t => { $('sres').textContent = t; poll(); })
    .catch(e => { $('sres').textContent = 'ラズパイに届きませんでした: ' + e; });
}
$('smn').onchange = $('smx').onchange = () => setS($('smn').value, $('smx').value);
$('smn').onkeydown = $('smx').onkeydown = e => { if (e.key == 'Enter') e.target.blur(); };
function fitS() { setS(S.open, S.close); }
$('mn').onchange = $('mx').onchange = () => fetch(`/limits?min=${$('mn').value}&max=${$('mx').value}`).then(poll);
function arc(a, color) {   // 角度 a の位置に印
  const x = 150 + 108 * Math.sin(a * Math.PI / 180), y = 150 - 108 * Math.cos(a * Math.PI / 180);
  return `<circle cx=${x} cy=${y} r=6 fill="${color}"/>`;
}
function poll() {
  return fetch('/state').then(r => r.json()).then(s => {
    S = s;
    $('ang').textContent = s.angle.toFixed(0);
    $('us').textContent = `${s.us} µs`;
    $('busy').textContent = s.busy ? '・' + s.busy : '';
    $('mode').textContent = s.real ? '本物のサーボ' : 'お試しモード'; $('d_mode').className = 'dot ' + (s.real ? 'ok' : 'warn');
    $('sim').hidden = s.real;
    $('p_pin').textContent = s.pin;
    $('p_on').textContent = s.on ? '力が入っている' : '力を抜いている'; $('d_on').className = 'dot ' + (s.on ? 'ok' : '');
    $('sl').min = s.min; $('sl').max = s.max; $('tmin').textContent = s.min + '°'; $('tmax').textContent = s.max + '°';
    if (!dragging && document.activeElement != $('num')) { $('sl').value = s.target; $('num').value = s.target; }
    if (document.activeElement != $('sp')) { $('sp').value = s.speed; $('spv').textContent = s.speed + ' °/秒'; }
    if (document.activeElement != $('mn')) $('mn').value = s.min;
    if (document.activeElement != $('mx')) $('mx').value = s.max;
    $('serr').hidden = !s.save_err; $('serr').textContent = s.save_err || '';
    if (document.activeElement != $('smn')) $('smn').value = s.smin;
    if (document.activeElement != $('smx')) $('smx').value = s.smax;
    $('pin').value = s.pin;
    if (document.activeElement != $('rng')) $('rng').value = String(s.range);
    $('over').hidden = s.reach;
    $('over').textContent = `この角度は今のサーボ（±${s.reach_deg}°）では回れません。${s.us} µs で止まっています。` +
      '270/360度サーボなら「設定 → サーボの種類」を変える';
    if (document.activeElement != $('v_open')) $('v_open').value = s.open;
    if (document.activeElement != $('v_close')) $('v_close').value = s.close;
    $('code').textContent = `SERVO_PIN = "${s.pin}"\nSERVO_RANGE = ${s.range}\nSERVO_MIN, SERVO_MAX = ${s.smin}, ${s.smax}\nSERVO_OPEN = ${s.open}\nSERVO_CLOSE = ${s.close}`;
    const r = s.angle * Math.PI / 180;
    $('arm').setAttribute('x2', 150 + 100 * Math.sin(r)); $('arm').setAttribute('y2', 150 - 100 * Math.cos(r));
    $('arcs').innerHTML = arc(s.open, '#1f9d55') + arc(s.close, '#d64545');
  }).catch(() => {});
}
setInterval(poll, 150); poll();
</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, body, ctype="text/plain; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        p = u.path
        try:
            if p == "/":
                return self.reply(PAGE, "text/html; charset=utf-8")
            if p == "/state":
                with lock:
                    s = dict(state)
                s["us"] = pulse_us(s["angle"])
                s["reach"] = reachable(s["angle"])
                s["reach_deg"] = _num(state["range"] / 2)
                s["open"], s["close"] = _num(s["open"]), _num(s["close"])
                s["smin"], s["smax"] = _num(s["smin"]), _num(s["smax"])
                return self.reply(json.dumps(s), "application/json")
            if p == "/set":
                go(q["a"])
            elif p == "/slimits":
                lo, hi = sorted((max(-ABS_LIMIT, float(q["min"])), min(ABS_LIMIT, float(q["max"]))))
                state["smin"], state["smax"] = _num(lo), _num(hi)
                save()
                print(f"SERVO_MIN, SERVO_MAX = {state['smin']}, {state['smax']}")
                return self.reply(f"SERVO_MIN〜SERVO_MAX を {state['smin']}〜{state['smax']}° にしました")
            elif p == "/speed":
                state["speed"] = max(0, float(q["v"]))
                save()
            elif p == "/preset":
                if q["k"] not in ("open", "close"):
                    raise KeyError(q["k"])
                state[q["k"]] = _num(max(-ABS_LIMIT, min(ABS_LIMIT, float(q["a"]))))
                save()
                msg = f"{'はなす（SERVO_OPEN）' if q['k'] == 'open' else 'つかむ（SERVO_CLOSE）'} を {state[q['k']]}° にしました"
                print(msg)
                return self.reply(msg)
            elif p == "/toggle":
                if not state["busy"]:
                    threading.Thread(target=toggle_test, daemon=True).start()
            elif p == "/release":
                with lock:
                    release()
                    state["target"], state["released"] = state["angle"], True
            elif p == "/pin":
                with lock:
                    state["pin"] = q["p"]
                    open_servo(state["pin"])
                    state["released"], state["resend"] = False, True   # 新しいピンに今の角度を送り直す
                save()
            elif p == "/range":
                with lock:
                    state["range"] = max(10, min(720, float(q["v"])))
                    state["resend"] = True                      # 同じ角度でもパルス幅が変わるので送り直す
                save()
            elif p == "/limits":
                lo, hi = sorted((max(-ABS_LIMIT, float(q["min"])), min(ABS_LIMIT, float(q["max"]))))
                state["min"], state["max"] = _num(lo), _num(hi)
                go(state["target"])                             # 範囲の外にいたら中へ戻す
                save()
        except (KeyError, ValueError) as e:
            return self.reply(f"error: {e}")
        self.reply("ok")


def _num(v):
    """10.0 → 10（表示とコードを見やすく）"""
    return int(v) if float(v).is_integer() else round(float(v), 1)


if __name__ == "__main__":
    if REAL:
        reset_mcu()
        time.sleep(0.2)
        open_servo(state["pin"])
    threading.Thread(target=mover, daemon=True).start()
    host = "0.0.0.0" if REAL else "127.0.0.1"           # ラズパイなら Mac から開けるように
    url = f"http://{local_ip()}:{PORT}" if REAL else f"http://localhost:{PORT}"
    print(("本物のサーボ" if REAL else "お試しモード（robot_hat が無いので絵だけ動く）") + f"  ピン {state['pin']}")
    print(f"ブラウザで {url} を開いてください（Ctrl+C で終了）")
    try:
        ThreadingHTTPServer((host, PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with lock:
            state["target"] = None
            release()
        print("サーボの力を抜いて終了しました")
