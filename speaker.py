#!/usr/bin/env python3
"""
speaker.py - Robot HAT のスピーカーで音を鳴らす（ラズパイで実行）

  音のファイルは sounds フォルダに入れるだけで使える。名前は「拡張子を除いたファイル名」
    例: sounds/goal.mp3 → speaker.play("goal")
  形式は何でもOK（wav / mp3 / ogg / m4a / flac / aac …）。そのまま鳴らせない形式は
  ffmpeg で wav に変換して鳴らす（変換したものは sounds/.cache に残るので2回目からは速い）
  別の名前を付けたいときだけ、下の SOUNDS に「名前: ファイル」で書く

ほかのプログラムからの使い方:
    import speaker
    speaker.play("start")              # 鳴らしてすぐ戻る（ロボットは止まらない）
    speaker.play("start", wait=True)   # 鳴り終わるまで待つ
    speaker.play("bgm", loop=True)     # くり返し鳴らす（BGM）
    speaker.play("sounds/xxx.wav")     # SOUNDS に書いていないファイルも直接鳴らせる
    speaker.say("ready")               # 文字を読み上げる（英語）
    speaker.stop()                     # 全部止める
    speaker.set_volume(60)             # 音量[0〜100]

単体で動かす:
    python3 speaker.py test            テスト音（ピッ）を鳴らす（音声ファイル不要。まずこれで確認！）
    python3 speaker.py list            使える音の一覧（sounds フォルダの中身＋SOUNDS）
    python3 speaker.py start           SOUNDS の "start" を鳴らす
    python3 speaker.py sounds/a.wav    ファイルを直接鳴らす
    python3 speaker.py say hello       読み上げ
    python3 speaker.py prepare         変換が必要な音（m4a など）を先に全部変換しておく
    python3 speaker.py ... -v 50       音量を指定して鳴らす

  ※ 音が出ないとき（公式: https://docs.sunfounder.com/projects/robot-hat-v4/ja/latest/install_i2s_for_speaker.html）
    - スピーカーの設定（最初に1回必要）:  sudo robot_hat speaker setup  → 再起動
        （robot_hat コマンドが無い古い版は  cd ~/robot-hat && sudo bash i2samp.sh  → 再起動。鳴らなければ数回やる）
    - 公式のテスト音:  robot_hat speaker test     原因の診断:  robot_hat doctor  （直す: robot_hat doctor --fix）
    - sudo を付けて動かす（公式も推奨）:  sudo python3 speaker.py test
"""
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import wave

# ===================== 設定 =====================
SOUND_DIR = "sounds"        # 音のファイルを入れるフォルダ（中のファイルは全部、ファイル名で鳴らせる）
SOUNDS = {                  # 別の名前を付けたいときだけ書く  名前: ファイル
    # "start": "sounds/kaishi.mp3",
    # "bgm":   "sounds/theme_song.m4a",
}
VOLUME = 80                 # 最初の音量[0〜100]
TTS_LANG = "en-US"          # 読み上げの言語（pico2wave は日本語非対応。日本語は録音したファイルを使う）
# ================================================

HERE = os.path.dirname(os.path.abspath(__file__))
_volume = VOLUME
_lock = threading.Lock()
_procs = []                 # pygame が使えないときに鳴らしているコマンド
_ready = False
_pg = None                  # pygame（使えなければ None）


def _enable_speaker():
    """Robot HAT のスピーカーのスイッチ（GPIO20）を入れる。入れないと音が出ない"""
    try:
        from robot_hat.utils import enable_speaker
        enable_speaker()
        return
    except Exception:
        pass
    for cmd in (["pinctrl", "set", "20", "op", "dh"], ["raspi-gpio", "set", "20", "op", "dh"]):
        if shutil.which(cmd[0]):
            subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
    print("[speaker] スピーカーのスイッチを入れられませんでした（robot_hat が無い？）")


def _init():
    """最初に鳴らすときに1回だけ準備する"""
    global _ready, _pg
    if _ready:
        return
    _ready = True
    _enable_speaker()
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    try:
        import pygame
    except Exception as e:
        print(f"[speaker] pygame が無いので aplay / mpg123 で鳴らします（{e}）")
        _pg = None
        return
    # Robot HAT のスピーカー（I2S）はステレオ・16bit で開かないと
    # 「Couldn't open audio device: Unknown error 524」になることがあるので、形式を指定する。
    # それでも開けなければ、音の出口（SDL のドライバ）を変えて試す
    errors = []
    for drv in (None, "pulseaudio", "pipewire", "alsa"):
        if drv is not None:
            os.environ["SDL_AUDIODRIVER"] = drv
        try:
            pygame.mixer.quit()
            pygame.mixer.init(frequency=44100, size=-16, channels=2, buffer=2048)
            _pg = pygame
            if drv is not None:
                print(f"[speaker] 音の出口: {drv}")
            return
        except Exception as e:
            errors.append(f"{drv or '標準'}: {e}")
    os.environ.pop("SDL_AUDIODRIVER", None)
    print("[speaker] pygame でスピーカーを開けないので aplay / mpg123 で鳴らします")
    for e in errors:
        print("   ", e)
    print("    → sudo robot_hat speaker setup を実行して再起動、または robot_hat doctor で原因を調べる")
    _pg = None


AUDIO_EXT = (".wav", ".mp3", ".ogg", ".m4a", ".aac", ".flac", ".wma", ".opus", ".webm", ".mp4", ".aiff", ".aif")
PLAIN_EXT = (".wav", ".ogg", ".mp3")       # 変換しなくても鳴らせる形式


def _abs(f):
    return f if os.path.isabs(f) else os.path.join(HERE, f)


def sounds():
    """使える音の一覧 {名前: 絶対パス}（sounds フォルダの中身 ＋ SOUNDS）"""
    res = {}
    d = _abs(SOUND_DIR)
    if os.path.isdir(d):
        for fn in sorted(os.listdir(d)):
            base, ext = os.path.splitext(fn)
            if ext.lower() in AUDIO_EXT and not fn.startswith("."):
                res.setdefault(base, os.path.join(d, fn))
    for k, f in SOUNDS.items():
        res[k] = _abs(f)
    return res


def _path(name):
    """名前（ファイル名 / SOUNDS のキー）またはファイルのパス → 絶対パス（見つからなければ None）"""
    found = sounds()
    if name in found:
        return found[name]
    for f in (_abs(name), os.path.join(_abs(SOUND_DIR), name)):
        if os.path.exists(f):
            return f
    low = {k.lower(): v for k, v in found.items()}       # 大文字・小文字の違いは許す
    return low.get(name.lower())


def _playable(f):
    """そのまま鳴らせない形式（m4a など）は ffmpeg で wav に変換したものを返す"""
    if f.lower().endswith(PLAIN_EXT):
        return f
    cache = os.path.join(_abs(SOUND_DIR), ".cache")
    out = os.path.join(cache, os.path.splitext(os.path.basename(f))[0] + ".wav")
    if os.path.exists(out) and os.path.getmtime(out) >= os.path.getmtime(f):
        return out
    if not shutil.which("ffmpeg"):
        print(f"[speaker] {os.path.basename(f)} を鳴らすには ffmpeg が必要です（sudo apt install ffmpeg）"
              "。または mp3 / wav に変換したファイルを入れてください")
        return None
    os.makedirs(cache, exist_ok=True)
    print(f"[speaker] {os.path.basename(f)} を wav に変換しています…")
    r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", f, "-ar", "44100", "-ac", "2", out],
                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    if r.returncode != 0:
        print(f"[speaker] 変換に失敗: {f}\n{r.stderr.decode(errors='ignore')}")
        return None
    return out


def prepare():
    """全部の音を先に変換しておく（競技中に変換で待たないように、起動時に呼ぶとよい）"""
    for f in sounds().values():
        _playable(f)


def set_volume(v):
    """音量[0〜100]。次に鳴らす音から（BGM は今鳴っているものにも）効く"""
    global _volume
    _volume = max(0, min(100, int(v)))
    if _pg is not None:
        _pg.mixer.music.set_volume(_volume / 100)


def play(name, wait=False, loop=False):
    """音を鳴らす。name は SOUNDS の名前かファイルのパス
    wait=True : 鳴り終わるまで待つ
    loop=True : 止めるまでくり返す（BGM 用。1つだけ鳴らせる）
    戻り値: 鳴らせたら True（ファイルが無いなどは False。ロボットの動きは止めない）"""
    _init()
    f = _path(name)
    if f is None:
        print(f"[speaker] 「{name}」という音がありません（python3 speaker.py list で一覧）")
        return False
    f = _playable(f)
    if f is None:
        return False
    try:
        if _pg is not None:
            return _play_pygame(f, wait, loop)
        return _play_cmd(f, wait, loop)
    except Exception as e:                  # 音の失敗で競技プログラムを止めない
        print(f"[speaker] 鳴らせませんでした: {f} ({e})")
        return False


def _play_pygame(f, wait, loop):
    if loop:                                # BGM は mixer.music（長い mp3 も軽い）
        _pg.mixer.music.load(f)
        _pg.mixer.music.set_volume(_volume / 100)
        _pg.mixer.music.play(-1)
        return True
    try:
        snd = _pg.mixer.Sound(f)            # 効果音（何個でも重ねて鳴らせる）
    except Exception:                       # Sound で読めない形式（古い pygame の mp3 など）→ music で
        _pg.mixer.music.load(f)
        _pg.mixer.music.set_volume(_volume / 100)
        _pg.mixer.music.play()
        while wait and _pg.mixer.music.get_busy():
            time.sleep(0.05)
        return True
    snd.set_volume(_volume / 100)
    ch = snd.play()
    while wait and ch is not None and ch.get_busy():
        time.sleep(0.05)
    return True


def _play_cmd(f, wait, loop):
    """pygame が無いとき：コマンドで鳴らす（wav → aplay, それ以外 → mpg123 / ffplay）"""
    if f.lower().endswith(".wav") and shutil.which("aplay"):
        cmd = ["aplay", "-q", f]
    elif shutil.which("mpg123"):
        cmd = ["mpg123", "-q", "-f", str(int(32768 * _volume / 100)), f]
    elif shutil.which("ffplay"):
        cmd = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", "-volume", str(_volume), f]
    else:
        print("[speaker] 鳴らすコマンドがありません（sudo apt install mpg123 か pip install pygame）")
        return False

    def run():
        while True:
            p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            with _lock:
                _procs.append(p)
            _, err = p.communicate()
            with _lock:
                if p in _procs:
                    _procs.remove(p)
                else:
                    return                  # stop() された
            if p.returncode != 0:           # 鳴らせなかった理由を出す（原因を調べるため）
                print(f"[speaker] {cmd[0]} で鳴らせませんでした: {err.decode(errors='ignore').strip()}")
                print("    → sudo robot_hat speaker setup を実行して再起動、または robot_hat doctor で原因を調べる")
                return
            if not loop:
                return

    if wait and not loop:
        run()
    else:
        threading.Thread(target=run, daemon=True).start()
    return True


def say(text, wait=False, lang=TTS_LANG):
    """文字を読み上げる（pico2wave → espeak の順に探す）。日本語は録音したファイルを play() で"""
    _init()
    wav = os.path.join(tempfile.gettempdir(), f"speaker_tts_{abs(hash(text))}.wav")
    if not os.path.exists(wav):
        if shutil.which("pico2wave"):
            cmd = ["pico2wave", "-l", lang, "-w", wav, text]
        elif shutil.which("espeak"):
            cmd = ["espeak", "-w", wav, text]
        else:
            print("[speaker] 読み上げのコマンドがありません（sudo apt install libttspico-utils か espeak）")
            return False
        if subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode != 0:
            print(f"[speaker] 読み上げに失敗: {text}")
            return False
    return play(wav, wait=wait)


def stop():
    """鳴っている音を全部止める"""
    if _pg is not None:
        _pg.mixer.stop()
        _pg.mixer.music.stop()
    with _lock:
        procs = list(_procs)
        _procs.clear()
    for p in procs:
        p.terminate()


def busy():
    """何か鳴っているか"""
    if _pg is not None:
        return _pg.mixer.get_busy() or _pg.mixer.music.get_busy()
    with _lock:
        return any(p.poll() is None for p in _procs)


def _test_tone(freq=880, sec=0.3):
    """テスト音（ピッ）の wav を作る"""
    f = os.path.join(tempfile.gettempdir(), f"speaker_test_{freq}_st.wav")
    rate = 44100
    with wave.open(f, "wb") as w:
        w.setnchannels(2)                   # スピーカーに合わせてステレオ
        w.setsampwidth(2)
        w.setframerate(rate)
        n = int(rate * sec)
        fade = int(rate * 0.01)             # 端を少し小さくして「プツッ」を防ぐ
        frames = bytearray()
        for i in range(n):
            a = min(1.0, i / fade, (n - i) / fade)
            v = int(20000 * a * math.sin(2 * math.pi * freq * i / rate))
            frames += struct.pack("<hh", v, v)
        w.writeframes(bytes(frames))
    return f


def _main(args):
    if "-v" in args:
        k = args.index("-v")
        set_volume(args[k + 1])
        args = args[:k] + args[k + 2:]
    if not args:
        print(__doc__)
        return
    cmd = args[0]
    if cmd == "list":
        found = sounds()
        if not found:
            print(f"音がありません。{_abs(SOUND_DIR)} にファイルを入れてください")
        for k, f in found.items():
            note = "" if os.path.exists(f) else "  ← ファイルがありません"
            if not note and not f.lower().endswith(PLAIN_EXT):
                note = "  （ffmpeg で wav に変換して鳴らす）"
            print(f"  {k:>12}  {os.path.relpath(f, HERE)}{note}")
    elif cmd == "prepare":
        prepare()
        print("変換が必要な音を全部変換しました")
    elif cmd == "test":
        print(f"テスト音を鳴らします（音量 {_volume}）")
        for fr in (660, 880, 1320):
            play(_test_tone(fr, 0.2), wait=True)
    elif cmd == "say":
        say(" ".join(args[1:]) or "hello", wait=True)
    else:
        print(f"{cmd} を鳴らします（音量 {_volume}。Ctrl+C で止める）")
        if play(cmd, wait=True):
            time.sleep(0.1)
            while busy():                   # music で鳴らしたときも鳴り終わるまで待つ
                time.sleep(0.1)


if __name__ == "__main__":
    try:
        _main(sys.argv[1:])
    except KeyboardInterrupt:
        stop()
