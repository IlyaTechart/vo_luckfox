#!/usr/bin/env python3
"""
@file app.py
@brief Веб-интерфейс проекта vo_luckfox: плата (сборка, заливка, запуск, видео в браузере) и настройки vo.cfg.

Маленький сервер на Flask в WSL. Он ничего не считает сам — вызывает те же скрипты и программы, что и
командная строка (scripts/*.sh, ssh, ffmpeg), и показывает результат на странице:
  - состояние платы: видна ли по Wi-Fi и по USB, запущена ли vo, когда собрана программа;
  - действия (сборка, заливка, отправка vo.cfg, остановка) — с живым логом;
  - отладочное видео платы (vo -s) прямо в браузере: H.264 с платы перекодируется ffmpeg на ноутбуке в
    поток JPEG-картинок (MJPEG), который браузер показывает обычным <img>; можно записать в video/;
  - форма настроек vo.cfg: поля с подсказками из комментариев файла, сохранить и отправить на плату;
  - стенд: галерея снимков и записей, настройки vo_desktop.cfg, запуск на ПК или на плате по USB,
    живой путь (истина и vo) по CSV прогона и итог.

Запуск: ./scripts/webui.sh   (или tools/webui/.venv/bin/python tools/webui/app.py), потом http://localhost:8080
"""
import os, re, subprocess, threading, time, datetime, glob, shutil
from flask import Flask, jsonify, request, Response, send_from_directory, render_template

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))   # папка проекта
CFG = os.path.join(ROOT, "vo.cfg")                  # настройки vo на плате
DCFG = os.path.join(ROOT, "desktop", "vo_desktop.cfg")  # настройки ПК-стенда
DCFG_DEFAULT = os.path.join(ROOT, "desktop", "vo_desktop.default.cfg")  # те же настройки по умолчанию (кнопка «Вернуть»)
MAP_DIR = "/mnt/c/Users/q/Desktop/Visual Odometry/imagenes"   # снимки Google Earth для синтетики
LOG_DIR = os.path.join(ROOT, "desktop", "logs")     # итоги и CSV прогонов стенда
THUMB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".cache", "thumbs")   # превью снимков
BOARD = {"wifi": ("luckfox", "192.168.10.141"),     # ssh-имя и адрес платы по Wi-Fi
         "usb": ("luckfox-usb", "172.32.0.93")}     # …и по USB-сети (быстрее)
REMOTE_DIR = "/userdata"
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3"]
SCP = ["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3"]

app = Flask(__name__, static_folder="static")     # страница — templates/ (каркас + вкладки), скрипты — static/js/
app.config["TEMPLATES_AUTO_RELOAD"] = True        # правки templates/*.html видны без перезапуска сервера


# ---------------------------------------------------------------------------------------------------------
# Состояние платы: опрашивается в фоне раз в 3 секунды (страница только читает готовое).
# ---------------------------------------------------------------------------------------------------------
status = {"wifi": False, "usb": False, "vo": False, "checked": 0}


def ping(ip):
    """
    @brief Отвечает ли адрес на ping за 1 секунду.
    @return True / False
    """
    return subprocess.run(["ping", "-c", "1", "-W", "1", ip], capture_output=True).returncode == 0


def board_host():
    """
    @brief Через что говорить с платой: USB, если она там видна (быстрее), иначе Wi-Fi.
    @return ssh-имя ("luckfox-usb" / "luckfox") или None, если плата не видна
    """
    if status["usb"]:
        return BOARD["usb"][0]
    if status["wifi"]:
        return BOARD["wifi"][0]
    return None


def monitor():
    """
    @brief Фоновый поток: раз в 3 с проверить связь с платой и запущена ли на ней vo.
    """
    while True:
        status["usb"] = ping(BOARD["usb"][1])
        status["wifi"] = ping(BOARD["wifi"][1])
        host = board_host()
        vo = False
        if host:
            r = subprocess.run(SSH + [host, "pidof vo"], capture_output=True, text=True)
            vo = r.returncode == 0 and r.stdout.strip() != ""
        status["vo"] = vo
        status["checked"] = time.time()
        time.sleep(3)


def file_time(path):
    """
    @brief Время изменения файла строкой «дд.мм чч:мм» или «нет».
    """
    if not os.path.exists(path):
        return "нет"
    return datetime.datetime.fromtimestamp(os.path.getmtime(path)).strftime("%d.%m %H:%M")


# ---------------------------------------------------------------------------------------------------------
# Действия (сборка, заливка…): одна команда за раз, её вывод копится для живого лога.
# ---------------------------------------------------------------------------------------------------------
class Job:
    """
    @brief Запущенная команда: имя, процесс, строки вывода, код завершения.
    """
    def __init__(self):
        self.name = ""          ##< что выполняется (для страницы)
        self.proc = None        ##< процесс (subprocess.Popen)
        self.lines = []         ##< весь вывод по строкам
        self.code = None        ##< код завершения (None — ещё идёт)
        self.started = 0        ##< когда запущена (time.time())
        self.kind = ""          ##< вид команды: "action", "stand" — чтобы вкладки понимали, чья она
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.code is None

    def start(self, name, cmd, env=None, kind="action"):
        """
        @brief Запустить команду в папке проекта и читать её вывод в фоне.
        @param name имя для страницы
        @param cmd  список аргументов или строка для bash
        @return True — запущена, False — уже что-то выполняется
        """
        with self.lock:
            if self.running():
                return False
            self.name, self.lines, self.code, self.kind = name, ["$ " + (cmd if isinstance(cmd, str) else " ".join(cmd))], None, kind
            e = dict(os.environ, **(env or {}))
            # Своя группа процессов — чтобы «Остановить» прервал и команду, и всё, что она запустила.
            self.proc = subprocess.Popen(cmd if isinstance(cmd, list) else ["bash", "-c", cmd], cwd=ROOT, env=e,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                                         start_new_session=True)
            self.started = time.time()
        threading.Thread(target=self._pump, daemon=True).start()
        return True

    def stop(self):
        """
        @brief Прервать команду (Ctrl+C всей группе процессов; не помогло за 3 с — завершить).
        @return True — было что прерывать
        """
        if not self.running():
            return False
        import signal
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        return True

    def _pump(self):
        for line in self.proc.stdout:
            line = line.rstrip("\n")
            if re.search(r"RKSock|rockit|^RT |cmpi|mpp\[", line):    # шум библиотек Rockchip
                continue
            self.lines.append(line)
            if len(self.lines) > 3000:
                del self.lines[:1000]
        self.code = self.proc.wait()
        self.lines.append("— готово, код %d —" % self.code if self.code == 0 else "— ОШИБКА, код %d —" % self.code)


# Три независимых «слота»: действия с платой, прогон стенда, перебор — долгий перебор не мешает кнопкам платы.
jobs = {"action": Job(), "stand": Job(), "sweep": Job()}
job = jobs["action"]        # действия вкладки «Плата»
sjob = jobs["stand"]        # прогон стенда
wjob = jobs["sweep"]        # перебор (desktop/sweep.py)

ACTIONS = {     # кнопка → (подпись, команда)
    "build": ("Сборка для платы (Release)", "BUILD_TYPE=Release ./scripts/build.sh"),
    "build_debug": ("Сборка для платы (Debug)", "./scripts/build.sh"),
    "build_desktop": ("Сборка ПК-стенда", "./desktop/build.sh"),
    "deploy": ("Заливка vo и vo.cfg на плату", "./scripts/deploy.sh"),
    "send_cfg": ("Отправка vo.cfg на плату", "./scripts/send_cfg.sh"),
}


# ---------------------------------------------------------------------------------------------------------
# Видео с платы: ssh "vo -s" → (запись) → ffmpeg (H.264 → MJPEG) → браузер.
# ---------------------------------------------------------------------------------------------------------
class Stream:
    """
    @brief Отладочное видео платы в браузере (и, по желанию, в файл video/<имя>.mp4).
    """
    def __init__(self):
        self.ssh = None             ##< процесс ssh с vo -s
        self.ff = None              ##< процесс ffmpeg (H.264 → JPEG-кадры)
        self.frame = None           ##< последний JPEG-кадр
        self.cond = threading.Condition()
        self.info = []              ##< сообщения vo (stderr): статистика раз в секунду и т.п.
        self.rec = None             ##< файл записи H.264 (или None)
        self.rec_path = None        ##< путь без расширения
        self.host = None            ##< через что идёт видео (luckfox-usb / luckfox)
        self.started = 0

    def running(self):
        return self.ssh is not None and self.ssh.poll() is None

    def start(self, keys, record):
        """
        @brief Залить vo и vo.cfg и запустить vo -s, видео — в ffmpeg.
        @param keys   дополнительные ключи vo (строка), поверх vo.cfg
        @param record имя записи ("" — не записывать)
        @return текст ошибки или None
        """
        if self.running():
            return "видео уже идёт"
        host = board_host()
        if not host:
            return "плата не видна ни по USB, ни по Wi-Fi"
        if not os.path.exists(os.path.join(ROOT, "build", "vo")):
            return "нет build/vo — сначала соберите"
        # Свежая программа и настройки на плату (старую vo — остановить, иначе файл занят).
        subprocess.run(SSH + [host, "killall -q -INT vo; for i in 1 2 3 4 5 6 7 8 9 10; do pidof vo >/dev/null || break; sleep 0.3; done; true"])
        r = subprocess.run(SCP + [os.path.join(ROOT, "build", "vo"), CFG, host + ":" + REMOTE_DIR + "/"],
                           capture_output=True, text=True)
        if r.returncode != 0:
            return "не удалось скопировать на плату: " + r.stderr.strip()
        self.host, self.info, self.frame, self.started = host, [], None, time.time()
        self.rec = None
        if record:
            name = re.sub(r"[^\w.-]+", "_", record)
            os.makedirs(os.path.join(ROOT, "video"), exist_ok=True)
            self.rec_path = os.path.join(ROOT, "video", name)
            self.rec = open(self.rec_path + ".h264", "wb")
        self.ssh = subprocess.Popen(SSH + [host, "%s/vo -s %s" % (REMOTE_DIR, keys)], stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE)
        # ffmpeg: сырой H.264 на входе, на выходе — JPEG-картинки подряд.
        self.ff = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-fflags", "nobuffer",
                                    "-flags", "low_delay", "-f", "h264", "-i", "pipe:0", "-f", "image2pipe",
                                    "-c:v", "mjpeg", "-q:v", "5", "pipe:1"],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        threading.Thread(target=self._pump_video, daemon=True).start()
        threading.Thread(target=self._pump_jpeg, daemon=True).start()
        threading.Thread(target=self._pump_info, daemon=True).start()
        return None

    def _pump_video(self):
        """Видео с платы → в файл записи и в ffmpeg."""
        try:
            while True:
                b = self.ssh.stdout.read1(65536) if hasattr(self.ssh.stdout, "read1") else self.ssh.stdout.read(65536)
                if not b:
                    break
                if self.rec:
                    self.rec.write(b)
                self.ff.stdin.write(b)
                self.ff.stdin.flush()
        except (BrokenPipeError, ValueError, OSError):
            pass
        try:
            self.ff.stdin.close()
        except Exception:
            pass

    def _pump_jpeg(self):
        """Выход ffmpeg режется на JPEG-кадры по меткам начала (FF D8) и конца (FF D9)."""
        buf = b""
        while True:
            b = self.ff.stdout.read1(65536)
            if not b:
                break
            buf += b
            while True:
                s = buf.find(b"\xff\xd8")
                e = buf.find(b"\xff\xd9", s + 2)
                if s < 0 or e < 0:
                    break
                with self.cond:
                    self.frame = buf[s:e + 2]
                    self.cond.notify_all()
                buf = buf[e + 2:]

    def _pump_info(self):
        """Сообщения vo (stderr): строки статистики и ошибки."""
        for raw in self.ssh.stderr:
            line = raw.decode("utf-8", "replace").rstrip()
            if re.match(r"^(vo|frame|stream|camera|h264enc|RK_|VIDIOC|track)", line):
                self.info.append(line)
                if len(self.info) > 500:
                    del self.info[:200]

    def stop(self):
        """
        @brief Остановить vo на плате и всё локальное; запись — упаковать в .mp4.
        @return сообщение для страницы
        """
        msg = "остановлено"
        if self.host:
            subprocess.run(SSH + [self.host, "killall -q -INT vo; true"])
        for p in (self.ssh, self.ff):
            if p and p.poll() is None:
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
        if self.rec:
            self.rec.close()
            self.rec = None
            h264 = self.rec_path + ".h264"
            if os.path.getsize(h264) > 0:
                subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-framerate", "30", "-i", h264,
                                "-c", "copy", self.rec_path + ".mp4"])
                os.remove(h264)
                msg = "запись: video/" + os.path.basename(self.rec_path) + ".mp4"
        self.ssh = self.ff = None
        with self.cond:
            self.cond.notify_all()
        return msg


stream = Stream()


# ---------------------------------------------------------------------------------------------------------
# vo.cfg: разбор в поля формы и запись обратно (комментарии и порядок строк сохраняются).
# ---------------------------------------------------------------------------------------------------------
KEY_RE = re.compile(r"^(--?[A-Za-z][\w-]*)(\s+)(\S+)(\s*)(#\s?(.*))?$")   # «-ключ значение   # подсказка» (и «--ключ»)
SECTION_RE = re.compile(r"^#\s*-{3,}\s*(.+?)\s*-{3,}\s*$")                # «# ---- Раздел ----»


def parse_cfg(text):
    """
    @brief Разобрать vo.cfg: разделы, ключи, значения и подсказки (комментарий строки + строки-продолжения).
    @return список разделов [{"title", "items": [{"key", "value", "help", "toggle"}]}]
    """
    sections, cur, last = [], None, None
    for line in text.splitlines():
        m = SECTION_RE.match(line)
        if m:
            cur = {"title": m.group(1), "items": []}
            sections.append(cur)
            last = None
            continue
        m = KEY_RE.match(line)
        if m:
            if cur is None:
                cur = {"title": "Настройки", "items": []}
                sections.append(cur)
            help_ = (m.group(6) or "").strip()
            last = {"key": m.group(1), "value": m.group(3), "help": help_,
                    "toggle": m.group(3) in ("0", "1") and help_.startswith("1 ")}
            cur["items"].append(last)
            continue
        c = re.match(r"^\s+#\s?(.*)$", line)        # продолжение подсказки на следующей строке
        if c and last is not None:
            last["help"] += " " + c.group(1).strip()
        elif not line.strip():
            last = None
    return sections


def write_cfg(text, values):
    """
    @brief Подставить новые значения ключей в текст vo.cfg, не трогая остального (выравнивание комментариев
           сохраняется, насколько позволяет длина значения).
    @param values {"-ключ": "значение"}
    @return новый текст
    """
    out = []
    for line in text.splitlines():
        m = KEY_RE.match(line)
        if m and m.group(1) in values:
            v = str(values[m.group(1)]).strip()
            if not v or re.search(r"\s|#", v):
                raise ValueError("недопустимое значение для %s: «%s»" % (m.group(1), v))
            head = m.group(1) + m.group(2) + v
            if m.group(5):
                width = len(m.group(1) + m.group(2) + m.group(3) + m.group(4))     # где был комментарий
                head = head.ljust(width) if len(head) < width else head + " "
                line = head + m.group(5)
            else:
                line = head
        out.append(line)
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------------------------------------
# Маршруты.
# ---------------------------------------------------------------------------------------------------------
@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/status")
def api_status():
    s = dict(status)
    s["host"] = board_host()
    s["build_vo"] = file_time(os.path.join(ROOT, "build", "vo"))
    s["build_desktop"] = file_time(os.path.join(ROOT, "desktop", "build", "vo_desktop"))
    s["cfg"] = file_time(CFG)
    s["job"] = {"name": job.name, "running": job.running(), "code": job.code}
    s["jobs"] = {k: {"name": j.name, "running": j.running()} for k, j in jobs.items()}
    s["stream"] = {"running": stream.running(), "host": stream.host,
                   "seconds": int(time.time() - stream.started) if stream.running() else 0,
                   "recording": stream.rec is not None,
                   "last": next((l for l in reversed(stream.info) if l.startswith("frame")), "")}
    return jsonify(s)


@app.route("/api/action/<name>", methods=["POST"])
def api_action(name):
    if name == "stop_board":        # остановить vo на плате (и видео, если идёт)
        if stream.running():
            return jsonify(ok=True, msg=stream.stop())
        host = board_host()
        if not host:
            return jsonify(ok=False, msg="плата не видна")
        subprocess.run(SSH + [host, "killall -q -INT vo; true"])
        return jsonify(ok=True, msg="vo остановлена")
    if name == "run":               # запустить vo без видео: статистика раз в секунду — в лог
        host = board_host()
        if not host:
            return jsonify(ok=False, msg="плата не видна")
        keys = (request.json or {}).get("keys", "")
        ok = job.start("vo на плате (без видео)", "./scripts/deploy.sh && ssh -o BatchMode=yes %s '%s/vo %s'"
                       % (host, REMOTE_DIR, keys.replace("'", "")))
        return jsonify(ok=ok, msg="запущено" if ok else "уже выполняется: " + job.name)
    if name not in ACTIONS:
        return jsonify(ok=False, msg="нет такого действия"), 404
    title, cmd = ACTIONS[name]
    ok = job.start(title, cmd)
    return jsonify(ok=ok, msg="запущено" if ok else "уже выполняется: " + job.name)


@app.route("/api/job")
def api_job():
    since = int(request.args.get("since", 0))
    j = jobs.get(request.args.get("kind", "action"), job)
    return jsonify(name=j.name, kind=j.kind, running=j.running(), code=j.code, total=len(j.lines),
                   lines=j.lines[since:])


@app.route("/api/stream/start", methods=["POST"])
def api_stream_start():
    d = request.json or {}
    err = stream.start(d.get("keys", "").replace("'", ""), d.get("record", ""))
    return jsonify(ok=err is None, msg=err or "видео запущено")


@app.route("/api/stream/stop", methods=["POST"])
def api_stream_stop():
    return jsonify(ok=True, msg=stream.stop())


@app.route("/api/stream/info")
def api_stream_info():
    since = int(request.args.get("since", 0))
    return jsonify(total=len(stream.info), lines=stream.info[since:])


@app.route("/video.mjpg")
def video():
    """
    @brief Поток MJPEG: каждая новая картинка отправляется частью ответа multipart — браузер обновляет <img>.
    """
    def gen():
        last = None
        while True:
            with stream.cond:
                stream.cond.wait(timeout=2)
                f = stream.frame
            if not stream.running() and f is None:
                break
            if f is not None and f is not last:
                last = f
                yield b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(f)).encode() + \
                      b"\r\n\r\n" + f + b"\r\n"
            if not stream.running():
                break
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/cfg", methods=["GET", "POST"])
def api_cfg():
    if request.method == "GET":
        text = open(CFG, encoding="utf-8").read()
        return jsonify(sections=parse_cfg(text), raw=text, time=file_time(CFG))
    d = request.json or {}
    try:
        text = d["raw"] if "raw" in d else write_cfg(open(CFG, encoding="utf-8").read(), d.get("values", {}))
    except ValueError as e:
        return jsonify(ok=False, msg=str(e)), 400
    with open(CFG, "w", encoding="utf-8") as f:
        f.write(text)
    msg = "vo.cfg сохранён"
    if d.get("send"):
        host = board_host()
        if not host:
            return jsonify(ok=False, msg=msg + ", но плата не видна — не отправлен")
        r = subprocess.run(SCP + [CFG, host + ":" + REMOTE_DIR + "/vo.cfg"], capture_output=True, text=True)
        msg += " и отправлен на плату" if r.returncode == 0 else ", отправить не удалось: " + r.stderr.strip()
    return jsonify(ok=True, msg=msg + " (vo возьмёт его при следующем запуске)")


# ---------------------------------------------------------------------------------------------------------
# Стенд: снимки и записи (галерея), настройки vo_desktop.cfg, запуск на ПК или на плате, живой путь по CSV.
# ---------------------------------------------------------------------------------------------------------
def sources():
    """
    @brief Что можно «пролететь»: только снимки 1920×1080 из MAP_DIR (имя «1920x1080_…»; под них настроен
           полёт в vo_desktop.cfg — снимки другого размера дали бы другую скорость и масштаб).
    @return список {"name", "path", "kind": "map"}
    """
    out = []
    for p in sorted(glob.glob(os.path.join(MAP_DIR, "1920x1080_*"))):
        if p.lower().endswith((".jpg", ".jpeg", ".png")):
            out.append({"name": os.path.basename(p), "path": p, "kind": "map"})
    return out


@app.route("/api/sources")
def api_sources():
    return jsonify(sources())


@app.route("/thumb/<kind>/<path:name>")
def thumb(kind, name):
    """
    @brief Превью снимка или записи (ffmpeg, 320 px по ширине; один раз, потом из .cache).
    """
    src = os.path.join(MAP_DIR if kind == "map" else os.path.join(ROOT, "video"), os.path.basename(name))
    if not os.path.exists(src):
        return "", 404
    os.makedirs(THUMB_DIR, exist_ok=True)
    out = os.path.join(THUMB_DIR, kind + "_" + os.path.basename(name) + ".jpg")
    if not os.path.exists(out) or os.path.getmtime(out) < os.path.getmtime(src):
        cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y"]
        cmd += (["-ss", "1"] if kind == "video" else []) + ["-i", src, "-frames:v", "1", "-vf", "scale=320:-2", out]
        subprocess.run(cmd)
    return send_from_directory(THUMB_DIR, os.path.basename(out)) if os.path.exists(out) else ("", 404)


@app.route("/api/dcfg", methods=["GET", "POST"])
def api_dcfg():
    """
    @brief Настройки стенда desktop/vo_desktop.cfg: GET — разобранные поля, POST — сохранить.
    """
    if request.method == "GET":
        text = open(DCFG, encoding="utf-8").read()
        cur = next((l.strip().strip('"') for l in text.splitlines() if l.startswith('"')), "")
        return jsonify(sections=parse_cfg(text), raw=text, time=file_time(DCFG), map=os.path.basename(cur))
    d = request.json or {}
    try:
        text = d["raw"] if "raw" in d else write_cfg(open(DCFG, encoding="utf-8").read(), d.get("values", {}))
    except ValueError as e:
        return jsonify(ok=False, msg=str(e)), 400
    with open(DCFG, "w", encoding="utf-8") as f:
        f.write(text)
    return jsonify(ok=True, msg="vo_desktop.cfg сохранён")


@app.route("/api/dcfg/reset", methods=["POST"])
def api_dcfg_reset():
    """
    @brief Вернуть настройки стенда по умолчанию: desktop/vo_desktop.default.cfg → desktop/vo_desktop.cfg.
    """
    shutil.copyfile(DCFG_DEFAULT, DCFG)
    return jsonify(ok=True, msg="настройки стенда — по умолчанию")


@app.route("/api/stand/run", methods=["POST"])
def api_stand_run():
    """
    @brief Запустить стенд: ВСЕ настройки — из vo_desktop.cfg, снимок — выбранный в галерее, плюс режим.
    Тело: {"source": путь, "where": "pc"|"board", "gui": bool, "realtime": bool}
    """
    d = request.json or {}
    src = d.get("source", "")
    if src and not os.path.exists(src):
        return jsonify(ok=False, msg="нет файла " + src)
    # «Как камера» — только для трекера на плате; других ключей поверх файла нет (что в форме — то и летит).
    keys = "--realtime 1" if d.get("realtime") and d.get("where") == "board" else ""
    gui = "0" if d.get("gui") else "1"
    q = '"%s"' % src if src else ""
    if d.get("where") == "board":
        if not status["usb"]:
            return jsonify(ok=False, msg="плата не видна по USB (172.32.0.93)")
        if not os.path.exists(os.path.join(ROOT, "build", "vo_synth")):
            return jsonify(ok=False, msg="нет build/vo_synth — соберите для платы (Release)")
        if wjob.running() and "(плата)" in wjob.name:
            return jsonify(ok=False, msg="плата занята исследованием: " + wjob.name)
        cmd = "./scripts/synth_usb.sh desktop/vo_desktop.cfg %s --nogui %s %s" % (q, gui, keys)
        name = "Стенд: трекер на плате (USB)"
    else:
        cmd = "./desktop/build/vo_desktop desktop/vo_desktop.cfg %s --nogui %s %s" % (q, gui, keys)
        name = "Стенд: трекер на ПК"
    ok = sjob.start(name, cmd, kind="stand")
    return jsonify(ok=ok, msg="запущено" if ok else "уже выполняется: " + sjob.name)


@app.route("/api/stand/stop", methods=["POST"])
def api_stand_stop():
    return jsonify(ok=True, msg="остановлено" if sjob.stop() else "ничего не запущено")


@app.route("/api/stand/live")
def api_stand_live():
    """
    @brief Путь текущего (или последнего) прогона из его CSV: истина и vo (прорежено), последняя строка.
    """
    if not sjob.started:
        return jsonify(found=False)
    csvs = [p for p in glob.glob(os.path.join(LOG_DIR, "*.csv"))
            if os.path.getmtime(p) >= sjob.started - 1 and not os.path.basename(p).startswith("sweep_")]
    if not csvs:
        return jsonify(found=False, running=sjob.running())
    path = max(csvs, key=os.path.getmtime)
    rows = []
    with open(path, encoding="utf-8", errors="replace") as f:
        head = f.readline().strip().split(",")
        for line in f:
            v = line.strip().split(",")
            if len(v) == len(head):
                rows.append(v)
    ix = {k: i for i, k in enumerate(head)}
    step = max(1, len(rows) // 1500)       # не больше ~1500 точек на график
    pick = rows[::step] + (rows[-1:] if rows and (len(rows) - 1) % step else [])
    num = lambda r, k: float(r[ix[k]]) if k in ix and r[ix[k]] not in ("", "nan") else 0.0
    last = rows[-1] if rows else None
    return jsonify(found=True, running=sjob.running(), csv=os.path.basename(path), frames=len(rows),
                   truth=[[num(r, "true_x"), num(r, "true_y")] for r in pick],
                   vo=[[num(r, "vo_x"), num(r, "vo_y")] for r in pick],
                   last=None if not last else {k: last[ix[k]] for k in
                        ("frame", "t", "err_px", "mode", "points", "inliers", "cells", "feig", "fdw") if k in ix})


@app.route("/api/stand/summary")
def api_stand_summary():
    """
    @brief Итог последнего прогона стенда: текст после «==== summary ====» и главные числа.
    """
    if not sjob.started:
        return jsonify(found=False)
    lines = sjob.lines
    try:
        i = next(k for k, l in enumerate(lines) if l.startswith("==== summary"))
    except StopIteration:
        return jsonify(found=False, running=sjob.running())
    text = "\n".join(lines[i:])
    return jsonify(found=True, running=sjob.running(), text=text, m=summary_numbers(text))


def summary_numbers(text):
    """
    @brief Главные числа итога прогона стенда: OK %, длина пути, rms и ошибка в конце (% пути), время трекера.
    @param text текст итога (от «==== summary ====»)
    @return словарь (ключи есть, только если число нашлось)
    """
    m = {}
    for pat, key in ((r"OK ([\d.]+) %", "ok"), (r"path length (\d+) px", "len"),
                     (r"position error:.*?rms ([\d.]+) px", "rms"), (r"final [\d.]+ px = ([\d.]+) %", "final"),
                     (r"tracker time per frame: ([\d.]+) ms", "trk"), (r"verdict: drift ([\d.]+) %", "drift"),
                     (r"LOST (\d+)", "lost"), (r"reference frames (\d+)", "refs"),
                     # «как камера» (трекер на плате, --realtime 1): пропуски кадров и задержка
                     (r"frames dropped \(([\d.]+) %\)", "drop_pct"),
                     (r"latency \(capture -> result\) ([\d.]+) ms avg", "lat"),
                     (r"latency \(capture -> result\) [\d.]+ ms avg, ([\d.]+) ms max", "lat_max")):
        r = re.search(pat, text)
        if r:
            m[key] = float(r.group(1))
    if "rms" in m and m.get("len"):
        m["rms_pct"] = 100 * m["rms"] / m["len"]
    return m


# ---------------------------------------------------------------------------------------------------------
# Переборы: запуск desktop/sweep.py, прогресс, готовые отчёты (Markdown → HTML).
# ---------------------------------------------------------------------------------------------------------
@app.route("/api/sweep/run", methods=["POST"])
def api_sweep_run():
    """
    @brief Запустить перебор. Тело: {"mode", "scenario", "maps": [имена], "seeds": "1 2", "speed", "max_dur", "j",
           "resume": имя csv или ""}.
    """
    d = request.json or {}
    num = lambda k, dflt: re.sub(r"[^\d.]", "", str(d.get(k, dflt))) or str(dflt)
    cmd = ["python3", "desktop/sweep.py", "--mode", d.get("mode", "auto"), "--scenario", d.get("scenario", "plane"),
           "--seeds"] + (re.findall(r"\d+", str(d.get("seeds", "1 2"))) or ["1"]) + \
          ["--speed", num("speed", 320), "--max-dur", num("max_dur", 150), "-j", num("j", 14)]
    maps = [os.path.basename(m) for m in d.get("maps", []) if m]
    if maps:
        cmd += ["--maps"] + maps
    if d.get("resume"):
        cmd += ["--resume", os.path.join("desktop", "logs", os.path.basename(d["resume"]))]
    ok = wjob.start("Перебор: " + d.get("mode", "auto"), cmd, kind="sweep")
    return jsonify(ok=ok, msg="перебор запущен" if ok else "уже идёт: " + wjob.name)


@app.route("/api/sweep/stop", methods=["POST"])
def api_sweep_stop():
    return jsonify(ok=True, msg="перебор остановлен (готовое сохранено в CSV — можно продолжить)"
                   if wjob.stop() else "перебор не идёт")


@app.route("/api/sweep/progress")
def api_sweep_progress():
    """
    @brief Прогресс перебора по строкам «N / M» в его выводе и оценка оставшегося времени.
    """
    done = total = 0
    for l in reversed(wjob.lines):
        m = re.match(r"^(\d+) / (\d+)$", l.strip())
        if m:
            done, total = int(m.group(1)), int(m.group(2))
            break
    if not total:
        m = next((re.search(r"(\d+) runs .*?(\d+) to do", l) for l in wjob.lines if " to do" in l), None)
        if m:
            total, done = int(m.group(1)), int(m.group(1)) - int(m.group(2))
    el = time.time() - wjob.started if wjob.started else 0
    first = next((int(re.match(r"^(\d+) / ", l).group(1)) for l in wjob.lines if re.match(r"^\d+ / \d+$", l.strip())), done)
    rate = (done - first + 1) / el if el > 0 and done >= first else 0
    eta = (total - done) / rate if rate > 0 else None
    saved = next((l.split("saved: ")[1].split(" ")[0] for l in reversed(wjob.lines) if l.startswith("saved: ")), "")
    return jsonify(name=wjob.name, running=wjob.running(), code=wjob.code, done=done, total=total,
                   elapsed=int(el), eta=int(eta) if eta else None, saved=os.path.basename(saved))


@app.route("/api/sweeps")
def api_sweeps():
    """
    @brief Отчёты переборов (sweep_*.md) и незаконченные переборы (CSV без отчёта — можно продолжить).
    """
    out = []
    for p in sorted(glob.glob(os.path.join(LOG_DIR, "sweep_*.csv")), key=os.path.getmtime, reverse=True):
        base = p[:-4]
        md = base + ".md"
        title = ""
        if os.path.exists(md):
            title = open(md, encoding="utf-8").readline().lstrip("# ").strip()
        rows = max(0, sum(1 for _ in open(p, encoding="utf-8", errors="replace")) - 1)
        out.append({"name": os.path.basename(base), "report": os.path.exists(md), "title": title, "runs": rows,
                    "time": file_time(p)})
    return jsonify(out)


@app.route("/api/sweep/report/<name>")
def api_sweep_report(name):
    """
    @brief Отчёт перебора в HTML (из Markdown, с таблицами).
    """
    import markdown
    md = os.path.join(LOG_DIR, os.path.basename(name) + ".md")
    if not os.path.exists(md):
        return jsonify(ok=False, html="<p>отчёта нет (перебор не закончен) — его можно продолжить</p>")
    html = markdown.markdown(open(md, encoding="utf-8").read(), extensions=["tables"])
    return jsonify(ok=True, html=html)


# ---------------------------------------------------------------------------------------------------------
# История: все прогоны стенда из desktop/logs/*.txt — таблица с главными числами и ключами.
# ---------------------------------------------------------------------------------------------------------
HIST_KEYS = ["-w", "--scale", "--fps", "--bank", "--blur", "--noise", "--gyro-scale", "--fdw", "--feig",
             "--auto-tune", "--rve-mineig", "--realtime", "--dur"]      # ключи, которые показываются столбцами


def parse_run(path):
    """
    @brief Разобрать итог прогона стенда: дата, снимок, ключи командной строки, главные числа.
    @return словарь или None (прогон не дошёл до итога)
    """
    text = open(path, encoding="utf-8", errors="replace").read()
    if "==== summary" not in text:
        return None
    first = text.splitlines()[0] if text else ""
    keys = {}
    toks = first.replace("command: ", "", 1).split()
    for i, t in enumerate(toks):            # «--ключ значение»: позднее значение побеждает (как в программе)
        if re.match(r"^--?[A-Za-z]", t):
            keys[t] = toks[i + 1] if i + 1 < len(toks) and not re.match(r"^--?[A-Za-z]", toks[i + 1]) else "1"
    name = os.path.basename(path)[:-4]
    stamp, _, mp = name.partition("_")
    stamp2, _, mp2 = mp.partition("_")      # «20261106_181230_снимок»
    when = datetime.datetime.strptime(stamp + stamp2, "%Y%m%d%H%M%S").strftime("%d.%m %H:%M:%S") \
        if re.match(r"^\d{8}$", stamp) and re.match(r"^\d{6}$", stamp2) else name
    m = summary_numbers(text[text.index("==== summary"):])
    return {"name": name, "when": when, "map": mp2 or mp, "where": "плата" if "--board" in keys else "ПК",
            "keys": keys, "m": m}


@app.route("/api/history")
def api_history():
    runs = []
    for p in sorted(glob.glob(os.path.join(LOG_DIR, "*.txt")), key=os.path.getmtime, reverse=True)[:400]:
        try:
            r = parse_run(p)
        except Exception:
            r = None
        if r:
            runs.append(r)
    return jsonify(runs=runs, cols=HIST_KEYS)


@app.route("/api/history/delete", methods=["POST"])
def api_history_delete():
    """
    @brief Удалить прогоны стенда: их .txt и .csv в desktop/logs. Только имена вида «ддддддд_вввввв_снимок»
           (без папок и ../), только файлы прогонов стенда — отчёты переборов и записи видео не трогаются.
    Тело: {"names": [...]}.
    """
    names = (request.json or {}).get("names", [])
    n = 0
    for name in names:
        name = os.path.basename(str(name))
        if not re.match(r"^\d{8}_\d{6}_[\w.-]+$", name):
            continue
        for ext in (".txt", ".csv"):
            p = os.path.join(LOG_DIR, name + ext)
            if os.path.isfile(p):
                os.remove(p)
                n += 1
    return jsonify(ok=True, msg="удалено файлов: %d" % n)


@app.route("/api/history/<name>")
def api_history_one(name):
    p = os.path.join(LOG_DIR, os.path.basename(name) + ".txt")
    if not os.path.exists(p):
        return jsonify(ok=False, text="нет файла")
    return jsonify(ok=True, text=open(p, encoding="utf-8", errors="replace").read())


# ---------------------------------------------------------------------------------------------------------
# Документация: docs/*.md → HTML (таблицы, блоки кода, схемы из docs/img).
# ---------------------------------------------------------------------------------------------------------
DOCS_DIR = os.path.join(ROOT, "docs")
DOCS_ORDER = ["vo_simple", "system", "findings", "algorithm", "board", "journal", "stream_pipeline", "literature_review",
              "vo_algorithm"]


@app.route("/api/docs")
def api_docs():
    """
    @brief Список документов: имя файла, заголовок (первая строка «# …»), когда изменён. Сначала — главные.
    """
    out = []
    for p in glob.glob(os.path.join(DOCS_DIR, "*.md")):
        name = os.path.basename(p)[:-3]
        first = open(p, encoding="utf-8", errors="replace").readline().strip()
        out.append({"name": name, "title": first.lstrip("# ") or name, "time": file_time(p)})
    rank = lambda d: DOCS_ORDER.index(d["name"]) if d["name"] in DOCS_ORDER else len(DOCS_ORDER)
    return jsonify(sorted(out, key=lambda d: (rank(d), d["name"])))


def md_fix_lists(text):
    """
    @brief Вставить пустую строку перед списком, если он идёт сразу за абзацем.
    Python-Markdown иначе склеивает список с абзацем в одну строку (VS Code и GitHub так не делают).
    """
    out, fence = [], False
    for line in text.splitlines():
        if line.lstrip().startswith("```"):
            fence = not fence
        is_item = re.match(r"^(\s*)([-*+]|\d+\.)\s", line) is not None
        if not fence and is_item and out:
            prev = out[-1]
            prev_item = re.match(r"^\s*([-*+]|\d+\.)\s", prev) is not None
            if prev.strip() and not prev_item and not prev.startswith((" ", "\t", "|", "#")):
                out.append("")
        out.append(line)
    return "\n".join(out)


@app.route("/api/doc/<name>")
def api_doc(name):
    """
    @brief Документ в HTML. Картинки «img/…» показываются из docs/img.
    """
    import markdown
    p = os.path.join(DOCS_DIR, os.path.basename(name) + ".md")
    if not os.path.exists(p):
        return jsonify(ok=False, html="<p>нет такого документа</p>")
    html = markdown.markdown(md_fix_lists(open(p, encoding="utf-8").read()),
                             extensions=["tables", "fenced_code", "sane_lists"])
    html = html.replace('src="img/', 'src="/docs/img/')
    return jsonify(ok=True, html=html, time=file_time(p))


@app.route("/docs/img/<path:name>")
def docs_img(name):
    return send_from_directory(os.path.join(DOCS_DIR, "img"), os.path.basename(name))


# ---------------------------------------------------------------------------------------------------------
# Исследование «случайными сочетаниями» (desktop/explore.py): запуск, список, данные для графиков.
# ---------------------------------------------------------------------------------------------------------
import json


@app.route("/api/explore/run", methods=["POST"])
def api_explore_run():
    """
    @brief Запустить исследование. Тело: {"task": задание explore.py, "j": параллельно} или {"resume": имя, "j"}
           или {"twin": имя} — повторить те же прогоны на ПК (для сравнения ПК и платы).
           Задание с "where": "board" — трекер на плате по USB, прогоны по одному.
    """
    d = request.json or {}
    j = str(int(d.get("j", 14)))
    if d.get("resume"):
        name = os.path.basename(d["resume"])
        path = os.path.join(LOG_DIR, name + ".json")
        if not os.path.exists(path):
            return jsonify(ok=False, msg="нет задания " + name)
        task = json.load(open(path, encoding="utf-8"))
        cmd = ["python3", "desktop/explore.py", path, "-j", j, "--resume"]
    else:
        if d.get("twin"):
            src = os.path.join(LOG_DIR, os.path.basename(d["twin"]) + ".json")
            if not os.path.exists(src):
                return jsonify(ok=False, msg="нет задания " + d["twin"])
            task = json.load(open(src, encoding="utf-8"))
            task["where"] = "pc"                     # те же снимки, бюджет и sample_seed → те же прогоны
            task["twin_of"] = os.path.basename(d["twin"])
        else:
            task = d.get("task") or {}
        if not task.get("maps"):
            return jsonify(ok=False, msg="не выбраны снимки")
        os.makedirs(LOG_DIR, exist_ok=True)
        name = "explore_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(LOG_DIR, name + ".json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(task, f, ensure_ascii=False, indent=1)
        cmd = ["python3", "desktop/explore.py", path, "-j", j]
    if task.get("where") == "board":
        if not status["usb"]:
            return jsonify(ok=False, msg="плата не видна по USB (172.32.0.93)")
        if status["vo"]:
            return jsonify(ok=False, msg="на плате работает vo — остановите (RVE нужен vo_synth)")
        if not os.path.exists(os.path.join(ROOT, "build", "vo_synth")):
            return jsonify(ok=False, msg="нет build/vo_synth — соберите для платы (Release)")
        if sjob.running() and "плате" in sjob.name:
            return jsonify(ok=False, msg="плата занята стендом: " + sjob.name)
    ok = wjob.start("Исследование " + name + (" (плата)" if task.get("where") == "board" else ""), cmd, kind="sweep")
    return jsonify(ok=ok, name=name, msg="исследование запущено" if ok else "уже идёт: " + wjob.name)


@app.route("/api/explore/list")
def api_explore_list():
    """
    @brief Исследования: имя, когда, сколько прогонов готово из скольких, сколько не удалось.
    """
    out = []
    for p in sorted(glob.glob(os.path.join(LOG_DIR, "explore_*.json")), key=os.path.getmtime, reverse=True):
        name = os.path.basename(p)[:-5]
        res = p[:-5] + ".jsonl"
        n = fail = 0
        if os.path.exists(res):
            for line in open(res, encoding="utf-8", errors="replace"):
                n += 1
                fail += '"fail"' in line
        try:
            task = json.load(open(p, encoding="utf-8"))
        except Exception:
            task = {}
        out.append({"name": name, "time": file_time(p), "done": n, "failed": fail, "budget": task.get("budget", 0),
                    "maps": len(task.get("maps", [])), "dynamic": list(task.get("dynamic", {}).keys()),
                    "where": task.get("where", "pc"), "twin_of": task.get("twin_of", ""),
                    "running": wjob.running() and name in wjob.name})
    return jsonify(out)


@app.route("/api/explore/data/<name>")
def api_explore_data(name):
    """
    @brief Задание и все прогоны исследования (для графиков).
    """
    base = os.path.join(LOG_DIR, os.path.basename(name))
    if not os.path.exists(base + ".json"):
        return jsonify(ok=False, msg="нет такого исследования")
    task = json.load(open(base + ".json", encoding="utf-8"))
    runs = []
    if os.path.exists(base + ".jsonl"):
        for line in open(base + ".jsonl", encoding="utf-8", errors="replace"):
            try:
                runs.append(json.loads(line))
            except Exception:
                pass
    return jsonify(ok=True, task=task, runs=runs)


@app.route("/api/explore/delete", methods=["POST"])
def api_explore_delete():
    """
    @brief Удалить исследование (задание .json и результаты .jsonl).
    """
    name = os.path.basename((request.json or {}).get("name", ""))
    if not re.match(r"^explore_\d{8}_\d{6}$", name):
        return jsonify(ok=False, msg="нет такого исследования")
    if wjob.running() and name in wjob.name:
        return jsonify(ok=False, msg="исследование ещё идёт — сначала остановите")
    for ext in (".json", ".jsonl"):
        p = os.path.join(LOG_DIR, name + ext)
        if os.path.isfile(p):
            os.remove(p)
    return jsonify(ok=True, msg="удалено: " + name)


if __name__ == "__main__":
    threading.Thread(target=monitor, daemon=True).start()
    port = int(os.environ.get("WEBUI_PORT", 8080))
    print("vo_luckfox web UI: http://localhost:%d" % port)
    app.run(host="127.0.0.1", port=port, threaded=True, debug=False)
