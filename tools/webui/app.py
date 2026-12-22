#!/usr/bin/env python3
"""
@file app.py
@brief Веб-интерфейс проекта vo_luckfox: плата (сборка, заливка, запуск, видео в браузере) и настройки vo.cfg.

Маленький сервер на Flask в WSL. Он ничего не считает сам — вызывает те же скрипты и программы, что и
командная строка (scripts/*.sh, ssh, ffmpeg), и показывает результат на странице:
  - состояние платы: видна ли по Wi-Fi и по USB, запущена ли vo, когда собрана программа;
  - действия (сборка, заливка, отправка vo.cfg, остановка) — с живым логом;
  - отладочное видео платы (vo -s) прямо в браузере: H.265 с платы перекодируется ffmpeg на ноутбуке в
    поток JPEG-картинок (MJPEG), который браузер показывает обычным <img>; можно записать в video/;
  - форма настроек vo.cfg: поля с подсказками из комментариев файла, сохранить и отправить на плату;
  - стенд: галерея снимков и записей, настройки vo_desktop.cfg, запуск на ПК или на плате по USB,
    живой путь (истина и vo) по CSV прогона и итог.

Запуск: ./scripts/webui.sh   (или tools/webui/.venv/bin/python tools/webui/app.py), потом http://localhost:8080
"""
import os, re, subprocess, threading, time, datetime, glob, shutil, csv, io, math
import hashlib
from pathlib import Path
from flask import Flask, jsonify, request, Response, send_from_directory, render_template

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))   # папка проекта
CFG_LOCK = threading.Lock()  # Общий порядок записи настроек из обеих вкладок.
CFG = os.path.join(ROOT, "vo.cfg")                  # настройки vo на плате
DCFG = os.path.join(ROOT, "desktop", "vo_desktop.cfg")  # настройки ПК-стенда
DCFG_DEFAULT = os.path.join(ROOT, "desktop", "vo_desktop.default.cfg")  # те же настройки по умолчанию (кнопка «Вернуть»)
MAP_DIR = "/mnt/c/Users/q/Desktop/Visual Odometry/imagenes"   # снимки Google Earth для синтетики
LOG_DIR = os.path.join(ROOT, "desktop", "logs")     # итоги и CSV прогонов стенда
THUMB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".cache", "thumbs")   # превью снимков
BOARD = {"wifi": ("luckfox", "192.168.50.1"),     # прямая Wi-Fi точка платы
         "usb": ("luckfox-usb", "172.32.0.93")}     # …и по USB-сети (быстрее)
REMOTE_DIR = "/userdata"
# ServerAlive: если плату выдернули посреди команды, ssh сам оборвётся через ~4 с, а не будет ждать минутами
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2"]
SCP = ["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3"]

app = Flask(__name__, static_folder="static")     # страница — templates/ (каркас + вкладки), скрипты — static/js/
app.config["TEMPLATES_AUTO_RELOAD"] = True        # правки templates/*.html видны без перезапуска сервера

from flight_gps import has_board_gps
from flight_names import BOARD_FLIGHT, LOCAL_FLIGHT
from sweep_routes import routes as flight_sweep_routes
from research import bp as research_bp, STATE as research_state
app.register_blueprint(research_bp)


# ---------------------------------------------------------------------------------------------------------
# Состояние платы: опрашивается в фоне раз в 3 секунды (страница только читает готовое).
# ---------------------------------------------------------------------------------------------------------
status = {"wifi": False, "usb": False, "vo": False, "checked": 0,
          "usb_ip": BOARD['usb'][1], "wifi_ip": BOARD['wifi'][1]}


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


from calibration import CAMERA_KEYS, configured_camera, routes as calibration_routes


def apply_camera_profile(model, profile):
    """@brief Атомарно записать угол и геометрию KLT выбранной оптики в vo.cfg."""
    angle = profile["vo_hfov_deg"]
    if profile.get("image_size_px") != [1920, 1080]:
        raise ValueError("Для профиля требуется калибровка 1920×1080.")
    matrix = profile["camera_matrix"]
    fx, fy = matrix[0][0], matrix[1][1]
    values = [fx, fy, matrix[0][2], matrix[1][2], *profile["distortion"]]
    if len(values) != 9 or not all(map(math.isfinite, values)) or min(fx, fy) <= 0:
        raise ValueError("Некорректные параметры объектива.")
    if not math.isfinite(angle) or not 0 < angle < 180:
        raise ValueError("Недопустимый угол объектива.")
    updates = {CAMERA_KEYS[model]: f"{angle:.5f}",
               f"-klt-lens-{model}": ",".join(f"{v:.12g}" for v in values)}
    path = Path(CFG)
    with CFG_LOCK:
        text = path.read_text(encoding="utf-8")
        if configured_camera(text) != model:
            raise ValueError("Камера в vo.cfg изменилась. Обновите вкладку.")
        for key, value in updates.items():
            pattern = r"^([ \t]*--?" + re.escape(key[1:]) + r"[ \t]+)[^#\s]+"
            text, count = re.subn(pattern, lambda match: match[1] + value, text, flags=re.M)
            if not count:
                text = text.rstrip("\n") + f"\n{key} {value}\n"
        tmp = path.with_suffix(".calibration.tmp")
        tmp.write_text(text, encoding="utf-8")
        tmp.replace(path)


app.register_blueprint(calibration_routes(ROOT, board_host, SSH, apply_camera_profile))


def monitor():
    """
    @brief Фоновый поток: раз в 3 с проверить связь с платой и запущена ли на ней vo.
    """
    while True:
        try:
            status["usb"] = ping(BOARD["usb"][1])
            status["wifi"] = ping(BOARD["wifi"][1])
            host = board_host()
            vo = False
            if host:
                # timeout — плату могли выдернуть посреди проверки; без него поток висел, а значки застывали
                r = subprocess.run(SSH + [host, "pidof vo; ip -4 addr show usb0; ip -4 addr show wlan0"],
                                   capture_output=True, text=True, timeout=6)
                lines = r.stdout.splitlines()
                vo = bool(lines) and all(p.isdigit() for p in lines[0].split())
                for interface,key in [('usb0','usb_ip'),('wlan0','wifi_ip')]:
                    match = re.search(interface+r':[^\n]*\n(?:.*\n)*?\s+inet ([0-9.]+)',r.stdout)
                    if match:
                        status[key] = match.group(1)
            status["vo"] = vo
        except (subprocess.TimeoutExpired, OSError):
            status["vo"] = False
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
wjob = jobs["sweep"]        # общий слот полётных и прежних синтетических переборов
app.register_blueprint(flight_sweep_routes(wjob))

ACTIONS = {     # кнопка → (подпись, команда)
    "build": ("Сборка для платы (Release)", "BUILD_TYPE=Release ./scripts/build.sh"),
    "build_debug": ("Сборка для платы (Debug)", "./scripts/build.sh"),
    "build_desktop": ("Сборка ПК-стенда", "./desktop/build.sh"),
    "deploy": ("Заливка vo и vo.cfg на плату", "./scripts/deploy.sh"),
    "send_cfg": ("Отправка vo.cfg на плату", "./scripts/send_cfg.sh"),
    # Запись полёта (вкладка «Полёт», scripts/flight.sh, docs/flight.md)
    "flight_install": ("Установка записи полёта на плату", "./scripts/flight.sh install"),
    "flight_on": ("Автозапуск записи: ВКЛ", "./scripts/flight.sh on"),
    "flight_off": ("Автозапуск записи: выкл, запись остановлена", "./scripts/flight.sh off"),
    "flight_start": ("Запись полёта: старт при готовности платы", "./scripts/flight.sh start"),
    "flight_stop": ("Запись полёта: стоп", "./scripts/flight.sh stop"),
}


# ---------------------------------------------------------------------------------------------------------
# Видео с платы: ssh "vo -s" → (запись) → ffmpeg (H.265 → MJPEG) → браузер.
# ---------------------------------------------------------------------------------------------------------
def pause_board_recording(host):
    """@brief Освободить камеру от автозаписи, сохранив автозапуск при следующем включении.
    @param host SSH-псевдоним @return None или текст ошибки.
    """
    try:
        with open(os.path.join(ROOT, "scripts", "board", "flight_control.sh")) as script:
            result = subprocess.run(SSH + [host, "sh -s"], stdin=script, capture_output=True,
                                    text=True, timeout=25)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 'Не удалось остановить запись полёта: '+str(exc)
    if result.returncode:
        return 'Камера не освобождена: '+(result.stderr or result.stdout).strip()
    return None


class Stream:
    """
    @brief Отладочное видео платы в браузере (и, по желанию, в файл video/<имя>.mp4).
    """
    def __init__(self):
        self.ssh = None             ##< процесс ssh с vo -s
        self.ff = None              ##< процесс ffmpeg (H.265 → JPEG-кадры)
        self.frame = None           ##< последний JPEG-кадр
        self.cond = threading.Condition()
        self.info = []              ##< сообщения vo (stderr): статистика раз в секунду и т.п.
        self.rec = None             ##< файл записи H.265 (или None)
        self.rec_path = None        ##< путь без расширения
        self.host = None            ##< через что идёт видео (luckfox-usb / luckfox)
        self.started = 0
        self.control = threading.RLock()  ##< Последовательный запуск/остановка.
        self.pumps = []  ##< Потоки текущего сеанса.

    def running(self):
        return self.ssh is not None and self.ssh.poll() is None

    def start(self, keys, record):
        """@brief Запустить один сеанс; ошибки соединения вернуть в интерфейс."""
        with self.control:
            try:
                return self._start(keys, record)
            except (OSError, subprocess.TimeoutExpired) as exc:
                self._stop()
                return 'Не удалось запустить видео: '+str(exc)

    def _start(self, keys, record):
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
        error = pause_board_recording(host)
        if error:
            return error
        if self.ssh or self.ff:
            self._stop()

        r = subprocess.run([os.path.join(ROOT, "scripts", "send_services.sh"), host],
                           capture_output=True, text=True, timeout=60)
        if r.returncode:
            return "не удалось установить процессы телеметрии: " + r.stderr.strip()
        r = subprocess.run(SCP + [os.path.join(ROOT, "build", "vo"), CFG, host + ":" + REMOTE_DIR + "/"],
                           capture_output=True, text=True, timeout=60)
        if r.returncode != 0:
            return "не удалось скопировать на плату: " + r.stderr.strip()
        self.host, self.info, self.frame, self.started = host, [], None, time.time()
        self.rec = None
        if record:
            name = re.sub(r"[^\w.-]+", "_", record)
            os.makedirs(os.path.join(ROOT, "video"), exist_ok=True)
            self.rec_path = os.path.join(ROOT, "video", name)
            self.rec = open(self.rec_path + ".h265", "wb")
        self.ssh = subprocess.Popen(SSH + [host, "%s/vo -s %s" % (REMOTE_DIR, keys)], stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE)
        # ffmpeg: сырой H.265 на входе, на выходе — JPEG-картинки подряд.
        self.ff = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-fflags", "nobuffer",
                                    "-flags", "low_delay", "-analyzeduration", "500000", "-probesize", "65536", "-f", "hevc", "-i", "pipe:0", "-f", "image2pipe",
                                    "-c:v", "mjpeg", "-q:v", "5", "pipe:1"],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.pumps = [threading.Thread(target=fn, daemon=True) for fn in
                      (self._pump_video, self._pump_jpeg, self._pump_info)]
        for thread in self.pumps:
            thread.start()
        deadline = time.monotonic()+15
        with self.cond:
            while self.frame is None and self.running() and self.ff.poll() is None and time.monotonic()<deadline:
                self.cond.wait(timeout=.2)
        if self.frame is None:
            self._stop()
            return 'Видео не поступает: '+(' / '.join(self.info[-3:]) or 'нет кадров от платы')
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
            if re.match(r"^(vo|frame|stream|camera|h265enc|RK_|VIDIOC|track)", line):
                self.info.append(line)
                if len(self.info) > 500:
                    del self.info[:200]

    def stop(self):
        """@brief Остановить сеанс под блокировкой управления."""
        with self.control:
            return self._stop()

    def _stop(self):
        """
        @brief Остановить vo на плате и всё локальное; запись — упаковать в .mp4.
        @return Пара из признака успеха и сообщения для страницы.
        """
        msg = "остановлено"
        error = pause_board_recording(self.host) if self.host else None
        for p in (self.ssh, self.ff):
            if p and p.poll() is None:
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait(timeout=3)
        for thread in self.pumps:
            thread.join(timeout=2)
        self.pumps = []
        if self.rec:
            self.rec.close()
            self.rec = None
            raw_video = self.rec_path + ".h265"
            if os.path.getsize(raw_video) > 0:
                packed = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                                         "-framerate", "30", "-i", raw_video, "-c", "copy", "-tag:v", "hvc1", self.rec_path + ".mp4"])
                if packed.returncode == 0:
                    os.remove(raw_video)
                    msg = "запись: video/" + os.path.basename(self.rec_path) + ".mp4"
                else:
                    error = (error + ". " if error else "") + "Ошибка упаковки MP4. Исходная запись: " + raw_video
        self.host = None
        self.ssh = self.ff = None
        with self.cond:
            self.cond.notify_all()
        return error is None, error or msg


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
    return render_template("index.html", camera_hfov=cfg_value("cam-hfov", 90.0))


# ---------------------------------------------------------------------------------------------------------
# Полётный контроллер в реальном времени (вкладка «Плата»): vo или mav_test пишут на плате /tmp/mav_live.txt
# 5 раз в секунду; сервер держит ОДНО ssh-соединение, которое читает этот файл, пока страница спрашивает.
# ---------------------------------------------------------------------------------------------------------
MAV_LIVE_SH = """while :; do sample=$(cat /tmp/m01_live 2>/dev/null); read up rest < /proc/uptime;
    model=JC02-1; if [ -f /userdata/grf500.enable ]; then model=GRF-500; fi;
    printf '%s|%s|%s|%s|%s\\n' "$(cat /tmp/mav_live.txt 2>/dev/null)" "$sample" "$up" "$(tr '\\n' ';' 2>/dev/null </tmp/m01_trace)" "$model";
    sleep 0.2; done"""


def m01_snapshot(sample, uptime):
    """@brief Проверяет свежесть измерения по часам платы. @return Дедлайн на ПК и дальность в мм."""
    try:
        stamp, raw = sample.split()
        mm = int(raw)
        age = float(uptime) - float(stamp)
        if -0.011 <= age < 1.5 and (mm == -1 or 0 < mm <= 3276700):
            return time.monotonic() + 1.5 - max(0, age), mm
    except ValueError:
        pass
    return 0, None


class MavLive:
    """
    @brief Чтение живых показаний контроллера с платы: ssh-процесс, последняя строка, когда менялся seq.
    """
    def __init__(self):
        self.proc = None        ##< ssh-процесс с циклом cat (None — не запущен)
        self.host = ""          ##< через что подключён (luckfox-usb / luckfox)
        self.data = {}          ##< последняя разобранная строка (ключ → значение)
        self.last_board_reply = 0.0  ##< последний ответ ssh, даже при молчащих датчиках
        self.trace = []
        self.range_model = ""  ##< Выбранный на плате драйвер UART3.
        self.m01 = (0, None)    ##< срок свежести на ПК и последняя дальность в мм
        self.seq_t = 0          ##< когда последний раз сменился seq (писатель жив), time.time()
        self.asked = 0          ##< когда страница спрашивала последний раз (через 15 с без вопросов — стоп)
        self.lock = threading.Lock()

    def ensure(self):
        """
        @brief Запустить чтение, если не запущено (или плата переключилась USB ↔ Wi-Fi).
        """
        self.asked = time.time()
        host = board_host()
        with self.lock:
            if self.proc and self.proc.poll() is None and self.host == host:
                return
            self.stop_locked()
            if not host:
                return
            self.host = host
            self.proc = subprocess.Popen(SSH + [host, MAV_LIVE_SH], stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, text=True)
            threading.Thread(target=self.reader, args=(self.proc,), daemon=True).start()

    def reader(self, proc):
        """
        @brief Поток: читать строки ssh-процесса; «none» — файла нет (ни vo с контроллером, ни mav_test не идут).
        """
        for line in proc.stdout:
            mav, sep, tail = line.rstrip("\n").partition("|")
            sample, _, rest = tail.partition("|")
            uptime, _, trace = rest.partition("|")
            trace, _, model = trace.partition("|")
            d = dict(p.split("=", 1) for p in mav.split() if "=" in p)
            with self.lock:
                if proc is not self.proc:
                    break
                self.last_board_reply = time.monotonic() if sep else 0.0
                self.trace = list(filter(None, trace.split(";")))
                self.range_model = model
                self.m01 = m01_snapshot(sample, uptime) if sep else (0, None)
                if d.get("seq") != self.data.get("seq"):
                    self.seq_t = time.time()
                self.data = d
            if time.time() - self.asked > 15:   # страница больше не спрашивает — закрыть соединение
                break
        proc.kill()

    def stop_locked(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
        self.proc = None
        self.data = {}
        self.trace = []
        self.range_model = ""  ##< Выбранный на плате драйвер UART3.
        self.m01 = (0, None)
        self.last_board_reply = 0.0

    def get(self):
        """
        @brief Последние показания для страницы.
        @return словарь: ok, source (vo / mav_test / ""), stale (писатель молчит > 2 с) и числа
        """
        self.ensure()
        with self.lock:
            d = dict(self.data)
            trace = self.trace
            model = self.range_model
            deadline, mm = self.m01
            reachable = time.monotonic() - self.last_board_reply < 2.0 and self.last_board_reply > 0
        out = {"ok": bool(d), "host": self.host, "source": d.get("who", ""),
               "stale": bool(d) and time.time() - self.seq_t > 2.0}
        linked = time.monotonic() < deadline
        out["m01"] = {"model": model if reachable else "", "reachable": reachable, "linked": linked, "trace": trace if reachable else [], "mm": mm if linked and mm != -1 else None}
        for k, v in d.items():
            if k != "who":
                try:
                    out[k] = float(v)
                except ValueError:
                    out[k] = v
        return out


mav_live = MavLive()


def cfg_str(key, default):
    """
    @brief Строковое значение «-ключ значение» из vo.cfg (незакомментированная строка), иначе default.
    """
    try:
        m = re.search(r"^-%s\s+(\S+)" % re.escape(key), open(os.path.join(ROOT, "vo.cfg"), encoding="utf-8").read(), re.M)
        return m.group(1) if m else default
    except OSError:
        return default


@app.route("/api/mav/live")
def api_mav_live():
    """
    @brief Живые показания контроллера (крен, тангаж, курс, высота, GPS, счётчики) — см. MavLive.
    """
    if not board_host():
        return jsonify(ok=False, msg="плата не видна")
    return jsonify(mav_live.get())


@app.route("/api/m01/reset", methods=["POST"])
def api_m01_reset():
    """@brief Передать RESET единственному владельцу UART3 и проверить ответ JC02-1."""
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="Плата не видна")
    if cfg_str("mav", "") == "/dev/ttyS3":
        return jsonify(ok=False, msg="UART3 назначен полётному контроллеру")
    cmd = ("if [ -f /userdata/grf500.enable ]; then exit 3; fi; "
           "if ! pidof rangefinder >/dev/null && ! pidof vo >/dev/null; then "
           "/userdata/m01_test </dev/null >/dev/null 2>&1 & fi; "
           "for i in 1 2 3 4 5; do /userdata/rangefinder --reset; rc=$?; "
           '[ "$rc" = 2 ] || exit "$rc"; sleep 0.2; done; exit 2')
    try:
        r = subprocess.run(SSH + [host, cmd], capture_output=True, text=True, timeout=10)
    except (subprocess.TimeoutExpired, OSError):
        return jsonify(ok=False, msg="Не удалось получить ответ платы")
    if r.returncode == 0:
        return jsonify(ok=True, msg="Дальномер подтвердил RESET")
    if r.returncode == 3:
        return jsonify(ok=False, msg="Для GRF-500 команда RESET от JC02-1 отключена")
    if r.returncode == 2:
        return jsonify(ok=False, msg="Служба дальномера не готова к RESET")
    return jsonify(ok=False, msg="Нет подтверждения RESET от дальномера")


@app.route("/api/m01/listen", methods=["POST"])
def api_m01_listen():
    """@brief Запустить диагностику UART3 на две минуты при остановленной vo."""
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="плата не видна")
    if cfg_str("mav", "") == "/dev/ttyS3":
        return jsonify(ok=False, msg="UART3 назначен полётному контроллеру в vo.cfg")
    cmd = ("if pidof vo >/dev/null; then echo vo; "
           "elif pidof rangefinder >/dev/null || pidof m01_test >/dev/null; then echo again; "
           "elif [ -x /userdata/m01_test ]; then /userdata/m01_test </dev/null >/dev/null 2>&1 & echo started; "
           "else echo missing; fi")
    try:
        r = subprocess.run(SSH + [host, cmd], capture_output=True, text=True, timeout=10)
    except (subprocess.TimeoutExpired, OSError):
        return jsonify(ok=False, msg="плата не ответила")
    messages = {"vo": "Дальномер обслуживает отдельный процесс для vo", "again": "Проверка уже запущена",
                "started": "Проверка дальномера запущена на 2 минуты"}
    key = r.stdout.strip()
    return jsonify(ok=key in messages, msg=messages.get(key, "Проверьте связь и залейте свежую сборку на плату"))


@app.route("/api/mav/listen", methods=["POST"])
def api_mav_listen():
    """
    @brief Слушать контроллер 2 минуты без vo: на плате запускается mav_test (порт и скорость — из vo.cfg).
    Если vo уже работает, порт у неё — mav_test сам откажется, показания и так идут от vo.
    """
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="плата не видна")
    dev, baud = cfg_str("mav", "/dev/ttyS0"), cfg_str("mav-baud", "115200")
    if not re.match(r"^/dev/tty\w+$", dev) or not baud.isdigit():
        return jsonify(ok=False, msg="странные -mav / -mav-baud в vo.cfg")
    cmd = ("pidof vo > /dev/null && echo vo || { pidof mav_test > /dev/null && echo again || "
           "{ /userdata/mav_test %s %s 120 > /dev/null 2>&1 & echo started; }; }" % (dev, baud))
    r = subprocess.run(SSH + [host, cmd], capture_output=True, text=True, timeout=15)
    ans = r.stdout.strip()
    msg = {"vo": "vo работает — показания идут от неё", "again": "mav_test уже слушает",
           "started": "mav_test слушает контроллер 2 мин (%s, %s бод)" % (dev, baud)}.get(ans, "ошибка: " + (r.stderr or ans))
    return jsonify(ok=ans in ("vo", "again", "started"), msg=msg)


@app.route("/api/status")
def api_status():
    s = dict(status)
    s["host"] = board_host()
    s["build_vo"] = file_time(os.path.join(ROOT, "build", "vo"))
    s["build_desktop"] = file_time(os.path.join(ROOT, "desktop", "build", "vo_desktop"))
    s["cfg"] = file_time(CFG)
    s["job"] = {"name": job.name, "running": job.running(), "code": job.code}
    if research_state.get('running') and research_state.get('where') == 'board':
        s['job']['running'] = True
    s["jobs"] = {k: {"name": j.name, "running": j.running()} for k, j in jobs.items()}
    s["stream"] = {"running": stream.running(), "host": stream.host,
                   "seconds": int(time.time() - stream.started) if stream.running() else 0,
                   "recording": stream.rec is not None,
                   "last": next((l for l in reversed(stream.info) if l.startswith("frame")), "")}
    return jsonify(s)


@app.route("/api/action/<name>", methods=["POST"])
def api_action(name):
    if research_state.get('running') and research_state.get('where') == 'board':
        return jsonify(ok=False,msg='Плата занята исследованием записи — дождитесь завершения'),409
    if name == "stop_board":        # остановить vo на плате (и видео, если идёт)
        if stream.running():
            ok, msg = stream.stop()
            return jsonify(ok=ok, msg=msg)
        host = board_host()
        if not host:
            return jsonify(ok=False, msg="плата не видна")
        error = pause_board_recording(host)
        return jsonify(ok=error is None, msg=error or "vo остановлена")
    if name == "run":               # запустить vo без видео: статистика раз в секунду — в лог
        host = board_host()
        if not host:
            return jsonify(ok=False, msg="плата не видна")
        keys = (request.json or {}).get("keys", "")
        ok = job.start("vo на плате (без видео)", "./scripts/deploy.sh %s && ssh -o BatchMode=yes %s '%s/vo %s'"
                       % (host, host, REMOTE_DIR, keys.replace("'", "")))
        return jsonify(ok=ok, msg="запущено" if ok else "уже выполняется: " + job.name)
    if name not in ACTIONS:
        return jsonify(ok=False, msg="нет такого действия"), 404
    title, cmd = ACTIONS[name]
    ok = job.start(title, cmd)
    return jsonify(ok=ok, msg="запущено" if ok else "уже выполняется: " + job.name)


# ---------------------------------------------------------------------------------------------------------
# Вкладка «Полёт»: запись полёта на плате (/flights/NNN_ММДД_ЧЧММ: video.h265, flight.bin, vo.log.gz).
# ---------------------------------------------------------------------------------------------------------
FLIGHTS_LOCAL = os.path.join(ROOT, "video", "flights")  # скачанные на ПК полёты
# логи полётного контроллера (.bin, скачанные в QGroundControl) — для сравнения трекера vo с GPS
FC_LOGS = os.environ.get("FC_LOGS", "/mnt/c/Users/q/Desktop/Visual Odometry/Logs_controller")
FC_LOG_RE = re.compile(r"^[\w.-]+\.bin$")                # имя лога контроллера (защита путей)

# Одним ssh-запросом: автозапуск, идёт ли запись, место, и по полёту — кадры, OK, размер видео, есть ли mav.csv.
FLIGHT_STATE_SH = r"""
echo "AUTO $([ -f /userdata/flight.enable ] && echo 1 || echo 0)"
echo "REC $(ps | grep -q [f]light_run.sh && echo 1 || echo 0)"
echo "VO $(pidof vo > /dev/null && echo 1 || echo 0)"
echo "IR_CFG $(awk '$1 ~ /^--?ir-cut$/ {v=$2} $1 ~ /^--?color$/ {v=($2=="0" ? "0" : "auto")} END {print (v=="" ? "0" : v)}' /userdata/vo.cfg)"
if [ -r /userdata/vo.cfg ]; then
    awk 'BEGIN {mode="phase"} {sub(/#.*/, ""); for(i=1;i<=NF;i++) {
        if (value) {mode=$i; value=0} else if ($i ~ /^--?vo-mode$/) value=1
    }} END {print "VO_MODE", value ? "invalid" : (mode=="height" ? "phase" : mode)}' /userdata/vo.cfg
fi
if [ -x /userdata/vo_klt ] && [ -x /userdata/vo_phase ]; then echo "DUAL 1"; else echo "DUAL 0"; fi
if [ -x /userdata/vo_ccorr ]; then echo "CCORR 1"; else echo "CCORR 0"; fi
camera=$(awk '$1 ~ /^--?camera$/ {v=$2} END {print v}' /userdata/vo.cfg)
[ -e /sys/bus/i2c/drivers/imx290/4-001a ] && camera=imx290
echo "CAMERA ${camera:-imx462}"
if [ "$camera" != imx290 ] && pidof vo >/dev/null; then
    echo "IR_REG $(i2ctransfer -f -y 4 w2@0x3b 0x00 0x02 r1 2>/dev/null)"
fi
echo "FREE $(df -m / | awk 'NR==2 {print $4}')"
for p in $(pidof vo); do
    dir=$(tr '\000' '\n' < "/proc/$p/cmdline" 2>/dev/null | awk 'take {print; exit} $0=="-rec" {take=1}')
    case "$dir" in
        /flights/[0-9][0-9][0-9]_????_????)
            echo "ACTIVE ${dir##*/}"
            { [ -s "$dir/video.h265" ] || [ -s "$dir/video.h264" ]; } && echo "VIDEO 1"
            break ;;
    esac
done
set -- /flights/[0-9][0-9][0-9]_*
if [ -d "$1" ]; then
    echo "COUNT $#"
    for dir do echo "NAME ${dir##*/}"; done
else echo "COUNT 0"; fi
tail -6 /flights/flight_run.log 2>/dev/null | tr -d '\000' | sed 's/^/L /'
"""
FLIGHT_INFO_SH = r"""
for d in /flights/[0-9][0-9][0-9]_*; do
    [ -d "$d" ] || continue
    # Большой журнал может занимать сотни МБ. Для списка достаточно начала и хвоста.
    st="0 0 0"; sampled=0
    if [ -f "$d/flight.bin" ]; then
        # До скачивания достаточно итогов из манифеста. Активный сеанс ещё не имеет сводки.
        set -- $(sed -n 's/^flight_summary=//p' "$d/manifest.txt" 2>/dev/null)
        st="0 0 0"; tk="-"; mv=0
        if [ "$#" = 8 ]; then
            st="$1 $2 $3"; tk="$4 $5 $6 $7"
            if [ "$8" = 1 ]; then mv=-1; fi
        fi
        sz=$(ls -l "$d/video.h265" 2>/dev/null | awk '{print $5}')
        camera=$(awk '$1 ~ /^--?camera$/ {v=$2} END {print v}' "$d/vo.cfg" 2>/dev/null)
        echo "F ${d##*/} $st ${sz:-0} $mv $tk ${camera:-imx462} bin"
        continue
    fi
    if [ -s "$d/frames.csv" ]; then
        first=$(head -c 8192 "$d/frames.csv" | awk -F, 'NR==2 {print $2;exit}')
        if [ "$(ls -ln "$d/frames.csv" | awk '{print $5}' )" -gt 1048576 ]; then sampled=1; fi
        st=$(
            if [ "$sampled" = 1 ]; then tail -c 65536 "$d/frames.csv"; else cat "$d/frames.csv"; fi |
            awk -F, -v first="$first" 'NR>1 && $1~/^[0-9]+$/ && $2~/^[0-9]+([.][0-9]+)?$/ && $4~/^(OK|LOST|PRED)$/ {
                n++; t=$2; if ($4=="OK") k++
            } END {printf "%d %d %.1f", n, k, (n && t>=first ? t-first : 0)}'
        )
    fi
    video="$d/video.h265"
    [ -f "$video" ] || video="$d/video.h264"
    sz=$(ls -l "$video" 2>/dev/null | awk '{print $5}')
    mv=0
    if [ -s "$d/mav.csv" ]; then
        if [ "$(ls -ln "$d/mav.csv" | awk '{print $5}' )" -gt 1048576 ]; then mv=-1; else mv=$(wc -l < "$d/mav.csv"); fi
    fi
    hf=$(head -1 $d/track.csv 2>/dev/null | sed -n 's/.*hfov_deg=\([0-9.]*\).*/\1/p')
    tk=$(tail -c 8192 "$d/track.csv" 2>/dev/null | tail -1 | awk -F, -v hf="${hf:-0}" 'NF>=5 && $3+0==$3 {printf "%.1f %.1f %.1f %s", $3, $4, $5, hf}')
    camera=$(awk '$1 ~ /^--?camera$/ {v=$2} END {print v}' "$d/vo.cfg" 2>/dev/null)
    echo "F $(basename $d) ${st:-0 0 0} ${sz:-0} $mv ${tk:--} ${camera:-imx462} $sampled"
done
""" + FLIGHT_STATE_SH


SAVE_VO_MODE_SH = """set -eu
[ "$mode" != ccorr ] || [ -x /userdata/vo_ccorr ] || exit 4
[ "$mode" != klt ] || { [ -x /userdata/vo_phase ] && [ -x /userdata/vo_klt ]; } || exit 4
cfg=/userdata/vo.cfg
tmp=$(mktemp "${cfg}.XXXXXX")
trap 'rm -f "$tmp"' EXIT
cat > "$tmp"
read_hash=$(sha256sum "$cfg")
[ "${read_hash%% *}" = "$expected" ] || exit 3
if ! cmp -s "$tmp" "$cfg"; then mv "$tmp" "$cfg"; sync; fi
"""


def with_vo_mode(text, mode):
    """@brief Обновить ключи выбора трекера, сохранив комментарии и остальные настройки."""
    tokens = [m for m in re.finditer(r"#[^\n]*|[^\s#]+", text) if not m[0].startswith("#")]
    keys = [i for i, tok in enumerate(tokens) if tok[0] in ("-vo-mode", "--vo-mode")]
    if not keys:
        return text + ("" if not text or text.endswith("\n") else "\n") + f"-vo-mode {mode}\n"
    for i in reversed(keys):
        if i + 1 < len(tokens) and not tokens[i + 1][0].startswith("-"):
            start, end = tokens[i + 1].span()
            text = text[:start] + mode + text[end:]
        else:
            end = tokens[i].end()
            text = text[:end] + " " + mode + text[end:]
    return text


@app.post("/api/flight/vo-mode")
def api_flight_vo_mode():
    """@brief Сохранить метод следующего запуска на плате и в локальной копии vo.cfg."""
    data = request.get_json(silent=True)
    mode = data.get("mode") if isinstance(data, dict) else None
    if mode not in ("phase", "klt", "ccorr"):
        return jsonify(ok=False, msg="Выберите ФК, KLT или кросс-корреляцию"), 400
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="Плата недоступна"), 503
    cfg = Path(CFG)
    tmp = cfg.with_suffix(".vo-mode.tmp")
    with CFG_LOCK:
        try:
            original = subprocess.run(SSH + [host, "cat /userdata/vo.cfg"], capture_output=True,
                                      check=True, timeout=8).stdout
            updated = with_vo_mode(original.decode(), mode).encode()
            local = with_vo_mode(cfg.read_bytes().decode(), mode).encode()
            tmp.write_bytes(local)
            # Конфиги ПК и платы могут различаться. На плате подменяем только прочитанную версию.
            checksum = hashlib.sha256(original).hexdigest()
            save = f"expected={checksum}\nmode={mode}\n" + SAVE_VO_MODE_SH
            result = subprocess.run(SSH + [host, save], input=updated, capture_output=True, timeout=15)
            if result.returncode == 4:
                return jsonify(ok=False, msg="Установите выбранный трекер на плату."), 409
            if result.returncode == 3:
                return jsonify(ok=False, msg="Настройки платы изменились. Повторите выбор."), 409
            result.check_returncode()
            tmp.replace(cfg)
        except (OSError, UnicodeError, subprocess.SubprocessError):
            return jsonify(ok=False, msg="Не удалось подтвердить сохранение на плате и ПК. Обновите состояние."), 503
        finally:
            tmp.unlink(missing_ok=True)
    return jsonify(ok=True, mode=mode, msg="Выбор сохранён для следующего запуска VO.")


@app.post("/api/flight/ir-cut")
def api_flight_ir_cut():
    """@brief Сохранить выбранный режим на ПК и плате; у работающей камеры проверить регистр."""
    data = request.get_json(silent=True)
    enabled = data.get("enabled") if isinstance(data, dict) else None
    if type(enabled) is not bool:
        return jsonify(ok=False, msg="Выберите положение ИК-фильтра"), 400
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="Плата недоступна"), 503
    value = str(int(enabled))
    with CFG_LOCK:
        try:
            cfg = Path(CFG)
            original = cfg.read_text(encoding="utf-8")
            updated = write_cfg(original, {"-ir-cut": value, "--ir-cut": value})
            camera_keys = re.findall(r"^--?(color|ir-cut)[ \t]", updated, re.M)
            if not camera_keys or camera_keys[-1] != "ir-cut":
                updated += "-ir-cut " + value + "\n"
            with open(os.path.join(ROOT, "scripts/board/flight_ir_cut.sh")) as script:
                result = subprocess.run(SSH + [host, "sh -s -- " + value], stdin=script,
                                        capture_output=True, text=True, timeout=15)
            lines = result.stdout.splitlines()
            if "unsupported" in lines:
                return jsonify(ok=False, msg="Команда ИК-фильтра VEYE доступна только для камеры IMX462."), 409
            if "saved" not in lines:
                return jsonify(ok=False, msg="Плата не подтвердила сохранение vo.cfg"), 503
            cfg.write_text(updated, encoding="utf-8")
        except (OSError, subprocess.TimeoutExpired):
            return jsonify(ok=False, msg="Не удалось подтвердить сохранение на ПК и плате. Обновите состояние."), 503
    if result.returncode:
        return jsonify(ok=False, msg="Режим сохранён для запуска. Камера не подтвердила переключение по I²C."), 503
    return jsonify(ok=True, msg="Режим сохранён. " + ("Камера подтвердила переключение." if "applied" in lines
                                                   else "Будет применён при запуске VO."))


@app.route("/api/flight/info")
def api_flight_info():
    """
    @brief Состояние записи полёта на плате и список полётов на ней.
    """
    live = request.args.get("live") == "1"
    preferred = board_host()
    # Индикатор ping может запаздывать. Доступность для списка проверяет сам SSH.
    hosts = list(dict.fromkeys(h for h in (preferred, BOARD["usb"][0], BOARD["wifi"][0]) if h))
    for host in hosts:
        try:
            r = subprocess.run(SSH + [host, "sh -s"], input=FLIGHT_STATE_SH if live else FLIGHT_INFO_SH,
                               capture_output=True, text=True, timeout=8 if live else 30)
        except subprocess.TimeoutExpired:
            return jsonify(ok=False, msg="Истекло время получения данных с платы"), 503
        except OSError:
            continue
        if r.returncode == 255:
            continue
        if r.returncode or "COUNT " not in r.stdout:
            return jsonify(ok=False, msg="Не удалось получить состояние с платы"), 503
        break
    else:
        return jsonify(ok=False, msg="Нет SSH-соединения с платой по USB и Wi-Fi"), 503
    out = {"ok": True, "host": host, "flights": [], "names": [], "log": []}
    for line in r.stdout.splitlines():
        p = line.split(" ", 1)
        if len(p) < 2:
            continue
        if p[0] in ("AUTO", "REC", "VO", "VIDEO", "DUAL", "CCORR"):
            out[p[0].lower()] = p[1].strip() == "1"
        elif p[0] in ("IR_CFG", "IR_REG", "CAMERA", "VO_MODE"):
            out[p[0].lower()] = p[1].strip()
        elif p[0] == "ACTIVE" and BOARD_FLIGHT.fullmatch(p[1]):
            out["active"] = p[1]
        elif p[0] == "NAME" and BOARD_FLIGHT.fullmatch(p[1]):
            out["names"].append(p[1])
        elif p[0] == "COUNT":
            out["count"] = int(p[1])
        elif p[0] == "FREE":
            out["free_mb"] = int(p[1]) if p[1].strip().isdigit() else 0
        elif p[0] == "F":
            f = p[1].split()
            if len(f) >= 6 and BOARD_FLIGHT.fullmatch(f[0]):
                kind = f.pop()
                sampled = kind == "1"
                n, ok = int(f[1]), int(f[2])
                fl = {"name": f[0], "binary": kind == "bin", "frames": None if sampled else n, "sampled": sampled, "ok_pct": round(100.0 * ok / n, 1) if n else 0,
                      "dur": float(f[3]), "video_mb": round(int(f[4]) / 1048576, 1),
                      "mav_lines": None if int(f[5]) < 0 else max(0, int(f[5]) - 1)}
                if len(f) >= 9:     # трекер: X, Y (м от старта) и пройденный путь — по последней строке track.csv
                    sc = 1.0        # пересчёт под текущий угол обзора vo.cfg (метры ∝ tg(угол/2))
                    hf_rec, hf_now = float(f[9]) if len(f) >= 10 else 0.0, camera_hfov(f[-1])
                    if hf_rec > 0 and abs(hf_rec - hf_now) > 0.01:
                        sc = math.tan(math.radians(hf_now) / 2) / math.tan(math.radians(hf_rec) / 2)
                    fl["track"] = {"x": sc * float(f[6]), "y": sc * float(f[7]), "dist": sc * float(f[8])}
                out["flights"].append(fl)
        elif p[0] == "L":
            txt = p[1].replace("\x00", "")     # нули в журнале — след выдернутого питания (хвост файла не успел записаться)
            if txt.strip():
                out["log"].append(txt)
    return jsonify(out)


@app.route("/api/flight/log")
def api_flight_log():
    """
    @brief Текст журнала: ?name=NNN_… — vo.log этого полёта (последние 300 строк); без name — flight_run.log.
    """
    name = request.args.get("name", "")
    if name and not LOCAL_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="плохое имя полёта"), 400
    local = os.path.join(FLIGHTS_LOCAL, name, "vo.log") if name else ""
    if local and os.path.exists(local):      # скачанный полёт — журнал с ПК (плата может быть не видна)
        from collections import deque
        with open(local, encoding="utf-8", errors="replace") as log:
            lines = deque(log, maxlen=300)
        status = Path(local).with_name("status.log")
        if status.is_file():
            with status.open(encoding="utf-8", errors="replace") as stream:
                lines.extendleft(reversed(deque(stream, maxlen=max(0, 300 - len(lines)))))
        return jsonify(ok=True, text="".join(lines))
    if name and not BOARD_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="У скачанной записи нет vo.log")
    host = board_host()
    if not host:
        return jsonify(ok=False, msg="плата не видна")
    path = "/flights/%s/vo.log" % name if name else "/flights/flight_run.log"
    command = f"if [ -f {path}.gz ]; then gzip -dc {path}.gz | tail -300; else tail -300 {path}; fi"
    r = subprocess.run(SSH + [host, command], capture_output=True, text=True, timeout=30)
    return jsonify(ok=r.returncode == 0, text=r.stdout or r.stderr)


@app.route("/api/flight/data")
def api_flight_data():
    """
    @brief Данные полёта для графиков: каждая 5-я строка frames.csv (?name=NNN_…, с платы или скачанного на ПК).
    """
    name = request.args.get("name", "")
    if not LOCAL_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="плохое имя полёта"), 400
    local = os.path.join(FLIGHTS_LOCAL, name, "frames.csv")
    if os.path.exists(local):
        lines = open(local, encoding="utf-8", errors="replace").read().splitlines()
        text = "\n".join([lines[0]] + lines[1::5]) if lines else ""
    else:
        if not BOARD_FLIGHT.fullmatch(name):
            return jsonify(ok=False, msg="У скачанной записи нет frames.csv")
        host = board_host()
        if not host:
            return jsonify(ok=False, msg="плата не видна, а на ПК этого полёта нет")
        r = subprocess.run(SSH + [host, "awk 'NR==1 || NR%%5==2' /flights/%s/frames.csv" % name],
                           capture_output=True, text=True, timeout=120)
        text = r.stdout
    rows = list(csv.DictReader(io.StringIO(text)))
    num = lambda v: float(v) if v not in ("", None) else None
    cols = ["t", "x", "y", "points", "inliers", "noise", "roll_deg", "pitch_deg", "alt_rel_m", "ms_vo"]
    out = {c: [num(r.get(c)) for r in rows] for c in cols}
    out["mode"] = [r.get("mode", "") for r in rows]
    if out["t"] and out["t"][0] is not None:
        t0 = out["t"][0]
        out["t"] = [round(v - t0, 2) if v is not None else None for v in out["t"]]
    return jsonify(ok=True, name=name, n=len(rows), **out)


def cfg_value(key, default):
    """
    @brief Число из vo.cfg (строка «-ключ значение»), если её нет — default.
    """
    try:
        m = re.search(r"^-%s\s+([-\d.]+)" % re.escape(key), open(os.path.join(ROOT, "vo.cfg"), encoding="utf-8").read(), re.M)
        return float(m.group(1)) if m else default
    except OSError:
        return default


def camera_hfov(model):
    """@brief Угол объектива соответствующего профиля камеры в настройках платы."""
    return cfg_value("cam-hfov-imx290", 83.0) if model == "imx290" else cfg_value("cam-hfov", 90.0)


def track_from_frames(text):
    """
    @brief Маршрут в метрах из frames.csv (для полётов, записанных до track.csv) — тот же расчёт, что в vo
    (track_update): приращение пути vo в пикселях × (высота контроллера + h0) / f; f — из угла обзора в vo.cfg.
    @param text содержимое frames.csv
    @return (строки как в track.csv: словари t, mode, x_m, y_m, dist_m, h_m, h_src; параметры расчёта)
    """
    hfov, h0, alt = cfg_value("cam-hfov", 90.0), cfg_value("track-h0", 0.3), cfg_value("track-alt", 100.0)
    f = 1920 / 2.0 / math.tan(math.radians(hfov) / 2)
    rows, have, px, py, x, y, dist = [], False, 0.0, 0.0, 0.0, 0.0, 0.0
    for i, r in enumerate(csv.DictReader(io.StringIO(text))):
        try:
            X, Y = float(r["x"]), float(r["y"])
        except (KeyError, ValueError, TypeError):
            continue
        a = r.get("alt_rel_m") or ""
        h, src = (float(a) + h0, "mav") if a else (alt, "cfg")
        h = max(h, 0.1)
        k = h / f
        if not have:
            px, py, have = X, Y, True
        dx, dy = (X - px) * k, -(Y - py) * k
        px, py = X, Y
        x, y, dist = x + dx, y + dy, dist + math.hypot(dx, dy)
        if i % 3 == 0:
            rows.append({"t": r.get("t"), "mode": r.get("mode", ""), "x_m": x, "y_m": y, "dist_m": dist,
                         "h_m": h, "h_src": src})
    return rows, {"hfov_deg": hfov, "h0_m": h0, "alt_default_m": alt, "frame_w": 1920}


@app.route("/api/flight/track")
def api_flight_track():
    """
    @brief Маршрут полёта в метрах (?name=NNN_…): по track.csv (его пишет vo на плате), а если его нет (старые
    полёты) — пересчёт из frames.csv с настройками из vo.cfg. Сервер прореживает точки (≤ 3000) и считает итоги:
    пройденный путь, смещение от старта в конце, наибольшее удаление, высоты.
    """
    name = request.args.get("name", "")
    if not LOCAL_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="плохое имя полёта"), 400

    def read(fname):
        """Файл полёта: скачанный на ПК, иначе с платы по ssh; None — нет."""
        local = os.path.join(FLIGHTS_LOCAL, name, fname)
        if os.path.exists(local):
            return open(local, encoding="utf-8", errors="replace").read()
        if not BOARD_FLIGHT.fullmatch(name):
            return None
        host = board_host()
        if not host:
            return None
        r = subprocess.run(SSH + [host, "cat /flights/%s/%s" % (name, fname)], capture_output=True, text=True,
                           timeout=120)
        return r.stdout if r.returncode == 0 and r.stdout else None

    text, source, params = read("track.csv"), "track.csv", {}
    if text:
        lines = text.splitlines()
        for ln in lines:            # строка параметров «# hfov_deg=90.0 h0_m=0.30 …»
            if ln.startswith("#"):
                params.update({k: float(v) for k, v in (p.split("=") for p in ln[1:].split() if "=" in p)})
        rows = list(csv.DictReader(io.StringIO("\n".join(ln for ln in lines if not ln.startswith("#")))))
    else:
        frames = read("frames.csv")
        if not frames:
            return jsonify(ok=False, msg="нет ни track.csv, ни frames.csv (плата не видна?)")
        rows, params = track_from_frames(frames)
        source = "frames.csv (пересчёт по vo.cfg)"

    def num(v):
        try:
            value = float(v)
            return value if math.isfinite(value) else None
        except (TypeError, ValueError):
            return None
    # Угол обзора в vo.cfg мог смениться после записи (например, его измерили): метры ∝ tg(угол/2) — пересчитываем.
    models = re.findall(r"^\s*--?camera[ \t]+(\w+)", read("vo.cfg") or "", re.M)
    hf_rec, hf_now = params.get("hfov_deg"), camera_hfov(models[-1] if models else "imx462")
    sc = 1.0
    if hf_rec and abs(hf_rec - hf_now) > 0.01:
        sc = math.tan(math.radians(hf_now) / 2) / math.tan(math.radians(hf_rec) / 2)
        source += " · пересчитано: угол %g° → %g° (×%.3f)" % (hf_rec, hf_now, sc)
        params["hfov_deg"] = hf_now
    pts = [(num(r.get("t")), sc * num(r.get("x_m")) if num(r.get("x_m")) is not None else None,
            sc * num(r.get("y_m")) if num(r.get("y_m")) is not None else None,
            sc * num(r.get("dist_m")) if num(r.get("dist_m")) is not None else None, num(r.get("h_m")),
            r.get("mode", ""), r.get("h_src", "")) for r in rows]
    pts = [p for p in pts if None not in p[:4]]
    if not pts:
        return jsonify(ok=False, msg="в файле трекера нет строк")
    t0 = pts[0][0]
    far = max(pts, key=lambda p: math.hypot(p[1], p[2]))
    last = pts[-1]
    heights = [p[4] for p in pts if p[4] is not None]
    summary = {"dur": round(last[0] - t0, 1), "dist": round(last[3], 1), "end_x": round(last[1], 1),
               "end_y": round(last[2], 1), "end_r": round(math.hypot(last[1], last[2]), 1),
               "far_r": round(math.hypot(far[1], far[2]), 1), "far_t": round(far[0] - t0, 1),
               "h_max": round(max(heights), 1) if heights else None,
               "mav_pct": round(100.0 * sum(1 for p in pts if p[6] in ("mav", "fc_relative")) / len(pts), 1),
               "lost_pct": round(100.0 * sum(1 for p in pts if p[5] == "LOST") / len(pts), 1)}
    step = max(1, len(pts) // 3000)         # прореживание — в браузер не больше ~3000 точек
    sel = pts[::step] + ([last] if (len(pts) - 1) % step else [])
    return jsonify(ok=True, name=name, source=source, params=params, summary=summary,
                   t=[round(p[0] - t0, 2) for p in sel], x=[round(p[1], 2) for p in sel],
                   y=[round(p[2], 2) for p in sel], h=[round(p[4], 2) if p[4] is not None else None for p in sel], mode=[p[5] for p in sel])


@app.route("/api/flight/get", methods=["POST"])
def api_flight_get():
    """
    @brief Скачать полёт с платы в video/flights/ (+ video.mp4) — долго по Wi-Fi, лучше по USB.
    """
    name = (request.json or {}).get("name", "")
    if not BOARD_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="плохое имя полёта"), 400
    ok = job.start("Скачивание полёта " + name, ["./scripts/flight.sh", "get", name])
    return jsonify(ok=ok, msg="скачивание запущено" if ok else "уже выполняется: " + job.name)


@app.route("/api/flight/delete", methods=["POST"])
def api_flight_delete():
    """
    @brief Удалить полёт с платы ({"name": "NNN_…"}) или все ({"all": true}) — ./scripts/flight.sh rm.
    Полёт, который пишется прямо сейчас, сценарий не трогает. Скачанные на ПК копии остаются.
    """
    body = request.json or {}
    if body.get("all"):
        arg = "all"
    else:
        name = body.get("name", "")
        if not BOARD_FLIGHT.fullmatch(name):
            return jsonify(ok=False, msg="плохое имя полёта"), 400
        arg = str(int(name[:3]))
    r = subprocess.run(["./scripts/flight.sh", "rm", arg], cwd=ROOT, capture_output=True, text=True, timeout=120)
    out = (r.stdout + r.stderr).strip()
    return jsonify(ok=r.returncode == 0, msg=out.splitlines()[-1] if out else "нет ответа платы", text=out)


@app.post("/api/flight/local/delete")
def api_flight_local_delete():
    """@brief Удалить одну скачанную папку полёта вместе с видео, логами и отчётами.
    @return JSON с результатом удаления локальной копии.
    """
    body = request.get_json(silent=True)
    name = body.get("name") if isinstance(body, dict) else None
    if not isinstance(name, str) or not LOCAL_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="Укажите имя одной скачанной записи"), 400
    path = Path(FLIGHTS_LOCAL) / name
    with job.lock:
        if job.running() and (name in job.proc.args or str(Path("video/flights") / name) in job.proc.args
                              or "Downloaded to video/flights/" + name in job.lines):
            return jsonify(ok=False, msg="Дождитесь окончания обработки этой записи"), 409
        if path.is_symlink() or not path.is_dir():
            return jsonify(ok=False, msg="Локальная папка полёта не найдена"), 404
        try:
            shutil.rmtree(path)
        except OSError as exc:
            return jsonify(ok=False, msg=f"Ошибка удаления с ПК: {exc}"), 500
    return jsonify(ok=True, msg="Запись удалена с ПК")


@app.route("/api/flight/render", methods=["POST"])
def api_flight_render():
    """
    @brief (Пере)собрать отладочное видео скачанного полёта: ./scripts/flight.sh render N (flight_render).
    """
    name = (request.json or {}).get("name", "")
    if not LOCAL_FLIGHT.fullmatch(name):
        return jsonify(ok=False, msg="плохое имя полёта"), 400
    ok = job.start("Отладочное видео полёта " + name, ["./scripts/flight.sh", "render", name])
    return jsonify(ok=ok, msg="сборка идёт — ход в логе на вкладке «Плата»" if ok else "уже выполняется: " + job.name)


@app.route("/api/fclogs")
def api_fclogs():
    """
    @brief Логи контроллера (.bin) в папке FC_LOGS — новые сверху: имя, размер, время.
    """
    out = []
    for f in sorted(glob.glob(os.path.join(FC_LOGS, "*.bin")), key=os.path.getmtime, reverse=True):
        out.append({"name": os.path.basename(f), "size_mb": round(os.path.getsize(f) / 1048576, 1), "time": file_time(f)})
    return jsonify(dir=FC_LOGS, logs=out)


@app.route("/api/flight/compare", methods=["POST"])
def api_flight_compare():
    """
    @brief Построить сравнение трекера vo с GPS контроллера: tools/track_compare.py ПОЛЁТ [ЛОГ.bin] →
    video/flights/ПОЛЁТ/track_compare.html (открывается кнопкой «Сравнение с GPS»).
    """
    body = request.json or {}
    name, log = body.get("name", ""), body.get("log", "")
    if not LOCAL_FLIGHT.fullmatch(name) or (log and not FC_LOG_RE.fullmatch(log)):
        return jsonify(ok=False, msg="плохое имя полёта или лога"), 400
    py = os.path.join(ROOT, "tools", "webui", ".venv", "bin", "python")
    cmd = [py, "tools/track_compare.py", os.path.join("video", "flights", name)]
    if log:
        path = os.path.join(FC_LOGS, log)
        if not os.path.isfile(path):
            return jsonify(ok=False, msg="нет файла " + path), 404
        cmd.append(path)
    ok = job.start("Сравнение с GPS " + name, cmd)
    return jsonify(ok=ok, msg="строю сравнение (лог читается ~1 мин) — ход в логе на вкладке «Плата»" if ok
                   else "уже выполняется: " + job.name)


def replay_reports(name):
    """@brief Собирает доступные отчёты повтора, не меняя каталог записи.
    @param name Проверенное локальное имя полёта.
    @return Словарь вариантов с подписью и путём к автономному HTML.
    """
    flight = Path(FLIGHTS_LOCAL) / name
    reports = {}
    # Результаты эксперимента относятся только к этой записи. Пути задаёт сервер.
    if name == "2026-12-10_17-16-13__003_0101_1200" and flight.is_dir():
        root = Path(LOG_DIR) / "goal_3pct"
        reports["pc"] = ("ПК · эксперимент с IMU0", root / "hybrid_6of6/index.html")
        reports["board"] = ("RV1106 · с гироскопом", root / "reports/gyro_board_all/index.html")
    reports["original"] = ("RV1106 · исходный повтор", flight / "board_replay_compare.html")
    return {key: item for key, item in reports.items() if item[1].is_file()}


@app.route("/flightfile/<name>/<fname>")
def flight_file(name, fname):
    """
    @brief Файлы скачанного полёта для браузера: видео для проигрывателя (с перемоткой — Range поддерживает Flask)
    и страницы сравнения с GPS из video/flights/NNN_ММДД_ЧЧММ/; имена файлов ограничены списком.
    """
    if not LOCAL_FLIGHT.fullmatch(name) or fname not in (
            "video.mp4", "video_debug.mp4", "track_compare.html", "trajectory_compare.html", "board_replay_compare.html"):
        return "", 404
    if fname == "board_replay_compare.html":
        reports = replay_reports(name)
        key = request.args.get("view", next(iter(reports), None))
        if key not in reports:
            return "", 404
        if len(reports) > 1 and "raw" not in request.args:
            return render_template("replay_reports.html", reports=reports, selected=key)
        path = reports[key][1]
        return send_from_directory(path.parent, path.name, conditional=True)
    return send_from_directory(os.path.join(FLIGHTS_LOCAL, name), fname, conditional=True)


@app.route("/api/flight/local")
def api_flight_local():
    """
    @brief Скачанные на ПК полёты (video/flights/): есть ли mp4, размер.
    """
    out = []
    for d in sorted(glob.glob(os.path.join(FLIGHTS_LOCAL, "*")), reverse=True):
        name = os.path.basename(d)
        if not LOCAL_FLIGHT.fullmatch(name) or not os.path.isdir(d):
            continue
        mp4 = os.path.join(d, "video.mp4")
        reports = replay_reports(name)
        out.append({"name": name, "mp4": mp4 if os.path.exists(mp4) else "",
                    "debug": os.path.exists(os.path.join(d, "video_debug.mp4")),   # отладочное видео собрано
                    "points": os.path.exists(os.path.join(d, "points.bin")),       # есть из чего собрать
                    "compare": os.path.exists(os.path.join(d, "track_compare.html")),  # сравнение с GPS построено
                    "board_replay": bool(reports),
                    "pc_replay": "pc" in reports,
                    "board_gps": has_board_gps(os.path.join(d, "gps_track.csv")),
                    "mav": os.path.exists(os.path.join(d, "mav.csv")),             # без mav.csv не свести время с логом
                    "size_mb": round(sum(os.path.getsize(f) for f in glob.glob(d + "/*")) / 1048576, 1),
                    "time": (f"{name[8:10]}.{name[5:7]} {name[11:13]}:{name[14:16]}:{name[17:19]}"
                             if "__" in name else file_time(d))})
    return jsonify(out)


@app.route("/api/job")
def api_job():
    since = int(request.args.get("since", 0))
    j = jobs.get(request.args.get("kind", "action"), job)
    return jsonify(name=j.name, kind=j.kind, running=j.running(), code=j.code, total=len(j.lines),
                   lines=j.lines[since:])


@app.route("/api/stream/start", methods=["POST"])
def api_stream_start():
    if research_state.get('running') and research_state.get('where') == 'board':
        return jsonify(ok=False,msg='Плата занята исследованием записи'),409
    d = request.json or {}
    err = stream.start(d.get("keys", "").replace("'", ""), d.get("record", ""))
    return jsonify(ok=err is None, msg=err or "видео запущено")


@app.route("/api/stream/stop", methods=["POST"])
def api_stream_stop():
    ok, msg = stream.stop()
    return jsonify(ok=ok, msg=msg)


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
    with CFG_LOCK:
        return save_board_cfg()


def save_board_cfg():
    """@brief Записать настройки платы под общей блокировкой CFG_LOCK."""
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


@app.post("/api/stand/lap")
def stand_lap():
    """@brief Длина базовой восьмёрки в пикселях камеры по ещё не сохранённым полям формы."""
    data = request.get_json(silent=True) or {}
    src = data.get("source")
    if not any(item["path"] == src for item in sources()):
        return jsonify(msg="Выберите снимок для расчёта кругов."), 400
    geometry = data.get("geometry", {})
    args = [os.path.join(ROOT, "desktop/build/vo_desktop"), src, "--lap-plan"]
    try:
        for key in ("-w", "-h", "--scale", "--fov", "--crop", "--size", "--yaw-follow",
                    "--rot", "--bank", "--tilt", "--shake", "--shake-rot"):
            value = geometry[key]
            if key == "--crop":
                valid = re.fullmatch(r"\d{1,6}(,\d{1,6}){3}", value)
            elif key in ("-w", "-h", "--yaw-follow"):
                valid = value in ("0", "1") if key == "--yaw-follow" else (
                    re.fullmatch(r"\d{1,6}", value) and int(value) >= 2)
            else:
                number = float(value)
                valid = math.isfinite(number) and re.fullmatch(r"[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?", value)
                if key in ("--scale", "--size"):
                    valid = valid and number > 0
                if key == "--fov":
                    valid = valid and 0 < number < 180
            if not valid:
                raise ValueError(key)
            args.extend((key, value))
        result = subprocess.run(args, capture_output=True, text=True, timeout=5)
        if result.returncode:
            return jsonify(msg="Для этой геометрии восьмёрка не помещается на снимке."), 400
        length = float(result.stdout)
        if not math.isfinite(length) or length <= 0:
            raise ValueError("геометрия")
    except (KeyError, TypeError, ValueError):
        return jsonify(msg="Проверьте размеры кадра, масштаб, обрезку и углы."), 400
    except (OSError, subprocess.TimeoutExpired):
        return jsonify(msg="Калькулятор недоступен. Проверьте сборку ПК-стенда."), 503
    return jsonify(length_px=length)


@app.route("/api/stand/run", methods=["POST"])
def api_stand_run():
    """
    @brief Запустить стенд: ВСЕ настройки — из vo_desktop.cfg, снимок — выбранный в галерее, плюс режим.
    Тело: {"source": путь, "where": "pc"|"model"|"board", "gui": bool, "realtime": bool}
    """
    d = request.json or {}
    if d.get('where') == 'board' and research_state.get('running') and research_state.get('where') == 'board':
        return jsonify(ok=False,msg='Плата занята исследованием записи'),409
    src = d.get("source", "")
    if src and not os.path.exists(src):
        return jsonify(ok=False, msg="нет файла " + src)
    camera = d.get("where") == "model" or (d.get("where") == "board" and d.get("realtime"))
    keys = "--realtime 1" if camera else "--realtime 0"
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
        name = "Стенд: ПК с моделью времени Luckfox" if camera else "Стенд: трекер на ПК"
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
                     (r"RV1106 estimated tracker time: ([\d.]+) ms avg", "model_ms"),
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
# Документация. Имя файла сохраняет публичный адрес #docs/имя при переносе в раздел.
DOCS_DIR = Path(ROOT) / "docs"
DOCS_SECTIONS = {".": "Справочник", "research": "Исследования", "archive": "Архив"}
DOCS_ORDER = ["README", "flight", "rangefinderJC02", "board", "vo_simple", "algorithm", "system",
              "stream_pipeline", "flight_research", "findings", "journal"]


def doc_paths():
    """@brief Возвращает документы известных разделов по уникальному имени без расширения."""
    return {p.stem: p for folder in DOCS_SECTIONS for p in sorted((DOCS_DIR / folder).glob("*.md"))}


@app.route("/api/docs")
def api_docs():
    """@brief Возвращает заголовки, относительные пути и разделы в порядке навигации."""
    docs = doc_paths()
    out = []
    for name in dict.fromkeys([*DOCS_ORDER, *docs]):
        if name not in docs:
            continue
        p = docs[name]
        with p.open(encoding="utf-8") as f:
            title = next((line[2:].strip() for line in f if line.startswith("# ")), name)
        relative = p.relative_to(DOCS_DIR)
        out.append({"name": name, "title": title, "time": file_time(p), "path": str(relative),
                    "section": DOCS_SECTIONS[str(relative.parent)]})
    return jsonify(out)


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
    docs = doc_paths()
    # Старая закладка на первоначальный эскиз ведёт к действующему объяснению.
    p = docs.get("vo_simple" if name == "vo_algorithm" else name)
    if p is None:
        return jsonify(ok=False, html="<p>нет такого документа</p>")
    html = markdown.markdown(md_fix_lists(p.read_text(encoding="utf-8")),
                             extensions=["tables", "fenced_code", "sane_lists"])

    def doc_href(match):
        """@brief Связывает относительную Markdown-ссылку с адресом вкладки."""
        target = (p.parent / match[1]).resolve()
        if target == docs.get(target.stem):
            return f'href="#docs/{target.stem}"'
        return match[0]

    html = re.sub(r'href="([.\w/-]+\.md)"', doc_href, html)
    html = html.replace('src="img/', 'src="/docs/img/')
    return jsonify(ok=True, name=p.stem, html=html, time=file_time(p))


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
