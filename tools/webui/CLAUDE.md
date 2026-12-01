# tools/webui — веб-интерфейс (Flask)

Запуск: `./scripts/webui.sh` → http://localhost:8080 (создаёт `.venv` с flask, markdown; там же numpy для анализа).
Описание для пользователя — `docs/system.md`. Сервер ничего не считает сам: запускает скрипты/программы, читает вывод,
логи и CSV.

## Устройство

- `app.py` — всё серверное: опрос платы (поток `monitor`, раз в 3 с: ping USB/Wi-Fi, `pidof vo` по ssh; USB в приоритете),
  **три слота команд** `jobs = {action, stand, sweep}` (`Job.start/stop`, своя группа процессов, `/api/job?kind=`),
  видео `Stream` (ssh `vo -s` → ffmpeg HEVC→MJPEG → `/video.mjpg`, запись в `video/`), разбор/запись cfg
  (`parse_cfg`/`write_cfg`: разделы `# ---- … ----`, подсказки из комментариев, 0/1 с «1 —» = переключатель).
- **Страница — шаблоны Jinja** (`render_template`, `TEMPLATES_AUTO_RELOAD`): `templates/index.html` — каркас (шапка,
  `{% include "tabs/…" %}`, скрипты по порядку); `templates/tabs/<вкладка>.html` — board, cfg, stand, sweep, hist, docs. **В шаблонах нельзя писать `{{ }}` / `{% %}` даже в
  HTML-комментариях** — Jinja их выполнит (так было: include сам себя → RecursionError).
- **JS — `static/js/*.js`, обычные скрипты (не модули), общие глобальные имена**, порядок важен: `common` ($, post,
  toast, вкладки, шапка, buildForm, fmt/logTick/tiles2) → `board`, `cfg`, `stand`, `flight_sweeps`, `history`, `docs` → `main` (опрос, вкладка из адреса). Код, выполняемый при загрузке, не должен
  трогать `let/const` из файлов ниже по порядку.
- `static/style.css`; `static/vendor/chart.umd.min.js` — Chart.js 4.4.1 (локально, без интернета).
- Ссылки: `#вкладка`, `#docs/имя`, `#sweep`.

## API (кратко)

Вкладка «Переборы» использует `sweep_routes.py` (GET/POST `/api/flight-sweeps`, состояние серии, остановка и скачивание результатов), `flight_sweep.py` (группы процессов общего VO с моделью RV1106), `sweep_metrics.py` (единые интервалы GPS и высоты). Постоянное хранилище — `desktop/logs/flight_sweeps/`. Записи и временная привязка общие с разделом исследований. Старые API синтетических серий перечислены ниже для существующих клиентов.


«Исследование полёта»: `research.py` (Blueprint), `templates/tabs/research.html`, `static/js/research.js`;
`where=pc|board`: плата — SSH luckfox-usb, отдельный бинарник build/flight_research, TCP 9001.
Сначала проверяется отсутствие vo/vo_synth/flight_research, затем SCP и запуск на один прогон; лог в кэше board.log.
Итоги summary — отклик и времена фазы/KLT для известных высот до 10 м, без оценки точности по GPS.
Отдельный `/research-report/full-flight` — автономный HTML полного сравнения с GPS из
`desktop/logs/full_flight_20261116/report.html` (создаётся tools/full_flight_report.py). `sources.full_report`
управляет ссылкой над настройками. Метрики сохраняются вне кэша; пользовательская очистка их не удаляет.
`/api/research/sources|range|state`, POST `/api/research/run|frames`, `/researchfile/ID/ФАЙЛ`.
Исследование: start_sec/end_sec по MP4, обрабатываются все кадры диапазона, без N и прореживания.
Отдельная разбивка `frames`: своё start_sec + count, N кадров подряд для просмотра без KLT/фазы.
В общем слоте STATE она возвращает breakdown, исследование — result; на странице результаты хранятся отдельно.
`range` возвращает число доступных кадров. В результатах/CSV — video_frame/video_time и время платы.
Отдельный поток извлекает выбранные N кадров PNG без повторного сжатия с потерями,
сводит телеметрию по `rec=1`/TIME и запускает `desktop/build/flight_research` (общий KLT + фаза).
Результаты — `.cache/research/ID`, одновременно один прогон. Описание — `docs/flight_research.md`.
CSV также содержит экспериментальную masked phase (`masked_*`, включая строковый `masked_status`); по умолчанию она
только измеряется рядом со старой, выбор через env `VO_PHASE_MASKED`, в форму пока не добавлен.
POST `/api/research/cache/clear`: `{id: hex32}` — один результат, `{all:true}` — все папки hex32 в кэше;
общий LOCK с запуском, при обработке HTTP 409, ссылки не обходятся. Кнопки с подтверждением, исходные записи не удаляются.

`/api/status`, `/api/action/<build|build_debug|build_desktop|deploy|send_cfg|run|stop_board>`, `/api/stream/start|stop|info`,
`/api/cfg` (vo.cfg), `/api/dcfg` (vo_desktop.cfg), `/api/dcfg/reset`, `/api/sources` (только 1920x1080_*), `/thumb/<kind>/<name>`, `/api/stand/run|stop|live|summary`,
`/api/sweep/run|stop|progress`, `/api/sweeps`, `/api/sweep/report/<name>`, `/api/explore/run|list|data/<name>|delete` (run: `task.where` pc|board, `{twin: имя}` — повтор на ПК),
`/api/mav/live` (контроллер в реальном времени: одно ssh читает `/tmp/mav_live.txt` 5 раз/с, закрывается через 15 с без запросов), `/api/mav/listen` (POST: mav_test на 2 мин, если vo не идёт),
`/api/history`, `/api/history/<name>`, `/api/history/delete`, `/api/docs`, `/api/doc/<name>`, `/docs/img/<file>`,
«Полёт»: `/api/flight/info|log|data|local|track` (track — маршрут в метрах по track.csv, иначе из frames.csv), `/api/flight/get` (скачать + собрать `video_debug.mp4`), `/api/flight/render` (пересобрать), `/api/flight/delete` (POST, `{name}` / `{all}` → `flight.sh rm`), `/flightfile/ИМЯ/video.mp4|video_debug.mp4|track_compare.html` (плеер, Range; страница сравнения), `/api/fclogs` (логи контроллера .bin в `FC_LOGS` = Рабочий стол/Visual Odometry/Logs_controller), `/api/flight/compare` (POST `{name, log}` → `tools/track_compare.py` → `track_compare.html`: vo ↔ GPS), действия `flight_install|on|off|start|stop`
(через `scripts/flight.sh`); имена на ПК проверяются через LOCAL_FLIGHT в flight_names.py, новые начинаются с даты и времени скачивания; имя на плате — строго `^\d{3}_\d{4}_\d{4}$`; `#flight/ИМЯ` — сразу графики.

## Правила и грабли

- «Стенд»: настройки полёта — только форма `vo_desktop.cfg` (сохраняется при «Запустить»); поля ключей и сценариев
  там нет намеренно (раньше перебивали файл незаметно). Сетка вкладки «Переборы» относится к скачанным полётам.
- **После правки `app.py` сервер надо перезапустить** (иначе страница зовёт несуществующие адреса → «ошибка сервера»);
  после правки templates/ и static/ — Ctrl+F5.
- Проверять на **отдельном порту**: `WEBUI_PORT=8091 setsid tools/webui/.venv/bin/python tools/webui/app.py &`, потом
  остановить по PID (не `pkill -f` широким шаблоном — может убить сервер пользователя на 8080). Скриншот страницы —
  headless Chrome Windows: `chrome.exe --headless=new --screenshot='C:\…\x.png' 'http://localhost:8091/#вкладка'`.
- Большие правки static/js/*.js / app.py — скриптом-патчем в scratchpad (`python3 patch.py`), длинные heredoc блокируются проверкой.
- Удаление файлов из интерфейса — только по строгому шаблону имени (`^\d{8}_\d{6}_…`, `^explore_\d{8}_\d{6}$`).
- Графики: эталонная палитра навыка dataviz (последовательная синяя, красный/синий для знака), подписи лог-осей — только
  степени 10 (`logTick`), иначе русская локаль показывает «10,000» вместо 10.
- Python-Markdown склеивает список с предыдущим абзацем — `md_fix_lists` вставляет пустую строку.
- **ssh к плате — всегда с `timeout=`** (и `SSH` с `ServerAliveInterval`): плату выдёргивают посреди команды, ssh без
  этого висит минутами (так завис поток `monitor` — значки USB/Wi-Fi застыли). Страница считает статус старше 15 с недействительным.

Потоковый replay: board_video=true (историческое имя флага) запускает ffmpeg на ПК → stdin --board-stream.
Плата --listen-raw получает кадры/метаданные и возвращает CSV + снимок remote_send_result как во «Стенде»;
клиент рисует/JPEG на ПК. sync.json хранит PTS/метаданные, /research-live/ID.mjpg и /api/research/live/ID
показывают ход обработки. PNG не создаются; остановка /api/research/stop закрывает клиент и декодер.


16.11: core=true по умолчанию — общий tracker_update (один метод), core=false — старое сравнение.
На ПК общий VO запускается с --raw-stdin, ffmpeg декодирует в ограниченную трубу; вывод идёт на ходу
через те же sync.json/live endpoints. stream_video обозначает такой вывод независимо от платы,
STATE.board_video исторически также включает PC live. Исходных PNG в этом режиме нет.
Покой пока только в сравнительном режиме; core+still возвращает понятную ошибку.


«Полёт»: готовое `video/flights/ИМЯ/trajectory_compare.html` автоматически показывается
через iframe при выборе графиков (HEAD проверяет наличие). Разрешено маршрутом flightfile.
Для 005_0101_1204 — GPS/POS, исходный VO платы и ПК VO с roll/pitch/yaw; генератор
`desktop/logs/flight_imu_20261117/export_web.py`. Это сохранённое сравнение, не автоматический
пересчёт при открытии страницы. Исходные CSV и конфигурация платы не меняются.
