# tools/webui — веб-интерфейс (Flask)

Запуск: `./scripts/webui.sh` → http://localhost:8080 (создаёт `.venv` с flask, markdown; там же numpy для анализа).
Описание для пользователя — `docs/system.md`. Сервер ничего не считает сам: запускает скрипты/программы, читает вывод,
логи и CSV.

## Устройство

- `app.py` — всё серверное: опрос платы (поток `monitor`, раз в 3 с: ping USB/Wi-Fi, `pidof vo` по ssh; USB в приоритете),
  **три слота команд** `jobs = {action, stand, sweep}` (`Job.start/stop`, своя группа процессов, `/api/job?kind=`),
  видео `Stream` (ssh `vo -s` → ffmpeg H.264→MJPEG → `/video.mjpg`, запись в `video/`), разбор/запись cfg
  (`parse_cfg`/`write_cfg`: разделы `# ---- … ----`, подсказки из комментариев, 0/1 с «1 —» = переключатель).
- **Страница — шаблоны Jinja** (`render_template`, `TEMPLATES_AUTO_RELOAD`): `templates/index.html` — каркас (шапка,
  `{% include "tabs/…" %}`, скрипты по порядку); `templates/tabs/<вкладка>.html` — board, cfg, stand, sweep (+ подстраницы
  sweep_setup / sweep_charts / sweep_classic), hist, docs. **В шаблонах нельзя писать `{{ }}` / `{% %}` даже в
  HTML-комментариях** — Jinja их выполнит (так было: include сам себя → RecursionError).
- **JS — `static/js/*.js`, обычные скрипты (не модули), общие глобальные имена**, порядок важен: `common` ($, post,
  toast, вкладки, шапка, buildForm, fmt/logTick/tiles2) → `board`, `cfg`, `stand`, `explore` (+PRESETS), `charts`,
  `sweep` (классические), `history`, `docs` → `main` (опрос, вкладка из адреса). Код, выполняемый при загрузке, не должен
  трогать `let/const` из файлов ниже по порядку.
- `static/style.css`; `static/vendor/chart.umd.min.js` — Chart.js 4.4.1 (локально, без интернета).
- Ссылки: `#вкладка`, `#docs/имя`, `#sweep/setup|charts|classic`.

## API (кратко)

`/api/status`, `/api/action/<build|build_debug|build_desktop|deploy|send_cfg|run|stop_board>`, `/api/stream/start|stop|info`,
`/api/cfg` (vo.cfg), `/api/dcfg` (vo_desktop.cfg), `/api/dcfg/reset`, `/api/sources` (только 1920x1080_*), `/thumb/<kind>/<name>`, `/api/stand/run|stop|live|summary`,
`/api/sweep/run|stop|progress`, `/api/sweeps`, `/api/sweep/report/<name>`, `/api/explore/run|list|data/<name>|delete` (run: `task.where` pc|board, `{twin: имя}` — повтор на ПК),
`/api/history`, `/api/history/<name>`, `/api/history/delete`, `/api/docs`, `/api/doc/<name>`, `/docs/img/<file>`.

## Правила и грабли

- «Стенд»: настройки полёта — только форма `vo_desktop.cfg` (сохраняется при «Запустить»); поля ключей и сценариев
  там нет намеренно (раньше перебивали файл незаметно). Сценарии `PRESETS` остались только в «Переборах».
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
