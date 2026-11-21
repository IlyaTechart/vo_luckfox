# desktop — ПК-стенд и переборы

Сборка `./desktop/build.sh` (системный g++ и OpenCV 4.6 WSL) → `desktop/build/vo_desktop`. Те же `src/vo/*`, KLT — OpenCV,
RVE/RGA — заглушки (`hw_stubs.cpp`). Выводы прошлых экспериментов — `docs/findings.md`, история — `docs/journal.md`.

## Файлы

`flight_research.cpp` — повторная обработка реальных кадров и телеметрии, общий KLT + фазовая
корреляция, переключение по высоте, картинки точек и CSV; вызывается вкладкой «Исследование полёта».
Вход — PNG и meta.csv, параметры — отдельные аргументы (без shell); подробности `docs/flight_research.md`.
Этот же файл собирается корневым CMake для платы (`RESEARCH_BOARD`, RVE). `--listen` — TCP 9001,
на ПК к обычным аргументам добавляется `--board IP`. ПК передаёт параметры, затем по кадру: CSV метаданные,
int32 w/h и w*h яркостей; ответ — CSV-строка результата и JPEG. Блоки строк/JPEG имеют префикс длины uint32.
Ожидание сети ограничено 30 с. Вычисления пути, фазовая корреляция и рисование выполняются на плате.
После 22 строк настроек протокол исследования передаёт int32 metrics_only (0/1), затем идут кадры.
Клиент с `--board IP --metrics-only` не запрашивает рисование; вместо JPEG получает пустой блок.
Это не меняет вычисления. CSV содержит отдельный klt_status для контрольной траектории KLT.

| Файл | Что |
|---|---|
| `vo_desktop.cpp` | главный: ключи, `vo_desktop.cfg`, источник (синтетика / видео / `--board`), окна, CSV, итог (`==== summary ====`), разбор дрейфа |
| `synth.cpp` | синтетический пролёт «восьмёркой» над снимком: перспектива, курс по скорости, крен, болтанка, вибрация, смаз (`--blur-k` положений), шум, истина, IMU |
| `phase_synth.cpp`, `phase_synth.py` | фазовая корреляция на известном сдвиге: absolute/relative/маска, 64/128, PSR и подпиксельный пик; `python3 phase_synth.py --jobs 16 --frames 240` → `logs/phase_synth_*`; отчёт `docs/research_phase_synth_20261116.md` |
| `../src/vo/phase_masked.cpp/.h` | общий ПК/плата эксперимент `flight_research`: относительный поворот на копии, маска/ROI, один FFT, PSR; CSV `masked_*`, `VO_PHASE_MASKED=1` выбирает для пути; отчёт `docs/research_phase_masked_board_20261116.md` |
| `flight_render.cpp` | отладочное видео полёта «как в вебе»: `video.h264` + `points.bin` → `tracker_set_snapshot` + `tracker_draw/text` (тот же код, что на плате) → ffmpeg libx264 → `video_debug.mp4` (960×540); кадры видео ↔ записи по флагу `rec`; хвосты — по `id` точки. Запуск: `flight_render ПАПКА` или `./scripts/flight.sh render N` |
| `remote.cpp/.h` | протокол TCP 9000 «ПК рисует — плата считает»: `RemoteConfig` → `RemoteFrame`+кадр → `WireState`+точки (упакованные структуры) |
| `sweep.py` | классический перебор: `--mode oat|grid|auto`, `--scenario plane|simple`, `--resume CSV` → `logs/sweep_*.csv/.md` |
| `explore.py` | исследование случайными сочетаниями: задание JSON (fixed / dynamic с пределами) → `logs/explore_*.jsonl` (итог + кривая ошибки). `"where": "board"` — трекер на плате, по одному прогону (vo_synth заново на прогон по ssh); `twin_of` — повтор на ПК для сравнения |
| `vo_desktop.cfg` | ОДИН файл настроек стенда (ПК и плата; веб «Стенд» — только форма этого файла, без ключей поверх) |
| `vo_desktop.default.cfg` | его значения по умолчанию (самолёт над 1920×1080), кнопка «Вернуть по умолчанию» |
| `logs/` | `<дата>_<снимок>.txt` (команда + итог) и `.csv` (по кадрам, 37 колонок, последняя — `noise`); переборы и исследования. **Большие — не читать целиком** |
| `phase_buffer_probe.cpp` | Изолированный эксперимент буфера пяти кадров: максимум два вызова общей фазы, восстановление от старого опорного и проверка согласованности; `--self-test`, запуск через `tools/phase_buffer_experiment.py`. В рабочий VO не включён; результаты `docs/research_phase_buffer5_20261116.md`. |

Плата: `vo_synth` (`src/app/vo_synth_main.cpp`, цель в корневом CMakeLists) — только `--listen 9000`: кадры и настройки
приходят от `vo_desktop --board`, трекер тот же (`src/vo`), KLT на RVE. Рендера пролёта на плате нет (было медленно, убрано 09.11).

**«Как камера»** (`vo_desktop ... --board IP --realtime 1 [--cam-queue 4] [--prep-ms 4]`): ПК шлёт кадры «в ногу», а
плата (`board_serve`) ведёт **виртуальное время**: кадр k снят в t_k, обработка = измеренный трекер + prep_ms (RGA в vo),
очередь камеры cam_queue; полна → кадр пропущен (ответ `dropped`, ПК держит прежний результат). Итог: «like a camera:
N of M frames dropped, latency (capture -> result) avg/max»; CSV + колонки `dropped, lat_ms`. Повторяемо, время — как в полёте.

## Грабли и правила

- Снимки: `/mnt/c/Users/q/Desktop/Visual Odometry/imagenes/` — работаем **только с 27 × 1920×1080** (решение 09.11;
  8k и другие веб не показывает). Для 1920×1080 «как самолёт»
  нужны `-w 960 -h 540 --scale 0.35 --bank 20 --tilt 2 --fps 30` (иначе «map is too small»); крен 30° — только на 8k.
- Скорость полёта задаётся `--period`; переборы подбирают его под `speed` px/с пробным запуском (`max speed` в выводе).
- Переключатели принимают 1/0 (`onoff()`); любой `--gyro-*` включает гироскоп, `--gyro 0/1` сильнее.
- **Метрика:** «ошибка в конце» обманчива (круг с возвратом — при долгом LOST путь стоит у старта); главная — `rmse`
  (средняя ошибка за полёт, % пути) вместе с OK %.
- **Анализ переборов:** местность определяет ошибку сильнее всего — сравнивать параметры **внутри снимка** (вычесть медиану
  снимка), иначе влияние тонет. numpy есть в `tools/webui/.venv` (не в системном Python).
- Прогон на ПК при 14 параллельных идёт почти в реальном времени (время трекера в итоге при этом завышено — нагрузка).
- `vo_desktop` пишет CSV с `fflush` раз в 10 кадров — веб-интерфейс читает его на ходу.

`flight_research --listen-video`: кадры 960×540 gray из stdin декодера на плате. Клиент `--board-video IP` посылает только метаданные/размеры, получает CSV/JPEG, PNG ему не нужны. JPEG публикуется rename после записи, CSV flush на каждом кадре для живого просмотра. Старый --listen/--board сохранён.

Актуальный Web-поток: ПК ffmpeg → stdin flight_research --board-stream → серые кадры/CSV метаданные по USB.
Плата --listen-raw считает VO, возвращает CSV + remote_send_result (код «Стенда»).
ПК remote_recv_result → tracker_set_snapshot → render_result → JPEG; на плате JPEG не кодируется.
Колонки raw_camera_dx/dy и min_response/overlap/crop/psr в конце CSV нужны для отрисовки фазы на ПК.


16.11: общий VO выбирается ключами --vo-mode klt|phase|height, --vo-height, --phase-*.
В стенде --height — явная постоянная тестовая высота, не масштаб рендера. Код фазы теперь src/vo.
flight_research с VO_CORE=1 вызывает общий tracker_update, старый сравнительный режим оставлен без флага.
--raw-stdin читает 960×540 gray на ПК; tools/replay_vo.py готовит телеметрию и декодирует MP4 в трубу.
VO_METRICS_ONLY=1 сохраняет только CSV. Протокол RemoteConfig/RemoteFrame/WireState версии 2:
обновлять vo_desktop и vo_synth вместе. native проверки: ctest --test-dir desktop/build.
