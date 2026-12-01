# vo_luckfox — визуальная одометрия на Luckfox Pico Zero

Программа собирается в WSL кросс-компилятором из SDK (`../luckfox-pico`) и запускается на плате.
OpenCV: `third_party/opencv-mobile-4.13.0-luckfox-pico` (статические библиотеки, модули
core, imgproc, features2d, video, highgui, photo; **calib3d нет**).

[Документация проекта](docs/README.md) — запись полёта, датчики, алгоритм и отчёты экспериментов.

Открыть в VS Code именно эту папку (`File → Open Folder → vo_luckfox`).

| Что | VS Code | Терминал |
|---|---|---|
| 1. Сборка | `Ctrl+Shift+B` (задача `1. Build`) | `./scripts/build.sh` |
| 2. Отправка на плату (`/userdata/vo`) | задача `2. Deploy to board` | `./scripts/deploy.sh` |
| 3. Запуск на плате | задача `3. Run on board` | `./scripts/run.sh` |
| 4. Сборка + отправка + отладка | **F5** (`Debug on Luckfox`), стоп в `main` | `./scripts/gdbserver.sh` + gdb |
| 6. Отладочное видео `vo -s` в окне ffplay на ПК | задача `6. Stream video to PC` / `Build + Deploy + Stream` | `./scripts/stream.sh` |
| 7. Запись видео 1920×1080 с камеры в `video/<имя>.mp4` (H.264 на плате, Ctrl+C — стоп) | задача `7. Record video` | `./scripts/record.sh [имя] [Мбит/с]`, смотреть: `ffplay video/<имя>.mp4` |
| 5. Очистка | задача `5. Clean` / `5. Clean (+ remove from board)` | `./scripts/clean.sh [--board]` |

Задачи: `Ctrl+Shift+P` → `Tasks: Run Task`. Есть также `Build + Deploy + Run`.

IP платы: `.vscode/settings.json` → `luckfox.ip` (скрипты: переменная `BOARD_IP`).
Настройки `vo` на плате — файл **`vo.cfg`** в корне проекта (пороги поиска точек, смена опорного кадра,
`-small`, `-color`…). `deploy.sh` и `stream.sh` копируют его в `/userdata/vo.cfg`, `vo` читает его при старте;
только файл, без программы — `./scripts/send_cfg.sh` (задача `9. Send vo.cfg to board`);
ключи командной строки побеждают: `./scripts/stream.sh -fcq 0.05`, `./scripts/stream.sh -r имя -fq 0.01`.

Вход на плату по ключу SSH (`root`), см. `../veye/README.md` и CLAUDE.md основного проекта.
