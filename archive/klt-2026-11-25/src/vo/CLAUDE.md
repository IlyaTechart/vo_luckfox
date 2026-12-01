# src/vo — алгоритм одометрии (общий для платы и ПК-стенда)

Тот же код собирается в `vo` (плата, KLT на RVE) и `vo_desktop` (ПК, KLT OpenCV): `tracker_use_rve(NULL, NULL)` → OpenCV.
**Любое изменение обработки → обновить `docs/algorithm.md`** (псевдокод, параметры, история). Простыми словами — `docs/vo_simple.md`.

## Модули

| Файл | Что | Главное |
|---|---|---|
| `feature_grid.cpp` | точки по сетке 10×5 (до 4 в ячейке): сила угла на копии ширины `detect_w`, отсев краёв и бликов, `cornerSubPix` | `features_fill(gray, pts, allow)`, `features_rest(cell)`, `features_reset()`, `features_params()`, `corner_eig` (своё, = OpenCV до 1e-7) |
| `motion.cpp` | RANSAC 2 точки (сдвиг + поворот), MSAC, доводка Прокрустом | `motion_ransac` |
| `snaplog.cpp` | журнал снимков трекера `points.bin` (запись полёта): на кадр — состояние трекера, точки (x×8, `id`, найдена/согласна), rec, метры, контроллер; хвосты не пишутся — ПК собирает по `id` | `snaplog_open/write/sync/close` (плата), `snaplog_read_open/read` (ПК, `flight_render`) |
| `conditions.cpp` | **поток-анализатор условий**: пока — шум кадра σ (MAD 2×2, раз в 5 кадров, сглаженно) | `cond_start(gray)` до KLT, `cond_finish()` после, `cond_state()`, `cond_noise_mad()` |
| `tracker.cpp` | опорный кадр, подсказка, грубая оценка, KLT, путь, смена опорного, фоновый поиск, автоподстройка, IMU, рисование | `tracker_update(gray, slot, t, imu)`, `tracker_state()`, `tracker_params()`, `tracker_set_focal`, `tracker_snapshot/get/set_snapshot`, `tracker_draw/text` |

## Кадр в `tracker_update` (по порядку)

подсказка (`predict`, скорость, гироскоп) → [грубая оценка `coarse_motion` после плохого кадра] → `cond_start` → `klt` (RVE/OpenCV) →
RANSAC → OK / PRED / LOST, путь `pose_from_ref` → точки: промахи, `seen`, хвосты → **`fill_finish`** (забрать фоновый поиск) → `cond_finish`
→ `features_rest` для не прижившихся → **`auto_tune`** → смена опорного (`new_ref`) → **`fill_start`** (или сразу `fill_ref`).

## Потоки и грабли

- **Фоновый поиск точек** (`fill_async`): задание в конце кадра (`fill_start`), результат в следующем после KLT
  (`fill_finish`). Пока поток работает, главный поток **не трогает модуль feature_grid** (`features_*`, `features_params`):
  всё это — только после `fill_finish`. Сразу (без потока) — на новом опорном и при точках < `min_keep`.
  Владелец вызывает `tracker_stop_fill()` до освобождения ячеек RVE. Функция дожидается поиска и завершения потока. Результат выбрасывается при смене опорного (`fill_gen`).
- **Рисование из другого потока** — только по снимку: `tracker_snapshot()` после `tracker_update`; `tracker_draw/text`
  рисуют снимок. Стенд с платой подставляет чужой снимок (`tracker_set_snapshot`).
- `ref_n_max` — максимум **согласных** точек опорного (не всех): иначе слабые новые точки, которые RVE не берёт, вызывают
  смену опорного каждый кадр.
- `cv::calcOpticalFlowPyrLK` падает на **пустом** списке точек — проверять `rp.empty()`.
- Имя `features.h` нельзя (системный `<features.h>` uClibc).
- Расстояния заданы для кадра 320×180 и масштабируются `k = ширина / 320`.

## Параметры (ключи `vo` / стенда)

`FeatureParams`: `detect_w` (`-fdw`, 320), `quality` (`-fq`, 0,02), `cell_quality` (`-fcq`, 0,1), `min_eig` (`-feig`, 1e-4),
`edge_ratio` (`-fedge`, 0,2). `TrackerParams`: `rot_max_deg` (`-rot-max`, 1,5), `min_keep` (50), `shift_frac` (0,25),
`shift_only_guess` (`--rve-guess`, стенд), `fill_async` (1), `auto_tune` (1). Что из них реально влияет — `docs/findings.md`.


16.11: tracker_update(gray,slot,t,imu,height) — диспетчер KLT / маскированной фазы.
phase_masked.cpp/.h — общий модуль, перенесён из desktop. По высоте: порог ±1 м; при неизвестной
высоте NO_HEIGHT. Смена метода ждёт fill_finish, сбрасывает опорные данные, сохраняет X/Y/psi.
Фаза не запускает KLT/fill/conditions. tracker_draw/text ветвятся по снимку s.algorithm.
TrackerParams дополнили algorithm/height_threshold/phase_*. tracker_reset завершает фоновые задачи.
points.bin v2 добавляет алгоритм и PhaseInfo; читатель понимает v1 и v2.
