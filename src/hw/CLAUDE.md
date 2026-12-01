# src/hw — железо платы (единственное место с кодом Rockchip)

Заголовки rockit/RVE: `media/out/include` и `…/rockive` в SDK (пути — в CMakeLists.txt); `librockit.so` и др. на плате
в `/oem/usr/lib` (rpath). Подробности истории — `docs/journal.md` (этапы 2, 4, 4б, 4в, 5в, 6б, 8), камера — `docs/board.md`.

## Модули

| Файл | Что | Главные функции |
|---|---|---|
| `camera.cpp` | V4L2 **MPLANE**, 4 буфера DMABUF из пула rockit, метки времени, ч/б режим | `camera_open/wait/ptr/fd/time/put/close`, `camera_set_mono` |
| `rga_prep.cpp` | RGA: UYVY 1920×1080 → серый Y400 прямо в ячейку RVE; Y400→Y400 масштаб | `rga_prep_open/run/close`, `rga_scale_gray` |
| `rve_lk.cpp` | KLT на RVE: экземпляр `RveLk` = 2 ячейки кадров + точки + пирамида в CMA | `rve_lk_open/track/close`, `rve_lk_slot_mat/fd/written`, `rve_lk_set_min_eig` |
| `h265enc.cpp` | отладочное видео и запись полёта (`vo -rec`): rockit VENC, 2 буфера NV12, поток сжатия | `h265enc_open/begin/commit/run_once/stop/close`, `h265enc_buf_fd/for_cpu` |
| `mavlink_rx.cpp` | приём MAVLink v2/v1 с полётного контроллера по UART: цикл процесса `flight_controller`, CRC_EXTRA, журналы `mav.csv` и `gps_track.csv`, запрос `SET_MESSAGE_INTERVAL`; без кода Rockchip (собирается и на ПК) | `mav_open/poll/feed/close`, `FcTelemetry`; проверка — `tools/mav_test` |

## Грабли

- **rkcif умеет только multiplanar.** Буфер камеры = bytesperline × высота, округлённая до 16 (1088), иначе `QBUF` → EINVAL.
  Буферы — из пула rockit (`RK_MPI_MB_CreatePool`) отдаются камере как `V4L2_MEMORY_DMABUF` (`RK_MPI_MB_Handle2Fd`).
- **Кэш процессора и устройства (RGA/RVE/кодер читают память мимо кэша):** устройство записало → перед чтением CPU
  сбросить/обновить кэш (`rve_lk_slot_mat` это делает, `h265enc_buf_for_cpu`); CPU записал → перед устройством
  вытолкнуть (`rve_lk_slot_written`, `h265enc_commit`). Иначе — старые данные или мусор.
- **«Некэшируемая» память MMZ (`RK_MMZ_ALLOC_UNCACHEABLE`) на деле кэшируется** (найдено 09.11): RVE читал точки
  строками по 64 байта от прошлого вызова → KLT на одних и тех же кадрах давал разный ответ (группы по 8 точек со
  сдвигом в пиксели), прогоны на плате не повторялись. Всё, что CPU пишет/читает для устройства, — кэшируемая
  память + явный `RK_MPI_MMZ_FlushCache*` (точки RW перед запуском, ответ READONLY после). Конец работы RVE —
  `RK_MPI_IVE_Query(handle, &done, true)` (`bInstant` = «blocks the next operation», не «ждать»).
- Проверка воспроизводимости: `VO_DEBUG=1 ./vo_synth --listen 9000` — суммы кадров и 10 попыток KLT кадра 1
  (подсказки A/B чередуются); все A и все B должны совпадать.
- **RVE `LKOpticalFlow`:** w, h кратны 16 **и** (w/8)·(h/8) кратно 16 — иначе молча мусор (`window_size()`); подсказка —
  только общий сдвиг (окно нового кадра сдвигается смещением адреса), поворот KLT не учитывает; `s32Statys` 1 = нашёл
  (комментарий в заголовке врёт); окно KLT не настраивается, ошибки (err) нет; до 500 точек; точки S25Q7, выход S9Q7 (×128).
- **`MinEigThr`** (`u0q8MinEigThr`, по умолчанию 100) отбрасывает слабые точки — на бедных сценах 30 лучше
  (`rve_lk_set_min_eig` до `rve_lk_open`; ключи `-rve-mineig` / `--rve-mineig`).
- **`LKOpticalFlowPyr`** работает с уровнями, построенными через IVE Filter и DMA. При перезаписи ячейки сбрасывать её кэш. Для чтения через RGA использовать `rve_lk_slot_read_fd`. Для сдвинутых окон используется `LKOpticalFlow`.
- **Голый MPP на RV1106 не работает** (`encode_get_packet` всегда -1) — кодер только через rockit `RK_MPI_VENC_*`;
  `RK_MPI_SYS_CreateMB` из dma-buf камеры `SendFrame` не принимает.
- **rockit сыплет логи в stdout/stderr** — при видео в stdout писать поток в `dup()` настоящего stdout, fd 1 → stderr.
- **Выдержку камеры задать не удалось** (команды ISP VEYE по I2C не выполняются); работает только ч/б: рег. 0x02 = 0xFE.
- Перед любым rockit/RVE — `RK_MPI_SYS_Init()`; одновременно `vo` и `vo_synth` не запускать (оба используют RVE).

## Время (1920×1080)

RGA → Y400 ~4 мс; KLT на RVE ~19–22 мс (пирамиды двух кадров по 2 Мпикс); RGA уменьшение для видео ~1 мс.
