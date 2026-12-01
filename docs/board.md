# Плата, камера, SDK — подробно

## Выбор CSI-камеры

В `vo.cfg` задайте `-camera imx290` для Waveshare IMX290-83 IR-CUT или `-camera imx462` для VEYE. Отправьте файл на плату кнопкой «Отправить vo.cfg». Для замены камеры завершите запись, выключите питание и замените шлейф. При следующем включении загрузчик модулей прочитает `/userdata/vo.cfg` и подключит выбранный драйвер. Для старых конфигураций без ключа выбран IMX462.

| Профиль | Вход CSI | Откуда VO читает UYVY 1920×1080 | Горизонтальный угол |
|---|---|---|---|
| `imx462` | UYVY из VEYE | CIF, `/dev/video0` | `-cam-hfov` = 19,57° |
| `imx290` | Bayer RAW10 по двум линиям | ISP selfpath, `/dev/v4l/by-path/platform-rkisp-vir0-video-index1` | `-cam-hfov-imx290` = 67,49107° |

В таблице приведены углы, используемые VO для установленной оптики при 1920×1080. Команда ИК-фильтра VEYE доступна в профиле IMX462. [Спецификация Waveshare](https://www.waveshare.com/product/imx290-83-ir-cut-camera.htm)

## Постоянная точка доступа — 17.11.2026

Wi-Fi платы работает как **Luckfox-VO**, WPA2-AES, канал 6 /20 МГц, адрес **192.168.50.1/24**.
Ноутбук получает адрес 192.168.50.20–80 по DHCP. Сеть предназначена для прямого SSH/локального
интерфейса, выхода в Интернет нет. В офисе ноутбук остаётся на Wi-Fi роутера, плата подключается
по USB **172.32.0.93** (`ssh luckfox-usb`). В поле: подключиться к Luckfox-VO, затем `ssh luckfox`.
Алиас `luckfox-router` оставлен для старого адреса роутера; `luckfox` теперь ведёт на точку доступа.
Проверка ключа SSH сохранена через HostKeyAlias прежнего известного ключа платы.

Автозапуск: `/etc/init.d/S99zz_wifi_ap` → `/userdata/wifi_ap.sh start`.
Прежние rkwifi_server /wpa_supplicant /udhcpc на wlan0 останавливаются, dhcpcd исключает wlan0
и usb0. hostapd поднимает AP, отдельный dnsmasq выдаёт адреса без маршрута по умолчанию и DNS.
USB и запись полёта независимы. Исходники службы находятся в `scripts/board/`.

Конфигурация AP и DHCP: `/userdata/wifi-ap/`, права каталога 700, файлов 600.
По явному указанию пользователя пароль также сохранён на ПК в `.local/Luckfox-WiFi.txt`
(исключён из Git) и на рабочем столе Windows в `Luckfox-VO-connection.txt`.
Пароль в исходниках и этой документации не дублируется.

Проверка: `ssh luckfox-usb /userdata/wifi_ap.sh status`.
Перезапуск только AP: `ssh luckfox-usb /etc/init.d/S99zz_wifi_ap restart`.
После перепрошивки rootfs службу и конфигурацию нужно восстановить. Старые сведения о
подключении платы к роутеру ниже относятся к состоянию до 17.11.

Перенесено из CLAUDE.md 09.11.2026 без сокращений. Команды подключения приведены в корневом AGENTS.md.

## Плата Luckfox Pico Zero

- RV1106G3, 1× Cortex-A7 ~1.1 ГГц, NEON, RGA, NPU. ОЗУ 256 МБ, из них ~100 МБ CMA, Linux видит **~145 МБ**.
  По заголовкам SDK (проверка 16.11): FFT в RVE/IVE API не найден; RGA масштабирует и делает фиксированные повороты,
  но не произвольную perspective-гомографию. Для фазовой корреляции FFT и компенсация углов пока на CPU.
- `/tmp` находится в RAM, большие файлы туда не писать. Для программ используется `/userdata` (~230 МБ, ext4).
- Доступ: `ssh luckfox` (алиас в `~/.ssh/config`: 192.168.50.1, root, ключ `~/.ssh/id_ed25519`).
  Многострочные команды отправлять через `ssh luckfox 'sh -s' <<'EOF' ... EOF` (на плате busybox sh;
  `timeout` нет).
- **USB-сеть (06.11):** плата по USB (high-speed) — RNDIS `usb0` 172.32.0.93/16; в Windows адаптер «Ethernet 3»
  (Remote NDIS) — пользователь задал постоянный 172.32.0.100/16 (DHCP выкл.). Из WSL доступно через NAT Windows.
  `ssh luckfox-usb` (в `~/.ssh/config`, `HostKeyAlias 192.168.10.141` — тот же ключ). ssh по USB ~66 Мбит/с, по Wi-Fi ~30.
  Голый TCP по USB (`tools/tcp_bench` на плате + `tools/tcp_send.py`, порт 9000; **5555 занят adbd**): кадры 960×540 —
  до 55 кадров/с (230 Мбит/с) при CPU 7,5 %; ровно 30 кадров/с — CPU 4,8 %.
- **Быстрый USB после включения (11.11):** было — плата видна по USB через ~77 с после загрузки (Wi-Fi — через 26 с),
  стало — через **~14 с**. Причина: `dhcpcd` управлял и `usb0` (DHCP → 169.254.x.x) и ~1 мин ломал маршрут 172.32.0.0/16
  (в `/var/log/messages`: `nmbd … 172.32.255.255 … Network is unreachable`). Правки на плате (копии `.bak` рядом):
  `/etc/dhcpcd.conf` — `denyinterfaces usb0`; `/etc/init.d/S50usbdevice` — сразу `ifconfig usb0 172.32.0.93` (было .70,
  на .93 менял `S99usb0config` в конце загрузки) и постоянные MAC RNDIS (`dev_addr 7e:da:9c:03:7d:37`, `host_addr
  c2:81:df:e8:75:4e`; иначе новые на каждой загрузке). **После перепрошивки — повторить** (файлы в rootfs).
- Логин по умолчанию: root / luckfox (нужен только на UART-консоли).
- UART-консоль: UART2_M1 (TX = GPIO1_B2, пин 8; RX = GPIO1_B3, пин 10), 115200 8N1, на ПК это **COM10**.
  Из WSL порт доступен через Windows PowerShell:
  `/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe` + `System.IO.Ports.SerialPort`
  (скрипт вида `serial.ps1` лежит в `C:\Users\q\AppData\Local\Temp\claude_serial.ps1`; путь передавать Windows-ом).
- После прошивки нового образа меняется ключ хоста: `ssh-keygen -R 192.168.10.141`, затем пользователь
  подтверждает новый ключ (`yes`). Отключать проверку ключа хоста автоматический фильтр запретил.
- **Wi-Fi** (сеть `Yettel_97D89F`): при загрузке её поднимает `rkipc` через `librkwifibt.so`. Он копирует
  `/etc/wpa_supplicant.conf` в `/data/wpa_supplicant.conf` и запускает `wpa_supplicant`. Если отключить или
  удалить `rkipc` (например, ради камеры), автоподключение пропадёт и понадобится свой стартовый скрипт
  (пользователь пока от него отказался). Сейчас `rkipc` после загрузки не висит и камеру не держит.
- На плате есть: `gdbserver` 10.2, `gdb`, `v4l2-ctl`, `media-ctl`.

## Камера VEYE-MIPI-IMX462

- ISP на самом модуле, выдаёт готовый **UYVY**, 1920×1080, 30 fps, 2 линии MIPI, I2C-адрес 0x3b (шина i2c4).
  Драйвер `veyecam2m` (тот же, что у VEYECAM2M на Orange Pi 5). xvclk и IQ-файл не нужны.
- Подключена к разъёму CSI Luckfox через шлейф-переходник (узкий → широкий) и **работает**.
- `/dev/video0` = `stream_cif_mipi_id0` (rkcif). Проверка:
  `v4l2-ctl -d /dev/video0 --set-fmt-video=width=1920,height=1080,pixelformat=UYVY --stream-mmap=4 --stream-count=30`.
  Получено ~30 fps. Первый кадр был равномерно серым (Y 104–131): камера смотрела в однотонную поверхность
  или объектив не в фокусе. Контрольный кадр с контрастной сценой ещё не снят.
- **Выдержка (02.11.2026, не получилось):** у драйвера V4L2-контролов экспозиции нет. Модуль отвечает по I2C
  (`i2ctransfer -f -y 4 w2@0x3b 0x00 <рег> r1`, адреса регистров 16-битные, только пока камера включена — между
  запусками pwdn, все настройки ISP сбрасываются): hdver 0x07, devid 0x06, sensor 0x0327, board 0x4C (= «VEYE-MIPI-IMX327S»),
  i2cwen 0x24 = 0xEE. Но команды ISP через окно 0x10/0x11/0x12/0x13→0x14 (как в `veye_mipi_i2c.sh`: `new_expmode`
  DA67, `new_mshutter` DA1C/1D, `new_mgain` DA06/1E, `mshutter` DA66) **не выполняются**: 0x13 остаётся 1, 0x14 = 0,
  запись (mirror DE57) картинку не меняет. Карта CS-серии (0x02xx) — 0xFF. Вопрос к VEYE / проверить на Orange Pi 5.
- **Ч/б («ночной») режим работает (03.11.2026):** прямой регистр **0x02**: 0xFE — ч/б (ИК-фильтр открыт), 0xFF — цвет,
  0xFC — по внешнему выводу J2-1 (так после включения). Проверено: U = V = 128. После `camera_open` программа задаёт режим из `-ir-cut`: 1 — 0xFF (день), 0 — 0xFE (ночь). Двухпроводный привод подключается к J4. В комнате с LED шум/яркость те же
  (ИК нет или фильтра нет); на улице не проверено. (0xFD, который пробовали раньше, — несуществующее значение.)
- Кадр UYVY 1920×1080 весит 4 147 200 байт. Яркость (Y) находится в нечётных байтах (`data[1::2]`).

## SDK Luckfox

- `~/Visual_Odometry/SDK_RV1106/luckfox-pico` (git), ядро 5.10.160, Buildroot 2023.02.6, uClibc.
  Board config: `BoardConfig-EMMC-Buildroot-RV1106_Luckfox_Pico_Zero-IPC.mk` (симлинк `.BoardConfig.mk`).
- Сборка: `./build.sh` (полная, ~5–10 мин инкрементально), образы в `output/image`.
  Пользователь прошивает `update.img`, копия кладётся в `C:\Users\q\Desktop\Visual Odometry\image`
  (`/mnt/c/Users/q/Desktop/Visual Odometry/image`).
- Изменения в SDK (смотреть `git status` / `git diff`; подробно в `~/Visual_Odometry/SDK_RV1106/veye/README.md`):
  - `drivers/media/i2c/veyecam2m.c` из `veyeimaging/rk35xx_veye_bsp` (kernel_v5.10), перенесён на API
    Rockchip 5.10: pad-op `get_mbus_config(sd, pad_id, cfg)`, `V4L2_MBUS_CSI2_DPHY`. Также `veye_mvcam.c/.h`.
  - Kconfig/Makefile/defconfig: `CONFIG_VIDEO_VEYECAM2M=m`, `CONFIG_VIDEO_VEYEMVCAM=m`.
  - DTS `rv1106g-luckfox-pico-zero-veyecam2m.dts`: на основе штатного DTS Zero, удалены mia1321/imx415,
    `veyecam2m@3b` на i2c4 → csi2_dphy0, `pwdn-gpios = gpio3 RK_PC5`. Связь rkcif → ISP оставлена штатной.
  - `sysdrv/drv_ko/insmod_ko.sh`: `__insmod veyecam2m.ko`. Модуль камеры, которая не нашлась,
    выгружается при старте (список `__rmmod_camera_sensor`).
  - `sysdrv/tools/pc/e2fsprogs/mkfs_ext4.sh`: после `mkfs.ext4 -d` через `debugfs` меняет владельца файлов
    сборщика (uid 1000) на root. Без этого sshd отвергал ключ из-за `/root`, принадлежавшего uid 1000.
  - Overlay `project/cfg/BoardConfig_IPC/overlay/overlay-vo-ssh`: `/root/.ssh/authorized_keys` с ключом WSL;
    добавлен в `RK_POST_OVERLAY` board config.
- Исходники VEYE: `~/Visual_Odometry/SDK_RV1106/veye/` (`rk35xx_veye_bsp`, `rk35xx_orangepi`).

## Связанный проект на ПК

`~/Visual_Odometry/OrgePi5/project`: отладка алгоритма на ПК. Камера VEYECAM2M на Orange Pi 5 → поток
по SSH → v4l2loopback `/dev/video0` в WSL → `./build/vo`. Там `src/main.cpp` / `src/main.md` (этапы),
уроки OpenCV и описание видеопотока в `docs/stream_pipeline.md`. Записи для тестов:
`/mnt/c/Users/q/Desktop/Visual Odometry/recordings/*.mp4` (1920×1080, неподвижная камера).

## Литература (29.10.2026)

Статьи и отчёты агентов: `C:\Users\q\Desktop\Visual Odometry\Статьи` (`reports/agent_*.md`, план — `План_анализа.md`).
Итог: `docs/research/literature_review.md` — что брать (сетка, FB-проверка, RANSAC 2 точки + Хьюбер, составной критерий смены
опорного кадра и «опорный = предыдущий кадр», ECC при смене, гироскоп против дребезга), что не брать, план этапов 5–14.
Первый эксперимент — `RK_MPI_IVE_LKOpticalFlowPyr` (bUseInitFlow, enOutMode=BOTH, u0q8MinEigThr).

## Калибровка камер IMX462 и IMX290

На вкладке «Калибровка камеры» откройте мишень 10×7 клеток и измерьте ширину всех десяти клеток без белой рамки. Во время серии сохраняйте тот же размер мишени и положение кольца фокусировки. Освободите камеру от записи или просмотра. Кнопка «Снять ракурс с платы» получает яркость 1920×1080 до масштабирования и рисования отладки. Можно также загрузить исходные изображения этой камеры в том же разрешении.

Снимите минимум 12 разных неподвижных положений с наклонами по обеим осям, по центру и у краёв кадра. В полноэкранном режиме пробел снимает ракурс, 1 измеряет масштаб на текущей дистанции для доски, параллельной матрице, Enter рассчитывает профиль. Измерение масштаба необязательно. Ошибка репроекции RMS выражена в пикселях исходного кадра. При RMS выше 1 пикселя или недостаточном разбросе наклонов профиль не сохраняется.

Вкладка читает `-camera` из локального `vo.cfg` и сохраняет профиль в `desktop/calibration/imx290.json` или `desktop/calibration/imx462.json`. Архив исходных углов и предварительного расчёта VEYE находится в `archive/calibration/imx462/2026-11-23/`. Ракурсы каждой камеры хранятся отдельно в памяти сервера до его перезапуска. JSON сохраняет матрицу камеры, дисторсию и ошибки репроекции в пикселях. Кнопка «Записать фокус в локальный vo.cfg» записывает угол `2·atan(1920/(2·fx))` в ключ выбранной камеры. После отправки конфигурации VO использует этот фокус со следующего запуска. Коэффициенты дисторсии сохраняются для отдельной обработки.
