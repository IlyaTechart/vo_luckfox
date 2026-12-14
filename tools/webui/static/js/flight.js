/**
 * @file flight.js
 * @brief Вкладка «Полёт»: запись полёта на плате (scripts/flight.sh, docs/flight.md) — состояние, полёты на плате и
 *        на ПК, журналы, графики полёта (путь vo, точки и режим, углы и высота полётного контроллера).
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

let flCharts = [];          // графики выбранного полёта (Chart.js) — пересоздаются при выборе другого
let flCur = "";             // выбранный полёт (имя папки NNN_ММДД_ЧЧММ)
let flTrackChart = null;    // график трекера (X, Y, удаление, высота по времени)

/** Длительность «Х мин Y с». */
const flDur = (s) => (s >= 60 ? `${Math.floor(s / 60)} мин ${Math.round(s % 60)} с` : `${Math.round(s)} с`);

let flightStatePending = false;
let flightListPending = false;
let flightListQueued = false;

let irCutPending = false;
const irButtons = $$("[data-ir-cut]");

/** Показать отдельно сохранённый режим и подтверждение регистра камеры. */
function showIrCut(state) {
  const names = {"0": "ночь", "1": "день", auto: "режим камеры"};
  const registers = {"0xfe": "ночь", "0xff": "день", "0xfc": "внешний вход"};
  const rawCamera = state?.camera === "imx290";
  for (const button of irButtons) {
    button.disabled = !state || rawCamera || irCutPending;
    button.setAttribute("aria-pressed", String(!rawCamera && button.dataset.irCut === state?.ir_cfg));
    button.classList.toggle("primary", !rawCamera && button.dataset.irCut === state?.ir_cfg);
  }
  $("#fl-ir-state").textContent = rawCamera ? "IMX290 · управление фильтром VEYE недоступно" : state
    ? `При запуске: ${names[state.ir_cfg] || "неизвестно"}. Режим камеры: ${registers[state.ir_reg] || "нет данных"}.`
    : "Нет связи с платой";
}
for (const button of irButtons) button.addEventListener("click", async () => {
  irCutPending = true;
  irButtons.forEach(b => b.disabled = true);
  try {
    await post("/api/flight/ir-cut", {enabled: button.dataset.irCut === "1"});
    cfgLoaded = false;
  } catch (e) { toast(e.message, true); }
  finally { irCutPending = false; await pollFlightState(); }
});

const modeButtons = $$("[data-vo-mode]");
let modeSaving = false;
let modeVersion = 0;

/** Показать метод из конфигурации платы для следующего сеанса. */
function showFlightMode(state) {
  const names = {phase: "Фазовая корреляция", klt: "KLT", ccorr: "Кросс-корреляция"};
  for (const button of modeButtons) {
    const selected = button.dataset.voMode === state?.vo_mode;
    button.disabled = !state?.vo_mode || modeSaving || (!state.dual && button.dataset.voMode === "klt") ||
      (!state?.ccorr && button.dataset.voMode === "ccorr");
    button.classList.toggle("primary", selected);
    button.setAttribute("aria-pressed", String(selected));
  }
  $("#fl-mode-state").textContent = !state ? "Нет связи с платой"
    : !state.dual ? "Для выбора KLT установите на плату сборку с двумя трекерами."
    : names[state.vo_mode] ? `В конфигурации платы — ${names[state.vo_mode]}.`
    : "Не удалось определить алгоритм по vo.cfg.";
}
for (const button of modeButtons) button.addEventListener("click", async () => {
  modeSaving = true;
  ++modeVersion;
  modeButtons.forEach(b => b.disabled = true);
  try {
    const result = await post("/api/flight/vo-mode", {mode: button.dataset.voMode});
    if (result.ok) cfgLoaded = false;
  } catch (e) { toast(e.message, true); }
  finally {
    modeSaving = false;
    ++modeVersion;
    await pollFlightState();
  }
});

/** Текущая запись и журнал на плате без чтения CSV прошлых полётов. */
async function pollFlightState() {
  if (flightStatePending || document.hidden || !$("#tab-flight").classList.contains("active")) return;
  flightStatePending = true;
  const version = modeVersion;
  try {
    const d = await fetch("/api/flight/info?live=1", {cache:"no-store"}).then(r => r.json());
    if (!d.ok) throw new Error(d.msg);
    $("#fl-host").textContent = "· через " + (d.host === "luckfox-usb" ? "USB" : "Wi-Fi");
    if (d.names?.length && !$("#fl-table").querySelector("button")) {
      $("#fl-table").innerHTML = "<tr><th>полёт</th></tr>" +
        d.names.slice().reverse().map(name => `<tr><td>${name}</td></tr>`).join("");
    }
    showIrCut(d);
    if (!modeSaving && version === modeVersion) showFlightMode(d);
    const label = d.active ? (d.video ? "идёт" : "запускается") : d.rec ? "ожидает запуска vo" : "нет";
    tiles2("#fl-tiles", [[d.auto ? "ВКЛ" : "выкл", "автозапуск при включении"],
      [label, d.active ? "запись · " + d.active : "запись сейчас"],
      [(d.free_mb / 1024).toFixed(1) + " ГБ", `свободно (~${Math.round(d.free_mb / 30)} мин видео)`],
      [d.count, "полётов на плате"]]);
    $("#fl-runlog").textContent = d.log.join("\n") || "(журнала записи ещё нет)";
  } catch (e) {
    $("#fl-host").textContent = "· " + e.message;
    $("#fl-tiles").replaceChildren();
    showIrCut(null);
    if (!modeSaving && version === modeVersion) showFlightMode(null);
  } finally {
    flightStatePending = false;
  }
}
setInterval(pollFlightState, 3000);

/** Обновить таблицы полётов. Одновременно плату опрашивает только один запрос статистики. */
async function loadFlight() {
  pollFlightState();
  if (flightListPending) { flightListQueued = true; return; }
  flightListPending = true;
  try {
    await loadFlightTables();
  } finally {
    flightListPending = false;
    if (flightListQueued) { flightListQueued = false; loadFlight(); }
  }
}

async function loadFlightTables() {
  const d = await fetch("/api/flight/info").then(r => r.json()).catch(() => ({ ok: false, msg: "ошибка связи" }));
  if (!d.ok) {
    $("#fl-table").textContent = d.msg;
  } else {
    const rows = d.flights.slice().reverse().map((f) => `<tr><td><b>${f.name}</b></td><td>${f.binary && !f.frames ? "—" : flDur(f.dur)}</td>
      <td>${f.sampled ? "≈ " : ""}${f.binary && !f.frames ? "—" : f.ok_pct + " %"}${f.sampled ? " (конец)" : ""}</td><td>${f.video_mb} МБ</td><td>${f.mav_lines == null ? "✓" : f.mav_lines ? "✓ " + f.mav_lines : "—"}</td>
      <td title="${f.track ? `пройденный путь ${Math.round(f.track.dist)} м` : "нет track.csv"}">${f.track ? Math.round(Math.hypot(f.track.x, f.track.y)) + " м" : "—"}</td>
      <td>${f.binary ? '<span class="muted">Графики после скачивания</span>' : `<button data-fl-plot="${f.name}">Графики</button>`} <button data-fl-get="${f.name}"
        title="скачать на ПК все файлы полёта и собрать отладочное видео (точки и текст, как в вебе)">Скачать + отладка</button>
      <button class="danger" data-fl-del="${f.name}">Удалить</button></td></tr>`);
    $("#fl-table").innerHTML = "<tr><th>полёт</th><th>длит.</th><th>OK</th><th>видео</th><th>контроллер</th><th title=\"трекер: удаление от точки включения в конце\">от старта</th><th></th></tr>" +
      (rows.join("") || '<tr><td colspan="7" class="muted">полётов пока нет</td></tr>');
  }
  const loc = await (await fetch("/api/flight/local")).json();
  $("#fl-local").innerHTML = "<tr><th>полёт</th><th>скачан</th><th>размер</th><th></th><th></th></tr>" +
    (loc.map((f) => `<tr><td><b>${f.name}</b></td><td>${f.time}</td><td>${f.size_mb} МБ</td>
      <td><button class="danger" data-fl-local-delete="${f.name}">Удалить с ПК</button></td><td>
      <button data-fl-plot="${f.name}">Графики</button>
      ${f.compare ? `<button class="primary" data-fl-cmp-open="${f.name}" title="траектории vo и GPS контроллера, путь, расхождение — откроется в новой вкладке">Сравнение с GPS</button>` : ""}
      ${f.board_replay ? `<a target="_blank" rel="noopener" href="/flightfile/${encodeURIComponent(f.name)}/board_replay_compare.html">${f.pc_replay ? "Повторы ФК и GPS" : "Повтор на RV1106 и GPS"}</a>` : ""}
      ${f.board_gps || f.mav ? `<button data-fl-cmp="${f.name}" data-board-gps="${!!f.board_gps}" title="${f.board_gps ? "GPS из gps_track.csv этого полёта" : "GPS из внешнего лога контроллера (.bin)"}">${f.compare ? "Пересчитать с GPS" : "Сравнить с GPS"}</button>` : ""}
      ${f.debug ? `<button class="primary" data-fl-play="${f.name}/video_debug.mp4">▶ Отладочное видео</button>` : ""}
      ${f.mp4 ? `<button data-fl-play="${f.name}/video.mp4">▶ Видео</button>` : ""}
      ${f.points ? `<button data-fl-render="${f.name}" title="собрать video_debug.mp4 заново (из видео камеры и points.bin)">${f.debug ? "Пересобрать" : "Собрать отладочное"}</button>` : ""}
      ${f.mp4 ? `<button data-fl-stand="${f.mp4}">На стенде</button>` : ""}</td></tr>`).join("") ||
     '<tr><td colspan="5" class="muted">ещё ничего не скачано</td></tr>');
  $$("[data-fl-plot]").forEach((b) => b.addEventListener("click", () => flPlot(b.dataset.flPlot)));
  $$("[data-fl-get]").forEach((b) => b.addEventListener("click", async () => {
    await post("/api/flight/get", { name: b.dataset.flGet });
    toast("скачивание и сборка отладочного видео — ход в логе на вкладке «Плата»; по Wi-Fi долго");
  }));
  $$("[data-fl-play]").forEach((b) => b.addEventListener("click", () => flPlay(b.dataset.flPlay)));
  $$("[data-fl-render]").forEach((b) => b.addEventListener("click", () => post("/api/flight/render", { name: b.dataset.flRender })));
  $$("[data-fl-cmp-open]").forEach((b) => b.addEventListener("click", () =>
    window.open(`/flightfile/${encodeURIComponent(b.dataset.flCmpOpen)}/track_compare.html`, "_blank")));
  $$("[data-fl-cmp]").forEach((b) => b.addEventListener("click", () => flCompare(b.dataset.flCmp, b.dataset.boardGps === "true")));
  $$("[data-fl-del]").forEach((b) => b.addEventListener("click", () => flDelete({ name: b.dataset.flDel },
    `Удалить полёт ${b.dataset.flDel} с платы? Видео и журналы пропадут (скачанная на ПК копия останется).`)));
  $$("[data-fl-local-delete]").forEach(b => b.addEventListener("click", () => flDeleteLocal(b)));
  $$("[data-fl-stand]").forEach((b) => b.addEventListener("click", async () => {
    const d2 = await post("/api/stand/run", { source: b.dataset.flStand, where: "pc", gui: true });
    if (d2.ok) toast("прогон записи полёта на ПК-стенде — окна OpenCV, итог на вкладке «Стенд»");
  }));
}

/**
 * Построить сравнение с GPS записи или выбрать внешний лог для старого полёта.
 * @param boardGps есть ли пригодные GPS-точки в записи
 * @param name имя скачанного полёта
 */
async function flCompare(name, boardGps) {
  let log = "";
  if (!boardGps) {
    const d = await (await fetch("/api/fclogs")).json();
    if (!d.logs.length) { toast("нет логов контроллера (.bin) в папке " + d.dir); return; }
    log = d.logs[0].name;                       // самый новый
    if (d.logs.length > 1) {
      const list = d.logs.map((l, i) => `${i + 1}) ${l.name}  (${l.size_mb} МБ, ${l.time})`).join("\n");
      const ans = prompt(`Лог контроллера для полёта ${name} (папка ${d.dir}).\nНомер:\n${list}`, "1");
      if (ans === null) return;
      const i = parseInt(ans, 10) - 1;
      if (!(i >= 0 && i < d.logs.length)) { toast("нет такого номера"); return; }
      log = d.logs[i].name;
    }
  }
  const r = await post("/api/flight/compare", { name, log });
  if (!r.ok) return;
  // задание идёт ~1 мин: когда закончится — сообщить и перерисовать список
  const t0 = Date.now(), timer = setInterval(async () => {
    const j = await (await fetch("/api/job")).json();
    if (!j.running || Date.now() - t0 > 600000) {
      clearInterval(timer);
      if (j.name === "Сравнение с GPS " + name && !j.running) {
        const reason = (j.lines || []).filter(line => line && !line.startsWith("$ ") && !line.startsWith("—")).pop();
        toast(j.code === 0 ? "Сравнение с GPS готово" : (reason || "Ошибка сравнения — см. лог на вкладке «Плата»"), j.code !== 0);
      }
      loadFlight();
    }
  }, 3000);
}

/**
 * Удалить полёт(ы) с платы — после подтверждения; затем обновить таблицу.
 * @param body {name: "NNN_…"} — один полёт, {all: true} — все (кроме того, что пишется сейчас)
 * @param question текст вопроса «точно удалить?»
 */
async function flDelete(body, question) {
  if (!confirm(question)) return;
  toast("удаляю…");
  await post("/api/flight/delete", body);     // post сам покажет ответ («N deleted, free … MB»)
  loadFlight();
}

/**
 * @brief Удалить выбранную локальную копию и закрыть связанные с ней результаты.
 * @param button Кнопка в строке скачанного полёта.
 */
async function flDeleteLocal(button) {
  const name = button.dataset.flLocalDelete;
  if (!confirm(`Удалить с ПК папку ${name} вместе с видео, логами и отчётами? Копия на плате сохранится, если она там есть.`)) return;
  button.disabled = true;
  try {
    const result = await post("/api/flight/local/delete", {name});
    if (!result.ok) return;
    if ($("#fl-video").getAttribute("src")?.startsWith(`/flightfile/${name}/`)) $("#fl-player-close").click();
    if (flCur === name) {
      flCur = "";
      flCharts.forEach(chart => chart.destroy());
      flCharts = [];
      flTrackChart?.destroy();
      flTrackChart = null;
      flDrawTrack({x: [], y: []});
      flDrawPath({x: [], y: [], mode: []});
      $("#fl-comparison").hidden = true;
      $("#fl-comparison-frame").removeAttribute("src");
      for (const id of ["fl-sum", "fl-tk-src", "fl-tk-sum", "fl-log"]) $("#" + id).replaceChildren();
      $("#fl-sel").textContent = "— выберите в таблице «Графики»";
    }
    button.closest("tr").remove();
    await loadFlight();
  } catch (e) { toast(e.message, true); }
  finally { button.disabled = false; }
}

/**
 * Проиграть видео скачанного полёта на карточке «Полёт».
 * @param path "ИМЯ/video_debug.mp4" или "ИМЯ/video.mp4"
 */
function flPlay(path) {
  const [name, file] = path.split("/");
  $("#fl-player").style.display = "";
  $("#fl-player-title").textContent = (file === "video_debug.mp4" ? "Отладочное видео " : "Видео ") + name;
  const v = $("#fl-video");
  v.src = `/flightfile/${encodeURIComponent(name)}/${file}`;
  v.play().catch(() => {});
  $("#fl-player").scrollIntoView({ behavior: "smooth", block: "start" });
}

/** Путь vo на холсте: зелёный — OK, жёлтый — PRED, красный — LOST; старт — серая точка. */
function flDrawPath(D) {
  const c = $("#fl-path"), ctx = c.getContext("2d");
  ctx.clearRect(0, 0, c.width, c.height);
  const pts = D.x.map((x, i) => [x, D.y[i], D.mode[i]]).filter((p) => p[0] != null && p[1] != null);
  if (!pts.length) return;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const [x, y] of pts) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  const pad = 20, k = Math.min((c.width - 2 * pad) / Math.max(x1 - x0, 1), (c.height - 2 * pad) / Math.max(y1 - y0, 1));
  const ox = (c.width - k * (x1 - x0)) / 2 - k * x0, oy = (c.height - k * (y1 - y0)) / 2 - k * y0;
  const col = { OK: "#4ade80", PRED: "#eab308", LOST: "#f87171" };
  ctx.lineWidth = 2;
  for (let i = 1; i < pts.length; i++) {
    ctx.strokeStyle = col[pts[i][2]] || "#8a94a0";
    ctx.beginPath();
    ctx.moveTo(ox + k * pts[i - 1][0], oy + k * pts[i - 1][1]);
    ctx.lineTo(ox + k * pts[i][0], oy + k * pts[i][1]);
    ctx.stroke();
  }
  ctx.fillStyle = "#8a94a0";
  ctx.beginPath(); ctx.arc(ox + k * pts[0][0], oy + k * pts[0][1], 5, 0, 7); ctx.fill();
  ctx.font = "12px sans-serif";
  ctx.fillText(`${Math.round(x1 - x0)} × ${Math.round(y1 - y0)} px   ━ OK  ━ PRED  ━ LOST`, 8, c.height - 8);
}

/** Шаг сетки: «круглое» число (1, 2, 5 × 10ⁿ) метров, чтобы на холсте было ~5–10 линий. */
const flNiceStep = (span) => { const p = Math.pow(10, Math.floor(Math.log10(Math.max(span, 1e-3) / 6)));
  return [1, 2, 5, 10].map((m) => m * p).find((s) => span / s <= 10); };

/**
 * Маршрут трекера в метрах: одинаковый масштаб по X и Y, сетка с подписями, цвет — режим vo,
 * старт — серый кружок, конец — синий, самая дальняя точка — крестик.
 */
function flDrawTrack(T) {
  const c = $("#fl-track"), ctx = c.getContext("2d");
  ctx.clearRect(0, 0, c.width, c.height);
  const n = T.x.length;
  if (!n) return;
  let x0 = 0, x1 = 0, y0 = 0, y1 = 0;                         // старт (0, 0) всегда в кадре
  for (let i = 0; i < n; i++) { x0 = Math.min(x0, T.x[i]); x1 = Math.max(x1, T.x[i]); y0 = Math.min(y0, T.y[i]); y1 = Math.max(y1, T.y[i]); }
  const span = Math.max(x1 - x0, y1 - y0, 2), pad = 36;
  const k = Math.min((c.width - 2 * pad) / Math.max(x1 - x0, span * 0.2), (c.height - 2 * pad) / Math.max(y1 - y0, span * 0.2));
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const X = (x) => c.width / 2 + k * (x - cx), Y = (y) => c.height / 2 - k * (y - cy);   // Y вверх
  // сетка
  const step = flNiceStep(Math.max(c.width, c.height) / k);
  ctx.strokeStyle = css("--line"); ctx.fillStyle = "#8a94a0"; ctx.font = "11px sans-serif"; ctx.lineWidth = 1;
  for (let g = Math.ceil((cx - c.width / 2 / k) / step) * step; X(g) < c.width; g += step) {
    ctx.beginPath(); ctx.moveTo(X(g), 0); ctx.lineTo(X(g), c.height); ctx.stroke(); ctx.fillText(`${+g.toFixed(3)}`, X(g) + 2, c.height - 4);
  }
  for (let g = Math.ceil((cy - c.height / 2 / k) / step) * step; Y(g) > 0; g += step) {
    ctx.beginPath(); ctx.moveTo(0, Y(g)); ctx.lineTo(c.width, Y(g)); ctx.stroke(); ctx.fillText(`${+g.toFixed(3)}`, 2, Y(g) - 2);
  }
  // маршрут
  const col = { OK: "#16a34a", PRED: "#ca8a04", LOST: "#dc2626" };
  ctx.lineWidth = 2;
  for (let i = 1; i < n; i++) {
    ctx.strokeStyle = col[T.mode[i]] || "#8a94a0";
    ctx.beginPath(); ctx.moveTo(X(T.x[i - 1]), Y(T.y[i - 1])); ctx.lineTo(X(T.x[i]), Y(T.y[i])); ctx.stroke();
  }
  const dot = (x, y, color, r) => { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(X(x), Y(y), r, 0, 7); ctx.fill(); };
  dot(0, 0, "#6b7280", 6);
  dot(T.x[n - 1], T.y[n - 1], "#2563eb", 6);
  ctx.fillStyle = "#111"; ctx.font = "12px sans-serif";
  ctx.fillText(`сетка ${step} м   ● старт  ● конец   ━ OK ━ PRED ━ LOST   ↑ Y`, 8, 14);
}

/** Трекер выбранного полёта: итоги, маршрут, график X/Y/удаления и высоты по времени. */
async function flTrack(name) {
  const T = await (await fetch("/api/flight/track?name=" + encodeURIComponent(name))).json()
    .catch(() => ({ ok: false, msg: "ошибка сервера" }));
  if (flCur !== name) return;
  if (flTrackChart) { flTrackChart.destroy(); flTrackChart = null; }
  if (!T.ok) {
    $("#fl-tk-src").textContent = "— " + T.msg;
    $("#fl-tk-sum").innerHTML = "";
    flDrawTrack({ x: [], y: [], mode: [] });
    return;
  }
  const S = T.summary, P = T.params || {};
  $("#fl-tk-src").textContent = `— ${T.source}; угол обзора ${P.hfov_deg ?? "?"}°, высота: контроллер ${S.mav_pct} % точек`;
  tiles2("#fl-tk-sum", [[`${S.end_r} м`, `от старта в конце (X ${S.end_x >= 0 ? "+" : ""}${S.end_x}, Y ${S.end_y >= 0 ? "+" : ""}${S.end_y})`],
    [`${S.dist} м`, "пройденный путь"], [`${S.far_r} м`, `дальше всего от старта (на ${flDur(S.far_t)})`],
    [S.h_max == null ? "—" : `${S.h_max} м`, "наибольшая высота H"], [`${S.lost_pct} %`, "точек в LOST (путь стоит)"]]);
  flDrawTrack(T);
  const grid = css("--line"), xy = (ys) => T.t.map((t, i) => ({ x: t, y: ys[i] }));
  const lin = (label, ys, color, axis) => ({ label, data: xy(ys), borderColor: color, backgroundColor: color,
    borderWidth: 1.5, pointRadius: 0, yAxisID: axis || "y" });
  flTrackChart = new Chart($("#fl-ch-track"), { type: "line", data: { datasets: [
    lin("X, м", T.x, C_GOOD()), lin("Y, м", T.y, C_TREND()),
    lin("от старта, м", T.x.map((x, i) => Math.hypot(x, T.y[i])), "#111827"),
    lin("высота H, м", T.h, "#6250d6", "y2")] },
    options: { maintainAspectRatio: false, animation: false, parsing: false,
      interaction: { mode: "nearest", intersect: false }, plugins: { legend: { labels: { boxWidth: 12 } } },
      scales: { x: { type: "linear", title: { display: true, text: "время, с" }, grid: { color: grid } },
                y: { title: { display: true, text: "метры" }, grid: { color: grid } },
                y2: { position: "right", title: { display: true, text: "высота, м" }, grid: { display: false } } } } });
}

/** @brief Показать готовое сравнение GPS/VO выбранного полёта, если оно рассчитано. */
async function flComparison(name) {
  const box = $("#fl-comparison"), frame = $("#fl-comparison-frame");
  box.hidden = true;
  frame.removeAttribute("src");
  const url = `/flightfile/${encodeURIComponent(name)}/trajectory_compare.html`;
  try {
    const response = await fetch(url, { method: "HEAD", cache: "no-store" });
    // Ответ предыдущего выбора не должен подменять текущий полёт.
    if (flCur !== name || !response.ok) return;
    $("#fl-comparison-link").href = url;
    frame.src = url;
    box.hidden = false;
  } catch (_) { /* Остальные графики доступны и без готового сравнения. */ }
}

/** Графики и журнал выбранного полёта. */
async function flPlot(name) {
  flCur = name;
  flComparison(name);
  $("#fl-sel").textContent = "— " + name + " · загружаю…";
  const D = await (await fetch("/api/flight/data?name=" + encodeURIComponent(name))).json();
  if (flCur !== name) return;
  if (!D.ok) { $("#fl-sel").textContent = "— " + D.msg; return; }
  $("#fl-sel").textContent = `— ${name} · ${D.n} точек графика (каждый 5-й кадр)`;
  const cnt = (m) => D.mode.filter((x) => x === m).length;
  const n = Math.max(1, D.mode.length), tEnd = D.t.length ? D.t[D.t.length - 1] : 0;
  const nz = D.noise.filter((v) => v != null && v >= 0), alt = D.alt_rel_m.filter((v) => v != null);
  tiles2("#fl-sum", [[flDur(tEnd || 0), "длительность"], [(100 * cnt("OK") / n).toFixed(1) + " %", "кадров OK"],
    [(100 * cnt("LOST") / n).toFixed(1) + " %", "кадров LOST"],
    [nz.length ? (nz.reduce((a, b) => a + b, 0) / nz.length).toFixed(2) : "—", "шум камеры, σ"],
    [alt.length ? Math.max(...alt).toFixed(0) + " м" : "—", "наибольшая высота (контроллер)"]]);
  flDrawPath(D);
  flTrack(name);              // маршрут в метрах — отдельным запросом (сервер строит его по track.csv)

  flCharts.forEach((c) => c.destroy());
  flCharts = [];
  const grid = css("--line"), xy = (ys) => D.t.map((t, i) => ({ x: t, y: ys[i] })).filter((p) => p.y != null);
  const lin = (label, ys, color, axis) => ({ label, data: xy(ys), borderColor: color, backgroundColor: color,
    borderWidth: 1.5, pointRadius: 0, yAxisID: axis || "y" });
  const opts = (y1title, y2title) => ({ maintainAspectRatio: false, animation: false, parsing: false,
    interaction: { mode: "nearest", intersect: false }, plugins: { legend: { labels: { boxWidth: 12 } } },
    scales: { x: { type: "linear", title: { display: true, text: "время, с" }, grid: { color: grid } },
              y: { title: { display: true, text: y1title }, grid: { color: grid } },
              ...(y2title ? { y2: { position: "right", title: { display: true, text: y2title }, grid: { display: false } } } : {}) } });
  const lost = D.mode.map((m) => (m === "LOST" ? 0 : null));
  flCharts.push(new Chart($("#fl-ch-pts"), { type: "line", data: { datasets: [
    lin("точек", D.points, C_GOOD()), lin("согласных", D.inliers, "#1baf7a"),
    { ...lin("LOST", lost, C_BAD()), pointRadius: 2, showLine: false }] }, options: opts("точек") }));
  flCharts.push(new Chart($("#fl-ch-mav"), { type: "line", data: { datasets: [
    lin("крен, °", D.roll_deg, C_GOOD()), lin("тангаж, °", D.pitch_deg, C_TREND()),
    lin("высота, м", D.alt_rel_m, "#6250d6", "y2")] }, options: opts("градусы", "метры") }));

  const L = await (await fetch("/api/flight/log?name=" + encodeURIComponent(name))).json();
  if (flCur !== name) return;
  $("#fl-log").textContent = L.ok ? L.text : "(журнал доступен, пока плата видна: " + (L.msg || L.text || "") + ")";
}

$("#fl-refresh").addEventListener("click", loadFlight);
$("#fl-player-close").addEventListener("click", () => { const v = $("#fl-video"); v.pause(); v.removeAttribute("src");
  v.load(); $("#fl-player").style.display = "none"; });
$("#fl-del-all").addEventListener("click", () => flDelete({ all: true },
  "Удалить ВСЕ полёты с платы? Видео и журналы пропадут (скачанные на ПК копии останутся; полёт, который пишется сейчас, не тронется)."));
// Кнопки действий (data-action, обрабатывает board.js) — через несколько секунд обновить состояние.
$$("#tab-flight button[data-action]").forEach((b) => b.addEventListener("click", () => setTimeout(loadFlight, 4000)));
