/**
 * @file stand.js
 * @brief Вкладка «Стенд»: где считать, галерея снимков, запуск, итог и траектория, настройки vo_desktop.cfg.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

// ---------------- Стенд ----------------
// Всё, что летит, — из формы vo_desktop.cfg (п. 4); снимок — из галереи (только 1920×1080); режим — ПК или плата.
let standLoaded = false, srcList = [], srcSel = "", where = "model", dcfgOrig = {};

/** Галерея и настройки стенда (при первом открытии вкладки и по «Перечитать»). */
async function loadStand() {
  standLoaded = true;
  srcList = await (await fetch("/api/sources")).json();
  const d = await (await fetch("/api/dcfg")).json();
  $("#dcfg-time").textContent = "· изменён " + d.time;
  const flight = d.sections.find(section => section.items.some(item => item.key === "--period"));
  if (flight) flight.title = "Полёт по восьмёрке";
  dcfgOrig = buildForm($("#dcfg-form"), d.sections);
  const period = $("#dcfg-form [data-key='--period']");
  const duration = $("#dcfg-form [data-key='--dur']");
  duration.type = "number";
  duration.step = "any";
  duration.min = "0";
  period.type = "hidden";
  const row = period.closest(".cfg-item");
  row.querySelector("code").textContent = "Кругов за прогон";
  const count = document.createElement("output");
  count.id = "st-laps";
  count.setAttribute("aria-live", "polite");
  period.after(count);
  duration.closest(".cfg-item").after(row);
  $("#dcfg-form").querySelectorAll("[data-key]").forEach((i) => i.addEventListener("input", standWhat));
  if (!srcSel || !srcList.find((x) => x.path === srcSel)) {     // по умолчанию — снимок из vo_desktop.cfg
    const cur = srcList.find((x) => x.name === d.map);
    srcSel = cur ? cur.path : (srcList[0] || {}).path || "";
  }
  lapRequest = "";
  drawGallery();
}

/** Значение поля формы настроек стенда (или ""). */
function dcfgVal(key) {
  const i = $("#dcfg-form").querySelector(`[data-key="${key}"]`);
  return i ? i.getValue() : "";
}

const LAP_SPEED = 3000; // Средняя скорость базовой восьмёрки в пикселях камеры за секунду.
const lapGeometry = ["-w", "-h", "--scale", "--fov", "--crop", "--size", "--yaw-follow",
                     "--rot", "--bank", "--tilt", "--shake", "--shake-rot"];
const lapNumber = new Intl.NumberFormat("ru-RU", { maximumFractionDigits: 3 });
let lapRequest = "", lapTimer, lapLength = 0, lapMessage = "";

/** Обновить геометрию только при смене снимка или формы восьмёрки. Длительность меняет число кругов сразу. */
function updateLaps() {
  const geometry = Object.fromEntries(lapGeometry.map(key => [key, dcfgVal(key)]));
  const payload = JSON.stringify({ source: srcSel, geometry });
  if (payload !== lapRequest) {
    clearTimeout(lapTimer);
    lapRequest = payload;
    lapLength = 0;
    lapMessage = srcSel ? "Расчёт…" : "Выберите снимок.";
    if (srcSel) lapTimer = setTimeout(async () => {
      let length = 0, message = "";
      try {
        const res = await fetch("/api/stand/lap", { method: "POST",
          headers: { "Content-Type": "application/json" }, body: payload });
        const data = await res.json();
        if (!res.ok) throw new Error(data.msg);
        length = data.length_px;
      } catch (e) { message = e.message || "Не удалось рассчитать круг."; }
      if (payload !== lapRequest) return;
      lapLength = length;
      lapMessage = message;
      standWhat();
    }, 150);
  }
  const dur = Number(dcfgVal("--dur"));
  const period = lapLength / LAP_SPEED;
  const laps = dur / period;
  const valid = period > 0 && dur > 0 && Number.isFinite(laps);
  const field = $("#dcfg-form [data-key='--period']");
  field.value = valid ? String(period) : "";
  $("#st-laps").textContent = valid ? lapNumber.format(laps) : "—";
  field.closest(".cfg-item").querySelector(".cfg-help").textContent = valid ?
    `Средняя скорость 3 000 пикс/с · ${lapNumber.format(period)} с на круг · ${Math.round(lapLength)} пикс. за круг` :
    (lapMessage || "Введите длительность больше нуля.");
  $("#st-run").disabled = $("#dcfg-save").disabled = !valid;
  return valid ? ` · кругов: ${lapNumber.format(laps)} при 3 000 пикс/с` : "";
}

/** Строка «что полетит»: снимок, где считать и главные настройки полёта из формы. */
function standWhat() {
  if (!$("#st-laps")) return;
  const laps = updateLaps();
  const cur = srcList.find((x) => x.path === srcSel);
  const name = cur ? cur.name.replace(/^1920x1080_/, "").replace(/\.\w+$/, "") : "—";
  $("#st-what").textContent = `Полетит: снимок ${name}, ${where === "board" ? "трекер на плате" : where === "model" ? "ПК с моделью времени Luckfox" : "трекер на ПК"}` +
    (where === "board" && $("#st-rt").checked ? " (как камера)" : "") +
    ` · кадр ${dcfgVal("-w")}×${dcfgVal("-h")}, scale ${dcfgVal("--scale")}${laps},` +
    ` прогон ${dcfgVal("--dur")} с, ${dcfgVal("--fps")} кадров/с`;
}

/** Превью снимков; клик — выбрать. */
function drawGallery() {
  const g = $("#gallery");
  g.innerHTML = "";
  for (const s of srcList) {
    const el = document.createElement("div");
    el.className = "gal-item" + (s.path === srcSel ? " sel" : "");
    el.innerHTML = `<img loading="lazy" alt=""><div></div>`;
    el.querySelector("img").src = "/thumb/" + s.kind + "/" + encodeURIComponent(s.name);
    el.querySelector("div").textContent = s.name.replace(/^1920x1080_/, "").replace(/\.(jpg|png)$/i, "");
    el.title = s.name;
    el.addEventListener("click", () => { srcSel = s.path; drawGallery(); });
    g.appendChild(el);
  }
  const cur = srcList.find((x) => x.path === srcSel);
  $("#src-sel").textContent = cur ? "· выбрано: " + cur.name : "";
  standWhat();
}

$$("[data-where]").forEach((b) => b.addEventListener("click", () => {
  where = b.dataset.where;
  $("#st-rt-box").classList.toggle("hidden", where !== "board");   // «как камера» — только для трекера на плате
  $$("[data-where]").forEach((x) => x.classList.toggle("on", x === b));
  standWhat();
}));
$("#st-rt").addEventListener("change", standWhat);

/** Сохранить изменения формы в vo_desktop.cfg (если есть). @return false — ошибка сохранения */
async function dcfgSave(quiet) {
  if (!dcfgVal("--period")) return false;
  const values = formChanges($("#dcfg-form"), dcfgOrig);
  if (!Object.keys(values).length) { if (!quiet) toast("ничего не изменено"); return true; }
  const d = await post("/api/dcfg", { values });
  if (d.ok) await loadStand();
  return d.ok;
}

$("#st-run").addEventListener("click", async () => {
  if (!(await dcfgSave(true))) return;     // что в форме — то и летит
  $("#st-log").textContent = "";
  $("#st-sum").textContent = "";
  $("#st-sum-state").textContent = "";
  $("#st-tiles").innerHTML = "";
  stLogSince = 0;
  await post("/api/stand/run", { source: srcSel, where, gui: $("#st-gui").checked,
                                 realtime: where === "board" && $("#st-rt").checked });
});
$("#st-stop").addEventListener("click", () => post("/api/stand/stop"));
$("#dcfg-reload").addEventListener("click", loadStand);
$("#dcfg-save").addEventListener("click", () => dcfgSave(false));
$("#dcfg-reset").addEventListener("click", async () => {
  if (!confirm("Вернуть настройки стенда по умолчанию (vo_desktop.default.cfg)? Текущие значения пропадут.")) return;
  const d = await post("/api/dcfg/reset");
  if (d.ok) loadStand();
});
// Полный кадр камеры платы 1920×1080 (тот же участок земли, что 960×540 со scale 0.35) — для честного времени.
$("#st-fullframe").addEventListener("click", () => {
  const set = { "-w": "1920", "-h": "1080", "--scale": "0.175", "--fdw": "480" };
  for (const [k, v] of Object.entries(set)) {
    const i = $("#dcfg-form").querySelector(`[data-key="${k}"]`);
    if (i) i.value = v;
  }
  standWhat();
  toast("кадр 1920×1080 — сохранится при запуске");
});

/** Траектория: истина (зелёная) и vo (красная) в одном масштабе, ось Y вниз (как на кадре). */
function drawPlot(truth, vo) {
  const c = $("#plot"), ctx = c.getContext("2d");
  ctx.clearRect(0, 0, c.width, c.height);
  const all = truth.concat(vo);
  if (!all.length) return;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const [x, y] of all) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  const pad = 24, k = Math.min((c.width - 2 * pad) / Math.max(x1 - x0, 1), (c.height - 2 * pad) / Math.max(y1 - y0, 1));
  const ox = (c.width - k * (x1 - x0)) / 2 - k * x0, oy = (c.height - k * (y1 - y0)) / 2 - k * y0;
  const line = (pts, color, w) => {
    if (!pts.length) return;
    ctx.strokeStyle = color; ctx.lineWidth = w; ctx.beginPath();
    pts.forEach(([x, y], i) => (i ? ctx.lineTo(ox + k * x, oy + k * y) : ctx.moveTo(ox + k * x, oy + k * y)));
    ctx.stroke();
    const [lx, ly] = pts[pts.length - 1];
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(ox + k * lx, oy + k * ly, 4, 0, 7); ctx.fill();
  };
  ctx.fillStyle = "#8a94a0";
  ctx.beginPath(); ctx.arc(ox, oy, 4, 0, 7); ctx.fill();      // старт (0, 0)
  line(truth, "#4ade80", 2);
  line(vo, "#f87171", 1.5);
  ctx.fillStyle = "#8a94a0"; ctx.font = "12px sans-serif";
  ctx.fillText(`${Math.round(x1 - x0)} × ${Math.round(y1 - y0)} px`, 8, c.height - 8);
}

/** Плитки с главными числами итога. */
function tiles(list) {
  $("#st-tiles").innerHTML = list.map(([v, t]) => `<div class="tile"><b>${v}</b><span>${t}</span></div>`).join("");
}

let stLogSince = 0;
/** Раз в секунду (если вкладка открыта): путь по CSV, итог, лог прогона. */
async function pollStand() {
  if (!$("#tab-stand").classList.contains("active")) return;
  try {
    const L = await (await fetch("/api/stand/live")).json();
    if (L.found) {
      drawPlot(L.truth, L.vo);
      $("#st-csv").textContent = "· " + L.csv + " · " + L.frames + " кадров";
      const l = L.last;
      if (l) $("#st-live").textContent = `кадр ${l.frame}  t ${(+l.t).toFixed(1)} с  ошибка ${(+l.err_px).toFixed(1)} px  ${l.mode}  ` +
        `точек ${l.points} (согл. ${l.inliers}, ячеек ${l.cells})  feig ${l.feig}  fdw ${l.fdw}`;
    }
    const S = await (await fetch("/api/stand/summary")).json();
    if (S.found) {
      $("#st-sum").textContent = S.text;
      $("#st-sum-state").textContent = S.running ? "· ещё идёт" : "· готов";
      const m = S.m;
      tiles([[m.ok != null ? m.ok.toFixed(1) + " %" : "—", "OK кадров"],
             [m.rms_pct != null ? m.rms_pct.toFixed(3) + " %" : "—", "средняя ошибка (rms), % пути"],
             [m.final != null ? m.final.toFixed(3) + " %" : "—", "ошибка в конце, % пути"],
             [m.trk != null ? m.trk.toFixed(1) + " мс" : "—", m.model_ms != null ? "трекер на ПК" : "трекер на кадр"]].concat(m.model_ms != null ? [
             [m.model_ms.toFixed(1) + " мс", "оценка трекера Luckfox на кадр"]] : []).concat(m.drop_pct != null ? [
             [m.drop_pct.toFixed(1) + " %", "кадров пропущено (как камера)"],
             [`${m.lat.toFixed(0)} / ${m.lat_max.toFixed(0)} мс`, "задержка съёмка → результат: средняя / наибольшая"]] : []));
      if (!S.running) $("#st-sum-box").open = true;
    }
    const d = await (await fetch("/api/job?kind=stand&since=" + stLogSince)).json();
    $("#st-job").textContent = d.kind === "stand" && d.name ? `· ${d.name}${d.running ? " — идёт…" : ""}` : "";
    if (d.kind === "stand") {
      const log = $("#st-log");
      if (d.total < stLogSince) { log.textContent = ""; stLogSince = 0; return; }
      if (d.lines.length) {
        const stick = log.scrollTop + log.clientHeight >= log.scrollHeight - 20;
        log.textContent += d.lines.join("\n") + "\n";
        stLogSince = d.total;
        if (stick) log.scrollTop = log.scrollHeight;
      }
    }
  } catch (e) { /* ничего */ }
}
