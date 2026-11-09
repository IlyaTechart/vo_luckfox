// Веб-интерфейс vo_luckfox: вкладки, состояние платы, действия с живым логом, видео, форма vo.cfg.
"use strict";
const $ = (s) => document.querySelector(s);
const $$ = (s) => document.querySelectorAll(s);

/** Короткое сообщение в углу экрана. */
function toast(msg, bad) {
  const t = $("#toast");
  t.textContent = msg;
  t.className = "show" + (bad ? " bad" : "");
  clearTimeout(t._h);
  t._h = setTimeout(() => (t.className = ""), 4000);
}

/** POST с JSON, ответ — JSON {ok, msg}. */
async function post(url, body) {
  const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" },
                               body: JSON.stringify(body || {}) });
  const d = await r.json().catch(() => ({ ok: false, msg: "ошибка сервера" }));
  toast(d.msg || (d.ok ? "готово" : "ошибка"), !d.ok);
  return d;
}

// ---------------- Вкладки ----------------
$$("#tabs button[data-tab]").forEach((b) =>
  b.addEventListener("click", () => {
    $$("#tabs button").forEach((x) => x.classList.remove("active"));
    $$(".tab").forEach((x) => x.classList.remove("active"));
    b.classList.add("active");
    $("#tab-" + b.dataset.tab).classList.add("active");
    if (b.dataset.tab === "cfg" && !cfgLoaded) loadCfg();
    if (b.dataset.tab === "stand" && !standLoaded) loadStand();
    if (b.dataset.tab === "sweep") { if (!sweepLoaded) loadSweep(); else loadSweepList(); if (!exLoaded) exLoad(); }
    if (b.dataset.tab === "hist") loadHist();
    if (b.dataset.tab === "docs") loadDocs();
  }));

// ---------------- Состояние платы ----------------
function chip(id, on, text) {
  const c = $(id);
  c.className = "chip " + (on ? "on" : "off");
  c.textContent = text;
}

let streamOn = false;
async function pollStatus() {
  try {
    const s = await (await fetch("/api/status")).json();
    chip("#chip-usb", s.usb, "USB " + (s.usb ? "●" : "○"));
    chip("#chip-wifi", s.wifi, "Wi-Fi " + (s.wifi ? "●" : "○"));
    chip("#chip-vo", s.vo, s.vo ? "vo работает" : "vo стоит");
    $("#t-build").textContent = s.build_vo;
    $("#t-desktop").textContent = s.build_desktop;
    $("#t-cfg").textContent = s.cfg;
    const st = s.stream;
    if (st.running !== streamOn) setVideo(st.running);
    $("#v-state").textContent = st.running
      ? `· идёт ${st.seconds} с через ${st.host === "luckfox-usb" ? "USB" : "Wi-Fi"}${st.recording ? " · ● запись" : ""}`
      : "";
    if (st.last) $("#v-last").textContent = st.last;
    $$("button[data-action]").forEach((b) => (b.disabled = s.job.running));
  } catch (e) { /* сервер перезапускается — попробуем позже */ }
}

function setVideo(on) {
  streamOn = on;
  const img = $("#video");
  if (on) {
    img.src = "/video.mjpg?t=" + Date.now();     // новый адрес — браузер открывает поток заново
    img.classList.add("on");
    $("#video-empty").classList.add("hidden");
  } else {
    img.removeAttribute("src");
    img.classList.remove("on");
    $("#video-empty").classList.remove("hidden");
  }
}

// ---------------- Действия и лог ----------------
let logSince = 0, logJob = "";
async function pollLog() {
  try {
    const d = await (await fetch("/api/job?since=" + logSince)).json();
    const log = $("#log");
    if (d.name !== logJob) { logJob = d.name; }
    $("#job-name").textContent = d.name ? `· ${d.name}${d.running ? " — выполняется…" : ""}` : "";
    if (d.total < logSince) { log.textContent = ""; logSince = 0; return; }   // началась новая команда
    if (d.lines.length) {
      const stick = log.scrollTop + log.clientHeight >= log.scrollHeight - 20;
      for (const l of d.lines) {
        const span = document.createElement("span");
        if (/ОШИБКА|error|Error|failed|not found/.test(l)) span.className = "err";
        else if (/^— готово|deployed|Built target vo$|saved|sent/.test(l)) span.className = "ok";
        span.textContent = l + "\n";
        log.appendChild(span);
      }
      logSince = d.total;
      if (stick) log.scrollTop = log.scrollHeight;
    }
  } catch (e) { /* ничего */ }
}

$$("button[data-action]").forEach((b) =>
  b.addEventListener("click", async () => {
    $("#log").textContent = "";
    logSince = 0;
    await post("/api/action/" + b.dataset.action);
  }));

$("#btn-stream").addEventListener("click", async () => {
  const rec = $("#rec").checked
    ? ($("#rec-name").value.trim() || "debug_" + new Date().toISOString().replace(/[-:T]/g, "").slice(0, 15).replace(/(\d{8})(\d{6})/, "$1_$2"))
    : "";
  toast("копирую vo и vo.cfg на плату и запускаю…");
  const d = await post("/api/stream/start", { keys: $("#keys").value, record: rec });
  if (d.ok) setVideo(true);
});
$("#btn-run").addEventListener("click", async () => {
  $("#log").textContent = "";
  logSince = 0;
  await post("/api/action/run", { keys: $("#keys").value });
});
$("#btn-stop").addEventListener("click", async () => {
  await post("/api/action/stop_board");
  setVideo(false);
});

// ---------------- Формы настроек (vo.cfg и vo_desktop.cfg) ----------------
/**
 * Нарисовать форму по разобранному файлу: разделы, поля, подсказки; изменённые поля подсвечиваются.
 * @param form     контейнер
 * @param sections [{title, items:[{key, value, help, toggle}]}] от сервера
 * @return словарь исходных значений {ключ: значение}
 */
function buildForm(form, sections) {
  const orig = {};
  form.innerHTML = "";
  for (const sec of sections) {
    if (!sec.items.length) continue;
    const h = document.createElement("h3");
    h.textContent = sec.title;
    form.appendChild(h);
    for (const it of sec.items) {
      orig[it.key] = it.value;
      const row = document.createElement("div");
      row.className = "cfg-item";
      row.innerHTML = `<code></code><div class="ctl"></div><div class="cfg-help"></div>`;
      row.querySelector("code").textContent = it.key;
      row.querySelector(".cfg-help").textContent = it.help;
      const ctl = row.querySelector(".ctl");
      let input;
      if (it.toggle) {
        ctl.innerHTML = `<label class="switch"><input type="checkbox"><span></span></label>`;
        input = ctl.querySelector("input");
        input.checked = it.value === "1";
        input.getValue = () => (input.checked ? "1" : "0");
      } else {
        input = document.createElement("input");
        input.type = "text";
        input.value = it.value;
        input.getValue = () => input.value.trim();
        ctl.appendChild(input);
      }
      input.dataset.key = it.key;
      const mark = () => row.classList.toggle("changed", input.getValue() !== orig[it.key]);
      input.addEventListener("input", mark);
      input.addEventListener("change", mark);
      form.appendChild(row);
    }
  }
  return orig;
}

/** Изменённые поля формы: {ключ: новое значение}. */
function formChanges(form, orig) {
  const values = {};
  form.querySelectorAll("[data-key]").forEach((i) => { if (i.getValue() !== orig[i.dataset.key]) values[i.dataset.key] = i.getValue(); });
  return values;
}

// vo.cfg (плата)
let cfgLoaded = false, cfgOrig = {}, cfgRawMode = false;
async function loadCfg() {
  const d = await (await fetch("/api/cfg")).json();
  cfgLoaded = true;
  $("#cfg-time").textContent = "· изменён " + d.time;
  $("#cfg-raw").value = d.raw;
  cfgOrig = buildForm($("#cfg-form"), d.sections);
}
async function saveCfg(send) {
  let body;
  if (cfgRawMode) {
    body = { raw: $("#cfg-raw").value, send };
  } else {
    const values = formChanges($("#cfg-form"), cfgOrig);
    if (!Object.keys(values).length && !send) { toast("ничего не изменено"); return; }
    body = { values, send };
  }
  const d = await post("/api/cfg", body);
  if (d.ok) loadCfg();
}
$("#cfg-reload").addEventListener("click", loadCfg);
$("#cfg-save").addEventListener("click", () => saveCfg(false));
$("#cfg-send").addEventListener("click", () => saveCfg(true));
$("#cfg-raw-toggle").addEventListener("click", () => {
  cfgRawMode = !cfgRawMode;
  $("#cfg-raw").classList.toggle("hidden", !cfgRawMode);
  $("#cfg-form").classList.toggle("hidden", cfgRawMode);
  $("#cfg-raw-toggle").textContent = cfgRawMode ? "Формой" : "Текстом";
});

// ---------------- Стенд ----------------
// Всё, что летит, — из формы vo_desktop.cfg (п. 4); снимок — из галереи (только 1920×1080); режим — ПК или плата.
let standLoaded = false, srcList = [], srcSel = "", where = "pc", dcfgOrig = {};

/** Галерея и настройки стенда (при первом открытии вкладки и по «Перечитать»). */
async function loadStand() {
  standLoaded = true;
  srcList = await (await fetch("/api/sources")).json();
  const d = await (await fetch("/api/dcfg")).json();
  $("#dcfg-time").textContent = "· изменён " + d.time;
  dcfgOrig = buildForm($("#dcfg-form"), d.sections);
  $("#dcfg-form").querySelectorAll("[data-key]").forEach((i) => i.addEventListener("input", standWhat));
  if (!srcSel || !srcList.find((x) => x.path === srcSel)) {     // по умолчанию — снимок из vo_desktop.cfg
    const cur = srcList.find((x) => x.name === d.map);
    srcSel = cur ? cur.path : (srcList[0] || {}).path || "";
  }
  drawGallery();
}

/** Значение поля формы настроек стенда (или ""). */
function dcfgVal(key) {
  const i = $("#dcfg-form").querySelector(`[data-key="${key}"]`);
  return i ? i.getValue() : "";
}

/** Строка «что полетит»: снимок, где считать и главные настройки полёта из формы. */
function standWhat() {
  const cur = srcList.find((x) => x.path === srcSel);
  const name = cur ? cur.name.replace(/^1920x1080_/, "").replace(/\.\w+$/, "") : "—";
  $("#st-what").textContent = `Полетит: снимок ${name}, ${where === "board" ? "трекер на плате" : "трекер на ПК"}` +
    (where === "board" && $("#st-rt").checked ? " (как камера)" : "") +
    ` · кадр ${dcfgVal("-w")}×${dcfgVal("-h")}, scale ${dcfgVal("--scale")}, круг ${dcfgVal("--period")} с,` +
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
             [m.trk != null ? m.trk.toFixed(1) + " мс" : "—", "трекер на кадр"]].concat(m.drop_pct != null ? [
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

// ---------------- Сценарии полёта для «Переборов» (кнопки задают постоянные значения) ----------------
const PRESETS = {
  "самолёт, снимок 1920×1080": "-w 960 -h 540 --scale 0.35 --fov 60 --yaw-follow 1 --bank 20 --tilt 2 --tilt-hz 0.5 " +
    "--fps 30 --blur 0.3 --noise 2 --shake 2 --shake-rot 0.5 --shake-hz 15 --period 30.6 --dur 30.6 --gyro 1 --gyro-scale 0",
  // Полный кадр, как у камеры платы (1920×1080; тот же участок земли, что и 960×540 со --scale 0.35).
  "самолёт, 1920×1080 полный кадр": "-w 1920 -h 1080 --scale 0.175 --fov 60 --yaw-follow 1 --bank 20 --tilt 2 --tilt-hz 0.5 " +
    "--fps 30 --blur 0.3 --noise 2 --shake 2 --shake-rot 0.5 --shake-hz 15 --period 30.6 --dur 30.6 --gyro 1 --gyro-scale 0 --fdw 480",
  "простой (без крена)": "-w 960 -h 540 --scale 0.5 --yaw-follow 0 --rot 5 --bank 0 --tilt 1 --fps 30 --blur 0.3 " +
    "--noise 1 --period 30 --dur 30",
};

// ---------------- Переборы ----------------
let sweepLoaded = false, swLogSince = 0, swRep = "";

/** Список снимков (галочки) и отчётов. */
async function loadSweep() {
  sweepLoaded = true;
  const src = (await (await fetch("/api/sources")).json()).filter((x) => x.kind === "map");
  const box = $("#sw-maps");
  box.innerHTML = "";
  for (const s of src) {
    const l = document.createElement("label");
    l.innerHTML = `<input type="checkbox"> <span></span>`;
    l.querySelector("span").textContent = s.name.replace(/\.(jpg|png)$/i, "");
    l.querySelector("input").dataset.name = s.name;
    l.querySelector("input").checked = s.name.startsWith("1920x1080_");
    l.querySelector("input").addEventListener("change", countMaps);
    box.appendChild(l);
  }
  countMaps();
  loadSweepList();
}
function countMaps() {
  const all = $$("#sw-maps input"), on = [...all].filter((i) => i.checked);
  $("#sw-count").textContent = `${on.length} из ${all.length}`;
}
$("#sw-all1080").addEventListener("click", () => { $$("#sw-maps input").forEach((i) => (i.checked = i.dataset.name.startsWith("1920x1080_"))); countMaps(); });
$("#sw-none").addEventListener("click", () => { $$("#sw-maps input").forEach((i) => (i.checked = false)); countMaps(); });

async function loadSweepList() {
  const list = await (await fetch("/api/sweeps")).json();
  const box = $("#sw-list");
  box.innerHTML = "";
  const res = $("#sw-resume");
  res.innerHTML = '<option value="">— новый перебор —</option>';
  for (const r of list) {
    const el = document.createElement("div");
    el.className = "list-item" + (r.name === swRep ? " sel" : "");
    el.innerHTML = `<b></b><span class="muted small"></span>`;
    el.querySelector("b").textContent = r.report ? r.title.replace(/^.*?\(\d+_\d+\),?\s*/, "") || r.name : "не закончен";
    el.querySelector("span").textContent = ` ${r.time} · ${r.runs} прогонов · ${r.name}`;
    el.addEventListener("click", () => showReport(r.name));
    box.appendChild(el);
    if (!r.report) {
      const o = document.createElement("option");
      o.value = r.name + ".csv";
      o.textContent = `${r.name} (${r.runs} прогонов готово)`;
      res.appendChild(o);
    }
  }
}

async function showReport(name) {
  swRep = name;
  $$("#sw-list .list-item").forEach((x) => x.classList.toggle("sel", x.textContent.includes(name)));
  $("#sw-rep-name").textContent = "· " + name;
  const d = await (await fetch("/api/sweep/report/" + encodeURIComponent(name))).json();
  $("#sw-report").innerHTML = d.html;
  $("#sw-report").scrollIntoView({ behavior: "smooth", block: "start" });
}

$("#sw-run").addEventListener("click", async () => {
  const maps = [...$$("#sw-maps input")].filter((i) => i.checked).map((i) => i.dataset.name);
  if (!maps.length) { toast("отметьте хотя бы один снимок", true); return; }
  $("#sw-log").textContent = "";
  swLogSince = 0;
  await post("/api/sweep/run", { mode: $("#sw-mode").value, scenario: $("#sw-scenario").value, maps,
    seeds: $("#sw-seeds").value, speed: $("#sw-speed").value, max_dur: $("#sw-maxdur").value, j: $("#sw-j").value,
    resume: $("#sw-resume").value });
});
$("#sw-stop").addEventListener("click", async () => { await post("/api/sweep/stop"); loadSweepList(); });

const hms = (s) => (s >= 3600 ? Math.floor(s / 3600) + " ч " : "") + Math.floor((s % 3600) / 60) + " мин " + (s % 60) + " с";
let swWasRunning = false;
async function pollSweep() {
  if (!$("#tab-sweep").classList.contains("active")) return;
  try {
    const p = await (await fetch("/api/sweep/progress")).json();
    const pct = p.total ? (100 * p.done) / p.total : 0;
    $("#sw-bar").style.width = pct.toFixed(1) + "%";
    $("#sw-prog").textContent = p.running
      ? `${p.done} / ${p.total} прогонов (${pct.toFixed(0)} %) · идёт ${hms(p.elapsed)}` + (p.eta ? ` · осталось ~${hms(p.eta)}` : "")
      : p.name ? `${p.name}: ${p.code === 0 ? "закончен" : "остановлен"} · ${p.done} / ${p.total}` + (p.saved ? ` · ${p.saved}` : "") : "—";
    $("#ex-bar").style.width = $("#sw-bar").style.width;
    $("#ex-prog").textContent = $("#sw-prog").textContent;
    if (swWasRunning && !p.running) {
      loadSweepList();
      exResumeList();
      if (p.saved && p.saved.endsWith(".md")) showReport(p.saved.replace(/\.md$/, ""));
      if (p.saved && p.saved.endsWith(".jsonl")) { exCurrent = p.saved.replace(/\.jsonl$/, ""); toast("исследование готово — смотрите «2. Графики»"); }
    }
    swWasRunning = p.running;
    const d = await (await fetch("/api/job?kind=sweep&since=" + swLogSince)).json();
    if (d.total < swLogSince) { $("#sw-log").textContent = ""; $("#ex-log").textContent = ""; swLogSince = 0; return; }
    const lines = d.lines.filter((l) => !/^\d+ \/ \d+$/.test(l.trim()));     // строки «N / M» — в полосе прогресса
    if (lines.length) {
      for (const log of [$("#sw-log"), $("#ex-log")]) {
        log.textContent += lines.join("\n") + "\n";
        log.scrollTop = log.scrollHeight;
      }
    }
    swLogSince = d.total;
  } catch (e) { /* ничего */ }
}

// ---------------- История ----------------
let histRows = [], histCols = [], histSort = { key: "when", dir: -1 }, histSel = [];

async function loadHist() {
  const d = await (await fetch("/api/history")).json();
  histRows = d.runs;
  histCols = d.cols;
  drawHist();
}

const fmt = (v, n) => (v == null || isNaN(v) ? "—" : (+v).toFixed(n));
function histValue(r, key) {
  if (key === "when") return r.name;
  if (key === "map" || key === "where") return r[key];
  if (key.startsWith("m.")) return r.m[key.slice(2)];
  return r.keys[key];
}

function drawHist() {
  const f = $("#h-filter").value.trim().toLowerCase();
  let rows = histRows.filter((r) => !f || (r.map + " " + r.where + " " + r.when).toLowerCase().includes(f));
  const k = histSort.key;
  rows.sort((a, b) => {
    const x = histValue(a, k), y = histValue(b, k);
    const nx = parseFloat(x), ny = parseFloat(y);
    const c = !isNaN(nx) && !isNaN(ny) ? nx - ny : String(x ?? "").localeCompare(String(y ?? ""));
    return c * histSort.dir;
  });
  const cols = [["", ""], ["when", "Когда"], ["map", "Снимок"], ["where", "Где"], ["m.ok", "OK, %"], ["m.rms_pct", "Ошибка, %"],
                ["m.final", "В конце, %"], ["m.trk", "Трекер, мс"]].concat(histCols.map((c) => [c, c]));
  const t = $("#h-table");
  t.innerHTML = "<thead><tr>" + cols.map(([k2, n]) => `<th data-k="${k2}">${n}${k2 === k ? (histSort.dir > 0 ? " ▲" : " ▼") : ""}</th>`).join("") + "</tr></thead>";
  // Первая клетка заголовка — «отметить все» (видимые после фильтра).
  const all = document.createElement("input");
  all.type = "checkbox";
  all.title = "отметить все (видимые)";
  all.checked = rows.length > 0 && rows.every((r) => histSel.includes(r.name));
  all.addEventListener("click", (e) => {
    e.stopPropagation();
    const names = rows.map((r) => r.name);
    histSel = all.checked ? [...new Set(histSel.concat(names))] : histSel.filter((x) => !names.includes(x));
    drawHist();
  });
  t.querySelector("th").appendChild(all);
  const tb = document.createElement("tbody");
  for (const r of rows) {
    const tr = document.createElement("tr");
    const bad = r.m.rms_pct > 1 || r.m.ok < 95;
    tr.innerHTML = `<td><input type="checkbox"></td><td>${r.when}</td><td></td><td>${r.where}</td>` +
      `<td class="${r.m.ok < 95 ? "bad" : ""}">${fmt(r.m.ok, 1)}</td><td class="${bad ? "bad" : "good"}">${fmt(r.m.rms_pct, 3)}</td>` +
      `<td>${fmt(r.m.final, 3)}</td><td>${fmt(r.m.trk, 1)}</td>` + histCols.map((c) => `<td>${r.keys[c] ?? ""}</td>`).join("");
    tr.children[2].textContent = r.map.replace(/^1920x1080_/, "");
    const cb = tr.querySelector("input");
    cb.checked = histSel.includes(r.name);
    cb.addEventListener("click", (e) => {
      e.stopPropagation();
      histSel = cb.checked ? histSel.concat(r.name) : histSel.filter((x) => x !== r.name);
      drawHist();
    });
    tr.addEventListener("click", () => showRun(r));
    tb.appendChild(tr);
  }
  t.appendChild(tb);
  t.querySelectorAll("th[data-k]").forEach((th) => th.addEventListener("click", () => {
    if (!th.dataset.k) return;
    histSort = { key: th.dataset.k, dir: histSort.key === th.dataset.k ? -histSort.dir : -1 };
    drawHist();
  }));
  $("#h-count").textContent = `· ${rows.length} из ${histRows.length}`;
  histSel = histSel.filter((n) => histRows.some((r) => r.name === n));    // удалённые — из отметок вон
  $("#h-compare").disabled = histSel.length !== 2;
  $("#h-delete").disabled = histSel.length === 0;
  $("#h-delete").textContent = `Удалить отмеченные (${histSel.length})`;
}

$("#h-delete").addEventListener("click", async () => {
  if (!histSel.length) return;
  if (!confirm(`Удалить ${histSel.length} прогон(ов) из desktop/logs (файлы .txt и .csv)? Вернуть будет нельзя.`)) return;
  const d = await post("/api/history/delete", { names: histSel });
  if (d.ok) { histSel = []; $("#h-diff").innerHTML = ""; $("#h-detail").textContent = ""; loadHist(); }
});

async function showRun(r) {
  $("#h-diff").innerHTML = "";
  $("#h-detail-title").textContent = "Подробно: " + r.name;
  const d = await (await fetch("/api/history/" + encodeURIComponent(r.name))).json();
  $("#h-detail").textContent = d.text;
  $("#h-detail-title").scrollIntoView({ behavior: "smooth" });
}

$("#h-compare").addEventListener("click", () => {
  const [a, b] = histSel.map((n) => histRows.find((r) => r.name === n));
  if (!a || !b) return;
  const keys = [...new Set(Object.keys(a.keys).concat(Object.keys(b.keys)))].filter((k) => a.keys[k] !== b.keys[k]);
  const m = [["OK, %", "ok", 1], ["Ошибка (rms), % пути", "rms_pct", 3], ["В конце, % пути", "final", 3], ["Трекер, мс", "trk", 1],
             ["LOST кадров", "lost", 0], ["Опорных кадров", "refs", 0]];
  let h = `<table class="tbl"><thead><tr><th></th><th>${a.when} · ${a.map} · ${a.where}</th><th>${b.when} · ${b.map} · ${b.where}</th></tr></thead><tbody>`;
  for (const [n, k, d] of m) h += `<tr><td>${n}</td><td>${fmt(a.m[k], d)}</td><td>${fmt(b.m[k], d)}</td></tr>`;
  h += `<tr><td colspan="3"><b>Различаются ключи (${keys.length})</b></td></tr>`;
  for (const k of keys) h += `<tr><td><code>${k}</code></td><td>${a.keys[k] ?? "—"}</td><td>${b.keys[k] ?? "—"}</td></tr>`;
  h += "</tbody></table>";
  $("#h-diff").innerHTML = h;
  $("#h-detail").textContent = "";
  $("#h-detail-title").textContent = "Сравнение двух прогонов";
  $("#h-detail-title").scrollIntoView({ behavior: "smooth" });
});
$("#h-filter").addEventListener("input", drawHist);
$("#h-reload").addEventListener("click", loadHist);

// ---------------- Документация ----------------
let docCur = "";
async function loadDocs() {
  const list = await (await fetch("/api/docs")).json();
  const box = $("#doc-list");
  box.innerHTML = "";
  for (const d of list) {
    const el = document.createElement("div");
    el.className = "list-item" + (d.name === docCur ? " sel" : "");
    el.innerHTML = "<b></b><br><span class='muted small'></span>";
    el.querySelector("b").textContent = d.title;
    el.querySelector("span").textContent = d.name + ".md · " + d.time;
    el.addEventListener("click", () => showDoc(d.name));
    box.appendChild(el);
  }
  if (docCur) showDoc(docCur);
  else if (list.length) showDoc(list[0].name);
}
async function showDoc(name) {
  docCur = name;
  $$("#doc-list .list-item").forEach((x) => x.classList.toggle("sel", x.textContent.includes(name + ".md")));
  const d = await (await fetch("/api/doc/" + encodeURIComponent(name))).json();
  $("#doc-body").innerHTML = d.html;
  $("#doc-body").scrollTop = 0;
  window.scrollTo({ top: 0 });
  history.replaceState(null, "", "#docs/" + name);     // ссылку на документ можно скопировать
}

// ================= Переборы: исследование случайными сочетаниями (desktop/explore.py) =================

// Подстраницы вкладки «Переборы».
$$("#sw-pages [data-page]").forEach((b) => b.addEventListener("click", () => {
  $$("#sw-pages [data-page]").forEach((x) => x.classList.toggle("on", x === b));
  $$("#tab-sweep .page").forEach((x) => x.classList.toggle("on", x.id === b.dataset.page));
  if (b.dataset.page === "ex-charts") exLoadList();
}));

// Пределы «Динамических параметров» по умолчанию (значения ключей стенда; fdw — стенд, на плате ×2).
const EX_DYN = {
  "--blur": { min: 0, max: 0.6 }, "--noise": { min: 0, max: 4 }, "--shake": { min: 0, max: 8 },
  "--shake-rot": { min: 0, max: 1.5 }, "--shake-hz": { min: 5, max: 25 },
  "--fdw": { min: 120, max: 480, int: true }, "--fq": { min: 0.005, max: 0.05, log: true },
  "--fcq": { min: 0.02, max: 0.3, log: true }, "--feig": { min: 0.00002, max: 0.0002, log: true },
  "--fedge": { min: 0.05, max: 0.4 },
  "--rot-max": { min: 1, max: 5 }, "--min-keep": { min: 30, max: 80, int: true }, "--shift-frac": { min: 0.15, max: 0.35 },
  "--fill-async": { choices: ["0", "1"] }, "--auto-tune": { choices: ["0", "1"] }, "--rve-guess": { choices: ["0", "1"] },
  "speed": { min: 150, max: 500 }, "--bank": { min: 0, max: 30 }, "--tilt": { min: 0, max: 3 },
  "--rve-mineig": { min: 20, max: 150, int: true },
};
// Плата: условия съёмки те же, что на ПК (кадры рисует ПК) и уже изучены — меняются только настройки трекера,
// которыми плата отличается от ПК (RVE, его порог, поиск точек). Пределы fdw — для кадра стенда 960×540.
const EX_DYN_BOARD = {
  "--rve-mineig": { min: 20, max: 150, int: true }, "--feig": { min: 0.00002, max: 0.0002, log: true },
  "--fdw": { min: 160, max: 480, int: true }, "--auto-tune": { choices: ["0", "1"] },
};
// Плата: 6 трудных местностей и 2 лёгкие для контроля (на лёгких любые настройки дают почти 0).
const EX_HARD = ["desert2", "desert3", "mountain", "mountain_3", "river", "forest4", "town", "pole"].map((x) => "1920x1080_" + x + ".jpg");
let exWhere = "pc";
const EX_DYN_GROUPS = /^(Помехи|Поиск точек|Трекер)/;
const EX_SKIP = new Set(["--nogui", "--nolog", "--csv", "--period", "--dur", "--seed"]);   // их задаёт explore.py
let exSections = [], exLoaded = false;

/** Форма параметров по vo_desktop.cfg + особый параметр «скорость». */
async function exLoad() {
  exLoaded = true;
  const d = await (await fetch("/api/dcfg")).json();
  exSections = d.sections.filter((s) => s.items.length).map((s) => ({
    title: s.title, items: s.items.filter((it) => !EX_SKIP.has(it.key)).map((it) => ({ ...it, dyn: false })),
  }));
  const flight = exSections.find((s) => /^Полёт/.test(s.title)) || exSections[0];
  flight.items.unshift({ key: "speed", value: "320", help: "наибольшая скорость картинки, px/с камеры (320 — кадр пролетается за ~3 с); под неё подбирается --period", toggle: false, dyn: false });
  exDrawForm();
  const src = (await (await fetch("/api/sources")).json()).filter((x) => x.kind === "map");
  const box = $("#ex-maps");
  box.innerHTML = "";
  for (const s of src) {
    const l = document.createElement("label");
    l.innerHTML = `<input type="checkbox"> <span></span>`;
    l.querySelector("span").textContent = s.name.replace(/\.(jpg|png)$/i, "");
    const cb = l.querySelector("input");
    cb.dataset.name = s.name;
    cb.checked = s.name.startsWith("1920x1080_");
    cb.addEventListener("change", exCount);
    box.appendChild(l);
  }
  exCount();
  // Кнопки сценариев — те же, что на «Стенде».
  const pb = $("#ex-presets");
  pb.innerHTML = "";
  for (const [name, keys] of Object.entries(PRESETS)) {
    if (!keys) continue;
    const b = document.createElement("button");
    b.textContent = name;
    b.title = keys;
    b.addEventListener("click", () => { exApplyKeys(keys); toast("сценарий: " + name); });
    pb.appendChild(b);
  }
  exApplyKeys(PRESETS["самолёт, снимок 1920×1080"]);     // по умолчанию — под снимки 1920×1080
  exResumeList();
}

/** Подставить постоянные значения из строки ключей «-k v --k2 v2 …». */
function exApplyKeys(str) {
  const t = str.trim().split(/\s+/);
  const vals = {};
  for (let i = 0; i + 1 < t.length; i += 2) vals[t[i]] = t[i + 1];
  for (const s of exSections) for (const it of s.items) if (it.key in vals) { it.value = vals[it.key]; }
  exDrawForm();
}

function exItem(key) { for (const s of exSections) for (const it of s.items) if (it.key === key) return it; return null; }

/** Нарисовать таблицу параметров: ключ, подсказка, значение или пределы. */
function exDrawForm() {
  const form = $("#ex-form");
  form.innerHTML = "";
  for (const s of exSections) {
    const h = document.createElement("h3");
    h.textContent = s.title;
    form.appendChild(h);
    for (const it of s.items) {
      const row = document.createElement("div");
      row.className = "ex-row" + (it.dyn ? " dyn" : "");
      const def = EX_DYN[it.key] || {};
      const isChoice = it.toggle || def.choices;
      row.innerHTML = `<code></code><label class="ex-dyn" title="менять от прогона к прогону"><input type="checkbox"> меняется</label>
        <div class="ex-val"></div><div class="cfg-help"></div>`;
      row.querySelector("code").textContent = it.key;
      row.querySelector(".cfg-help").textContent = it.help;
      const cb = row.querySelector(".ex-dyn input");
      cb.checked = it.dyn;
      cb.addEventListener("change", () => {
        it.dyn = cb.checked;
        if (it.dyn && it.min == null && !isChoice) {
          const v = parseFloat(it.value);
          it.min = def.min ?? (isNaN(v) ? 0 : v * 0.5);
          it.max = def.max ?? (isNaN(v) ? 1 : v * 1.5);
          it.log = !!def.log;
        }
        exDrawForm();
      });
      const val = row.querySelector(".ex-val");
      if (!it.dyn) {
        const inp = document.createElement("input");
        inp.value = it.value;
        inp.addEventListener("input", () => (it.value = inp.value.trim()));
        val.appendChild(inp);
      } else if (isChoice) {
        val.innerHTML = `<span class="muted small">случайно: ${(def.choices || ["0", "1"]).join(" / ")}</span>`;
      } else {
        val.innerHTML = `<input class="mn" title="от"> – <input class="mx" title="до">
          <label class="small"><input type="checkbox" class="lg"> лог.</label>`;
        const mn = val.querySelector(".mn"), mx = val.querySelector(".mx"), lg = val.querySelector(".lg");
        mn.value = it.min; mx.value = it.max; lg.checked = !!it.log;
        mn.addEventListener("input", () => (it.min = parseFloat(mn.value)));
        mx.addEventListener("input", () => (it.max = parseFloat(mx.value)));
        lg.addEventListener("change", () => (it.log = lg.checked));
      }
      form.appendChild(row);
    }
  }
  exEstimate();
}

$("#ex-dyn").addEventListener("click", () => {
  if (exWhere === "board") {      // плата: только настройки трекера из EX_DYN_BOARD, всё остальное — постоянное
    for (const s of exSections) for (const it of s.items) {
      const def = EX_DYN_BOARD[it.key];
      it.dyn = !!def;
      if (def && !def.choices) { it.min = def.min; it.max = def.max; it.log = !!def.log; }
    }
    exDrawForm();
    toast("Меняются: " + Object.keys(EX_DYN_BOARD).join(", ") + "; остальное — постоянное");
    return;
  }
  for (const s of exSections) {
    if (!EX_DYN_GROUPS.test(s.title)) continue;
    for (const it of s.items) {
      if (it.key === "--rve-mineig") continue;   // на ПК не влияет (порог RVE платы)
      const def = EX_DYN[it.key];
      if (!def && !it.toggle) continue;          // неизвестный ключ (например, --blur-k) — остаётся постоянным
      it.dyn = true;
      if (def && !def.choices) { it.min = def.min; it.max = def.max; it.log = !!def.log; }
    }
  }
  exDrawForm();
  toast("Помехи, Поиск точек и Трекер — меняются в пределах по умолчанию");
});

/** ПК или плата: поле «параллельно», подсказка, оценка времени. */
function exSetWhere(w) {
  exWhere = w;
  $$("[data-exwhere]").forEach((x) => x.classList.toggle("on", x.dataset.exwhere === w));
  $("#ex-j-box").classList.toggle("hidden", w === "board");
  $("#ex-where-note").innerHTML = w === "board"
    ? "Кадры рисует ПК, трекер считает <b>плата</b> (RVE) — по одному прогону, как в полёте (на плате один vo_synth, " +
      "запускается заново на каждый прогон). Прогон ≈ длительность полёта + ~4 с. «⚡ Динамические параметры» меняет только " +
      "настройки трекера (<code>" + Object.keys(EX_DYN_BOARD).join(", ") + "</code>) — условия съёмки на ПК и плате одинаковы и уже изучены. " +
      "Снимки — «трудные + 2 лёгких». На графиках потом — «Повторить на ПК — сравнить»."
    : "Кадры рисует и трекер считает <b>ПК</b>, прогоны идут параллельно (быстро: сотни прогонов за полчаса).";
  if (w === "board") { if (+$("#ex-budget").value > 100) $("#ex-budget").value = 60; $("#ex-hard").click(); }
  exEstimate();
}
$$("[data-exwhere]").forEach((b) => b.addEventListener("click", () => exSetWhere(b.dataset.exwhere)));
exSetWhere("pc");
$("#ex-fixall").addEventListener("click", () => { for (const s of exSections) for (const it of s.items) it.dyn = false; exDrawForm(); });
$("#ex-fromcfg").addEventListener("click", () => { exLoad(); toast("значения из vo_desktop.cfg"); });

function exCount() {
  const all = $$("#ex-maps input"), on = [...all].filter((i) => i.checked);
  $("#ex-count").textContent = `· ${on.length} из ${all.length}`;
  exEstimate();
}
$("#ex-all1080").addEventListener("click", () => { $$("#ex-maps input").forEach((i) => (i.checked = i.dataset.name.startsWith("1920x1080_"))); exCount(); });
$("#ex-hard").addEventListener("click", () => { $$("#ex-maps input").forEach((i) => (i.checked = EX_HARD.includes(i.dataset.name))); exCount(); });
$("#ex-none").addEventListener("click", () => { $$("#ex-maps input").forEach((i) => (i.checked = false)); exCount(); });
["#ex-budget", "#ex-j", "#ex-maxdur"].forEach((id) => $(id).addEventListener("input", exEstimate));

/** Оценка времени: прогон ≈ длительность полёта на 1 ядре (~в реальном времени), прогоны идут по j штук. */
function exEstimate() {
  const n = +$("#ex-budget").value || 0, j = Math.max(1, +$("#ex-j").value || 1), md = +$("#ex-maxdur").value || 60;
  const dyn = exSections.flatMap((s) => s.items).filter((it) => it.dyn).map((it) => it.key);
  const board = exWhere === "board";
  // Плата: прогоны по одному, ~33 кадра/с (почти реальное время) + ~4 с на запуск vo_synth.
  const sec = board ? n * (Math.min(md, 31) * 1.05 + 4) : (n * Math.min(md, 35)) / j * 1.3;
  $("#ex-estimate").textContent = `Меняются ${dyn.length} параметров: ${dyn.join(", ") || "—"}. ` +
    `Оценка: ~${Math.max(1, Math.round(sec / 60))} мин (${n} прогонов по ≤${md} с полёта, ` +
    `${board ? "на плате по одному" : j + " одновременно"}).`;
}

/** Собрать задание для explore.py. */
function exTask() {
  const fixed = {}, dynamic = {};
  for (const s of exSections) for (const it of s.items) {
    const def = EX_DYN[it.key] || {};
    if (!it.dyn) { if (it.value !== "") fixed[it.key] = it.value; continue; }
    if (it.toggle || def.choices) dynamic[it.key] = { choices: def.choices || ["0", "1"] };
    else dynamic[it.key] = { min: +it.min, max: +it.max, log: !!it.log, int: !!def.int };
  }
  return { maps: [...$$("#ex-maps input")].filter((i) => i.checked).map((i) => i.dataset.name),
           budget: +$("#ex-budget").value || 100, max_dur: +$("#ex-maxdur").value || 60,
           sample_seed: +$("#ex-sseed").value || 1, where: exWhere, fixed, dynamic };
}

$("#ex-run").addEventListener("click", async () => {
  const task = exTask();
  if (!task.maps.length) { toast("отметьте хотя бы один снимок", true); return; }
  if (!Object.keys(task.dynamic).length && !confirm("Ни один параметр не меняется — все прогоны отличаются только снимком и помехами. Запустить?")) return;
  $("#ex-log").textContent = "";
  swLogSince = 0;
  const d = await post("/api/explore/run", { task, j: +$("#ex-j").value || 14 });
  if (d.ok) exCurrent = d.name;
});
$("#ex-stop").addEventListener("click", async () => { await post("/api/sweep/stop"); exResumeList(); });
$("#ex-resume-btn").addEventListener("click", async () => {
  const name = $("#ex-resume").value;
  if (!name) { toast("выберите, что продолжить", true); return; }
  $("#ex-log").textContent = "";
  swLogSince = 0;
  const d = await post("/api/explore/run", { resume: name, j: +$("#ex-j").value || 14 });
  if (d.ok) exCurrent = name;
});

async function exResumeList() {
  const list = await (await fetch("/api/explore/list")).json();
  const sel = $("#ex-resume");
  sel.innerHTML = '<option value="">—</option>';
  for (const r of list) if (r.done < r.budget && !r.running) {
    const o = document.createElement("option");
    o.value = r.name;
    o.textContent = `${r.name} (${r.done} из ${r.budget})`;
    sel.appendChild(o);
  }
}

// ---------------- 2. Графики ----------------
let exCurrent = "", exData = null, exCharts = [];
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const dark = () => matchMedia("(prefers-color-scheme: dark)").matches;
// Последовательная шкала (один оттенок синего): светлее — меньше значение, темнее — больше (на тёмном фоне — наоборот).
const RAMP_L = ["#86b6ef", "#6da7ec", "#5598e7", "#3987e5", "#2a78d6", "#256abf", "#1c5cab", "#184f95", "#104281", "#0d366b"];
const RAMP_D = ["#184f95", "#1c5cab", "#256abf", "#2a78d6", "#3987e5", "#5598e7", "#6da7ec", "#86b6ef", "#9ec5f4", "#cde2fb"];
const rampColor = (x) => { const r = dark() ? RAMP_D : RAMP_L; return r[Math.max(0, Math.min(r.length - 1, Math.round(x * (r.length - 1))))]; };
const C_BAD = () => (dark() ? "#e66767" : "#e34948"), C_GOOD = () => (dark() ? "#3987e5" : "#2a78d6");
const C_TREND = () => (dark() ? "#d95926" : "#eb6834");
const terrainOf = (m) => m.replace(/\.(jpg|png)$/i, "").replace(/^\d+x\d+_?/, "").replace(/[_\d]+$/, "") || m;

let exList = [];
async function exLoadList() {
  const list = await (await fetch("/api/explore/list")).json();
  exList = list;
  const sel = $("#ch-run");
  sel.innerHTML = "";
  for (const r of list) {
    const o = document.createElement("option");
    o.value = r.name;
    o.textContent = `${r.where === "board" ? "плата" : "ПК"}${r.twin_of ? " (повтор)" : ""} · ${r.time} · ${r.done}/${r.budget} прогонов${r.failed ? ` (${r.failed} не удались)` : ""}${r.running ? " · идёт" : ""} · ${r.dynamic.length} пар.`;
    sel.appendChild(o);
  }
  if (!list.length) { $("#ch-twin").classList.add("hidden"); $("#ch-cmp-card").classList.add("hidden"); $("#ch-tiles").innerHTML = '<p class="muted">Исследований пока нет — запустите на странице «1. Настройка и запуск».</p>'; return; }
  sel.value = list.some((r) => r.name === exCurrent) ? exCurrent : list[0].name;
  exLoadData();
}
$("#ch-run").addEventListener("change", () => { exCurrent = $("#ch-run").value; exLoadData(); });
["#ch-terrain", "#ch-color", "#ch-ymode"].forEach((id) => $(id).addEventListener("change", exDraw));
$("#ch-delete").addEventListener("click", async () => {
  const name = $("#ch-run").value;
  if (!name || !confirm(`Удалить исследование ${name} (задание и все результаты)?`)) return;
  const d = await post("/api/explore/delete", { name });
  if (d.ok) { exCurrent = ""; exLoadList(); exResumeList(); }
});

async function exLoadData() {
  exCurrent = $("#ch-run").value;
  exData = await (await fetch("/api/explore/data/" + encodeURIComponent(exCurrent))).json();
  const terr = [...new Set(exData.runs.map((r) => terrainOf(r.map)))].sort();
  const t = $("#ch-terrain"), prevT = t.value;
  t.innerHTML = '<option value="">все</option>' + terr.map((x) => `<option>${x}</option>`).join("");
  if (terr.includes(prevT)) t.value = prevT;
  const keys = Object.keys(exData.task.dynamic || {});
  const c = $("#ch-color"), prevC = c.value;
  c.innerHTML = keys.map((k) => `<option>${k}</option>`).join("") + '<option value="__map">местность</option>';
  if ([...c.options].some((o) => o.value === prevC)) c.value = prevC;
  // Пара «плата — повтор на ПК»: у повтора в задании twin_of, у оригинала — повтор в списке.
  exTwin = null;
  const partner = exData.task.twin_of || (exList.find((r) => r.twin_of === exCurrent) || {}).name;
  if (partner) {
    const t = await (await fetch("/api/explore/data/" + encodeURIComponent(partner))).json();
    if (t.ok) exTwin = t;
  }
  $("#ch-twin").classList.toggle("hidden", exData.task.where !== "board" || !!exTwin);
  exDraw();
}
let exTwin = null;
$("#ch-twin").addEventListener("click", async () => {
  const d = await post("/api/explore/run", { twin: exCurrent, j: 14 });
  if (d.ok) { toast("повтор на ПК запущен — через несколько минут здесь появится сравнение"); exLoadList(); }
});

/** Плата против ПК: средняя ошибка каждого прогона — по оси X на ПК, по оси Y на плате (одни и те же условия). */
function exDrawCmp(grid) {
  const card = $("#ch-cmp-card");
  card.classList.toggle("hidden", !exTwin);
  if (!exTwin) return;
  const boardD = exData.task.where === "board" ? exData : exTwin, pcD = boardD === exData ? exTwin : exData;
  const terr = $("#ch-terrain").value;
  const pcBy = new Map(pcD.runs.filter((r) => !r.fail).map((r) => [r.i, r]));
  const pairs = boardD.runs.filter((r) => !r.fail && pcBy.has(r.i) && (!terr || terrainOf(r.map) === terr))
    .map((b) => ({ b, p: pcBy.get(b.i) }));
  const ratio = pairs.map((x) => (x.b.rmse + 1e-4) / (x.p.rmse + 1e-4));
  tiles2("#ch-cmp-tiles", [[pairs.length, "пар прогонов"], [fmt(median(ratio), 2) + "×", "медиана: ошибка платы / ошибка ПК"],
    [pairs.length ? Math.round((100 * ratio.filter((v) => v > 2).length) / pairs.length) + " %" : "—", "прогонов, где плата хуже ПК в 2+ раза"],
    [fmt(median(pairs.map((x) => x.b.ok)), 1) + " / " + fmt(median(pairs.map((x) => x.p.ok)), 1) + " %", "медиана OK: плата / ПК"]]);
  $("#ch-cmp-note").textContent = "Точка — прогон (одинаковые снимок, помехи и настройки). На диагонали — плата считает как ПК, " +
    "выше — плата хуже. Отличия: KLT на RVE с подсказкой только сдвигом, порог --rve-mineig. Наведите на точку — значения.";
  const keys = Object.keys(boardD.task.dynamic || {});
  const pts = pairs.map((x) => ({ x: Math.max(x.p.rmse, 1e-3), y: Math.max(x.b.rmse, 1e-3), pr: x }));
  const all = pts.flatMap((q) => [q.x, q.y]), lo = Math.min(...all, 0.01) / 1.5, hi = Math.max(...all, 1) * 1.5;   // запас — точки не на краю
  exCharts.push(new Chart($("#ch-cmp"), {
    type: "scatter",
    data: { datasets: [
      { data: pts, backgroundColor: C_GOOD() + "aa", pointRadius: 3.5, pointHoverRadius: 6 },
      { type: "line", data: [{ x: lo, y: lo }, { x: hi, y: hi }], borderColor: css("--muted"), borderDash: [4, 4], borderWidth: 1, pointRadius: 0 }] },
    options: { maintainAspectRatio: false, animation: false, plugins: { legend: { display: false }, tooltip: {
      filter: (it) => it.datasetIndex === 0, callbacks: {
        title: (it) => { const b = it[0].raw.pr.b; return `${b.map.replace(/^1920x1080_/, "")} · прогон ${b.i}`; },
        label: (c) => { const q = c.raw.pr;
          return [`ПК ${q.p.rmse.toFixed(3)} % (OK ${q.p.ok} %), плата ${q.b.rmse.toFixed(3)} % (OK ${q.b.ok} %)`]
            .concat(keys.map((k) => `${k} = ${q.b.params[k]}`)); } } } },
      scales: { x: { type: "logarithmic", min: lo, max: hi, title: { display: true, text: "средняя ошибка на ПК, % пути" }, ticks: { callback: logTick }, grid: { color: grid } },
                y: { type: "logarithmic", min: lo, max: hi, title: { display: true, text: "средняя ошибка на плате, % пути" }, ticks: { callback: logTick }, grid: { color: grid } } } },
  }));
}

/** Ранговая корреляция Спирмена (устойчива к выбросам и нелинейности). */
function spearman(xs, ys) {
  const rank = (a) => { const idx = a.map((v, i) => [v, i]).sort((p, q) => p[0] - q[0]); const r = new Array(a.length);
    for (let i = 0; i < idx.length;) { let j = i; while (j + 1 < idx.length && idx[j + 1][0] === idx[i][0]) j++;
      for (let k = i; k <= j; k++) r[idx[k][1]] = (i + j) / 2; i = j + 1; } return r; };
  const rx = rank(xs), ry = rank(ys), n = xs.length, mx = (n - 1) / 2;
  let sxy = 0, sxx = 0, syy = 0;
  for (let i = 0; i < n; i++) { sxy += (rx[i] - mx) * (ry[i] - mx); sxx += (rx[i] - mx) ** 2; syy += (ry[i] - mx) ** 2; }
  return sxx && syy ? sxy / Math.sqrt(sxx * syy) : 0;
}
const median = (a) => { const s = [...a].sort((x, y) => x - y); return s.length ? (s.length % 2 ? s[(s.length - 1) / 2] : (s[s.length / 2 - 1] + s[s.length / 2]) / 2) : NaN; };
const pct = (a, q) => { const s = [...a].sort((x, y) => x - y); return s.length ? s[Math.min(s.length - 1, Math.floor(q * s.length))] : NaN; };

function exDraw() {
  exCharts.forEach((c) => c.destroy());
  exCharts = [];
  if (!exData || !exData.ok) return;
  const terr = $("#ch-terrain").value;
  const all = exData.runs.filter((r) => !terr || terrainOf(r.map) === terr);
  const runs = all.filter((r) => !r.fail);
  const keys = Object.keys(exData.task.dynamic || {});
  const ink = css("--text"), muted = css("--muted"), grid = css("--line");
  Chart.defaults.color = muted;
  Chart.defaults.borderColor = grid;
  Chart.defaults.font.family = "system-ui, sans-serif";
  Chart.defaults.font.size = 11;

  // Плитки.
  const errs = runs.map((r) => r.rmse);
  const okLow = runs.filter((r) => r.ok < 95).length;
  tiles2("#ch-tiles", [[runs.length, "прогонов" + (all.length - runs.length ? ` (+${all.length - runs.length} не удались)` : "")],
    [fmt(median(errs), 3) + " %", "медианная ошибка, % пути"], [fmt(pct(errs, 0.9), 3) + " %", "худшие 10 % прогонов — хуже, чем"],
    [runs.length ? Math.round((100 * okLow) / runs.length) + " %" : "—", "прогонов с OK < 95 %"]]);
  exDrawCmp(grid);
  if (runs.length < 3) return;

  // 1. Важность параметров.
  const ly = runs.map((r) => Math.log10(r.rmse + 1e-4));
  const imp = keys.map((k) => ({ k, rho: spearman(runs.map((r) => parseFloat(r.params[k])), ly) }))
    .sort((a, b) => Math.abs(b.rho) - Math.abs(a.rho));
  exCharts.push(new Chart($("#ch-imp"), {
    type: "bar",
    data: { labels: imp.map((x) => x.k), datasets: [{ data: imp.map((x) => Math.abs(x.rho)),
      backgroundColor: imp.map((x) => (x.rho > 0 ? C_BAD() : C_GOOD())), borderRadius: 4, barThickness: 14 }] },
    options: { indexAxis: "y", maintainAspectRatio: false, animation: false, plugins: { legend: { display: false },
      tooltip: { callbacks: { label: (c) => { const r = imp[c.dataIndex].rho;
        return `ρ = ${r.toFixed(2)}: ${r > 0 ? "больше значение — больше ошибка" : "больше значение — меньше ошибка"}`; } } } },
      scales: { x: { min: 0, max: 1, title: { display: true, text: "сила связи |ρ|" }, grid: { color: grid } },
                y: { grid: { display: false }, ticks: { color: ink, autoSkip: false } } } },
  }));

  // 2. Ошибка от времени: кривая на прогон, цвет — значение выбранного параметра (или местность).
  const ck = $("#ch-color").value, ymode = $("#ch-ymode").value;
  const terrs = [...new Set(runs.map((r) => terrainOf(r.map)))].sort();
  const CAT = dark() ? ["#3987e5", "#d95926", "#199e70", "#c98500", "#d55181", "#008300", "#9085e9", "#e66767"]
                     : ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"];
  let cmin = Infinity, cmax = -Infinity, logc = false;
  if (ck !== "__map") {
    const sp = exData.task.dynamic[ck] || {};
    logc = !!sp.log;
    for (const r of runs) { const v = parseFloat(r.params[ck]); if (!isNaN(v)) { cmin = Math.min(cmin, v); cmax = Math.max(cmax, v); } }
  }
  const norm = (v) => (cmax > cmin ? (logc ? (Math.log(v) - Math.log(cmin)) / (Math.log(cmax) - Math.log(cmin)) : (v - cmin) / (cmax - cmin)) : 0.5);
  const ds = runs.map((r) => {
    const s = r.series, pts = [];
    for (let i = 0; i < s.t.length; i++) {
      // На логарифмической оси 0 не нарисовать — снизу ограничиваем (0,001 % или 0,01 px).
      if (ymode === "pct") { if (s.len[i] < 200) continue; pts.push({ x: s.t[i], y: Math.max((100 * s.err[i]) / s.len[i], 0.001) }); }
      else pts.push({ x: s.t[i], y: Math.max(s.err[i], 0.01) });
    }
    const col = ck === "__map" ? CAT[terrs.indexOf(terrainOf(r.map)) % CAT.length] : rampColor(norm(parseFloat(r.params[ck])));
    return { data: pts, borderColor: col + "99", borderWidth: 1, pointRadius: 0, pointHitRadius: 4, tension: 0, run: r };
  });
  exCharts.push(new Chart($("#ch-time"), {
    type: "line", data: { datasets: ds },
    options: { maintainAspectRatio: false, animation: false, parsing: false, normalized: true,
      interaction: { mode: "nearest", intersect: false },
      plugins: { legend: { display: false }, tooltip: { callbacks: {
        title: (it) => { const r = it[0].dataset.run; return `${r.map.replace(/^1920x1080_/, "")} · прогон ${r.i}`; },
        label: (c) => { const r = c.dataset.run;
          return [`t ${c.parsed.x.toFixed(1)} с: ошибка ${c.parsed.y.toFixed(ymode === "pct" ? 3 : 1)} ${ymode === "pct" ? "%" : "px"}`]
            .concat(keys.map((k) => `${k} = ${r.params[k]}`)); } } } },
      scales: { x: { type: "linear", title: { display: true, text: "время полёта, с" }, grid: { color: grid } },
                y: { type: "logarithmic", title: { display: true, text: ymode === "pct" ? "ошибка положения, % пройденного пути" : "ошибка положения, px" },
                     min: ymode === "pct" ? 0.001 : 0.01, ticks: { callback: logTick }, grid: { color: grid } } } },
  }));
  $("#ch-time-note").textContent = ymode === "pct"
    ? "Каждая линия — прогон. Ошибка в % от уже пройденного пути (первые ~200 px пути не показаны — там % огромен из-за деления на малое). Ось Y логарифмическая."
    : "Каждая линия — прогон. Ошибка положения в пикселях кадра. Ось Y логарифмическая.";
  const ramp = $("#ch-ramp");
  if (ck === "__map") {
    ramp.innerHTML = terrs.map((t, i) => `<span class="lg"><i style="background:${CAT[i % CAT.length]}"></i>${t}</span>`).join("") +
      (terrs.length > 8 ? '<span class="muted small"> (цвета повторяются — выберите местность в фильтре)</span>' : "");
  } else {
    const stops = (dark() ? RAMP_D : RAMP_L).join(",");
    ramp.innerHTML = `<span class="small muted">${ck}: ${fmtNum(cmin)}</span><span class="bar" style="background:linear-gradient(90deg,${stops})"></span>` +
      `<span class="small muted">${fmtNum(cmax)}${logc ? " (шкала лог.)" : ""}</span>`;
  }

  // 3. Малые графики: средняя ошибка прогона от значения каждого параметра + медиана по интервалам.
  const box = $("#ch-multi");
  box.innerHTML = "";
  for (const k of keys) {
    const sp = exData.task.dynamic[k] || {};
    const pts = runs.map((r) => ({ x: parseFloat(r.params[k]), y: Math.max(r.rmse, 1e-4), r })).filter((p) => !isNaN(p.x));
    const cell = document.createElement("div");
    cell.className = "mcell";
    cell.innerHTML = `<div class="mtitle"></div><div class="chart-box" style="height:200px"><canvas></canvas></div>`;
    cell.querySelector(".mtitle").textContent = k;
    box.appendChild(cell);
    const xs = pts.map((p) => p.x), lo = Math.min(...xs), hi = Math.max(...xs), NB = sp.choices ? 0 : 6, trend = [];
    if (sp.choices) {
      for (const v of [...new Set(xs)].sort((a, b) => a - b)) trend.push({ x: v, y: median(pts.filter((p) => p.x === v).map((p) => p.y)) });
    } else if (hi > lo) {
      const L = (v) => (sp.log ? Math.log(v) : v), lL = L(lo), hL = L(hi);
      for (let b = 0; b < NB; b++) {
        const a0 = lL + ((hL - lL) * b) / NB, a1 = lL + ((hL - lL) * (b + 1)) / NB;
        const inb = pts.filter((p) => L(p.x) >= a0 && (b === NB - 1 ? L(p.x) <= a1 : L(p.x) < a1));
        if (inb.length >= 3) trend.push({ x: sp.log ? Math.exp((a0 + a1) / 2) : (a0 + a1) / 2, y: median(inb.map((p) => p.y)) });
      }
    }
    exCharts.push(new Chart(cell.querySelector("canvas"), {
      data: { datasets: [
        { type: "scatter", data: pts, backgroundColor: (dark() ? "#3987e5" : "#2a78d6") + "88", pointRadius: 3, pointHoverRadius: 5 },
        { type: "line", data: trend, borderColor: C_TREND(), borderWidth: 2, pointRadius: 4, pointBackgroundColor: C_TREND(), tension: 0 } ] },
      options: { maintainAspectRatio: false, animation: false,
        plugins: { legend: { display: false }, tooltip: { callbacks: { label: (c) => c.datasetIndex
          ? `медиана: ${c.parsed.y.toFixed(3)} %`
          : `${c.raw.r.map.replace(/^1920x1080_/, "")}: ${k} = ${c.raw.r.params[k]}, ошибка ${c.parsed.y.toFixed(3)} %, OK ${c.raw.r.ok.toFixed(0)} %` } } },
        scales: { x: { type: sp.log ? "logarithmic" : "linear", grid: { color: grid },
                       ticks: sp.log ? { callback: (v) => { const l = Math.log10(v), f = l - Math.floor(l);
                         return Math.abs(f) < 1e-6 || Math.abs(f - Math.log10(2)) < 1e-6 || Math.abs(f - Math.log10(5)) < 1e-6 ? fmtNum(v) : ""; } }
                                     : { maxTicksLimit: 6 } },
                  y: { type: "logarithmic", grid: { color: grid }, title: { display: true, text: "ошибка, % пути" }, ticks: { callback: logTick } } } },
    }));
  }

  // 4. По местностям (таблица — всегда по всем местностям, не по фильтру).
  const allOk = exData.runs.filter((r) => !r.fail);
  const tb = [...new Set(allOk.map((r) => terrainOf(r.map)))].sort().map((t) => {
    const rr = allOk.filter((r) => terrainOf(r.map) === t), e = rr.map((r) => r.rmse);
    const best = rr.reduce((a, b) => (b.rmse < a.rmse ? b : a), rr[0]);
    return `<tr><td>${t}</td><td>${rr.length}</td><td>${fmt(median(e), 3)}</td><td>${fmt(pct(e, 0.9), 3)}</td>` +
      `<td>${fmt(Math.min(...rr.map((r) => r.ok)), 0)}</td><td class="small">${keys.map((k) => `${k} ${best.params[k]}`).join(", ")}</td></tr>`;
  }).join("");
  $("#ch-terr").innerHTML = "<thead><tr><th>Местность</th><th>Прогонов</th><th>Медиана, % пути</th><th>Худшие 10 %, %</th>" +
    "<th>Худший OK, %</th><th>Лучший прогон: значения</th></tr></thead><tbody>" + tb + "</tbody>";
}
/** Подпись логарифмической оси: только 0.001, 0.01, 0.1, 1, 10… (иначе подписи слипаются и путают запятой). */
const logTick = (v) => { const l = Math.log10(v); return Math.abs(l - Math.round(l)) < 1e-6 ? String(+v.toPrecision(1)) : ""; };
const fmtNum = (v) => (Math.abs(v) < 0.01 && v !== 0 ? v.toExponential(1) : +v.toPrecision(3));
function tiles2(sel, list) { $(sel).innerHTML = list.map(([v, t]) => `<div class="tile"><b>${v}</b><span>${t}</span></div>`).join(""); }

// ---------------- Запуск опроса ----------------
pollStatus();
setInterval(pollStatus, 1500);
setInterval(pollLog, 700);
setInterval(pollStand, 1000);
setInterval(pollSweep, 1500);

// Вкладка из адреса (например, http://localhost:8080/#docs) — и адрес меняется при переключении вкладок.
$$("#tabs button[data-tab]").forEach((b) => b.addEventListener("click", () => history.replaceState(null, "", "#" + b.dataset.tab)));
if (location.hash) {
  const [tab, sub] = location.hash.slice(1).split("/");     // «#docs/system» — вкладка и документ
  if (tab === "docs" && sub) docCur = sub;
  const b = document.querySelector(`#tabs button[data-tab="${tab}"]`);
  if (b) b.click();
  if (tab === "sweep" && sub) {        // «#sweep/charts» — сразу подстраница «Графики» (setup, charts, classic)
    const pg = document.querySelector(`#sw-pages [data-page="ex-${sub}"]`);
    if (pg) pg.click();
  }
}
