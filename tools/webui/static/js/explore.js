/**
 * @file explore.js
 * @brief «Переборы → 1. Настройка и запуск»: исследование случайными сочетаниями (desktop/explore.py) на ПК или на плате, сценарии полёта, подстраницы вкладки.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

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
  $("#ex-gui-box").classList.toggle("hidden", w !== "board");     // окна — только когда прогоны идут по одному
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
           sample_seed: +$("#ex-sseed").value || 1, where: exWhere,
           gui: exWhere === "board" && $("#ex-gui").checked, fixed, dynamic };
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
