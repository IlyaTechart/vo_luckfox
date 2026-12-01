/**
 * @file sweep.js
 * @brief «Переборы → Классические переборы»: desktop/sweep.py, прогресс и отчёты.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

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
