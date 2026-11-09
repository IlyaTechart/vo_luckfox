/**
 * @file charts.js
 * @brief «Переборы → 2. Графики»: что влияет на дрейф, ошибка от времени, ошибка от параметров, по местностям, плата против ПК (Chart.js).
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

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
