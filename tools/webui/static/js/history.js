/**
 * @file history.js
 * @brief Вкладка «История»: таблица прогонов стенда, сравнение двух, удаление.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

// ---------------- История ----------------
let histRows = [], histCols = [], histSort = { key: "when", dir: -1 }, histSel = [];

async function loadHist() {
  const d = await (await fetch("/api/history")).json();
  histRows = d.runs;
  histCols = d.cols;
  drawHist();
}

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
