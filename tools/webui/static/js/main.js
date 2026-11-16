/**
 * @file main.js
 * @brief Запуск: периодический опрос сервера и вкладка из адреса (#stand, #sweep/charts…). Подключается последним.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

// ---------------- Запуск опроса ----------------
pollStatus();
setInterval(pollStatus, 1500);
setInterval(pollMav, 250);       // контроллер в реальном времени (только на вкладке «Плата»)
setInterval(pollLog, 700);
setInterval(pollStand, 1000);
setInterval(pollSweep, 1500);

// Вкладка из адреса (например, http://localhost:8080/#docs) — и адрес меняется при переключении вкладок.
$$("#tabs button[data-tab]").forEach((b) => b.addEventListener("click", () => history.replaceState(null, "", "#" + b.dataset.tab)));
if (location.hash) {
  const [tab, sub] = location.hash.slice(1).split("/");     // «#docs/system» — вкладка и документ
  if (tab === "docs" && sub) docCur = sub;
  if (tab === "flight" && sub) setTimeout(() => flPlot(sub), 300);     // «#flight/001_1110_1609» — графики полёта
  const b = document.querySelector(`#tabs button[data-tab="${tab}"]`);
  if (b) b.click();
  if (tab === "sweep" && sub) {        // «#sweep/charts» — сразу подстраница «Графики» (setup, charts, classic)
    const pg = document.querySelector(`#sw-pages [data-page="ex-${sub}"]`);
    if (pg) pg.click();
  }
}
