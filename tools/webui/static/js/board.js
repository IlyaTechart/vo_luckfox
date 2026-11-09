/**
 * @file board.js
 * @brief Вкладка «Плата»: кнопки действий (сборка, заливка, запуск vo), живой лог, видео.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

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
