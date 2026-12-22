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

$("#video-native").addEventListener("click", event => {
  const native = $("#board-preview").classList.toggle("native-size");
  event.currentTarget.setAttribute("aria-pressed", String(native));
  event.currentTarget.textContent = native ? "Вписать в окно" : "Масштаб 1:1";
});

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
  const result = await post("/api/action/stop_board");
  if (result.ok) setVideo(false);
});

// ---------------- Полётный контроллер в реальном времени ----------------

/**
 * Авиагоризонт: небо/земля, линия горизонта наклонена на крен и сдвинута на тангаж (10° = 1/6 радиуса);
 * в центре — неподвижный «самолётик». Без данных — серый круг.
 */
function mvDrawHorizon(roll, pitch) {
  const c = $("#mv-horizon"), ctx = c.getContext("2d"), r = c.width / 2;
  ctx.clearRect(0, 0, c.width, c.height);
  ctx.save();
  ctx.beginPath(); ctx.arc(r, r, r, 0, 7); ctx.clip();
  if (roll == null) { ctx.fillStyle = "#9ca3af"; ctx.fillRect(0, 0, c.width, c.height); ctx.restore(); return; }
  ctx.translate(r, r);
  ctx.rotate(-roll * Math.PI / 180);            // крен вправо (+) — горизонт наклоняется влево
  const k = r / 60, dy = pitch * k;             // тангаж вверх (+) — горизонт уходит вниз
  ctx.fillStyle = "#60a5fa"; ctx.fillRect(-2 * r, -3 * r + dy, 4 * r, 3 * r);
  ctx.fillStyle = "#a16207"; ctx.fillRect(-2 * r, dy, 4 * r, 3 * r);
  ctx.strokeStyle = "#fff"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(-2 * r, dy); ctx.lineTo(2 * r, dy); ctx.stroke();
  ctx.lineWidth = 1; ctx.fillStyle = "#fff"; ctx.font = "10px sans-serif";
  for (let p = -30; p <= 30; p += 10) {         // шкала тангажа через 10°
    if (!p) continue;
    const y = dy - p * k, w = r * 0.25;
    ctx.beginPath(); ctx.moveTo(-w, y); ctx.lineTo(w, y); ctx.stroke();
    ctx.fillText(String(p), w + 3, y + 3);
  }
  ctx.restore();
  ctx.strokeStyle = "#111"; ctx.lineWidth = 3;   // самолётик — неподвижен
  ctx.beginPath(); ctx.moveTo(r - 50, r); ctx.lineTo(r - 15, r); ctx.lineTo(r, r + 10); ctx.lineTo(r + 15, r);
  ctx.lineTo(r + 50, r); ctx.stroke();
}

/** Запросить показания (только пока открыта вкладка «Плата») и обновить горизонт и плитки. */
async function pollMav() {
  if (!$("#tab-board").classList.contains("active")) return;
  const d = await fetch("/api/mav/live").then(r => r.json()).catch(() => ({ok: false, msg: "сервер недоступен"}));
  const laser = d.m01;
  $("#m01-model").textContent = laser?.model || "";
  $("#m01-reset").hidden = laser?.model === "GRF-500";
  $("#m01-state").textContent = "· " + (d.msg || (!laser?.reachable ? "нет ответа платы" : laser.linked ? "есть связь" : "нет связи"));
  $("#m01-distance").textContent = laser?.mm != null ? (laser.mm / 1000).toFixed(3) + " м"
    : laser?.linked ? "нет измерения" : "—";
  const labels = {reset: "команда RESET", reset_ack: "RESET подтверждён", continuous9600: "непрерывное измерение · 9600 бод", continuous: "непрерывное измерение", ack: "опрос подтверждён",
    grf500: "модель GRF-500", grf_stream: "управление потоком GRF-500", wrong_model: "другая модель дальномера",
    no_value: "ответ без дальности", footer: "ошибка конца пакета", checksum: "ошибка контрольной суммы",
    unit: "неизвестная единица дальности", other: "служебный ответ"};
  $("#m01-trace").textContent = (laser?.trace || []).map(row => {
    const [stamp, direction, status, mm, ...bytes] = row.split(" ");
    const result = status === "ok" ? mm + " мм = " + (Number(mm) / 1000).toFixed(3) + " м" : labels[status];
    return stamp + " с  " + direction + "  " + bytes.join(" ") + "  · " + result;
  }).join("\n") || "Нет данных обмена";
  const f = (v, n = 1) => (v == null || v < -1e8 ? "—" : (+v).toFixed(n));
  if (!d.ok) {
    $("#mv-state").textContent = "· " + (d.msg || "нет данных: vo с контроллером не запущена — «Слушать контроллер»");
    mvDrawHorizon(null);
    tiles2("#mv-tiles", []);
    return;
  }
  const att = d.age_att >= 0 && d.age_att < 1 && !d.stale;
  $("#mv-state").textContent = `· от ${d.source} через ${d.host === "luckfox-usb" ? "USB" : "Wi-Fi"}` +
    (d.stale ? " · ⚠ данные не обновляются" : att ? "" : " · ⚠ ATTITUDE не приходит (связь с контроллером?)");
  mvDrawHorizon(att ? d.roll : null, d.pitch);
  tiles2("#mv-tiles", [
    [f(d.roll) + "°", "крен (вправо +)"], [f(d.pitch) + "°", "тангаж (нос вверх +)"], [f(d.yaw) + "°", "курс"],
    [f(d.alt_rel, 2) + " м", "высота над точкой включения"], [f(d.alt_msl, 1) + " м", "высота над морем"],
    [d.fix >= 3 ? `3D, ${d.sats} спутн.` : d.fix > 0 ? `${d.fix}, ${d.sats} спутн.` : "нет", "GPS"],
    [`${f(d.msgs, 0)} / ${f(d.crc_err, 0)}`, "пакетов / ошибок CRC"],
    [d.age_att >= 0 ? Math.round(d.age_att * 1000) + " мс" : "—", "возраст углов"],
    [d.sync_valid === 1 && !d.stale ? `есть · RTT ${f(d.sync_rtt_ms, 1)} мс` : "нет", "синхронизация времени камеры / контроллера"]]);
}

$("#m01-reset").addEventListener("click", async (event) => {
  const button = event.currentTarget;
  button.disabled = true;
  try { await post("/api/m01/reset", {}); }
  catch { toast("Не удалось получить ответ сервера", true); }
  finally { button.disabled = false; }
});
$("#m01-listen").addEventListener("click", () => post("/api/m01/listen", {}));
$("#mv-listen").addEventListener("click", () => post("/api/mav/listen", {}));
