/**
 * @file common.js
 * @brief Общее для всех вкладок: $ / $$, toast, post, переключение вкладок, состояние платы в шапке и видео, формы настроек (buildForm / formChanges), форматирование чисел. Подключается первым.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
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
    if (b.dataset.tab === "flight") loadFlight();
    if (b.dataset.tab === "research") loadResearch();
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
    // Проверка платы старше 15 с — сервер её не обновляет (завис/занят): не показывать устаревшее как правду.
    if (s.checked && Date.now() / 1000 - s.checked > 15) { s.usb = false; s.wifi = false; s.vo = false; }
    chip("#chip-usb", s.usb, `USB ${s.usb_ip || '172.32.0.93'} ` + (s.usb ? "●" : "○"));
    chip("#chip-wifi", s.wifi, `Wi-Fi ${s.wifi_ip || '192.168.10.141'} ` + (s.wifi ? "●" : "○"));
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

const fmt = (v, n) => (v == null || isNaN(v) ? "—" : (+v).toFixed(n));

/** Подпись логарифмической оси: только 0.001, 0.01, 0.1, 1, 10… (иначе подписи слипаются и путают запятой). */
const logTick = (v) => { const l = Math.log10(v); return Math.abs(l - Math.round(l)) < 1e-6 ? String(+v.toPrecision(1)) : ""; };
const fmtNum = (v) => (Math.abs(v) < 0.01 && v !== 0 ? v.toExponential(1) : +v.toPrecision(3));
function tiles2(sel, list) { $(sel).innerHTML = list.map(([v, t]) => `<div class="tile"><b>${v}</b><span>${t}</span></div>`).join(""); }
