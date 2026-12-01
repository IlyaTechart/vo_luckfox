/**
 * @file cfg.js
 * @brief Вкладка «Настройки платы»: форма и текст vo.cfg, сохранение и отправка на плату.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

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
