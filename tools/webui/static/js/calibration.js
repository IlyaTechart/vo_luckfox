/** @file calibration.js
 * @brief Мишень с физическим размером клеток, съёмка и расчёт профиля выбранной камеры.
 */
"use strict";
(() => {
  const tab = $("#tab-calibration"), target = $("#cal-target"), board = $("#cal-board");
  const widths = [...tab.querySelectorAll(".cal-width")];
  const versions = tab.querySelectorAll('input[name="cal-version"]');
  let state = {count: 0}, busy = false, cell = 0;
  let comparison = null;

  function message(value) {
    tab.querySelectorAll(".cal-message").forEach(node => { node.textContent = value; });
  }
  function showProfile(r) {
    $("#cal-result").textContent = "Сохранён профиль для " + r.views + " ракурсов. RMS проекции "
      + r.rms_px.toFixed(3) + " пикс. Фокус fx / fy "
      + r.camera_matrix[0][0].toFixed(1) + " / " + r.camera_matrix[1][1].toFixed(1)
      + " пикс. Угол для VO " + r.vo_hfov_deg.toFixed(4) + "°.";
    const [k1,k2,p1,p2,k3] = r.distortion;
    $("#cal-result").textContent += " Радиальные коэффициенты: k1 = " + k1.toFixed(5)
      + ", k2 = " + k2.toFixed(5) + ", k3 = " + k3.toFixed(5)
      + ". Тангенциальные: p1 = " + p1.toFixed(5) + ", p2 = " + p2.toFixed(5) + ".";
  }
  /** @brief Показать выбранный вариант одного контрольного кадра в том же масштабе. */
  function showComparison() {
    $("#cal-comparison").hidden = !comparison;
    if (!comparison) return;
    const version = tab.querySelector('input[name="cal-version"]:checked').value;
    $("#cal-check-image").src = "data:image/jpeg;base64," + comparison[version];
    $("#cal-check-values").textContent = "Максимальный сдвиг среди 54 углов доски: "
      + comparison.max_shift_px.toFixed(1) + " пикс. Отклонение углов от прямых рядов и столбцов (RMS): "
      + comparison.line_rms_before_px.toFixed(2) + " → " + comparison.line_rms_after_px.toFixed(2)
      + " пикс. при 1920×1080.";
  }
  versions.forEach(input => input.addEventListener("change", showComparison));
  function render() {
    tab.querySelectorAll(".cal-progress").forEach(node => {
      node.textContent = "Снято ракурсов: " + state.count + " · минимум 12";
    });
    $("#cal-camera").textContent = state.camera?.toUpperCase() || "";
    $("#cal-download").href = "/api/calibration/profile?camera=" + (state.camera || "");
    if (!state.saved) $("#cal-result").textContent = "";
    widths.forEach(input => {
      if (state.width_mm != null) input.value = state.width_mm;
      input.disabled = busy || state.width_mm != null;
    });
    for (const id of ["cal-view","cal-scale","cal-reset","cal-files","cal-target-view","cal-target-scale"])
      $("#"+id).disabled = busy;
    for (const id of ["cal-solve","cal-target-solve"]) $("#"+id).disabled = busy || state.count < 12;
    $("#cal-apply").hidden = !state.saved;
    $("#cal-apply").disabled = busy;
    $("#cal-download").hidden = !state.saved;
    $("#cal-check-controls").hidden = !state.saved;
    $("#cal-check").disabled = $("#cal-check-file").disabled = busy;
    $("#cal-scale-value").textContent = state.scale
      ? "Масштаб по ширине и высоте доски: " + [state.scale.mm_per_px_along_board_width, state.scale.mm_per_px_along_board_height].map(v => v.toFixed(4)).join(" × ") + " мм/пикс"
      : "";
  }
  widths.forEach(input => input.addEventListener("input", () => {
    widths.forEach(other => { if (other !== input) other.value = input.value; });
  }));

  async function submit(action, image) {
    const body = new FormData();
    if (!state.camera) throw Error("Обновите вкладку калибровки.");
    body.set("camera", state.camera);
    body.set("width_mm", widths[0].value);
    if (image) body.set("image", image);
    const response = await fetch("/api/calibration/"+action, {method:"POST", body});
    const data = await response.json();
    if ("count" in data) state = data;
    if (data.preview || data.comparison || (data.ok && ["solve","reset"].includes(action))) {
      comparison = data.comparison || null;
      if (comparison) {
        tab.querySelector('input[value="after"][name="cal-version"]').checked = true;
        $("#cal-preview").hidden = true;
      }
      showComparison();
    }
    if (data.preview) {
      $("#cal-preview").src = "data:image/jpeg;base64," + data.preview;
      $("#cal-preview").hidden = false;
    }
    if (data.result) showProfile(data.result);
    message(data.msg);
    return data.ok;
  }
  async function run(action, files) {
    if (busy) return;
    if (action === "reset" && (state.count || state.scale) && !confirm("Очистить ракурсы текущей серии? Сохранённый профиль останется доступен.")) return;
    busy = true;
    render();
    message(action === "solve" ? "Рассчитывается профиль…" : "Обработка…");
    try {
      if (action === "view" && files?.length) {
        let added = 0, lastError = "";
        for (const file of files) {
          if (await submit(action, file)) ++added;
          else lastError = tab.querySelector(".cal-message").textContent;
        }
        message("Добавлено " + added + " из " + files.length + (lastError ? ". " + lastError : ""));
      } else if (await submit(action, files?.[0]) && action === "reset") {
        $("#cal-preview").hidden = true;
        cell = 0;
      }
    } catch (e) { message("Ошибка связи с сервером: " + e.message); }
    finally { busy = false; render(); }
  }
  for (const action of ["view","scale","solve","reset"]) $("#cal-"+action).onclick = () => run(action);
  for (const action of ["view","scale","solve"]) $("#cal-target-"+action).onclick = () => run(action);
  $("#cal-files").onchange = e => {
    const files = [...e.target.files]; e.target.value = "";
    if (files.length) run("view", files);
  };
  $("#cal-check").onclick = () => run("check");
  $("#cal-check-file").onchange = e => {
    const files = [...e.target.files]; e.target.value = "";
    if (files.length) run("check", files);
  };

  $("#cal-target-open").onclick = async () => {
    target.showModal();
    // Используем полноэкранный контейнер div: браузеры запрещают requestFullscreen для dialog.
    const container = target.firstElementChild;
    try { await container.requestFullscreen(); } catch (_) { /* Диалог уже занимает окно. */ }
    if (!cell) cell = Math.max(1, Math.floor(Math.min(container.clientWidth/12, (container.clientHeight-110)/9)));
    board.width = 12*cell; board.height = 9*cell;
    const ctx = board.getContext("2d");
    ctx.fillStyle = "white"; ctx.fillRect(0, 0, board.width, board.height);
    ctx.fillStyle = "black";
    for (let y=0; y<7; ++y) for (let x=y%2; x<10; x+=2) ctx.fillRect((x+1)*cell, (y+1)*cell, cell, cell);
    if (!state.width_mm) message("Измерьте ширину всех 10 клеток без белой рамки.");
    $("#cal-target-view").focus();
  };
  $("#cal-target-close").onclick = async () => {
    if (document.fullscreenElement) await document.exitFullscreen();
    target.close();
  };
  target.addEventListener("keydown", e => {
    if (e.target.matches("input") || e.repeat) return;
    const action = {" ":"view", "1":"scale", Enter:"solve"}[e.key];
    if (action) {
      e.preventDefault();
      if (action !== "solve" || state.count >= 12) run(action);
    }
  });
  $("#cal-apply").onclick = async () => {
    try {
      if (await submit("apply")) cfgLoaded = false;
    } catch (e) { message(e.message); }
  };
  async function load() {
    try {
      const response = await fetch("/api/calibration");
      const data = await response.json();
      if (!busy) {
        if (!response.ok) throw Error(data.msg);
        if (state.camera !== data.camera) {
          comparison = null;
          showComparison();
          $("#cal-preview").hidden = true;
          $("#cal-result").textContent = "";
          message("");
        }
        state = data; render();
        if (data.saved) {
          const profile = await (await fetch($("#cal-download").href, {cache:"no-store"})).json();
          if (profile.camera === state.camera) showProfile(profile);
        }
      }
    } catch (e) { message("Не удалось получить состояние калибровки."); }
  }
  document.querySelector('[data-tab="calibration"]').addEventListener("click", load);
  render();
  if (location.hash === "#calibration") load();
})();
