/** @file flight_sweeps.js
 * @brief Выбор полётных записей, запуск серии и сравнение маршрутов с GPS. */
"use strict";

const sweepApi = "/api/flight-sweeps";
let fsLoaded = false, fsActive = "", fsChart, fsSelection = "", fsVersion = "", fsBusy = false;

/** @brief Разобрать уникальные числовые значения одного ключа. @param key Имя поля. */
function fsValues(key) {
  const value = $("#fs-" + key).value.trim();
  return value ? [...new Set(value.split(/[;\s]+/).map(v => Number(v.replace(",", "."))))] : [];
}

/** @brief Собрать план по выбранным строкам и полям формы. @return План для API. */
function fsPlan() {
  const flights = [...$("#fs-flights").rows].filter(row => row.querySelector("input").checked).map(row => {
    const [start,end] = row.querySelectorAll('input[type="number"]');
    return {name:row.dataset.name, start:Number(start.value), end:end.value ? Number(end.value) : null};
  });
  const modes = ["klt","phase"].filter(k => $("#fs-"+k).checked);
  const plan = {flights,modes,imu:$("#fs-imu").checked,mount:Number($("#fs-mount").value),workers:Number($("#fs-workers").value)};
  for (const key of ["fdws","feigs","rotations","widths","responses","response_auto"]) plan[key] = fsValues(key);
  return plan;
}

/** @brief Показать размеры сетки и включить запуск при готовности формы. */
function fsCount() {
  const p = fsPlan();
  const n = (p.modes.includes("klt") ? p.fdws.length*p.feigs.length*p.rotations.length : 0)
          + (p.modes.includes("phase") ? p.widths.length*p.responses.length*p.response_auto.length : 0);
  $("#fs-count").textContent = `Вариантов: ${n} · запусков: ${n*p.flights.length} · одновременно: ${Math.min(n,p.workers)}`;
  $("#fs-run").disabled = !!fsActive || !p.flights.length || !n || !$("#fs-workers").checkValidity();
}

/** @brief Обновить архив и доступное число процессов. @param preferred Предпочтительная серия. */
async function fsCatalog(preferred) {
  const d = await (await fetch(sweepApi)).json();
  fsActive = d.active || "";
  const list = $("#fs-series"), previous = list.value;
  list.replaceChildren(...d.series.map(id => new Option(id.replace(/^(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)(\d\d)_.+$/, "$3.$2.$1 $4:$5:$6"),id)));
  list.value = [preferred,previous,fsActive,d.series[0]].find(k => d.series.includes(k)) || "";
  if (previous !== list.value) fsClearSeries();
  $("#fs-workers").max = d.workers;
  if (!$("#fs-workers").value) $("#fs-workers").value = d.workers;
  fsCount();
}

/** @brief Открыть вкладку со скачанными записями и последней серией. */
async function loadFlightSweeps() {
  try {
    if (!fsLoaded) {
      const d = await (await fetch("/api/research/sources")).json();
      const body = $("#fs-flights");
      body.replaceChildren();
      for (const f of d.sources) {
        const row = body.insertRow();
        row.dataset.name = f.name;
        const label = document.createElement("label"), cb = document.createElement("input");
        cb.type = "checkbox"; cb.checked = f.name === "005_0101_1204";
        label.append(cb," "+f.name+(f.unmatched_rows ? ` (лишних меток: ${f.unmatched_rows})` : "")); row.insertCell().append(label);
        row.insertCell().textContent = f.duration.toFixed(2);
        for (const initial of ["0",""]) {
          const input = document.createElement("input");
          input.type="number"; input.min=0; input.max=f.duration; input.step="any";
          input.value=initial; input.placeholder="до конца";
          input.setAttribute("aria-label",(initial ? "С, с, " : "До, с, ")+f.name);
          row.insertCell().append(input);
        }
      }
      fsLoaded = true;
    }
    await fsCatalog();
    await pollFlightSweep();
  } catch(e) { $("#fs-status").textContent=e.message; }
}

/** @brief Подписать вариант только ключами его метода. @param v Настройки варианта. */
function fsLabel(v) {
  return v.mode === "phase" ? `ФК · width ${v.widths}, response ${v.responses}${v.response_auto ? `, авто ${v.response_auto}σ` : ""}`
       : `KLT · fdw ${v.fdws}, feig ${v.feigs}, rot ${v.rotations}°`;
}

/** @brief Наложить маршруты на одни координатные оси. @param series Серия. @param row Выбранный результат. */
async function fsPlot(series,row) {
  fsSelection = row.key;
  const plot = await (await fetch(`${sweepApi}/${series}/${row.key}.json`)).json();
  if (series !== $("#fs-series").value || row.key !== fsSelection) return;
  $("#fs-detail").textContent = row.coverage_s
    ? `${row.flight} · ${fsLabel(row.variant)} · GPS ${row.gps_m} м · VO ${row.vo_m} м · сравнение ${row.coverage_s} из ${row.duration_s} с по часам камеры`
    : `${row.flight} · Нет общих секундных интервалов GPS и высоты.`;
  if (fsChart) fsChart.destroy();
  fsChart = createSweepTrack(plot);
}

/** @brief Очистить таблицу и график при смене или удалении серии. */
function fsClearSeries() {
  fsVersion = "";
  fsSelection = "";
  $("#fs-results").replaceChildren();
  $("#fs-plan-info").textContent = "";
  $("#fs-detail").textContent = "";
  $("#fs-status").textContent = "";
  $("#fs-stop").disabled = true;
  $("#fs-delete-series").disabled = true;
  if (fsChart) { fsChart.destroy(); fsChart = null; }
}

/** @brief Запросить подтверждение для конкретной серии или строки и обновить её представление. */
async function fsDelete(series, row) {
  const list = $("#fs-series");
  if (!series || list.value !== series) return;
  const name = list.selectedOptions[0].text;
  const question = row
    ? `Удалить результат «${row.flight} · ${fsLabel(row.variant)}» из серии ${name} вместе с его CSV и графиком?`
    : `Удалить серию ${name} целиком, включая все её результаты, CSV и графики?`;
  if (!confirm(question)) return;
  try {
    const path = row ? `${series}/results/${row.key}` : series;
    const response = await fetch(`${sweepApi}/${path}`, {method:"DELETE"});
    const data = await response.json();
    toast(data.msg, !response.ok);
    if (list.value !== series) return;
    if (!response.ok && response.status !== 404) return;
    fsClearSeries();
    await fsCatalog();
    await pollFlightSweep();
  } catch (e) { toast(e.message, true); }
}

/** @brief Обновить ход выбранной серии и таблицу завершённых вариантов. */
async function pollFlightSweep() {
  if (!fsLoaded || fsBusy || !$("#tab-sweep").classList.contains("active")) return;
  const series = $("#fs-series").value;
  if (!series) { $("#fs-status").textContent = "Сохранённых серий пока нет"; return; }
  fsBusy=true;
  try {
    const res=await fetch(`${sweepApi}/${series}`);
    if (res.status === 404 && series === $("#fs-series").value) {
      fsClearSeries();
      await fsCatalog();
      return;
    }
    if (!res.ok) throw new Error("Не удалось прочитать серию");
    const d=await res.json();
    if (series !== $("#fs-series").value) return;
    if (!d.running && fsActive === series) await fsCatalog(series);
    const progress = d.deleted ? `сохранено ${d.results.length}, удалено ${d.deleted}` : `${d.results.length} / ${d.total ?? "…"}`;
    $("#fs-status").textContent = [d.status, progress, d.message].filter(Boolean).join(" · ");
    $("#fs-delete-series").disabled = d.running;
    $("#fs-stop").disabled=!d.running;
    if (d.plan) {
      const runs = d.plan.flights.map(f => `${f.name} (${f.start}–${Number(f.end.toFixed(2))} с)`);
      $("#fs-plan-info").textContent = `${runs.join(", ")} · IMU ${d.plan.imu ? "вкл." : "выкл."} · верх кадра ${d.plan.mount}° · параллельно до ${d.plan.workers}`;
    } else $("#fs-plan-info").textContent = "";
    const sortKey = $("#fs-sort").value;
    const version = [series,d.results.length,sortKey,d.running].join("/");
    if (fsVersion === version) return;
    fsVersion=version;
    const body=$("#fs-results");
    body.replaceChildren();
    function rank(row) {
      if (row[sortKey] == null) return Infinity;
      return sortKey === "ok_pct" ? -row[sortKey] : Math.abs(row[sortKey]);
    }
    const best = [...d.results].sort((a,b) => a.flight.localeCompare(b.flight) || rank(a)-rank(b));
    for (const row of best) {
      const tr=body.insertRow(), btn=document.createElement("button");
      btn.textContent=row.flight+" · "+fsLabel(row.variant);
      btn.onclick=()=>fsPlot(series,row).catch(e=>toast(e.message,true));
      tr.insertCell().append(btn);
      for (const key of ["rmse","end_m","delta_m","ok_pct","lost_pct","drop_pct","longest_s","pc_ms","board_ms","lat_ms","coverage_s"])
        tr.insertCell().textContent=row[key] ?? "—";
      const link=document.createElement("a");
      link.href=`${sweepApi}/${series}/${row.key}.csv`; link.textContent="CSV";
      tr.insertCell().append(link);
      const remove = document.createElement("button");
      remove.textContent = "Удалить";
      remove.className = "danger";
      remove.disabled = d.running;
      remove.setAttribute("aria-label", "Удалить результат " + btn.textContent);
      remove.onclick = () => fsDelete(series, row);
      tr.insertCell().append(remove);
    }
    if (best.length && !best.some(r=>r.key===fsSelection)) await fsPlot(series,best[0]);
    if (!best.length) {
      fsSelection=""; $("#fs-detail").textContent="";
      if (fsChart) { fsChart.destroy(); fsChart=null; }
    }
  } catch(e) { $("#fs-status").textContent=e.message; }
  finally { fsBusy=false; }
}

$("#tab-sweep").addEventListener("input",fsCount);
$("#fs-sort").addEventListener("change", pollFlightSweep);
$("#fs-series").addEventListener("change",()=>{fsClearSeries();pollFlightSweep();});
$("#fs-delete-series").addEventListener("click", () => fsDelete($("#fs-series").value));
$("#fs-run").addEventListener("click",async()=>{
  $("#fs-run").disabled=true;
  try {
    const d=await post(sweepApi,fsPlan());
    if (d.ok) { fsSelection="";await fsCatalog(d.series);await pollFlightSweep(); }
  } finally { fsCount(); }
});
$("#fs-stop").addEventListener("click",async()=>{
  await post(`${sweepApi}/${$("#fs-series").value}/stop`);
  await fsCatalog(); await pollFlightSweep();
});
