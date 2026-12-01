/** @file research.js
 * @brief Вкладка исследования реального полёта: запуск, просмотр кадров, телеметрия и сравнение сдвигов.
 */
"use strict";
let rsSources = [], rsData = null, rsTask = null, rsTimer = null, rsChart = null;
let rsPlaying = false, rsPlayTimer = null; ///< Воспроизведение отладочных JPEG с учётом времени видео.
let rsRangeTimer = null, rsRangeVersion = 0; ///< Защита подсказки диапазона от устаревших ответов.
let rsBreakData = null, rsBreakTask = null; ///< Отдельный результат разбивки, независимый от исследования.

/** @brief Показать число кадров, которые будут исследованы без прореживания. */
async function rsRange() {
  const version = ++rsRangeVersion, form = $('#rs-form');
  const params = new URLSearchParams({name:form.elements.name.value,
    start_sec:form.elements.start_sec.value,end_sec:form.elements.end_sec.value});
  try {
    const d = await (await fetch('/api/research/range?'+params)).json();
    if (version !== rsRangeVersion) return;
    if (!d.ok) { $('#rs-range-info').textContent = d.msg; return; }
    $('#rs-range-info').textContent = `Будут исследованы все ${d.available} кадров (${rsFmt(d.first,3)}–${rsFmt(d.last,3)} с), без пропусков.`;
  } catch (e) { if (version === rsRangeVersion) $('#rs-range-info').textContent = e.message; }
}

/** @brief Загрузить записи и логи контроллера, сохранив выбор. @return Promise завершения. */
async function loadResearch() {
  try {
    const response = await fetch('/api/research/sources');
    if (!response.ok) throw new Error('Не удалось загрузить записи');
    const d = await response.json(), selected = $('#rs-source').value, log = $('#rs-log').value;
    rsSources = d.sources;
    $('#rs-full-report').hidden = !d.full_report;
    $('#rs-source').replaceChildren(...rsSources.map(s => new Option(s.name, s.name)));
    if (rsSources.some(s => s.name === selected)) $('#rs-source').value = selected;
    $('#rs-log').replaceChildren(new Option('Не подключён', ''), ...d.logs.map(s => new Option(s, s)));
    if (d.logs.includes(log)) $('#rs-log').value = log;
    rsSource();
    await rsPoll();
  } catch (e) { $('#rs-state').textContent = e.message; }
}

/** @brief Обновить плеер и границы фрагмента для выбранной записи. */
function rsSource() {
  const s = rsSources.find(s => s.name === $('#rs-source').value);
  $('#rs-run').disabled = !s;
  if (!s) { $('#rs-source-info').textContent = 'Нет скачанных записей с video.mp4 и frames.csv'; return; }
  $('#rs-source-info').textContent = `${s.frames} кадров видео · ${s.duration.toFixed(3)} с по шкале плеера · ${s.board_duration.toFixed(1)} с по часам платы`;
  if (s.unmatched_rows) $('#rs-source-info').textContent += ` · В журнале на ${s.unmatched_rows} отметок больше, чем кадров видео; телеметрия сопоставляется по порядку rec=1.`;
  $('#rs-form [name=start_sec]').max = s.duration;
  $('#rs-form [name=end_sec]').max = s.duration;
  $('#rs-break-form [name=count]').max = s.frames;
  $('#rs-break-form [name=start_sec]').max = s.duration;
  if (Number($('#rs-form [name=end_sec]').value) > s.duration)
    $('#rs-form [name=end_sec]').value = (Math.floor(s.duration*1000)/1000).toFixed(3);
  const url = `/flightfile/${encodeURIComponent(s.name)}/video.mp4`;
  if ($('#rs-video').getAttribute('src') !== url) {
    $('#rs-video').src = url;
    $('#rs-form [name=hfov]').value = s.hfov;
  }
  rsRange();
}

/** @brief Опросить состояние; отобразить результат только при новом ID. @return Promise завершения. */
async function rsPoll() {
  const response = await fetch('/api/research/state');
  if (!response.ok) throw new Error('Не удалось получить состояние исследования');
  const d = await response.json();
  $('#rs-state').textContent = d.msg;
  if (d.running && d.board_video) {
    $('#rs-live').hidden = false;
    const url = `/research-live/${d.id}.mjpg`;
    if ($('#rs-live-image').getAttribute('src') !== url) $('#rs-live-image').src = url;
    const live = await fetch(`/api/research/live/${d.id}`).then(r=>r.json()).catch(()=>null);
    if (live) {
      $('#rs-live-status').textContent = `${live.frame}/${live.total} кадров · видео ${rsFmt(live.video_time,3)} с · часы платы ${rsFmt(live.board_time,3)} с · ${live.algorithm}/${live.status} · ${rsFmt(live.fps,1)} кадр/с · темп ${rsFmt(live.speed,2)}× · отставание ${rsFmt(live.lag,1)} с`;
      const g=live.gps;
      $('#rs-live-gps').textContent = (g ? `GPS: ${rsFmt(g.lat,7)}, ${rsFmt(g.lon,7)} · t=${rsFmt(g.t,3)} с · разница времени ${rsFmt(g.age,3)} с` : 'Нет пригодного GPS для текущего кадра')+
        (live.unmatched_rows ? `\nВ журнале на ${live.unmatched_rows} записей больше, чем кадров MP4. Сопоставление по порядку rec=1; точность синхронизации ограничена.` : '');
      const c=live.distance;
      $('#rs-live-distance').textContent = c?.available ? `Пройдено: GPS ${rsFmt(c.gps_m)} м / VO ${rsFmt(c.vo_m)} м · разница ${rsFmt(c.absolute_m)} м (${rsFmt(c.difference_pct)}%) · покрытие ${rsFmt(c.coverage_pct,1)}%` : 'Пока недостаточно данных для сравнения длины пути';
    }
  } else if (!d.running) {
    $('#rs-live').hidden = true;
    $('#rs-live-image').removeAttribute('src');
  }
  $('#rs-break-state').textContent = d.msg;
  $('#rs-run').disabled = d.running || !rsSources.length;
  $('#rs-break-run').disabled = d.running || !rsSources.length;
  ['rs-cache-clear','rs-break-clear','rs-result-clear'].forEach(id => $('#'+id).disabled = d.running);
  if (d.running) {
    clearTimeout(rsTimer);
    rsTimer = setTimeout(() => rsPoll().catch(e => { $('#rs-state').textContent = e.message; }), 1000);
  } else if (d.breakdown && d.id !== rsBreakTask) {
    rsBreakTask = d.id; rsBreakData = d.breakdown;
    $('#rs-break-result').hidden = false;
    $('#rs-break-slider').max = rsBreakData.frames.length-1;
    $('#rs-break-slider').value = 0;
    rsBreakFrame();
  } else if (d.result && d.id !== rsTask) {
    rsTask = d.id; rsData = d.result;
    rsResult();
  }
}

/** @brief Очистить выбранный кэш после подтверждения; убрать удалённые кадры со страницы.
 * @param task ID прогона; null — все исследования. @return Promise завершения.
 */
async function rsClearCache(task) {
  if (!confirm(task ? 'Удалить картинки и данные этого результата из кэша? Исходное видео сохранится.' :
      'Удалить весь кэш исследований и покадровых разбивок? Исходные видео и журналы полётов сохранятся.')) return;
  const d = await post('/api/research/cache/clear',task ? {id:task} : {all:true});
  if (!d.ok) return;
  if (d.all || d.removed.includes(rsTask)) {
    rsStop(); rsData = null; rsTask = null;
    $('#rs-result').hidden = true;
    $('#rs-image').removeAttribute('src');
    if (rsChart) { rsChart.destroy(); rsChart = null; }
  }
  if (d.all || d.removed.includes(rsBreakTask)) {
    rsBreakData = null; rsBreakTask = null;
    $('#rs-break-result').hidden = true;
    $('#rs-break-image').removeAttribute('src');
  }
  await rsPoll();
}
$('#rs-cache-clear').onclick = () => rsClearCache(null).catch(e => toast(e.message,true));
$('#rs-break-clear').onclick = () => rsClearCache(rsBreakTask).catch(e => toast(e.message,true));
$('#rs-result-clear').onclick = () => rsClearCache(rsTask).catch(e => toast(e.message,true));

/** @brief Сформировать видео-плеер и график для завершённого прогона. */
function rsResult() {
  rsStop();
  rsDistance();
  $('#rs-overlay').disabled = !!(rsData.options.metrics_only || rsData.options.board_video || rsData.options.stream_video);
  $('#rs-overlay').checked = !rsData.options.metrics_only;
  Object.entries(rsData.options).forEach(([name,value]) => {
    const field = $('#rs-form').elements.namedItem(name);
    if (field) {
      if (field.type === 'checkbox') field.checked = !!value;
      else field.value = value;
    }
  });
  rsSource();
  $('#rs-result').hidden = false;
  $('#rs-csv').href = `/researchfile/${rsTask}/result.csv`;
  const s = rsData.summary;
  $('#rs-summary').textContent = `${rsData.options.name}, видео ${rsData.options.start_sec}–${rsData.options.end_sec} с. Вычисления: ${rsData.options.where === 'board' ? 'плата USB, KLT RVE + фаза' : 'ПК'}, копия фазы ${rsData.options.phase_w} px. `+
    (rsData.options.core ? 'Общий vo: выполняется только выбранный метод. ' : rsData.options.masked ? 'Для пути выбрана masked phase. ' : '')+
    (s && s.frames ? `Высота до 10 м: ${s.frames} кадров, H=${rsFmt(s.height_min)}–${rsFmt(s.height_max)} м; `+
      `отклик ${rsData.options.core ? 'фазы vo' : 'старой фазы'} выше порога: ${s.confident} (${rsFmt(100*s.confident/s.frames,1)}%); `+
      `медиана отклика ${rsFmt(s.response_median,3)}; фаза ${rsFmt(s.phase_ms_avg)} мс${rsData.options.core ? '' : ', KLT '+rsFmt(s.klt_ms_avg)+' мс'}. `+
      `Почти нулевой сдвиг у ${s.near_zero} уверенных оценок. Высокий отклик сам по себе не доказывает точность.` : '');
  $('#rs-slider').max = rsData.frames.length - 1;
  $('#rs-slider').value = 0;
  if (rsChart) rsChart.destroy();
  const phase = rsData.options.masked ? 'masked' : 'phase';
  rsChart = new Chart($('#rs-chart'), {type:'line',data:{labels:rsData.frames.map(r=>rsFmt(r.video_time,3)),
    datasets:[['klt_dx','KLT dx','#2265a5'],[phase+'_dx','Фаза dx','#b74737'],
      ['klt_dy','KLT dy','#70a4d0'],[phase+'_dy','Фаза dy','#d49570']].map(([key,label,color]) =>
        ({label,data:rsData.frames.map(r=>r[key]),borderColor:color,pointRadius:0,borderWidth:1.5}))},
    options:{responsive:true,maintainAspectRatio:false,animation:false,scales:{x:{title:{display:true,text:'Время видео, с'}},
      y:{title:{display:true,text:'Приращение пути, px'}}}}});
  rsFrame();
}

/** @brief Показать длины GPS/VO на одинаковых доступных интервалах текущего результата. */
async function rsDistance() {
  const task = rsTask;
  $('#rs-distance').textContent = 'Сравнение с GPS…';
  try {
    const d = await (await fetch(`/api/research/distance/${task}`)).json();
    if (task !== rsTask) return;
    if (!d.available) { $('#rs-distance').textContent = d.reason; return; }
    $('#rs-distance').textContent = `Путь по GPS: ${rsFmt(d.gps_m)} м · Путь по алгоритму: ${rsFmt(d.vo_m)} м\n`+
      `Расхождение: ${rsFmt(d.absolute_m)} м (${d.difference_pct == null ? 'процент не рассчитан: GPS-путь меньше 1 м' : rsFmt(Math.abs(d.difference_pct))+'%'}) — алгоритм насчитал ${d.difference_m >= 0 ? 'больше' : 'меньше'} GPS.\n`+
      `Сравнено ${rsFmt(d.coverage_s,1)} из ${rsFmt(d.duration_s,1)} с по часам платы (${rsFmt(d.coverage_pct,1)}%).`;
  } catch (e) { if (task === rsTask) $('#rs-distance').textContent = 'Не удалось загрузить сравнение GPS'; }
}

/** @brief Форматировать число; отсутствие данных показать явно. @param n число @param digits точность @return строка. */
function rsFmt(n,digits=2) { return n == null ? 'нет данных' : Number(n).toFixed(digits); }

/** @brief URL исходного или размеченного кадра. @param i индекс результата @return URL. */
function rsImageURL(i) {
  const overlay = $('#rs-overlay').checked;
  return `/researchfile/${rsTask}/${overlay?'out_':''}${String(i+1).padStart(6,'0')}.${overlay?'jpg':'png'}`;
}

/** @brief Остановить воспроизведение и вернуть подпись кнопки. */
function rsStop() {
  rsPlaying = false;
  clearTimeout(rsPlayTimer);
  $('#rs-play').textContent = 'Воспроизвести';
}

/** @brief Показать выбранный кадр, диагностику алгоритмов и синхронную телеметрию. */
function rsFrame() {
  if (!rsData) return;
  const i = Number($('#rs-slider').value), r = rsData.frames[i], t = r.telemetry;
  $('#rs-image').src = rsImageURL(i);
  $('#rs-detail').textContent = `${i+1} из ${rsData.frames.length} · видео ${rsFmt(r.video_time,3)} с (кадр ${r.video_frame}) / кадр платы ${r.frame} · t платы=${rsFmt(r.t,3)} с · H=${rsFmt(r.height)} м · ${r.algorithm} / ${r.status} · dx=${rsFmt(r.dx)}, dy=${rsFmt(r.dy)} px · путь от начала фрагмента: X=${rsFmt(r.x_m)}, Y=${rsFmt(r.y_m)} м`;
  $('#rs-phase-detail').textContent = `KLT: ${r.klt_status} · согласных ${r.inliers} · ${rsFmt(r.klt_ms)} мс\n`+
    `Старая фаза: dx=${rsFmt(r.phase_dx)}, dy=${rsFmt(r.phase_dy)} · response=${rsFmt(r.response,3)} · ${rsFmt(r.phase_ms)} мс\n`+
    `Masked: ${r.masked_status || 'нет данных'} · dx=${rsFmt(r.masked_dx)}, dy=${rsFmt(r.masked_dy)} · response=${rsFmt(r.masked_response,3)} · overlap=${rsFmt(r.masked_overlap,3)} · crop=${rsFmt(r.masked_crop,3)} · PSR=${rsFmt(r.masked_psr)} · ${rsFmt(r.masked_ms)} мс`;
  $('#rs-telemetry').textContent = `Контроллер: крен ${rsFmt(t.roll)}°, тангаж ${rsFmt(t.pitch)}°, курс ${rsFmt(t.yaw)}°\n`+
    `Ускорения, м/с²: ${rsFmt(t.ax)}, ${rsFmt(t.ay)}, ${rsFmt(t.az)}\n`+
    `Угловые скорости, рад/с: ${rsFmt(t.gx,3)}, ${rsFmt(t.gy,3)}, ${rsFmt(t.gz,3)} · IMU в KLT: ${r.imu?'да':'нет'}`;
  $('#rs-prev').disabled = i === 0;
  $('#rs-next').disabled = i === rsData.frames.length-1;
  for (let j=i+1;j<Math.min(i+3,rsData.frames.length);j++) { const image = new Image(); image.src = rsImageURL(j); }
}

/** @brief Перейти к следующему кадру с задержкой по времени исходного видео. */
function rsPlayNext() {
  if (!rsPlaying) return;
  const i = Number($('#rs-slider').value);
  if (i >= rsData.frames.length-1) { rsStop(); return; }
  const next = i+1, speed = Number($('#rs-speed').value);
  const delay = Math.max(30,Math.min(1000,(rsData.frames[next].video_time-rsData.frames[i].video_time)*1000/speed));
  $('#rs-slider').value = next;
  rsFrame();
  rsPlayTimer = setTimeout(rsPlayNext,delay);
}

/** @brief Переключить воспроизведение/паузу отладочного видео. */
function rsPlayToggle() {
  if (rsPlaying) { rsStop(); return; }
  if (!rsData || rsData.frames.length<2) return;
  if (Number($('#rs-slider').value) >= rsData.frames.length-1) { $('#rs-slider').value = 0; rsFrame(); }
  rsPlaying = true;
  $('#rs-play').textContent = 'Пауза';
  rsPlayNext();
}

$('#rs-source').onchange = rsSource;
$('#rs-live-stop').onclick = async () => { await post('/api/research/stop',{}); await rsPoll(); };
$('#rs-refresh').onclick = loadResearch;
$('#rs-slider').oninput = () => { rsStop(); rsFrame(); };
$('#rs-overlay').onchange = rsFrame;
$('#rs-prev').onclick = () => { rsStop(); $('#rs-slider').value--; rsFrame(); };
$('#rs-next').onclick = () => { rsStop(); $('#rs-slider').value++; rsFrame(); };
$('#rs-play').onclick = rsPlayToggle;
$('#rs-from-video').onclick = () => {
  $('#rs-form [name=start_sec]').value = $('#rs-video').currentTime.toFixed(3);
  rsRange();
};
$('#rs-to-video').onclick = () => {
  $('#rs-form [name=end_sec]').value = $('#rs-video').currentTime.toFixed(3);
  rsRange();
};
['start_sec','end_sec'].forEach(name => {
  $(`#rs-form [name=${name}]`).addEventListener('input', () => {
    ++rsRangeVersion;
    clearTimeout(rsRangeTimer);
    rsRangeTimer = setTimeout(rsRange,250);
  });
});

/** @brief Показать отдельный кадр разбивки без изменения результатов алгоритма. */
function rsBreakFrame() {
  if (!rsBreakData) return;
  const i = Number($('#rs-break-slider').value), r = rsBreakData.frames[i], t = r.telemetry;
  $('#rs-break-image').src = `/researchfile/${rsBreakTask}/${String(i+1).padStart(6,'0')}.png`;
  $('#rs-break-detail').textContent = `${rsBreakData.options.name} · ${i+1} из ${rsBreakData.frames.length} · видео ${rsFmt(r.video_time,3)} с · кадр видео ${r.video_frame} / платы ${r.frame} · время платы ${rsFmt(r.t,3)} с · крен ${rsFmt(t.roll)}°, тангаж ${rsFmt(t.pitch)}°, высота контроллера ${rsFmt(t.alt)} м`;
  $('#rs-break-prev').disabled = i===0;
  $('#rs-break-next').disabled = i===rsBreakData.frames.length-1;
}
$('#rs-break-slider').oninput = rsBreakFrame;
$('#rs-break-prev').onclick = () => { $('#rs-break-slider').value--; rsBreakFrame(); };
$('#rs-break-next').onclick = () => { $('#rs-break-slider').value++; rsBreakFrame(); };
$('#rs-break-position').onclick = () => {
  $('#rs-break-form [name=start_sec]').value = $('#rs-video').currentTime.toFixed(3);
};
$('#rs-break-form').onsubmit = async e => {
  e.preventDefault();
  const data = Object.fromEntries(new FormData(e.target));
  data.name = $('#rs-source').value;
  $('#rs-break-run').disabled = true;
  try {
    const d = await post('/api/research/frames',data);
    if (d.ok) await rsPoll(); else $('#rs-break-run').disabled = false;
  } catch (err) { $('#rs-break-state').textContent = err.message; $('#rs-break-run').disabled = false; }
};
$('#rs-form').onsubmit = async e => {
  e.preventDefault();
  const data = Object.fromEntries(new FormData(e.target));
  e.target.querySelectorAll('input[type=checkbox]').forEach(el => data[el.name] = el.checked);
  const source = rsSources.find(s=>s.name===data.name);
  if (!source || !(Number(data.start_sec)<Number(data.end_sec)) || Number(data.end_sec)>source.duration) {
    toast('Укажите начало и конец в пределах длительности видео; конец должен быть позже начала',true); return;
  }
  $('#rs-run').disabled = true;
  try {
    const d = await post('/api/research/run',data);
    if (d.ok) await rsPoll(); else $('#rs-run').disabled = false;
  } catch (err) { $('#rs-state').textContent = err.message; $('#rs-run').disabled = false; }
};
