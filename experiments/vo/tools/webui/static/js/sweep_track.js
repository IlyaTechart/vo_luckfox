/** @file sweep_track.js
 * @brief Масштаб и перемещение по полётным траекториям в общих метрических координатах. */
"use strict";

/** @brief Открыть график выбранного прогона. @param plot Линии GPS, платы и расчёта с разрывами.
 * @return График Chart.js, destroy освобождает обработчики и скрывает панель. */
function createSweepTrack(plot) {
  const panel = $("#fs-map"), canvas = $("#fs-track");
  panel.hidden = false;
  const events = new AbortController();
  const {signal} = events;
  let view = null, drag = null, redraw = 0;
  const datasets = [["gps","GPS","#24864f"],["board","VO с платы","#c86a17"],["vo","Выбранный VO","#305ed1"]]
    .map(([key,label,color]) => ({
      label, borderColor:color, backgroundColor:color, borderWidth:2, pointRadius:0,
      pointHitRadius:6, pointHoverRadius:3, showLine:true, spanGaps:false,
      data:plot[key].map(p => p ? {x:p[0],y:p[1]} : {x:null,y:null})
    }));

  /** @brief Вписать видимые координаты с запасом по краям, включая одну точку или пустой маршрут. */
  function visibleView(width, height) {
    let left=Infinity, right=-Infinity, bottom=Infinity, top=-Infinity;
    datasets.forEach((line, i) => {
      if (!chart.isDatasetVisible(i)) return;
      for (const {x,y} of line.data) {
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        left=Math.min(left,x); right=Math.max(right,x);
        bottom=Math.min(bottom,y); top=Math.max(top,y);
      }
    });
    if (!Number.isFinite(left)) return {x:0,y:0,unit:1/Math.min(width,height)};
    return {x:(left+right)/2, y:(top+bottom)/2,
      unit:1.10*Math.max(Math.max(right-left,1)/width, Math.max(top-bottom,1)/height)};
  }

  /** @brief Применить центр и метры на пиксель к обеим осям. Пустой view включает автовписывание. */
  function drawView() {
    const {width,height} = chart.chartArea;
    if (width<=0 || height<=0) return;
    const v = view || visibleView(width,height);
    for (const [axis,span] of [["x",width],["y",height]]) {
      chart.options.scales[axis].min = v[axis]-v.unit*span/2;
      chart.options.scales[axis].max = v[axis]+v.unit*span/2;
    }
    chart.update("none");
  }

  /** @brief Совместить частые события изменения размера или перетаскивания с перерисовкой браузера. */
  function scheduleDraw() {
    cancelAnimationFrame(redraw);
    redraw = requestAnimationFrame(drawView);
  }

  const chart = new Chart(canvas,{type:"scatter",data:{datasets},options:{
    animation:false,responsive:true,maintainAspectRatio:false,onResize:scheduleDraw,
    scales:{x:{title:{display:true,text:"Восток, м"},ticks:{maxRotation:0}},
            y:{title:{display:true,text:"Север, м"},afterFit:scale=>{scale.width=72;}}},
    plugins:{legend:{onClick:(_event,item)=>{
      chart.setDatasetVisibility(item.datasetIndex,!chart.isDatasetVisible(item.datasetIndex));
      view=null; drawView();
    }}}
  },plugins:[{id:"sweepTrackCleanup",afterDestroy(){
    events.abort(); cancelAnimationFrame(redraw); panel.hidden=true; canvas.classList.remove("dragging");
  }}]});
  drawView();

  /** @brief Приблизить вокруг координат в метрах или вокруг центра графика. */
  function zoom(factor, anchor) {
    const {width,height} = chart.chartArea;
    if (width<=0 || height<=0) return;
    const v = view || visibleView(width,height);
    const unit = Math.min(1e6,Math.max(.0001,v.unit*factor));
    const at = anchor || v;
    view={x:at.x+(v.x-at.x)*unit/v.unit,y:at.y+(v.y-at.y)*unit/v.unit,unit};
    drawView();
  }

  /** @brief Перевести событие внутри координатной сетки в экранные пиксели Chart.js. */
  function position(e) {
    const rect=canvas.getBoundingClientRect(), area=chart.chartArea;
    const x=(e.clientX-rect.left)*chart.width/rect.width, y=(e.clientY-rect.top)*chart.height/rect.height;
    if (x>=area.left && x<=area.right && y>=area.top && y<=area.bottom) return {x,y};
  }

  canvas.addEventListener("wheel",e=>{
    const p=position(e);
    if (!p || !e.deltaY) return;
    e.preventDefault();
    const delta=e.deltaY*(e.deltaMode===1 ? 16 : e.deltaMode===2 ? chart.height : 1);
    zoom(Math.exp(Math.max(-1,Math.min(1,delta*.002))),
         {x:chart.scales.x.getValueForPixel(p.x),y:chart.scales.y.getValueForPixel(p.y)});
  },{signal,passive:false});
  canvas.addEventListener("pointerdown",e=>{
    if (e.button!==0 || drag || !position(e)) return;
    const v=view || visibleView(chart.chartArea.width,chart.chartArea.height);
    drag={id:e.pointerId,x:e.clientX,y:e.clientY,view:v};
    canvas.setPointerCapture(e.pointerId);
    canvas.classList.add("dragging");
  },{signal});
  canvas.addEventListener("pointermove",e=>{
    if (!drag || drag.id!==e.pointerId) return;
    const v=drag.view;
    view={x:v.x-(e.clientX-drag.x)*v.unit,y:v.y+(e.clientY-drag.y)*v.unit,unit:v.unit};
    scheduleDraw();
  },{signal});
  canvas.addEventListener("lostpointercapture",()=>{
    drag=null; canvas.classList.remove("dragging");
  },{signal});

  $("#fs-zoom-in").addEventListener("click",()=>zoom(.5),{signal});
  $("#fs-zoom-out").addEventListener("click",()=>zoom(2),{signal});
  $("#fs-fit").addEventListener("click",()=>{view=null;drawView();},{signal});
  const full=$("#fs-fullscreen");
  full.hidden=!document.fullscreenEnabled;
  const fullLabel=()=>{full.textContent=document.fullscreenElement===panel ? "Свернуть" : "На весь экран";};
  fullLabel();
  document.addEventListener("fullscreenchange",fullLabel,{signal});
  full.addEventListener("click",async()=>{
    try {
      if (document.fullscreenElement===panel) await document.exitFullscreen();
      else await panel.requestFullscreen();
    } catch (e) { toast(e.message,true); }
  },{signal});
  return chart;
}
