/** @file track_compare_segment.js
 * @brief Сравнение участка от общей точки в плеере с фиксированной ориентацией полного отчёта.
 */
/** Линейная интерполяция координаты или накопленного пути по упорядоченной шкале. */
function interpolate(times, values, t) {
  const i = lower(times, t);
  if (!i) return values[0];
  if (i === times.length) return values[i-1];
  const fraction = (t-times[i-1])/(times[i]-times[i-1]);
  return values[i-1] + fraction*(values[i]-values[i-1]);
}

/** Обрезает данные отчёта. Коэффициент минимизирует интеграл квадрата ошибки положения по времени платы. */
function selectSegment(d, start, fit) {
  if (!d.video || !Number.isFinite(start) || start < d.video[0] || start >= d.video.at(-1)) return null;
  const t0 = interpolate(d.video, d.t, start);
  const t1 = d.t.at(-1);
  const gpsTimes = [d.t[0]], east = [d.px[0]], north = [d.py[0]];
  for (let i=0; i<d.gt.length; i++) {
    if (d.gt[i]>gpsTimes.at(-1) && d.gt[i]<t1) {
      gpsTimes.push(d.gt[i]); east.push(d.gx[i]); north.push(d.gy[i]);
    }
  }
  gpsTimes.push(t1); east.push(d.px.at(-1)); north.push(d.py.at(-1));
  const times = [...new Set([t0, ...d.t.filter(t=>t>t0), ...gpsTimes.filter(t=>t>t0)])].sort((a,b)=>a-b);
  function relative(clock, values) {
    const zero = interpolate(clock, values, t0);
    return times.map(t=>interpolate(clock, values, t)-zero);
  }
  const x=relative(d.t,d.rx), y=relative(d.t,d.ry);
  const gx=relative(gpsTimes,east), gy=relative(gpsTimes,north);
  // Точный интеграл произведения двух линейно интерполированных сигналов на общей сетке.
  function product(a,b) {
    let sum=0;
    for (let i=1; i<times.length; i++) {
      sum+=(times[i]-times[i-1])*(2*a[i-1]*b[i-1]+a[i-1]*b[i]+a[i]*b[i-1]+2*a[i]*b[i])/6;
    }
    return sum;
  }
  const energy=product(x,x)+product(y,y);
  const factor=energy>1e-12 ? (product(x,gx)+product(y,gy))/energy : NaN;
  const available=Number.isFinite(factor) && factor>0;
  const applied=fit && available;
  const scaledX=x.map(v=>v*(available?factor:1)), scaledY=y.map(v=>v*(available?factor:1));
  function errors(vx,vy) {
    const dx=vx.map((v,i)=>v-gx[i]), dy=vy.map((v,i)=>v-gy[i]);
    return {series:dx.map((v,i)=>Math.hypot(v,dy[i])), rms:Math.sqrt((product(dx,dx)+product(dy,dy))/(t1-t0))};
  }
  const raw=errors(x,y), corrected=errors(scaledX,scaledY);
  const gpsLength=relative(d.t,d.gdist), rawLength=relative(d.t,d.vdist);
  const voLength=rawLength.map(v=>v*(applied?factor:1));
  const gpsStart=lower(d.gt,t0), gpsEnd=lower(d.gt,t1);
  const originE=interpolate(gpsTimes,east,t0), originN=interpolate(gpsTimes,north,t0);
  const frameIds=times.map(t=>{
    const i=lower(d.t,t);
    return i && t-d.t[i-1]<d.t[i]-t ? i-1 : i;
  });
  const video=times.map(t=>interpolate(d.t,d.video,t));
  Object.assign(d, {t:times, video, gt:d.gt.slice(gpsStart,gpsEnd), gps_info:d.gps_info.slice(gpsStart,gpsEnd),
    gx:d.gx.slice(gpsStart,gpsEnd).map(v=>v-originE),gy:d.gy.slice(gpsStart,gpsEnd).map(v=>v-originN),
    px:gx,py:gy,rx:applied?scaledX:x,ry:applied?scaledY:y,sx:applied?x:scaledX,sy:applied?y:scaledY,
    rmse:applied?corrected.rms:raw.rms,err1:applied?corrected.series:raw.series,err2:applied?raw.series:corrected.series,
    gdist:gpsLength,vdist:voLength,diff:voLength.map((v,i)=>v-gpsLength[i]),h:frameIds.map(i=>d.h[i]),mode:frameIds.map(i=>d.mode[i])});
  return {start,factor,available,applied,rawRms:raw.rms,correctedRms:corrected.rms,rawEnd:raw.series.at(-1),correctedEnd:corrected.series.at(-1)};
}
