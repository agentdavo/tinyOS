// SPDX-License-Identifier: MIT OR Apache-2.0
// Chassis response at the reference pose. All displacements are relative to the table.
"use strict";
const Harmonics = (() => {
  function compliance(model, hz, axis, damping = 1) {
    if (hz < 0 || hz > model.limitHz) return null;
    let real = model.residual[axis], imag = 0;
    for (let i = 0; i < model.frequency.length; ++i) {
      const r = hz / model.frequency[i], a = 1 - r * r, b = 2 * model.damping[i] * damping * r;
      const c = model.modal[i][axis] / (a * a + b * b);
      real += a * c; imag -= b * c;
    }
    return Math.hypot(real, imag);
  }

  // Orders are kinematic coincidences only. No sensor data or servo commands.
  function orders(rpm, teeth) {
    const result = new Map();
    if (!Number.isFinite(rpm) || !rpm) return result;
    for (const n of [1, 2, 3]) result.set(n, n + '×');
    if (teeth > 0) {
      result.set(teeth, 'Tooth pass');
      result.set(2 * teeth, '2× tooth');
    }
    return new Map([...result].map(([n, label]) => [label, n * Math.abs(rpm) / 60]));
  }

  // Locate the largest frame response in the retained band. Refine the
  // strongest 0.05 Hz sample, including narrow lightly damped modes.
  function peaks(model, scale = 1) {
    return [0,1,2].map(i => {
      let best=0, high=0;
      const probe=f=>{
        const c=compliance(model,f,i,scale);
        if(c>high) { high=c; best=f; }
        return c;
      };
      for(let k=0;k<=model.limitHz*20;k++) probe(k/20);
      for(const f of model.frequency) if(f<=model.limitHz) probe(f);
      let lo=Math.max(0,best-.05), hi=Math.min(model.limitHz,best+.05);
      for(let k=0;k<24;k++) {
        const d=(hi-lo)/3;
        if(probe(lo+d)<probe(hi-d)) lo+=d; else hi-=d;
      }
      return [best,1/high];
    });
  }
  function panel(indexed, root) {
    const get = id => root.querySelector('#' + id);
    const draw = get('responsePlot'), read = get('responseText');
    const colors = ['#006a78', '#ae4818'];
    const context = draw.getContext('2d');
    const width = 300, height = 162;
    let previous = '', settings = '', logMax;
    const line = (a,b,c,d,color) => {
      context.strokeStyle = color; context.beginPath(); context.moveTo(a,b); context.lineTo(c,d); context.stroke();
    };
    return (rpm, teeth, turning) => {
      const scale = Number(get('responseDamping').value);
      const model = get('responseClamp').value === 'free' ? indexed.released : indexed;
      const config = model.state + '/' + scale;
      const key = [rpm, teeth, turning, config].join('/');
      if (config !== settings) {
        settings = config;
        const peak = scale === 1 ? model.peaks : peaks(model, scale);
        const k = i => (1 / (1 / model.quadratic[i] + 1 / model.psc40.side)).toFixed(2);
        get('responseStatic').textContent = 'X ' + k(0) + '   Y ' + k(1) + ' N/\u00b5m';
        get('responsePeaks').textContent = peak.slice(0,2).map(([f],i) => 'XY'[i]+' '+f.toFixed(1)).join('   ')+' Hz';
        logMax = Math.ceil(Math.log10(Math.max(...peak.slice(0,2).map(p => 1.1/p[1])))*2)/2;
      }
      const x = f => 34 + 255 * f / model.limitHz;
      const y = v => 130 - 108 * Math.max(0, Math.min(1, (Math.log10(v) + 2) / (logMax + 2)));
      if (key === previous) return;
      previous = key;
      const rates = orders(rpm, turning ? 0 : teeth);
      context.setTransform(2,0,0,2,0,0);
      context.fillStyle = '#f8f9f7'; context.fillRect(0,0,width,height);
      context.font = '11px Segoe UI, sans-serif'; context.fillStyle = '#48545a';
      context.fillText('µm/N',6,14);
      for (let p = -2; p <= logMax; p++) {
        const v = 10**p;
        line(34,y(v),289,y(v),'#d4dbd7'); context.fillText(String(v),4,y(v)+3);
      }
      for (let i = 0; i <= 4; ++i) {
        const f = model.limitHz * i / 4;
        context.fillText(Math.round(f) + (i === 4 ? ' Hz' : ''), x(f)-(i===4 ? 29 : 5),148);
      }
      for (const i of [0,1]) {
        const color = colors[i];
        context.fillStyle = color; context.fillText('XY'[i],240+i*30,14);
        line(219+i*30,10,235+i*30,10,color);
        context.beginPath();
        for (let j = 0; j <= 1200; j++) {
          const f = j * model.limitHz / 1200;
          context.lineTo(x(f), y(compliance(model,f,i,scale)));
        }
        context.strokeStyle = color; context.stroke();
      }
      let strongest;
      context.setLineDash([3,3]);
      for (const [label,f] of rates) {
        if (f > model.limitHz) continue;
        line(x(f),21,x(f),131,'#36434e');
        for (const i of [0,1]) {
          const c = compliance(model,f,i,scale);
          if (!strongest || c > strongest.c) strongest = {label,f,i,c};
        }
      }
      context.setLineDash([]);
      get('responseOrder').textContent = !rpm ? 'Stopped' :
        (turning ? 'Table ' : 'Spindle ') + (Math.abs(rpm)/60).toFixed(1) + ' Hz' +
        (rates.has('Tooth pass') ? ' · teeth ' + rates.get('Tooth pass').toFixed(1) + ' Hz' : '');
      read.textContent = !rpm ? 'Dashed lines show rotation and tooth orders when running.' :
        strongest ? 'Largest in-band response at the displayed orders · ' + strongest.label + ' at ' +
        strongest.f.toFixed(1) + ' Hz, ' + 'XY'[strongest.i] + ' ' + strongest.c.toFixed(3) + ' µm/N.' :
        'All orders are above the modelled range.';
    };
  }
  return { orders, compliance, peaks, panel };
})();
if (typeof module !== "undefined") module.exports = Harmonics;
