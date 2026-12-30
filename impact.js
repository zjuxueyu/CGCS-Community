// Two native CGCS views share the output clock with the saved responses.
let impactIndex = 0;
let stopImpact = () => {};

function initImpact(host) {
  const frames = impactData;
  const last = frames.length - 1;
  const contact = frames.findIndex(f => f.hit);
  const time = i => (frames[i].ms / 1000).toFixed(3) + " s";
  const x = ms => 36 + 334 * ms / frames[last].ms;
  const y = force => 16 + 146 * (500 - force) / 400;
  const line = frames.map(f => `${x(f.ms)},${y(f.force)}`).join(" ");
  const name = "Drop-510_200.cgcs";
  const project = t("下载工程", "Download project");
  host.innerHTML = `
    <div class="impact-head">
      <div class="heading">
        <h3>${t("双稳态落锤碰撞","Bistable drop test")}</h3>
        <span>${t("落锤 1.5 kg　落高 510 mm　初始索力 200 N","1.5 kg hammer · 510 mm drop · 200 N initial tension")}</span>
      </div>
      <div class="impact-links">
        <button class="dl" type="button">${icon("export")}CSV</button>
        <a class="dl" download="${name}" href="${media(name)}" title="${name}">${icon("export")}${project}</a>
      </div>
    </div>
    <div class="impact-stage">
      <div class="impact-scene">
        <canvas width="1080" height="900" role="img" aria-label="${t("双导杆台架全景与滑座特写","Twin-guide test rig and carriage detail")}"></canvas>
      </div>
      <div class="impact-results">
        <div class="impact-values">
          <div>${t("落锤下移","Hammer travel")}<b><span class="travel"></span> mm</b></div>
          <div>${t("张紧索轴力","Cable tension")}<b><span class="tension"></span> N</b></div>
        </div>
        <svg class="impact-chart" viewBox="0 0 390 200" role="img" aria-label="${t("张紧索轴力随时间变化，横轴为秒，纵轴为牛顿","Cable tension in newtons over time in seconds")}">
          ${[100,200,300,400,500].map(f => `
            <path d="M36 ${y(f)} H370" stroke="#344758" stroke-dasharray="3 4"/>
            <text x="27" y="${y(f)+4}" text-anchor="end">${f}</text>`).join("")}
          ${[0,500,1000,1550].map(ms => `<text text-anchor="middle" x="${x(ms)}" y="186">${ms/1000}${ms===1550?" s":""}</text>`).join("")}
          <path d="M${x(frames[contact].ms)} 16V162" stroke="#91a4b4" stroke-dasharray="4 4"/>
          <polyline fill="none" stroke="#ff905d" stroke-width="2.6" stroke-linejoin="round" points="${line}"/>
          <path class="cursor" stroke="#dceaf6" opacity=".85"/>
          <circle r="5" fill="#ff8047" stroke="#fff" stroke-width="2"/>
        </svg>
        <div class="impact-event">
          <span>${t("首次记录到锤头与滑座接触","First recorded hammer–carriage contact")}</span>
          <strong>${time(contact)}</strong>
        </div>
      </div>
    </div>
    <div class="impact-controls">
      <button class="impact-play" type="button"></button>
      <input type="range" min="0" max="${last}" value="${impactIndex}" step="1" aria-label="${t("仿真时间","Simulation time")}">
      <output></output>
      <button class="impact-hit" type="button">${t("定位碰撞","Go to impact")}</button>
    </div>`;
  const find = s => host.querySelector(s);
  const slider = find("input");
  const play = find(".impact-play");
  const ctx = find("canvas").getContext("2d", {alpha:false});
  const sheets = new Map();
  let timer = 0, request = 0;

  function loadSheet(n) {
    if (!sheets.has(n)) {
      const img = new Image();
      img.src = url("impact-" + n, "webp");
      sheets.set(n, img);
      if (sheets.size > 4) sheets.delete(sheets.keys().next().value);
    }
    return sheets.get(n);
  }

  async function seek(i) {
    const current = ++request;
    const sheet = Math.floor(i / 3);
    const image = loadSheet(sheet);
    if (3 * (sheet + 1) <= last) loadSheet(sheet + 1);
    if (!image.naturalWidth) {
      try { await image.decode(); }
      catch {
        if (request === current) {
          stop();
          find("output").textContent = t("画面未加载","Frame unavailable");
          sheets.delete(sheet);
        }
        return;
      }
    }
    if (request !== current || !host.isConnected) return;
    ctx.drawImage(image, 0, i % 3 * 900, 1080, 900, 0, 0, 1080, 900);
    impactIndex = i;
    slider.value = i;
    const f = frames[i], px = x(f.ms);
    slider.setAttribute("aria-valuetext",time(i));
    find("output").textContent = time(i);
    find(".travel").textContent = f.drop.toFixed(1);
    find(".tension").textContent = f.force.toFixed(1);
    find(".cursor").setAttribute("d",`M${px} 16V162`);
    find("circle").setAttribute("cx",px);
    find("circle").setAttribute("cy",y(f.force));
    if (timer && i === last) stop();
  }
  function stop() {
    clearInterval(timer);
    timer = 0;
    play.innerHTML = icon("play");
    label(play,t("慢放","Slow playback"));
  }
  stopImpact = stop;
  play.onclick = () => {
    if (timer) return stop();
    pauseOthers("impact");
    if (impactIndex === last) {
      impactIndex = 0;
      seek(0);
    }
    play.innerHTML = '<svg viewBox="0 0 18 18" fill="currentColor"><path d="M4 2h3v14H4zm7 0h3v14h-3z"/></svg>';
    label(play,t("暂停","Pause"));
    timer = setInterval(() => {
      if (document.hidden || !host.isConnected) return stop();
      seek(Math.min(last, impactIndex + 1));
    },100);
  };
  slider.oninput = () => { stop(); seek(+slider.value); };
  find(".impact-hit").onclick = () => { stop(); seek(contact); };
  find(".impact-links button").onclick = () => csv("Drop-510_200",
    "time_s,hammer_travel_mm,cable_tension_N,hammer_carriage_contact",
    frames.map(f => [f.ms/1000, f.drop, f.force, Number(f.hit)]));
  seek(impactIndex);
  stop();
}
