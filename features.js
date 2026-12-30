const inlinePlayers = new Map();
const playbackTime = new Map();
const labChoices = {
  curl: [["curl", "查看分段索力", "Segment forces"]],
  umbrella: [["umbrella", "检查膜面应力", "Inspect stress"]],
  frameAI: [
    ["raise", "点选索段", "Pick cables"],
    ["tune", "对比形态", "Compare shapes"],
  ],
};
function labButtons(k) {
  return labChoices[k] || [];
}
function noteFor(k) {
  if (["frameAI","hall","park"].includes(k))
    return t("脚本对话 · CGCS 实算", "Scripted dialogue · CGCS results");
  if (k === "art") return t("限时搜索 · 未证明全局最优", "Time-limited search · Global optimum unproven");
  if (k === "umbrella") return t("指定膜力 2 kN/m · 膜厚 1 mm", "Prescribed 2 kN/m · 1 mm fabric");
  if (k === "findforce") return t("1 个自应力模态 · 归一化索力比 1 ∶ 0.317716", "1 self-stress mode · Normalized forces 1 ∶ 0.317716");
  if (k === "drop") return t("CGCS 动力时程 · 位移云图", "CGCS time history · Displacement contours");
  return "";
}
function downloadProjects(k) {
  if (k === "frameAI")
    return (
      link("raise10", t("调索工程", "Tension project")) + link("tune", t("形态优化工程", "Shape project"))
    );
  if (k === "findforce") return link("findforce",t("下载带模态的工程","Project with mode"));
  if (k === "hall") return link("hall",t("结构与自重结果","Structural results")) + link("hallScene",t("花汀庭园","Hua Ting garden"));
  return projectKeys[k] ? link(projectKeys[k], t("工程", "Project")) : "";
}
function putTracks(v, k) {
  for (const lang of en ? ["en", "zh"] : ["zh", "en"]) {
    const path = url(k, lang + ".vtt");
    if (!path) continue;
    const tr = document.createElement("track");
    tr.kind = "subtitles";
    tr.label = lang === "zh" ? "中文" : "English";
    tr.srclang = lang;
    tr.src = path;
    tr.default = lang === (en ? "en" : "zh");
    v.append(tr);
  }
}
function pauseOthers(except) {
  if (except !== "impact") stopImpact();
  for (const [k, v] of inlinePlayers) {
    if (v === except) continue;
    v.pause();
    if (v.readyState) playbackTime.set(k, v.ended ? 0 : v.currentTime);
  }
}
function clearFeatures() {
  pauseOthers();
  for (const v of inlinePlayers.values()) {
    v.removeAttribute("src");
    v.load();
  }
  inlinePlayers.clear();
}
function videoRow(k) {
  const actions = labButtons(k)
    .map(([id, z, e]) => `<button data-tool="${id}">${t(z, e)}${icon("arrow")}</button>`)
    .join("");
  return `<article class="feature" data-id="${k}" id="case-${k}">
  <div class="filmTitle"><div class="heading"><h3>${title(k)}</h3><span>${tag(k)}</span></div><button data-pick="${k}">${icon("save")}</button></div>
  <div class="theater">
   <button class="start" aria-label="${t("播放", "Play")} · ${title(k)}"><img loading="${k === "curl" ? "eager" : "lazy"}" src="${url(k, "jpg")}" alt="">
    <span class="roundPlay">${icon("play")}</span><time>${badge(k)}</time>
   </button>
  </div>
  <div class="rowLinks">${["frameAI","hall","drop"].includes(k) ? `<small>${noteFor(k)}</small>` : ""}
    <div class="shortcuts">${actions}<button class="wideOpen" data-case="${k}" title="${t("放大播放与下载", "Larger player & downloads")}" aria-label="${t("放大播放与下载", "Larger player & downloads")}">${icon("expand")}<span>${t("放大", "Expand")}</span></button></div>
  </div>
 </article>`;
}
function activateFeatures() {
  document.querySelectorAll(".feature").forEach((row) => {
    const k = row.dataset.id,
      box = row.querySelector(".theater"),
      startButton = box.querySelector(".start");
    function start(s) {
      let v = inlinePlayers.get(k);
      pauseOthers(v);
      if (!v) {
        v = document.createElement("video");
        v.controls = true;
        v.playsInline = true;
        v.muted = true;
        v.poster = url(k, "jpg");
        v.src = url(k, "mp4");
        label(v, title(k));
        putTracks(v, k);
        inlinePlayers.set(k, v);
        box.append(v);
        startButton.hidden = true;
        v.onplay = () => pauseOthers(v);
        v.onended = () => {
          playbackTime.delete(k);
        };
      }
      if (s !== undefined) v.currentTime = s;
      v.play().catch(() => {});
    }
    startButton.onclick = () => start(playbackTime.get(k) || 0);
    row.querySelectorAll("[data-tool]").forEach((b) => (b.onclick = () => openItem(k, b.dataset.tool)));
  });
}
function setupTools(k, v, initialLab) {
  const tabs = $("tabs"),
    options = labButtons(k);
  const tools = options
    .map(([id, z, e]) => `<button class="orange" data-lab="${id}">${t(z, e)}${icon("arrow")}</button>`)
    .join("");
  const trail = ["hall", "park"].includes(k)
    ? `<a class="dl" download="CGCS-${k}-tools.csv" href="${url(k + "-tools","csv")}">${icon("export")}${t("工具记录", "Tool log")}</a>` : "";
  tabs.innerHTML = `<small>${noteFor(k)}</small>${downloadProjects(k)}${trail}<a class="dl" download="CGCS-${k}.mp4" href="${url(k, "mp4")}">${icon("export")}MP4</a>${tools}`;
  let shown = "";
  function toggle(id) {
    cleanup();
    cleanup = () => {};
    $("details").replaceChildren();
    const now = shown === id ? "" : id;
    $("render").hidden = !!now;
    $("details").hidden = !now;
    for (const [key, z, e] of options) {
      const button = tabs.querySelector('[data-lab="' + key + '"]');
      button.innerHTML =
        now === key ? icon("play") + t("回到视频", "Back to video") : t(z, e) + icon("arrow");
      button.setAttribute("aria-pressed", String(now === key));
    }
    if (now) {
      v.pause();
      experiment(now, v.currentTime);
    } else v.play().catch(() => {});
    shown = now;
    $("modal").scrollTop = 0;
  }
  tabs.querySelectorAll("[data-lab]").forEach((b) => (b.onclick = () => toggle(b.dataset.lab)));
  if (initialLab) toggle(initialLab);
}
