const $ = (id) => document.getElementById(id);
let en = new URLSearchParams(location.search).get("lang") === "en",
  filter = "all",
  active = null,
  cleanup = () => {};
const t = (zh, eng) => (en ? eng : zh),
  title = (k) => names[k][2 + Number(en)],
  tag = (k) => names[k][+en];
const ico = {
  play: "M7 4l13 8-13 8Z",
  arrow: "M5 19 19 5M5 5h14v14",
  left: "m15 5-7 7 7 7",
  right: "m9 5 7 7-7 7",
  down: "M12 4v15m-7-7 7 7 7-7",
  up: "M12 20V5m-7 7 7-7 7 7",
  expand: "M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5",
  close: "m5 5 14 14M19 5 5 19",
  menu: "M3 6h18M3 12h18M3 18h18",
  save: "M6 4a1 1 0 0 1 1-1h10a1 1 0 0 1 1 1v17l-6-4-6 4Z",
  export: "M12 3v12m-5-5 5 5 5-5M4 16v5h16v-5",
  cube: "M2 7 12 2l10 5v10l-10 5-10-5ZM2 7l10 5 10-5M12 12v10",
  world: "M22 12a10 10 0 1 1-20 0 10 10 0 0 1 20 0ZM2 12h20M12 2q-9 10 0 20 9-10 0-20",
  reset: "M4 10A8.4 8.4 0 1 1 6 18M4 4v6h6",
  still: "M3 4h18v16H3ZM3 17l6-6 5 5 3-3 4 4M16 8h.1",
  tick: "M4 13l6 5L20 6",
};
const icon = (id) =>
  `<svg aria-hidden="true" viewBox="0 0 24 24" fill="${id === "play" ? "currentColor" : "none"}" stroke="currentColor" stroke-width="1.7" stroke-linejoin="round" stroke-linecap="round"><path d="${ico[id]}"/></svg>`;
const clock = (n) => Math.floor(n / 60) + ":" + String(Math.floor(n % 60)).padStart(2, "0");
const media = (k) => assets[k],
  type = (k) => (data.sec[k] ? "film" : rawModels[k] ? "model" : "image");
const url = (k, ext) => media(k + "." + ext);
let picked = new Set();
try {
  picked = new Set(
    JSON.parse(localStorage.getItem("cgcs-v9-selection") || "[]")
      .map((k) => k === "toll" ? "m30" : k) // Keep bookmarks for the canopy's 3D model.
      .filter((k) => allKeys.includes(k)),
  );
} catch {}
function label(el, s) {
  el.setAttribute("aria-label", s);
  el.title = s;
}
function action(id, i, s) {
  $(id).innerHTML = icon(i);
  label($(id), s);
}
function link(k, s) {
  return `<a class="dl" download="CGCS-${k}.cgcs" href="${url(k, "cgcs")}">${icon("export")}${s}</a>`;
}
function file(filename, txt, mime = "text/plain") {
  const a = document.createElement("a"),
    u = URL.createObjectURL(new Blob(["\uFEFF" + txt], { type: mime + ";charset=utf-8" }));
  a.download = filename;
  a.href = u;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(u), 3000);
}
function csv(filename, head, rows) {
  file(filename + ".csv", head + "\r\n" + rows.map((r) => r.join(",")).join("\r\n"), "text/csv");
}
const heroIds = ["m40", "m25", "m30", "m38"];
let heroIndex = 0,
  hero = { key: "m40", angle: [...viewAngles.m40] };
function renderHero(fast = false) {
  draw($("shell"), hero.key, { angle: hero.angle, grid: true, fast, width: 0.94, height: 0.78, cy: 0.444 });
}
function changeHero(n) {
  heroIndex = (heroIndex + heroIds.length + n) % heroIds.length;
  hero.key = heroIds[heroIndex];
  hero.angle = [...viewAngles[hero.key]];
  $("heroOpen").innerHTML = `<i>0${heroIndex + 1}</i>　${title(hero.key)}`;
  label($("shell"), t("拖动旋转 · ", "Drag to rotate · ") + title(hero.key));
  renderHero();
}
function badge(k) {
  return type(k) === "film"
    ? clock(Math.round(data.sec[k]))
    : type(k) === "image"
      ? t("图", "Image")
      : "3D";
}
function card(k) {
  const kind = type(k),
    titleText = title(k),
    marked = picked.has(k);
  const cover = kind === "model"
        ? `<canvas data-m="${k}"></canvas>`
        : `<img loading="lazy" alt="" src="${url(k, kind === "film" ? "jpg" : "png")}">`;
  return `<article class="tile ${kind}" data-id="${k}">
 <button class="open" data-case="${k}" aria-label="${titleText}">
 <span class="cover">${cover}<span class="play">${icon(kind === "film" ? "play" : kind === "model" ? "cube" : "expand")}</span><span class="duration">${badge(k)}</span></span>
 <span class="cap">${titleText}${icon("arrow")}</span></button>
 <button class="pick" data-pick="${k}" aria-pressed="${marked}">${icon("save")}</button></article>`;
}
function markSelection() {
  $("saved").innerHTML = icon("save") + `<span>${t("已选", "Saved")}</span> ${picked.size}`;
  document.querySelectorAll("[data-pick]").forEach((b) => {
    const yes = picked.has(b.dataset.pick);
    b.setAttribute("aria-pressed", yes);
    label(b, (yes ? t("取消选择 · ", "Remove · ") : t("加入备选 · ", "Save · ")) + title(b.dataset.pick));
  });
}
function save(k) {
  if (picked.has(k)) picked.delete(k);
  else picked.add(k);
  try {
    localStorage.setItem("cgcs-v9-selection", JSON.stringify([...picked]));
  } catch {}
  if (filter === "saved") gallery();
  markSelection();
}
function gallery() {
  const keys =
    filter === "saved"
      ? allKeys.filter((k) => picked.has(k))
      : filter === "all"
        ? more
        : more.filter((k) => type(k) === filter);
  $("more").innerHTML = t("更多算例", "More examples") + `<small>${more.length}</small>`;
  $("filters").innerHTML = [
    ["all", "全部", "All"],
    ["film", "视频", "Videos"],
    ["model", "三维模型", "3D models"],
    ["image", "图片", "Images"],
    ["saved", "已选", "Saved"],
  ]
    .map(([k, z, e]) => `<button data-filter="${k}" aria-pressed="${filter === k}">${t(z, e)}</button>`)
    .join("");
  $("cases").innerHTML = keys.map((k) => card(k)).join("");
  $("pickBar").innerHTML =
    filter === "saved"
      ? picked.size
        ? `<button id="listSave" class="dl">${icon("export")}${t("导出已选清单", "Export shortlist")} · ${picked.size}</button>`
        : t("点击卡片右上角的书签即可加入备选。", "Use the bookmark on a card to save it here.")
      : "";
  if ($("listSave"))
    $("listSave").onclick = () =>
      file(
        "CGCS-shortlist.txt",
        allKeys
          .filter((k) => picked.has(k))
          .map((k) => names[k][2] + "  /  " + names[k][3] + "  [" + k + "]")
          .join("\r\n"),
      );
  thumbs();
  markSelection();
}
function thumbs() {
  document.querySelectorAll("[data-m]").forEach((c) =>
    draw(c, c.dataset.m, {
      mini: true,
      cy: 0.48,
      width: 0.87,
      height: 0.78,
      angle: viewAngles[c.dataset.m],
    }),
  );
}
function showSaved() {
  filter = "saved";
  gallery();
  $("gallery").scrollIntoView({ behavior: "instant" });
}
function renderUpdates() {
  const root = "https://github.com/zjuxueyu/CGCS-Community";
  const version = $("updateVersion").textContent;
  const currentGuide = root + "/blob/" + version + "/docs/";
  const guide = root + "/blob/v0.12.0/docs/";
  const downloads = root + "/releases/download/" + version + "/";
  const changes = [
    [currentGuide + "UPDATES.md", "版本更新", "Software updates",
     "从 v0.12.1 起，可在软件内检查新版本。若有匹配的增量包，只需下载新增和变更的文件。旧版及个人工程保留。",
     "Starting with v0.12.1, check for releases in CGCS. A matching incremental package downloads only new and changed files. The old version and personal projects stay in place."],
    [currentGuide + "SLIDING_CABLES.md", "连续索驱动", "Cable drives",
     "在驱动时程中点选或框选索段。启用索摩擦后，可在所选段施加收放量，并查看各段张力和导向点滑移。",
     "Select cable segments in the drive timeline. With cable friction enabled, reel in or pay out at the selected segments and inspect segment tensions and slip at the guides."],
    [currentGuide + "SEALED_GAS.md", "充气结构模态分析", "Inflated structures",
     "在充气平衡态下计算频率和振型时，计入压力随构形变化的影响。定量气室还计入气体压缩刚度。",
     "Modal analysis at the inflated equilibrium accounts for changes in pressure loading as the surface deforms. Sealed chambers also include gas compression stiffness."]
  ];
  const membrane = [
    [guide + "MEMBRANE_CUTTING.md", "膜结构裁剪", "Membrane patterning",
     "沿索、梁与膜网格的共边生成裁剪线，可逐条删除或手动补线。划分并展平后，核对相邻裁片的共缝长度，导出 DXF 下料图。",
     "Generate cut lines along mesh edges shared with cables and beams. Remove or add lines, flatten the panels, compare shared seam lengths and export DXF cutting drawings."],
    [guide + "MEMBRANE_CUTTING.md", "裁剪后反算", "Equilibrium check",
     "选择「回代与平衡校核」，在相同荷载下分别求解原设计模型与裁片回代模型。查看膜面偏差云图，对比膜力、索力和支座反力，确认后再应用结果。",
     "Solve the design and the model reconstructed from the flat panels under the same loads. Inspect the shape deviation map and compare membrane forces, cable tensions and support reactions before applying the result."]
  ];
  const previous = [
    ["#impact", "接触与碰撞", "Contact and collisions",
     "可点选接触面或自动检测刚体碰撞。在双稳态落锤算例中，同步查看滑座运动和张紧索的索力变化。",
     "Select contact surfaces or detect rigid-body collisions automatically. Follow the carriage motion and cable tension in the bistable drop test."],
    [guide + "SLIDING_CABLES.md", "索、弹簧与阻尼器", "Cables, springs and dampers",
     "连续索可绕有限半径滑轮滑移。模型中可加入拉簧、压簧、双向弹簧和阻尼器。",
     "Model sliding cables over finite-radius pulleys and add tension, compression or two-way springs and dampers."],
    [guide + "ROBOTICS.md", "关节与索驱动", "Joint and cable drives",
     "按 Ctrl+Alt+R 打开刚柔四足算例，对比理想位置驱动与有限输出电机。工具箱新增后空翻和索驱动跳跃优化。",
     "Press Ctrl+Alt+R to compare prescribed motion and motor limits on a flexible quadruped. Try the backflip and cable-driven jump examples."],
    [guide + "VIEWPORT_RENDERING.md", "建模与回放", "Modeling and playback",
     "选中刚体即可编辑外观。动力回放可同步显示响应曲线，拖动时间轴查看碰撞前后的变化。",
     "Edit appearance on a selected body. Scrub the timeline to follow motion and response curves together."],
    [guide + "REDUNDANT_CONSTRAINTS.md", "约束反力", "Constraint reactions",
     "改进了冗余约束下的平衡、冲击与稳定性分析，保留原模型中的关节和支座编号。",
     "Improved reaction calculations with redundant constraints in equilibrium, impact and stability analyses."]
  ];
  $("updateTitle").textContent = t("更新记录", "What’s new");
  $("updateArrow").innerHTML = icon("down");
  const rows = entries => entries.map(([href,zh,eng,a,b]) =>
    `<div><a href="${href}">${t(zh,eng)}${icon(href.startsWith("#") ? "down" : "arrow")}</a><p>${t(a,b)}</p></div>`).join("");
  $("updateList").innerHTML = rows(changes) +
    `<div class="updateFiles"><a href="${downloads}CGCS-Update-0.12.0-to-0.12.1.exe">${icon("export")}${t("v0.12.0 → v0.12.1 增量包", "v0.12.0 → v0.12.1 incremental update")}</a>` +
    `<a href="${downloads}CGCS-Source.zip">${icon("export")}${t("下载源码", "Source ZIP")}</a><a href="${downloads}SHA256SUMS.txt">SHA-256</a><a href="${root}/releases">${t("历史版本", "All versions")}${icon("arrow")}</a></div>` +
    '<h3 class="releaseVersion">v0.12.0</h3>' + rows(membrane) +
    '<h3 class="releaseVersion">v0.11.0</h3>' + rows(previous);
}
function revealUpdates() {
  $("updates").open = true;
}
$("nav").addEventListener("click", e => {
  if (e.target.closest('a[href="#updates"]')) revealUpdates();
});
window.addEventListener("hashchange", () => {
  if (location.hash === "#updates") revealUpdates();
});
if (location.hash === "#updates") revealUpdates();
const introZh = $("intro").innerHTML;
const scopeZh = $("scope").innerHTML;
function view() {
  clearFeatures();
  document.documentElement.lang = t("zh-CN", "en");
  document.title = "CGCS · " + t("非线性分析与优化", "Nonlinear analysis & optimization");
  $("nav").innerHTML =
    groups.map((g) => `<a href="#${g[0]}">${g[3 + Number(en)]}</a>`).join("") +
    `<a href="#gallery">${t("更多算例", "Examples")}</a><a href="#updates">${t("更新记录", "Updates")}</a>`;
  $("lang").innerHTML = icon("world") + t("EN", "中文");
  label($("lang"), t("Switch to English", "切换到中文"));
  action("menu", "menu", t("菜单", "Menu"));
  $("getApp").textContent = t("下载 Windows 版","Download for Windows");
  $("portable").textContent = t("免安装版", "Portable ZIP");
  $("firstRun").textContent = t("算例包", "Examples");
  renderUpdates();
  $("projectsZip").innerHTML = icon("export") + t("下载全部 12 个演示工程", "Download all 12 demo projects");
  $("intro").innerHTML = t(introZh, "Nonlinear analysis<br>&amp; optimization<em>.</em>");
  $("scope").innerHTML = t(scopeZh, "Model structures, machines and robots with cables (including continuous cables), bars, beams, membranes and rigid bodies. Run nonlinear static and dynamic analyses and optimize the design.");
  document.querySelector('meta[name="description"]').content = $("scope").textContent;
  action("prev", "left", t("上一个", "Previous"));
  action("next", "right", t("下一个", "Next"));
  action("max", "expand", t("查看三维模型", "View 3D model"));
  action("close", "close", t("关闭", "Close"));
  $("high").innerHTML = groups
    .map(
      (g) =>
        `<section id="${g[0]}" class="theme"><h2>${g[1 + Number(en)]}</h2><div class="pair">${g[5].map(videoRow).join("")}</div></section>`,
    )
    .join("");
  $("top").innerHTML = t("回到顶部", "Back to top") + icon("up");
  const pair = document.querySelector("#coupled .pair");
  pair.insertAdjacentHTML("beforeend", '<article id="impact"></article>');
  initImpact($("impact"));
  activateFeatures();
  changeHero(0);
  gallery();
}
function showModel(k) {
  const m = shape(k),
    s = { key: k, angle: [...viewAngles[k]], factor: 0, heat: false };
  $("render").innerHTML =
    `<div class="scene"><canvas id="model" tabindex="0"></canvas><div class="corner">${m.p.length.toLocaleString("en-US")} ${t("节点", "nodes")}</div><button class="reset" id="homeCam">${icon("reset")}</button></div>
 <div class="control"><button id="color" class="chip"></button><label for="amp">${t("变形倍率", "Scale")}</label><input id="amp" type="range" min="0" value="0" max="${Math.min(5000, Math.max(1, Math.round((m.size * 80) / m.u)))}"><output id="factor">0×</output><button class="dl" id="nodes">${icon("export")}CSV</button></div>`;
  const c = $("model");
  label(c, title(k));
  label($("homeCam"), t("复位", "Reset"));
  function render(fast = false) {
    draw(c, k, { ...s, fast, grid: !s.heat, lock: true, width: 0.84, height: 0.67 });
    $("color").textContent = s.heat ? t("显示原色", "Geometry") : t("位移云图", "Displacement");
    $("factor").textContent = s.factor + "×";
  }
  orbit(c, s, render);
  render();
  $("amp").oninput = (e) => {
    s.factor = Number(e.target.value);
    s.heat = true;
    render();
  };
  $("color").onclick = () => {
    s.heat = !s.heat;
    render();
  };
  $("homeCam").onclick = () => {
    s.angle = [...viewAngles[k]];
    render();
  };
  $("nodes").onclick = () =>
    csv(
      "CGCS-" + k,
      "Node,Ux_mm,Uy_mm,Uz_mm,Unorm_mm",
      m.ids.map((id, i) => [id, ...m.d[i].map((v) => (1000 * v).toFixed(5)), m.values[i].toFixed(5)]),
    );
  let obs = new ResizeObserver(() => render());
  obs.observe(c);
  cleanup = () => obs.disconnect();
}
function openItem(k, initialLab = "") {
  pauseOthers();
  $("star").hidden = !allKeys.includes(k);
  active = k;
  $("modalTitle").innerHTML = `<span>${tag(k)}</span>${title(k)}`;
  $("star").dataset.pick = k;
  $("star").innerHTML = icon("save");
  $("content").innerHTML = '<div id="render"></div><div id="tabs"></div><div id="details"></div>';
  $("modal").showModal();
  $("modal").scrollTop = 0;
  markSelection();
  if (type(k) === "model") showModel(k);
  else if (type(k) === "image")
    $("render").innerHTML = `<img class="bigStill" alt="${title(k)}" src="${url(k, "png")}">`;
  else showClip(k, initialLab);
}
function showClip(k, initialLab = "") {
  let v = document.createElement("video");
  v.id = "movie";
  v.controls = true;
  v.playsInline = true;
  v.poster = url(k, "jpg");
  v.src = url(k, "mp4");
  putTracks(v, k);
  if (playbackTime.has(k)) v.currentTime = playbackTime.get(k);
  const play = () => v.play().catch(() => {});
  $("render").append(v);
  setupTools(k, v, initialLab);
  if (!initialLab) play();
}
$("modal").addEventListener("close", () => {
  cleanup();
  cleanup = () => {};
  const v = $("movie");
  if (v) {
    v.pause();
    if (v.readyState) {
      let when = v.ended ? 0 : v.currentTime;
      playbackTime.set(active, when);
      const inline = inlinePlayers.get(active);
      if (inline) inline.currentTime = when;
    }
    v.removeAttribute("src");
    v.load();
  }
  $("content").replaceChildren();
  active = null;
});
$("modal").onclick = (e) => {
  if (e.target === $("modal")) {
    let r = e.target.getBoundingClientRect();
    if (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom)
      e.target.close();
  }
};
$("close").onclick = () => $("modal").close();
$("lang").onclick = () => {
  let a = [...document.querySelectorAll("#updates,.theme,#impact,#gallery")].findLast(
      (e) => e.getBoundingClientRect().top < innerHeight * 0.35,
    ),
    y = a?.getBoundingClientRect().top;
  en = !en;
  view();
  const u = new URL(location.href);
  u.searchParams.set("lang", en ? "en" : "zh");
  try {
    history.replaceState(null, "", u);
  } catch {}
  if (a) window.scrollBy({ top: $(a.id).getBoundingClientRect().top - y, behavior: "instant" });
};
$("menu").onclick = () => {
  $("menu").setAttribute("aria-expanded", $("nav").classList.toggle("show"));
};
$("saved").onclick = showSaved;
$("heroOpen").onclick = $("max").onclick = () => openItem(hero.key);
$("prev").onclick = () => changeHero(-1);
$("next").onclick = () => changeHero(1);
document.addEventListener("click", (e) => {
  if (!e.target.closest("#menu")) {
    $("nav").classList.remove("show");
    $("menu").setAttribute("aria-expanded", false);
  }
  const b = e.target.closest("[data-case],[data-filter],[data-pick]");
  if (!b) return;
  if (b.dataset.case) openItem(b.dataset.case);
  if (b.dataset.pick) save(b.dataset.pick);
  if (b.dataset.filter) {
    filter = b.dataset.filter;
    gallery();
  }
});
view();
orbit($("shell"), hero, renderHero);
let delayed;
window.addEventListener("resize", () => {
  clearTimeout(delayed);
  delayed = setTimeout(() => {
    renderHero();
    thumbs();
  }, 90);
});
if (location.hash)
  requestAnimationFrame(() => $(location.hash.slice(1))?.scrollIntoView({ behavior: "instant" }));
