function experiment(key, seconds) {
  const box = $("details");
  if (key === "curl") {
    box.innerHTML = `<div class="chart"><div id="values"></div><svg viewBox="0 0 760 258" id="bars"></svg><div class="control"><output id="step"></output><input type="range" min="1" max="100" id="steps" value="${seconds < 2 ? 100 : Math.min(100, 2 + Math.floor((seconds * 14 - 35) / 2))}"><button class="dl" id="armCsv">${icon("export")} CSV</button></div></div>`;
    function graph() {
      const i = +$("steps").value,
        row = data.arm[i - 1];
      $("values").textContent =
        t("2 号连续索", "Cable 2") +
        "　ΔL " +
        row[0].toFixed(3) +
        " m　 ·　" +
        row[1].toFixed(2) +
        " → " +
        row[28].toFixed(2) +
        " N";
      $("step").textContent = i + " / 100";
      $("bars").innerHTML =
        [0, 35, 70]
          .map(
            (n) =>
              `<path d="M46 ${224 - 2.84 * n}h710" stroke="#5a7389" stroke-dasharray="4 4"/><text x="4" y="${230 - 2.84 * n}">${n}</text>`,
          )
          .join("") +
        row
          .slice(1)
          .map(
            (v, j) =>
              `<rect x="${49 + 25 * j}" y="${224 - 2.84 * v}" width="20" height="${v * 2.84}" rx="2" fill="${j === 0 || j === 27 ? "#ff783a" : "#70b7da"}"><title>${j + 1} · ${v} N</title></rect>${j === 0 || (j + 1) % 4 === 0 ? `<text x="${59 + 25 * j}" text-anchor="middle" y="247">${j + 1}</text>` : ""}`,
          )
          .join("");
    }
    $("armCsv").onclick = () =>
      csv(
        "CGCS-arm",
        "Step,DeltaL_m," + Array.from({ length: 28 }, (_, i) => "T" + (i + 1) + "_N").join(","),
        data.arm.map((r, i) => [i + 1, ...r]),
      );
    label($("steps"), t("驱动步", "Drive step"));
    $("steps").oninput = graph;
    graph();
    return;
  }
  const roof = key === "umbrella",
    single = key === "raise",
    m = roof ? data.surface : data.grid;
  const angles = roof ? [0.32, 0.46] : single ? [0.12, -1.08] : [0.11, 0.06];
  let [yaw, tilt] = angles,
    hit = [],
    sel = new Set([10, 11, 12]),
    mode = single ? "initial" : "tune",
    index = 0;
  box.innerHTML = `<div class="experiment">
 <div class="scene"><canvas id="labCanvas" tabindex="0"></canvas><div id="labState" class="corner"></div><button id="labReset" class="reset">${icon("reset")}</button><div class="tips">${t("拖动旋转", "Drag to rotate")}${roof ? t(" · 点选膜面", " · Pick a face") : single ? t(" · 点选索段", " · Pick a cable") : ""}</div></div>
 <aside id="panel"></aside></div>`;
  const c = $("labCanvas"),
    g = c.getContext("2d"),
    panel = $("panel");
  label(c, roof ? title(key) : single ? t("点选网架索段", "Select cables") : t("对比网架形态", "Compare frame shapes"));
  label($("labReset"), t("重置视角", "Reset view"));
  function paint() {
    let W = c.clientWidth,
      H = c.clientHeight;
    if (!W || !H) return;
    c.width = Math.floor(W * 2);
    c.height = Math.floor(H * 2);
    g.setTransform(2, 0, 0, 2, 0, 0);
    const co = Math.cos(yaw),
      si = Math.sin(yaw),
      ct = Math.cos(tilt),
      st = Math.sin(tilt);
    const project = ([x, y, z]) => [
      x * co - y * si,
      -z * ct - (x * si + y * co) * st,
      z * st - (x * si + y * co) * ct,
    ];
    const map = (p) => Object.fromEntries(Object.entries(p).map(([i, v]) => [i, project(v)]));
    const base = map(m.p),
      pts = { ...base, ...(roof || !m[mode] ? {} : map(m[mode].p)) };
    let xyz = Object.values(base);
    if (!roof) xyz.push(...Object.values(map(m.tune.p)));
    const mins = [0, 1].map((j) => Math.min(...xyz.map((r) => r[j]))),
      maxs = [0, 1].map((j) => Math.max(...xyz.map((r) => r[j])));
    const zoom = Math.min((W * 0.87) / (maxs[0] - mins[0]), (H * 0.73) / (maxs[1] - mins[1]));
    for (let p of new Set([...Object.values(pts), ...xyz])) {
      p[0] = W / 2 + (p[0] - (mins[0] + maxs[0]) / 2) * zoom;
      p[1] = H * 0.5 + (p[1] - (mins[1] + maxs[1]) / 2) * zoom;
    }
    const line = (a, b, col, width = 1) => {
      g.lineWidth = width;
      g.beginPath();
      g.moveTo(a[0], a[1]);
      g.lineTo(b[0], b[1]);
      g.strokeStyle = col;
      g.stroke();
    };
    const dot = (a, r, col) => {
      g.beginPath();
      g.arc(a[0], a[1], r, 0, Math.PI * 2);
      g.fillStyle = col;
      g.fill();
    };
    g.lineJoin = g.lineCap = "round";
    hit = [];
    if (roof) {
      const fs = m.f
        .map(([id, a, b, d, s], i) => ({
          id,
          i,
          s,
          p: [pts[a], pts[b], pts[d]],
          z: pts[a][2] + pts[b][2] + pts[d][2],
        }))
        .sort((a, b) => a.z - b.z);
      for (let f of fs) {
        const [a, b, d] = f.p,
          shape = new Path2D();
        shape.moveTo(a[0], a[1]);
        shape.lineTo(b[0], b[1]);
        shape.lineTo(d[0], d[1]);
        shape.closePath();
        g.fillStyle = colorMap(f.s / 4);
        g.fill(shape);
        g.strokeStyle = "#0c4d5a88";
        g.lineWidth = 0.58;
        g.stroke(shape);
        hit.push([shape, f.i]);
      }
      let target = fs.find((f) => f.i === index);
      const path = hit.find((h) => h[1] === index)[0];
      g.fillStyle = "#ff8c43";
      g.fill(path);
      g.strokeStyle = "#fff";
      g.lineWidth = 1.6;
      g.stroke(path);
      let [x, y] = [0, 1].map((j) => target.p.reduce((n, p) => n + p[j], 0) / 3);
      dot([x, y], 3, "#fff");
      $("labState").textContent = t("仅膜面　σ = 2.000 MPa", "Fabric only　σ = 2.000 MPa");
      $("readout").textContent = "#" + target.id + "　" + target.s.toFixed(6) + " MPa";
      return;
    }
    for (const [a, b] of m.b) line(pts[a], pts[b], "#b6cbe244", 0.9);
    const e = Object.entries(m.e);
    if (!single && mode !== "initial") {
      g.setLineDash([5, 4]);
      for (const [id, [a, b]] of e) line(base[a], base[b], "#d6e4f9a6", 1.3);
      g.setLineDash([]);
    }
    for (const [id, [a, b]] of e) {
      const i = +id,
        on = sel.has(i),
        cable = i > 6;
      const col = cable
        ? single
          ? on
            ? mode === "plus"
              ? "#7dead1"
              : "#ffb35a"
            : "#63ccff"
          : "#ff964f"
        : "#fa6960";
      line(pts[a], pts[b], "#09131c", cable ? 4 : 6);
      line(pts[a], pts[b], col, cable ? (on ? 3.6 : 2.2) : 4.5);
      dot(pts[a], 3, "#f0f6fb");
      dot(pts[b], 3, "#f0f6fb");
      if (single && cable) hit.push([i, pts[a], pts[b]]);
    }
    if (single) {
      const compact = W < 500;
      for (const [i, a, b] of hit) {
        const x = (a[0] + b[0]) / 2,
          y = (a[1] + b[1]) / 2;
        let w = compact ? 9 : 12,
          h = compact ? 8 : 11;
        g.fillStyle = sel.has(i) ? "#ffbb68" : "#213e55";
        g.beginPath();
        g.roundRect(x - w, y - h, 2 * w, 2 * h, 4);
        g.fill();
        g.fillStyle = sel.has(i) ? "#172333" : "#def5ff";
        g.font = "bold " + (compact ? 10 : 13) + "px Consolas,monospace";
        g.textAlign = "center";
        g.fillText(i, x, y + (compact ? 3 : 4));
      }
      $("labState").textContent = t("选中 ", "Selected ") + sel.size + t(" / 17 段索", " / 17 cables");
    } else {
      $("labState").textContent =
        mode === "initial"
          ? t("基准形态", "Original geometry")
          : t("虚线为基准形态", "Dashed lines show the original shape");
    }
  }
  function controls() {
    if (roof) {
      panel.innerHTML = `<div class="eyebrow">${t("伞状膜 · 找形态", "Form-found membrane")}</div><h3>2.000 MPa</h3><div class="scale"></div><div class="marks"><span>0</span><span>2</span><span>4 MPa</span></div>
   <dl><dt>${t("膜单元", "Elements")}</dt><dd>1,674</dd><dt>${t("最小应力", "Minimum")}</dt><dd>2.000 MPa</dd><dt>${t("最大应力", "Maximum")}</dt><dd>2.000 MPa</dd><dt>${t("指定膜力", "Prescribed force")}</dt><dd>2 kN/m</dd><dt>${t("膜厚", "Thickness")}</dt><dd>1 mm</dd></dl><div id="readout"></div><a class="dl" href="${url("membrane", "csv")}" download="CGCS-membrane.csv">${icon("export")}${t("全部单元 CSV", "All elements CSV")}</a>`;
    } else if (single) {
      const picked = [...sel].sort((a, b) => a - b);
      panel.innerHTML = `<div class="eyebrow">${t("初始索力 · kN", "Initial tension · kN")}</div><h3>${t("选中索段 +10%", "Selected cables +10%")}</h3>
    <div class="forceList">${picked.length ? picked.map((i) => `<div><b>#${i}</b>${m.e[i][2].toFixed(2)} <strong>${mode === "plus" ? " → " + (m.e[i][2] * 1.1).toFixed(2) : ""}</strong></div>`).join("") : t("点选蓝色索段", "Select blue cables")}</div>
    <button class="orange" id="doRaise" ${!sel.size || mode === "plus" ? "disabled" : ""}>${mode === "plus" ? t("已提高 10%", "Increased by 10%") : t("把选中的索力提高 10%", "Increase by 10%")}</button>
    <div class="pairBtns"><button id="example">${t("重选 10–12", "Reset 10–12")}</button><button id="empty">${t("清空", "Clear")}</button></div>
    <small>${t("网页换算初始值。录像和工程对应 10–12 号索。", "Local arithmetic only. The recording and project use cables 10–12.")}</small>`;
      $("doRaise").onclick = () => {
        mode = "plus";
        controls();
        paint();
      };
      $("empty").onclick = () => {
        sel.clear();
        mode = "initial";
        controls();
        paint();
      };
      $("example").onclick = () => {
        sel = new Set([10, 11, 12]);
        mode = "initial";
        controls();
        paint();
      };
    } else {
      const option = mode === "initial" ? 0 : mode === "tune" ? 1 : 2;
      panel.innerHTML = `<div class="eyebrow">${t("最大位移 · 同一工况", "Peak displacement · Same loads")}</div>
    <h3>${["42.417", "32.043", "19.585"][option]} mm</h3>
    <div class="choices">${["initial", "tune", "both"].map((s, i) => `<button data-v="${s}" aria-pressed="${s === mode}">${t(["原始方案", "仅优化形态", "形态与预应力联合优化"][i], ["Baseline", "Shape only", "Shape and prestress"][i])}${s === mode ? icon("tick") : ""}</button>`).join("")}</div>
    <dl>${[184, 186, 188].map((n, i) => `<dt>${t(["左侧", "中部", "右侧"][i], ["Left", "Middle", "Right"][i])} Z</dt><dd>${(m[mode] || m).p[n][2].toFixed(3)} m</dd>`).join("")}</dl>
    <small>${t("自重 + 上弦 2 kN/m²", "Self-weight + 2 kN/m² on top")}</small>${link(["frame", "tune", "both"][option], t("当前方案", "Current project"))}`;
      panel.querySelectorAll("[data-v]").forEach(
        (b) =>
          (b.onclick = () => {
            mode = b.dataset.v;
            controls();
            paint();
          }),
      );
    }
  }
  let drag;
  c.onpointerdown = (e) => {
    drag = [e.clientX, e.clientY, yaw, tilt];
    c.setPointerCapture(e.pointerId);
  };
  c.onpointermove = (e) => {
    if (!drag) return;
    let dx = e.clientX - drag[0],
      dy = e.clientY - drag[1];
    if (Math.hypot(dx, dy) < 4) return;
    yaw = drag[2] + dx * 0.008;
    tilt = clamp(-1.48, drag[3] + dy * 0.007, 1.53);
    paint();
  };
  c.onpointerup = (e) => {
    if (!drag) return;
    const moved = Math.hypot(e.clientX - drag[0], e.clientY - drag[1]);
    drag = null;
    if (moved >= 5) return;
    const r = c.getBoundingClientRect(),
      x = e.clientX - r.left,
      y = e.clientY - r.top;
    if (roof) {
      let h = hit
        .slice()
        .reverse()
        .find(([p]) => g.isPointInPath(p, x * 2, y * 2));
      if (h) {
        index = h[1];
        paint();
      }
    } else if (single) {
      let nearest,
        dist = 16,
        tagDist = 14,
        tag;
      for (let [i, [a, b], [s, u]] of hit) {
        let dx = s - a,
          dy = u - b,
          L = dx * dx + dy * dy,
          f = clamp(0, ((x - a) * dx + (y - b) * dy) / (L || 1), 1);
        const d = Math.hypot(x - a - f * dx, y - b - f * dy);
        const td = Math.hypot(x - (s + a) / 2, y - (u + b) / 2);
        if (td < tagDist) {
          tagDist = td;
          tag = i;
        }
        if (d < dist) {
          dist = d;
          nearest = i;
        }
      }
      if (tag) nearest = tag;
      if (nearest) {
        sel.has(nearest) ? sel.delete(nearest) : sel.add(nearest);
        mode = "initial";
        controls();
        paint();
      }
    }
  };
  c.onlostpointercapture = () => (drag = null);
  c.onkeydown = (e) => {
    if (e.key === "ArrowRight" || e.key === "ArrowLeft") {
      yaw += e.key === "ArrowRight" ? 0.18 : -0.18;
      paint();
    }
  };
  $("labReset").onclick = () => {
    [yaw, tilt] = angles;
    paint();
  };
  controls();
  paint();
  const obs = new ResizeObserver(() => paint());
  obs.observe(c);
  cleanup = () => obs.disconnect();
}
