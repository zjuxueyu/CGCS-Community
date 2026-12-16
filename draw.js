const shapes = {};
const viewAngles = {
  m40: [0.245, 0.385],
  m25: [0.48, 0.33],
  m30: [0.4, 0.32],
  m31: [0.62, 0.58],
  m38: [1.16, 0.41],
};
const mix = (a, b, t) => a + (b - a) * t;
const clamp = (a, x, b) => Math.max(a, Math.min(b, x));
function shape(key) {
  if (shapes[key]) return shapes[key];
  const m = rawModels[key],
    p = m.p.map((v) => v.map((k) => k / 1e5)),
    d = m.d.map((v) => v.map((k) => k / 1e8));
  const lo = [0, 1, 2].map((i) => Math.min(...p.map((r) => r[i]))),
    hi = [0, 1, 2].map((i) => Math.max(...p.map((r) => r[i])));
  const size = Math.max(...hi.map((k, i) => k - lo[i])),
    u = d.map((x) => Math.hypot(...x) * 1000);
  const points = p.map((r) => r.map((v, i) => (v - (hi[i] + lo[i]) / 2) / size));
  const cables = new Set(m.c.flat()),
    posts = new Set([...m.s.flat(), ...(key === "m25" ? m.b.flat() : [])]);
  const outer = points
    .map((r, i) => (r[2] < (lo[2] - hi[2]) / 2 / size + 0.001 ? i : -1))
    .filter((i) => i >= 0);
  return (shapes[key] = {
    ...m,
    points,
    d,
    size,
    values: u,
    peak: u.indexOf(Math.max(...u)),
    cables,
    posts,
    outer,
  });
}
function colorMap(f) {
  const ramp = [
    [45, 112, 225],
    [29, 177, 209],
    [76, 205, 172],
    [240, 205, 90],
    [251, 123, 48],
    [234, 66, 37],
  ];
  const x = clamp(0, f, 1) * 5,
    i = Math.min(4, Math.floor(x));
  return "rgb(" + ramp[i].map((v, k) => Math.round(mix(v, ramp[i + 1][k], x - i))).join(",") + ")";
}
function draw(canvas, key, v = {}) {
  const m = shape(key),
    [yaw, tilt] = v.angle || viewAngles[key],
    light = v.light,
    mini = v.mini,
    heat = v.heat;
  const box = canvas.getBoundingClientRect(),
    w = box.width,
    h = box.height;
  if (!w || !h) return;
  const pixel = v.fast ? Math.min(1.6, devicePixelRatio) : Math.min(3, Math.max(2, devicePixelRatio));
  if (canvas.width !== Math.round(w * pixel) || canvas.height !== Math.round(h * pixel)) {
    canvas.width = Math.round(w * pixel);
    canvas.height = Math.round(h * pixel);
  }
  const g = canvas.getContext("2d");
  g.setTransform(canvas.width / w, 0, 0, canvas.height / h, 0, 0);
  g.clearRect(0, 0, w, h);
  const co = Math.cos(yaw),
    si = Math.sin(yaw),
    ct = Math.cos(tilt),
    st = Math.sin(tilt);
  const project = (x, y, z) => [
    x * co - y * si,
    (x * si + y * co) * st - z * ct,
    (x * si + y * co) * ct + z * st,
  ];
  const p = m.points.map(([x, y, z], i) => {
    let d = m.d[i],
      f = (v.factor || 0) / m.size;
    return project(x + d[0] * f, y + d[1] * f, z + d[2] * f);
  });
  const bounds = v.lock ? m.points.map((r) => project(...r)) : p;
  const min = [0, 1, 2].map((i) => Math.min(...bounds.map((r) => r[i]))),
    max = [0, 1, 2].map((i) => Math.max(...bounds.map((r) => r[i])));
  const scale =
    Math.min((w * (v.width || 0.91)) / (max[0] - min[0]), (h * (v.height || 0.84)) / (max[1] - min[1])) *
    (v.zoom || 1);
  const cx = w * (v.cx || 0.5) - (scale * (min[0] + max[0])) / 2,
    cy = h * (v.cy || 0.5) - (scale * (min[1] + max[1])) / 2;
  p.forEach((r) => {
    r[0] = cx + r[0] * scale;
    r[1] = cy + r[1] * scale;
    r[2] = clamp(0, (r[2] - min[2]) / (max[2] - min[2]), 1);
  });
  const s = clamp(0.56, w / 810, 1.72),
    orange = light ? "#ef551d" : "#ff7439",
    bright = light ? "#e64d17" : "#ffa16b";
  const stroke = (a, b, col, lw) => {
    g.strokeStyle = col;
    g.lineWidth = lw;
    g.beginPath();
    g.moveTo(a[0], a[1]);
    g.lineTo(b[0], b[1]);
    g.stroke();
  };
  const dot = (a, r, c) => {
    g.fillStyle = c;
    g.beginPath();
    g.arc(a[0], a[1], r, 0, Math.PI * 2);
    g.fill();
  };
  if (v.grid) {
    g.save();
    const z = Math.min(...m.points.map((r) => r[2])) - 0.025;
    const plane = (x, y) => {
      let [a, b] = project(x, y, z);
      return [cx + a * scale, cy + b * scale];
    };
    let anchor = plane(0, 0);
    g.translate(anchor[0], anchor[1]);
    g.scale(1, Math.max(0.21, Math.abs(st)));
    let shade = g.createRadialGradient(0, 0, 0, 0, 0, scale * 0.86);
    shade.addColorStop(0, "rgba(0,5,10,.67)");
    shade.addColorStop(0.55, "rgba(0,5,10,.32)");
    shade.addColorStop(1, "rgba(0,5,10,0)");
    g.fillStyle = shade;
    g.fillRect(-scale, -scale, 2 * scale, scale * 2);
    g.restore();
    g.save();
    const lineGrad = g.createRadialGradient(
      anchor[0],
      anchor[1],
      scale * 0.12,
      anchor[0],
      anchor[1],
      scale * 0.61,
    );
    lineGrad.addColorStop(0, "rgba(145,179,209,.24)");
    lineGrad.addColorStop(0.62, "rgba(145,179,209,.14)");
    lineGrad.addColorStop(1, "rgba(145,179,209,0)");
    for (let n = -20; n <= 20; ++n) {
      let k = n / 16;
      stroke(plane(k, -1.6), plane(k, 1.6), lineGrad, n % 4 ? 0.65 : 1);
      stroke(plane(-1.6, k), plane(1.6, k), lineGrad, n % 4 ? 0.65 : 1);
    }
    if (key === "m40") {
      for (let rad of [0.536, 0.553]) {
        g.setLineDash(rad > 0.54 ? [2, 6] : []);
        g.beginPath();
        for (let i = 0; i <= 180; i++) {
          let angle = (i * Math.PI) / 90;
          g.lineTo(...plane(Math.cos(angle) * rad, Math.sin(angle) * rad));
        }
        g.lineWidth = 0.8;
        g.strokeStyle = "rgba(174,202,222,.34)";
        g.stroke();
      }
      g.setLineDash([]);
      for (let i = 0; i < 96; i++) {
        let a = (i * Math.PI) / 48;
        stroke(
          plane(Math.cos(a) * 0.537, Math.sin(a) * 0.537),
          plane(Math.cos(a) * (i % 4 ? 0.544 : 0.551), Math.sin(a) * (i % 4 ? 0.544 : 0.551)),
          "rgba(177,205,226,.45)",
          0.75,
        );
      }
    }
    g.restore();
  }
  const zcolor = (d, alpha) =>
    light
      ? "rgba(28,49,69," + (0.27 + 0.68 * d) * alpha + ")"
      : "rgba(" +
        [
          Math.round(143 + d * 112),
          Math.round(177 + d * 78),
          Math.round(207 + d * 48),
          (0.18 + 0.8 * d) * alpha,
        ].join(",") +
        ")";
  const hu = m.values.map((a) => colorMap(a / m.u));
  g.lineCap = "round";
  g.lineJoin = "round";
  const faces = m.t.map((t) => [t, (p[t[0]][2] + p[t[1]][2] + p[t[2]][2]) / 3]).sort((a, b) => a[1] - b[1]);
  for (let [t, l] of faces) {
    let [a, b, c] = t.map((i) => p[i]);
    let nx = (b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]),
      ny = (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]),
      nz = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / scale;
    let lit = Math.abs((nx * 0.26 - ny * 0.87 + nz * 0.46) / (Math.hypot(nx, ny, nz) || 1));
    const tone = light
      ? [135 + lit * 96, 158 + lit * 80, 177 + lit * 70]
      : [52 + lit * 165, 82 + lit * 153, 109 + lit * 136];
    g.beginPath();
    g.moveTo(a[0], a[1]);
    g.lineTo(b[0], b[1]);
    g.lineTo(c[0], c[1]);
    g.closePath();
    g.fillStyle = heat
      ? colorMap((m.values[t[0]] + m.values[t[1]] + m.values[t[2]]) / (3 * m.u))
      : "rgb(" + tone.map(Math.round).join(",") + ")";
    g.fill();
    g.strokeStyle = light ? "rgba(22,46,72,.38)" : "rgba(228,242,255,.48)";
    g.lineWidth = (light ? 0.68 : 0.73) * s;
    g.stroke();
  }
  let wide = m.b.length < 30 ? 3.7 : m.b.length < 1000 ? 1.65 : 1;
  const bars = (edges, type) => {
    const cab = type === 1,
      post = type === 2;
    const sorted = edges.map(([i, j]) => [i, j, (p[i][2] + p[j][2]) / 2]).sort((a, b) => a[2] - b[2]);
    for (let [i, j, d] of sorted) {
      const a = p[i],
        b = p[j],
        width =
          (post ? 3.8 : cab ? (key === "m40" ? 2.1 : key === "m31" ? 1.25 : 1.85) : (0.54 + d * 0.9) * wide) *
          s;
      let ink = heat
        ? colorMap(((m.values[i] + m.values[j]) * 0.5) / m.u)
        : cab
          ? orange
          : zcolor(Math.min(1, light ? d + 0.12 : d * d * 1.2 + 0.055), 1);
      if ((post || cab || d > 0.48) && !v.fast)
        stroke(a, b, light ? "rgba(250,252,255,.52)" : "rgba(5,15,25,.6)", width + 1.05 * s);
      stroke(a, b, ink, width);
      if (!heat && cab && !light && !v.fast) stroke(a, b, "rgba(255,196,132,.7)", 0.67 * s);
    }
  };
  bars(m.b, 0);
  bars(m.s, 2);
  bars(m.c, 1);
  if (!mini || m.b.length < 1500) {
    for (let i = 0; i < p.length; i++) {
      let r = p[i],
        d = r[2],
        c = m.cables.has(i),
        end = m.posts.has(i);
      if (m.t.length && !end && !c && key !== "m31") continue;
      if (mini && !end && m.t.length > 0) continue;
      if (!end && !c && d < 0.42) continue;
      let radius = s * (end ? 3.3 : c ? (key === "m40" ? 2.18 : key === "m31" ? 1 : 1.55) : 0.48 + d * 0.82);
      if (c || end || d > 0.6) dot(r, radius + 0.62 * s, light ? "#f1f4f5" : "#1a2a3a");
      dot(r, radius, heat ? hu[i] : c || end ? bright : zcolor(Math.min(1, d + 0.22), 1));
    }
  }
  if (v.grid && !heat && key === "m40") {
    for (let i of m.outer) {
      let o = p[i];
      if (o[2] < 0.37) continue;
      dot(o, 2.6 * s, "#ff713b");
      dot(o, 1.25 * s, "#ffe2be");
    }
  }
  if (heat && !mini) {
    const a = p[m.peak],
      left = a[0] > w * 0.6;
    dot(a, 6, "#fff");
    dot(a, 4, "#f25523");
    const end = [a[0] + (left ? -1 : 1) * 24, a[1] + (a[1] > 65 ? -1 : 1) * 27];
    stroke(a, end, light ? "#253246" : "white", 1);
    const text = m.u.toFixed(3) + " mm",
      width = 93,
      tx = clamp(4, end[0] - (left ? width : 0), w - width - 4);
    g.fillStyle = "#132233";
    g.fillRect(tx, end[1] - 13, width, 26);
    g.fillStyle = "#fff";
    g.font = "bold 12px Consolas,monospace";
    g.textAlign = "center";
    g.fillText(text, tx + width / 2, end[1] + 4);
  }
  return p;
}
function orbit(canvas, state, render) {
  let dragging,
    job = 0;
  const move = () => {
    if (!job)
      job = requestAnimationFrame(() => {
        job = 0;
        render(true);
      });
  };
  canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 || !e.isPrimary) return;
    dragging = [e.clientX, e.clientY, ...state.angle];
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!dragging || !e.isPrimary) return;
    state.angle = [
      dragging[2] + (e.clientX - dragging[0]) * 0.008,
      clamp(-1.45, dragging[3] + (e.clientY - dragging[1]) * 0.0065, 1.53),
    ];
    move();
  });
  canvas.addEventListener("lostpointercapture", () => {
    dragging = null;
    cancelAnimationFrame(job);
    job = 0;
    render(false);
  });
  canvas.addEventListener("keydown", (e) => {
    if (!["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Home"].includes(e.key)) return;
    e.preventDefault();
    if (e.key === "Home") state.angle = [...viewAngles[state.key]];
    else if (e.key === "ArrowLeft" || e.key === "ArrowRight")
      state.angle[0] += e.key === "ArrowLeft" ? -0.17 : 0.17;
    else state.angle[1] = clamp(-1.45, state.angle[1] + (e.key === "ArrowUp" ? -0.12 : 0.12), 1.53);
    render(false);
  });
}
