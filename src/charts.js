// High-DPI 2D Hexagonal Velocity Workspace Visualizer (Deep Slate & Emerald Lab)

const ALPHAS = [0, (2 * Math.PI) / 3, (4 * Math.PI) / 3];

function computeFeasiblePolygonVertices(om, R, r, wMax) {
  const lines = [];
  ALPHAS.forEach((a) => {
    const nx = -Math.sin(a);
    const ny = Math.cos(a);
    lines.push({ nx, ny, c: wMax * r - R * om });
    lines.push({ nx: -nx, ny: -ny, c: wMax * r + R * om });
  });

  const verts = [];
  for (let i = 0; i < lines.length; i++) {
    for (let j = i + 1; j < lines.length; j++) {
      const det = lines[i].nx * lines[j].ny - lines[i].ny * lines[j].nx;
      if (Math.abs(det) < 1e-7) continue;
      const x = (lines[i].c * lines[j].ny - lines[i].ny * lines[j].c) / det;
      const y = (lines[i].nx * lines[j].c - lines[i].c * lines[j].nx) / det;
      const feasible = lines.every((L) => L.nx * x + L.ny * y <= L.c + 1e-4);
      if (feasible) {
        // Deduplicate near-identical intersections (e.g. when polygon morphs into an equilateral triangle)
        const dup = verts.some((v) => Math.hypot(v.x - x, v.y - y) < 1e-3);
        if (!dup) verts.push({ x, y });
      }
    }
  }
  verts.sort((a, b) => Math.atan2(a.y, a.x) - Math.atan2(b.y, b.x));
  return verts;
}

export function drawVelocityWorkspace(canvas, { vxCmd, vyCmd, vxAct, vyAct, om, R, r, wMax, isSaturated }) {
  if (!canvas) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const rect = canvas.getBoundingClientRect();
  const W = Math.max(260, Math.floor(rect.width || 310));
  const H = Math.max(165, Math.floor(rect.height || 196));

  if (canvas.width !== W * dpr || canvas.height !== H * dpr) {
    canvas.width = W * dpr;
    canvas.height = H * dpr;
  }

  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  const cx = W * 0.5;
  const cy = H * 0.52;
  // Auto-scale so reference hexagon + 4/3 vertex fits cleanly
  const maxRefSpeed = Math.max(0.6, (4 / 3) * r * wMax, Math.hypot(vxCmd, vyCmd) * 1.15);
  const scale = (Math.min(W, H) * 0.41) / maxRefSpeed;

  // Grid & Axes (#1E293B / #334155)
  ctx.strokeStyle = "#1E293B";
  ctx.lineWidth = 1;
  for (const frac of [0.5, 1.0]) {
    ctx.beginPath();
    ctx.arc(cx, cy, frac * r * wMax * scale, 0, Math.PI * 2);
    ctx.stroke();
  }

  ctx.strokeStyle = "#334155";
  ctx.beginPath();
  ctx.moveTo(10, cy);
  ctx.lineTo(W - 10, cy);
  ctx.moveTo(cx, 10);
  ctx.lineTo(cx, H - 10);
  ctx.stroke();

  ctx.fillStyle = "#94A3B8";
  ctx.font = "600 10.5px 'JetBrains Mono', Consolas, monospace";
  ctx.fillText("+vx", W - 30, cy - 5);
  ctx.fillText("+vy", cx + 6, 18);

  // 1. Reference Pure-Translation Hexagon (omega = 0) in dashed slate
  const baseHex = computeFeasiblePolygonVertices(0, R, r, wMax);
  if (baseHex.length >= 3) {
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = "rgba(148, 163, 184, 0.38)";
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    baseHex.forEach((v, idx) => {
      const px = cx + v.x * scale;
      const py = cy - v.y * scale;
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.closePath();
    ctx.stroke();
    ctx.restore();
  }

  // 2. Active Feasible Velocity Polygon at current omega
  const activeVerts = computeFeasiblePolygonVertices(om, R, r, wMax);
  if (activeVerts.length >= 3) {
    ctx.save();
    ctx.beginPath();
    activeVerts.forEach((v, idx) => {
      const px = cx + v.x * scale;
      const py = cy - v.y * scale;
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.closePath();
    ctx.fillStyle = isSaturated ? "rgba(244, 63, 94, 0.12)" : "rgba(16, 185, 129, 0.16)";
    ctx.fill();
    ctx.strokeStyle = "#10B981";
    ctx.lineWidth = 2.0;
    ctx.stroke();
    ctx.restore();
  }

  // 3. Target Commanded Vector (dashed #94A3B8 when different from actual)
  const pxCmd = cx + vxCmd * scale;
  const pyCmd = cy - vyCmd * scale;
  if (isSaturated && Math.hypot(vxCmd - vxAct, vyCmd - vyAct) > 0.005) {
    ctx.save();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = "#94A3B8";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(pxCmd, pyCmd);
    ctx.stroke();
    ctx.restore();

    ctx.beginPath();
    ctx.arc(pxCmd, pyCmd, 4, 0, Math.PI * 2);
    ctx.fillStyle = "#94A3B8";
    ctx.fill();
  }

  // 4. Active Reconstructed Velocity Vector (#10B981 Emerald or #F43F5E Coral Red)
  const pxAct = cx + vxAct * scale;
  const pyAct = cy - vyAct * scale;
  const vecColor = isSaturated ? "#F43F5E" : "#10B981";

  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(pxAct, pyAct);
  ctx.strokeStyle = vecColor;
  ctx.lineWidth = 2.2;
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(pxAct, pyAct, 5, 0, Math.PI * 2);
  ctx.fillStyle = vecColor;
  ctx.fill();
  ctx.strokeStyle = "#0F172A";
  ctx.lineWidth = 1.5;
  ctx.stroke();
}
