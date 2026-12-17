/* 轻量 3D 视图：Canvas 2D 手写透视投影，绘制 UR3（CB3）DH 骨架、夹爪、TCP 坐标轴、轨迹与工作空间。
   无第三方依赖。左键拖动旋转，右键拖动平移，滚轮缩放，双击重置。 */
(function () {
  "use strict";

  // UR3（CB3）DH 参数，与后端 kinematics.py 一致
  const D = [0.1519, 0, 0, 0.11235, 0.08535, 0.0819];
  const A = [0, -0.24365, -0.21325, 0, 0, 0];
  const ALPHA = [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0];
  const SHOULDER_OFS = 0.1198; // 大臂相对 DH 平面的侧向偏置
  const ELBOW_OFS = 0.0925; // 小臂往回的偏置
  const VIEW_KEY = "ur3.view3d";
  const DEFAULT_VIEW = { yaw: -2.2, pitch: 0.38, dist: 1.05, target: [0, 0, 0.2] };

  // ---------- 4x4 矩阵（行主序，数组长度 16） ----------
  function mul(a, b) {
    const o = new Array(16);
    for (let r = 0; r < 4; r++)
      for (let c = 0; c < 4; c++)
        o[r * 4 + c] = a[r * 4] * b[c] + a[r * 4 + 1] * b[4 + c] + a[r * 4 + 2] * b[8 + c] + a[r * 4 + 3] * b[12 + c];
    return o;
  }
  function dh(a, alpha, d, theta) {
    const ct = Math.cos(theta), st = Math.sin(theta), ca = Math.cos(alpha), sa = Math.sin(alpha);
    return [ct, -st * ca, st * sa, a * ct, st, ct * ca, -ct * sa, a * st, 0, sa, ca, d, 0, 0, 0, 1];
  }
  function fkFrames(q) {
    let T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    const out = [T];
    for (let i = 0; i < 6; i++) {
      T = mul(T, dh(A[i], ALPHA[i], D[i], q[i]));
      out.push(T);
    }
    return out;
  }
  const origin = (T) => [T[3], T[7], T[11]];
  const col = (T, i) => [T[i], T[4 + i], T[8 + i]];
  const add = (p, v, s = 1) => [p[0] + v[0] * s, p[1] + v[1] * s, p[2] + v[2] * s];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => Math.hypot(a[0], a[1], a[2]);
  const unit = (a) => { const n = norm(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };

  function rotvecToMatrix(r) {
    const th = Math.hypot(r[0], r[1], r[2]);
    if (th < 1e-9) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const [x, y, z] = [r[0] / th, r[1] / th, r[2] / th];
    const c = Math.cos(th), s = Math.sin(th), C = 1 - c;
    return [
      [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
      [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
      [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ];
  }

  // 机械臂骨架：返回一组线段 {a, b, w(米), color}
  function skeleton(q, grip) {
    const F = fkFrames(q);
    const o = F.map(origin);
    const z = F.map((T) => col(T, 2));
    const segs = [];
    const s = SHOULDER_OFS, e = s - ELBOW_OFS;
    const metal = "#aab4c3", blue = "#3b82f6", dark = "#5b6676";
    // 基座 + 肩部
    segs.push({ a: [0, 0, 0], b: [0, 0, 0.05], w: 0.095, color: dark });
    segs.push({ a: [0, 0, 0.05], b: o[1], w: 0.075, color: metal });
    const sh0 = add(o[1], z[1], -0.035), sh1 = add(o[1], z[1], s + 0.035);
    segs.push({ a: sh0, b: sh1, w: 0.08, color: blue });
    // 大臂
    const el = o[2];
    segs.push({ a: add(o[1], z[1], s), b: add(el, z[2], s), w: 0.06, color: metal });
    const el0 = add(el, z[2], e - 0.03), el1 = add(el, z[2], s + 0.03);
    segs.push({ a: el0, b: el1, w: 0.068, color: blue });
    // 小臂
    segs.push({ a: add(el, z[2], e), b: add(o[3], z[3], e), w: 0.05, color: metal });
    const w1a = add(o[3], z[3], e - 0.025), w1b = o[4];
    segs.push({ a: w1a, b: add(w1b, z[3], 0.025), w: 0.055, color: blue });
    // 腕 2、腕 3、法兰
    segs.push({ a: add(o[4], z[4], -0.03), b: add(o[5], z[4], 0), w: 0.05, color: blue });
    segs.push({ a: add(o[5], z[5], -0.03), b: o[6], w: 0.048, color: blue });
    // 夹爪（Robotiq 2F-85 外形近似）：本体 + 两指，按 POS 0~255 张合
    const T6 = F[6];
    const zt = col(T6, 2), yt = col(T6, 1);
    const body0 = o[6], body1 = add(o[6], zt, 0.09);
    segs.push({ a: body0, b: body1, w: 0.065, color: "#2f3641" });
    const g = grip == null ? 0 : Math.max(0, Math.min(255, grip)) / 255;
    const half = 0.0425 * (1 - g) + 0.006;
    for (const sgn of [-1, 1]) {
      const root = add(body1, yt, sgn * (half + 0.01));
      const tip = add(root, zt, 0.055);
      segs.push({ a: add(body1, yt, sgn * 0.02), b: root, w: 0.016, color: "#3a414c" });
      segs.push({ a: root, b: tip, w: 0.016, color: "#4b5563" });
    }
    return { segs, flange: o[6], T6 };
  }

  class Robot3D {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.q = null;
      this.tcp = null;
      this.grip = null;
      this.ghost = null;
      this.ws = null;
      this.trail = [];
      this.view = this._loadView();
      this._dirty = true;
      this._bindInput();
      new ResizeObserver(() => this.invalidate()).observe(canvas);
      const loop = () => {
        if (this._dirty) {
          this._dirty = false;
          this._render();
        }
        requestAnimationFrame(loop);
      };
      requestAnimationFrame(loop);
    }

    // ---------- 外部接口 ----------
    setState(q, tcp, grip) {
      const changed = JSON.stringify([q, tcp, grip]) !== JSON.stringify([this.q, this.tcp, this.grip]);
      this.q = q;
      this.tcp = tcp;
      this.grip = grip;
      if (tcp) {
        const last = this.trail[this.trail.length - 1];
        if (!last || Math.hypot(tcp[0] - last[0], tcp[1] - last[1], tcp[2] - last[2]) > 0.002) {
          this.trail.push([tcp[0], tcp[1], tcp[2]]);
          if (this.trail.length > 800) this.trail.shift();
        }
      }
      if (changed) this.invalidate();
    }
    setGhost(q) {
      this.ghost = q;
      this.invalidate();
    }
    setWorkspace(ws) {
      this.ws = ws;
      this.invalidate();
    }
    clearTrail() {
      this.trail = [];
      this.invalidate();
    }
    resetView() {
      this.view = JSON.parse(JSON.stringify(DEFAULT_VIEW));
      this._saveView();
      this.invalidate();
    }
    invalidate() {
      this._dirty = true;
    }

    // ---------- 视角 ----------
    _loadView() {
      try {
        const v = JSON.parse(localStorage.getItem(VIEW_KEY));
        if (v && isFinite(v.yaw) && isFinite(v.pitch) && isFinite(v.dist) && Array.isArray(v.target)) return v;
      } catch (e) {}
      return JSON.parse(JSON.stringify(DEFAULT_VIEW));
    }
    _saveView() {
      try {
        localStorage.setItem(VIEW_KEY, JSON.stringify(this.view));
      } catch (e) {}
    }
    _camera() {
      const v = this.view;
      const cp = Math.cos(v.pitch), sp = Math.sin(v.pitch);
      const fwd = [-cp * Math.cos(v.yaw), -cp * Math.sin(v.yaw), -sp]; // 相机看向目标
      const eye = add(v.target, fwd, -v.dist);
      const right = unit(cross(fwd, [0, 0, 1]));
      const up = cross(right, fwd);
      const w = this.canvas.width, h = this.canvas.height;
      const f = (0.5 * h) / Math.tan((40 * Math.PI) / 360);
      return { eye, fwd, right, up, f, cx: w / 2, cy: h / 2 };
    }
    _project(cam, p) {
      const d = sub(p, cam.eye);
      const zc = dot(d, cam.fwd);
      if (zc < 0.02) return null;
      return { x: cam.cx + (dot(d, cam.right) * cam.f) / zc, y: cam.cy - (dot(d, cam.up) * cam.f) / zc, z: zc };
    }

    _bindInput() {
      const c = this.canvas;
      let drag = null;
      c.addEventListener("contextmenu", (e) => e.preventDefault());
      c.addEventListener("pointerdown", (e) => {
        c.setPointerCapture(e.pointerId);
        drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.button === 1 || e.shiftKey };
      });
      c.addEventListener("pointermove", (e) => {
        if (!drag) return;
        const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
        drag.x = e.clientX;
        drag.y = e.clientY;
        const v = this.view;
        if (drag.pan) {
          const cam = this._camera();
          const k = (v.dist / cam.f) * (window.devicePixelRatio || 1);
          v.target = add(add(v.target, cam.right, -dx * k), cam.up, dy * k);
        } else {
          v.yaw -= dx * 0.008;
          v.pitch = Math.max(-0.2, Math.min(1.5, v.pitch + dy * 0.008));
        }
        this.invalidate();
      });
      const end = () => {
        if (drag) this._saveView();
        drag = null;
      };
      c.addEventListener("pointerup", end);
      c.addEventListener("pointercancel", end);
      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        this.view.dist = Math.max(0.3, Math.min(5, this.view.dist * Math.exp(e.deltaY * 0.0012)));
        this._saveView();
        this.invalidate();
      }, { passive: false });
      c.addEventListener("dblclick", () => this.resetView());
    }

    // ---------- 绘制 ----------
    _render() {
      const c = this.canvas, ctx = this.ctx;
      const dpr = window.devicePixelRatio || 1;
      const W = Math.max(1, Math.round(c.clientWidth * dpr)), H = Math.max(1, Math.round(c.clientHeight * dpr));
      if (c.width !== W || c.height !== H) {
        c.width = W;
        c.height = H;
      }
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, W, H);
      const cam = this._camera();
      const P = (p) => this._project(cam, p);
      ctx.lineCap = "round";
      ctx.lineJoin = "round";

      // 地面网格
      ctx.lineWidth = dpr;
      for (let i = -6; i <= 6; i++) {
        const t = i / 10;
        ctx.strokeStyle = i === 0 ? "#2f3a48" : "#1c242e";
        this._line(P([t, -0.6, 0]), P([t, 0.6, 0]));
        this._line(P([-0.6, t, 0]), P([0.6, t, 0]));
      }
      // 工作空间软限位
      if (this.ws && this.ws.enabled) {
        const [x0, x1] = this.ws.x, [y0, y1] = this.ws.y, [z0, z1] = this.ws.z;
        const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
        const E = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
        ctx.setLineDash([5 * dpr, 5 * dpr]);
        ctx.strokeStyle = "rgba(245,158,11,.3)";
        for (const [a, b] of E) this._line(P(v[a]), P(v[b]));
        ctx.setLineDash([]);
      }
      // 基座坐标轴
      this._axes(P, [0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 0.15, 2 * dpr, true);

      // 轨迹
      if (this.trail.length > 1) {
        ctx.lineWidth = 1.5 * dpr;
        const n = this.trail.length;
        for (let i = 1; i < n; i++) {
          ctx.strokeStyle = `rgba(250,204,21,${(0.15 + 0.75 * (i / n)).toFixed(3)})`;
          this._line(P(this.trail[i - 1]), P(this.trail[i]));
        }
      }

      // 目标位姿虚影（悬停“前往”时）
      if (this.ghost) this._drawRobot(cam, skeleton(this.ghost, this.grip).segs, 0.28);
      if (this.q) {
        const sk = skeleton(this.q, this.grip);
        this._drawRobot(cam, sk.segs, 1);
        if (this.tcp) {
          const R = rotvecToMatrix(this.tcp.slice(3));
          const axes = [0, 1, 2].map((i) => [R[0][i], R[1][i], R[2][i]]);
          this._axes(P, this.tcp.slice(0, 3), axes, 0.06, 2.5 * dpr, false);
          const pt = P(this.tcp);
          if (pt) {
            ctx.fillStyle = "#facc15";
            ctx.beginPath();
            ctx.arc(pt.x, pt.y, 3.5 * dpr, 0, Math.PI * 2);
            ctx.fill();
          }
        }
      }
    }

    _line(a, b) {
      if (!a || !b) return;
      const ctx = this.ctx;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    _axes(P, o, axes, len, width, labels) {
      const ctx = this.ctx, dpr = window.devicePixelRatio || 1;
      const colors = ["#ef5350", "#43c46b", "#4f8ff7"], names = ["X", "Y", "Z"];
      const po = P(o);
      ctx.lineWidth = width;
      axes.forEach((ax, i) => {
        const pe = P(add(o, ax, len));
        ctx.strokeStyle = colors[i];
        this._line(po, pe);
        if (labels && pe) {
          ctx.fillStyle = colors[i];
          ctx.font = `${11 * dpr}px sans-serif`;
          const pl = P(add(o, ax, len * 1.18));
          if (pl) ctx.fillText(names[i], pl.x - 3 * dpr, pl.y + 4 * dpr);
        }
      });
    }

    _drawRobot(cam, segs, alpha) {
      const ctx = this.ctx;
      const items = [];
      for (const s of segs) {
        const a = this._project(cam, s.a), b = this._project(cam, s.b);
        if (!a || !b) continue;
        items.push({ a, b, s, z: (a.z + b.z) / 2 });
      }
      items.sort((p, q) => q.z - p.z); // 远的先画
      ctx.globalAlpha = alpha;
      for (const it of items) {
        const wpx = Math.max(1.5, (it.s.w * cam.f) / it.z);
        ctx.lineWidth = wpx;
        ctx.strokeStyle = it.s.color;
        this._line(it.a, it.b);
        // 高光（偏向上方），做出圆柱感
        const dx = it.b.x - it.a.x, dy = it.b.y - it.a.y, L = Math.hypot(dx, dy) || 1;
        let nx = -dy / L, ny = dx / L;
        if (ny > 0) { nx = -nx; ny = -ny; }
        const off = wpx * 0.2;
        ctx.lineWidth = wpx * 0.3;
        ctx.strokeStyle = "rgba(255,255,255,.18)";
        this._line({ x: it.a.x + nx * off, y: it.a.y + ny * off }, { x: it.b.x + nx * off, y: it.b.y + ny * off });
      }
      ctx.globalAlpha = 1;
    }
  }

  window.Robot3D = Robot3D;
})();
