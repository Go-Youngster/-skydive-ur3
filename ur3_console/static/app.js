/* UR3 控制台前端：WebSocket 状态/点动、REST 配置、相机预览、鼠标摇杆、夹爪、位姿库、交互数据录制。 */
(function () {
  "use strict";

  const $ = (sel, root = document) => root.querySelector(sel);
  const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
  const ROLES = ["third_1", "third_2", "wrist"];
  const SEND_MS = 33; // 按住期间的心跳间隔（服务器 0.3 s 收不到就停）
  const DZ = 0.12; // 摇杆死区
  const STEPS = [
    { lin: 0.001, ang: 0.5, label: "1mm" },
    { lin: 0.005, ang: 2, label: "5mm" },
    { lin: 0.01, ang: 5, label: "10mm" },
    { lin: 0.02, ang: 10, label: "20mm" },
  ];
  const DEPTH_RANGES = [0.3, 0.5, 0.6, 0.8, 1.0, 1.5, 2.0, 3.0, 5.0];
  const MOTION_TEXT = { jog: "点动", step: "步进", goto: "前往位姿" };
  const PREF_KEY = "ur3.ui";
  const PAGE_T0 = Date.now();

  // ------------------------------------------------------------------ 状态
  const S = {
    cfg: null,
    devices: null,
    robot: null,
    gripper: null,
    cams: null,
    ws: null,
    wsOpen: false,
    wsEverOpen: false,
    prefs: { frame: "base", mode: "cont", step: 1, speed: 25, lock: false, padRot: 0, gripSpeed: 50, gripForce: 30 },
  };
  try {
    Object.assign(S.prefs, JSON.parse(localStorage.getItem(PREF_KEY)) || {});
  } catch (e) {}
  const savePrefs = () => {
    try {
      localStorage.setItem(PREF_KEY, JSON.stringify(S.prefs));
    } catch (e) {}
    Gui.prefs();
  };
  const prefsSnap = () => ({ ...S.prefs, stepLabel: (STEPS[S.prefs.step] || STEPS[1]).label });

  // ------------------------------------------------------------------ 小工具
  function setText(el, txt) {
    if (el && el.textContent !== txt) el.textContent = txt;
  }
  function setCls(el, base, mod) {
    const v = mod ? `${base} ${mod}` : base;
    if (el.className !== v) el.className = v;
  }
  // fromServer：服务器推来的提示已经由服务器记进录制，这里不重复记
  function toast(msg, level = "info", ms = 3800, fromServer = false) {
    if (!fromServer) Gui.push({ k: "toast", level, msg });
    const box = $("#toasts");
    while (box.children.length >= 5) box.firstChild.remove();
    const el = document.createElement("div");
    el.className = `toast ${level}`;
    el.textContent = msg;
    box.appendChild(el);
    setTimeout(() => el.remove(), level === "error" ? ms + 3000 : ms);
  }
  const _once = {};
  function toastOnce(key, msg, level = "warning") {
    const now = Date.now();
    if (now - (_once[key] || 0) > 2500) {
      _once[key] = now;
      toast(msg, level);
    }
  }
  async function api(method, path, body) {
    const opt = { method, headers: { "X-CID": CID } };
    if (body !== undefined) {
      opt.headers["Content-Type"] = "application/json";
      opt.body = JSON.stringify(body);
    }
    let res;
    try {
      res = await fetch(path, opt);
    } catch (e) {
      toast("无法连接服务器", "error");
      throw e;
    }
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      const msg = typeof data.detail === "string" ? data.detail : `请求失败（${res.status}）`;
      toast(msg, "error");
      throw new Error(msg);
    }
    return data;
  }
  function send(obj) {
    if (S.ws && S.ws.readyState === WebSocket.OPEN) {
      S.ws.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }
  // ------------------------------------------------------------------ 录制：页面身份 / 时钟同步 / 界面事件
  // 每个标签页一个 cid（刷新后不变，录制归属跟着它走）。复制出来的标签页会继承 sessionStorage，启动时广播查重。
  const newCid = () => Math.random().toString(36).slice(2, 10) + Date.now().toString(36).slice(-4);
  let CID = "";
  try {
    CID = sessionStorage.getItem("ur3.cid") || "";
  } catch (e) {}
  const saveCid = () => {
    try {
      sessionStorage.setItem("ur3.cid", CID);
    } catch (e) {}
  };
  if (!CID) CID = newCid();
  saveCid();
  const cidReady = new Promise((resolve) => {
    if (!window.BroadcastChannel) return resolve();
    const bc = new BroadcastChannel("ur3.cid");
    let settled = false;
    bc.onmessage = (e) => {
      const d = e.data || {};
      if (settled && d.hello === CID) bc.postMessage({ taken: CID });
      else if (!settled && d.taken === CID) {
        CID = newCid();
        saveCid();
      }
    };
    bc.postMessage({ hello: CID });
    setTimeout(() => {
      settled = true;
      resolve();
    }, 150);
  });

  // 浏览器 → 服务器的时差：取最近一段时间里往返最快的那次 ping 估计
  const Clock = {
    off: null,
    rtt: null,
    samples: [],
    timer: null,
    now: () => Math.round((performance.timeOrigin + performance.now()) * 10) / 10,
    start() {
      this.samples = [];
      clearInterval(this.timer);
      let n = 0;
      const burst = setInterval(() => {
        send({ t: "ping", c: this.now() });
        if (++n >= 5) clearInterval(burst);
      }, 150);
      this.timer = setInterval(() => send({ t: "ping", c: this.now() }), 2000);
    },
    stop() {
      clearInterval(this.timer);
      this.timer = null;
    },
    pong(m) {
      const rtt = this.now() - m.c;
      if (!(rtt >= 0 && rtt < 5000)) return;
      this.samples.push({ rtt, off: m.s - (m.c + rtt / 2) });
      if (this.samples.length > 30) this.samples.shift();
      const best = this.samples.reduce((a, b) => (b.rtt < a.rtt ? b : a));
      this.off = Math.round(best.off * 10) / 10;
      this.rtt = Math.round(best.rtt * 10) / 10;
    },
  };

  // 事件目标 → 控件描述 {id, role, name, box(0~1000), v?, m?}；m=1 表示录制面板本身，事后切分时忽略
  const CTL_SEL = "[data-ctl], button, input, select, textarea, summary, label, .pad, .vslider, canvas, .tile-body";
  const norm = (v, n) => Math.max(0, Math.min(1000, Math.round((v / n) * 1000)));
  const clean = (s) => (s || "").replace(/\s+/g, " ").trim().slice(0, 40);
  function boxOf(el) {
    const r = el.getBoundingClientRect();
    return [norm(r.left, innerWidth), norm(r.top, innerHeight), norm(r.right, innerWidth), norm(r.bottom, innerHeight)];
  }
  function roleOf(el) {
    if (el.matches(".pad, .vslider")) return "pad";
    if (el.matches("button, summary")) return "button";
    if (el.tagName === "SELECT") return "select";
    if (el.tagName === "INPUT") return el.type === "range" ? "slider" : el.type === "checkbox" ? "checkbox" : "textbox";
    if (el.tagName === "TEXTAREA") return "textbox";
    if (el.tagName === "CANVAS") return "canvas";
    if (el.matches(".tile-body")) return "image";
    return "area";
  }
  function nameOf(el) {
    if (el.dataset && el.dataset.name) return el.dataset.name;
    if (el.tagName === "INPUT" && el.type === "checkbox") return clean((el.closest("label") || {}).textContent);
    if (el.matches("input, select, textarea"))
      return clean(el.getAttribute("aria-label") || el.placeholder || el.title || (el.labels && el.labels[0] ? el.labels[0].textContent : ""));
    const txt = clean(el.textContent);
    if (txt && /[\p{L}\p{N}]/u.test(txt)) return txt;
    return clean(el.title) || txt; // 只有图标的按钮用 title
  }
  function valOf(el) {
    if (!el || !el.tagName) return undefined;
    if (el.tagName === "INPUT") return el.type === "checkbox" ? el.checked : el.type === "range" ? +el.value : el.value;
    if (el.tagName === "SELECT" || el.tagName === "TEXTAREA") return el.value;
    return undefined;
  }
  function ctlOf(target) {
    if (!(target instanceof Element)) return null;
    let el = target.closest(CTL_SEL);
    if (el && el.tagName === "LABEL") el = el.control || null;
    const host = (el || target).closest("[data-ctl]");
    const seg = el && el.tagName === "BUTTON" && el.closest(".seg");
    let c;
    if (host) {
      const inner = host.querySelector("input, select") || host;
      c = { id: host.dataset.ctl, role: roleOf(inner), name: nameOf(host), box: boxOf(host), v: valOf(inner) };
    } else if (seg) {
      // 分段按钮记成整组控件，取值是被点的那一项
      c = { id: seg.id || (seg.closest("[id]") || {}).id || "", role: "button", name: nameOf(el), box: boxOf(el), v: el.dataset.v ?? el.dataset.view };
    } else if (el) {
      c = { id: el.id || (el.closest("[id]") || {}).id || "", role: roleOf(el), name: nameOf(el), box: boxOf(el), v: valOf(el) };
      if (c.role === "textbox") delete c.v; // 输入的文字由 input 事件单独记录
    } else {
      const a = target.closest("[id]");
      if (!a) return null;
      c = { id: a.id, role: "area", name: "", box: boxOf(a) };
    }
    if (c.v === undefined) delete c.v;
    if (target.closest("#card-rec")) c.m = 1;
    return c;
  }
  // 当前可见的控件布局（录制开始、窗口变化、界面变化时记一份，用于事后把坐标对回控件）
  const TREE_SEL = "[data-ctl], button, input, select, summary, .pad, .vslider, canvas, .tile-body";
  function treeItems() {
    const out = [], seen = new Set();
    const side = $(".side").getBoundingClientRect();
    for (const el of $$(TREE_SEL)) {
      if (el.closest("#card-rec, #toasts") || (el.parentElement && el.parentElement.closest("[data-ctl]")) || !el.getClientRects().length) continue;
      const c = ctlOf(el);
      if (!c || !c.id) continue;
      const r = el.getBoundingClientRect();
      let [x0, y0, x1, y1] = [Math.max(r.left, 0), Math.max(r.top, 0), Math.min(r.right, innerWidth), Math.min(r.bottom, innerHeight)];
      if (el.closest(".side")) { // 侧栏可滚动：被滚出去的部分看不见
        y0 = Math.max(y0, side.top);
        y1 = Math.min(y1, side.bottom);
      }
      if (x1 - x0 < 2 || y1 - y0 < 2) continue;
      const key = `${c.id}|${c.v ?? ""}`;
      if (seen.has(key)) continue;
      seen.add(key);
      const it = { id: c.id, role: c.role, name: c.name, box: [norm(x0, innerWidth), norm(y0, innerHeight), norm(x1, innerWidth), norm(y1, innerHeight)] };
      if (c.v !== undefined) it.v = c.v;
      if (el.classList.contains("on") || el.checked) it.on = 1;
      if (el.disabled) it.dis = 1;
      out.push(it);
    }
    return out;
  }

  // 录制中把原始输入事件攒成批，每 100 ms 经 WebSocket 发给服务器（只有发起录制的页面会发）
  const Gui = {
    on: false,
    q: [],
    timer: null,
    pressed: false,
    lastMove: 0,
    treeSig: "",
    treeAt: 0,
    treeSoon: null,
    prefsSig: "",
    start() {
      if (this.on) return;
      this.on = true;
      this.q = [];
      this.treeSig = this.prefsSig = "";
      this.push({ k: "resize", vw: innerWidth, vh: innerHeight, dpr: devicePixelRatio });
      this.tree();
      this.prefs();
      this.timer = setInterval(() => this.flush(), 100);
    },
    stop() {
      if (!this.on) return;
      this.flush();
      this.on = false;
      this.pressed = false;
      clearInterval(this.timer);
      this.timer = null;
    },
    push(ev, e) {
      if (!this.on) return;
      const ts = e && e.timeStamp;
      ev.tc = ts > 1e12 ? ts : ts > 0 ? Math.round((performance.timeOrigin + ts) * 10) / 10 : Clock.now();
      this.q.push(ev);
      if (this.q.length > 20000) this.q.splice(0, this.q.length - 20000);
    },
    flush() {
      if (Date.now() - this.treeAt > 5000) this.tree();
      if (this.q.length && send({ t: "ui", off: Clock.off, rtt: Clock.rtt, ev: this.q })) this.q = [];
    },
    tree() {
      if (!this.on) return;
      this.treeAt = Date.now();
      const items = treeItems();
      const sig = JSON.stringify(items);
      if (sig === this.treeSig) return;
      this.treeSig = sig;
      this.push({ k: "tree", items });
    },
    treeLater() {
      clearTimeout(this.treeSoon);
      this.treeSoon = setTimeout(() => this.tree(), 400);
    },
    prefs() {
      if (!this.on) return;
      const p = prefsSnap();
      const sig = JSON.stringify(p);
      if (sig === this.prefsSig) return;
      this.prefsSig = sig;
      this.push({ k: "prefs", p });
    },
  };
  {
    const at = (e) => ({ x: norm(e.clientX, innerWidth), y: norm(e.clientY, innerHeight) });
    const up = (e) => {
      if (!Gui.on || !Gui.pressed) return;
      Gui.pressed = false;
      Gui.push({ k: "up", ...at(e), b: e.button < 0 ? 0 : e.button }, e);
      Gui.treeLater();
    };
    const opts = { capture: true, passive: true };
    window.addEventListener("pointerdown", (e) => {
      if (!Gui.on) return;
      Gui.pressed = true;
      Gui.push({ k: "down", ...at(e), b: e.button, c: ctlOf(e.target) }, e);
    }, opts);
    window.addEventListener("pointermove", (e) => {
      if (!Gui.on) return;
      if (Gui.pressed && e.buttons === 0) return up(e); // 在窗口外松开了鼠标
      const now = performance.now();
      if (now - Gui.lastMove < (Gui.pressed ? 16 : 100)) return;
      Gui.lastMove = now;
      Gui.push(Gui.pressed ? { k: "move", ...at(e) } : { k: "move", ...at(e), h: 1 }, e);
    }, opts);
    window.addEventListener("pointerup", up, opts);
    window.addEventListener("pointercancel", up, opts);
    window.addEventListener("wheel", (e) => {
      if (Gui.on && e.deltaY) Gui.push({ k: "wheel", ...at(e), dy: Math.round(e.deltaY), c: ctlOf(e.target) }, e);
    }, opts);
    // 侧栏 / 位姿列表真的滚动了：导出时据此保留这次滚轮（它改变了界面上能看到的控件），并刷新控件树
    let scrolledAt = 0;
    document.addEventListener("scroll", (e) => {
      const el = e.target instanceof Element ? e.target : document.scrollingElement;
      if (!Gui.on || !el || el.closest("#card-rec") || e.timeStamp - scrolledAt < 100) return;
      scrolledAt = e.timeStamp;
      Gui.push({ k: "scrolled", id: el.id || el.classList[0] || "page", top: Math.round(el.scrollTop) }, e);
      Gui.treeLater();
    }, opts);
    window.addEventListener("dblclick", (e) => Gui.on && Gui.push({ k: "dbl", ...at(e), c: ctlOf(e.target) }, e), opts);
    window.addEventListener("keydown", (e) => {
      if (!Gui.on || e.repeat || e.isComposing || ["Shift", "Control", "Alt", "Meta", "CapsLock", "Process"].includes(e.key)) return;
      // Esc / 空格是全局停止键，和焦点停在哪个控件上无关（焦点常常还留在录制面板里）
      const typing = e.target instanceof Element && e.target.closest("input, select, textarea");
      const hot = e.key === "Escape" || (e.code === "Space" && !typing);
      const ev = { k: "key", key: e.key, code: e.code, c: hot ? null : ctlOf(e.target) };
      const mods = ["ctrl", "alt", "shift", "meta"].filter((m) => e[`${m}Key`]);
      if (mods.length) ev.mods = mods;
      Gui.push(ev, e);
    }, opts);
    for (const k of ["input", "change"])
      window.addEventListener(k, (e) => {
        if (Gui.on && e.target instanceof Element) Gui.push({ k, c: ctlOf(e.target), v: valOf(e.target) }, e);
      }, opts);
    document.addEventListener("visibilitychange", () => Gui.push({ k: "vis", s: document.visibilityState }));
    window.addEventListener("focus", (e) => e.target === window && Gui.push({ k: "focus" }));
    window.addEventListener("blur", (e) => e.target === window && Gui.push({ k: "blur" }));
    let resizeT = null;
    window.addEventListener("resize", () => {
      clearTimeout(resizeT);
      resizeT = setTimeout(() => {
        Gui.push({ k: "resize", vw: innerWidth, vh: innerHeight, dpr: devicePixelRatio });
        Gui.tree();
      }, 200);
    });
  }

  const fmt = (x, d) => (x == null || !isFinite(x) ? "—" : x.toFixed(d));
  const deg = (r) => (r * 180) / Math.PI;
  const speedFrac = () => S.prefs.speed / 100;

  function canJog(quiet) {
    const r = S.robot;
    let why = "";
    if (!S.wsOpen) why = "与服务器断开";
    else if (!r || r.status !== "connected") why = "请先连接机械臂";
    else if (r.freedrive) why = "自由拖动中，先关闭自由拖动";
    else if (r.control !== "ok") why = r.control_error || "TCP 控制未启用";
    if (why && !quiet) toastOnce("canjog", why);
    return !why;
  }

  // ------------------------------------------------------------------ 按住即动（死人开关）
  const Hold = {
    parts: new Map(),
    timer: null,
    set(id, v) {
      this.parts.set(id, v);
      if (!this.timer) {
        this.timer = setInterval(() => this.tick(), SEND_MS);
        this.tick();
      }
    },
    tick() {
      const v = [0, 0, 0, 0, 0, 0];
      for (const p of this.parts.values()) for (let i = 0; i < 6; i++) v[i] += p[i];
      send({ t: "jog", v: v.map((x) => Math.max(-1, Math.min(1, x))), frame: S.prefs.frame, speed: speedFrac() });
    },
    release(id) {
      if (!this.parts.delete(id)) return;
      if (this.parts.size === 0) {
        clearInterval(this.timer);
        this.timer = null;
        send({ t: "jog_stop" });
      }
    },
    releaseAll() {
      for (const id of Array.from(this.parts.keys())) this.release(id);
      for (const fn of padResetters) fn();
    },
  };

  const GotoHold = {
    id: null,
    timer: null,
    btn: null,
    start(id, btn) {
      this.stop();
      this.id = id;
      this.btn = btn;
      btn.classList.add("moving");
      const tick = () => send({ t: "goto", id, speed: speedFrac() });
      tick();
      this.timer = setInterval(tick, SEND_MS);
    },
    stop() {
      if (!this.timer) return;
      clearInterval(this.timer);
      this.timer = null;
      send({ t: "goto_stop" });
      if (this.btn) this.btn.classList.remove("moving");
      this.btn = null;
      this.id = null;
      robot3d.setGhost(null);
    },
  };

  function stopAll() {
    Hold.releaseAll();
    GotoHold.stop();
    if (!send({ t: "stop" })) api("POST", "/api/robot/stop").catch(() => {});
  }

  // ------------------------------------------------------------------ 3D
  const robot3d = new window.Robot3D($("#canvas-3d"));
  $("#btn-3d-reset").onclick = () => robot3d.resetView();
  $("#btn-3d-trail").onclick = () => robot3d.clearTrail();

  // ------------------------------------------------------------------ 最大化
  const views = $("#views");
  function toggleMax(tile) {
    const on = !tile.classList.contains("max");
    $$(".tile.max", views).forEach((t) => t.classList.remove("max"));
    tile.classList.toggle("max", on);
    views.classList.toggle("has-max", on);
  }
  $("#tile-3d [data-max]").onclick = () => toggleMax($("#tile-3d"));

  // ------------------------------------------------------------------ 分段按钮
  function setupSeg(el, get, set) {
    const sync = () => $$("button", el).forEach((b) => b.classList.toggle("on", b.dataset.v === String(get())));
    el.addEventListener("click", (e) => {
      const b = e.target.closest("button");
      if (!b) return;
      set(b.dataset.v);
      sync();
    });
    sync();
    return sync;
  }

  // ------------------------------------------------------------------ TCP 控制卡片
  const stepSeg = $("#seg-step");
  STEPS.forEach((s, i) => {
    const b = document.createElement("button");
    b.dataset.v = String(i);
    b.textContent = s.label;
    b.title = `平移 ${s.lin * 1000} mm / 旋转 ${s.ang}°`;
    stepSeg.appendChild(b);
  });
  setupSeg($("#seg-frame"), () => S.prefs.frame, (v) => {
    Hold.releaseAll();
    S.prefs.frame = v;
    savePrefs();
  });
  setupSeg($("#seg-mode"), () => S.prefs.mode, (v) => {
    Hold.releaseAll();
    S.prefs.mode = v;
    savePrefs();
    renderJogLabels();
  });
  setupSeg(stepSeg, () => S.prefs.step, (v) => {
    S.prefs.step = +v;
    savePrefs();
    renderJogLabels();
  });

  const speedEl = $("#speed");
  speedEl.value = S.prefs.speed;
  speedEl.addEventListener("input", () => {
    S.prefs.speed = +speedEl.value;
    savePrefs();
    renderSpeed();
  });
  speedEl.parentElement.addEventListener("wheel", (e) => {
    e.preventDefault();
    const d = (e.deltaY < 0 ? 1 : -1) * (e.shiftKey ? 5 : 1);
    S.prefs.speed = Math.max(1, Math.min(100, S.prefs.speed + d));
    speedEl.value = S.prefs.speed;
    savePrefs();
    renderSpeed();
  }, { passive: false });

  function speedCaps() {
    const m = (S.cfg && S.cfg.motion) || {}, lim = (S.cfg && S.cfg.limits) || {};
    return {
      lin: Math.min(m.max_lin_speed || 0.25, lim.max_lin_speed || 0.5),
      ang: Math.min(m.max_ang_speed || 1.0, lim.max_ang_speed || 1.5),
    };
  }
  function renderSpeed() {
    const s = speedFrac(), c = speedCaps();
    setText($("#speed-val"), `${S.prefs.speed}%`);
    setText($("#speed-sub"), `线速度 ≤ ${(c.lin * s * 1000).toFixed(0)} mm/s · 角速度 ≤ ${deg(c.ang * s).toFixed(1)} °/s`);
  }
  function renderJogLabels() {
    const step = S.prefs.mode === "step";
    const st = STEPS[S.prefs.step] || STEPS[1];
    const [lt, lr] = $$(".jog-label", $("#card-jog"));
    setText(lt, step ? `平移 · 每次 ${st.lin * 1000} mm` : "平移 · 按住拖动，松开即停");
    setText(lr, step ? `旋转 · 每次 ${st.ang}°` : "旋转");
    stepSeg.style.opacity = step ? "1" : ".4";
  }

  $("#chk-lock").checked = S.prefs.lock;
  $("#chk-lock").onchange = (e) => {
    S.prefs.lock = e.target.checked;
    savePrefs();
  };
  $("#btn-rot-pad").onclick = () => {
    Hold.releaseAll();
    S.prefs.padRot = (S.prefs.padRot + 1) % 4;
    savePrefs();
    renderPadLabels();
  };
  $("#btn-freedrive").onclick = () => {
    const r = S.robot;
    if (!r || r.status !== "connected" || r.control !== "ok") return toastOnce("fd", "TCP 控制未启用");
    Hold.releaseAll();
    send({ t: "freedrive", on: !r.freedrive });
  };

  // 屏幕方向 (sx 向右, sy 向上) → 坐标轴分量 (a, b)，按摇杆旋转 k×90°
  function mapScreen(sx, sy) {
    switch (S.prefs.padRot) {
      case 1: return [-sy, sx];
      case 2: return [-sx, -sy];
      case 3: return [sy, -sx];
      default: return [sx, sy];
    }
  }
  function renderPadLabels() {
    const dirs = { t: [0, 1], r: [1, 0], b: [0, -1], l: [-1, 0] };
    for (const [id, names] of [["#pad-xy", ["X", "Y"]], ["#pad-r", ["Rx", "Ry"]]]) {
      const pad = $(id);
      for (const [k, d] of Object.entries(dirs)) {
        const [a, b] = mapScreen(d[0], d[1]);
        const i = a !== 0 ? 0 : 1;
        const sgn = (a || b) > 0 ? "+" : "−";
        const el = $(`.pad-lbl.${k}`, pad);
        setText(el, sgn + names[i]);
        el.className = `pad-lbl ${k} ${i === 0 ? "ax-x" : "ax-y"}`;
      }
    }
  }

  function shape(m) {
    if (m < DZ) return 0;
    return Math.pow((m - DZ) / (1 - DZ), 1.5);
  }

  const padResetters = [];

  function flashKnob(knob, x, y) {
    knob.style.transform = `translate(${x}px, ${y}px)`;
    setTimeout(() => (knob.style.transform = ""), 160);
  }

  // 圆形摇杆：xy 平移（轴 0/1）或旋转（轴 3/4）
  function setupPad(el, axisBase) {
    const knob = $(".pad-knob", el);
    const id = el.id;
    let active = false;
    const geom = (e) => {
      const r = el.getBoundingClientRect();
      const R = r.width / 2 - 19;
      let dx = (e.clientX - (r.left + r.width / 2)) / R;
      let dy = (e.clientY - (r.top + r.height / 2)) / R;
      const m = Math.hypot(dx, dy);
      if (m > 1) {
        dx /= m;
        dy /= m;
      }
      return { dx, dy, R };
    };
    const reset = () => {
      active = false;
      el.classList.remove("active");
      knob.style.transform = "";
    };
    padResetters.push(reset);
    const update = (e) => {
      let { dx, dy, R } = geom(e);
      let [a, b] = mapScreen(dx, -dy);
      if (S.prefs.lock) {
        if (Math.abs(a) >= Math.abs(b)) b = 0;
        else a = 0;
        const [sx, sy] = mapBack(a, b); // 锁轴时把滑块也吸附到该轴上
        dx = sx;
        dy = -sy;
      }
      knob.style.transform = `translate(${dx * R}px, ${dy * R}px)`;
      const m = Math.hypot(a, b);
      const k = m > 0 ? shape(m) / m : 0;
      const v = [0, 0, 0, 0, 0, 0];
      v[axisBase] = a * k;
      v[axisBase + 1] = b * k;
      Hold.set(id, v);
    };
    el.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      if (!canJog()) return;
      if (S.prefs.mode === "step") {
        const { dx, dy, R } = geom(e);
        if (Math.hypot(dx, dy) < DZ) return;
        const [a, b] = mapScreen(dx, -dy);
        const useA = Math.abs(a) >= Math.abs(b);
        const dir = Math.sign(useA ? a : b);
        sendStep(axisBase + (useA ? 0 : 1), dir);
        const back = mapBack(useA ? dir : 0, useA ? 0 : dir);
        flashKnob(knob, back[0] * R * 0.7, -back[1] * R * 0.7);
        return;
      }
      el.setPointerCapture(e.pointerId);
      active = true;
      el.classList.add("active");
      update(e);
    });
    el.addEventListener("pointermove", (e) => active && update(e));
    const end = () => {
      if (!active) return;
      reset();
      Hold.release(id);
    };
    el.addEventListener("pointerup", end);
    el.addEventListener("pointercancel", end);
    el.addEventListener("lostpointercapture", end);
  }
  // 坐标轴分量 → 屏幕方向（mapScreen 的逆）
  function mapBack(a, b) {
    switch (S.prefs.padRot) {
      case 1: return [b, -a];
      case 2: return [-a, -b];
      case 3: return [-b, a];
      default: return [a, b];
    }
  }

  // 竖直滑杆：Z（轴 2）或 Rz（轴 5）
  function setupVSlider(el, axis) {
    const knob = $(".vs-knob", el);
    const id = el.id;
    let active = false;
    const geom = (e) => {
      const r = el.getBoundingClientRect();
      const R = r.height / 2 - 14;
      const y = Math.max(-1, Math.min(1, ((r.top + r.height / 2) - e.clientY) / R));
      return { y, R };
    };
    const reset = () => {
      active = false;
      el.classList.remove("active");
      knob.style.transform = "";
    };
    padResetters.push(reset);
    const update = (e) => {
      const { y, R } = geom(e);
      knob.style.transform = `translateY(${-y * R}px)`;
      const v = [0, 0, 0, 0, 0, 0];
      v[axis] = Math.sign(y) * shape(Math.abs(y));
      Hold.set(id, v);
    };
    el.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      if (!canJog()) return;
      if (S.prefs.mode === "step") {
        const { y, R } = geom(e);
        if (Math.abs(y) < DZ) return;
        sendStep(axis, Math.sign(y));
        flashKnob(knob, 0, -Math.sign(y) * R * 0.7);
        return;
      }
      el.setPointerCapture(e.pointerId);
      active = true;
      el.classList.add("active");
      update(e);
    });
    el.addEventListener("pointermove", (e) => active && update(e));
    const end = () => {
      if (!active) return;
      reset();
      Hold.release(id);
    };
    el.addEventListener("pointerup", end);
    el.addEventListener("pointercancel", end);
    el.addEventListener("lostpointercapture", end);
  }

  function sendStep(axis, dir) {
    const st = STEPS[S.prefs.step] || STEPS[1];
    send({ t: "step", axis, dir, frame: S.prefs.frame, speed: speedFrac(), lin: st.lin, ang: (st.ang * Math.PI) / 180 });
  }

  setupPad($("#pad-xy"), 0);
  setupPad($("#pad-r"), 3);
  setupVSlider($("#sl-z"), 2);
  setupVSlider($("#sl-rz"), 5);

  // ------------------------------------------------------------------ 停止 / 安全释放
  $("#btn-stop").onclick = () => {
    stopAll();
    toast("已发送停止", "warning", 1800);
  };
  document.addEventListener("keydown", (e) => {
    const typing = e.target.closest("input, select, textarea");
    if (e.key === "Escape" || (e.code === "Space" && !typing)) {
      e.preventDefault();
      stopAll();
    }
  });
  window.addEventListener("blur", () => {
    Hold.releaseAll();
    GotoHold.stop();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      Hold.releaseAll();
      GotoHold.stop();
    }
  });

  // ------------------------------------------------------------------ 机械臂连接
  const ipEl = $("#robot-ip"), simEl = $("#chk-sim");
  async function connectToggle() {
    const r = S.robot;
    if (r && (r.status === "connected" || r.status === "connecting")) {
      Hold.releaseAll();
      GotoHold.stop();
      await api("POST", "/api/robot/disconnect");
      return;
    }
    const ip = ipEl.value.trim();
    if (!simEl.checked && !/^[\w.-]+$/.test(ip)) {
      toast("请输入机械臂 IP，或勾选模拟模式", "warning");
      ipEl.focus();
      return;
    }
    await api("POST", "/api/robot/connect", { ip, simulate: simEl.checked });
  }
  $("#btn-connect").onclick = () => connectToggle().catch(() => {});
  ipEl.addEventListener("keydown", (e) => e.key === "Enter" && connectToggle().catch(() => {}));
  $$("[data-dash]").forEach((b) => {
    b.id = `dash-${b.dataset.dash}`;
    b.onclick = async () => {
      const res = await api("POST", "/api/robot/dashboard", { cmd: b.dataset.dash }).catch(() => null);
      if (res) toast(res.msg, "success");
    };
  });
  $("#btn-enable-ctrl").onclick = () => api("POST", "/api/robot/enable_control").catch(() => {});

  // ------------------------------------------------------------------ 夹爪
  const gPos = $("#grip-pos"), gSpeed = $("#grip-speed"), gForce = $("#grip-force");
  gSpeed.value = S.prefs.gripSpeed;
  gForce.value = S.prefs.gripForce;
  let gDragging = false, gPending = null, gTimer = null;
  function gripSend(pos) {
    gPending = pos;
    if (gTimer) return;
    const flush = () => {
      if (gPending == null) {
        gTimer = null;
        return;
      }
      send({ t: "gripper", pos: gPending / 100, speed: S.prefs.gripSpeed / 100, force: S.prefs.gripForce / 100 });
      gPending = null;
      gTimer = setTimeout(flush, 90);
    };
    flush();
  }
  function gripOk() {
    const g = S.gripper;
    if (!g || g.status !== "connected") return toastOnce("grip", "夹爪未连接（连接机械臂时会自动连接夹爪）"), false;
    if (!g.active) return toastOnce("grip", "夹爪未激活，请先点击“激活夹爪”"), false;
    return true;
  }
  $("#btn-grip-open").onclick = () => {
    if (!gripOk()) return;
    gPos.value = 0;
    gripSend(0);
  };
  $("#btn-grip-close").onclick = () => {
    if (!gripOk()) return;
    gPos.value = 100;
    gripSend(100);
  };
  gPos.addEventListener("pointerdown", () => (gDragging = true));
  window.addEventListener("pointerup", () => (gDragging = false));
  gPos.addEventListener("input", () => gripOk() && gripSend(+gPos.value));
  gPos.parentElement.addEventListener("wheel", (e) => {
    e.preventDefault();
    if (!gripOk()) return;
    gPos.value = Math.max(0, Math.min(100, +gPos.value + (e.deltaY > 0 ? 5 : -5)));
    gripSend(+gPos.value);
  }, { passive: false });
  const syncGripVals = () => {
    S.prefs.gripSpeed = +gSpeed.value;
    S.prefs.gripForce = +gForce.value;
    savePrefs();
    setText($("#grip-speed-val"), `${gSpeed.value}%`);
    setText($("#grip-force-val"), `${gForce.value}%`);
  };
  gSpeed.oninput = syncGripVals;
  gForce.oninput = syncGripVals;
  syncGripVals();
  $("#btn-grip-act").onclick = () => {
    if (confirm("激活时夹爪会完全张开再闭合一次，请确认夹爪之间没有手或易损物体。继续？"))
      api("POST", "/api/gripper/activate").catch(() => {});
  };

  // ------------------------------------------------------------------ 位姿库
  function renderPoses() {
    const list = $("#pose-list");
    list.textContent = "";
    const poses = (S.cfg && S.cfg.poses) || [];
    if (!poses.length) {
      const d = document.createElement("div");
      d.className = "pose-empty";
      d.textContent = "还没有记录位姿";
      list.appendChild(d);
      return;
    }
    for (const p of poses) {
      const row = document.createElement("div");
      row.className = "pose-item";
      const name = document.createElement("span");
      name.className = "name";
      name.textContent = p.name;
      name.id = `pose-name-${p.id}`;
      name.dataset.name = p.name;
      const t = p.tcp || [];
      name.title = `X ${fmt(t[0] * 1000, 1)}  Y ${fmt(t[1] * 1000, 1)}  Z ${fmt(t[2] * 1000, 1)} mm（双击改名）`;
      name.ondblclick = async () => {
        const nn = prompt("位姿名称", p.name);
        if (nn && nn.trim()) S.cfg.poses = await api("PATCH", `/api/poses/${p.id}`, { name: nn.trim() }).catch(() => S.cfg.poses);
        renderPoses();
      };
      const go = document.createElement("button");
      go.className = "btn small primary go";
      go.textContent = "按住前往";
      go.id = `pose-go-${p.id}`;
      go.dataset.name = `按住前往「${p.name}」`;
      go.onmouseenter = () => robot3d.setGhost(p.q);
      go.onmouseleave = () => GotoHold.id !== p.id && robot3d.setGhost(null);
      go.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        if (!canJog()) return;
        go.setPointerCapture(e.pointerId);
        robot3d.setGhost(p.q);
        GotoHold.start(p.id, go);
      });
      const end = () => GotoHold.id === p.id && GotoHold.stop();
      go.addEventListener("pointerup", end);
      go.addEventListener("pointercancel", end);
      go.addEventListener("lostpointercapture", end);
      const del = document.createElement("button");
      del.className = "icon-btn danger";
      del.textContent = "✕";
      del.title = "删除";
      del.id = `pose-del-${p.id}`;
      del.dataset.name = `删除「${p.name}」`;
      del.onclick = async () => {
        if (!confirm(`删除位姿“${p.name}”？`)) return;
        S.cfg.poses = await api("DELETE", `/api/poses/${p.id}`).catch(() => S.cfg.poses);
        renderPoses();
      };
      row.append(name, go, del);
      list.appendChild(row);
    }
  }
  $("#btn-pose-add").onclick = async () => {
    const poses = await api("POST", "/api/poses", {}).catch(() => null);
    if (poses) {
      S.cfg.poses = poses;
      renderPoses();
      toast(`已记录：${poses[poses.length - 1].name}`, "success");
    }
  };

  // ------------------------------------------------------------------ 设置
  $$("[data-ws]").forEach((el) => {
    el.id = `ws-${el.dataset.ws}`;
    el.dataset.name = `${el.dataset.ws[0].toUpperCase()} ${el.dataset.ws[1] === "0" ? "下限" : "上限"}`;
  });
  $$("[data-mo]").forEach((el) => {
    el.id = `mo-${el.dataset.mo}`;
    el.dataset.name = clean((el.previousElementSibling || {}).textContent) || el.dataset.mo;
  });
  function fillSettings() {
    const ws = S.cfg.workspace, mo = S.cfg.motion;
    $("#ws-enabled").checked = !!ws.enabled;
    for (const k of "xyz") {
      $(`[data-ws="${k}0"]`).value = ws[k][0];
      $(`[data-ws="${k}1"]`).value = ws[k][1];
    }
    $$("[data-mo]").forEach((el) => (el.value = mo[el.dataset.mo]));
    robot3d.setWorkspace(ws);
  }
  $("#btn-zmin").onclick = () => {
    const r = S.robot;
    if (!r || !r.tcp) return toast("机械臂未连接", "warning");
    $('[data-ws="z0"]').value = (Math.floor(r.tcp[2] * 200) / 200).toFixed(3);
    toast("已填入当前 TCP 高度，点击“保存限位”生效", "info");
  };
  $("#btn-ws-save").onclick = async () => {
    const w = { enabled: $("#ws-enabled").checked };
    for (const k of "xyz") w[k] = [+$(`[data-ws="${k}0"]`).value, +$(`[data-ws="${k}1"]`).value];
    const cfg = await api("POST", "/api/settings", { workspace: w }).catch(() => null);
    if (cfg) {
      S.cfg = cfg;
      fillSettings();
      toast("工作空间限位已保存", "success");
    }
  };
  $("#btn-mo-save").onclick = async () => {
    const m = {};
    $$("[data-mo]").forEach((el) => (m[el.dataset.mo] = +el.value));
    const cfg = await api("POST", "/api/settings", { motion: m }).catch(() => null);
    if (cfg) {
      S.cfg = cfg;
      fillSettings();
      renderSpeed();
      toast("运动参数已保存（超出安全上限的值已被截断）", "success");
    }
  };

  // ------------------------------------------------------------------ 相机
  const tile3d = $("#tile-3d");
  const camTiles = {};
  function buildCam(role) {
    const node = $("#tpl-cam").content.firstElementChild.cloneNode(true);
    const nid = (node.id = `tile-${role}`);
    for (const [sel, suffix] of [["[data-max]", "max"], ["[data-cfg]", "cfg"], ["[data-open-cfg]", "setup"],
      ["[data-close]", "cfg-done"], ["[data-scan]", "scan"], [".tile-body", "view"]])
      $(sel, node).id = `${nid}-${suffix}`;
    const SEL_NAMES = { device: "设备", res: "分辨率", fps: "帧率", depth: "深度", depth_max: "深度显示范围" };
    $$("[data-k]", node).forEach((el) => {
      el.id = `${nid}-${el.dataset.k}`;
      el.dataset.name = SEL_NAMES[el.dataset.k] || el.dataset.k;
    });
    views.insertBefore(node, tile3d);
    const t = {
      role,
      node,
      img: $("img.stream", node),
      body: $(".tile-body", node),
      ph: $(".placeholder", node),
      overlay: $(".status-overlay", node),
      panel: $(".cam-cfg", node),
      dot: $(".dot", node),
      meta: $(".tile-meta", node),
      segView: $(".seg-view", node),
      hint: $(".cfg-hint", node),
      sel: {},
      url: null, // 正在显示的一帧（blob URL）
      loading: null, // 正在解码的一帧
      next: null, // 解码期间又到的最新一帧
    };
    $$("[data-k]", node).forEach((el) => (t.sel[el.dataset.k] = el));
    $("[data-max]", node).onclick = () => toggleMax(node);
    $(".tile-body", node).addEventListener("dblclick", (e) => {
      if (!e.target.closest(".cam-cfg, .placeholder")) toggleMax(node);
    });
    const openCfg = () => {
      t.panel.hidden = !t.panel.hidden;
      if (!t.panel.hidden) {
        fillCamCfg(t);
        if (!S.devices) scanDevices();
      }
    };
    $("[data-cfg]", node).onclick = openCfg;
    $("[data-open-cfg]", node).onclick = openCfg;
    $("[data-close]", node).onclick = () => (t.panel.hidden = true);
    $("[data-scan]", node).onclick = () => scanDevices();
    for (const el of Object.values(t.sel)) el.addEventListener("change", () => applyCam(t));
    t.segView.addEventListener("click", (e) => {
      const b = e.target.closest("button");
      if (b) api("POST", `/api/cameras/${role}/view`, { view: b.dataset.view }).catch(() => {});
    });
    camTiles[role] = t;
  }

  // ------------------------------------------------------------------ 相机画面（/ws/cams 二进制帧）
  // 不用 <img src="/stream/…"> 的 MJPEG：浏览器对同一主机最多 6 条 HTTP 连接，
  // 开两个页面、6 路画面就会把按钮、录制等普通请求全部堵死。
  function showFrame(t, blob) {
    if (t.loading) return void (t.next = blob); // 上一帧还没解码完：只留最新一帧
    const url = (t.loading = URL.createObjectURL(blob));
    t.img.onload = t.img.onerror = () => {
      if (t.url) URL.revokeObjectURL(t.url); // 新帧显示出来以后再释放旧帧
      t.url = url;
      t.loading = null;
      const next = t.next;
      t.next = null;
      if (next) showFrame(t, next);
    };
    t.img.src = url;
  }
  function clearFrame(t) {
    t.img.onload = t.img.onerror = null;
    t.img.removeAttribute("src");
    for (const u of [t.url, t.loading]) if (u) URL.revokeObjectURL(u);
    t.url = t.loading = t.next = null;
  }
  const CamWs = {
    ws: null,
    sent: null, // 已订阅的相机（"third_1,wrist"）
    connect() {
      const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/cams`);
      ws.binaryType = "arraybuffer";
      this.ws = ws;
      ws.onopen = () => {
        this.sent = null;
        this.sync();
      };
      ws.onmessage = (ev) => {
        const t = camTiles[ROLES[new Uint8Array(ev.data, 0, 1)[0]]];
        if (t) showFrame(t, new Blob([new Uint8Array(ev.data, 1)], { type: "image/jpeg" }));
      };
      ws.onclose = () => {
        this.ws = null;
        Object.values(camTiles).forEach(clearFrame); // 断线时不留旧画面，免得误以为是实时的
        setTimeout(() => this.connect(), 1000);
      };
    },
    // 订阅已配置的相机；页面在后台时不收画面（正在录这个标签页时除外）
    sync() {
      const idle = document.hidden && !Screen.mr;
      const roles = S.cfg && !idle ? ROLES.filter((r) => S.cfg.cameras[r].source !== "none") : [];
      const key = roles.join(",");
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN || key === this.sent) return;
      this.sent = key;
      this.ws.send(JSON.stringify({ roles }));
    },
  };
  document.addEventListener("visibilitychange", () => CamWs.sync());

  async function scanDevices() {
    const hints = Object.values(camTiles).map((t) => t.hint);
    hints.forEach((h) => setText(h, "正在扫描设备…"));
    try {
      S.devices = await api("GET", "/api/cameras/devices");
    } catch (e) {
      S.devices = null;
    }
    hints.forEach((h) => setText(h, ""));
    Object.values(camTiles).forEach(fillCamCfg);
  }

  function opt(sel, value, text, disabled) {
    const o = document.createElement("option");
    o.value = value;
    o.textContent = text;
    if (disabled) o.disabled = true;
    sel.appendChild(o);
  }

  function deviceValue(spec) {
    if (spec.source === "realsense") return `rs:${spec.serial}`;
    if (spec.source === "uvc") return `uvc:${spec.index}`;
    return spec.source;
  }

  function fillCamCfg(t) {
    if (!S.cfg) return;
    const spec = S.cfg.cameras[t.role];
    const dev = S.devices || { realsense: [], hint: "", resolutions: [[424, 240], [640, 480], [848, 480], [1280, 720]], fps: [6, 15, 30, 60] };
    const s = t.sel;
    // 设备
    s.device.textContent = "";
    opt(s.device, "none", "无（关闭）");
    const usedBy = {};
    for (const r of ROLES) {
      const c = S.cfg.cameras[r];
      if (c.source === "realsense" && c.serial) usedBy[c.serial] = r;
    }
    const seen = new Set();
    for (const d of dev.realsense) {
      seen.add(d.serial);
      const u = usedBy[d.serial];
      const note = u && u !== t.role ? `（当前用于 ${S.cfg.cameras[u].label}）` : "";
      opt(s.device, `rs:${d.serial}`, `RealSense ${d.name} · ${d.serial}${d.usb ? ` · USB ${d.usb}` : ""}${note}`);
    }
    if (spec.source === "realsense" && spec.serial && !seen.has(spec.serial))
      opt(s.device, `rs:${spec.serial}`, `RealSense ${spec.serial}${S.devices ? "（未检测到）" : ""}`);
    for (let i = 0; i < 3; i++) opt(s.device, `uvc:${i}`, `USB 摄像头 ${i}（无深度）`);
    opt(s.device, "test", "测试图案（无硬件调试用）");
    s.device.value = deviceValue(spec);
    // 分辨率 / 帧率
    s.res.textContent = "";
    for (const [w, h] of dev.resolutions) opt(s.res, `${w}x${h}`, `${w}×${h}`);
    if (!dev.resolutions.some(([w, h]) => w === spec.width && h === spec.height)) opt(s.res, `${spec.width}x${spec.height}`, `${spec.width}×${spec.height}`);
    s.res.value = `${spec.width}x${spec.height}`;
    s.fps.textContent = "";
    for (const f of dev.fps) opt(s.fps, String(f), `${f} fps`);
    if (!dev.fps.includes(spec.fps)) opt(s.fps, String(spec.fps), `${spec.fps} fps`);
    s.fps.value = String(spec.fps);
    // 深度
    const depthOk = spec.source === "realsense" || spec.source === "test";
    s.depth.checked = !!spec.depth;
    s.depth.disabled = !depthOk;
    s.depth_max.textContent = "";
    for (const m of DEPTH_RANGES) opt(s.depth_max, String(m), `0 – ${m} m`);
    if (!DEPTH_RANGES.includes(spec.depth_max)) opt(s.depth_max, String(spec.depth_max), `0 – ${spec.depth_max} m`);
    s.depth_max.value = String(spec.depth_max);
    s.depth_max.disabled = !spec.depth;
    if (!t.hint.textContent || t.hint.textContent !== "正在扫描设备…") {
      let h = (S.devices && S.devices.hint) || "";
      if (S.devices && !S.devices.realsense.length && !h) h = "未检测到 RealSense，请检查 USB 3 连接后点 ↻ 重新扫描";
      setText(t.hint, h);
    }
  }

  async function applyCam(t) {
    const s = t.sel;
    const [src, arg] = s.device.value.split(/:(.*)/s);
    const [w, h] = s.res.value.split("x").map(Number);
    const spec = {
      source: src,
      serial: src === "realsense" || src === "rs" ? arg : "",
      index: src === "uvc" ? +arg : 0,
      width: w,
      height: h,
      fps: +s.fps.value,
      depth: s.depth.checked,
      depth_max: +s.depth_max.value,
    };
    if (src === "rs") spec.source = "realsense";
    try {
      await api("POST", `/api/cameras/${t.role}`, spec);
    } catch (e) {}
    try {
      const cfg = await api("GET", "/api/config");
      S.cfg.cameras = cfg.cameras;
    } catch (e) {}
    Object.values(camTiles).forEach(fillCamCfg);
    renderCams();
  }

  function camMeta(spec, st) {
    if (spec.source === "none") return "未配置";
    const src = spec.source === "realsense" ? `RealSense ${spec.serial}` : spec.source === "uvc" ? `USB ${spec.index}` : "测试图案";
    let m = `${src} · ${spec.width}×${spec.height}@${spec.fps}`;
    if (spec.depth) m += " · 深度";
    if (st && st.status === "running") m += ` · ${st.fps.toFixed(0)} fps`;
    return m;
  }

  function renderCams() {
    if (!S.cfg) return;
    let running = 0;
    for (const role of ROLES) {
      const t = camTiles[role];
      const spec = S.cfg.cameras[role];
      const st = (S.cams && S.cams[role]) || { status: "off", error: "", fps: 0, view: "color" };
      const on = spec.source !== "none";
      if (st.status === "running") running++;
      setText($(".tile-title", t.node), spec.label);
      t.body.dataset.name = `${spec.label} 画面`;
      setText(t.meta, camMeta(spec, st));
      t.ph.hidden = on;
      if (!on && t.url) clearFrame(t);
      t.img.style.visibility = on && t.url && st.status !== "error" ? "visible" : "hidden";
      setCls(t.dot, "dot", st.status === "running" ? "on" : st.status === "starting" ? "busy" : st.status === "error" ? "err" : "");
      let ov = "", err = false;
      if (on && st.status === "starting") ov = "正在启动相机…";
      else if (on && st.status === "error") (ov = st.error || "相机错误"), (err = true);
      setText(t.overlay, ov);
      setCls(t.overlay, "status-overlay", ov ? (err ? "show err" : "show") : "");
      t.segView.hidden = !(on && spec.depth);
      $$("button", t.segView).forEach((b) => b.classList.toggle("on", b.dataset.view === st.view));
    }
    CamWs.sync();
    const p = $("#pill-cams");
    setText(p.lastChild, `相机 ${running}/3`);
    const configured = ROLES.filter((r) => S.cfg.cameras[r].source !== "none").length;
    setCls(p, "pill", running === 0 ? (configured ? "err" : "") : running < configured ? "warn" : "ok");
  }

  // ------------------------------------------------------------------ 状态渲染
  function numCells(el, labels) {
    el.textContent = "";
    return labels.map((l) => {
      const d = document.createElement("div");
      d.className = "num";
      const s = document.createElement("span");
      s.textContent = l;
      const b = document.createElement("b");
      b.textContent = "—";
      d.append(s, b);
      el.appendChild(d);
      return b;
    });
  }
  const cellsTcp = numCells($("#st-tcp"), ["X", "Y", "Z"]);
  const cellsRot = numCells($("#st-rot"), ["Rx", "Ry", "Rz"]);
  const cellsJ = numCells($("#st-joints"), ["基座", "肩", "肘", "腕1", "腕2", "腕3"]);
  $("#st-tcp").title = "TCP 位置（基座系，mm）";
  $("#st-rot").title = "TCP 姿态，旋转矢量（rad，与示教器一致）";
  $("#st-joints").title = "关节角（°）";

  function pill(id, mod, text) {
    const p = $(id);
    setCls(p, "pill", mod);
    setText(p.lastChild, text);
  }

  function renderRobot() {
    const r = S.robot || {};
    const st = r.status || "disconnected";
    const connected = st === "connected";
    // 连接卡片
    const btn = $("#btn-connect");
    setText(btn, connected || st === "connecting" ? "断开" : "连接");
    setCls(btn, "btn", connected || st === "connecting" ? "" : "primary");
    const badge = $("#robot-badge");
    const badgeMap = {
      disconnected: ["", "未连接"],
      connecting: ["warn", "连接中…"],
      connected: ["ok", r.sim ? "模拟" : "已连接"],
      error: ["err", "错误"],
    };
    const [bm, bt] = badgeMap[st] || ["", st];
    setCls(badge, "badge", bm);
    setText(badge, bt);
    ipEl.disabled = simEl.disabled = connected || st === "connecting";
    $("#dash-row").hidden = !(connected && !r.sim);
    $("#btn-enable-ctrl").hidden = r.control === "ok" || r.control === "connecting";
    let msg = "";
    if (st === "error") msg = r.error;
    else if (connected && r.control !== "ok") msg = r.control_error || (r.control === "connecting" ? "正在启用 TCP 控制…" : "控制未启用：点击“启用控制”");
    setText($("#robot-msg"), msg || "");

    // 顶栏
    pill("#pill-robot", { connected: "ok", connecting: "warn", error: "err" }[st] || "",
      connected ? `机械臂 ${r.sim ? "模拟" : r.ip}` : st === "connecting" ? "机械臂 连接中" : st === "error" ? "机械臂 错误" : "机械臂 未连接");
    const ctrlMap = { ok: ["ok", "控制 已启用"], connecting: ["warn", "控制 启用中"], waiting: ["warn", "控制 等待运行"], off: ["", "控制 未启用"] };
    const [cm, ct] = connected ? ctrlMap[r.control] || ["", "控制 —"] : ["", "控制 —"];
    pill("#pill-ctrl", r.freedrive ? "warn" : cm, r.freedrive ? "自由拖动中" : ct);
    if (connected && r.safety_mode != null) pill("#pill-safety", [1, 2].includes(r.safety_mode) ? "ok" : "err", `安全 ${r.safety_mode_text}`);
    else pill("#pill-safety", "", "安全 —");

    // TCP 控制卡片
    const card = $("#card-jog");
    const ctrlOk = connected && r.control === "ok";
    card.classList.toggle("disabled", !ctrlOk);
    card.classList.toggle("fd", ctrlOk && !!r.freedrive);
    let block = "";
    if (!connected) block = "连接机械臂后可用";
    else if (r.control === "waiting") block = "等待机器人进入运行状态";
    else if (r.control === "connecting") block = "正在启用控制…";
    else if (r.control !== "ok") block = "TCP 控制未启用";
    setText($("#jog-blocker"), block);
    const fd = $("#btn-freedrive");
    setCls(fd, "btn small grow", r.freedrive ? "on" : "");
    setText(fd, r.freedrive ? "关闭自由拖动" : "自由拖动");
    if (!ctrlOk && (Hold.timer || GotoHold.timer)) {
      Hold.releaseAll();
      GotoHold.stop();
    }

    // 状态卡片
    const mb = $("#st-motion");
    const motion = r.freedrive ? "自由拖动" : MOTION_TEXT[r.motion] || "静止";
    setCls(mb, "badge", r.motion || r.freedrive ? "warn" : "");
    setText(mb, motion);
    setText($("#st-mode"), connected ? r.robot_mode_text : "—");
    setText($("#st-safety"), connected ? r.safety_mode_text : "—");
    setText($("#st-scale"), connected && r.speed_scaling != null ? `${(r.speed_scaling * 100).toFixed(0)}%` : "—");
    const v = r.tcp_speed;
    setText($("#st-speed"), connected && v ? `${(Math.hypot(v[0], v[1], v[2]) * 1000).toFixed(1)} mm/s` : "—");
    const tcp = connected ? r.tcp : null;
    cellsTcp.forEach((b, i) => setText(b, tcp ? (tcp[i] * 1000).toFixed(1) : "—"));
    cellsRot.forEach((b, i) => setText(b, tcp ? tcp[3 + i].toFixed(3) : "—"));
    $("#st-rot").title = r.rpy ? `RPY：${r.rpy.map((x) => deg(x).toFixed(1)).join(" / ")} °` : "";
    cellsJ.forEach((b, i) => setText(b, connected && r.q ? deg(r.q[i]).toFixed(1) : "—"));

    // 3D
    const g = S.gripper;
    robot3d.setState(connected ? r.q : null, tcp, g && g.status === "connected" ? g.pos : null);
    $("#empty-3d").hidden = !!(connected && r.q);
  }

  function renderGripper() {
    const g = S.gripper || {};
    const st = g.status || "off";
    const connected = st === "connected";
    let mod = "", text = "未连接";
    if (st === "connecting") (mod = "warn"), (text = "连接中…");
    else if (st === "error") (mod = "err"), (text = "错误");
    else if (connected && g.active) (mod = "ok"), (text = g.sim ? "模拟" : "已激活");
    else if (connected) (mod = "warn"), (text = g.sta_text || "未激活");
    setCls($("#grip-badge"), "badge", mod);
    setText($("#grip-badge"), text);
    pill("#pill-gripper", mod, connected || st !== "off" ? `夹爪 ${text}` : "夹爪 —");
    const usable = connected && g.active;
    $("#btn-grip-open").disabled = $("#btn-grip-close").disabled = !usable;
    gPos.disabled = !usable;
    $("#btn-grip-act").hidden = !(connected && !g.active);
    const pos = g.pos;
    $("#grip-actual").style.width = connected && pos != null ? `${(pos / 255) * 100}%` : "0";
    if (!gDragging && gPending == null && connected && g.target != null) gPos.value = Math.round((g.target / 255) * 100);
    let info = "—";
    if (st === "error") info = g.error;
    else if (connected) {
      info = `实际 ${pos != null ? Math.round((pos / 255) * 100) : "—"}% · ${g.obj_text}`;
      if (g.fault) info += ` · 故障码 ${g.fault}`;
    } else if (st === "off") info = "连接机械臂时自动连接（需 Robotiq URCap）";
    setText($("#grip-info"), info);
  }

  function renderServer() {
    pill("#pill-server", S.wsOpen ? "ok" : "err", S.wsOpen ? "服务器" : "服务器 断开");
  }

  // ------------------------------------------------------------------ WebSocket
  function connectWs() {
    const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws?cid=${encodeURIComponent(CID)}`);
    S.ws = ws;
    ws.onopen = async () => {
      S.wsOpen = true;
      Clock.start();
      renderServer();
      if (S.wsEverOpen) await loadConfig().catch(() => {}); // 服务器可能重启过：重新拉取配置
      S.wsEverOpen = true;
    };
    ws.onmessage = (ev) => {
      const m = JSON.parse(ev.data);
      if (m.type === "pong") return Clock.pong(m);
      if (m.type !== "state") return;
      S.robot = m.robot;
      S.gripper = m.gripper;
      S.cams = m.cameras;
      for (const e of m.events || []) if (e.t * 1000 > PAGE_T0 - 3000) toast(e.msg, e.level, undefined, true);
      renderRobot();
      renderGripper();
      renderCams();
      if (m.rec) Rec.update(m.rec);
    };
    ws.onclose = () => {
      const was = S.wsOpen;
      S.wsOpen = false;
      Clock.stop();
      Hold.releaseAll();
      GotoHold.stop();
      renderServer();
      renderRobot();
      if (was) toast("与服务器的连接断开，正在重连…", "error");
      setTimeout(connectWs, 1000);
    };
  }

  async function loadConfig() {
    S.cfg = await api("GET", "/api/config");
    if (!ipEl.value) ipEl.value = S.cfg.robot.ip || "";
    simEl.checked = !!S.cfg.robot.simulate;
    fillSettings();
    renderPoses();
    renderSpeed();
    Object.values(camTiles).forEach(fillCamCfg);
    renderCams();
    Rec.fillTasks();
    Rec.chipSig = "";
    Rec.render();
  }

  // ------------------------------------------------------------------ 录制：界面录屏
  // 录下这个标签页（getDisplayMedia → MediaRecorder），每秒一块按顺序上传；导出 gui / mixed 数据时从这里截图。
  const Screen = {
    stream: null,
    surface: "",
    mr: null,
    chain: Promise.resolve(),
    fails: 0,
    supported: () => !!(navigator.mediaDevices && navigator.mediaDevices.getDisplayMedia && window.MediaRecorder),
    async request() {
      if (!this.supported()) {
        toast("当前浏览器不能录屏：请用 Chrome / Edge，并通过 localhost 或 https 打开本页", "warning", 6000);
        return false;
      }
      let stream;
      try {
        stream = await navigator.mediaDevices.getDisplayMedia({
          video: { frameRate: { ideal: 15, max: 15 }, width: { max: 1920 }, height: { max: 1200 }, displaySurface: "browser" },
          audio: false,
          preferCurrentTab: true,
          selfBrowserSurface: "include",
          surfaceSwitching: "exclude",
          monitorTypeSurfaces: "exclude",
        });
      } catch (e) {
        if (e.name !== "NotAllowedError" && e.name !== "AbortError") toast(`录屏授权失败：${e.message || e.name}`, "error");
        return false;
      }
      this.release();
      this.stream = stream;
      const track = stream.getVideoTracks()[0];
      this.surface = (track && track.getSettings && track.getSettings().displaySurface) || "";
      if (track) track.addEventListener("ended", () => this.onEnded(stream));
      if (this.surface && this.surface !== "browser")
        toast("选的不是浏览器标签页：录屏画面和界面坐标对不上，建议停止共享后重新选择“此标签页”", "warning", 7000);
      Rec.render();
      return true;
    },
    onEnded(stream) {
      if (this.stream !== stream) return;
      this.stream = null;
      this.surface = "";
      if (Rec.mine()) toast("录屏已停止（录制还在继续，可点“授权录屏”补上）", "warning", 5000);
      Rec.render();
    },
    release() {
      if (this.stream) this.stream.getTracks().forEach((t) => t.stop());
      this.stream = null;
      this.surface = "";
    },
    begin(eid) {
      if (!this.stream || this.mr) return;
      const mime = ["video/webm;codecs=vp9", "video/webm;codecs=vp8", "video/webm"].find((m) => MediaRecorder.isTypeSupported(m));
      let mr;
      try {
        mr = new MediaRecorder(this.stream, { mimeType: mime, videoBitsPerSecond: 2.5e6 });
      } catch (e) {
        toast(`无法开始录屏：${e.message || e.name}`, "error");
        this.release(); // 不释放的话每次状态推送都会重试
        return;
      }
      // 同一段录制里每次重新授权都是一个新的分段（服务器存成 screen_<i>.webm）
      const seg = `${eid}-${Date.now().toString(36)}`;
      let seq = 0, start0 = Clock.now();
      mr.onstart = () => (start0 = Clock.now());
      mr.ondataavailable = (e) => e.data && e.data.size && this.upload(eid, seg, seq++, start0, e.data);
      mr.onstop = () => {
        if (this.mr === mr) this.mr = null;
        Rec.render();
      };
      this.mr = mr;
      this.fails = 0;
      mr.start(1000);
      Rec.render();
    },
    upload(eid, seg, seq, start, blob) {
      const q = new URLSearchParams({ id: eid, seg, seq, start, off: Clock.off ?? 0 });
      this.chain = this.chain.then(async () => {
        for (let i = 0; i < 3; i++) {
          try {
            const r = await fetch(`/api/rec/screen?${q}`, { method: "POST", headers: { "X-CID": CID }, body: blob });
            if (r.ok || r.status === 409) return; // 409：录制已经结束，剩下的块不要了
          } catch (e) {}
          await new Promise((res) => setTimeout(res, 400));
        }
        this.fails++;
      });
    },
    // 结束录屏并等最后一块传完（最多 8 秒）
    stop() {
      const mr = this.mr;
      if (!mr || mr.state === "inactive") return this.chain;
      return new Promise((resolve) => {
        const timer = setTimeout(resolve, 8000);
        mr.addEventListener("stop", () => this.chain.then(() => (clearTimeout(timer), resolve())), { once: true });
        try {
          mr.stop();
        } catch (e) {
          clearTimeout(timer);
          resolve();
        }
      });
    },
    abort() {
      const mr = this.mr;
      this.mr = null;
      if (mr && mr.state !== "inactive") {
        try {
          mr.stop();
        } catch (e) {}
      }
    },
  };

  // ------------------------------------------------------------------ 录制：面板
  const OUTCOME_TEXT = {
    success: ["ok", "成功"], fail: ["err", "失败"], timeout: ["warn", "超时"], disk_full: ["warn", "磁盘满"],
    aborted: ["warn", "中断"], incomplete: ["warn", "未完成"], broken: ["err", "损坏"],
  };
  const mmss = (sec) => {
    const v = Math.max(0, Math.floor(sec || 0));
    return `${String(Math.floor(v / 60)).padStart(2, "0")}:${String(v % 60).padStart(2, "0")}`;
  };
  const clientInfo = () => ({
    vw: innerWidth, vh: innerHeight, dpr: devicePixelRatio, sw: screen.width, sh: screen.height,
    ua: navigator.userAgent, lang: navigator.language,
  });
  const camLabel = (role) => (S.cfg && S.cfg.cameras[role] && S.cfg.cameras[role].label) || role;

  const Rec = {
    snap: { state: "idle" },
    seq: null, // 上次看到的 saved_seq，变了说明有新录制保存完，刷新列表
    busy: false,
    stopping: false,
    ended: new Set(), // 本页已经点过结束/丢弃的录制，服务器状态还没跟上时不要重新开始记录
    says: [],
    list: [],
    chipSig: "",
    checkSig: "",
    mine() {
      const s = this.snap;
      return s.state === "recording" && s.owner === CID && !this.ended.has(s.id);
    },
    update(snap) {
      if (this.seq !== null && snap.saved_seq !== this.seq) this.loadList();
      this.seq = snap.saved_seq;
      this.snap = snap;
      this.sync();
      this.render();
    },
    sync() {
      if (this.stopping) return;
      if (this.mine()) {
        Gui.start();
        if (Screen.stream && !Screen.mr) Screen.begin(this.snap.id);
      } else {
        Gui.stop();
        if (Screen.mr) Screen.abort();
      }
    },
    render() {
      const s = this.snap, rec = s.state === "recording", mine = this.mine();
      const own = rec && s.owner === CID;
      const ctl = rec && (mine || !s.owner_online) && !this.busy; // 发起窗口断开后，其他窗口也可以结束录制
      const p = $("#pill-rec");
      p.hidden = !(rec || s.state === "saving");
      if (!p.hidden) pill("#pill-rec", rec ? "rec" : "warn", rec ? `REC ${mmss(s.t)}` : "保存中…");
      const [bm, bt] = rec
        ? own ? (mine ? ["err", "录制中"] : ["warn", "结束中…"]) : s.owner_online ? ["warn", "其他窗口录制中"] : ["warn", "录制窗口已断开"]
        : s.state === "saving" ? ["warn", "保存中…"] : ["", "空闲"];
      setCls($("#rec-badge"), "badge", bm);
      setText($("#rec-badge"), bt);
      $("#card-rec").classList.toggle("live", rec);
      $("#rec-idle").hidden = rec;
      $("#rec-live").hidden = !rec;

      let msg = "";
      if (rec) {
        setText($("#rec-time"), mmss(s.t));
        setText($("#rec-max"), s.max_s ? `/ ${mmss(s.max_s)}` : "");
        setText($("#rec-live-task"), s.task || "");
        $("#rec-live-task").title = s.task || "";
        $("#btn-rec-screen2").hidden = !(mine && !Screen.mr);
        this.renderChips(ctl);
        const cams = Object.entries(s.cams || {});
        const frames = cams.reduce((a, [, v]) => a + v.frames, 0), drops = cams.reduce((a, [, v]) => a + v.drops, 0);
        const sc = s.screen || {};
        setText($("#rec-stats"), [
          `相机 ${cams.length} 路 ${frames} 帧${drops ? `（丢 ${drops}）` : ""}`,
          sc.segs ? `录屏 ${(sc.bytes / 1e6).toFixed(1)} MB${sc.gaps ? `（缺 ${sc.gaps} 块）` : ""}` : "未录屏",
          `指令 ${s.ops || 0}`, `界面事件 ${s.ui || 0}`, `插话 ${s.says || 0}`,
        ].join(" · "));
        for (const id of ["#btn-rec-ok", "#btn-rec-fail", "#btn-rec-discard", "#btn-rec-say", "#rec-say"]) $(id).disabled = !ctl;
        const camErr = cams.find(([, v]) => v.error);
        if (!own && s.owner_online) msg = "另一个浏览器窗口正在录制，这里只能查看";
        else if (!s.owner_online) msg = "发起录制的窗口已断开（界面操作不再记录），可以在这里结束录制";
        else if (camErr) msg = `${camLabel(camErr[0])} 写入出错：${camErr[1].error}`;
        else if (mine && !Screen.mr) msg = "当前没有录屏：这段时间导出 gui / mixed 数据时没有界面截图，可点右上“授权录屏”补上";
        else if (mine && Screen.fails) msg = `录屏有 ${Screen.fails} 块上传失败`;
        else if (s.max_s && s.max_s - s.t < 60) msg = `还有 ${Math.max(0, Math.ceil(s.max_s - s.t))} 秒达到最长录制时间，到时自动结束`;
      } else {
        this.renderChecks();
        setText($("#btn-rec-screen"), Screen.stream ? "停止共享" : "授权录屏");
        $("#btn-rec-start").disabled = s.state === "saving" || this.busy || !S.wsOpen;
      }
      setText($("#rec-msg"), msg);
    },
    renderChecks() {
      const r = S.robot || {}, g = S.gripper || {}, s = this.snap;
      const configured = S.cfg ? ROLES.filter((k) => S.cfg.cameras[k].source !== "none") : [];
      const running = configured.filter((k) => S.cams && S.cams[k] && S.cams[k].status === "running").length;
      const minGb = (S.cfg && S.cfg.recording && S.cfg.recording.min_free_gb) || 2;
      const rc = r.status === "connected", gc = g.status === "connected";
      const items = [
        [rc ? (r.control === "ok" ? "ok" : "warn") : "", `机械臂 ${rc ? (r.sim ? "模拟" : r.control === "ok" ? "就绪" : "控制未启用") : "未连接"}`],
        [gc && g.active ? "ok" : gc ? "warn" : "", `夹爪 ${gc ? (g.active ? "就绪" : "未激活") : "未连接"}`],
        [!configured.length ? "" : running === configured.length ? "ok" : "warn", `相机 ${running}/${configured.length}`],
        [Screen.stream ? (!Screen.surface || Screen.surface === "browser" ? "ok" : "warn") : "", Screen.stream ? "录屏 已授权" : "录屏 未授权"],
        s.drive_missing ? ["err", "存储盘 未连接"]
          : [s.disk_gb == null ? "" : s.disk_gb < minGb ? "err" : s.disk_gb < minGb * 3 ? "warn" : "ok", `磁盘 ${s.disk_gb ?? "—"} GB`],
        [Clock.rtt == null ? "warn" : Clock.rtt < 50 ? "ok" : "warn", Clock.rtt == null ? "时钟 未同步" : `时钟 ±${Math.ceil(Clock.rtt / 2)} ms`],
      ];
      const sig = JSON.stringify(items);
      if (sig === this.checkSig) return;
      this.checkSig = sig;
      const box = $("#rec-checks");
      box.textContent = "";
      for (const [m, t] of items) {
        const b = document.createElement("span");
        b.className = m ? `badge ${m}` : "badge";
        b.textContent = t;
        box.appendChild(b);
      }
    },
    renderChips(ctl) {
      const rc = (S.cfg && S.cfg.recording) || {};
      const subs = rc.subtasks || [], phrases = rc.phrases || [];
      const cur = this.snap.subtask || "";
      const sig = JSON.stringify([subs, phrases, cur, ctl]);
      if (sig === this.chipSig) return;
      this.chipSig = sig;
      const chip = (box, text, cls, title, onclick, onremove) => {
        const b = document.createElement("button");
        b.className = cls;
        b.textContent = text;
        b.title = title;
        b.disabled = !ctl;
        b.onclick = onclick;
        if (onremove)
          b.oncontextmenu = (e) => {
            e.preventDefault();
            if (confirm(`从常用列表里删除“${text}”？`)) onremove();
          };
        box.appendChild(b);
      };
      const sb = $("#rec-subtasks");
      sb.textContent = "";
      for (const t of cur && !subs.includes(cur) ? [...subs, cur] : subs)
        chip(sb, t, t === cur ? "chip on" : "chip", t === cur ? "进行中，点一下结束" : "点一下开始这个子步骤",
          () => (this.snap.subtask === t ? this.mark("subtask_end") : this.mark("subtask_start", t)),
          subs.includes(t) ? () => this.saveList("subtasks", subs.filter((x) => x !== t)) : null);
      chip(sb, "＋", "chip add", "新的子步骤（加入常用列表并开始）", async () => {
        const t = (prompt("新的子步骤名称") || "").trim();
        if (!t) return;
        await this.saveList("subtasks", [...subs, t]);
        this.mark("subtask_start", t);
      });
      const pb = $("#rec-phrases");
      pb.textContent = "";
      for (const t of phrases) chip(pb, t, "chip", "点一下记为插话", () => this.say(t), () => this.saveList("phrases", phrases.filter((x) => x !== t)));
      chip(pb, "＋", "chip add", "新的常用语", async () => {
        const t = (prompt("新的常用语") || "").trim();
        if (t) await this.saveList("phrases", [...phrases, t]);
      });
    },
    async saveList(key, items) {
      const cfg = await api("POST", "/api/settings", { recording: { [key]: items } }).catch(() => null);
      if (cfg && S.cfg) S.cfg.recording = cfg.recording;
      this.render();
    },
    async mark(kind, text = "") {
      const snap = await api("POST", "/api/rec/mark", { kind, text, cid: CID }).catch(() => null);
      if (snap) this.update(snap);
      return snap;
    },
    async say(text) {
      text = (text || "").trim();
      if (!text || !(await this.mark("say", text))) return;
      this.says = [...this.says, `${mmss(this.snap.t)}  ${text}`].slice(-3);
      this.renderSays();
    },
    renderSays() {
      const box = $("#rec-says");
      box.textContent = "";
      for (const t of this.says) {
        const d = document.createElement("div");
        d.textContent = `“${t}”`;
        box.appendChild(d);
      }
    },
    async start() {
      const inp = $("#rec-task"), task = inp.value.trim();
      if (this.busy || this.snap.state !== "idle") return;
      if (!task) {
        inp.focus();
        return toast("请先填写任务描述", "warning");
      }
      if (!Screen.stream && !confirm("还没有授权录屏：这段录制没有界面画面，只能导出 semantic（机器人工具调用）数据。\n仍然开始？")) return;
      this.busy = true;
      this.render();
      try {
        const snap = await api("POST", "/api/rec/start", { task, cid: CID, client: clientInfo(), prefs: prefsSnap() });
        this.says = [];
        this.renderSays();
        const rc = S.cfg && S.cfg.recording;
        if (rc) rc.recent_tasks = [task, ...(rc.recent_tasks || []).filter((x) => x !== task)].slice(0, 20);
        this.fillTasks();
        this.update(snap);
      } catch (e) {
      } finally {
        this.busy = false;
        this.render();
      }
    },
    async finish(outcome) {
      const s = this.snap;
      if (s.state !== "recording" || this.busy) return;
      let note = "";
      if (outcome === "fail") {
        const n = prompt("失败原因（可留空）", "");
        if (n === null) return;
        note = n.trim();
      }
      this.busy = this.stopping = true;
      this.render();
      try {
        Gui.stop();
        await Screen.stop(); // 先把录屏最后一块传完，再结束录制
        this.ended.add(s.id);
        await api("POST", "/api/rec/stop", { outcome, note });
      } catch (e) {
      } finally {
        this.busy = this.stopping = false;
        this.sync();
        this.render();
      }
    },
    async discard() {
      const s = this.snap;
      if (s.state !== "recording" || this.busy) return;
      if (!confirm("丢弃这段录制？录下的内容会被删除，无法恢复。")) return;
      this.busy = true;
      this.ended.add(s.id);
      Gui.stop();
      Screen.abort();
      await api("POST", "/api/rec/discard").catch(() => {});
      this.busy = false;
      this.render();
    },
    async loadList() {
      this.list = await api("GET", "/api/rec/episodes").catch(() => this.list);
      this.renderList();
    },
    renderList() {
      setText($("#rec-count"), this.list.length ? `${this.list.length} 段` : "");
      const box = $("#rec-list");
      box.textContent = "";
      if (!this.list.length) {
        const d = document.createElement("div");
        d.className = "pose-empty";
        d.textContent = "还没有录制";
        box.appendChild(d);
      }
      for (const it of this.list) {
        const row = document.createElement("div");
        row.className = "rec-item";
        const [m, txt] = OUTCOME_TEXT[it.outcome] || ["", it.outcome || "—"];
        const b = document.createElement("button");
        b.className = m ? `badge ${m}` : "badge";
        b.textContent = txt;
        if (it.outcome === "incomplete" || it.outcome === "broken") b.disabled = true;
        else {
          const flip = it.outcome === "success" ? "fail" : "success";
          b.title = `改为“${OUTCOME_TEXT[flip][1]}”`;
          b.onclick = async () => {
            if (await api("PATCH", `/api/rec/episodes/${it.id}`, { outcome: flip }).catch(() => null)) {
              it.outcome = flip;
              this.renderList();
            }
          };
        }
        const info = document.createElement("div");
        info.className = "info";
        const task = document.createElement("div");
        task.className = "task";
        task.textContent = it.task || "（无任务描述）";
        task.title = it.task || "";
        const sub = document.createElement("div");
        sub.className = "sub";
        sub.textContent = [it.id, it.duration != null ? mmss(it.duration) : null, it.turns != null ? `${it.turns} 回合` : null,
          it.screen ? "录屏" : null].filter(Boolean).join(" · ");
        info.append(task, sub);
        const del = document.createElement("button");
        del.className = "icon-btn danger";
        del.textContent = "✕";
        del.title = "删除这段录制";
        del.onclick = async () => {
          if (!confirm(`删除录制 ${it.id}（${it.task || "无任务描述"}）？文件会被永久删除。`)) return;
          if (await api("DELETE", `/api/rec/episodes/${it.id}`).catch(() => null)) this.loadList();
        };
        row.append(b, info, del);
        box.appendChild(row);
      }
    },
    fillTasks() {
      const recent = (S.cfg && S.cfg.recording && S.cfg.recording.recent_tasks) || [];
      const sel = $("#rec-recent");
      sel.length = 1;
      for (const t of recent) opt(sel, t, t.length > 40 ? `${t.slice(0, 40)}…` : t);
      sel.value = "";
      sel.disabled = !recent.length;
      const inp = $("#rec-task");
      if (!inp.value && recent.length) inp.value = recent[0];
    },
    init() {
      const inp = $("#rec-task");
      $("#btn-rec-start").onclick = () => this.start();
      inp.addEventListener("keydown", (e) => e.key === "Enter" && !e.isComposing && this.start());
      $("#rec-recent").onchange = (e) => {
        if (e.target.value) inp.value = e.target.value;
        e.target.value = "";
      };
      $("#btn-rec-screen").onclick = async () => {
        if (Screen.stream) Screen.release();
        else await Screen.request();
        this.render();
      };
      $("#btn-rec-screen2").onclick = async () => {
        if (await Screen.request()) this.sync();
        this.render();
      };
      $("#btn-rec-ok").onclick = () => this.finish("success");
      $("#btn-rec-fail").onclick = () => this.finish("fail");
      $("#btn-rec-discard").onclick = () => this.discard();
      const sayEl = $("#rec-say");
      const sayNow = () => {
        const v = sayEl.value;
        sayEl.value = "";
        this.say(v);
      };
      $("#btn-rec-say").onclick = sayNow;
      sayEl.addEventListener("keydown", (e) => e.key === "Enter" && !e.isComposing && sayNow());
      $("#rec-list-box").addEventListener("toggle", () => $("#rec-list-box").open && this.loadList());
      this.loadList();
      this.render();
    },
  };

  // ------------------------------------------------------------------ 启动
  ROLES.forEach(buildCam);
  renderPadLabels();
  renderJogLabels();
  renderServer();
  renderRobot();
  renderGripper();
  Rec.init();
  Promise.all([loadConfig().catch(() => {}), cidReady]).finally(connectWs);
  CamWs.connect();
})();
