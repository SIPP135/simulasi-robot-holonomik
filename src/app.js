import "katex/dist/katex.min.css";
import "./styles.css";
import katex from "katex";
import {
  DEFAULT_CAD_PARAMS,
  buildKinematicsMatrices,
  evaluateKinematicPipeline,
  integratePoseSE2,
  wrapAnglePi,
} from "./kinematics.js";
import { TriBaseScene3D } from "./scene3d.js";
import { drawVelocityWorkspace } from "./charts.js";

// Render KaTeX equations in the Parameter & Formula Modal
function renderModalFormulas() {
  document.querySelectorAll("[data-katex]").forEach((el) => {
    const tex = el.getAttribute("data-katex") || "";
    katex.render(tex, el, { displayMode: true, throwOnError: false });
  });
}
renderModalFormulas();

// Simulation State (Initialized to exact GrabCAD Tri base.STEP geometry)
const CAD_R = DEFAULT_CAD_PARAMS.L; // 0.1990541 m
const CAD_r = DEFAULT_CAD_PARAMS.r; // 0.0545 m

const state = {
  R: CAD_R,
  r: CAD_r,
  wMax: 15.0,
  vx: 0.40,
  vy: 0.00,
  om: 0.00,
  pose: [0.0, 0.0, 0.0],
  targetPose: [0.0, 0.0, 0.0],
  paused: false,
  uiHidden: false,
  activeTab: "1",
  satMode: "scale",       // "ideal" | "clamp" | "scale"
  sim4Mode: "line_spin",  // "line_spin" | "orbit_center" | "square_spin" | "manual"
  sim4Speed: 0.45,
  simTime: 0.0,
  squareLeg: 0,
  clickTarget: null,      // [tx, ty] or null
  wasSaturated: false,
  pressedKeys: new Set(),
  activeTouches: new Set(),
};

const SAT_MAP = {
  ideal: "none",
  clamp: "clamp",
  scale: "uniform",
};

// Toast Helper
let toastTimer = null;
const toastEl = document.getElementById("toast-pill");
function showToast(msg, duration = 2000) {
  if (!toastEl) return;
  toastEl.textContent = msg;
  toastEl.classList.add("show");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => toastEl.classList.remove("show"), duration);
}

// Initialize 3D GrabCAD Scene with Slim Loader, Click-to-Move, and Two-Way Wheel Hover
const loaderOverlay = document.getElementById("loader-overlay");
const loaderFill = document.getElementById("loader-fill");
const loaderPct = document.getElementById("loader-pct");
const loaderText = document.getElementById("loader-text");

const wheelItems = [0, 1, 2].map((i) => document.querySelector(`.wheel-item[data-wheel="${i}"]`));

const scene3d = new TriBaseScene3D(document.getElementById("canvas-container"), {
  onLoadProgress: (pct, done, err) => {
    if (err) {
      loaderText.textContent = "Gagal memuat model 3D GrabCAD";
      loaderPct.textContent = "ERR";
      return;
    }
    if (pct >= 0) {
      const clamped = Math.max(12, Math.min(100, pct));
      loaderFill.style.width = `${clamped}%`;
      loaderPct.textContent = `${clamped}%`;
    }
    if (done) {
      loaderText.textContent = "Model GrabCAD Siap";
      loaderPct.textContent = "100%";
      setTimeout(() => loaderOverlay.classList.add("hidden-fade"), 260);
    }
  },
  onFloorDoubleClick: (tx, ty) => {
    state.clickTarget = [tx, ty];
    if (state.activeTab === "4" && state.sim4Mode !== "manual") {
      switchSim4Mode("manual", false);
    }
    if (state.paused) {
      togglePause(false);
    }
    syncTargetPoseToActual();
    showToast(`Menuju target (${tx.toFixed(2)}, ${ty.toFixed(2)}) m`);
  },
  onWheelHover: (wheelIdx) => {
    wheelItems.forEach((el, idx) => {
      if (el) el.classList.toggle("wheel-hovered", idx === wheelIdx);
    });
  },
});

// Telemetry -> 3D Hover Binding
wheelItems.forEach((el, idx) => {
  if (!el) return;
  el.addEventListener("mouseenter", () => scene3d.setHoveredWheelFromUI(idx));
  el.addEventListener("mouseleave", () => scene3d.setHoveredWheelFromUI(-1));
});

// DOM Elements
const slVx = document.getElementById("sl-vx");
const slVy = document.getElementById("sl-vy");
const slOm = document.getElementById("sl-om");
const lblVx = document.getElementById("lbl-vx");
const lblVy = document.getElementById("lbl-vy");
const lblOm = document.getElementById("lbl-om");
const slTheta = document.getElementById("sl-theta");
const slWmax = document.getElementById("sl-wmax");
const slWmaxTab4 = document.getElementById("sl-wmax-tab4");
const slSim4V = document.getElementById("sl-sim4-v");
const slR = document.getElementById("sl-R");
const slr = document.getElementById("sl-r");
const wsCanvas = document.getElementById("workspace-canvas");

function syncVelocitySliders() {
  slVx.value = state.vx;
  slVy.value = state.vy;
  slOm.value = state.om;
  lblVx.textContent = `${state.vx.toFixed(2)} m/s`;
  lblVy.textContent = `${state.vy.toFixed(2)} m/s`;
  lblOm.textContent = `${state.om.toFixed(2)} rad/s`;
}

function syncWmaxSliders() {
  slWmax.value = state.wMax;
  slWmaxTab4.value = state.wMax;
  document.getElementById("lbl-wmax").textContent = `${state.wMax.toFixed(1)} rad/s`;
  document.getElementById("lbl-wmax-tab4").textContent = `${state.wMax.toFixed(1)} rad/s`;
}

function syncTargetPoseToActual() {
  state.targetPose = [...state.pose];
}

function cancelClickTarget() {
  if (state.clickTarget) {
    state.clickTarget = null;
    scene3d.clearClickTarget();
  }
}

function setCameraModeUI(camMode, instant = false) {
  scene3d.setCameraView(camMode, state.pose, instant);
  document.querySelectorAll(".cam-pill-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.cam === camMode);
  });
}

function flashSnapBadge(el) {
  el.classList.remove("snap-flash");
  void el.offsetWidth;
  el.classList.add("snap-flash");
  setTimeout(() => el.classList.remove("snap-flash"), 380);
}

function updateModalNumericMatrices() {
  const mats = buildKinematicsMatrices({
    r: state.r,
    L: state.R,
    alphasDeg: [0, 120, 240],
    omegaMax: state.wMax,
  });

  const renderTbl = (id, M, dec) => {
    const el = document.getElementById(id);
    if (!el || !M) return;
    el.innerHTML = M.map(
      (row) => `<tr>${row.map((v) => `<td>${v.toFixed(dec)}</td>`).join("")}</tr>`
    ).join("");
  };

  renderTbl("tbl-jik", mats.J_IK, 3);
  renderTbl("tbl-jfk", mats.J_FK, 4);
}
updateModalNumericMatrices();

// Magnetic Snap-to-Zero (±0.03) & Double-Click Reset for vx, vy, omega Sliders
function bindMagneticSlider(sliderEl, labelEl, propName, allowInTab4Auto = false) {
  const SNAP_EPS = 0.03;

  sliderEl.addEventListener("input", (e) => {
    cancelClickTarget();
    let val = parseFloat(e.target.value);
    const prevVal = state[propName];
    if (Math.abs(val) <= SNAP_EPS) {
      val = 0.0;
      sliderEl.value = 0;
      if (Math.abs(prevVal) > 1e-6) {
        flashSnapBadge(labelEl);
      }
    }
    state[propName] = val;
    if (state.activeTab === "4" && state.sim4Mode !== "manual" && !allowInTab4Auto) {
      switchSim4Mode("manual", false);
    } else if (state.activeTab === "4" && state.sim4Mode === "orbit_center" && allowInTab4Auto) {
      switchSim4Mode("manual", false);
    }
    syncTargetPoseToActual();
    syncVelocitySliders();
  });

  sliderEl.addEventListener("dblclick", () => {
    cancelClickTarget();
    state[propName] = 0.0;
    sliderEl.value = 0;
    syncTargetPoseToActual();
    syncVelocitySliders();
    flashSnapBadge(labelEl);
  });

  // Blur range input on release so keyboard shortcuts work immediately after dragging
  sliderEl.addEventListener("pointerup", () => sliderEl.blur());
}

bindMagneticSlider(slVx, lblVx, "vx", false);
bindMagneticSlider(slVy, lblVy, "vy", false);
bindMagneticSlider(slOm, lblOm, "om", true);

slTheta.addEventListener("input", (e) => {
  const deg = parseFloat(e.target.value);
  state.pose[2] = (deg * Math.PI) / 180.0;
  state.targetPose[2] = state.pose[2];
  document.getElementById("lbl-theta").textContent = `${deg.toFixed(0)}°`;
});
slTheta.addEventListener("dblclick", () => {
  state.pose[2] = 0;
  state.targetPose[2] = 0;
  slTheta.value = 0;
  document.getElementById("lbl-theta").textContent = "0°";
});

slWmax.addEventListener("input", (e) => {
  state.wMax = parseFloat(e.target.value);
  syncWmaxSliders();
});
slWmaxTab4.addEventListener("input", (e) => {
  state.wMax = parseFloat(e.target.value);
  syncWmaxSliders();
});
slSim4V.addEventListener("input", (e) => {
  state.sim4Speed = parseFloat(e.target.value);
  document.getElementById("lbl-sim4-v").textContent = `${state.sim4Speed.toFixed(2)} m/s`;
});

// Modal Parameter Sliders (R and r)
slR.addEventListener("input", (e) => {
  state.R = parseFloat(e.target.value);
  document.getElementById("lbl-R").textContent = `${state.R.toFixed(3)} m`;
  updateModalNumericMatrices();
});
slr.addEventListener("input", (e) => {
  state.r = parseFloat(e.target.value);
  document.getElementById("lbl-r").textContent = `${state.r.toFixed(4)} m`;
  updateModalNumericMatrices();
});
document.getElementById("btn-reset-cad").addEventListener("click", () => {
  state.R = CAD_R;
  state.r = CAD_r;
  slR.value = CAD_R.toFixed(4);
  slr.value = CAD_r.toFixed(4);
  document.getElementById("lbl-R").textContent = `${CAD_R.toFixed(3)} m`;
  document.getElementById("lbl-r").textContent = `${CAD_r.toFixed(4)} m`;
  updateModalNumericMatrices();
  showToast("Parameter dikembalikan ke dimensi CAD asli");
});

// Saturation Mode Radio
document.querySelectorAll('input[name="sat-mode"]').forEach((el) => {
  el.addEventListener("change", (e) => {
    state.satMode = e.target.value;
    cancelClickTarget();
    state.pose = [0, 0, 0];
    state.targetPose = [0, 0, 0];
    scene3d.clearTrails();
  });
});

// Preset Buttons (Tab 1 & Tab 2)
document.querySelectorAll("[data-preset]").forEach((btn) => {
  btn.addEventListener("click", () => {
    cancelClickTarget();
    const p = btn.dataset.preset;
    if (p === "fwd") {
      state.vx = 0.50; state.vy = 0.00; state.om = 0.00;
    } else if (p === "left") {
      state.vx = 0.00; state.vy = 0.50; state.om = 0.00;
    } else if (p === "diag45") {
      state.vx = 0.42; state.vy = 0.42; state.om = 0.00;
    } else if (p === "spin") {
      state.vx = 0.00; state.vy = 0.00; state.om = 2.20;
    } else if (p === "stop") {
      state.vx = 0.00; state.vy = 0.00; state.om = 0.00;
    } else if (p === "local_fwd") {
      state.vx = 0.50; state.vy = 0.00; state.om = 0.00;
    }
    syncTargetPoseToActual();
    syncVelocitySliders();
  });
});

document.getElementById("btn-clear-trail").addEventListener("click", () => {
  scene3d.clearTrails();
  syncTargetPoseToActual();
});

// Tab 3 Over-Limit Preset Button
document.getElementById("btn-overlimit").addEventListener("click", () => {
  cancelClickTarget();
  state.vx = 0.96;
  state.vy = 0.48;
  state.om = 1.40;
  state.pose = [0, 0, 0];
  state.targetPose = [0, 0, 0];
  scene3d.clearTrails();
  syncVelocitySliders();
});

// Tab 4 Simultaneous Scenarios Setup
function switchSim4Mode(mode, resetGeometry = true) {
  state.sim4Mode = mode;
  const radio = document.querySelector(`input[name="sim4-mode"][value="${mode}"]`);
  if (radio) radio.checked = true;
  document.getElementById("sim4-speed-group").classList.toggle("hidden", mode === "manual");

  if (!resetGeometry) return;
  cancelClickTarget();
  scene3d.clearTrails();
  state.simTime = 0;

  if (mode === "line_spin") {
    state.pose = [-1.4, 0.0, 0.0];
    state.om = 2.20;
    state.sim4Speed = 0.45;
    slSim4V.value = 0.45;
    document.getElementById("lbl-sim4-v").textContent = "0.45 m/s";
    setCameraModeUI("arena");
  } else if (mode === "orbit_center") {
    const orbitR = 0.85;
    state.pose = [orbitR, 0.0, Math.PI];
    state.sim4Speed = 0.50;
    slSim4V.value = 0.50;
    document.getElementById("lbl-sim4-v").textContent = "0.50 m/s";
    setCameraModeUI("arena");
  } else if (mode === "square_spin") {
    state.pose = [-0.75, -0.75, 0.0];
    state.squareLeg = 0;
    state.om = 2.00;
    state.sim4Speed = 0.45;
    slSim4V.value = 0.45;
    document.getElementById("lbl-sim4-v").textContent = "0.45 m/s";
    setCameraModeUI("arena");
  } else if (mode === "manual") {
    setCameraModeUI("close");
  }
  syncTargetPoseToActual();
  syncVelocitySliders();
}

document.querySelectorAll('input[name="sim4-mode"]').forEach((el) => {
  el.addEventListener("change", (e) => switchSim4Mode(e.target.value, true));
});

// Tab & Q&A Navigation with Smooth Fade + Slide-Up Reveal
function activateTab(tabId) {
  state.activeTab = tabId;
  document.body.classList.toggle("tab-4-active", tabId === "4");

  document.querySelectorAll(".tab-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.tab === tabId);
  });
  document.getElementById("btn-qa").classList.toggle("active", tabId === "5");

  document.querySelectorAll(".tab-ctrl, .tab-tel").forEach((card) => {
    const allowed = (card.dataset.for || "").split(/\s+/);
    const shouldShow = allowed.includes(tabId);
    const wasHidden = card.classList.contains("hidden");
    card.classList.toggle("hidden", !shouldShow);
    if (shouldShow && wasHidden) {
      card.classList.remove("card-animate");
      void card.offsetWidth;
      card.classList.add("card-animate");
    }
  });

  if (tabId === "1") {
    setCameraModeUI("close");
  } else if (tabId === "2") {
    if (Math.abs(state.pose[2]) < 0.05) {
      state.pose[2] = Math.PI / 4;
      slTheta.value = 45;
      document.getElementById("lbl-theta").textContent = "45°";
    }
    syncTargetPoseToActual();
    setCameraModeUI("close");
  } else if (tabId === "3") {
    syncTargetPoseToActual();
    setCameraModeUI("close");
  } else if (tabId === "4") {
    switchSim4Mode(state.sim4Mode, true);
  }
}

document.querySelectorAll(".tab-btn").forEach((btn) => {
  btn.addEventListener("click", () => activateTab(btn.dataset.tab));
});
document.getElementById("btn-qa").addEventListener("click", () => activateTab("5"));

// Camera Dock Pills (Smooth Lerp)
document.querySelectorAll(".cam-pill-btn").forEach((btn) => {
  btn.addEventListener("click", () => setCameraModeUI(btn.dataset.cam));
});

// Pause / Play, Reset, Toggle UI, & Snapshot PNG
const btnPause = document.getElementById("btn-pause");
function togglePause(forceVal = null) {
  state.paused = forceVal !== null ? forceVal : !state.paused;
  btnPause.textContent = state.paused ? "Play" : "Pause";
  btnPause.classList.toggle("paused", state.paused);
}
btnPause.addEventListener("click", () => togglePause());

function resetRobotPose() {
  cancelClickTarget();
  state.pose = [0, 0, 0];
  state.targetPose = [0, 0, 0];
  slTheta.value = 0;
  document.getElementById("lbl-theta").textContent = "0°";
  scene3d.clearTrails();
  if (state.activeTab === "4" && state.sim4Mode !== "manual") {
    switchSim4Mode(state.sim4Mode, true);
  } else {
    setCameraModeUI("close");
  }
  showToast("Posisi robot direset ke (0, 0, 0)");
}
document.getElementById("btn-reset").addEventListener("click", resetRobotPose);

// Toggle UI Visibility (Clean Fullscreen 3D Viewport)
const btnToggleUI = document.getElementById("btn-toggle-ui");
const lblToggleUI = document.getElementById("lbl-toggle-ui");
btnToggleUI.addEventListener("click", () => {
  state.uiHidden = !state.uiHidden;
  document.body.classList.toggle("ui-hidden", state.uiHidden);
  btnToggleUI.classList.toggle("ui-off", state.uiHidden);
  if (lblToggleUI) lblToggleUI.textContent = state.uiHidden ? "Tampil" : "UI";
  showToast(state.uiHidden ? "Panel UI disembunyikan (Layar Penuh 3D)" : "Panel UI ditampilkan");
});

// Snapshot PNG Instant Download
document.getElementById("btn-snapshot").addEventListener("click", () => {
  const dataURL = scene3d.captureSnapshotDataURL();
  const a = document.createElement("a");
  const stamp = new Date().toISOString().replace(/[:.]/g, "-").slice(0, 19);
  a.href = dataURL;
  a.download = `holonomik-3roda-tab${state.activeTab}-${stamp}.png`;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  showToast("Snapshot PNG berhasil disimpan!");
});

// Modal Open / Close
const modalBackdrop = document.getElementById("modal-backdrop");
document.getElementById("btn-modal").addEventListener("click", () => {
  updateModalNumericMatrices();
  modalBackdrop.classList.add("open");
});
document.getElementById("btn-close-modal").addEventListener("click", () => {
  modalBackdrop.classList.remove("open");
});
modalBackdrop.addEventListener("click", (e) => {
  if (e.target === modalBackdrop) modalBackdrop.classList.remove("open");
});

// Mobile Bottom Sheet Controls (<= 768px)
document.body.classList.add("mobile-view-controls");
document.querySelectorAll(".sheet-pill[data-sheet]").forEach((pill) => {
  pill.addEventListener("click", () => {
    document.querySelectorAll(".sheet-pill[data-sheet]").forEach((p) => p.classList.remove("active"));
    pill.classList.add("active");
    const mode = pill.dataset.sheet;
    document.body.classList.toggle("mobile-view-controls", mode === "controls");
    document.body.classList.toggle("mobile-view-telemetry", mode === "telemetry");
    document.body.classList.remove("sheet-collapsed");
    document.getElementById("btn-sheet-collapse").textContent = "▾ Lipat";
  });
});

const btnSheetCollapse = document.getElementById("btn-sheet-collapse");
btnSheetCollapse.addEventListener("click", () => {
  const collapsed = document.body.classList.toggle("sheet-collapsed");
  btnSheetCollapse.textContent = collapsed ? "▴ Buka" : "▾ Lipat";
});

// Manual Teleop Merger (Keyboard WASD+QE + Mobile Virtual Touch Pad)
function applyManualInputVector() {
  const keys = state.pressedKeys;
  const touches = state.activeTouches;
  const vLin = 0.65;
  const vRot = 2.20;

  let vx = 0;
  let vy = 0;
  let om = 0;

  if (keys.has("w") || touches.has("fwd")) vx += vLin;
  if (keys.has("s") || touches.has("back")) vx -= vLin;
  if (keys.has("a") || touches.has("left")) vy += vLin;
  if (keys.has("d") || touches.has("right")) vy -= vLin;
  if (keys.has("q") || touches.has("rot_ccw")) om += vRot;
  if (keys.has("e") || touches.has("rot_cw")) om -= vRot;

  state.vx = vx;
  state.vy = vy;
  state.om = om;
  syncTargetPoseToActual();
  syncVelocitySliders();
}

// Global Keyboard Shortcuts (Disabled automatically when typing in text inputs)
function isTypingElement(el) {
  if (!el) return false;
  if (el.isContentEditable) return true;
  const tag = el.tagName;
  if (tag === "TEXTAREA" || tag === "SELECT") return true;
  if (tag === "INPUT" && !["range", "radio", "checkbox", "button"].includes(el.type)) {
    return true;
  }
  return false;
}

window.addEventListener("keydown", (e) => {
  if (isTypingElement(document.activeElement)) return;
  if (e.ctrlKey || e.metaKey || e.altKey) return;

  const k = e.key.toLowerCase();

  if (k === "escape" && modalBackdrop.classList.contains("open")) {
    modalBackdrop.classList.remove("open");
    return;
  }

  // Tabs 1-5
  if (["1", "2", "3", "4", "5"].includes(k)) {
    e.preventDefault();
    activateTab(k);
    return;
  }

  // Space -> Pause / Play
  if (e.code === "Space") {
    e.preventDefault();
    togglePause();
    return;
  }

  // R -> Reset pose
  if (k === "r") {
    e.preventDefault();
    resetRobotPose();
    return;
  }

  // WASD + QE Manual Steering
  if (["w", "a", "s", "d", "q", "e"].includes(k)) {
    e.preventDefault();
    cancelClickTarget();
    if (state.activeTab === "4" && state.sim4Mode !== "manual") {
      switchSim4Mode("manual", false);
    }
    if (!state.pressedKeys.has(k)) {
      state.pressedKeys.add(k);
      applyManualInputVector();
    }
  }
});

window.addEventListener("keyup", (e) => {
  const k = e.key.toLowerCase();
  if (state.pressedKeys.has(k)) {
    state.pressedKeys.delete(k);
    applyManualInputVector();
  }
});

window.addEventListener("blur", () => {
  if (state.pressedKeys.size > 0 || state.activeTouches.size > 0) {
    state.pressedKeys.clear();
    state.activeTouches.clear();
    applyManualInputVector();
  }
});

// Mobile Virtual Touch Pad Bindings
document.querySelectorAll(".tpad-btn[data-touch]").forEach((btn) => {
  const act = btn.dataset.touch;

  const startHold = (e) => {
    e.preventDefault();
    cancelClickTarget();
    if (state.activeTab === "4" && state.sim4Mode !== "manual") {
      switchSim4Mode("manual", false);
    }
    if (act === "stop") {
      state.activeTouches.clear();
      state.vx = 0; state.vy = 0; state.om = 0;
      syncTargetPoseToActual();
      syncVelocitySliders();
      return;
    }
    btn.classList.add("pressed");
    state.activeTouches.add(act);
    applyManualInputVector();
  };

  const endHold = (e) => {
    e.preventDefault();
    btn.classList.remove("pressed");
    if (state.activeTouches.has(act)) {
      state.activeTouches.delete(act);
      applyManualInputVector();
    }
  };

  btn.addEventListener("pointerdown", startHold);
  btn.addEventListener("pointerup", endHold);
  btn.addEventListener("pointercancel", endHold);
  btn.addEventListener("pointerleave", endHold);
});

// Tab 4 Automated Scenarios & Click-to-Move P-Controller
const SQUARE_CORNERS = [
  [0.75, -0.75],
  [0.75, 0.75],
  [-0.75, 0.75],
  [-0.75, -0.75],
];

function stepControllers(dt) {
  if (state.paused) return;

  // Priority 1: Click-to-Move Proportional Controller (passes through IK, wMax & saturation!)
  if (state.clickTarget) {
    const [tx, ty] = state.clickTarget;
    const [x, y, theta] = state.pose;
    const ex = tx - x;
    const ey = ty - y;
    const dist = Math.hypot(ex, ey);

    if (dist <= 0.035) {
      state.vx = 0;
      state.vy = 0;
      cancelClickTarget();
      syncVelocitySliders();
      showToast("Target tercapai!");
      return;
    }

    const Kp = 1.65;
    let gVx = Kp * ex;
    let gVy = Kp * ey;
    const maxCruise = 0.95;
    const gMag = Math.hypot(gVx, gVy);
    if (gMag > maxCruise) {
      gVx = (gVx / gMag) * maxCruise;
      gVy = (gVy / gMag) * maxCruise;
    }

    // Transform global desired velocity into Body {B} via R^T(theta)
    state.vx = Math.cos(theta) * gVx + Math.sin(theta) * gVy;
    state.vy = -Math.sin(theta) * gVx + Math.cos(theta) * gVy;
    syncVelocitySliders();
    return;
  }

  // Priority 2: Tab 4 Simultaneous Translation-Rotation Scenarios
  if (state.activeTab !== "4" || state.sim4Mode === "manual") return;
  state.simTime += dt;

  const [x, y, theta] = state.pose;
  const V = state.sim4Speed;

  if (state.sim4Mode === "line_spin") {
    if (x > 1.55) {
      state.pose[0] = -1.55;
      state.pose[1] = 0.0;
      scene3d.clearTrails();
    }
    const gVx = V;
    const gVy = -1.8 * y;
    state.vx = Math.cos(theta) * gVx + Math.sin(theta) * gVy;
    state.vy = -Math.sin(theta) * gVx + Math.cos(theta) * gVy;
  } else if (state.sim4Mode === "orbit_center") {
    const orbitR = 0.85;
    const rNow = Math.hypot(x, y) || orbitR;
    const ux = x / rNow;
    const uy = y / rNow;
    const radErr = orbitR - rNow;
    const gVx = -uy * V + 1.5 * radErr * ux;
    const gVy = ux * V + 1.5 * radErr * uy;

    const desiredTheta = Math.atan2(-y, -x);
    const errTheta = wrapAnglePi(desiredTheta - theta);
    const omegaOrbit = V / orbitR + 3.0 * errTheta;

    state.vx = Math.cos(theta) * gVx + Math.sin(theta) * gVy;
    state.vy = -Math.sin(theta) * gVx + Math.cos(theta) * gVy;
    state.om = omegaOrbit;
  } else if (state.sim4Mode === "square_spin") {
    const targetCorner = SQUARE_CORNERS[state.squareLeg];
    let dx = targetCorner[0] - x;
    let dy = targetCorner[1] - y;
    let dist = Math.hypot(dx, dy);
    if (dist < 0.06) {
      state.squareLeg = (state.squareLeg + 1) % 4;
      const nextC = SQUARE_CORNERS[state.squareLeg];
      dx = nextC[0] - x;
      dy = nextC[1] - y;
      dist = Math.hypot(dx, dy) || 1;
    }
    const gVx = (dx / dist) * V;
    const gVy = (dy / dist) * V;
    state.vx = Math.cos(theta) * gVx + Math.sin(theta) * gVy;
    state.vy = -Math.sin(theta) * gVx + Math.cos(theta) * gVy;
  }

  syncVelocitySliders();
}

// Saturation Alert Shake Trigger (runs once on FEASIBLE -> SATURATED transition)
function triggerSaturationAlertPulse() {
  const targets = [
    document.getElementById("status-card"),
    document.getElementById("tab4-alloc-card"),
  ];
  targets.forEach((el) => {
    if (!el || el.classList.contains("hidden")) return;
    el.classList.remove("sat-alert-shake");
    void el.offsetWidth;
    el.classList.add("sat-alert-shake");
  });
}

// Main Animation & Kinematics Loop
let lastNow = performance.now();

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(Math.max((now - lastNow) / 1000.0, 0.001), 0.05);
  lastNow = now;

  stepControllers(dt);

  const kinParams = {
    r: state.r,
    L: state.R,
    alphasDeg: [0, 120, 240],
    omegaMax: state.wMax,
  };

  // Apply saturation policy in Tab 3, 4, 5 OR whenever Click-to-Move is active!
  const effectiveLimitMode =
    state.clickTarget || state.activeTab === "3" || state.activeTab === "4" || state.activeTab === "5"
      ? SAT_MAP[state.satMode] || "uniform"
      : "none";

  const SUBSTEPS = 4;
  const subDt = dt / SUBSTEPS;
  let diag = null;

  for (let s = 0; s < SUBSTEPS; s++) {
    diag = evaluateKinematicPipeline({
      inputFrame: "body",
      cmd: [state.vx, state.vy, state.om],
      psi: state.pose[2],
      limitMode: effectiveLimitMode,
      params: kinParams,
    });

    if (!state.paused) {
      state.pose = integratePoseSE2(state.pose, diag.xiBActual, subDt);

      const diagTarget = evaluateKinematicPipeline({
        inputFrame: "body",
        cmd: [state.vx, state.vy, state.om],
        psi: state.targetPose[2],
        limitMode: "uniform",
        params: kinParams,
      });
      state.targetPose = integratePoseSE2(state.targetPose, diagTarget.xiBActual, subDt);
    }
  }

  // Keep robot within arena bounds during unbounded manual driving
  if (!state.paused && !state.clickTarget && Math.hypot(state.pose[0], state.pose[1]) > 5.5) {
    state.pose[0] = 0;
    state.pose[1] = 0;
    state.targetPose[0] = 0;
    state.targetPose[1] = 0;
    scene3d.clearTrails();
  }

  const wDes = diag.omegaRaw;
  const wAct = diag.omegaActual;
  const wPeak = Math.max(Math.abs(wDes[0]), Math.abs(wDes[1]), Math.abs(wDes[2]));
  const isSaturated = wPeak > state.wMax + 1e-5;
  const isClampingDiverging =
    effectiveLimitMode === "clamp" && isSaturated && diag.headingDistortionDeg > 0.25;

  // Trigger 1-shot horizontal shake & coral border pulse upon FEASIBLE -> SATURATED transition
  if (isSaturated && !state.wasSaturated) {
    triggerSaturationAlertPulse();
  }
  state.wasSaturated = isSaturated;

  // Record 3D trails & Tab 4 Ghost Heading Afterimages
  if (!state.paused && Math.hypot(diag.etaDotActual[0], diag.etaDotActual[1]) > 0.01) {
    const showTargetLine = state.activeTab === "3" || state.activeTab === "5";
    const showGhostHeading = state.activeTab === "4" || state.activeTab === "5";
    scene3d.recordTrajectory(state.pose, state.targetPose, showTargetLine, showGhostHeading);
  }

  // Render 3D Scene
  scene3d.updateScene({
    pose: state.pose,
    R: state.R,
    r: state.r,
    wDes,
    wAct,
    wMax: state.wMax,
    vCmd: { vx: state.vx, vy: state.vy, om: state.om },
    vRec: { vx: diag.xiBActual[0], vy: diag.xiBActual[1], om: diag.xiBActual[2] },
    activeTab: state.activeTab,
    isClampingDiverging,
    dt,
    paused: state.paused,
  });

  // Update HUD Telemetry
  updateHUD(diag, wDes, wAct, wPeak, isSaturated);
}

function updateHUD(diag, wDes, wAct, wPeak, isSaturated) {
  // Status Banner (Tab 3, 4, 5)
  const banner = document.getElementById("status-banner");
  banner.textContent = isSaturated ? "SATURATED" : "FEASIBLE";
  banner.classList.toggle("saturated", isSaturated);

  const peakPct = (wPeak / state.wMax) * 100;
  const peakEl = document.getElementById("peak-load-txt");
  peakEl.textContent = `${peakPct.toFixed(1)}%`;
  peakEl.className = `stat-val mono ${isSaturated ? "coral" : ""}`;

  const dirErrEl = document.getElementById("dir-err-txt");
  dirErrEl.textContent = `${diag.headingDistortionDeg.toFixed(2)}°`;
  dirErrEl.className = `stat-val mono ${diag.headingDistortionDeg > 0.25 ? "coral" : ""}`;

  // 3 Wheels: rad/s, RPM, & Load %
  for (let i = 0; i < 3; i++) {
    const idx = i + 1;
    const wActual = wAct[i];
    const rpm = (wActual * 60.0) / (2 * Math.PI);
    const loadPct = (Math.abs(wDes[i]) / state.wMax) * 100.0;
    const isOver = Math.abs(wDes[i]) > state.wMax + 1e-5;

    const radEl = document.getElementById(`w${idx}-rad`);
    radEl.textContent = `${wActual >= 0 ? "+" : ""}${wActual.toFixed(2)} rad/s`;
    radEl.style.color = isOver ? "#F43F5E" : "#F8FAFC";

    document.getElementById(`w${idx}-rpm`).textContent = `${rpm >= 0 ? "+" : ""}${rpm.toFixed(1)} RPM`;

    const pctEl = document.getElementById(`w${idx}-pct`);
    pctEl.textContent = `Beban: ${loadPct.toFixed(0)}%`;
    pctEl.style.color = isOver ? "#F43F5E" : "#94A3B8";

    const bar = document.getElementById(`bar-w${idx}`);
    bar.style.width = `${Math.min(100, loadPct).toFixed(1)}%`;
    bar.classList.toggle("over", isOver);
  }

  // Tab 1 & 5: Forward Kinematics Reconstruction
  const [vxAct, vyAct, omAct] = diag.xiBActual;
  document.getElementById("fk-vx").textContent = `${vxAct.toFixed(3)} m/s`;
  document.getElementById("fk-vy").textContent = `${vyAct.toFixed(3)} m/s`;
  document.getElementById("fk-vmag").textContent = `${Math.hypot(vxAct, vyAct).toFixed(3)} m/s`;
  document.getElementById("fk-om").textContent = `${omAct.toFixed(3)} rad/s`;

  // Tab 2 & 5: Body {B} vs Global Earth {E} & Round-Trip Error
  const [gVx, gVy] = diag.etaDotActual;
  const thetaDeg = wrapAnglePi(state.pose[2]) * (180 / Math.PI);
  document.getElementById("loc-vel").textContent = `${vxAct.toFixed(3)}, ${vyAct.toFixed(3)} m/s`;
  document.getElementById("glob-vel").textContent = `${gVx.toFixed(3)}, ${gVy.toFixed(3)} m/s`;
  document.getElementById("glob-pos").textContent = `${state.pose[0].toFixed(2)}, ${state.pose[1].toFixed(2)} m`;
  document.getElementById("glob-th").textContent = `${thetaDeg.toFixed(1)}°`;
  document.getElementById("err-rt").textContent = `${diag.rawReconstructionErrorL2.toFixed(6)} (${diag.rawReconstructionErrorL2.toExponential(1)})`;

  if (document.activeElement !== slTheta) {
    slTheta.value = Math.round(thetaDeg);
    document.getElementById("lbl-theta").textContent = `${thetaDeg.toFixed(0)}°`;
  }

  // Tab 3 & 5: 2D Hexagonal Velocity Workspace
  if (state.activeTab === "3" || state.activeTab === "5") {
    drawVelocityWorkspace(wsCanvas, {
      vxCmd: state.vx,
      vyCmd: state.vy,
      vxAct,
      vyAct,
      om: omAct,
      R: state.R,
      r: state.r,
      wMax: state.wMax,
      isSaturated,
    });
  }

  // Tab 4 & 5: Simultaneous Capacity Allocation & Automatic Saturation Alert
  if (state.activeTab === "4" || state.activeTab === "5") {
    const wRotDemand = Math.abs((state.R * state.om) / state.r);
    const wTransDemand = Math.max(
      ...diag.matrices.alphasRad.map((a) =>
        Math.abs((-Math.sin(a) * state.vx + Math.cos(a) * state.vy) / state.r)
      )
    );

    const rotRawPct = (wRotDemand / state.wMax) * 100.0;
    const availTransPct = Math.max(0.0, 100.0 - rotRawPct);
    const usedTransRawPct = (wTransDemand / state.wMax) * 100.0;
    const vIsoMax = Math.max(0.0, state.r * (state.wMax - wRotDemand));

    const segRotW = Math.min(100, rotRawPct);
    const segTransW = isSaturated
      ? 0
      : Math.min(Math.max(0, 100 - segRotW), usedTransRawPct);
    const segOverW = isSaturated ? Math.max(0, 100 - segRotW) : 0;

    document.getElementById("seg-rot").style.width = `${segRotW.toFixed(1)}%`;
    document.getElementById("seg-trans").style.width = `${segTransW.toFixed(1)}%`;
    document.getElementById("seg-over").style.width = `${segOverW.toFixed(1)}%`;

    document.getElementById("pct-rot").textContent = `${rotRawPct.toFixed(1)}%`;
    const availEl = document.getElementById("pct-avail-trans");
    availEl.textContent = `${availTransPct.toFixed(1)}%`;
    availEl.className = `stat-val mono ${availTransPct < 15 ? "coral" : ""}`;

    const usedEl = document.getElementById("pct-used-trans");
    usedEl.textContent = `${usedTransRawPct.toFixed(1)}%`;
    usedEl.className = `stat-val mono ${isSaturated ? "coral" : "neutral"}`;

    document.getElementById("val-viso").textContent = `${vIsoMax.toFixed(2)} m/s`;

    document.getElementById("tab4-warning").classList.toggle("hidden", !isSaturated);
    document.getElementById("tab4-ok").classList.toggle("hidden", isSaturated);
  }
}

syncVelocitySliders();
syncWmaxSliders();
requestAnimationFrame(animate);
