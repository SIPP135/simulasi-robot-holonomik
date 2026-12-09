import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

/**
 * Deep Slate & Emerald Lab — 3D GrabCAD Holonomic 3-Wheel Scene
 * Preserves true Right-Handed Z-Up GrabCAD orientation:
 *   +X_E (East / Forward Ref), +Y_E (North / Left Ref), +Z_E (Up)
 *   Wheel 1: alpha_1 = 0 deg (+x_B Front Apex)
 *   Wheel 2: alpha_2 = 120 deg (Rear-Left)
 *   Wheel 3: alpha_3 = 240 deg (Rear-Right)
 */
export class TriBaseScene3D {
  constructor(container, callbacks = {}) {
    this.container = container;
    this.onLoadProgress = callbacks.onLoadProgress || null;
    this.onFloorDoubleClick = callbacks.onFloorDoubleClick || null;
    this.onWheelHover = callbacks.onWheelHover || null;

    // 1. Deep Slate Background & Fog (#0F172A)
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color("#0F172A");
    this.scene.fog = new THREE.FogExp2("#0F172A", 0.068);

    const w = container.clientWidth || window.innerWidth;
    const h = container.clientHeight || window.innerHeight;

    this.camera = new THREE.PerspectiveCamera(40, w / h, 0.02, 50);
    this.camera.up.set(0, 0, 1);
    const isMobile = w <= 768;
    this.camera.position.set(isMobile ? -0.68 : -0.56, isMobile ? -0.66 : -0.54, isMobile ? 0.56 : 0.46);

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: "high-performance",
      preserveDrawingBuffer: true,
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(w, h);
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(this.renderer.domElement);

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

    // OrbitControls with smooth touch rotate + pinch-to-zoom on mobile
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.075;
    this.controls.maxDistance = 11.0;
    this.controls.minDistance = 0.22;
    this.controls.maxPolarAngle = Math.PI * 0.485;
    this.controls.touches = {
      ONE: THREE.TOUCH.ROTATE,
      TWO: THREE.TOUCH.DOLLY_PAN,
    };
    this.controls.target.set(0, 0, isMobile ? -0.04 : 0.055);

    this.followRobot = true;
    this.isOrbitDragging = false;

    // Smooth camera lerp state
    this.camTransition = null;
    this.controls.addEventListener("start", () => {
      this.isOrbitDragging = true;
      this.camTransition = null; // User manual orbit cancels automatic lerp cleanly
    });
    this.controls.addEventListener("end", () => {
      this.isOrbitDragging = false;
    });

    // GrabCAD Node References, Dynamic Materials & Spin Rings
    this.chassisNode = null;
    this.wheelNodes = [null, null, null];
    this.wheelSpinGroups = [null, null, null];
    this.wheelHubMaterials = [null, null, null];
    this.wheelSpinRings = [null, null, null];
    this.wheelRingMats = [null, null, null];
    this.wheelRayTargets = [[], [], []];

    // Two-way hover state
    this.hoveredWheelFromUI = -1;
    this.hoveredWheelFrom3D = -1;
    this.raycaster = new THREE.Raycaster();
    this.pointerNDC = new THREE.Vector2();
    this.groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    this._lastRayTime = 0;

    // Trail, Ghost Heading Afterimages, & Click-to-Move Sonar Ripples
    this.maxTrailPts = 900;
    this.actualTrailPts = [];
    this.targetTrailPts = [];
    this.ghostTrailItems = [];
    this.lastGhostPose = null;
    this.sonarRipples = [];
    this.clickTargetActive = false;
    this.clickTargetPos = new THREE.Vector3();
    this.elapsedTime = 0;

    this._setupStudioLights();
    this._setupFloorAndConcentricRings();
    this._setupEarthFrame();
    this._setupRobotHierarchy();
    this._setupWheelSpinRings();
    this._setupTrailsAndGhosts();
    this._setupClickTargetAndRipples();
    this._setupPointerInteractions();
    this._loadGrabCADModel();

    window.addEventListener("resize", () => this.resize());
  }

  _setupStudioLights() {
    const ambient = new THREE.AmbientLight("#F8FAFC", 0.45);
    this.scene.add(ambient);

    const hemi = new THREE.HemisphereLight("#F8FAFC", "#0F172A", 0.85);
    hemi.position.set(0, 0, 5);
    this.scene.add(hemi);

    const dirLight = new THREE.DirectionalLight("#FFFFFF", 1.65);
    dirLight.position.set(1.6, -2.0, 2.8);
    dirLight.castShadow = true;
    dirLight.shadow.mapSize.set(2048, 2048);
    dirLight.shadow.camera.near = 0.3;
    dirLight.shadow.camera.far = 9.0;
    const d = 1.9;
    dirLight.shadow.camera.left = -d;
    dirLight.shadow.camera.right = d;
    dirLight.shadow.camera.top = d;
    dirLight.shadow.camera.bottom = -d;
    dirLight.shadow.bias = -0.0004;
    dirLight.shadow.radius = 2.5;
    this.dirLight = dirLight;
    this.scene.add(dirLight);
    this.scene.add(dirLight.target);

    const rimLight = new THREE.DirectionalLight("#6366F1", 0.55);
    rimLight.position.set(-1.8, 1.9, 1.4);
    this.scene.add(rimLight);
  }

  _setupFloorAndConcentricRings() {
    // Deep Slate #0F172A Matte Shadow Floor
    const floorGeo = new THREE.PlaneGeometry(28, 28);
    const floorMat = new THREE.MeshStandardMaterial({
      color: "#0F172A",
      roughness: 0.92,
      metalness: 0.08,
      envMapIntensity: 0.15,
    });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.receiveShadow = true;
    floor.position.z = -0.0006;
    this.scene.add(floor);

    // Fine Grid (#1E293B) + Major Meter Grid
    const subGrid = new THREE.GridHelper(16, 64, "#1E293B", "#1E293B");
    subGrid.rotation.x = Math.PI / 2;
    subGrid.position.z = 0.0002;
    this.scene.add(subGrid);

    const mainGrid = new THREE.GridHelper(16, 16, "#334155", "#1E293B");
    mainGrid.rotation.x = Math.PI / 2;
    mainGrid.position.z = 0.0005;
    this.scene.add(mainGrid);

    // Concentric Arena Distance Rings (1m, 2m, 3m) with subtle floor labels
    const ringSpecs = [
      { radius: 1.0, color: "#10B981", opacity: 0.28, label: "1m" },
      { radius: 2.0, color: "#334155", opacity: 0.55, label: "2m" },
      { radius: 3.0, color: "#334155", opacity: 0.42, label: "3m" },
    ];
    ringSpecs.forEach(({ radius, color, opacity, label }) => {
      const geo = new THREE.RingGeometry(radius - 0.0045, radius + 0.0045, 128);
      const mat = new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const ring = new THREE.Mesh(geo, mat);
      ring.position.z = 0.0012;
      this.scene.add(ring);

      // Subtle flat distance tag on the floor at +X axis
      const tag = this._makeFloorTag(label, radius === 1.0 ? "#10B981" : "#64748B");
      tag.position.set(radius + 0.09, -0.09, 0.002);
      this.scene.add(tag);
    });
  }

  _makeFloorTag(text, color = "#64748B") {
    const canvas = document.createElement("canvas");
    canvas.width = 128;
    canvas.height = 64;
    const ctx = canvas.getContext("2d");
    ctx.fillStyle = color;
    ctx.font = "700 34px 'JetBrains Mono', Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, 64, 34);
    const tex = new THREE.CanvasTexture(canvas);
    const mat = new THREE.MeshBasicMaterial({
      map: tex,
      transparent: true,
      opacity: 0.72,
      depthWrite: false,
    });
    return new THREE.Mesh(new THREE.PlaneGeometry(0.18, 0.09), mat);
  }

  _makeBadgeSprite(text, borderColor = "#10B981", textColor = "#F8FAFC") {
    const canvas = document.createElement("canvas");
    canvas.width = 256;
    canvas.height = 88;
    const ctx = canvas.getContext("2d");

    ctx.fillStyle = "rgba(15, 23, 42, 0.88)";
    ctx.beginPath();
    ctx.roundRect(12, 12, 232, 64, 14);
    ctx.fill();
    ctx.strokeStyle = borderColor;
    ctx.lineWidth = 3.5;
    ctx.stroke();

    ctx.fillStyle = textColor;
    ctx.font = "700 30px 'JetBrains Mono', Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, 128, 45);

    const tex = new THREE.CanvasTexture(canvas);
    const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
    const sp = new THREE.Sprite(mat);
    sp.scale.set(0.145, 0.05, 1);
    return sp;
  }

  _setupEarthFrame() {
    this.earthFrameGroup = new THREE.Group();
    this.earthFrameGroup.position.set(0, 0, 0.0025);

    const xArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.42, "#F43F5E", 0.055, 0.028);
    const yArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.42, "#10B981", 0.055, 0.028);
    const zArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.24, "#6366F1", 0.045, 0.024);
    this.earthFrameGroup.add(xArrow, yArrow, zArrow);

    const lblXE = this._makeBadgeSprite("+X_E (Earth)", "#F43F5E", "#FECDD3");
    lblXE.position.set(0.50, 0, 0.025);
    const lblYE = this._makeBadgeSprite("+Y_E (Earth)", "#10B981", "#A7F3D0");
    lblYE.position.set(0, 0.50, 0.025);
    this.earthFrameGroup.add(lblXE, lblYE);

    this.scene.add(this.earthFrameGroup);
  }

  _setupRobotHierarchy() {
    this.robotGroup = new THREE.Group();
    this.scene.add(this.robotGroup);

    this.cadRoot = new THREE.Group();
    this.robotGroup.add(this.cadRoot);

    // Local Body Frame {B} Triad
    this.bodyFrameGroup = new THREE.Group();
    this.bodyFrameGroup.position.set(0, 0, 0.112);

    const bx = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.29, "#F43F5E", 0.045, 0.024);
    const by = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.29, "#10B981", 0.045, 0.024);
    const bz = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.18, "#6366F1", 0.038, 0.020);
    this.bodyFrameGroup.add(bx, by, bz);

    const lblBx = this._makeBadgeSprite("+x_B", "#F43F5E", "#FFE4E6");
    lblBx.scale.set(0.105, 0.038, 1);
    lblBx.position.set(0.34, 0, 0.015);
    const lblBy = this._makeBadgeSprite("+y_B", "#10B981", "#D1FAE5");
    lblBy.scale.set(0.105, 0.038, 1);
    lblBy.position.set(0, 0.34, 0.015);
    this.bodyFrameGroup.add(lblBx, lblBy);

    this.robotGroup.add(this.bodyFrameGroup);

    // Wheel Labels (W1, W2, W3) + Per-Wheel Tangential Spin Direction Arrows
    this.wheelDecorGroup = new THREE.Group();
    this.wheelBadges = [1, 2, 3].map((id, idx) => {
      const degs = ["0°", "120°", "240°"];
      const sp = this._makeBadgeSprite(`W${id} (${degs[idx]})`, "#334155", "#F8FAFC");
      sp.scale.set(0.125, 0.042, 1);
      this.wheelDecorGroup.add(sp);
      return sp;
    });

    this.wheelDirArrows = [0, 1, 2].map(() =>
      new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.12, "#10B981", 0.038, 0.022)
    );
    this.wheelDirArrows.forEach((a) => this.wheelDecorGroup.add(a));
    this.robotGroup.add(this.wheelDecorGroup);

    // Total Linear Velocity Vector (#10B981 Emerald) & Desired Ghost Vector (#94A3B8)
    this.velGroup = new THREE.Group();
    this.velGroup.position.set(0, 0, 0.125);
    this.linearVelArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(),
      0.35,
      "#10B981",
      0.065,
      0.036
    );
    this.desiredVelArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(),
      0.35,
      "#94A3B8",
      0.05,
      0.026
    );
    this.velGroup.add(this.desiredVelArrow, this.linearVelArrow);

    // Indigo Rotation Indicator (#6366F1)
    this.rotIndicatorGroup = new THREE.Group();
    this.rotIndicatorGroup.position.set(0, 0, 0.02);
    const arcGeo = new THREE.TorusGeometry(0.115, 0.0055, 12, 48, Math.PI * 1.35);
    const arcMat = new THREE.MeshBasicMaterial({ color: "#6366F1" });
    this.rotArcMesh = new THREE.Mesh(arcGeo, arcMat);
    const coneGeo = new THREE.ConeGeometry(0.018, 0.042, 14);
    const coneMat = new THREE.MeshBasicMaterial({ color: "#6366F1" });
    this.rotConeMesh = new THREE.Mesh(coneGeo, coneMat);
    this.rotIndicatorGroup.add(this.rotArcMesh, this.rotConeMesh);
    this.velGroup.add(this.rotIndicatorGroup);

    this.robotGroup.add(this.velGroup);
  }

  /**
   * Thin Circular Spin Arrow Rings around each omni wheel (W1, W2, W3)
   * Lies in the wheel's rolling plane (perpendicular to radial motor shaft) and spins live at wAct[i]
   */
  _setupWheelSpinRings() {
    this.wheelRingHolders = [];
    this.wheelRingSpinners = [];
    this.wheelRingArrowCones = [[], [], []];

    const ringRadius = 0.066; // Slightly outside r=0.0545m omni rollers
    const arcSpan = Math.PI * 0.68;
    const arcGeo = new THREE.TorusGeometry(ringRadius, 0.0024, 8, 28, arcSpan);
    const coneGeo = new THREE.ConeGeometry(0.0075, 0.020, 10);

    for (let i = 0; i < 3; i++) {
      const mat = new THREE.MeshBasicMaterial({
        color: "#10B981",
        transparent: true,
        opacity: 0.88,
      });
      this.wheelRingMats[i] = mat;

      // Holder positioned at wheel center, oriented so its local +Z points along inward radial shaft axis (-cos(alpha), -sin(alpha), 0)!
      const holder = new THREE.Group();
      const spinner = new THREE.Group();

      // Two symmetric opposing arcs + cones in spinner's XY plane (which is perpendicular to local +Z shaft!)
      for (let k = 0; k < 2; k++) {
        const offsetAngle = k * Math.PI;
        const arc = new THREE.Mesh(arcGeo, mat);
        arc.rotation.z = offsetAngle;
        spinner.add(arc);

        const conePivot = new THREE.Group();
        const tipAngle = offsetAngle + arcSpan;
        conePivot.position.set(ringRadius * Math.cos(tipAngle), ringRadius * Math.sin(tipAngle), 0);
        // Default cone points +Y; tangent for +Z CCW rotation at angle phi is (-sin(phi), cos(phi)) -> rotZ = phi
        conePivot.rotation.z = tipAngle;
        const cone = new THREE.Mesh(coneGeo, mat);
        conePivot.add(cone);
        spinner.add(conePivot);
        this.wheelRingArrowCones[i].push({ conePivot, offsetAngle, arcSpan, ringRadius });
      }

      holder.add(spinner);
      this.robotGroup.add(holder);
      this.wheelRingHolders.push(holder);
      this.wheelRingSpinners.push(spinner);
    }
  }

  _setupTrailsAndGhosts() {
    const createLine = (color, dashed = false) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(this.maxTrailPts * 3), 3));
      geo.setDrawRange(0, 0);
      const mat = dashed
        ? new THREE.LineDashedMaterial({ color, dashSize: 0.055, gapSize: 0.035, transparent: true, opacity: 0.85 })
        : new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.95 });
      const line = new THREE.Line(geo, mat);
      line.frustumCulled = false;
      this.scene.add(line);
      return line;
    };

    this.actualTrailLine = createLine("#10B981", false);
    this.targetTrailLine = createLine("#94A3B8", true);

    // Ghost Heading Trail Afterimages Group (Tab 4 Simultaneous Translation-Rotation)
    this.ghostTrailGroup = new THREE.Group();
    this.scene.add(this.ghostTrailGroup);

    // Stylized triangular chassis footprint outline + Indigo heading chevron
    const triPts = [];
    for (let i = 0; i <= 3; i++) {
      const a = (i * 2 * Math.PI) / 3;
      triPts.push(new THREE.Vector3(0.175 * Math.cos(a), 0.175 * Math.sin(a), 0));
    }
    this.ghostTriGeo = new THREE.BufferGeometry().setFromPoints(triPts);

    const chevShape = new THREE.Shape();
    chevShape.moveTo(0.14, 0);
    chevShape.lineTo(0.03, 0.045);
    chevShape.lineTo(0.055, 0);
    chevShape.lineTo(0.03, -0.045);
    chevShape.closePath();
    this.ghostChevGeo = new THREE.ShapeGeometry(chevShape);
  }

  _setupClickTargetAndRipples() {
    // Glowing #10B981 Target Beacon at Click-to-Move destination
    this.clickTargetGroup = new THREE.Group();
    this.clickTargetGroup.visible = false;

    const innerDot = new THREE.Mesh(
      new THREE.CircleGeometry(0.028, 32),
      new THREE.MeshBasicMaterial({ color: "#10B981", transparent: true, opacity: 0.95, side: THREE.DoubleSide })
    );
    innerDot.position.z = 0.005;

    const outerReticle = new THREE.Mesh(
      new THREE.RingGeometry(0.068, 0.082, 48),
      new THREE.MeshBasicMaterial({ color: "#10B981", transparent: true, opacity: 0.85, side: THREE.DoubleSide })
    );
    outerReticle.position.z = 0.005;
    this.clickReticleMesh = outerReticle;

    // Subtle vertical light pin
    const pinGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.16, 12);
    pinGeo.rotateX(Math.PI / 2);
    const pin = new THREE.Mesh(
      pinGeo,
      new THREE.MeshBasicMaterial({ color: "#10B981", transparent: true, opacity: 0.55 })
    );
    pin.position.z = 0.085;

    this.clickTargetGroup.add(innerDot, outerReticle, pin);
    this.scene.add(this.clickTargetGroup);

    // Expanding Sonar Ripple Container
    this.rippleGroup = new THREE.Group();
    this.scene.add(this.rippleGroup);
    this.rippleGeo = new THREE.RingGeometry(0.86, 1.0, 64);
  }

  spawnSonarRipple(x, y) {
    // Two staggered waves for rich sonar ripple effect
    for (let wave = 0; wave < 2; wave++) {
      const mat = new THREE.MeshBasicMaterial({
        color: "#10B981",
        transparent: true,
        opacity: 0.9,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(this.rippleGeo, mat);
      mesh.position.set(x, y, 0.0045);
      mesh.scale.set(0.04, 0.04, 1);
      this.rippleGroup.add(mesh);
      this.sonarRipples.push({
        mesh,
        mat,
        age: -wave * 0.22, // second ring trails by 220ms
        duration: 1.05,
      });
    }
  }

  setClickTarget(x, y) {
    this.clickTargetActive = true;
    this.clickTargetPos.set(x, y, 0);
    this.clickTargetGroup.position.set(x, y, 0);
    this.clickTargetGroup.visible = true;
    this.spawnSonarRipple(x, y);
  }

  clearClickTarget() {
    this.clickTargetActive = false;
    this.clickTargetGroup.visible = false;
  }

  _setupPointerInteractions() {
    const dom = this.renderer.domElement;

    const getNDC = (clientX, clientY) => {
      const rect = dom.getBoundingClientRect();
      this.pointerNDC.x = ((clientX - rect.left) / rect.width) * 2 - 1;
      this.pointerNDC.y = -((clientY - rect.top) / rect.height) * 2 + 1;
    };

    const triggerFloorClickAt = (clientX, clientY) => {
      getNDC(clientX, clientY);
      this.raycaster.setFromCamera(this.pointerNDC, this.camera);
      const hit = new THREE.Vector3();
      if (this.raycaster.ray.intersectPlane(this.groundPlane, hit)) {
        const dist = Math.hypot(hit.x, hit.y);
        if (dist > 4.2) {
          hit.x = (hit.x / dist) * 4.2;
          hit.y = (hit.y / dist) * 4.2;
        }
        this.setClickTarget(hit.x, hit.y);
        if (this.onFloorDoubleClick) this.onFloorDoubleClick(hit.x, hit.y);
      }
    };

    // Desktop Double-Click to Move
    dom.addEventListener("dblclick", (e) => {
      triggerFloorClickAt(e.clientX, e.clientY);
    });

    // Mobile Double-Tap to Move (single finger)
    let lastTapTime = 0;
    let lastTapX = 0;
    let lastTapY = 0;
    dom.addEventListener(
      "touchend",
      (e) => {
        if (e.changedTouches.length !== 1 || e.touches.length > 0) return;
        const t = e.changedTouches[0];
        const now = performance.now();
        if (now - lastTapTime < 320 && Math.hypot(t.clientX - lastTapX, t.clientY - lastTapY) < 32) {
          lastTapTime = 0;
          triggerFloorClickAt(t.clientX, t.clientY);
        } else {
          lastTapTime = now;
          lastTapX = t.clientX;
          lastTapY = t.clientY;
        }
      },
      { passive: true }
    );

    // 3D -> Telemetry Raycaster Hover Detection on Wheels (W1, W2, W3)
    dom.addEventListener("pointermove", (e) => {
      if (this.isOrbitDragging || e.pointerType === "touch") return;
      const now = performance.now();
      if (now - this._lastRayTime < 32) return; // ~30 Hz lightweight hover check
      this._lastRayTime = now;

      const allTargets = [
        ...this.wheelRayTargets[0],
        ...this.wheelRayTargets[1],
        ...this.wheelRayTargets[2],
      ];
      if (allTargets.length === 0) return;

      getNDC(e.clientX, e.clientY);
      this.raycaster.setFromCamera(this.pointerNDC, this.camera);
      const hits = this.raycaster.intersectObjects(allTargets, false);

      let detectedIdx = -1;
      if (hits.length > 0) {
        const hitObj = hits[0].object;
        if (typeof hitObj.userData.wheelIdx === "number") {
          detectedIdx = hitObj.userData.wheelIdx;
        }
      }

      if (detectedIdx !== this.hoveredWheelFrom3D) {
        this.hoveredWheelFrom3D = detectedIdx;
        dom.style.cursor = detectedIdx >= 0 ? "pointer" : "grab";
        if (this.onWheelHover) this.onWheelHover(detectedIdx);
      }
    });

    dom.addEventListener("pointerleave", () => {
      if (this.hoveredWheelFrom3D !== -1) {
        this.hoveredWheelFrom3D = -1;
        dom.style.cursor = "grab";
        if (this.onWheelHover) this.onWheelHover(-1);
      }
    });
  }

  setHoveredWheelFromUI(wheelIdx) {
    this.hoveredWheelFromUI = wheelIdx;
  }

  _loadGrabCADModel() {
    // Exact Deep Slate & Emerald Lab PBR Materials for GrabCAD Mesh Components
    const matSilverAluminum = new THREE.MeshStandardMaterial({
      color: "#CBD5E1",
      metalness: 0.75,
      roughness: 0.30,
      envMapIntensity: 0.85,
    });
    const matAnodizedGunmetal = new THREE.MeshStandardMaterial({
      color: "#334155",
      metalness: 0.80,
      roughness: 0.35,
      envMapIntensity: 0.85,
    });
    const matMatteCarbonRoller = new THREE.MeshStandardMaterial({
      color: "#18181B",
      metalness: 0.10,
      roughness: 0.85,
      envMapIntensity: 0.25,
    });

    for (let i = 0; i < 3; i++) {
      this.wheelHubMaterials[i] = new THREE.MeshStandardMaterial({
        color: "#059669",
        metalness: 0.60,
        roughness: 0.35,
        emissive: "#000000",
        emissiveIntensity: 0.0,
        envMapIntensity: 0.8,
      });
    }

    const assignPartMaterial = (meshObj, wheelIdx = -1) => {
      const matName = meshObj.material?.name || "";
      if (matName === "OmniRollerGrip") {
        meshObj.material = matMatteCarbonRoller;
      } else if (matName === "OmniWheelPlate" && wheelIdx >= 0) {
        meshObj.material = this.wheelHubMaterials[wheelIdx];
      } else if (
        matName === "MotorRS775" ||
        matName === "BearingBlock" ||
        matName === "BrassCoupling"
      ) {
        meshObj.material = matAnodizedGunmetal;
      } else {
        meshObj.material = matSilverAluminum;
      }
      meshObj.castShadow = true;
      meshObj.receiveShadow = true;

      if (wheelIdx >= 0) {
        meshObj.userData.wheelIdx = wheelIdx;
        this.wheelRayTargets[wheelIdx].push(meshObj);
      }
    };

    const loader = new GLTFLoader();
    loader.load(
      "./models/tri_base.glb",
      (gltf) => {
        const root = gltf.scene;

        this.chassisNode = root.getObjectByName("chassis");
        if (this.chassisNode) {
          this.chassisNode.traverse((obj) => {
            if (obj.isMesh) assignPartMaterial(obj, -1);
          });
        }

        ["wheel_1", "wheel_2", "wheel_3"].forEach((wName, idx) => {
          const wNode = root.getObjectByName(wName);
          if (wNode) {
            this.wheelNodes[idx] = wNode;
            wNode.traverse((obj) => {
              if (obj.isMesh) assignPartMaterial(obj, idx);
            });

            const spinHolder = new THREE.Group();
            while (wNode.children.length > 0) {
              spinHolder.add(wNode.children[0]);
            }
            if (wNode.isMesh) {
              const m = new THREE.Mesh(wNode.geometry, wNode.material);
              m.castShadow = true;
              m.receiveShadow = true;
              m.userData.wheelIdx = idx;
              this.wheelRayTargets[idx].push(m);
              spinHolder.add(m);
              wNode.geometry = new THREE.BufferGeometry();
            }
            wNode.add(spinHolder);
            this.wheelSpinGroups[idx] = spinHolder;
          }
        });

        this.cadRoot.add(root);
        if (this.onLoadProgress) this.onLoadProgress(100, true);
      },
      (xhr) => {
        if (this.onLoadProgress && xhr.total) {
          this.onLoadProgress(Math.round((xhr.loaded / xhr.total) * 100), false);
        }
      },
      (err) => {
        console.error("Error loading GrabCAD tri_base.glb:", err);
        if (this.onLoadProgress) this.onLoadProgress(-1, false, err);
      }
    );
  }

  clearTrails() {
    this.actualTrailPts = [];
    this.targetTrailPts = [];
    this.actualTrailLine.geometry.setDrawRange(0, 0);
    this.targetTrailLine.geometry.setDrawRange(0, 0);
    this.lastGhostPose = null;

    while (this.ghostTrailItems.length > 0) {
      const item = this.ghostTrailItems.pop();
      this.ghostTrailGroup.remove(item.group);
      item.triMat.dispose();
      item.chevMat.dispose();
    }
  }

  _appendLinePoint(arr, line, x, y, z) {
    if (arr.length > 0) {
      const last = arr[arr.length - 1];
      if (Math.hypot(x - last[0], y - last[1]) < 0.008) return;
    }
    arr.push([x, y, z]);
    if (arr.length > this.maxTrailPts) arr.shift();
    const posAttr = line.geometry.attributes.position;
    for (let i = 0; i < arr.length; i++) {
      posAttr.setXYZ(i, arr[i][0], arr[i][1], arr[i][2]);
    }
    posAttr.needsUpdate = true;
    line.geometry.setDrawRange(0, arr.length);
    if (line.material.isLineDashedMaterial) line.computeLineDistances();
  }

  _spawnGhostAfterimage(x, y, theta) {
    const group = new THREE.Group();
    group.position.set(x, y, 0.0055);
    group.rotation.z = theta;

    const triMat = new THREE.LineBasicMaterial({
      color: "#10B981",
      transparent: true,
      opacity: 0.42,
      depthWrite: false,
    });
    const triLine = new THREE.Line(this.ghostTriGeo, triMat);

    const chevMat = new THREE.MeshBasicMaterial({
      color: "#6366F1",
      transparent: true,
      opacity: 0.84,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const chevMesh = new THREE.Mesh(this.ghostChevGeo, chevMat);
    chevMesh.position.z = 0.001;

    group.add(triLine, chevMesh);
    this.ghostTrailGroup.add(group);
    this.ghostTrailItems.push({
      group,
      triMat,
      chevMat,
      age: 0,
      lifetime: 5.5,
    });

    if (this.ghostTrailItems.length > 44) {
      const oldest = this.ghostTrailItems.shift();
      this.ghostTrailGroup.remove(oldest.group);
      oldest.triMat.dispose();
      oldest.chevMat.dispose();
    }
  }

  recordTrajectory(poseActual, poseTarget, showTargetComparison, showGhostHeading) {
    const [x, y, theta] = poseActual;
    this._appendLinePoint(this.actualTrailPts, this.actualTrailLine, x, y, 0.004);

    if (showTargetComparison && poseTarget) {
      this._appendLinePoint(this.targetTrailPts, this.targetTrailLine, poseTarget[0], poseTarget[1], 0.003);
    }

    if (showGhostHeading) {
      let shouldSpawn = false;
      if (!this.lastGhostPose) {
        shouldSpawn = true;
      } else {
        const dist = Math.hypot(x - this.lastGhostPose[0], y - this.lastGhostPose[1]);
        const dAng = Math.abs(Math.atan2(Math.sin(theta - this.lastGhostPose[2]), Math.cos(theta - this.lastGhostPose[2])));
        if (dist >= 0.23 || (dist >= 0.05 && dAng >= 0.55)) {
          shouldSpawn = true;
        }
      }
      if (shouldSpawn) {
        this.lastGhostPose = [x, y, theta];
        this._spawnGhostAfterimage(x, y, theta);
      }
    }
  }

  /**
   * Smooth interpolated camera view transition (Cubic Ease-Out Lerp)
   */
  setCameraView(mode, pose = [0, 0, 0], instant = false) {
    const [rx, ry] = pose;
    const isMobile = (this.container.clientWidth || window.innerWidth) <= 768;
    const zOffset = isMobile ? -0.05 : 0.055;

    let endPos, endTarget;
    if (mode === "close") {
      this.followRobot = true;
      endPos = new THREE.Vector3(rx - (isMobile ? 0.68 : 0.56), ry - (isMobile ? 0.66 : 0.54), isMobile ? 0.56 : 0.46);
      endTarget = new THREE.Vector3(rx, ry, zOffset);
    } else if (mode === "arena") {
      this.followRobot = false;
      endPos = new THREE.Vector3(isMobile ? -2.05 : -1.65, isMobile ? -2.15 : -1.75, isMobile ? 1.85 : 1.45);
      endTarget = new THREE.Vector3(0, 0, isMobile ? -0.18 : 0.04);
    } else if (mode === "top") {
      this.followRobot = false;
      endPos = new THREE.Vector3(0, -0.001, isMobile ? 3.45 : 2.85);
      endTarget = new THREE.Vector3(0, isMobile ? -0.35 : 0, 0);
    } else {
      return;
    }

    if (instant) {
      this.camTransition = null;
      this.camera.position.copy(endPos);
      this.controls.target.copy(endTarget);
      this.controls.update();
      return;
    }

    this.camTransition = {
      startPos: this.camera.position.clone(),
      startTarget: this.controls.target.clone(),
      endPos,
      endTarget,
      elapsed: 0,
      duration: 0.68,
    };
  }

  captureSnapshotDataURL() {
    this.renderer.render(this.scene, this.camera);
    return this.renderer.domElement.toDataURL("image/png");
  }

  updateScene({
    pose,
    R,
    r,
    wDes,
    wAct,
    wMax,
    vCmd,
    vRec,
    activeTab,
    isClampingDiverging,
    dt,
    paused,
  }) {
    this.elapsedTime += dt;
    const [x, y, theta] = pose;
    const prevX = this.robotGroup.position.x;
    const prevY = this.robotGroup.position.y;

    this.robotGroup.position.set(x, y, 0);
    this.robotGroup.rotation.set(0, 0, theta);

    // Keep shadow light centered around robot
    this.dirLight.position.set(x + 1.6, y - 2.0, 2.8);
    this.dirLight.target.position.set(x, y, 0);

    // Smooth camera lerp or follow-robot delta tracking
    if (this.camTransition) {
      this.camTransition.elapsed += dt;
      const t = Math.min(1.0, this.camTransition.elapsed / this.camTransition.duration);
      const ease = 1 - Math.pow(1 - t, 3); // Cubic ease-out

      if (this.followRobot) {
        const dx = x - prevX;
        const dy = y - prevY;
        this.camTransition.endPos.x += dx;
        this.camTransition.endPos.y += dy;
        this.camTransition.endTarget.x += dx;
        this.camTransition.endTarget.y += dy;
      }

      this.camera.position.lerpVectors(this.camTransition.startPos, this.camTransition.endPos, ease);
      this.controls.target.lerpVectors(this.camTransition.startTarget, this.camTransition.endTarget, ease);
      if (t >= 1.0) this.camTransition = null;
    } else if (this.followRobot) {
      const dx = x - prevX;
      const dy = y - prevY;
      this.camera.position.x += dx;
      this.camera.position.y += dy;
      this.controls.target.x += dx;
      this.controls.target.y += dy;
    }

    // Scale GrabCAD chassis & wheel placements smoothly if R or r changes
    const cadR = 0.1990541;
    const cadr = 0.0545;
    const scaleRadius = r / cadr;
    const scaleChassis = R / cadR;

    if (this.chassisNode) {
      this.chassisNode.scale.set(scaleChassis, scaleChassis, 1.0);
      this.chassisNode.position.z = r - cadr;
    }

    const activeHoverWheel = this.hoveredWheelFromUI >= 0 ? this.hoveredWheelFromUI : this.hoveredWheelFrom3D;
    const alphas = [0, (2 * Math.PI) / 3, (4 * Math.PI) / 3];

    for (let i = 0; i < 3; i++) {
      const alpha = alphas[i];
      const wNode = this.wheelNodes[i];
      const spinHolder = this.wheelSpinGroups[i];
      const wx = R * Math.cos(alpha);
      const wy = R * Math.sin(alpha);
      const inwardAxis = new THREE.Vector3(-Math.cos(alpha), -Math.sin(alpha), 0).normalize();

      if (wNode && spinHolder) {
        wNode.position.set(wx, wy, r);
        wNode.scale.set(scaleRadius, scaleRadius, scaleRadius);

        if (!paused) {
          spinHolder.rotateOnAxis(inwardAxis, wAct[i] * dt);
        }
      }

      // Dynamic Wheel Hub Material: Saturation (#F43F5E) + Two-Way Hover Emissive Highlight
      const isWheelOver = Math.abs(wDes[i]) > wMax + 1e-5;
      const isHovered = activeHoverWheel === i;
      const hubMat = this.wheelHubMaterials[i];
      if (hubMat) {
        if (isWheelOver) {
          hubMat.color.set("#F43F5E");
          hubMat.emissive.set("#F43F5E");
          hubMat.emissiveIntensity = isHovered ? 0.65 : 0.34;
        } else if (isHovered) {
          hubMat.color.set("#10B981");
          hubMat.emissive.set("#10B981");
          hubMat.emissiveIntensity = 0.52;
        } else {
          hubMat.color.set("#059669");
          hubMat.emissive.set("#000000");
          hubMat.emissiveIntensity = 0.0;
        }
      }

      // Update Rotating Circular Spin Arrow Ring around each wheel
      const ringHolder = this.wheelRingHolders[i];
      const ringSpinner = this.wheelRingSpinners[i];
      const ringMat = this.wheelRingMats[i];
      if (ringHolder && ringSpinner && ringMat) {
        ringHolder.position.set(wx, wy, r);
        ringHolder.scale.set(scaleRadius, scaleRadius, scaleRadius);
        // Align holder's local +Z axis along inwardAxis so spinner rotates in wheel rolling plane
        ringHolder.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), inwardAxis);

        const absW = Math.abs(wAct[i]);
        if (absW > 0.06) {
          if (!paused) {
            ringSpinner.rotation.z += wAct[i] * dt;
          }
          const dirSign = wAct[i] >= 0 ? 1 : -1;
          // Flip cone tips to match CW vs CCW spin direction
          this.wheelRingArrowCones[i].forEach(({ conePivot, offsetAngle, arcSpan, ringRadius }) => {
            const tipA = dirSign > 0 ? offsetAngle + arcSpan : offsetAngle;
            conePivot.position.set(ringRadius * Math.cos(tipA), ringRadius * Math.sin(tipA), 0);
            conePivot.rotation.z = tipA + (dirSign > 0 ? 0 : Math.PI);
          });
          ringMat.color.set(isWheelOver ? "#F43F5E" : isHovered ? "#6EE7B7" : "#10B981");
          ringMat.opacity = isHovered ? 0.98 : Math.min(0.92, 0.42 + absW * 0.05);
        } else {
          ringMat.color.set(isHovered ? "#10B981" : "#64748B");
          ringMat.opacity = isHovered ? 0.85 : 0.20;
        }
      }

      // Wheel Badge & Tangential Traction Arrow
      this.wheelBadges[i].position.set(
        (R + 0.072) * Math.cos(alpha),
        (R + 0.072) * Math.sin(alpha),
        r + 0.068
      );

      const wArrow = this.wheelDirArrows[i];
      const linWheelVel = wAct[i] * r;
      if (Math.abs(linWheelVel) > 0.012 && (activeTab === "1" || activeTab === "3" || activeTab === "5")) {
        wArrow.visible = true;
        const sgn = linWheelVel >= 0 ? 1 : -1;
        const tDir = new THREE.Vector3(-Math.sin(alpha) * sgn, Math.cos(alpha) * sgn, 0);
        wArrow.position.set(wx, wy, r + 0.068);
        wArrow.setDirection(tDir);
        wArrow.setColor(new THREE.Color(isWheelOver ? "#F43F5E" : "#10B981"));
        const len = Math.min(0.22, 0.055 + Math.abs(linWheelVel) * 0.16);
        wArrow.setLength(len, 0.034, 0.020);
      } else {
        wArrow.visible = false;
      }
    }

    // Linear Velocity Arrow (#10B981 Emerald, or #F43F5E when clamping distorts path)
    const speedAct = Math.hypot(vRec.vx, vRec.vy);
    if (speedAct > 0.015) {
      this.linearVelArrow.visible = true;
      this.linearVelArrow.setDirection(new THREE.Vector3(vRec.vx / speedAct, vRec.vy / speedAct, 0));
      const len = Math.min(0.72, 0.12 + speedAct * 0.42);
      this.linearVelArrow.setLength(len, 0.06, 0.034);
      this.linearVelArrow.setColor(new THREE.Color(isClampingDiverging ? "#F43F5E" : "#10B981"));
    } else {
      this.linearVelArrow.visible = false;
    }

    // Ghost desired velocity vector when saturated in Tab 3 / Q&A
    const speedCmd = Math.hypot(vCmd.vx, vCmd.vy);
    const anyOver = wDes.some((w) => Math.abs(w) > wMax + 1e-5);
    if (anyOver && speedCmd > 0.015 && (activeTab === "3" || activeTab === "5")) {
      this.desiredVelArrow.visible = true;
      this.desiredVelArrow.setDirection(new THREE.Vector3(vCmd.vx / speedCmd, vCmd.vy / speedCmd, 0));
      const cmdLen = Math.min(0.82, 0.12 + speedCmd * 0.42);
      this.desiredVelArrow.setLength(cmdLen, 0.048, 0.025);
    } else {
      this.desiredVelArrow.visible = false;
    }

    // Indigo Rotation Indicator (#6366F1)
    if (Math.abs(vRec.om) > 0.04) {
      this.rotIndicatorGroup.visible = true;
      const ccw = vRec.om > 0;
      const arcSpan = Math.min(Math.PI * 1.55, 0.45 + Math.abs(vRec.om) * 0.28);
      this.rotArcMesh.geometry.dispose();
      this.rotArcMesh.geometry = new THREE.TorusGeometry(0.115, 0.005, 10, 40, arcSpan);
      this.rotArcMesh.rotation.set(ccw ? 0 : Math.PI, 0, 0);

      const endAngle = ccw ? arcSpan : -arcSpan;
      this.rotConeMesh.position.set(0.115 * Math.cos(endAngle), 0.115 * Math.sin(endAngle), 0);
      this.rotConeMesh.rotation.set(0, 0, endAngle + (ccw ? 0 : Math.PI));
    } else {
      this.rotIndicatorGroup.visible = false;
    }

    // Animate Click-to-Move Target Reticle Pulse
    if (this.clickTargetActive) {
      const pulse = 1.0 + 0.14 * Math.sin(this.elapsedTime * 6.0);
      this.clickReticleMesh.scale.set(pulse, pulse, 1);
    }

    // Animate Expanding Sonar Ripples
    for (let i = this.sonarRipples.length - 1; i >= 0; i--) {
      const rp = this.sonarRipples[i];
      rp.age += dt;
      if (rp.age < 0) {
        rp.mesh.visible = false;
        continue;
      }
      rp.mesh.visible = true;
      const p = rp.age / rp.duration;
      if (p >= 1.0) {
        this.rippleGroup.remove(rp.mesh);
        rp.mat.dispose();
        this.sonarRipples.splice(i, 1);
      } else {
        const ease = 1 - Math.pow(1 - p, 2.4);
        const radius = 0.04 + ease * 0.56;
        rp.mesh.scale.set(radius, radius, 1);
        rp.mat.opacity = (1 - p) * 0.88;
      }
    }

    // Fade Ghost Heading Afterimages smoothly over lifetime (Tab 4)
    if (!paused) {
      for (let i = this.ghostTrailItems.length - 1; i >= 0; i--) {
        const g = this.ghostTrailItems[i];
        g.age += dt;
        const frac = g.age / g.lifetime;
        if (frac >= 1.0) {
          this.ghostTrailGroup.remove(g.group);
          g.triMat.dispose();
          g.chevMat.dispose();
          this.ghostTrailItems.splice(i, 1);
        } else {
          const fade = Math.pow(1 - frac, 1.45);
          g.triMat.opacity = 0.42 * fade;
          g.chevMat.opacity = 0.84 * fade;
        }
      }
    }

    // Contextual 3D Overlays per Tab
    this.earthFrameGroup.visible = activeTab === "2" || activeTab === "4" || activeTab === "5";
    this.bodyFrameGroup.visible = activeTab === "2" || activeTab === "4" || activeTab === "5";
    this.actualTrailLine.material.color.set(isClampingDiverging ? "#F43F5E" : "#10B981");
    this.targetTrailLine.visible = (activeTab === "3" || activeTab === "5") && this.targetTrailPts.length > 1;
    this.ghostTrailGroup.visible = activeTab === "4" || activeTab === "5";

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  resize() {
    const w = this.container.clientWidth || window.innerWidth;
    const h = this.container.clientHeight || window.innerHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }
}
