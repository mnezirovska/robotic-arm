(function () {
  "use strict";

  const canvas =
    document.getElementById("sceneCanvas") || document.querySelector("canvas");
  const ctx = canvas ? canvas.getContext("2d") : null;
  if (!canvas || !ctx) return;

  function findControl(candidates) {
    for (const id of candidates) {
      const el = document.getElementById(id);
      if (el) return el;
    }
    return null;
  }

  const sliderDefs = [
    {
      key: "baseYaw",
      ids: ["baseYaw", "base_yaw", "baseSlider", "joint0", "base"],
      labelIds: ["baseYawVal", "base_yaw_val", "baseVal"],
      defaultVal: 0,
    },
    {
      key: "joint1",
      ids: ["joint1", "joint_1", "j1"],
      labelIds: ["joint1Val", "joint_1_val", "j1Val"],
      defaultVal: 0,
    },
    {
      key: "joint2",
      ids: ["joint2", "joint_2", "j2"],
      labelIds: ["joint2Val", "joint_2_val", "j2Val"],
      defaultVal: 25,
    },
    {
      key: "joint3",
      ids: ["joint3", "joint_3", "j3"],
      labelIds: ["joint3Val", "joint_3_val", "j3Val"],
      defaultVal: -20,
    },
    {
      key: "sleeveYaw",
      ids: ["sleeveYaw", "sleeve_yaw", "gripperYaw", "wristYaw", "joint4", "sleeve"],
      labelIds: ["sleeveYawVal", "sleeve_yaw_val", "gripperYawVal", "wristYawVal"],
      defaultVal: 0,
    },
    {
      key: "gripperOpen",
      ids: ["gripperOpen", "gripper_open", "jawOpen", "joint5"],
      labelIds: ["gripperOpenVal", "gripper_open_val", "jawOpenVal"],
      defaultVal: 20,
    },
  ];

  const resetBtn = findControl(["resetBtn", "reset", "btnReset"]);
  const allRanges = Array.from(document.querySelectorAll('input[type="range"]'));

  const state = {};
  const defaults = {};
  const sliders = {};
  const labels = {};

  sliderDefs.forEach((def, idx) => {
    defaults[def.key] = def.defaultVal;
    state[def.key] = def.defaultVal;
    sliders[def.key] = findControl(def.ids) || allRanges[idx] || null;
    labels[def.key] = findControl(def.labelIds);
  });

  const DEFAULT_TARGET = [0, 1.95, 0];

  const camera = {
    yaw: 0.65,
    pitch: 0.34,
    distance: 7.4,
    target: [...DEFAULT_TARGET],
    dragging: false,
    panning: false,
    lastX: 0,
    lastY: 0,
  };

  const deg2rad = (d) => (d * Math.PI) / 180;
  const clamp = (v, min, max) => Math.max(min, Math.min(max, v));

  function mat4Identity() {
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  }

  function mat4Mul(a, b) {
    const out = new Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        out[c * 4 + r] =
          a[r] * b[c * 4] +
          a[4 + r] * b[c * 4 + 1] +
          a[8 + r] * b[c * 4 + 2] +
          a[12 + r] * b[c * 4 + 3];
      }
    }
    return out;
  }

  function mat4Translate(x, y, z) {
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];
  }

  function mat4RotX(a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1];
  }

  function mat4RotY(a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1];
  }

  function mat4RotZ(a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  }

  function transformPoint(m, p) {
    const x = p[0], y = p[1], z = p[2];
    return [
      m[0] * x + m[4] * y + m[8] * z + m[12],
      m[1] * x + m[5] * y + m[9] * z + m[13],
      m[2] * x + m[6] * y + m[10] * z + m[14],
    ];
  }

  function buildExtrudedPart(points2D, depth, color, zOffset = -depth / 2) {
    const tris = [];
    const n = points2D.length;
    const z0 = zOffset;
    const z1 = zOffset + depth;

    for (let i = 0; i < n; i++) {
      const a = points2D[i];
      const b = points2D[(i + 1) % n];
      const v0 = [a[0], a[1], z0];
      const v1 = [b[0], b[1], z0];
      const v2 = [b[0], b[1], z1];
      const v3 = [a[0], a[1], z1];
      tris.push([v0, v2, v1], [v0, v3, v2]);
    }

    let cx = 0, cy = 0;
    for (const p of points2D) {
      cx += p[0];
      cy += p[1];
    }
    cx /= n;
    cy /= n;

    for (let i = 0; i < n; i++) {
      const a = points2D[i];
      const b = points2D[(i + 1) % n];
      tris.push([[cx, cy, z1], [b[0], b[1], z1], [a[0], a[1], z1]]);
      tris.push([[cx, cy, z0], [a[0], a[1], z0], [b[0], b[1], z0]]);
    }

    return { tris, color };
  }

  function buildCylinderX(radius, length, segs, color, offset = [0, 0, 0]) {
    const tris = [];
    const half = length / 2;
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      const y0 = Math.cos(a0) * radius + offset[1];
      const z0 = Math.sin(a0) * radius + offset[2];
      const y1 = Math.cos(a1) * radius + offset[1];
      const z1 = Math.sin(a1) * radius + offset[2];
      const p0 = [-half + offset[0], y0, z0];
      const p1 = [half + offset[0], y0, z0];
      const p2 = [half + offset[0], y1, z1];
      const p3 = [-half + offset[0], y1, z1];
      tris.push([p0, p2, p1], [p0, p3, p2]);
    }
    return { tris, color };
  }

  function buildRingX(outerR, innerR, length, segs, color, offset = [0, 0, 0]) {
    const tris = [];
    const half = length / 2;
    const x0 = -half + offset[0];
    const x1 = half + offset[0];

    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;

      const yo0 = Math.cos(a0) * outerR + offset[1];
      const zo0 = Math.sin(a0) * outerR + offset[2];
      const yo1 = Math.cos(a1) * outerR + offset[1];
      const zo1 = Math.sin(a1) * outerR + offset[2];

      const yi0 = Math.cos(a0) * innerR + offset[1];
      const zi0 = Math.sin(a0) * innerR + offset[2];
      const yi1 = Math.cos(a1) * innerR + offset[1];
      const zi1 = Math.sin(a1) * innerR + offset[2];

      tris.push([[x0, yo0, zo0], [x1, yo1, zo1], [x1, yo0, zo0]]);
      tris.push([[x0, yo0, zo0], [x0, yo1, zo1], [x1, yo1, zo1]]);
      tris.push([[x0, yi0, zi0], [x1, yi0, zi0], [x1, yi1, zi1]]);
      tris.push([[x0, yi0, zi0], [x1, yi1, zi1], [x0, yi1, zi1]]);
      tris.push([[x1, yo0, zo0], [x1, yo1, zo1], [x1, yi1, zi1]]);
      tris.push([[x1, yo0, zo0], [x1, yi1, zi1], [x1, yi0, zi0]]);
      tris.push([[x0, yo0, zo0], [x0, yi1, zi1], [x0, yo1, zo1]]);
      tris.push([[x0, yo0, zo0], [x0, yi0, zi0], [x0, yi1, zi1]]);
    }
    return { tris, color };
  }

  function buildCylinderY(radiusTop, radiusBot, height, segs, color, yBot = 0) {
    const tris = [];
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      const x0t = Math.cos(a0) * radiusTop, z0t = Math.sin(a0) * radiusTop;
      const x1t = Math.cos(a1) * radiusTop, z1t = Math.sin(a1) * radiusTop;
      const x0b = Math.cos(a0) * radiusBot, z0b = Math.sin(a0) * radiusBot;
      const x1b = Math.cos(a1) * radiusBot, z1b = Math.sin(a1) * radiusBot;
      tris.push([[x0b, yBot, z0b], [x1t, yBot + height, z1t], [x1b, yBot, z1b]]);
      tris.push([[x0b, yBot, z0b], [x0t, yBot + height, z0t], [x1t, yBot + height, z1t]]);
      tris.push([[0, yBot + height, 0], [x1t, yBot + height, z1t], [x0t, yBot + height, z0t]]);
      tris.push([[0, yBot, 0], [x0b, yBot, z0b], [x1b, yBot, z1b]]);
    }
    return { tris, color };
  }

  const MAT_GRAY = [152, 156, 162];
  const MAT_DARK = [110, 114, 122];
  const MAT_LIGHT = [188, 192, 198];

  function makeBaseLink() {
    return [
      buildCylinderY(0.86, 0.94, 0.56, 32, MAT_GRAY, 0.0),
      buildCylinderY(0.96, 0.98, 0.12, 32, MAT_DARK, 0.0),
    ];
  }

  function makeBaseLinkUpper() {
    const bracket = [[-0.22, 0.0], [0.22, 0.0], [0.28, 0.36], [-0.26, 0.36]];
    return [
      buildCylinderY(0.76, 0.80, 0.18, 32, MAT_LIGHT, 0.52),
      buildExtrudedPart(bracket, 0.44, MAT_GRAY, -0.22),
      buildExtrudedPart([[0.48, 0.56], [0.78, 0.56], [0.78, 0.72], [0.48, 0.72]], 0.24, MAT_DARK, -0.12),
    ];
  }

  function makeArmLink1() {
    const link = [
      [-0.17, 0.0], [0.17, 0.0], [0.21, 0.35], [0.18, 1.46],
      [0.0, 1.62], [-0.18, 1.46], [-0.21, 0.35],
    ];
    return [buildExtrudedPart(link, 0.26, MAT_GRAY, -0.13)];
  }

  function makeArmLink2() {
    const body = [
      [-0.15, 0.08], [0.15, 0.08], [0.17, 1.12], [0.24, 1.32],
      [0.19, 1.50], [0.0, 1.58], [-0.19, 1.50], [-0.24, 1.32], [-0.17, 1.12],
    ];
    return [
      buildCylinderY(0.32, 0.36, 0.18, 24, MAT_DARK, -0.04),
      buildExtrudedPart(body, 0.26, MAT_GRAY, -0.13),
    ];
  }

  function makeArmLink3() {
    const shoulder = [
      [-0.08, -0.22], [0.40, -0.20], [0.44, 0.10], [0.24, 0.22], [-0.08, 0.22],
    ];
    return [
      buildCylinderX(0.32, 0.18, 24, MAT_LIGHT, [-0.08, 0, 0]),
      buildExtrudedPart(shoulder, 0.40, MAT_GRAY, -0.20),
    ];
  }

  function makeGear(radius, teethCount, armLen, hubOffset, color) {
    const pts = [];
    const arcStart = Math.PI * 0.45;
    const arcEnd = Math.PI * 1.62;
    for (let i = 0; i <= teethCount; i++) {
      const t = i / teethCount;
      const ang = arcStart + t * (arcEnd - arcStart);
      const r = i % 2 === 0 ? radius * 1.14 : radius * 0.94;
      pts.push([Math.cos(ang) * r, Math.sin(ang) * r]);
    }
    pts.push([armLen, radius * 0.24], [armLen, -radius * 0.24]);
    const part = buildExtrudedPart(pts, 0.14, color, -0.07);
    if (hubOffset !== 0) {
      part.tris.push(
        ...buildCylinderX(radius * 0.42, 0.12, 16, MAT_LIGHT, [hubOffset, 0, 0]).tris
      );
    }
    return [part];
  }

  function makeGripperPart(sign) {
    const pts = [
      [0.00, -0.06 * sign],
      [0.34, 0.16 * sign],
      [0.64, 0.22 * sign],
      [0.88, 0.12 * sign],
      [0.98, 0.02 * sign],
      [0.92, -0.05 * sign],
      [0.84, -0.01 * sign],
      [0.74, -0.08 * sign],
      [0.52, -0.06 * sign],
      [0.24, -0.15 * sign],
    ];
    return [buildExtrudedPart(pts, 0.15, MAT_GRAY, -0.075)];
  }

  function makeGripperLink() {
    const pts = [
      [-0.36, -0.07], [0.36, -0.07], [0.44, 0.0], [0.36, 0.07],
      [-0.36, 0.07], [-0.44, 0.0],
    ];
    return [buildExtrudedPart(pts, 0.10, MAT_DARK, -0.05)];
  }

  const MESHES = {
    baseLink: makeBaseLink(),
    baseLinkUpper: makeBaseLinkUpper(),
    armLink1: makeArmLink1(),
    armLink2: makeArmLink2(),
    armLink3: makeArmLink3(),
    gripperSleeve: [
      buildRingX(0.30, 0.17, 0.24, 24, MAT_LIGHT, [0, 0, 0]),
      buildExtrudedPart([[-0.06, 0.18], [0.06, 0.18], [0.06, 0.36], [-0.06, 0.36]], 0.10, MAT_DARK, -0.05),
    ],
    gripperBase: [
      buildExtrudedPart(
        [[-0.22, -0.26], [0.44, -0.24], [0.44, 0.20], [-0.06, 0.20], [-0.22, -0.02]],
        0.50,
        MAT_GRAY,
        -0.25
      ),
    ],
    gearLeft: makeGear(0.24, 14, 0.56, -0.10, MAT_DARK),
    gearRight: makeGear(0.24, 14, 0.56, 0.10, MAT_LIGHT),
    gripperPartLeft: makeGripperPart(1),
    gripperPartRight: makeGripperPart(-1),
    gripperLink: makeGripperLink(),
  };

  const lightDir = (() => {
    const v = [0.55, 0.72, 0.42];
    const len = Math.hypot(...v);
    return v.map((n) => n / len);
  })();

  function shadeColor(rgb, dot) {
    const amb = 0.34;
    const diff = Math.max(0, dot) * 0.72;
    const k = amb + diff;
    const r = clamp(Math.round(rgb[0] * k), 0, 255);
    const g = clamp(Math.round(rgb[1] * k), 0, 255);
    const b = clamp(Math.round(rgb[2] * k), 0, 255);
    return `rgb(${r},${g},${b})`;
  }

  function resize() {
    const rect = canvas.parentElement.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.floor(rect.width * dpr));
    canvas.height = Math.max(1, Math.floor(rect.height * dpr));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function drawGrid(viewMat, w, h, fov, aspect) {
    ctx.save();
    ctx.strokeStyle = "rgba(136, 192, 208, 0.14)";
    ctx.lineWidth = 1;
    const span = 4.5;
    const step = 0.75;

    for (let i = -6; i <= 6; i++) {
      const c = i * step;
      const lines = [
        [[c, 0, -span], [c, 0, span]],
        [[-span, 0, c], [span, 0, c]],
      ];
      for (const [p0, p1] of lines) {
        const a = project(transformPoint(viewMat, p0), w, h, fov, aspect);
        const b = project(transformPoint(viewMat, p1), w, h, fov, aspect);
        if (a && b) {
          ctx.beginPath();
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
        }
      }
    }
    ctx.restore();
  }

  function buildViewMatrix() {
    const cx = camera.target[0] + camera.distance * Math.cos(camera.pitch) * Math.sin(camera.yaw);
    const cy = camera.target[1] + camera.distance * Math.sin(camera.pitch);
    const cz = camera.target[2] + camera.distance * Math.cos(camera.pitch) * Math.cos(camera.yaw);

    const f = [camera.target[0] - cx, camera.target[1] - cy, camera.target[2] - cz];
    const fLen = Math.hypot(...f) || 1;
    f[0] /= fLen; f[1] /= fLen; f[2] /= fLen;

    const upRef = [0, 1, 0];
    const s = [
      f[1] * upRef[2] - f[2] * upRef[1],
      f[2] * upRef[0] - f[0] * upRef[2],
      f[0] * upRef[1] - f[1] * upRef[0],
    ];
    const sLen = Math.hypot(...s) || 1;
    s[0] /= sLen; s[1] /= sLen; s[2] /= sLen;

    const u = [
      s[1] * f[2] - s[2] * f[1],
      s[2] * f[0] - s[0] * f[2],
      s[0] * f[1] - s[1] * f[0],
    ];

    return [
      s[0], u[0], -f[0], 0,
      s[1], u[1], -f[1], 0,
      s[2], u[2], -f[2], 0,
      -(s[0] * cx + s[1] * cy + s[2] * cz),
      -(u[0] * cx + u[1] * cy + u[2] * cz),
      f[0] * cx + f[1] * cy + f[2] * cz,
      1,
    ];
  }

  function project(v, w, h, fov, aspect) {
    if (v[2] >= -0.15) return null;
    const f = 1 / Math.tan(fov / 2);
    const px = (v[0] * f) / aspect / -v[2];
    const py = (v[1] * f) / -v[2];
    return { x: (px * 0.5 + 0.5) * w, y: (-py * 0.5 + 0.5) * h, z: v[2] };
  }

  function collectPartTris(parts, modelMat, viewMat, bucket) {
    const mvp = mat4Mul(viewMat, modelMat);
    for (const part of parts) {
      for (const tri of part.tris) {
        const v0 = transformPoint(mvp, tri[0]);
        const v1 = transformPoint(mvp, tri[1]);
        const v2 = transformPoint(mvp, tri[2]);

        const ux = v1[0] - v0[0], uy = v1[1] - v0[1], uz = v1[2] - v0[2];
        const vx = v2[0] - v0[0], vy = v2[1] - v0[1], vz = v2[2] - v0[2];
        const nx = uy * vz - uz * vy;
        const ny = uz * vx - ux * vz;
        const nz = ux * vy - uy * vx;
        const nLen = Math.hypot(nx, ny, nz) || 1;
        const n = [nx / nLen, ny / nLen, nz / nLen];

        const dot = Math.abs(n[0] * lightDir[0] + n[1] * lightDir[1] + n[2] * lightDir[2]);
        const depth = (v0[2] + v1[2] + v2[2]) / 3;
        bucket.push({ v0, v1, v2, depth, color: shadeColor(part.color, dot) });
      }
    }
  }

  function render() {
    const rect = canvas.parentElement.getBoundingClientRect();
    const w = rect.width;
    const h = rect.height;
    const aspect = w / Math.max(1, h);
    const fov = deg2rad(42);

    ctx.clearRect(0, 0, w, h);

    const viewMat = buildViewMatrix();
    drawGrid(viewMat, w, h, fov, aspect);

    const bucket = [];

    const mBase = mat4Identity();
    collectPartTris(MESHES.baseLink, mBase, viewMat, bucket);

    const mBaseUpper = mat4Mul(mBase, mat4RotY(deg2rad(state.baseYaw)));
    collectPartTris(MESHES.baseLinkUpper, mBaseUpper, viewMat, bucket);

    const mJ1 = mat4Mul(mBaseUpper, mat4Mul(mat4Translate(0, 0.70, 0), mat4RotZ(deg2rad(state.joint1))));
    collectPartTris(MESHES.armLink1, mJ1, viewMat, bucket);

    const mJ2 = mat4Mul(mJ1, mat4Mul(mat4Translate(0, 1.48, 0), mat4RotZ(deg2rad(state.joint2))));
    collectPartTris(MESHES.armLink2, mJ2, viewMat, bucket);

    const mJ3 = mat4Mul(mJ2, mat4Mul(mat4Translate(0, 1.46, 0), mat4RotZ(deg2rad(state.joint3))));
    collectPartTris(MESHES.armLink3, mJ3, viewMat, bucket);

    const mSleeve = mat4Mul(mJ3, mat4Mul(mat4Translate(0.52, 0, 0), mat4RotX(deg2rad(state.sleeveYaw))));
    collectPartTris(MESHES.gripperSleeve, mSleeve, viewMat, bucket);

    const mGripBase = mat4Mul(mSleeve, mat4Translate(0.24, 0, 0));
    collectPartTris(MESHES.gripperBase, mGripBase, viewMat, bucket);

    const openAngle = deg2rad(clamp(state.gripperOpen, 0, 100) * 0.45);
    const mGearL = mat4Mul(mGripBase, mat4Mul(mat4Translate(0.32, 0.14, -0.14), mat4RotZ(openAngle)));
    const mGearR = mat4Mul(mGripBase, mat4Mul(mat4Translate(0.32, -0.14, 0.14), mat4RotZ(-openAngle)));
    collectPartTris(MESHES.gearLeft, mGearL, viewMat, bucket);
    collectPartTris(MESHES.gearRight, mGearR, viewMat, bucket);

    const mPartL = mat4Mul(mGripBase, mat4Mul(mat4Translate(0.36, 0.16, 0), mat4RotZ(openAngle)));
    const mPartR = mat4Mul(mGripBase, mat4Mul(mat4Translate(0.36, -0.16, 0), mat4RotZ(-openAngle)));
    collectPartTris(MESHES.gripperPartLeft, mPartL, viewMat, bucket);
    collectPartTris(MESHES.gripperPartRight, mPartR, viewMat, bucket);

    const mLink = mat4Mul(mGripBase, mat4Translate(0.54, 0, 0));
    collectPartTris(MESHES.gripperLink, mLink, viewMat, bucket);

    bucket.sort((a, b) => a.depth - b.depth);

    for (const item of bucket) {
      const p0 = project(item.v0, w, h, fov, aspect);
      const p1 = project(item.v1, w, h, fov, aspect);
      const p2 = project(item.v2, w, h, fov, aspect);
      if (!p0 || !p1 || !p2) continue;

      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.closePath();
      ctx.fillStyle = item.color;
      ctx.fill();
      ctx.strokeStyle = "rgba(20, 24, 33, 0.24)";
      ctx.lineWidth = 0.5;
      ctx.stroke();
    }

    requestAnimationFrame(render);
  }

  function syncUI() {
    for (const def of sliderDefs) {
      const el = sliders[def.key];
      const lbl = labels[def.key];
      if (el && document.activeElement !== el) el.value = String(state[def.key]);
      if (lbl) lbl.textContent = `${state[def.key]}°`;
    }
  }

  sliderDefs.forEach((def, idx) => {
    const el = sliders[def.key];
    if (!el) return;
    const onChange = () => {
      state[def.key] = Number(el.value);
      syncUI();
    };
    el.addEventListener("input", onChange);
    el.addEventListener("change", onChange);
    if (el.dataset) el.dataset.sliderIdx = String(idx);
  });

  document.addEventListener("input", (e) => {
    const target = e.target;
    if (!(target instanceof HTMLInputElement) || target.type !== "range") return;
    const idx = allRanges.indexOf(target);
    const def =
      sliderDefs.find((d) => d.ids.includes(target.id) || sliders[d.key] === target) ||
      (idx >= 0 ? sliderDefs[idx] : null);
    if (!def) return;
    sliders[def.key] = target;
    state[def.key] = Number(target.value);
    syncUI();
  });

  if (resetBtn) {
    resetBtn.addEventListener("click", () => {
      Object.assign(state, defaults);
      camera.yaw = 0.65;
      camera.pitch = 0.34;
      camera.distance = 7.4;
      camera.target = [...DEFAULT_TARGET];
      syncUI();
    });
  }

  canvas.addEventListener("contextmenu", (e) => {
    e.preventDefault();
  });

  canvas.addEventListener("mousedown", (e) => {
    e.preventDefault();
    camera.lastX = e.clientX;
    camera.lastY = e.clientY;

    if (e.button === 2 || (e.button === 0 && e.shiftKey)) {
      camera.panning = true;
      camera.dragging = false;
    } else if (e.button === 0) {
      camera.dragging = true;
      camera.panning = false;
    }
  });

  window.addEventListener("mouseup", () => {
    camera.dragging = false;
    camera.panning = false;
  });

  window.addEventListener("mousemove", (e) => {
    const dx = e.clientX - camera.lastX;
    const dy = e.clientY - camera.lastY;
    camera.lastX = e.clientX;
    camera.lastY = e.clientY;

    if (camera.panning) {
      const scale = camera.distance * 0.0014;
      const rightX = Math.cos(camera.yaw);
      const rightZ = -Math.sin(camera.yaw);
      camera.target[0] -= dx * rightX * scale;
      camera.target[2] -= dx * rightZ * scale;
      camera.target[1] += dy * scale;
      return;
    }

    if (camera.dragging) {
      camera.yaw -= dx * 0.0025;
      camera.pitch = clamp(camera.pitch + dy * 0.0025, -0.15, 0.95);
    }
  });

  canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      camera.distance = clamp(camera.distance + e.deltaY * 0.004, 3.6, 14.0);
    },
    { passive: false }
  );

  window.addEventListener("resize", resize);
  resize();
  syncUI();
  requestAnimationFrame(render);
})();