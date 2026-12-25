(function () {
  const DATA = window.CUBESAT_ANIM_DATA;
  const container = document.getElementById('canvas-container');
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(42, container.clientWidth / container.clientHeight, 0.01, 5000);

  const ambientLight = new THREE.AmbientLight(0x4b5c7a, 0.9);
  scene.add(ambientLight);
  const sunLight = new THREE.DirectionalLight(0xffffff, 1.45);
  sunLight.position.set(100, 20, 30);
  scene.add(sunLight);
  const rimLight = new THREE.DirectionalLight(0x4f86c6, 0.45);
  rimLight.position.set(-80, -30, -40);
  scene.add(rimLight);

  const starGeo = new THREE.BufferGeometry();
  const starCount = 1400;
  const starPos = new Float32Array(starCount * 3);
  let seed = 4219;
  function rand() {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  }
  for (let i = 0; i < starCount; i++) {
    const u = rand() * 2 - 1;
    const phi = rand() * Math.PI * 2;
    const r = 650 + rand() * 350;
    const s = Math.sqrt(1 - u * u);
    starPos[i * 3] = r * s * Math.cos(phi);
    starPos[i * 3 + 1] = r * s * Math.sin(phi);
    starPos[i * 3 + 2] = r * u;
  }
  starGeo.setAttribute('position', new THREE.BufferAttribute(starPos, 3));
  const starMat = new THREE.PointsMaterial({ color: 0xdbeafe, size: 1.4, sizeAttenuation: true });
  scene.add(new THREE.Points(starGeo, starMat));

  const KM_TO_SCENE = 1.0 / 1000.0;
  const EARTH_R = DATA.meta.earth_radius_km * KM_TO_SCENE;

  const earthGroup = new THREE.Group();
  scene.add(earthGroup);

  const loader = new THREE.TextureLoader();
  const dayTex = loader.load(window.EARTH_DAY_DATA_URI);
  const nightTex = loader.load(window.EARTH_NIGHT_DATA_URI);
  const sunUniform = { value: new THREE.Vector3(1, 0, 0) };

  const earthMat = new THREE.ShaderMaterial({
    uniforms: {
      dayTexture: { value: dayTex },
      nightTexture: { value: nightTex },
      sunDir: sunUniform
    },
    vertexShader: [
      'varying vec2 vUv;',
      'varying vec3 vWorldNormal;',
      'void main() {',
      '  vUv = uv;',
      '  vWorldNormal = normalize(mat3(modelMatrix) * normal);',
      '  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);',
      '}'
    ].join('\n'),
    fragmentShader: [
      'uniform sampler2D dayTexture;',
      'uniform sampler2D nightTexture;',
      'uniform vec3 sunDir;',
      'varying vec2 vUv;',
      'varying vec3 vWorldNormal;',
      'void main() {',
      '  vec3 n = normalize(vWorldNormal);',
      '  float ndl = dot(n, normalize(sunDir));',
      '  float dayMix = smoothstep(-0.18, 0.22, ndl);',
      '  vec3 dayCol = texture2D(dayTexture, vUv).rgb * (0.20 + 0.95 * max(ndl, 0.0));',
      '  vec3 nightCol = texture2D(nightTexture, vUv).rgb * 1.45;',
      '  vec3 col = mix(nightCol, dayCol, dayMix);',
      '  gl_FragColor = vec4(col, 1.0);',
      '}'
    ].join('\n')
  });

  const earthMesh = new THREE.Mesh(new THREE.SphereGeometry(EARTH_R, 64, 48), earthMat);
  earthMesh.rotation.x = Math.PI / 2;
  earthGroup.add(earthMesh);

  const atmoMat = new THREE.MeshBasicMaterial({
    color: 0x3b82f6,
    transparent: true,
    opacity: 0.10,
    side: THREE.BackSide
  });
  earthGroup.add(new THREE.Mesh(new THREE.SphereGeometry(EARTH_R * 1.028, 48, 32), atmoMat));

  const shadowMat = new THREE.MeshBasicMaterial({
    color: 0x050816,
    transparent: true,
    opacity: 0.42,
    depthWrite: false,
    side: THREE.DoubleSide
  });
  const shadowCylinder = new THREE.Mesh(new THREE.CylinderGeometry(EARTH_R, EARTH_R, EARTH_R * 3.5, 48, 1, true), shadowMat);
  earthGroup.add(shadowCylinder);

  const fieldLinesGroup = new THREE.Group();
  const fieldLineMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.24 });
  const tilt = 11.5 * Math.PI / 180;
  for (let p = 0; p < 10; p++) {
    const lon = (p / 10) * Math.PI * 2;
    const pts = [];
    const rMax = EARTH_R * 2.1;
    for (let j = 0; j <= 48; j++) {
      const lat = -1.25 + (j / 48) * 2.5;
      const r = rMax * Math.cos(lat) * Math.cos(lat);
      if (r < EARTH_R * 0.99) continue;
      const x0 = r * Math.cos(lat) * Math.cos(lon);
      const y0 = r * Math.cos(lat) * Math.sin(lon);
      const z0 = r * Math.sin(lat);
      const x1 = x0 * Math.cos(tilt) + z0 * Math.sin(tilt);
      const y1 = y0;
      const z1 = -x0 * Math.sin(tilt) + z0 * Math.cos(tilt);
      pts.push(new THREE.Vector3(x1, y1, z1));
    }
    if (pts.length > 2) {
      fieldLinesGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), fieldLineMat));
    }
  }
  earthGroup.add(fieldLinesGroup);

  const orbitLineMat = new THREE.LineBasicMaterial({ color: 0x60a5fa, transparent: true, opacity: 0.72 });
  let orbitLine = null;

  function buildCubeSat(accentHex) {
    const g = new THREE.Group();
    const s = 1.0;
    const railMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.75, roughness: 0.30 });
    const panelMat = new THREE.MeshStandardMaterial({
      color: 0x0f1f3d,
      metalness: 0.35,
      roughness: 0.25,
      transparent: true,
      opacity: 0.38,
      side: THREE.DoubleSide
    });
    const cellLineMat = new THREE.LineBasicMaterial({ color: 0x60a5fa, transparent: true, opacity: 0.5 });
    const coilMat = new THREE.MeshStandardMaterial({ color: 0xd97706, metalness: 0.65, roughness: 0.35, emissive: 0x000000 });
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.85, roughness: 0.20 });
    const accentMat = new THREE.MeshStandardMaterial({ color: accentHex, metalness: 0.6, roughness: 0.3 });

    const rThick = 0.08;
    const half = s * 0.5;
    const railOffsets = [
      [-half, -half], [half, -half], [half, half], [-half, half]
    ];
    for (let i = 0; i < 4; i++) {
      const a = railOffsets[i][0];
      const b = railOffsets[i][1];
      const rz = new THREE.Mesh(new THREE.BoxGeometry(rThick, rThick, s + 0.04), railMat);
      rz.position.set(a, b, 0);
      g.add(rz);
      const rx = new THREE.Mesh(new THREE.BoxGeometry(s, rThick, rThick), railMat);
      rx.position.set(0, a, b);
      g.add(rx);
      const ry = new THREE.Mesh(new THREE.BoxGeometry(rThick, s, rThick), railMat);
      ry.position.set(a, 0, b);
      g.add(ry);
    }

    const panelMeshes = [];
    const faceConfigs = [
      [0, 0, half, 0, 0],
      [0, 0, -half, Math.PI, 0],
      [half, 0, 0, 0, Math.PI / 2],
      [-half, 0, 0, 0, -Math.PI / 2],
      [0, half, 0, -Math.PI / 2, 0],
      [0, -half, 0, Math.PI / 2, 0]
    ];
    for (let i = 0; i < faceConfigs.length; i++) {
      const fc = faceConfigs[i];
      const pm = new THREE.Mesh(new THREE.PlaneGeometry(s * 0.84, s * 0.84), panelMat.clone());
      pm.position.set(fc[0], fc[1], fc[2]);
      pm.rotation.set(fc[3], fc[4], 0);
      g.add(pm);
      panelMeshes.push(pm);
    }

    const nadirCone = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.22, 0.14, 24), accentMat);
    nadirCone.rotation.x = Math.PI / 2;
    nadirCone.position.set(0, 0, half + 0.06);
    g.add(nadirCone);

    const antMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: 0.8, roughness: 0.2 });
    const ant1 = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.72, 8), antMat);
    ant1.rotation.x = Math.PI / 2;
    ant1.position.set(0.32, 0.32, -half - 0.36);
    g.add(ant1);
    const ant2 = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.72, 8), antMat);
    ant2.rotation.x = Math.PI / 2;
    ant2.position.set(-0.32, -0.32, -half - 0.36);
    g.add(ant2);

    const coilX = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.74, 16), coilMat.clone());
    coilX.rotation.z = Math.PI / 2;
    coilX.position.set(0, -0.34, -0.28);
    g.add(coilX);
    const coilY = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.74, 16), coilMat.clone());
    coilY.position.set(-0.34, 0, -0.28);
    g.add(coilY);
    const coilZ = new THREE.Mesh(new THREE.TorusGeometry(0.35, 0.032, 10, 28), coilMat.clone());
    coilZ.position.set(0, 0, -0.34);
    g.add(coilZ);

    const wheels = [];
    const wheelDirs = [
      { pos: [0.22, 0, 0.05], rot: [0, 0, Math.PI / 2], axis: 'x' },
      { pos: [0, 0.22, 0.05], rot: [0, 0, 0], axis: 'y' },
      { pos: [0, 0, 0.22], rot: [Math.PI / 2, 0, 0], axis: 'z' }
    ];
    for (let i = 0; i < 3; i++) {
      const wg = new THREE.Group();
      wg.position.set(wheelDirs[i].pos[0], wheelDirs[i].pos[1], wheelDirs[i].pos[2]);
      wg.rotation.set(wheelDirs[i].rot[0], wheelDirs[i].rot[1], wheelDirs[i].rot[2]);
      const disk = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.07, 20), wheelMat);
      wg.add(disk);
      const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.08, 0.03), accentMat);
      wg.add(spoke);
      g.add(wg);
      wheels.push(wg);
    }

    const bodyAxes = new THREE.AxesHelper(0.9);
    g.add(bodyAxes);

    const edgeGeo = new THREE.EdgesGeometry(new THREE.BoxGeometry(s, s, s));
    g.add(new THREE.LineSegments(edgeGeo, cellLineMat));

    return { group: g, panels: panelMeshes, coils: [coilX, coilY, coilZ], wheels: wheels };
  }

  function buildArrowSet() {
    const g = new THREE.Group();
    const bArr = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1.6, 0x38bdf8, 0.28, 0.14);
    const mArr = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1.3, 0xfb923c, 0.24, 0.12);
    const tArr = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 1.3, 0xe879f9, 0.24, 0.12);
    const hArr = new THREE.ArrowHelper(new THREE.Vector3(1, 1, 0).normalize(), new THREE.Vector3(), 1.7, 0x4ade80, 0.28, 0.14);
    const sArr = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1.8, 0xfacc15, 0.28, 0.14);
    g.add(bArr, mArr, tArr, hArr, sArr);
    return { group: g, B: bArr, m: mArr, tau: tArr, H: hArr, Sun: sArr };
  }

  const satA = buildCubeSat(0xf59e0b);
  const satB = buildCubeSat(0x22c55e);
  const arrowsA = buildArrowSet();
  const arrowsB = buildArrowSet();
  scene.add(satA.group, satB.group, arrowsA.group, arrowsB.group);

  const sphereGroup = new THREE.Group();
  scene.add(sphereGroup);
  const unitSphereMesh = new THREE.Mesh(
    new THREE.SphereGeometry(1.0, 48, 32),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, transparent: true, opacity: 0.28, wireframe: true })
  );
  sphereGroup.add(unitSphereMesh);
  sphereGroup.add(new THREE.AxesHelper(1.4));

  function makeCurveLine(ptsArr, colorHex) {
    const pts = ptsArr.map(function (p) { return new THREE.Vector3(p[0], p[1], p[2]); });
    return new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: colorHex, transparent: true, opacity: 0.85 })
    );
  }
  const sd = DATA.scene3.sphere_demo;
  sphereGroup.add(makeCurveLine(sd.b_planar, 0xf59e0b));
  sphereGroup.add(makeCurveLine(sd.b_tetra, 0xa855f7));
  sphereGroup.add(makeCurveLine(sd.b_poly, 0x38bdf8));

  const dotPlanar = new THREE.Mesh(new THREE.SphereGeometry(0.055, 16, 16), new THREE.MeshBasicMaterial({ color: 0xf59e0b }));
  const dotTetra = new THREE.Mesh(new THREE.SphereGeometry(0.055, 16, 16), new THREE.MeshBasicMaterial({ color: 0xa855f7 }));
  const dotPoly = new THREE.Mesh(new THREE.SphereGeometry(0.06, 16, 16), new THREE.MeshBasicMaterial({ color: 0x38bdf8 }));
  const vecXPoly = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1.0, 0x38bdf8, 0.14, 0.08);
  const vecXLock = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1.0, 0xef4444, 0.14, 0.08);
  const coneAngle = sd.cone_half_angle_deg * Math.PI / 180;
  const coneGeom = new THREE.ConeGeometry(Math.tan(coneAngle) * 1.15, 1.15, 32, 1, true);
  coneGeom.rotateX(-Math.PI / 2);
  coneGeom.translate(0, 0, 0.575);
  const coneMesh = new THREE.Mesh(
    coneGeom,
    new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.20, side: THREE.DoubleSide })
  );
  sphereGroup.add(dotPlanar, dotTetra, dotPoly, vecXPoly, vecXLock, coneMesh);
  sphereGroup.visible = false;

  const state = {
    sceneId: 'scene1',
    submode: 'fixed_vs_ag',
    cameraMode: 'closeup',
    cutaway: true,
    playing: true,
    speed: 'auto',
    simTime: 0,
    yaw: -Math.PI / 2,
    pitch: 0.18,
    dist: 4.1,
    target: new THREE.Vector3(0, 0, 0)
  };

  let dragging = false;
  let lastX = 0;
  let lastY = 0;
  renderer.domElement.addEventListener('mousedown', function (e) {
    dragging = true;
    lastX = e.clientX;
    lastY = e.clientY;
  });
  window.addEventListener('mouseup', function () { dragging = false; });
  window.addEventListener('mousemove', function (e) {
    if (!dragging) return;
    state.yaw -= (e.clientX - lastX) * 0.007;
    state.pitch = Math.max(-1.48, Math.min(1.48, state.pitch + (e.clientY - lastY) * 0.007));
    lastX = e.clientX;
    lastY = e.clientY;
  });
  renderer.domElement.addEventListener('wheel', function (e) {
    e.preventDefault();
    state.dist = Math.max(1.5, Math.min(80, state.dist * (1 + e.deltaY * 0.001)));
  }, { passive: false });

  const subSelect = document.getElementById('submode-select');
  const camSelect = document.getElementById('camera-select');
  const cutawayBtn = document.getElementById('cutaway-btn');
  const playBtn = document.getElementById('play-btn');
  const resetBtn = document.getElementById('reset-btn');
  const speedSelect = document.getElementById('speed-select');
  const scrubber = document.getElementById('scrubber');

  function populateSubmodes() {
    subSelect.innerHTML = '';
    let opts = [];
    if (state.sceneId === 'scene1') {
      opts = [
        ['fixed_vs_ag', 'Side-by-Side: Fixed-B Bug vs AG2012'],
        ['stall_vs_ag', 'Side-by-Side: k=4e5 Stall vs AG2012']
      ];
    } else if (state.sceneId === 'scene2') {
      opts = [
        ['full', 'Realistic 1U Mission (MEKF + Stateflow)']
      ];
    } else {
      opts = [
        ['sphere', '3D S^2 Phase Transition (C* = 4/3 vs Cone Lock)'],
        ['laws', 'CubeSat Laws: Question A vs AG2012'],
        ['willis', 'CubeSat Laws: Willis 2024 vs Invernizzi-Lovera']
      ];
    }
    opts.forEach(function (o) {
      const el = document.createElement('option');
      el.value = o[0];
      el.textContent = o[1];
      subSelect.appendChild(el);
    });
    state.submode = opts[0][0];
    state.simTime = 0;
    rebuildOrbitTrack();
    applyDefaultCamera();
  }

  function applyDefaultCamera() {
    if (state.sceneId === 'scene3' && state.submode === 'sphere') {
      state.dist = 3.2;
      state.yaw = -1.15;
      state.pitch = 0.35;
    } else if (state.cameraMode === 'orbit') {
      state.dist = 18.0;
      state.yaw = -Math.PI / 2 + 0.45;
      state.pitch = 0.32;
    } else if (state.cameraMode === 'chase') {
      state.dist = 2.6;
      state.yaw = -Math.PI / 2 + 0.35;
      state.pitch = 0.20;
    } else {
      state.dist = state.sceneId === 'scene2' ? 2.8 : 4.1;
      state.yaw = -Math.PI / 2;
      state.pitch = 0.18;
    }
  }

  function rebuildOrbitTrack() {
    if (orbitLine) {
      earthGroup.remove(orbitLine);
      orbitLine.geometry.dispose();
      orbitLine = null;
    }
    const sc = DATA[state.sceneId];
    if (!sc || !sc.r_eci_km) return;
    const pts = sc.r_eci_km.map(function (r) {
      return new THREE.Vector3(r[0] * KM_TO_SCENE, r[1] * KM_TO_SCENE, r[2] * KM_TO_SCENE);
    });
    orbitLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), orbitLineMat);
    earthGroup.add(orbitLine);
  }

  document.querySelectorAll('.tab-btn').forEach(function (btn) {
    btn.addEventListener('click', function () {
      document.querySelectorAll('.tab-btn').forEach(function (b) { b.classList.remove('active'); });
      btn.classList.add('active');
      state.sceneId = btn.dataset.scene;
      populateSubmodes();
    });
  });

  subSelect.addEventListener('change', function () {
    state.submode = subSelect.value;
    state.simTime = 0;
    applyDefaultCamera();
  });
  camSelect.addEventListener('change', function () {
    state.cameraMode = camSelect.value;
    applyDefaultCamera();
  });
  cutawayBtn.addEventListener('click', function () {
    state.cutaway = !state.cutaway;
    cutawayBtn.textContent = state.cutaway ? 'Cutaway: ON' : 'Cutaway: OFF';
    cutawayBtn.classList.toggle('active', state.cutaway);
    const op = state.cutaway ? 0.36 : 0.96;
    satA.panels.concat(satB.panels).forEach(function (m) { m.material.opacity = op; });
  });
  playBtn.addEventListener('click', function () {
    state.playing = !state.playing;
    playBtn.textContent = state.playing ? 'Pause' : 'Play';
    playBtn.classList.toggle('active', state.playing);
  });
  resetBtn.addEventListener('click', function () { state.simTime = 0; });
  speedSelect.addEventListener('change', function () {
    state.speed = speedSelect.value === 'auto' ? 'auto' : Number(speedSelect.value);
    document.getElementById('val-speed').textContent = state.speed === 'auto' ? 'Auto' : (state.speed + 'x');
  });
  scrubber.addEventListener('input', function () {
    const dur = getDuration();
    state.simTime = (Number(scrubber.value) / 1000) * dur;
  });

  function getDuration() {
    if (state.sceneId === 'scene3' && state.submode === 'sphere') {
      const t = DATA.scene3.sphere_demo.t;
      return t[t.length - 1];
    }
    const t = DATA[state.sceneId].t_s;
    return t[t.length - 1];
  }

  function findBracket(tArr, tVal) {
    const n = tArr.length;
    if (tVal <= tArr[0]) return [0, 0, 0];
    if (tVal >= tArr[n - 1]) return [n - 1, n - 1, 0];
    let lo = 0;
    let hi = n - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (tArr[mid] <= tVal) lo = mid; else hi = mid;
    }
    const alpha = (tVal - tArr[lo]) / Math.max(1e-12, tArr[hi] - tArr[lo]);
    return [lo, hi, alpha];
  }

  function lerpVec(arr, i0, i1, a) {
    const p0 = arr[i0];
    const p1 = arr[i1];
    return new THREE.Vector3(
      p0[0] + (p1[0] - p0[0]) * a,
      p0[1] + (p1[1] - p0[1]) * a,
      p0[2] + (p1[2] - p0[2]) * a
    );
  }

  function slerpQuat(qArr, i0, i1, a) {
    const a0 = qArr[i0];
    const a1 = qArr[i1];
    const q0 = new THREE.Quaternion(a0[1], a0[2], a0[3], a0[0]).normalize();
    const q1 = new THREE.Quaternion(a1[1], a1[2], a1[3], a1[0]).normalize();
    return q0.slerp(q1, a);
  }

  function setArrow(arrHelper, vec, scaleLen, minShow) {
    const mag = vec.length();
    if (mag < minShow) {
      arrHelper.visible = false;
      return;
    }
    arrHelper.visible = true;
    arrHelper.setDirection(vec.clone().normalize());
    const L = Math.max(0.35, Math.min(2.2, scaleLen));
    arrHelper.setLength(L, Math.min(0.28, L * 0.25), Math.min(0.14, L * 0.13));
  }

  function drawPlot(canvasId, tArr, seriesList, tCur, yMin, yMax, eclipseArr) {
    const c = document.getElementById(canvasId);
    const ctx = c.getContext('2d');
    const W = c.width;
    const H = c.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#070d19';
    ctx.fillRect(0, 0, W, H);

    const padL = 34, padR = 8, padT = 8, padB = 18;
    const pw = W - padL - padR;
    const ph = H - padT - padB;
    const tMax = tArr[tArr.length - 1] || 1;

    if (eclipseArr) {
      ctx.fillStyle = 'rgba(99, 102, 241, 0.22)';
      for (let i = 0; i < tArr.length - 1; i++) {
        if (eclipseArr[i] > 0.5) {
          const x0 = padL + (tArr[i] / tMax) * pw;
          const x1 = padL + (tArr[i + 1] / tMax) * pw;
          ctx.fillRect(x0, padT, Math.max(1, x1 - x0), ph);
        }
      }
    }

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (let g = 0; g <= 3; g++) {
      const y = padT + (g / 3) * ph;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(W - padR, y);
      ctx.stroke();
    }

    seriesList.forEach(function (ser) {
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      for (let i = 0; i < tArr.length; i++) {
        const x = padL + (tArr[i] / tMax) * pw;
        const v = Math.max(yMin, Math.min(yMax, ser.data[i]));
        const y = padT + (1 - (v - yMin) / Math.max(1e-9, yMax - yMin)) * ph;
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
    });

    const xCur = padL + (tCur / tMax) * pw;
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(xCur, padT);
    ctx.lineTo(xCur, padT + ph);
    ctx.stroke();

    ctx.fillStyle = '#94a3b8';
    ctx.font = '9px sans-serif';
    ctx.fillText(yMax.toFixed(1), 3, padT + 7);
    ctx.fillText(yMin.toFixed(1), 3, padT + ph);
    ctx.fillText('0', padL, H - 4);
    ctx.fillText((tMax > 100 ? (tMax / 60).toFixed(0) + 'm' : tMax.toFixed(0)), W - 26, H - 4);
  }

  let lastFrameMs = performance.now();
  let wheelPhase = [0, 0, 0];

  function updateFrame(nowMs) {
    requestAnimationFrame(updateFrame);
    const dtReal = Math.min(0.05, (nowMs - lastFrameMs) / 1000);
    lastFrameMs = nowMs;

    const dur = getDuration();
    let effSpeed = 2.0;
    if (state.speed === 'auto') {
      if (state.sceneId === 'scene3' && state.submode === 'sphere') {
        effSpeed = 1.6;
      } else if (state.sceneId === 'scene2') {
        const brS = findBracket(DATA.scene2.t_s, state.simTime);
        const wCur = DATA.scene2.w_norm_deg_s[brS[0]];
        if (wCur > 4.0) effSpeed = 2.0;
        else if (wCur > 1.2) effSpeed = 12.0;
        else effSpeed = 120.0;
      } else {
        effSpeed = 2.0;
      }
      document.getElementById('val-speed').textContent = (state.sceneId === 'scene3' && state.submode === 'sphere')
        ? 'Smooth' : ('Auto (' + effSpeed + 'x)');
    } else {
      effSpeed = Number(state.speed);
    }
    if (state.playing) {
      const simStep = (state.sceneId === 'scene3' && state.submode === 'sphere')
        ? dtReal * (state.speed === 'auto' ? 1.5 : Math.min(3.0, effSpeed * 0.25))
        : dtReal * effSpeed;
      state.simTime = (state.simTime + simStep) % Math.max(1e-6, dur);
    }
    scrubber.value = Math.round((state.simTime / Math.max(1e-6, dur)) * 1000);

    const isSphere = (state.sceneId === 'scene3' && state.submode === 'sphere');
    sphereGroup.visible = isSphere;
    const showOrbitEarth = !isSphere && (state.cameraMode === 'orbit' || state.cameraMode === 'chase' || state.sceneId === 'scene2');
    earthGroup.visible = showOrbitEarth;

    const badgeMode = document.getElementById('badge-mode');
    const badgeEc = document.getElementById('badge-eclipse');

    if (isSphere) {
      satA.group.visible = false;
      satB.group.visible = false;
      arrowsA.group.visible = false;
      arrowsB.group.visible = false;
      badgeEc.style.display = 'none';
      badgeMode.className = 'badge mode-2';
      badgeMode.textContent = 'C* = 4/3 JUMP AT GAMMA = 2';

      const br = findBracket(sd.t, state.simTime);
      const bp = lerpVec(sd.b_planar, br[0], br[1], br[2]).normalize();
      const bt = lerpVec(sd.b_tetra, br[0], br[1], br[2]).normalize();
      const bq = lerpVec(sd.b_poly, br[0], br[1], br[2]).normalize();
      const xq = lerpVec(sd.x_poly, br[0], br[1], br[2]);
      const xl = lerpVec(sd.x_locked, br[0], br[1], br[2]);

      dotPlanar.position.copy(bp);
      dotTetra.position.copy(bt);
      dotPoly.position.copy(bq);
      setArrow(vecXPoly, xq, 0.35 + 0.9 * xq.length(), 1e-9);
      setArrow(vecXLock, xl, 0.35 + 0.9 * xl.length(), 1e-9);
      coneMesh.position.set(0, 0, 0);
      coneMesh.lookAt(bp);

      document.getElementById('hud-scene-title').textContent = 'Scene 3: Unit Sphere S^2 Phase Transition';
      document.getElementById('hud-scene-desc').textContent = 'Blue: 90-deg polygon (gamma=1.95, rate=1.30W -> 4/3W). Purple: tetrahedral circle (sqrt(3/2)W). Red cone: gamma=2.50 invariant cone lock.';
      document.getElementById('val-time').textContent = state.simTime.toFixed(2) + ' rad';
      document.getElementById('time-readout').textContent = 's = Wt = ' + state.simTime.toFixed(2);
      document.getElementById('lbl-m1').textContent = '|x| Polygon (g=1.95)';
      document.getElementById('val-m1').textContent = xq.length().toExponential(2);
      document.getElementById('lbl-m2').textContent = '|x| Locked (g=2.50)';
      document.getElementById('val-m2').textContent = xl.length().toExponential(2);
      document.getElementById('lbl-m3').textContent = 'Cone Half-Angle';
      document.getElementById('val-m3').textContent = sd.cone_half_angle_deg.toFixed(1) + ' deg';
      document.getElementById('lbl-m4').textContent = 'Sharp Sup C*';
      document.getElementById('val-m4').textContent = '4/3 = 1.333 W';

      document.getElementById('plot1-title').textContent = 'Log10 ||x(s)|| Decay (Blue=Poly, Purple=Tetra, Red=Locked)';
      const lp = sd.norm_planar.map(function (v) { return Math.log10(Math.max(1e-12, v)); });
      const lt = sd.norm_tetra.map(function (v) { return Math.log10(Math.max(1e-12, v)); });
      const lq = sd.norm_poly.map(function (v) { return Math.log10(Math.max(1e-12, v)); });
      const ll = sd.norm_locked.map(function (v) { return Math.log10(Math.max(1e-12, v)); });
      drawPlot('plot1', sd.t, [
        { data: ll, color: '#ef4444' },
        { data: lp, color: '#f59e0b' },
        { data: lt, color: '#a855f7' },
        { data: lq, color: '#38bdf8' }
      ], state.simTime, -10.5, 0.2, null);

      document.getElementById('plot2-title').textContent = 'Phase Diagram Lambda*(gamma)/W vs gamma';
      drawPlot('plot2', DATA.scene3.phase_gamma, [
        { data: DATA.scene3.phase_planar, color: '#f59e0b' },
        { data: DATA.scene3.phase_constkg, color: '#a855f7' },
        { data: DATA.scene3.phase_star, color: '#38bdf8' }
      ], 1.95, 0, 1.45, null);

      document.getElementById('plot3-title').textContent = 'Linear ||x(s)|| Comparison';
      drawPlot('plot3', sd.t, [
        { data: sd.norm_locked, color: '#ef4444' },
        { data: sd.norm_poly, color: '#38bdf8' }
      ], state.simTime, 0, 1.05, null);

      state.target.set(0, 0, 0);
    } else if (state.sceneId === 'scene1' || state.sceneId === 'scene3') {
      const sc = DATA[state.sceneId];
      const br = findBracket(sc.t_s, state.simTime);
      let leftLaw, rightLaw, leftName, rightName, bLeftArr, bRightArr;
      if (state.sceneId === 'scene1') {
        if (state.submode === 'fixed_vs_ag') {
          leftLaw = sc.original_fixed_field;
          rightLaw = sc.fixed_ag2012;
          leftName = 'Original Fixed B (k=4e5)';
          rightName = 'Fixed Tilted Dipole (AG2012)';
          bLeftArr = sc.b_fixed_eci_uT;
          bRightArr = sc.b_eci_uT;
        } else {
          leftLaw = sc.original_high_gain;
          rightLaw = sc.fixed_ag2012;
          leftName = 'Tilted Dipole k=4e5 (Freezing)';
          rightName = 'Fixed Tilted Dipole (AG2012)';
          bLeftArr = sc.b_eci_uT;
          bRightArr = sc.b_eci_uT;
        }
      } else {
        bLeftArr = sc.b_eci_uT;
        bRightArr = sc.b_eci_uT;
        if (state.submode === 'laws') {
          leftLaw = sc.ag2012;
          rightLaw = sc.question_a;
          leftName = 'AG2012 B-cross';
          rightName = 'Question A Floquet (M=J)';
        } else {
          leftLaw = sc.invernizzi_lovera;
          rightLaw = sc.willis_2024;
          leftName = 'Invernizzi-Lovera 2020';
          rightName = 'Willis 2024 Non-Monotonic';
        }
      }

      satA.group.visible = true;
      satB.group.visible = true;
      arrowsA.group.visible = true;
      arrowsB.group.visible = true;
      badgeEc.style.display = 'none';
      badgeMode.className = 'badge mode-1';
      badgeMode.textContent = 'SIDE-BY-SIDE COMPARE';

      const rEci = lerpVec(sc.r_eci_km, br[0], br[1], br[2]).multiplyScalar(KM_TO_SCENE);
      const qA = slerpQuat(leftLaw.q, br[0], br[1], br[2]);
      const qB = slerpQuat(rightLaw.q, br[0], br[1], br[2]);
      const bA = lerpVec(bLeftArr, br[0], br[1], br[2]);
      const bB = lerpVec(bRightArr, br[0], br[1], br[2]);
      const mA = lerpVec(leftLaw.m_eci, br[0], br[1], br[2]);
      const mB = lerpVec(rightLaw.m_eci, br[0], br[1], br[2]);
      const tA = lerpVec(leftLaw.tau_eci, br[0], br[1], br[2]);
      const tB = lerpVec(rightLaw.tau_eci, br[0], br[1], br[2]);
      const hA = lerpVec(leftLaw.H_eci, br[0], br[1], br[2]);
      const hB = lerpVec(rightLaw.H_eci, br[0], br[1], br[2]);

      const scaleSat = showOrbitEarth ? 0.55 : 1.0;
      satA.group.scale.setScalar(scaleSat);
      satB.group.scale.setScalar(scaleSat);
      arrowsA.group.scale.setScalar(scaleSat);
      arrowsB.group.scale.setScalar(scaleSat);

      if (showOrbitEarth) {
        const off = new THREE.Vector3(0, 0, 0.9);
        satA.group.position.copy(rEci).sub(off);
        satB.group.position.copy(rEci).add(off);
        state.target.copy(state.cameraMode === 'orbit' ? new THREE.Vector3(0, 0, 0) : rEci);
      } else {
        satA.group.position.set(-1.55, 0, 0);
        satB.group.position.set(1.55, 0, 0);
        state.target.set(0, 0, 0);
      }
      satA.group.quaternion.copy(qA);
      satB.group.quaternion.copy(qB);
      arrowsA.group.position.copy(satA.group.position);
      arrowsB.group.position.copy(satB.group.position);

      setArrow(arrowsA.B, bA, 1.5, 1e-6);
      setArrow(arrowsA.m, mA, 0.5 + 4.5 * mA.length(), 1e-4);
      setArrow(arrowsA.tau, tA, 0.5 + 1.5e5 * tA.length(), 1e-8);
      setArrow(arrowsA.H, hA, 0.4 + 1200 * hA.length(), 1e-6);
      arrowsA.Sun.visible = false;

      setArrow(arrowsB.B, bB, 1.5, 1e-6);
      setArrow(arrowsB.m, mB, 0.5 + 4.5 * mB.length(), 1e-4);
      setArrow(arrowsB.tau, tB, 0.5 + 1.5e5 * tB.length(), 1e-8);
      setArrow(arrowsB.H, hB, 0.4 + 1200 * hB.length(), 1e-6);
      arrowsB.Sun.visible = false;

      const wA = leftLaw.w_norm_deg_s[br[0]];
      const wB = rightLaw.w_norm_deg_s[br[0]];
      document.getElementById('hud-scene-title').textContent = 'Left (Amber): ' + leftName + '  |  Right (Green): ' + rightName;
      document.getElementById('hud-scene-desc').textContent = 'Identical start w0=[0.5,-0.5,0.2] rad/s (42.1 deg/s). Watch green angular momentum vector H align with cyan B in the broken law.';
      document.getElementById('val-time').textContent = (state.simTime / 60).toFixed(1) + ' min';
      document.getElementById('time-readout').textContent = 't = ' + state.simTime.toFixed(0) + ' s (' + (state.simTime / 60).toFixed(1) + ' min)';
      document.getElementById('lbl-m1').textContent = 'Left |w|';
      document.getElementById('val-m1').textContent = wA.toFixed(2) + ' deg/s';
      document.getElementById('lbl-m2').textContent = 'Right |w|';
      document.getElementById('val-m2').textContent = wB.toFixed(2) + ' deg/s';
      document.getElementById('lbl-m3').textContent = 'Field |B|';
      document.getElementById('val-m3').textContent = bB.length().toFixed(1) + ' uT';
      document.getElementById('lbl-m4').textContent = 'Right |m|';
      document.getElementById('val-m4').textContent = mB.length().toFixed(3) + ' A m^2';

      document.getElementById('plot1-title').textContent = 'Angular Rate |w| (Amber=Left, Green=Right)';
      drawPlot('plot1', sc.t_s, [
        { data: leftLaw.w_norm_deg_s, color: '#f59e0b' },
        { data: rightLaw.w_norm_deg_s, color: '#22c55e' }
      ], state.simTime, 0, 45, null);

      const alignA = leftLaw.H_eci.map(function (h, idx) {
        const hv = new THREE.Vector3(h[0], h[1], h[2]);
        const bv = new THREE.Vector3(bLeftArr[idx][0], bLeftArr[idx][1], bLeftArr[idx][2]);
        const d = hv.length() * bv.length();
        return d > 1e-12 ? Math.abs(hv.dot(bv)) / d : 0;
      });
      const alignB = rightLaw.H_eci.map(function (h, idx) {
        const hv = new THREE.Vector3(h[0], h[1], h[2]);
        const bv = new THREE.Vector3(bRightArr[idx][0], bRightArr[idx][1], bRightArr[idx][2]);
        const d = hv.length() * bv.length();
        return d > 1e-12 ? Math.abs(hv.dot(bv)) / d : 0;
      });
      document.getElementById('plot2-title').textContent = 'Spin-Field Alignment |cos(H, B)|';
      drawPlot('plot2', sc.t_s, [
        { data: alignA, color: '#f59e0b' },
        { data: alignB, color: '#22c55e' }
      ], state.simTime, 0, 1.05, null);

      const mNormA = leftLaw.m_eci.map(function (v) { return Math.hypot(v[0], v[1], v[2]); });
      const mNormB = rightLaw.m_eci.map(function (v) { return Math.hypot(v[0], v[1], v[2]); });
      document.getElementById('plot3-title').textContent = 'Magnetorquer Dipole |m| (A m^2)';
      drawPlot('plot3', sc.t_s, [
        { data: mNormA, color: '#f59e0b' },
        { data: mNormB, color: '#22c55e' }
      ], state.simTime, 0, 0.36, null);
    } else {
      const sc = DATA.scene2;
      const br = findBracket(sc.t_s, state.simTime);
      satA.group.visible = false;
      arrowsA.group.visible = false;
      satB.group.visible = true;
      arrowsB.group.visible = true;

      const rEci = lerpVec(sc.r_eci_km, br[0], br[1], br[2]).multiplyScalar(KM_TO_SCENE);
      const sunVec = lerpVec(sc.sun_eci, br[0], br[1], br[2]).normalize();
      sunUniform.value.copy(sunVec);
      sunLight.position.copy(sunVec).multiplyScalar(120);

      shadowCylinder.position.copy(sunVec).multiplyScalar(-EARTH_R * 1.75);
      shadowCylinder.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), sunVec.clone().negate());

      const qTrue = slerpQuat(sc.q, br[0], br[1], br[2]);
      const bVec = lerpVec(sc.b_eci_uT, br[0], br[1], br[2]);
      const mVec = lerpVec(sc.m_eci, br[0], br[1], br[2]);
      const tVec = lerpVec(sc.tau_eci, br[0], br[1], br[2]);
      const hVec = lerpVec(sc.H_eci, br[0], br[1], br[2]);

      const scaleSat = showOrbitEarth ? 0.58 : 1.0;
      satB.group.scale.setScalar(scaleSat);
      arrowsB.group.scale.setScalar(scaleSat);
      if (showOrbitEarth) {
        satB.group.position.copy(rEci);
        state.target.copy(state.cameraMode === 'orbit' ? new THREE.Vector3(0, 0, 0) : rEci);
      } else {
        satB.group.position.set(0, 0, 0);
        state.target.set(0, 0, 0);
      }
      satB.group.quaternion.copy(qTrue);
      arrowsB.group.position.copy(satB.group.position);

      const omRpm = sc.om_wheel_rpm[br[0]];
      for (let wi = 0; wi < 3; wi++) {
        wheelPhase[wi] += dtReal * (omRpm[wi] / 1200) * 6.0;
        satB.wheels[wi].children[0].rotation.y = wheelPhase[wi];
        satB.wheels[wi].children[1].rotation.y = wheelPhase[wi];
      }
      const mGlow = Math.min(1, mVec.length() / 0.25);
      satB.coils.forEach(function (cMesh) {
        cMesh.material.emissive.setRGB(mGlow * 0.7, mGlow * 0.28, 0);
      });

      setArrow(arrowsB.B, bVec, 1.5, 1e-6);
      setArrow(arrowsB.m, mVec, 0.45 + 4.5 * mVec.length(), 1e-4);
      setArrow(arrowsB.tau, tVec, 0.45 + 1.5e5 * tVec.length(), 1e-8);
      setArrow(arrowsB.H, hVec, 0.45 + 900 * hVec.length(), 1e-6);
      setArrow(arrowsB.Sun, sunVec, 1.8, 0.1);

      const modeVal = Math.round(sc.mode[br[0]]);
      const modeNames = { 1: 'MODE 1: DETUMBLE', 2: 'MODE 2: NADIR POINTING', 3: 'MODE 3: WHEEL DESATURATION' };
      badgeMode.className = 'badge mode-' + modeVal;
      badgeMode.textContent = modeNames[modeVal] || ('MODE ' + modeVal);
      const inEc = sc.in_eclipse[br[0]] > 0.5;
      badgeEc.style.display = inEc ? 'inline-block' : 'none';
      badgeEc.className = 'badge eclipse';
      badgeEc.textContent = 'IN EARTH ECLIPSE';

      const maxRpm = Math.max(Math.abs(omRpm[0]), Math.abs(omRpm[1]), Math.abs(omRpm[2]));
      document.getElementById('hud-scene-title').textContent = sc.title;
      document.getElementById('hud-scene-desc').textContent = 'IGRF-13 + J2 + GG/Drag/SRP/Dipole + MEKF + Stateflow. Green payload aperture points to Earth nadir in Modes 2 & 3.';
      document.getElementById('val-time').textContent = (state.simTime / 60).toFixed(1) + ' min';
      document.getElementById('time-readout').textContent = 't = ' + state.simTime.toFixed(0) + ' s (' + (state.simTime / 60).toFixed(1) + ' min)';
      document.getElementById('lbl-m1').textContent = 'Body Rate |w|';
      document.getElementById('val-m1').textContent = sc.w_norm_deg_s[br[0]].toFixed(3) + ' deg/s';
      document.getElementById('lbl-m2').textContent = 'Est Nadir Error';
      document.getElementById('val-m2').textContent = sc.err_est_deg[br[0]].toFixed(3) + ' deg';
      document.getElementById('lbl-m3').textContent = 'IGRF |B|';
      document.getElementById('val-m3').textContent = bVec.length().toFixed(1) + ' uT';
      document.getElementById('lbl-m4').textContent = 'Max Wheel RPM';
      document.getElementById('val-m4').textContent = maxRpm.toFixed(0) + ' RPM';

      document.getElementById('plot1-title').textContent = 'Body Angular Rate |w| (deg/s, Shaded = Eclipse)';
      drawPlot('plot1', sc.t_s, [{ data: sc.w_norm_deg_s, color: '#38bdf8' }], state.simTime, 0, 26, sc.in_eclipse);

      document.getElementById('plot2-title').textContent = 'Estimated (Green) vs True (Amber) Nadir Error (deg)';
      drawPlot('plot2', sc.t_s, [
        { data: sc.err_true_deg, color: '#f59e0b' },
        { data: sc.err_est_deg, color: '#22c55e' }
      ], state.simTime, 0, 30, sc.in_eclipse);

      const wx = sc.om_wheel_rpm.map(function (r) { return Math.abs(r[0]); });
      const wy = sc.om_wheel_rpm.map(function (r) { return Math.abs(r[1]); });
      const wz = sc.om_wheel_rpm.map(function (r) { return Math.abs(r[2]); });
      document.getElementById('plot3-title').textContent = 'Reaction Wheel Speeds |RPM| (Desat Unloading)';
      drawPlot('plot3', sc.t_s, [
        { data: wx, color: '#ef4444' },
        { data: wy, color: '#22c55e' },
        { data: wz, color: '#38bdf8' }
      ], state.simTime, 0, 7200, sc.in_eclipse);
    }

    const cx = state.target.x + state.dist * Math.cos(state.pitch) * Math.cos(state.yaw);
    const cy = state.target.y + state.dist * Math.cos(state.pitch) * Math.sin(state.yaw);
    const cz = state.target.z + state.dist * Math.sin(state.pitch);
    camera.position.set(cx, cy, cz);
    camera.up.set(0, 0, 1);
    camera.lookAt(state.target);
    renderer.render(scene, camera);
  }

  window.addEventListener('resize', function () {
    camera.aspect = container.clientWidth / container.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(container.clientWidth, container.clientHeight);
  });

  populateSubmodes();
  requestAnimationFrame(updateFrame);
})();
