/* Display only. Millimetres in link_01 for J1 and link_02 for J2–J6.
 * Groove centres come from the URDF meshes. Routing behind the side
 * plates and the drum terminations are approximations, not cable FK.
 */
(() => {
  const { PI, sin, cos, atan2, hypot, sign } = Math;
  const colors = { 1: "#507c0f", 2: "#b45309", 3: "#087f80", 4: "#235cdc", 5: "#923ace", 6: "#bb3267" };
  const steel = 0x586675;
  const lanes = [
    // Shoulder groove Z, side of the small fairlead, destination, elbow Z.
    [-30.25,  1, 5, -30], [-24.25, -1, 4, -24],
    [-18.25,  1, 6, -18], [-12.25, -1, 6, -12],
    [ -6.25,  1, 3,  -6], [ 18.25, -1, 3,  18],
    [ 24.25,  1, 4,  24], [ 30.25, -1, 5,  30],
  ];

  // Positive signed radius puts the cable on the left of the tangent.
  // Opposite signs give the internal common tangent of two sheaves.
  function tangent(a, b) {
    const dx = b.center.x - a.center.x, dy = b.center.y - a.center.y;
    return atan2(dy, dx) - Math.asin((a.r - b.r) / hypot(dx, dy));
  }

  function arc(points, wheel, angle, turn) {
    const count = Math.max(1, Math.ceil(Math.abs(turn) / (PI / 36)));
    for (let i = 0; i <= count; ++i) {
      const t = angle + turn * i / count;
      const p = wheel.center.clone();
      p.x -= wheel.r * sin(t);
      p.y += wheel.r * cos(t);
      if (!points.length || p.distanceToSquared(points.at(-1)) > 1e-8) points.push(p);
    }
  }

  // At deep folds the rope lifts clear of one sheave. Drop that contact
  // and solve the tangent to the next sheave instead of reversing the wrap.
  function route(points, wheels, entry, exit) {
    const directions = () => wheels.slice(1).map((b, i) => tangent(wheels[i], b));
    let angles = directions();
    for (let i = 1; i < wheels.length - 1; ++i) {
      const d = angles[i] - angles[i - 1];
      const turn = atan2(sin(d), cos(d));
      if (turn * wheels[i].r > 0 && Math.abs(turn) < PI / 2) {
        wheels.splice(i, 1);
        angles = directions();
        i = 0;
      }
    }
    angles.unshift(entry);
    angles.push(exit);
    wheels.forEach((w, i) => {
      if (!w.r) {
        points.push(w.center);
        return;
      }
      const d = angles[i + 1] - angles[i];
      let turn = atan2(sin(d), cos(d));
      if (turn * w.r > 0) turn -= sign(w.r) * 2 * PI;
      arc(points, w, angles[i], turn);
    });
  }

  // A small repeating strand pattern. Mipmaps blend it into plain steel
  // at full-arm scale, without tessellating each twisted filament.
  function braid(T) {
    const size = 64, data = new Uint8Array(size * size * 4);
    for (let i = 0; i < size * size; ++i) {
      const phase = (6 * (i % size) - Math.floor(i / size)) * 2 * PI / size;
      const gray = 183 + 61 * sin(phase) - 10 * cos(2 * phase);
      data.set([gray, gray, gray, 255], i * 4);
    }
    const map = new T.DataTexture(data, size, size);
    map.wrapS = map.wrapT = T.RepeatWrapping;
    map.generateMipmaps = true;
    map.minFilter = T.LinearMipmapLinearFilter;
    map.magFilter = T.LinearFilter;
    map.needsUpdate = true;
    return map;
  }

  // Fixed GPU buffers per rope. Only the active rings change with pose.
  function tube(T, material, group, radius) {
    const sides = 10, stride = sides + 1, capacity = 256;
    const geometry = new T.BufferGeometry();
    const attribute = (name, n) => {
      const attr = new T.BufferAttribute(new Float32Array(capacity * stride * n), n);
      geometry.setAttribute(name, attr.setUsage(T.DynamicDrawUsage));
      return attr;
    };
    const pos = attribute("position", 3), normal = attribute("normal", 3), uv = attribute("uv", 2);
    const indices = [];
    for (let i = 0; i < capacity - 1; ++i) {
      for (let j = 0; j < sides; ++j) {
        const k = i * stride + j;
        indices.push(k, k + 1, k + stride, k + 1, k + stride + 1, k + stride);
      }
    }
    geometry.setIndex(indices);
    const mesh = new T.Mesh(geometry, material);
    mesh.frustumCulled = false;
    group.add(mesh);
    const dir = new T.Vector3(), u = new T.Vector3(), v = new T.Vector3(), n = new T.Vector3();
    const circle = Array.from({length: stride}, (_, j) => {
      const a = j * 2 * PI / sides;
      return [cos(a), sin(a)];
    });
    return (points) => {
      if (points.length > capacity) throw new Error("绳路采样超出容量");
      let distance = 0;
      u.set(0, 0, 1);
      for (let i = 0; i < points.length; ++i) {
        const p = points[i], prev = points[i - 1] || p;
        if (!Number.isFinite(p.x + p.y + p.z)) throw new Error("绳路几何无效");
        distance += p.distanceTo(prev);
        dir.subVectors(points[i + 1] || p, prev).normalize();
        v.crossVectors(dir, u).normalize();
        u.crossVectors(v, dir);
        for (let j = 0; j < stride; ++j) {
          const k = i * stride + j, [x, y] = circle[j];
          n.copy(u).multiplyScalar(x).addScaledVector(v, y);
          pos.setXYZ(k, p.x + n.x * radius, p.y + n.y * radius, p.z + n.z * radius);
          normal.setXYZ(k, n.x, n.y, n.z);
          uv.setXY(k, j / sides, distance / 3.5);
        }
      }
      geometry.setDrawRange(0, (points.length - 1) * sides * 6);
      pos.needsUpdate = normal.needsUpdate = uv.needsUpdate = true;
    };
  }

  // Only J1 is shown inside the cabinet. Its eyes belong to the stationary post
  // (base_link), while the split drum is carried by the rotating link_01.
  function yawCables(T, cabin, material) {
    const radius = 1.35, post = 18.5 + radius, drum = 15 + radius;
    const pitch = 3.1 / (2 * PI); // axial travel per radian of winding
    // Fixed sampling keeps the two helices within one tube's 256 rings.
    const postSteps = 96, drumSteps = 144;
    const lines = [-1, 1].map(side => ({side, draw: tube(T, material, cabin, radius)}));
    let previous;
    return (yaw) => {
      if (yaw === previous) return;
      // Both holes in base_link.STL are at the same azimuth, 75/103 mm
      // above the base. Express them in the turning housing's coordinates.
      const eye = 114.55 * PI / 180 - yaw;
      for (const {side, draw} of lines) {
        const z = (side > 0 ? 103 : 75) - 353.5;
        const points = [];
        const onPost = (r, a) => points.push(new T.Vector3(
          r * cos(eye + side * a), r * sin(eye + side * a), z + side * pitch * a,
        ));
        onPost(16, 0);
        onPost(18.5, 0);
        onPost(post - .4, .02);
        // Opposite wraps leave the post at ±Y. Keep the full turn across
        // the angle seam so the cable cannot jump between sides.
        const wrap = side * ((side > 0 ? 2.5 : -.5) * PI - eye);
        for (let i = 0; i <= postSteps; ++i) onPost(post, .08 + (wrap - .08) * i / postSteps);

        // Straight free span to the upper (+Y) or lower (-Y) tangent of
        // the Y-axis drum. Initial turns and pitch are visual estimates.
        const wind = (side > 0 ? 1.6 : 1.75) * 2 * PI - side * yaw * post / drum;
        const edge = side > 0 ? 25 : 26;
        const onDrum = (a, y) => points.push(new T.Vector3(
          -50 - drum * sin(a), side * y, -266 + side * drum * cos(a),
        ));
        for (let i = 0; i <= drumSteps; ++i) {
          const a = wind * i / drumSteps;
          onDrum(a, edge - radius - pitch * (wind - a));
        }
        onDrum(wind + .14, edge + 1.5);
        draw(points);
      }
      previous = yaw;
    };
  }

  function create(T, model, preview = false) {
    const vec = (x, y, z) => new T.Vector3(x, y, z);
    const wheel = (center, r) => ({center, r});
    const layer = new T.Group(), cabin = new T.Group(), group = new T.Group();
    layer.name = "Cables";
    cabin.name = "J1 cables";
    group.name = "External cables";
    layer.add(cabin, group);
    cabin.matrixAutoUpdate = group.matrixAutoUpdate = false;
    const map = preview ? null : braid(T);
    const material = (color, metalness, roughness, texture = null) =>
      new T.MeshStandardMaterial(preview
        ? {color: 0x08aa98, transparent: true, opacity: 0.34, depthWrite: false}
        : {color, metalness, roughness, map: texture});
    const ropes = Object.fromEntries(Object.keys(colors).map(axis =>
      [axis, material(steel, 0.34, 0.43, map)]));
    const drawYaw = yawCables(T, cabin, ropes[1]);
    const gold = material(0xc18a40, 0.45, 0.43);
    const silver = material(0x93a4b9, 0.2, 0.56);
    const pin = material(0x63707d, 0.35, 0.42);
    const wire = (axis, radius) => tube(T, ropes[axis], group, radius);
    const mesh = (parent, geometry, mat, x, y, z) => {
      const m = new T.Mesh(geometry, mat);
      m.position.set(x, y, z);
      parent.add(m);
      return m;
    };

    // The shoulder mesh has an exposed axle in the central gap. Fill the
    // gap with the visible winding surface between the two banks of guides.
    function drum(z, radius, length) {
      const g = new T.CylinderGeometry(radius, radius, length, 64);
      mesh(group, g, silver, 0, 0, z).rotation.x = PI / 2;
    }
    drum(6, 27.3, 17);
    for (const z of [-2.4, 14.4]) drum(z, 29, 1);

    // Pivoting brass forks. Local X points back from the pin to the guide.
    const eye = new T.BoxGeometry(14, 1.5, 6);
    const socket = new T.BoxGeometry(6, 6.5, 6);
    const pivot = new T.CylinderGeometry(1.65, 1.65, 8, 12);
    function fork() {
      const part = new T.Group();
      group.add(part);
      for (const side of [-1, 1]) mesh(part, eye, gold, 5, side * 2.5, 0);
      mesh(part, socket, gold, 15, 0, 0);
      mesh(part, pivot, pin, 0, 0, 0);
      return part;
    }
    const shoulder = [-1, 1].map((side) => ({side, draw: wire(2, 1.45)}));
    const paths = lanes.map(([slot, side, axis, lane]) => ({
      slot, side, axis, lane, draw: wire(axis, axis === 6 ? 1.1 : 1.35),
      connector: axis === 4 || axis === 5 ? fork() : null,
    }));
    const zAxis = vec(0, 0, 1);
    const inverse = new T.Matrix4();
    const scale = vec(.001, .001, .001);
    function frame(name) {
      const m = new T.Matrix4().multiplyMatrices(inverse, model.links[name].matrixWorld);
      m.elements[12] *= 1000;
      m.elements[13] *= 1000;
      m.elements[14] *= 1000;
      return (x, y, z) => vec(x, y, z).applyMatrix4(m);
    }

    function update() {
      cabin.matrix.copy(model.links.link_01.matrixWorld).scale(scale);
      cabin.matrixWorldNeedsUpdate = true;
      drawYaw(model.joints.joint_01.jointValue[0]);
      const upper = model.links.link_02.matrixWorld;
      group.matrix.copy(upper).scale(scale);
      group.matrixWorldNeedsUpdate = true;
      inverse.copy(upper).invert();
      const elbow = frame("link_03"), forearm = frame("link_04"), wrist = frame("link_08");
      const forward = forearm(1, 0, 0).sub(forearm(0, 0, 0));
      const bend = atan2(forward.y, forward.x);
      const baseAngle = -model.joints.joint_02.jointValue[0];
      const base = (x, y, z) => vec(x, y, z).applyAxisAngle(zAxis, baseAngle);

      // Stop at the upper face of the deck, 60 mm below J2.
      for (const {side, draw} of shoulder) {
        const z = 6 + side * 6;
        const points = [base(-60, side * 28.75, z)];
        arc(points, wheel(vec(0, 0, z), side * 28.75), baseAngle, -side * PI * .76 - baseAngle);
        points.push(vec(26 * sin(.79 * PI), side * 26 * cos(.79 * PI), z));
        draw(points);
      }

      for (const {slot, side, axis, lane, draw, connector} of paths) {
        const points = [base(-60, side * 24.75, slot)];
        const wheels = [
          wheel(base(-39.5, side * 13, slot), side * 11.75),
          wheel(vec(0, 0, slot), -side * 28.55),
        ];
        if (axis === 3) {
          // The two extra lower sheaves feed the upper drive drum directly.
          // The upper sheave bank leaves these two lanes clear.
          const drumZ = lane < 0 ? -5.75 : 17.75;
          wheels.push(wheel(vec(246.5, 0, lane), -side * 11.75));
          wheels.push(wheel(elbow(0, 0, lane), side * 28.5));
          wheels.push(wheel(forearm(0, .1, drumZ), side * 23.25));
          route(points, wheels, baseAngle, bend - side * PI);
          points.push(forearm(-2, .1 - side * 20.5, drumZ));
        } else {
          wheels.push(wheel(elbow(0, 0, lane), -side * 28.5));
          wheels.push(wheel(forearm(0, 0, lane), side * 28.5));
          if (axis === 6) {
            // Turn from the transverse idlers onto the stepped drive shaft.
            const r = lane === -18 ? 17.5 : 12.5;
            wheels.push(wheel(forearm(81.5, 0, -r), side * r));
            route(points, wheels, baseAngle, bend - side * PI / 2);
            for (let i = 1; i <= 42; ++i) {
              const a = i * PI / 36;
              points.push(forearm(81.5 + r, -side * r * sin(a), -r * cos(a)));
            }
          } else {
            const y = side * 24, z = sign(lane) * 24;
            wheels.push(wheel(forearm(226.5, y, z), 0));
            route(points, wheels, baseAngle, bend);
            const guide = forearm(246, y, z);
            // The plate is rotated 45° in its own frame. The four pins
            // belong to link_08, upstream of the spinning J6 tool flange.
            const a = (y - z) / Math.SQRT2, b = -(y + z) / Math.SQRT2;
            const anchor = wrist(a, 0, b);
            const xDir = guide.clone().sub(anchor).normalize();
            const yDir = wrist(a - b, 0, b + a).sub(anchor).normalize();
            const zDir = new T.Vector3().crossVectors(xDir, yDir).normalize();
            yDir.crossVectors(zDir, xDir);
            connector.position.copy(anchor);
            connector.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(xDir, yDir, zDir));
            points.push(guide, anchor.clone().addScaledVector(xDir, 16));
          }
        }
        draw(points);
      }
    }
    return {
      group: layer, update,
      setMode(mode) {
        layer.visible = mode !== "off";
        if (preview) return;
        for (const [axis, m] of Object.entries(ropes)) {
          m.color.set(mode === "axis" ? colors[axis] : steel);
          m.metalness = mode === "axis" ? 0.08 : 0.34;
        }
      },
    };
  }

  window.PiArmCables = {create, colors};
})();
