/* Life-size map placement: the robot stands where you stood at recenter, its forward is
   your forward at recenter, and the map's floor (map z = floorZ) is your real floor.

   Map frame (ROS): x forward, y left, z up. WebXR reference space: x right, y up, -z forward.
   Head heading h: 0 = looking along -z, positive = turned left (same sense as M3.rotY). */

const MapMath = {
  // Heading of a frame's x axis about map z (works for the upside-down lidar frame too).
  yawOfQuat([x, y, z, w]) {
    return Math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z));
  },

  // Heading of an XR orientation {x,y,z,w}: where its -z points, about +y.
  headingOf(q) {
    const { x, y, z, w } = q;
    const fx = -2 * (x * z + w * y), fz = -(1 - 2 * (x * x + y * y));
    return Math.atan2(-fx, -fz);
  },

  /* Column-major mat4: map point -> reference space.
     robot = { p: [x,y,z], q: [x,y,z,w] } in the map frame; anchor = { x, z, h } in the
     reference space; yOffset = reference-space height of the map's floor (0 for local-floor). */
  placement(robot, anchor, floorZ, yOffset) {
    const a = MapMath.yawOfQuat(robot.q) - anchor.h;
    const s = Math.sin(a), c = Math.cos(a);
    const [px, py] = robot.p;
    return new Float32Array([
      s, 0, -c, 0,
      -c, 0, -s, 0,
      0, 1, 0, 0,
      -(s * px - c * py) + anchor.x, -floorZ + yOffset, c * px + s * py + anchor.z, 1,
    ]);
  },

  apply(m, [x, y, z]) {
    return [m[0] * x + m[4] * y + m[8] * z + m[12],
            m[1] * x + m[5] * y + m[9] * z + m[13],
            m[2] * x + m[6] * y + m[10] * z + m[14]];
  },
};

if (typeof module !== "undefined") module.exports = { MapMath };
