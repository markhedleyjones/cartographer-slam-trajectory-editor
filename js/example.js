// Seven overlapping scans of an imaginary corridor. Only the initial global
// poses are distorted; adjacent scans agree on their shared observations.
function corridorExample() {
  const submaps = [], constraints = [];
  const spacing = 6;
  const offsets = [0, 0.25, 0.85, 1.8, 3.2, 5.1, 7.5];
  const angles = [0, 0.06, 0.13, 0.21, 0.3, 0.37, 0.46];
  for (let i = 0; i < offsets.length; i++) {
    const cells = [];
    function wall(x, y, dx, dy) {
      const steps = Math.ceil(Math.hypot(dx, dy) * 50);
      for (let k = 0; k <= steps; k++) {
        cells.push(x + dx * k / steps, y + dy * k / steps);
      }
    }
    // Walls extend beyond each room so drift shows up as doubled lines.
    for (const sign of [-1, 1]) {
      const end = sign * 6.5;
      wall(i ? -4 : -3, end, i && i < 6 ? 8 : 7, 0);
      wall(i ? -4 : -3, sign * 1.5, i ? 3.4 : 2.4, 0);
      wall(0.6, sign * 1.5, i < 6 ? 3.4 : 2.4, 0);
      wall(-3, end, 0, -sign * 5);
      wall(3, end, 0, -sign * 5);
      if ((i + sign) % 3) {
        wall(-2, sign * 4, 2.4, 0);
        wall(-2, sign * 5, 2.4, 0);
        wall(-2, sign * 4, 0, sign);
        wall(0.4, sign * 4, 0, sign);
      } else {
        wall(1.8, sign * 3, 0, sign * 3.5);
        wall(1.8, sign * 3, 1.2, 0);
      }
    }
    if (i === 0 || i === 6) wall(i ? 3 : -3, -1.5, 0, 3);
    submaps.push({ index: i, x: i * spacing, y: offsets[i], yaw: angles[i], local: new Float32Array(cells) });
    if (!i) continue;
    // Observations along the shared boundary link successive submaps.
    for (let k = -4; k <= 4; k++) {
      for (const si of [i - 1, i]) {
        constraints.push({ si, ni: 9 * i + k, tw: 1,
          rel: { x: (si === i ? -1 : 1) * spacing / 2, y: k / 4, yaw: 0 } });
      }
    }
  }
  return { example: true, submaps, poseGraph: { submaps, constraints } };
}
