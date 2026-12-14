// The Overview's map: what sandro_perception knows, seen from above. The floor the
// camera has seen and the obstacles on it (/local_map), where the robot is and the
// path it drove (/odom), and how far it can drive straight on (/clear_ahead).
//
// Three views. "robot": the robot stays put, heading up, and the floor moves under
// it: what is ahead, for driving. "path": the odometry's frame stays put (its x up,
// y left) and the robot moves through it, zoomed to the whole path: where it has
// been, and how the odometry drifts. "world": the map that stays (/map, in the map
// frame, its x up and y left), fitted to the panel, with the robot where the
// perception node finds it among the walls; the path and the local map are laid
// over it through the node's correction, p_map = R(yaw) * p_odom + (x, y).
// The world view also shows the path to drive (sandro_gui/pathdrive.py) and the line
// a finger is drawing for the next one; toMap() turns a point of the screen into the
// map's metres for whoever draws (pathdraw.js).

const COLOURS = {
  well: "#0f1113", grid: "#1c2025", gridStrong: "#272c33", text: "#8b939c", dim: "#5d656e",
  free: [70, 177, 123, 70], obstacle: [224, 87, 79, 255], drop: [154, 107, 214, 255],
  // The world map, quieter: what the camera sees now is laid over it in the colours above.
  floor: [111, 163, 209, 34], wall: [205, 211, 217, 255],
  ok: "#46b17b", warn: "#d9a23a", error: "#e0574f", info: "#6fa3d1", bright: "#eef1f3",
  route: "#ff6fb5", routeDone: "rgba(255, 111, 181, 0.3)",
};
const BODY = { ahead: 0.09, behind: -0.09, half: 0.11 };      // the torso box, about base_link
const WHEEL = { radius: 0.067, width: 0.034 };

// The world map's pose and correction as the perception node's diagnostics tell them
// twice a second (sandro_gui/worldmap.py's pose()); null from a node that keeps no map.
export function worldPose(values) {
  if (!values || values.map_odom_x_m === undefined || values.map_x_m === undefined) return null;
  return {
    pose: { x: values.map_x_m, y: values.map_y_m, yaw_deg: values.map_yaw_deg, sigma_m: values.map_sigma_m ?? null,
      sigma_deg: values.map_sigma_deg ?? null, localized: values.map_localized !== 0 },
    correction: { x: values.map_odom_x_m, y: values.map_odom_y_m, yaw_deg: values.map_odom_yaw_deg } };
}

export class MapView {
  // geometry: info.perception of the panel (half_track_m, corridor_margin_m, clear_max_m,
  // camera_ahead_m, camera_fov_deg, blind_m).
  constructor(canvas, geometry = {}) {
    this.canvas = canvas;
    this.g = { half_track_m: 0.152, corridor_margin_m: 0.08, clear_max_m: 2.0, camera_ahead_m: 0.114,
      camera_fov_deg: 87, blind_m: 0.35, ...geometry };
    this.mode = "robot";
    this.map = null;          // /api/map's answer
    this.odom = null;         // {x, y, yaw}
    this.clear = null;        // m
    this.trail = [];          // [[x, y], ...] in the odometry's frame
    this.fan = null;          // [[rad to the left, m free], ...] (/clear_fan)
    this.steer = null;        // rad: the heading the drive assist steers to
    this.stop = null;         // m: where the drive assist holds the robot, when it is on
    this.avoid = null;        // m: from where it steers, in avoid mode
    this.cliffStop = null;    // m: where the cliff guard holds the robot, when it is on
    this.drop = null;         // m: the nearest edge of a drop in the track
    this.target = null;       // [range m, bearing rad]: the thing to follow
    this.following = false;   // the follow buttons are held
    this.followDistance = null;
    this.world = null;        // /api/worldmap's answer: {map, pose, correction}
    this.route = null;        // the path to drive: {points, done_m, target} in the map frame
    this.stroke = null;       // the line being drawn, [[x, y], ...] in the map frame
    this.frozen = null;       // the world view kept as it is while a finger draws on it
    this.near = null;         // m: the world view shows this much around the robot, not the whole map
    this.cells = { canvas: document.createElement("canvas"), of: null };
    this.worldCells = { canvas: document.createElement("canvas"), of: null };
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  set(values) {
    Object.assign(this, values);
    this.draw();
  }

  // A map's cells as a small image, a pixel per cell, y up. Made once per map: the
  // world map says which it is with its revision.
  image(map, held, free = COLOURS.free, obstacle = COLOURS.obstacle) {
    if (!map || !map.cells || map.cells.length !== map.width * map.height) return null;
    const key = map.revision ?? map;
    if (held.of === key) return held.canvas;
    held.canvas.width = map.width;
    held.canvas.height = map.height;
    const ctx = held.canvas.getContext("2d");
    const pixels = ctx.createImageData(map.width, map.height);
    for (let iy = 0; iy < map.height; iy++) {
      for (let ix = 0; ix < map.width; ix++) {
        const c = map.cells[iy * map.width + ix];
        if (c === " ") continue;
        pixels.data.set(c === "#" ? obstacle : c === "v" ? COLOURS.drop : free,
          4 * ((map.height - 1 - iy) * map.width + ix));
      }
    }
    ctx.putImageData(pixels, 0, 0);
    held.of = key;
    return held.canvas;
  }

  // The image of a map on the screen, in the frame `at` draws.
  paint(ctx, v, at, map, image) {
    const s = v.scale * map.resolution, cos = Math.cos(v.yaw), sin = Math.sin(v.yaw);
    const [e, f] = at(map.origin[0], map.origin[1] + map.height * map.resolution);
    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.transform(s * sin, -s * cos, s * cos, s * sin, e, f);
    ctx.drawImage(image, 0, 0);
    ctx.restore();
  }

  // The view: which point of the odometry's frame (of the map frame, for the world) is
  // at the centre, which way is up, and how many pixels a metre is.
  view(w, h) {
    if (this.mode === "world") {
      if (this.frozen) return this.frozen;
      if (this.near && this.world?.pose) {
        // Around the robot, for a finger on a phone: a whole home is a few pixels a metre.
        const c = this.world.correction, turn = c ? (c.yaw_deg * Math.PI) / 180 : 0;
        const at = this.odom && c ? { x: c.x + Math.cos(turn) * this.odom.x - Math.sin(turn) * this.odom.y,
          y: c.y + Math.sin(turn) * this.odom.x + Math.cos(turn) * this.odom.y } : this.world.pose;
        return { x: at.x, y: at.y, yaw: 0, scale: Math.min(w, h) / this.near };
      }
      // The whole map, and the robot when it stands outside what is mapped.
      const { map, pose } = this.world || {};
      const p = pose || { x: 0, y: 0 };
      let [x0, x1, y0, y1] = [p.x - 0.5, p.x + 0.5, p.y - 0.5, p.y + 0.5];
      if (map) {
        const [ox, oy] = map.origin, r = map.resolution;
        x0 = Math.min(x0, ox); x1 = Math.max(x1, ox + map.width * r);
        y0 = Math.min(y0, oy); y1 = Math.max(y1, oy + map.height * r);
      }
      const spanX = Math.max(x1 - x0 + 0.4, 3), spanY = Math.max(y1 - y0 + 0.4, 3);
      return { x: 0.5 * (x0 + x1), y: 0.5 * (y0 + y1), yaw: 0, scale: Math.min(h / spanX, w / spanY) };
    }
    const pose = this.odom || { x: 0, y: 0, yaw: 0 };
    if (this.mode === "robot") {
      const ahead = 0.55;
      return { x: pose.x + ahead * Math.cos(pose.yaw), y: pose.y + ahead * Math.sin(pose.yaw), yaw: pose.yaw,
        scale: Math.min(w / 3.0, h / 3.0) };
    }
    let [x0, x1, y0, y1] = [pose.x - 1.5, pose.x + 1.5, pose.y - 1.5, pose.y + 1.5];
    for (const [x, y] of this.trail) {
      x0 = Math.min(x0, x - 0.5); x1 = Math.max(x1, x + 0.5);
      y0 = Math.min(y0, y - 0.5); y1 = Math.max(y1, y + 0.5);
    }
    if (this.map) {
      const [ox, oy] = this.map.origin, r = this.map.resolution;
      x0 = Math.min(x0, ox - 0.2); x1 = Math.max(x1, ox + this.map.width * r + 0.2);
      y0 = Math.min(y0, oy - 0.2); y1 = Math.max(y1, oy + this.map.height * r + 0.2);
    }
    // x is up the screen and y to the left: x spans the height, y the width.
    return { x: 0.5 * (x0 + x1), y: 0.5 * (y0 + y1), yaw: 0, scale: Math.min(h / (x1 - x0), w / (y1 - y0)) };
  }

  // While a line is drawn the world view stays as it is: a map that grows under the
  // finger must not move what is already drawn.
  freeze(on) {
    this.frozen = null;
    if (on) this.frozen = this.view(this.canvas.clientWidth, this.canvas.clientHeight);
  }

  // A point of the canvas (CSS pixels from its corner) in the map frame's metres: the
  // inverse of draw()'s `at` for the world view, which is never turned.
  toMap(px, py) {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    const v = this.view(w, h);
    return [v.x + (h / 2 - py) / v.scale, v.y + (w / 2 - px) / v.scale];
  }

  draw() {
    const canvas = this.canvas;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = COLOURS.well;
    ctx.fillRect(0, 0, w, h);
    let v = this.view(w, h);
    // A point of the view's frame on the screen: ahead is up, left is left.
    const pens = (v) => {
      const cos = Math.cos(v.yaw), sin = Math.sin(v.yaw);
      const at = (x, y) => {
        const dx = x - v.x, dy = y - v.y;
        return [w / 2 - v.scale * (-dx * sin + dy * cos), h / 2 - v.scale * (dx * cos + dy * sin)];
      };
      const line = (points, close = false) => {
        ctx.beginPath();
        points.forEach(([x, y], i) => { const p = at(x, y); i ? ctx.lineTo(...p) : ctx.moveTo(...p); });
        if (close) ctx.closePath();
      };
      return { at, line };
    };
    let { at, line } = pens(v);

    this.grid(ctx, v, w, h, line);
    const world = { at, line };       // the map frame's pens, for the path to drive
    if (this.mode === "world") {
      const { map, pose, correction } = this.world || {};
      const walls = this.image(map, this.worldCells, COLOURS.floor, COLOURS.wall);
      if (walls) this.paint(ctx, v, at, map, walls);
      if (!correction) {
        // Nothing says how the odometry's frame lies in the map: only the robot, if the node places it.
        this.routes(ctx, world);
        if (pose) this.marker(ctx, v, at, pose.x, pose.y, (pose.yaw_deg * Math.PI) / 180);
        this.furniture(ctx, v, w, h);
        return;
      }
      // The same screen as a view of the odometry's frame, which lies turned and
      // shifted in the map: the path, the local map and the robot are drawn in it.
      const turn = (correction.yaw_deg * Math.PI) / 180, dx = v.x - correction.x, dy = v.y - correction.y;
      v = { x: Math.cos(turn) * dx + Math.sin(turn) * dy, y: -Math.sin(turn) * dx + Math.cos(turn) * dy,
        yaw: v.yaw - turn, scale: v.scale };
      ({ at, line } = pens(v));
    }
    const image = this.image(this.map, this.cells);
    if (image) {
      const map = this.map;
      this.paint(ctx, v, at, map, image);
      // The window the map covers.
      const [ox, oy] = map.origin, mw = map.width * map.resolution, mh = map.height * map.resolution;
      line([[ox, oy], [ox + mw, oy], [ox + mw, oy + mh], [ox, oy + mh]], true);
      ctx.strokeStyle = COLOURS.gridStrong;
      ctx.setLineDash([3, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if (this.trail.length > 1) {
      line(this.trail);
      ctx.strokeStyle = COLOURS.info;
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.lineWidth = 1;
    }
    if (this.mode === "world") {
      this.routes(ctx, world);
      // Between two reports of the node the odometry carries the robot on.
      const pose = this.world.pose, turn = (this.world.correction.yaw_deg * Math.PI) / 180;
      if (this.odom) this.marker(ctx, v, at, this.odom.x, this.odom.y, this.odom.yaw);
      else if (pose) this.marker(ctx, v, at, ...this.inOdom(pose), (pose.yaw_deg * Math.PI) / 180 - turn);
    } else if (this.odom) this.robot(ctx, v, line, at);
    this.furniture(ctx, v, w, h);
  }

  // The path to drive, in the map frame: what is behind the robot dimmer, a ring where
  // the follower aims, a disc at the end. Over it the line a finger is drawing.
  routes(ctx, { at, line }) {
    const points = this.route?.points;
    ctx.lineJoin = ctx.lineCap = "round";
    if (points && points.length > 1) {
      // done_m is a length along the path: the first point past it starts what is left.
      let split = 0, along = 0;
      while (split < points.length - 1 && along < (this.route.done_m || 0) - 1e-6) {
        along += Math.hypot(points[split + 1][0] - points[split][0], points[split + 1][1] - points[split][1]);
        split++;
      }
      ctx.lineWidth = 3;
      for (const [part, colour] of [[points.slice(0, split + 1), COLOURS.routeDone], [points.slice(split), COLOURS.route]]) {
        if (part.length < 2) continue;
        line(part);
        ctx.strokeStyle = colour;
        ctx.stroke();
      }
      const [sx, sy] = at(...points[0]), [ex, ey] = at(...points[points.length - 1]);
      ctx.beginPath();
      ctx.arc(sx, sy, 3, 0, 2 * Math.PI);
      ctx.fillStyle = split ? COLOURS.routeDone : COLOURS.route;
      ctx.fill();
      ctx.beginPath();
      ctx.arc(ex, ey, 7, 0, 2 * Math.PI);
      ctx.fillStyle = COLOURS.route;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = COLOURS.bright;
      ctx.stroke();
      if (this.route.target) {
        const [tx, ty] = at(...this.route.target);
        ctx.beginPath();
        ctx.arc(tx, ty, 6, 0, 2 * Math.PI);
        ctx.strokeStyle = COLOURS.bright;
        ctx.stroke();
      }
    }
    if (this.stroke && this.stroke.length) {
      line(this.stroke.length > 1 ? this.stroke : [this.stroke[0], this.stroke[0]]);
      ctx.lineWidth = 3;
      ctx.strokeStyle = COLOURS.bright;
      ctx.setLineDash([2, 6]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.lineWidth = 1;
    ctx.lineJoin = "miter";
    ctx.lineCap = "butt";
  }

  // A point of the map frame in the odometry's frame.
  inOdom({ x, y }) {
    const c = this.world.correction, turn = (c.yaw_deg * Math.PI) / 180;
    const dx = x - c.x, dy = y - c.y;
    return [Math.cos(turn) * dx + Math.sin(turn) * dy, -Math.sin(turn) * dx + Math.cos(turn) * dy];
  }

  // The robot in the world view, where a house is a few hundred pixels: a disc that
  // stays large enough to see, a pointer for its heading, and around it how far off
  // the node thinks its position may be.
  marker(ctx, v, at, x, y, yaw) {
    const [px, py] = at(x, y);
    const [qx, qy] = at(x + Math.cos(yaw), y + Math.sin(yaw));
    const ux = (qx - px) / v.scale, uy = (qy - py) / v.scale;      // ahead, on the screen
    const r = Math.max(5, 0.12 * v.scale);
    ctx.beginPath();
    ctx.arc(px, py, r, 0, 2 * Math.PI);
    ctx.fillStyle = "#2f6fb8";
    ctx.fill();
    ctx.strokeStyle = COLOURS.bright;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(px + 2.1 * r * ux, py + 2.1 * r * uy);
    ctx.lineTo(px + 0.9 * r * ux - 0.75 * r * uy, py + 0.9 * r * uy + 0.75 * r * ux);
    ctx.lineTo(px + 0.9 * r * ux + 0.75 * r * uy, py + 0.9 * r * uy - 0.75 * r * ux);
    ctx.closePath();
    ctx.fillStyle = COLOURS.bright;
    ctx.fill();
    // Last, so a ring no wider than the disc still shows on it.
    const sigma = this.world?.pose?.sigma_m;
    if (sigma > 0.05) {
      ctx.beginPath();
      ctx.arc(px, py, sigma * v.scale, 0, 2 * Math.PI);
      ctx.fillStyle = "rgba(217, 162, 58, 0.12)";
      ctx.fill();
      ctx.strokeStyle = COLOURS.warn;
      ctx.setLineDash([4, 3]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  // Lines of the view's frame every half metre, every metre a stronger one, and its origin.
  grid(ctx, v, w, h, line) {
    const reach = 0.5 * Math.hypot(w, h) / v.scale;
    const step = v.scale * 0.5 < 14 ? (v.scale < 14 ? 5 : 1) : 0.5;
    for (const axis of [0, 1]) {
      const centre = axis ? v.y : v.x;
      for (let k = Math.ceil((centre - reach) / step); k * step <= centre + reach; k++) {
        const c = k * step;
        line(axis ? [[v.x - reach, c], [v.x + reach, c]] : [[c, v.y - reach], [c, v.y + reach]]);
        ctx.strokeStyle = Math.abs(c / (2 * step) - Math.round(c / (2 * step))) < 1e-6 ? COLOURS.gridStrong : COLOURS.grid;
        ctx.stroke();
      }
    }
    // Where the odometry started (the map's origin, for the world): its axes, x red and
    // y green as in the 3D view.
    for (const [dx, dy, colour] of [[0.25, 0, "#c0504a"], [0, 0.25, "#4c9a6a"]]) {
      line([[0, 0], [dx, dy]]);
      ctx.strokeStyle = colour;
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.lineWidth = 1;
    }
  }

  robot(ctx, v, line, at) {
    const { x, y, yaw } = this.odom, g = this.g;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const body = (ahead, left) => [x + ahead * c - left * s, y + ahead * s + left * c];
    // The camera's view: from the blind strip ahead of the wheels out to the map's edge.
    const half = (g.camera_fov_deg * Math.PI) / 360, far = 2.3;
    const edge = (range, sign) => body(g.camera_ahead_m + range * Math.cos(half), sign * range * Math.sin(half));
    line([body(g.camera_ahead_m, 0), edge(far, 1), edge(far, -1)], true);
    ctx.fillStyle = "rgba(111, 163, 209, 0.05)";
    ctx.fill();
    ctx.strokeStyle = "rgba(111, 163, 209, 0.28)";
    ctx.stroke();
    // The corridor /clear_ahead looks along: free as far as it reaches, then the obstacle.
    if (this.clear !== null && this.clear !== undefined) {
      const reach = g.half_track_m + g.corridor_margin_m;
      const blocked = this.clear < g.clear_max_m - 1e-3;
      const colour = !blocked ? COLOURS.ok : this.clear < 0.5 ? COLOURS.error : COLOURS.warn;
      line([body(0, reach), body(this.clear, reach), body(this.clear, -reach), body(0, -reach)], true);
      ctx.globalAlpha = 0.16;
      ctx.fillStyle = colour;
      ctx.fill();
      ctx.globalAlpha = 1;
      for (const sign of [1, -1]) {
        line([body(0, sign * reach), body(this.clear, sign * reach)]);
        ctx.strokeStyle = colour;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      if (blocked) {
        line([body(this.clear, reach), body(this.clear, -reach)]);
        ctx.strokeStyle = colour;
        ctx.lineWidth = 3;
        ctx.stroke();
        ctx.lineWidth = 1;
        const [tx, ty] = at(...body(this.clear, -reach));
        ctx.fillStyle = colour;
        ctx.font = "600 12px ui-monospace, Menlo, Consolas, monospace";
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(`${this.clear.toFixed(2)} m`, tx + 8, ty);
      }
    }
    // The drive assist's distances across the track: where an obstacle holds the robot
    // (solid) and from where one makes it steer (dotted).
    {
      const reach = g.half_track_m + g.corridor_margin_m;
      for (const [distance, colour, dash] of [[this.stop, COLOURS.error, []], [this.avoid, COLOURS.info, [2, 4]],
        [this.cliffStop !== null && this.drop !== null && this.drop < g.clear_max_m - 1e-3 ? this.drop - this.cliffStop : null, "#9a6bd6", []]]) {
        if (distance === null || distance === undefined) continue;
        line([body(distance, reach + 0.05), body(distance, -reach - 0.05)]);
        ctx.strokeStyle = colour;
        ctx.setLineDash(dash);
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.lineWidth = 1;
      }
    }
    // The free distance along the other headings (/clear_fan): a ray each, with a dot
    // where an obstacle ends it; the one the drive assist steers to drawn strong.
    for (const [angle, distance] of this.fan || []) {
      const chosen = this.steer !== null && Math.abs(angle - this.steer) < 0.02;
      if (Math.abs(angle) < 1e-6 && !chosen) continue;
      // Straight back: drawn only where the map remembers something there.
      if (Math.abs(angle) > Math.PI / 2 && distance >= g.clear_max_m - 1e-3) continue;
      const ca = Math.cos(angle), sa = Math.sin(angle);
      const blocked = distance < g.clear_max_m - 1e-3;
      line([body(0, 0), body(distance * ca, distance * sa)]);
      ctx.strokeStyle = chosen ? COLOURS.bright : blocked ? "rgba(217, 162, 58, 0.55)" : "rgba(139, 147, 156, 0.35)";
      ctx.lineWidth = chosen ? 2.5 : 1;
      ctx.stroke();
      ctx.lineWidth = 1;
      if (blocked || chosen) {
        const [px, py] = at(...body(distance * ca, distance * sa));
        ctx.beginPath();
        ctx.arc(px, py, chosen ? 4 : 2.5, 0, 2 * Math.PI);
        ctx.fillStyle = chosen ? COLOURS.bright : COLOURS.warn;
        ctx.fill();
      }
    }
    // The thing to follow: a ring where it stands, strong while it is followed, and the
    // distance the robot keeps to it.
    if (this.target) {
      const [range, bearing, away = 0, age = 0] = this.target;
      const centre = body(range * Math.cos(bearing), range * Math.sin(bearing));
      const [tx, ty] = at(...centre);
      const unseen = age > 0.4;       // out of view: where it was last seen, fainter
      const colour = this.following && !unseen ? "#e8c547" : "rgba(232, 197, 71, 0.55)";
      line([body(0, 0), centre]);
      ctx.strokeStyle = colour;
      ctx.setLineDash(this.following ? [] : [4, 4]);
      ctx.lineWidth = this.following ? 2 : 1;
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.arc(tx, ty, 0.14 * v.scale, 0, 2 * Math.PI);
      ctx.lineWidth = this.following && !unseen ? 3 : 1.5;
      ctx.setLineDash(unseen ? [3, 4] : []);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.lineWidth = 1;
      if (!unseen && Math.abs(away) >= 0.1) {
        // Which way it walks along the line from the robot, a second's worth.
        const tip = body((range + away) * Math.cos(bearing), (range + away) * Math.sin(bearing));
        line([centre, tip]);
        ctx.strokeStyle = colour;
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.lineWidth = 1;
      }
      if (this.following && this.followDistance) {
        ctx.beginPath();
        ctx.arc(tx, ty, this.followDistance * v.scale, 0, 2 * Math.PI);
        ctx.strokeStyle = "rgba(232, 197, 71, 0.3)";
        ctx.setLineDash([2, 5]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }
    // The robot: torso, the two wheels, and which way it faces.
    const box = (a0, a1, l0, l1) => line([body(a0, l0), body(a1, l0), body(a1, l1), body(a0, l1)], true);
    for (const sign of [1, -1]) {
      box(-WHEEL.radius, WHEEL.radius, sign * g.half_track_m - WHEEL.width / 2, sign * g.half_track_m + WHEEL.width / 2);
      ctx.fillStyle = "#3a4048";
      ctx.fill();
      ctx.strokeStyle = COLOURS.text;
      ctx.stroke();
    }
    box(BODY.behind, BODY.ahead, -BODY.half, BODY.half);
    ctx.fillStyle = "#2f6fb8";
    ctx.fill();
    ctx.strokeStyle = COLOURS.bright;
    ctx.stroke();
    line([body(0.06, 0), body(-0.02, 0.05), body(-0.02, -0.05)], true);
    ctx.fillStyle = COLOURS.bright;
    ctx.fill();
  }

  // What does not move with the floor: the scale and the view's name.
  furniture(ctx, v, w, h) {
    const metres = v.scale >= 60 ? 0.5 : v.scale >= 25 ? 1 : 5;
    const x0 = 12, y0 = h - 14;
    ctx.strokeStyle = COLOURS.text;
    ctx.beginPath();
    ctx.moveTo(x0, y0 - 4); ctx.lineTo(x0, y0); ctx.lineTo(x0 + metres * v.scale, y0); ctx.lineTo(x0 + metres * v.scale, y0 - 4);
    ctx.stroke();
    ctx.fillStyle = COLOURS.text;
    ctx.font = "11px ui-monospace, Menlo, Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(`${metres} m`, x0 + 4, y0 - 3);
    ctx.textAlign = "right";
    ctx.textBaseline = "top";
    ctx.fillText({ robot: "ahead ↑", path: "odom x ↑  y ←", world: "map x ↑  y ←" }[this.mode], w - 10, 8);
    ctx.textAlign = "center";
    ctx.font = "13px system-ui, sans-serif";
    if (this.mode === "world") {
      const { map, pose } = this.world || {};
      if (!map) {
        // An older perception node, or one started with world.enable false.
        ctx.textBaseline = "middle";
        ctx.fillStyle = COLOURS.dim;
        ctx.fillText("no world map available", w / 2, h / 2 - (pose ? 34 : 0));
      }
      if (pose && !pose.localized) {
        const note = "finding the robot in the map…";
        ctx.textBaseline = "top";
        ctx.fillStyle = COLOURS.well;
        ctx.fillRect(w / 2 - ctx.measureText(note).width / 2 - 8, 3, ctx.measureText(note).width + 16, 23);
        ctx.fillStyle = COLOURS.warn;
        ctx.fillText(note, w / 2, 8);
      }
    } else if (!this.odom) {
      ctx.textBaseline = "middle";
      ctx.fillStyle = COLOURS.dim;
      ctx.fillText("no odometry", w / 2, h / 2);
    }
  }
}
