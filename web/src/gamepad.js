// Gamepads, read through the browser's Gamepad API.
//
// The API is poll-only — a `Gamepad` object is a snapshot, and the buttons on
// it do not fire events — so `session.js` calls `readPads` once per animation
// frame, beside the machine it is about to run. Pure functions over whatever
// `navigator.getGamepads()` returned, so `check.mjs` can hand it fakes.
//
// Two things the API does that a page has to allow for:
//
//   * a browser exposes no pad at all until a button on it has been pressed
//     while the page is visible (a fingerprinting defence), so "no gamepad"
//     is often "press a button";
//   * `getGamepads()` returns a sparse array with `null` holes where a pad was
//     unplugged, and the remaining pads keep their indices.

/** How far a stick has to lean before it counts as the d-pad. */
const AXIS_THRESHOLD = 0.5;

/** Whether button `index` of `pad` is down. Analogue triggers count past half. */
export function pressed(pad, index) {
  const b = pad.buttons?.[index];
  if (!b) return false;
  if (typeof b === "object") return Boolean(b.pressed) || (b.value ?? 0) > 0.5;
  return b > 0.5;
}

/**
 * One pad's state as an ABI mask.
 *
 * @param {Gamepad} pad
 * @param {Array<[number, number]>} table `[button index, mask]` pairs, from
 *   `settings.padTable`
 * @param {{up:number,down:number,left:number,right:number}} dirs the d-pad bits
 */
export function padMask(pad, table, dirs) {
  let mask = 0;
  for (const [index, bit] of table) if (pressed(pad, index)) mask |= bit;
  // The left stick is a d-pad too, whatever the map says: every pad has one,
  // and a remap table with eight directions in it would be no clearer.
  const [x = 0, y = 0] = pad.axes ?? [];
  if (x <= -AXIS_THRESHOLD) mask |= dirs.left;
  if (x >= AXIS_THRESHOLD) mask |= dirs.right;
  if (y <= -AXIS_THRESHOLD) mask |= dirs.up;
  if (y >= AXIS_THRESHOLD) mask |= dirs.down;
  return mask;
}

/**
 * The connected pads, in the browser's index order, without the holes.
 * @param {ArrayLike<Gamepad|null>|null|undefined} list
 */
export function connected(list) {
  const out = [];
  for (const pad of Array.from(list ?? [])) if (pad && pad.connected !== false) out.push(pad);
  return out;
}

/** The first button down on any of `pads`, as `{ pad, index }`, or null. */
export function firstPressed(pads) {
  for (const pad of pads) {
    const count = pad.buttons?.length ?? 0;
    for (let i = 0; i < count; i++) if (pressed(pad, i)) return { pad, index: i };
  }
  return null;
}

/**
 * A pad's `id` as a person would read it.
 *
 * Browsers decorate it differently — Chrome appends `(STANDARD GAMEPAD Vendor:
 * 045e Product: 02ea)`, Firefox prefixes `045e-02ea-` — and neither half is a
 * name.
 */
export function padName(pad) {
  let id = String(pad?.id ?? "").trim();
  id = id.replace(/\s*\((?:STANDARD GAMEPAD\s*)?Vendor:[^)]*\)\s*$/i, "");
  id = id.replace(/^[0-9a-f]{1,4}-[0-9a-f]{1,4}-/i, "");
  return id || `Gamepad ${pad?.index ?? ""}`.trim();
}
