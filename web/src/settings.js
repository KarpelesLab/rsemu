// The visitor's preferences, and the controller maps they edit.
//
// Plain data and pure functions, like `session.js`: no Vue here, so the frame
// loop can read a key map without going through a Proxy and `check.mjs` can
// exercise every rule below under node. `App.vue` keeps a reactive copy for
// the panel and hands the session a plain one whenever it changes.
//
// Persisted in `localStorage` under one key. A browser may refuse storage
// (private windows, a disabled cookie jar) and that must never stop the page:
// every read and write is guarded, and a page that cannot persist still runs
// with the defaults.

import { Rsemu } from "./rsemu.js";

const STORAGE_KEY = "rsemu.settings.v1";

/**
 * Which controller family a catalog entry belongs to, or null for a machine
 * with no pad. Read off the machine's *name*, which is what the catalog hands
 * out; `rsemu_has_pad` still decides whether a pad is drawn at all.
 */
export function familyOf(name) {
  if (!name) return null;
  if (name.startsWith("snes")) return "snes";
  if (name.startsWith("nes")) return "nes";
  if (name.startsWith("sms")) return "sms";
  if (name === "gameboy" || name.startsWith("gb")) return "gb";
  return null;
}

/** The families, in the order the settings panel lists them. */
export const FAMILIES = ["nes", "gb", "sms", "snes"];

export const FAMILY_NAMES = {
  nes: "NES",
  gb: "Game Boy",
  sms: "Master System",
  snes: "SNES",
};

/**
 * The buttons each family's pad actually has, by ABI name, in the order the
 * remap table lists them. A Master System pad has no Select, and its Start is
 * the console's Pause switch — `host::input`'s `Pads` routes it there.
 */
export const FAMILY_BUTTONS = {
  nes: ["up", "down", "left", "right", "select", "start", "b", "a"],
  gb: ["up", "down", "left", "right", "select", "start", "b", "a"],
  sms: ["up", "down", "left", "right", "start", "a", "b"],
  snes: ["up", "down", "left", "right", "select", "start", "y", "b", "x", "a", "l", "r"],
};

/** What a button is called on that console's own pad. */
export function buttonLabel(family, button) {
  if (family === "sms") {
    if (button === "a") return "1";
    if (button === "b") return "2";
    if (button === "start") return "Pause";
  }
  const names = {
    up: "Up",
    down: "Down",
    left: "Left",
    right: "Right",
    select: "Select",
    start: "Start",
  };
  return names[button] ?? button.toUpperCase();
}

/**
 * Default keyboard maps: button → the `KeyboardEvent.code`s that press it.
 *
 * `code` rather than `key`, so a map is a *position* on the keyboard and an
 * AZERTY visitor gets the same shape a QWERTY one does. The eight-button
 * consoles keep the arrangement this page has always had (Z is A, X is B); the
 * SNES gets its diamond laid out the way the pad's is, Y and X above B and A.
 */
const ARROWS = {
  up: ["ArrowUp"],
  down: ["ArrowDown"],
  left: ["ArrowLeft"],
  right: ["ArrowRight"],
};
export const DEFAULT_KEYS = {
  nes: { ...ARROWS, select: ["ShiftLeft", "ShiftRight"], start: ["Enter"], b: ["KeyX"], a: ["KeyZ"] },
  gb: { ...ARROWS, select: ["ShiftLeft", "ShiftRight"], start: ["Enter"], b: ["KeyX"], a: ["KeyZ"] },
  sms: { ...ARROWS, start: ["Enter"], a: ["KeyZ"], b: ["KeyX"] },
  snes: {
    ...ARROWS,
    select: ["ShiftLeft", "ShiftRight"],
    start: ["Enter"],
    y: ["KeyA"],
    b: ["KeyZ"],
    x: ["KeyS"],
    a: ["KeyX"],
    l: ["KeyQ"],
    r: ["KeyW"],
  },
};

/**
 * Default gamepad maps: button → indices into `Gamepad.buttons` under the
 * W3C "standard" mapping (Gamepad spec, §"Remapping": 0 bottom face, 1 right,
 * 2 left, 3 top, 4/5 the bumpers, 6/7 the triggers, 8 back, 9 start, 12–15 the
 * d-pad up, down, left, right).
 *
 * Positional, not by label: a SNES's B is the bottom face button and its A the
 * right, which is where an Xbox pad's A and B sit, and the NES's B-left-of-A
 * comes out the same way. The left stick always steers the d-pad as well.
 */
const PAD_DPAD = { up: [12], down: [13], left: [14], right: [15] };
export const DEFAULT_PAD = {
  nes: { ...PAD_DPAD, select: [8], start: [9], b: [0, 2], a: [1, 3] },
  gb: { ...PAD_DPAD, select: [8], start: [9], b: [0, 2], a: [1, 3] },
  sms: { ...PAD_DPAD, start: [9], a: [0, 2], b: [1, 3] },
  snes: { ...PAD_DPAD, select: [8], start: [9], b: [0], a: [1], y: [2], x: [3], l: [4, 6], r: [5, 7] },
};

/**
 * Keys the page keeps for itself, so a remap can never take them and a game
 * map can never shadow them: the quick-save hotkeys and every other function
 * key, Escape (which cancels a remap) and Tab (which is how the page is
 * navigated). See `HOTKEYS`.
 */
export function reservedKey(code) {
  return /^F\d+$/.test(code) || code === "Escape" || code === "Tab";
}

/** The page's own shortcuts. Function keys, so no game map can collide. */
export const HOTKEYS = {
  F5: "save",
  F9: "load",
  F6: "slot-prev",
  F7: "slot-next",
};

/** How many quick-save slots each cartridge gets. */
export const SLOT_COUNT = 4;

/** A fresh copy of the defaults. Never hand out the constants themselves. */
export function defaults() {
  return {
    volume: 70,
    muted: false,
    // "auto" fits the viewport; a number is a fixed multiple of the picture.
    scale: "auto",
    // Whole multiples only, so every guest pixel is the same block of host
    // pixels. Off lets "auto" fill the space at a fractional scale.
    integer: true,
    // Bilinear filtering instead of hard edges. A choice, not a default: a
    // console picture is not a photograph.
    smooth: false,
    showStats: true,
    fpsOverlay: false,
    slot: 0,
    keys: clone(DEFAULT_KEYS),
    pads: clone(DEFAULT_PAD),
  };
}

function clone(value) {
  return JSON.parse(JSON.stringify(value));
}

/**
 * Merge stored settings over the defaults, keeping only what is well formed.
 *
 * A stored map that names a button a family has not got, or a key the page
 * reserves, is dropped rather than trusted — the storage outlives this page's
 * code, and the next version may have changed either list.
 */
export function sanitize(stored) {
  const out = defaults();
  if (!stored || typeof stored !== "object") return out;
  if (Number.isFinite(stored.volume)) out.volume = Math.min(100, Math.max(0, Math.round(stored.volume)));
  if (typeof stored.muted === "boolean") out.muted = stored.muted;
  if (stored.scale === "auto" || (Number.isInteger(stored.scale) && stored.scale >= 1 && stored.scale <= 8)) {
    out.scale = stored.scale;
  }
  for (const flag of ["integer", "smooth", "showStats", "fpsOverlay"]) {
    if (typeof stored[flag] === "boolean") out[flag] = stored[flag];
  }
  if (Number.isInteger(stored.slot) && stored.slot >= 0 && stored.slot < SLOT_COUNT) out.slot = stored.slot;
  for (const family of FAMILIES) {
    const keys = stored.keys?.[family];
    if (keys && typeof keys === "object") {
      for (const button of FAMILY_BUTTONS[family]) {
        const codes = keys[button];
        if (Array.isArray(codes)) {
          out.keys[family][button] = codes.filter((c) => typeof c === "string" && c && !reservedKey(c));
        }
      }
    }
    const pads = stored.pads?.[family];
    if (pads && typeof pads === "object") {
      for (const button of FAMILY_BUTTONS[family]) {
        const indices = pads[button];
        if (Array.isArray(indices)) {
          out.pads[family][button] = indices.filter((i) => Number.isInteger(i) && i >= 0 && i < 32);
        }
      }
    }
  }
  return out;
}

/** The stored settings, or the defaults when there are none or storage is off. */
export function loadSettings() {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY);
    return sanitize(raw ? JSON.parse(raw) : null);
  } catch {
    return defaults();
  }
}

/** Persist. Returns false when the browser refused, which is not an error. */
export function storeSettings(settings) {
  try {
    globalThis.localStorage?.setItem(STORAGE_KEY, JSON.stringify(settings));
    return true;
  } catch {
    return false;
  }
}

/**
 * Bind `code` to `button` in `family`'s keyboard map, in place.
 *
 * One key presses one button: the key is taken off whichever button had it,
 * and it *replaces* the button's own keys rather than joining them, because a
 * remap that quietly kept the old key would be a remap that did not work.
 * Returns false for a reserved key, which is left unbound.
 */
export function bindKey(settings, family, button, code) {
  if (reservedKey(code)) return false;
  const map = settings.keys[family];
  for (const other of Object.keys(map)) map[other] = map[other].filter((c) => c !== code);
  map[button] = [code];
  return true;
}

/** The same for a gamepad button index. */
export function bindPad(settings, family, button, index) {
  const map = settings.pads[family];
  for (const other of Object.keys(map)) map[other] = map[other].filter((i) => i !== index);
  map[button] = [index];
  return true;
}

/** Put one family's keyboard or gamepad map back to the defaults, in place. */
export function resetMap(settings, kind, family) {
  const source = kind === "keys" ? DEFAULT_KEYS : DEFAULT_PAD;
  settings[kind][family] = clone(source[family]);
}

/**
 * A keyboard map flattened for the frame loop: `code` → ABI mask.
 * @returns {Map<string, number>}
 */
export function keyTable(settings, family) {
  const table = new Map();
  const map = settings?.keys?.[family];
  if (!map) return table;
  for (const [button, codes] of Object.entries(map)) {
    const bit = Rsemu.BUTTONS[button];
    if (!bit) continue;
    for (const code of codes) table.set(code, (table.get(code) ?? 0) | bit);
  }
  return table;
}

/** A gamepad map flattened the same way: `[index, mask]` pairs. */
export function padTable(settings, family) {
  const out = [];
  const map = settings?.pads?.[family];
  if (!map) return out;
  for (const [button, indices] of Object.entries(map)) {
    const bit = Rsemu.BUTTONS[button];
    if (!bit) continue;
    for (const index of indices) out.push([index, bit]);
  }
  return out;
}

/** A `KeyboardEvent.code` as a person would name the key. */
export function keyName(code) {
  if (!code) return "—";
  if (code.startsWith("Key")) return code.slice(3);
  if (code.startsWith("Digit")) return code.slice(5);
  if (code.startsWith("Arrow")) return { ArrowUp: "↑", ArrowDown: "↓", ArrowLeft: "←", ArrowRight: "→" }[code];
  if (code.startsWith("Numpad")) return `Num ${code.slice(6)}`;
  if (code === "ShiftLeft" || code === "ShiftRight") return "Shift";
  if (code === "ControlLeft" || code === "ControlRight") return "Ctrl";
  if (code === "Space") return "Space";
  return code;
}

/** The standard mapping's button names, for the remap table. */
const PAD_NAMES = [
  "Bottom",
  "Right",
  "Left",
  "Top",
  "LB",
  "RB",
  "LT",
  "RT",
  "Back",
  "Start",
  "L3",
  "R3",
  "D-up",
  "D-down",
  "D-left",
  "D-right",
  "Home",
];

export function padButtonName(index) {
  return PAD_NAMES[index] ?? `#${index}`;
}
