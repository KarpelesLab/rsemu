// Quick-save slots, kept in this browser's IndexedDB.
//
// A slot belongs to **one cartridge on one machine**. Its key is the machine's
// catalog name plus a SHA-256 over the media bytes the boot used, so the same
// game booted tomorrow finds its slots and a different one sees none of them.
// That matters for more than tidiness: `rsemu_load` restores into "an
// identically configured machine", and two SNES cartridges with the same SRAM
// size are identically configured as far as the snapshot can tell — a slot
// from one would load into the other and run a game on the wrong ROM. So the
// key is checked twice, once by listing only this cartridge's slots and again
// by `getSlot` refusing a record whose key is not the one asked for.
//
// Beside the slots, one **battery save** per cartridge (`battery` below): the
// raw contents of its battery-backed RAM, filed under the same key for the
// same reason — a game must never boot on another game's save.
//
// Nothing here is uploaded: IndexedDB is this browser's own storage.

const DB_NAME = "rsemu";
// 2 added the battery store. An upgrade creates whichever store is missing, so
// a visitor whose browser holds version 1 keeps every slot.
const DB_VERSION = 2;
const STORE = "slots";
const BATTERY = "battery";

/** Whether this browser offers IndexedDB at all. */
export function slotsSupported() {
  return typeof globalThis.indexedDB?.open === "function";
}

let opening = null;

function db() {
  if (!opening) {
    opening = new Promise((resolve, reject) => {
      const req = indexedDB.open(DB_NAME, DB_VERSION);
      req.onupgradeneeded = () => {
        const names = req.result.objectStoreNames;
        if (!names.contains(STORE)) {
          const store = req.result.createObjectStore(STORE, { keyPath: "id" });
          store.createIndex("key", "key", { unique: false });
        }
        if (!names.contains(BATTERY)) req.result.createObjectStore(BATTERY, { keyPath: "key" });
      };
      req.onsuccess = () => {
        // Another tab running a newer page wants to upgrade: let it, and open
        // afresh next time, rather than block it until this tab is closed.
        req.result.onversionchange = () => {
          req.result.close();
          opening = null;
        };
        resolve(req.result);
      };
      req.onerror = () => reject(req.error);
    });
    // A failed open must not poison every later attempt.
    opening.catch(() => (opening = null));
  }
  return opening;
}

function request(req) {
  return new Promise((resolve, reject) => {
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  });
}

/** Hex of a byte array. */
function hex(bytes) {
  let out = "";
  for (const b of bytes) out += b.toString(16).padStart(2, "0");
  return out;
}

/**
 * A digest of `bytes`: SHA-256 where the browser offers `crypto.subtle`
 * (every secure context, which GitHub Pages and localhost both are), and a
 * 64-bit FNV-1a otherwise, prefixed so the two can never be confused.
 * @param {Uint8Array} bytes
 */
export async function digest(bytes) {
  const subtle = globalThis.crypto?.subtle;
  if (subtle) {
    return "sha256:" + hex(new Uint8Array(await subtle.digest("SHA-256", bytes)));
  }
  // FNV-1a, 64-bit, in BigInt. Only for a page served over plain HTTP from
  // somewhere other than localhost; slow, but run once per boot.
  let h = 0xcbf29ce484222325n;
  for (const b of bytes) h = BigInt.asUintN(64, (h ^ BigInt(b)) * 0x100000001b3n);
  return "fnv1a64:" + h.toString(16).padStart(16, "0");
}

/**
 * The key a cartridge's slots are filed under.
 *
 * @param {string} machine the catalog name — `snes-ntsc` and `snes-pal` are
 *   different machines and their snapshots are not interchangeable
 * @param {string[]} media one identity per bound image: a digest for a file the
 *   visitor opened, `builtin:<name>` for an image the module carries
 */
export function cartKey(machine, media) {
  return `${machine}|${media.join("|")}`;
}

/** Every slot filed under `key`, as `{ slot: record }`. */
export async function listSlots(key) {
  const store = (await db()).transaction(STORE, "readonly").objectStore(STORE);
  const records = await request(store.index("key").getAll(key));
  const out = {};
  for (const r of records) if (r.key === key) out[r.slot] = r;
  return out;
}

/**
 * The record in `slot` for `key`, or null.
 *
 * Refuses a record filed under any other key, which the id already makes
 * impossible — this is the belt to that pair of braces, because the failure it
 * prevents is a game running on another game's RAM.
 */
export async function getSlot(key, slot) {
  const store = (await db()).transaction(STORE, "readonly").objectStore(STORE);
  const record = await request(store.get(`${key}#${slot}`));
  return record && record.key === key && record.slot === slot ? record : null;
}

/**
 * File a snapshot.
 * @param {{key:string, slot:number, machine:string, label:string,
 *          state:Uint8Array, hash:string, thumb:string|null}} entry
 */
export async function putSlot(entry) {
  const record = { ...entry, id: `${entry.key}#${entry.slot}`, saved: Date.now() };
  const tx = (await db()).transaction(STORE, "readwrite");
  tx.objectStore(STORE).put(record);
  await new Promise((resolve, reject) => {
    tx.oncomplete = resolve;
    tx.onerror = () => reject(tx.error);
    tx.onabort = () => reject(tx.error);
  });
  return record;
}

/** Empty one slot. */
export async function deleteSlot(key, slot) {
  const tx = (await db()).transaction(STORE, "readwrite");
  tx.objectStore(STORE).delete(`${key}#${slot}`);
  await done(tx);
}

function done(tx) {
  return new Promise((resolve, reject) => {
    tx.oncomplete = resolve;
    tx.onerror = () => reject(tx.error);
    tx.onabort = () => reject(tx.error);
  });
}

// -- battery saves ------------------------------------------------------------

/**
 * The battery save filed under `key`, or null.
 *
 * `rams` is `{ [device path]: Uint8Array }` — one entry per battery the
 * machine has, which on every console in this build is one, `cart`. Refuses a
 * record filed under any other key, for the reason `getSlot` does.
 * @returns {Promise<{key:string, machine:string, label:string,
 *          rams:Object<string, Uint8Array>, saved:number}|null>}
 */
export async function getBattery(key) {
  const store = (await db()).transaction(BATTERY, "readonly").objectStore(BATTERY);
  const record = await request(store.get(key));
  return record && record.key === key ? record : null;
}

/**
 * File a battery save, replacing whatever was filed under its key.
 * @param {{key:string, machine:string, label:string, rams:Object<string, Uint8Array>}} entry
 */
export async function putBattery(entry) {
  const record = { ...entry, saved: Date.now() };
  const tx = (await db()).transaction(BATTERY, "readwrite");
  tx.objectStore(BATTERY).put(record);
  await done(tx);
  return record;
}

/** Forget the battery save filed under `key`. */
export async function deleteBattery(key) {
  const tx = (await db()).transaction(BATTERY, "readwrite");
  tx.objectStore(BATTERY).delete(key);
  await done(tx);
}

/** Thumbnail width in CSS pixels; the height follows a 4:3 picture. */
const THUMB_W = 112;
const THUMB_H = 84;

/**
 * A small picture of `image` (an `ImageData`), as a data URL, or null where
 * there is no DOM to draw it with. Drawn at 4:3, the way the console's TV
 * showed it, and smoothed — a thumbnail is a reminder, not a picture.
 */
export function thumbnail(image) {
  if (!image || typeof document === "undefined") return null;
  try {
    const full = document.createElement("canvas");
    full.width = image.width;
    full.height = image.height;
    full.getContext("2d").putImageData(image, 0, 0);
    const small = document.createElement("canvas");
    small.width = THUMB_W;
    small.height = THUMB_H;
    const ctx = small.getContext("2d");
    ctx.imageSmoothingEnabled = true;
    ctx.imageSmoothingQuality = "high";
    ctx.drawImage(full, 0, 0, THUMB_W, THUMB_H);
    // WebP where the browser can encode it; `toDataURL` falls back to PNG on
    // its own where it cannot.
    return small.toDataURL("image/webp", 0.82);
  } catch {
    return null;
  }
}
