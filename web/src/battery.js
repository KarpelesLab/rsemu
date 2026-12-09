// The cartridge's battery save, kept between visits.
//
// A SNES game's SRAM, an NES board's $6000 work RAM and a Game Boy MBC's RAM
// all survive a power cycle on the real thing, because a coin cell keeps them.
// A browser tab has no coin cell: a fresh boot builds a fresh machine with
// zeroed cells. This file is the coin cell. It reads the RAM the module
// publishes (`rsemu_nvram_*`, which names no console), files it in IndexedDB
// under the same cartridge key as the quick-save slots, and writes it back
// after the next boot of the same cartridge and **before its first frame** —
// the moment a battery's contents are really decided.
//
// When to write it back to storage. The RAM cannot say it changed: most of it
// is written through the module's fast path, which no device sees
// (`src/core/nvram.rs`). So it is compared, every `POLL_MS`, against what was
// last filed, and filed once it has stopped changing for one poll — a game
// that writes a save over several frames is caught after it finishes, not in
// the middle — or after `MAX_DIRTY_MS` if it never stops. And straight away
// when the page is hidden or closed, or the machine is about to go.
//
// No Vue in here, and storage is injectable, so `check.mjs` drives the same
// object under node with a map standing in for IndexedDB.

import { deleteBattery, getBattery, putBattery } from "./slots.js";

/** How often the RAM is compared with what was filed. */
export const POLL_MS = 2000;
/** The longest a change may go unfiled while the game keeps writing. */
export const MAX_DIRTY_MS = 10000;

function sameBytes(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}

/** Whether two `{ name: bytes }` maps hold the same RAM. */
function sameRams(a, b) {
  if (!a || !b) return a === b;
  const names = Object.keys(a);
  if (names.length !== Object.keys(b).length) return false;
  return names.every((n) => b[n] && sameBytes(a[n], b[n]));
}

export class BatteryKeeper {
  /**
   * @param {{get:Function, put:Function, del:Function}} store where saves are
   *   filed — IndexedDB unless a test hands in something else
   */
  constructor(store = { get: getBattery, put: putBattery, del: deleteBattery }) {
    this.store = store;
    /** The module, while a machine with a battery is attached. */
    this.emu = null;
    /** What the save is filed under: `slots.js`'s `cartKey`. */
    this.key = null;
    this.machine = "";
    this.label = "";
    /** The RAM as last filed, or as found at boot: `{ name: Uint8Array }`. */
    this.saved = null;
    /** The RAM at the previous poll, to tell "still changing" from "done". */
    this.seen = null;
    /** When the RAM first differed from `saved`, or null. */
    this.dirtySince = null;
    /** Writes run one after another, so an old one never lands last. */
    this.writing = Promise.resolve(null);
    /** Told every record that reaches storage. */
    this.onSaved = () => {};
    /** Told when storage refuses a write. */
    this.onError = () => {};
  }

  /** Whether a machine with battery RAM is attached. */
  get active() {
    return Boolean(this.emu && this.key && this.saved && Object.keys(this.saved).length);
  }

  /**
   * The save filed under `key`, or null — after any write still in flight, so
   * a reboot of the same cartridge finds what its last run just filed.
   * Never throws: a browser that refuses its storage boots with no save.
   */
  async lookup(key) {
    await this.writing;
    try {
      return (await this.store.get(key)) ?? null;
    } catch {
      return null;
    }
  }

  /**
   * Take charge of the machine `emu` has just booted, and write `record`'s RAM
   * into it. Call it in the same task as the boot: the first frame runs from
   * `requestAnimationFrame`, so nothing has executed yet.
   *
   * A kept RAM whose size differs from the cartridge's is skipped, never
   * truncated — it cannot be this cartridge's, whatever the key says.
   * @returns {{rams:{index:number,name:string,len:number}[], restored:string[], refused:string[]}}
   */
  attach(emu, { key, machine, label }, record) {
    this.detach();
    const rams = emu.nvrams();
    const restored = [];
    const refused = [];
    if (rams.length === 0) return { rams, restored, refused };
    if (record && record.key === key) {
      for (const r of rams) {
        const bytes = record.rams?.[r.name];
        if (!bytes) continue;
        // The core decides what fits: the whole save, or (for a cartridge
        // whose save carries a clock after its RAM) the RAM alone.
        try {
          emu.nvramWrite(r.index, bytes);
        } catch {
          refused.push(r.name);
          continue;
        }
        restored.push(r.name);
      }
    }
    this.emu = emu;
    this.key = key;
    this.machine = machine;
    this.label = label;
    this.saved = this.read();
    this.seen = this.saved;
    return { rams, restored, refused };
  }

  /** Let go of the machine. Call `flush` first if its RAM matters. */
  detach() {
    this.emu = null;
    this.key = null;
    this.saved = null;
    this.seen = null;
    this.dirtySince = null;
  }

  /** Every battery RAM, as it is now. */
  read() {
    const out = {};
    for (const r of this.emu.nvrams()) out[r.name] = this.emu.nvramRead(r.index);
    return out;
  }

  /**
   * Compare, and file the RAM if it has changed and then held still for one
   * poll, or has been changing for `MAX_DIRTY_MS`. Returns the write's promise
   * when there is one, else null.
   */
  poll(now = Date.now()) {
    if (!this.active || !this.emu.running) return null;
    const current = this.read();
    if (sameRams(current, this.saved)) {
      this.seen = current;
      this.dirtySince = null;
      return null;
    }
    if (this.dirtySince === null) this.dirtySince = now;
    const quiet = sameRams(current, this.seen);
    this.seen = current;
    if (quiet || now - this.dirtySince >= MAX_DIRTY_MS) return this.persist(current);
    return null;
  }

  /**
   * File the RAM now if it differs from what was filed. The read happens
   * before this returns, so it is safe to drop the machine straight after.
   */
  flush() {
    if (!this.active || !this.emu.running) return this.writing;
    const current = this.read();
    if (sameRams(current, this.saved)) return this.writing;
    return this.persist(current);
  }

  persist(rams) {
    this.saved = rams;
    this.seen = rams;
    this.dirtySince = null;
    const entry = { key: this.key, machine: this.machine, label: this.label, rams };
    this.writing = this.writing
      .then(() => this.store.put(entry))
      .then(
        (record) => {
          this.onSaved(record ?? entry);
          return record ?? entry;
        },
        (e) => {
          this.onError(e);
          return null;
        },
      );
    return this.writing;
  }

  /** The first battery RAM, as a raw `.srm` / `.sav` file's bytes. */
  exportFile() {
    const [first] = this.emu?.nvrams() ?? [];
    if (!first) throw new Error("this machine has no battery-backed RAM");
    return this.emu.nvramRead(first.index);
  }

  /**
   * Replace the first battery RAM with a raw `.srm` / `.sav` file, and file
   * it. The caller resets the machine, so the game reads it as a new save
   * rather than finding its cells changed under it mid-frame.
   * @param {Uint8Array} bytes
   */
  importFile(bytes) {
    const [first] = this.emu?.nvrams() ?? [];
    if (!first) throw new Error("this machine has no battery-backed RAM");
    // The core refuses a size that is not this cartridge's: its RAM, or its
    // RAM plus the trailer (an MBC3's clock) it saves after it.
    try {
      this.emu.nvramWrite(first.index, bytes);
    } catch (e) {
      throw new Error(
        `that file is ${bytes.length} bytes and this cartridge's battery save is ${first.len}, ` +
          `so it is a save for some other cartridge (${e.message})`,
      );
    }
    return this.persist(this.read());
  }

  /**
   * Clear every battery RAM to what a fresh cartridge holds, and forget the
   * filed save. The caller resets the machine, as for an import.
   */
  erase() {
    if (!this.active) return this.writing;
    for (const r of this.emu.nvrams()) this.emu.nvramWrite(r.index, new Uint8Array(r.len));
    this.saved = this.read();
    this.seen = this.saved;
    this.dirtySince = null;
    const key = this.key;
    this.writing = this.writing
      .then(() => this.store.del(key))
      .then(
        () => null,
        (e) => {
          this.onError(e);
          return null;
        },
      );
    return this.writing;
  }
}
