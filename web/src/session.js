// The running machine, and nothing that Vue is allowed to touch.
//
// This is the imperative half of the page. It owns the wasm instance, the
// canvas 2D context, the requestAnimationFrame loop and the keyboard, and it
// pushes *summaries* out to the UI through the `on` hooks — never pixels.
//
// The rule that shapes this file: a framebuffer must not become reactive. 256
// x 240 x 4 bytes handed to `putImageData` sixty times a second is a
// `Uint8ClampedArray` view straight over the module's memory, and a Vue `ref`
// wrapping that would be a `Proxy` around 245 KB of pixels re-validated on
// every read. So the canvas element arrives here as a bare DOM node, the loop
// writes to it directly, and Vue learns only that the frame counter moved.
//
// The loop itself is the non-threaded browser configuration ROADMAP.md §11.3
// calls a supported target rather than a fallback: `rsemu_run_frame` advances
// virtual time by exactly one video frame and returns, so there is no worker,
// no SharedArrayBuffer and no COOP/COEP anywhere in the page.

import { Rsemu } from "./rsemu.js";
import { Speaker, audioSupported } from "./audio.js";
import { HOTKEYS, defaults, familyOf, keyTable, padTable, reservedKey } from "./settings.js";
import { connected, firstPressed, padMask, padName, pressed } from "./gamepad.js";

/** Re-exported so components can name a button without importing the glue. */
export const BUTTONS = Rsemu.BUTTONS;

/** The d-pad bits, which a stick steers whatever the remap table says. */
const DIRS = { up: BUTTONS.up, down: BUTTONS.down, left: BUTTONS.left, right: BUTTONS.right };

const FPS_WINDOW_MS = 500;
const CONSOLE_FLUSH_MS = 40;
// A backgrounded tab comes back owing minutes of virtual time. Capping the
// catch-up makes it run *slow*, which is the honest failure; the alternative
// is a multi-second freeze while it sprints through the arrears. `owedFrames`
// is where the cap is applied — and where what is past it is written off.
const MAX_CATCHUP_FRAMES = 4;

/**
 * How many whole frames the machine is owed this tick, and what is carried.
 *
 * `pending` is the fraction carried from the last tick, `elapsedMs` how long it
 * has been, `periodMs` the machine's own frame period.
 *
 * Arrears past `MAX_CATCHUP_FRAMES` are **forgiven**, not deferred. Carrying
 * them forward is what the loop did, and it is the opposite of the "runs slow"
 * the cap was put there for: a tab that had been in the background for a minute
 * came back owing 3600 frames, ran four a tick — four times speed, sound and
 * all — and went on doing so until it had replayed the whole minute.
 */
export function owedFrames(pending, elapsedMs, periodMs) {
  const owed = pending + elapsedMs / periodMs;
  const whole = Math.max(Math.floor(owed), 0);
  if (whole > MAX_CATCHUP_FRAMES) return { frames: MAX_CATCHUP_FRAMES, pending: 0 };
  return { frames: whole, pending: Math.max(owed - whole, 0) };
}
// A monitor session prints for as long as you let it. Keep the pane bounded.
const CONSOLE_LIMIT = 24000;
const CONSOLE_TRIM = 18000;

/** True when a key event belongs to the page's own widgets, not the guest. */
function isFormControl(target) {
  if (!target || !target.tagName) return false;
  return ["INPUT", "SELECT", "TEXTAREA", "BUTTON", "A"].includes(target.tagName);
}

export class Session {
  constructor() {
    /** @type {Rsemu|null} */
    this.emu = null;
    /** @type {HTMLCanvasElement|null} */
    this.canvas = null;
    /** @type {CanvasRenderingContext2D|null} */
    this.ctx = null;

    /** WebAudio, and the only thing in this file that knows real time. */
    this.speaker = new Speaker();
    /** What the visitor asked for; whether it is *running* is the speaker's. */
    this.soundWanted = audioSupported();

    this.machines = [];
    this.version = "";
    /** The catalog entry currently booted, if any. */
    this.machine = null;
    /** Which built-in image it was booted on, if any. */
    this.builtin = null;

    this.paused = true;
    /**
     * What each input source holds on controller 1, kept apart so releasing a
     * key never lets go of a button a gamepad is still holding, and the other
     * way round. Port 0 is their union; port 1 is the second gamepad's.
     */
    this.keyHeld = 0;
    this.touchHeld = 0;
    this.padHeld = [0, 0];
    /** What was last sent to each port, so an unchanged mask is not resent. */
    this.sent = [-1, -1];
    /** The family whose maps are in force: nes, gb, sms, snes, or null. */
    this.family = null;
    /** The visitor's settings — a plain object, never a Vue proxy. */
    this.settings = defaults();
    this.keyMap = new Map();
    this.padMap = [];
    /** The connected gamepads as last reported, `[{ index, name, port }]`. */
    this.gamepads = [];
    this.gamepadSig = "";
    /** Where gamepads come from. A seam, so `check.mjs` can hand it fakes. */
    this.getGamepads = () => globalThis.navigator?.getGamepads?.() ?? [];
    /**
     * A remap in progress: the next key or pad button goes to `resolve`
     * instead of the guest. `{ kind: "key" | "pad", resolve }`.
     */
    this.capturing = null;
    /** Pad buttons already down when a capture began, which do not count. */
    this.captureHeld = null;
    /** The key that finished a remap, whose release is not the guest's. */
    this.swallowUp = null;
    this.consoleFocused = false;
    /** Whether the picture has focus, which is what lets keys reach a PC. */
    this.screenFocused = false;
    /** Keysyms currently down, so losing focus can release every one. */
    this.keysDown = new Set();
    this.consoleText = "";
    // Whether the pane's last byte was a CR: `decodeGuest`'s memory between reads.
    this.consoleLine = { cr: false };

    // Loop bookkeeping. All plain numbers, none of it reactive.
    this.pending = 0;
    this.last = 0;
    this.drawn = 0;
    this.fpsAt = 0;
    this.consoleAt = 0;
    this.consoleDirty = false;
    this.fps = 0;
    this.raf = 0;

    /** Everything the UI is told. Replaced wholesale by `on()`. */
    this.hooks = {
      stats: () => {},
      console: () => {},
      status: () => {},
      buttons: () => {},
      // The connected gamepads changed: `[{ index, name, port, standard }]`.
      gamepads: () => {},
      // A page shortcut was pressed: "save", "load", "slot-prev", "slot-next".
      hotkey: () => {},
    };
  }

  /** Subscribe. One listener per channel is all a single page needs. */
  on(hooks) {
    Object.assign(this.hooks, hooks);
  }

  /**
   * Take a new set of settings: the key and gamepad maps the loop reads.
   *
   * A plain object — `App.vue` hands over a deep copy of its reactive one, so
   * the per-frame lookups never go through a Proxy. Called when the visitor
   * changes a map — not for the other settings, because taking new maps
   * releases every key held.
   */
  configure(settings) {
    this.settings = settings;
    this.remap();
  }

  /** Rebuild the flat lookup tables for the family that is running. */
  remap() {
    this.keyMap = keyTable(this.settings, this.family);
    this.padMap = padTable(this.settings, this.family);
    // A key held across a remap may no longer mean what it did. Let go of
    // everything rather than leave a button down that no key now releases.
    this.keyHeld = 0;
    this.apply();
  }

  // -- boot ------------------------------------------------------------------

  /**
   * Fetch and instantiate the module, then read its catalog.
   *
   * The catalog is a property of the `.wasm` that was fetched, not of rsemu: a
   * machine is a feature set, so a build compiled `--features wasm` alone
   * honestly reports zero machines. Nothing here hard-codes a machine list.
   */
  async load(url = "./rsemu.wasm") {
    this.emu = await Rsemu.load(url);
    this.version = this.emu.version();
    if (this.emu.echo(0xdeadbeef) !== 0xdeadbeef) {
      throw new Error("the module loaded but does not run correctly");
    }
    this.machines = this.emu.machines();
    return this.machines;
  }

  /** Hand the loop the canvas to draw on. A DOM node, never a ref's value. */
  attach(canvas) {
    this.canvas = canvas;
    this.ctx = canvas ? canvas.getContext("2d", { alpha: false }) : null;
  }

  /**
   * Build a machine and start running it.
   *
   * Two ways in, and the page picks between them rather than this file: an
   * image the visitor opened, or one of the images the module carries for this
   * machine — RSMON, the Woz Monitor, a board's own firmware — which is what
   * lets a first-time visitor press one button and be typing at a monitor.
   *
   * @param {object} entry a catalog entry from `load()`
   * @param {Uint8Array|null} image the media image, or null for none
   * @param {object|null} builtin one of `entry.builtins`, or null
   */
  boot(entry, image, builtin = null) {
    if (builtin) this.emu.bootBuiltin(entry.index, builtin.index);
    else this.emu.boot(entry.index, entry.media ? image : null);
    this.machine = entry;
    this.builtin = builtin;
    this.family = familyOf(entry.name);
    // Boot arrives from a click, which is the only moment a page is allowed to
    // start audio — so this is where the context is created, not on load.
    this.startSound();
    this.consoleText = "";
    this.consoleLine = { cr: false };
    this.hooks.console("");
    this.keysDown.clear();
    this.keyHeld = 0;
    this.touchHeld = 0;
    this.padHeld = [0, 0];
    // The module cleared both ports when it booted; force a resend anyway.
    this.sent = [-1, -1];
    // A Game Boy folds every pad onto one port, so who is where may change.
    this.gamepadSig = "";
    this.remap();

    if (this.canvas) {
      this.canvas.width = this.emu.width || 256;
      this.canvas.height = this.emu.height || 240;
      // A fresh canvas is transparent black; with `alpha: false` that reads as
      // black anyway, but be explicit so a paused boot shows a real screen.
      this.ctx.fillStyle = "#000";
      this.ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
    }

    this.pending = 0;
    this.drawn = 0;
    this.last = performance.now();
    this.fpsAt = this.last;
    this.paused = false;
    this.draw();
    this.pushStats();
    this.start();
  }

  /**
   * Put an image in a media slot for the *next* boot, alongside whatever that
   * boot binds itself.
   *
   * This is what lets `pc-at` come up on the BIOS the module carries with a
   * diskette the visitor opened in the drive — two slots, one boot.
   */
  stageMedia(entry, slot, image) {
    this.emu.stageMedia(entry.index, slot.index, image);
  }

  /** Forget every staged image. The page does this when the machine changes. */
  clearMedia() {
    if (this.emu) this.emu.clearMedia();
  }

  shutdown() {
    // The loop keeps going with nothing to run: it is also what notices a
    // gamepad being plugged in, and that should not wait for the next boot.
    this.speaker.silence();
    if (this.emu) this.emu.shutdown();
    this.machine = null;
    this.builtin = null;
    this.family = null;
    this.keyHeld = 0;
    this.touchHeld = 0;
    this.padHeld = [0, 0];
    this.hooks.buttons(0);
    this.paused = true;
    this.keysDown.clear();
    this.screenFocused = false;
    this.consoleText = "";
    this.consoleLine = { cr: false };
    this.hooks.console("");
    this.pushStats();
  }

  // -- transport -------------------------------------------------------------

  get running() {
    return Boolean(this.emu && this.emu.running);
  }

  get hasVideo() {
    return Boolean(this.emu && this.emu.hasVideo);
  }

  get hasConsole() {
    return Boolean(this.emu && this.emu.hasConsole);
  }

  get hasPad() {
    return Boolean(this.emu && this.emu.hasPad);
  }

  /**
   * Whether this machine takes *keys* rather than characters.
   *
   * A PC does and a monitor does not: `pc.kbc`'s port carries set-2 scan
   * codes. No machine in this build answers yes to both, so the page shows a
   * terminal pane for a console and a focusable picture for a keyboard — but
   * they are two questions and nothing forbids a board answering both.
   */
  get hasKeyboard() {
    return Boolean(this.emu && this.emu.hasKeyboard);
  }

  /** The picture's shape right now, or zeros when there is no picture. */
  get width() {
    return this.hasVideo ? this.emu.width : 0;
  }

  get height() {
    return this.hasVideo ? this.emu.height : 0;
  }

  start() {
    if (this.raf) return;
    this.last = performance.now();
    this.fpsAt = this.last;
    this.raf = requestAnimationFrame(this.tick);
  }

  stop() {
    if (this.raf) cancelAnimationFrame(this.raf);
    this.raf = 0;
  }

  pause() {
    this.paused = true;
    // The playhead is a real-time position; leaving it where it was would
    // schedule the first block after the pause somewhere in the past.
    this.speaker.silence();
    this.pushStats();
  }

  resume() {
    if (!this.running) return;
    this.startSound();
    this.paused = false;
    this.pending = 0;
    this.last = performance.now();
    this.fpsAt = this.last;
    this.drawn = 0;
    this.pushStats();
  }

  /**
   * Advance exactly one video frame while paused.
   *
   * A frame is the finest step the ABI offers — `rsemu_run_frame` is the only
   * advance export — so this is a frame-step, not an instruction-step, and the
   * button says so.
   */
  step() {
    if (!this.running) return;
    this.paused = true;
    try {
      if (this.emu.runFrame()) this.draw();
    } catch (e) {
      this.fail(e);
      return;
    }
    // A single frame while paused is 16 ms of audio nobody asked for. Discard
    // it rather than clicking; the queue must not grow either way.
    this.emu.audioConsume(this.emu.audioFrames());
    this.pumpConsole(true);
    this.pushStats(true);
  }

  reset() {
    this.emu.reset();
    this.pushStats(true);
  }

  // -- the loop --------------------------------------------------------------

  // An arrow so it can be handed to requestAnimationFrame unbound.
  tick = (now) => {
    this.raf = requestAnimationFrame(this.tick);
    // Before the pause check: a pad plugged in while paused should still show
    // up in the panel, and a remap waits on a button whether or not the
    // machine is running.
    this.pollGamepads();
    if (!this.running || this.paused) return;

    // Virtual time chases real time in whole frames, paced by the machine's
    // own frame period — an NTSC NES frame is 16 639 356 ns and a PAL one is
    // not, and neither is the 16.67 ms a display would assume.
    const owed = owedFrames(this.pending, now - this.last, this.emu.frameMs());
    this.last = now;
    this.pending = owed.pending;
    const frames = owed.frames;
    if (frames <= 0) return;

    let drew = false;
    try {
      drew = this.emu.runFrames(frames) > 0;
    } catch (e) {
      this.fail(e);
      return;
    }
    if (drew) {
      this.draw();
      this.drawn += 1;
    }

    // After the machine has run, not before: the frames scheduled here are the
    // ones it just produced. `push` drops them when the speaker is off, so a
    // muted tab never accumulates a backlog.
    this.speaker.push(this.emu);

    this.pumpConsole(false, now);

    if (now - this.fpsAt > FPS_WINDOW_MS) {
      this.fps = Math.round((this.drawn * 1000) / (now - this.fpsAt));
      this.drawn = 0;
      this.fpsAt = now;
      this.pushStats();
    }
  };

  /**
   * Blit the current framebuffer.
   *
   * `imageData()` is a view over the module's memory rather than a copy — the
   * pixels are laid out as RGBA for exactly this call — so it is rebuilt every
   * time: a wasm memory that grows detaches every existing view.
   *
   * The canvas is resized when the guest changes the picture's shape, which is
   * not hypothetical: a Master System's mode 4 has 192, 224 and 240 lines and a
   * game may switch between them. Assigning a canvas's width or height clears
   * it, so this is guarded rather than done every frame.
   */
  draw() {
    if (!this.ctx) return;
    const image = this.emu.imageData();
    if (!image) return;
    if (this.canvas.width !== image.width || this.canvas.height !== image.height) {
      this.canvas.width = image.width;
      this.canvas.height = image.height;
      this.pushStats();
    }
    this.ctx.putImageData(image, 0, 0);
  }

  /** Drain guest console output into the pane, batched so Vue is not spammed. */
  pumpConsole(force, now = performance.now()) {
    if (!this.hasConsole) return;
    const bytes = this.emu.consoleRead();
    if (bytes.length > 0) {
      this.consoleText += decodeGuest(bytes, this.consoleLine);
      if (this.consoleText.length > CONSOLE_LIMIT) {
        this.consoleText = this.consoleText.slice(-CONSOLE_TRIM);
      }
      this.consoleDirty = true;
    }
    if (this.consoleDirty && (force || now - this.consoleAt > CONSOLE_FLUSH_MS)) {
      this.consoleDirty = false;
      this.consoleAt = now;
      this.hooks.console(this.consoleText);
    }
  }

  /** Hand the UI a fresh snapshot of everything worth showing. */
  pushStats(force = false) {
    if (!this.emu) return;
    this.hooks.stats({
      running: this.running,
      paused: this.paused,
      fps: this.paused ? 0 : (this.fps ?? 0),
      frame: this.running ? this.emu.frameSerial() : 0,
      seconds: this.running ? this.emu.nowNs() / 1e9 : 0,
      hash: this.running ? this.emu.stateHash() : "—",
      width: this.running ? this.emu.width : 0,
      height: this.running ? this.emu.height : 0,
      framePeriodMs: this.running ? this.emu.frameMs() : 0,
      hasAudio: Boolean(this.emu && this.running && this.emu.hasAudio),
      sound: this.soundOn,
      soundRate: this.speaker.rate,
      // Frames the *host* could not keep up with. Not machine state: the guest
      // ran identically either way, which is the whole point of the seam.
      audioDropped: this.running ? this.emu.audioDropped() : 0,
      force,
    });
  }

  fail(e) {
    this.paused = true;
    this.hooks.status({ text: String(e?.message ?? e), error: true });
    this.pushStats(true);
  }

  // -- sound -------------------------------------------------------------------

  /** Whether sound is actually coming out. */
  get soundOn() {
    return this.speaker.playing;
  }

  /** Whether this browser can play any at all. */
  get soundSupported() {
    return audioSupported();
  }

  /**
   * Start the audio context and tell rsemu what rate it runs at.
   *
   * Idempotent, and safe to call when the visitor has muted: it does nothing.
   * **It must be reached from a user gesture** — boot, resume or the sound
   * button — because a page may not start audio by itself.
   */
  startSound() {
    if (!this.soundWanted || !this.emu) return;
    if (!this.speaker.enable()) return;
    // The browser chose the rate; rsemu resamples to it, exactly, from the
    // console's own crystal. Say it after every enable, because a new context
    // may have a different one.
    if (this.speaker.rate > 0) this.emu.audioSetRate(this.speaker.rate);
  }

  /** Turn sound on or off. Call from a click. */
  toggleSound() {
    this.soundWanted = !this.soundWanted;
    if (this.soundWanted) this.startSound();
    else this.speaker.disable();
    this.pushStats(true);
    return this.soundWanted;
  }

  setVolume(value) {
    this.speaker.setVolume(value);
  }

  // -- save states -----------------------------------------------------------

  /** A snapshot. Nothing is uploaded: the bytes exist only in this tab. */
  save() {
    return this.emu.save();
  }

  restore(bytes) {
    this.emu.load(bytes);
    this.draw();
    this.pushStats(true);
  }

  // -- keyboard --------------------------------------------------------------

  /**
   * Install the global key handlers.
   *
   * Global rather than per-element because a d-pad that only works while the
   * canvas has focus is a d-pad that appears broken. Form controls keep their
   * keys — you must still be able to tab to the machine picker and use it —
   * and the console only takes characters while its own pane has focus, so
   * typing at an Apple 1 never fights the rest of the page. A PC's keyboard
   * follows the console's rule rather than the pad's, and for a stronger
   * reason: it wants Tab and the arrow keys, which are how the rest of this
   * page is navigated, so it only gets them while the *picture* has focus.
   */
  listen() {
    this.onKeyDown = (event) => this.key(event, true);
    this.onKeyUp = (event) => this.key(event, false);
    this.onBlur = () => this.releaseAll();
    addEventListener("keydown", this.onKeyDown);
    addEventListener("keyup", this.onKeyUp);
    addEventListener("blur", this.onBlur);
    // The Gamepad API is polled, once a frame, so the loop runs from here on
    // rather than from the first boot: a pad plugged in on the idle screen is
    // named in the panel straight away, and can be remapped before a game is.
    this.start();
  }

  unlisten() {
    removeEventListener("keydown", this.onKeyDown);
    removeEventListener("keyup", this.onKeyUp);
    removeEventListener("blur", this.onBlur);
    this.stop();
  }

  key(event, down) {
    // A remap in progress takes the next key, whatever it is aimed at: the
    // visitor has just clicked "press a key" and is doing exactly that.
    if (this.capturing?.kind === "key") {
      event.preventDefault();
      if (!down || event.repeat) return;
      // Its release is swallowed too: focus is on the button that started the
      // remap, and a Space coming up there would click it and start another.
      this.swallowUp = event.code;
      if (event.code === "Escape") return this.finishCapture(null);
      if (reservedKey(event.code)) return;
      return this.finishCapture(event.code);
    }
    if (this.swallowUp && this.swallowUp === event.code) {
      this.swallowUp = null;
      // A second press means the release went missing (focus moved away
      // mid-remap): it is an ordinary key again, so let it through.
      if (!down) {
        event.preventDefault();
        return;
      }
    }

    if (!this.running) return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;

    // The page's own shortcuts, which are function keys so that no game map
    // can collide with them (`settings.reservedKey` refuses to bind one). Not
    // while a PC's picture has focus: there the function keys are the guest's.
    const hotkey = HOTKEYS[event.code];
    if (hotkey && !(this.hasKeyboard && this.screenFocused) && !isTextControl(event.target)) {
      event.preventDefault();
      if (down && !event.repeat) this.hooks.hotkey(hotkey);
      return;
    }

    if (this.hasPad && !isFormControl(event.target)) {
      const bit = this.keyMap.get(event.code);
      if (bit !== undefined) {
        this.keyHeld = down ? this.keyHeld | bit : this.keyHeld & ~bit;
        this.apply();
        event.preventDefault();
        return;
      }
    }

    // A PC takes *keys*, and only while the picture has focus — the guest
    // wants Tab and the arrows, and a page that took them globally could not
    // be navigated. Both directions cross, because make and break codes are
    // what the wire carries: `hasKeyboard` is exactly the machines for which
    // that is true, and it is never true at the same time as `hasConsole`.
    if (this.hasKeyboard && this.screenFocused && !isFormControl(event.target)) {
      const sym = Rsemu.keysym(event.key);
      if (sym !== 0) {
        if (down) this.keysDown.add(sym);
        else this.keysDown.delete(sym);
        this.emu.key(sym, down);
        event.preventDefault();
      }
      return;
    }

    if (!down || !this.hasConsole || !this.consoleFocused) return;

    // A console machine gets characters, not scancodes. The device does the
    // rest: the Apple 1's keyboard is upper case with bit 7 strapped high, and
    // that belongs to the keyboard rather than to this page — see
    // `dev::apple1::pia`.
    let text = null;
    if (event.key.length === 1) text = event.key;
    else if (event.key === "Enter") text = "\r";
    else if (event.key === "Backspace") text = "\x7f";
    else if (event.key === "Escape") text = "\x1b";
    if (text !== null) {
      this.emu.consoleWrite(text);
      event.preventDefault();
    }
  }

  /** Press or release a button from the on-screen pad. */
  setButton(bit, down) {
    if (!this.running || !this.hasPad) return;
    this.touchHeld = down ? this.touchHeld | bit : this.touchHeld & ~bit;
    this.apply();
  }

  /** Everything held on controller 1, from every source at once. */
  get held() {
    return this.keyHeld | this.touchHeld | this.padHeld[0];
  }

  /**
   * Send each port its mask, if it changed. Keyboard, on-screen pad and the
   * first gamepad are OR-ed onto controller 1, so they work together; the
   * second gamepad is controller 2.
   */
  apply() {
    if (!this.emu || !this.running || !this.hasPad) return;
    const masks = [this.held, this.padHeld[1]];
    for (let port = 0; port < 2; port++) {
      if (masks[port] !== this.sent[port]) {
        this.emu.setButtons(port, masks[port]);
        this.sent[port] = masks[port];
      }
    }
    this.hooks.buttons(masks[0]);
  }

  /**
   * Read every gamepad and fold it into the controller ports.
   *
   * Pads take ports in the browser's index order: the first one connected is
   * controller 1 alongside the keyboard, the second is controller 2, and any
   * more are shown but not wired. A Game Boy has one matrix, so there every
   * pad is controller 1.
   */
  pollGamepads() {
    const pads = connected(this.safePads());
    const oneport = this.family === "gb";

    const sig = pads.map((p) => `${p.index}:${p.id}`).join("|") + (oneport ? "/1" : "/2");
    if (sig !== this.gamepadSig) {
      this.gamepadSig = sig;
      this.gamepads = pads.map((p, i) => ({
        index: p.index,
        name: padName(p),
        port: oneport ? 0 : i < 2 ? i : null,
        standard: p.mapping === "standard",
      }));
      this.hooks.gamepads(this.gamepads);
    }

    if (this.capturing?.kind === "pad") {
      const hit = firstPressed(pads);
      const key = hit ? `${hit.pad.index}:${hit.index}` : null;
      // A button that was already down when the capture began has to come up
      // first, or the press that started it could bind whatever was held.
      if (key && !this.captureHeld.has(key)) this.finishCapture(hit.index);
      else if (!key) this.captureHeld.clear();
      return;
    }

    const next = [0, 0];
    if (this.family) {
      pads.forEach((pad, i) => {
        const port = oneport ? 0 : i;
        if (port < 2) next[port] |= padMask(pad, this.padMap, DIRS);
      });
    }
    if (next[0] !== this.padHeld[0] || next[1] !== this.padHeld[1]) {
      this.padHeld = next;
      this.apply();
    }
  }

  /** `getGamepads()`, which some browsers throw from in an insecure context. */
  safePads() {
    try {
      return this.getGamepads();
    } catch {
      return [];
    }
  }

  // -- remapping --------------------------------------------------------------

  /**
   * Wait for the next key (`kind = "key"`) or gamepad button (`"pad"`), and
   * resolve with its `KeyboardEvent.code` or button index — or with null when
   * the visitor presses Escape or `cancelCapture` is called.
   *
   * While it waits, that input goes nowhere else: a key pressed to remap
   * Start must not also press Start.
   */
  capture(kind) {
    this.cancelCapture();
    this.releaseAll();
    // Whatever is down right now is not the answer.
    const held = new Set();
    for (const pad of connected(this.safePads())) {
      const count = pad.buttons?.length ?? 0;
      for (let i = 0; i < count; i++) if (pressed(pad, i)) held.add(`${pad.index}:${i}`);
    }
    this.captureHeld = held;
    return new Promise((resolve) => {
      this.capturing = { kind, resolve };
    });
  }

  cancelCapture() {
    if (this.capturing) this.finishCapture(null);
  }

  finishCapture(value) {
    const pending = this.capturing;
    this.capturing = null;
    this.captureHeld = null;
    pending?.resolve(value);
  }

  /** The picture as it is now, for a thumbnail. Null without one. */
  picture() {
    if (!this.running || !this.hasVideo) return null;
    return this.emu.imageData();
  }

  /** Losing focus must never leave a button — or a key — stuck down. */
  releaseAll() {
    this.keyHeld = 0;
    this.touchHeld = 0;
    // Nothing on the module's side can know the window went away, and a key
    // left down is a key genuinely held: the guest will repeat it forever.
    for (const sym of this.keysDown) this.emu?.key(sym, false);
    this.keysDown.clear();
    // A gamepad is not the window: what it holds is still held, and the next
    // poll says so. Only the sources that lost their focus let go.
    this.apply();
  }
}

/** True for the controls a function key could mean something in. */
function isTextControl(target) {
  if (!target || !target.tagName) return false;
  return ["INPUT", "SELECT", "TEXTAREA"].includes(target.tagName);
}

/**
 * Guest bytes as a host would show them.
 *
 * A 1970s console ends its lines with a bare carriage return and has no lower
 * case. Translating that is the backend's job — `host::terminal` does the same
 * thing for a real terminal — never the stream's.
 *
 * Three line endings, because this pane will eventually hold more than a 6502
 * monitor: a bare CR (an Apple 1, Wozmon), a bare LF (a 16550 with a Unix-ish
 * guest behind it), and CRLF (everything in between). A CR followed by an LF is
 * **one** newline, which is why the previous byte is remembered; dropping LF
 * outright, which is what this did, would have printed a serial console as one
 * unbroken line the first time a board with a UART reached this page.
 *
 * It is remembered in `line`, which the caller keeps **across calls**: the pane
 * is fed one `consoleRead` at a time, and a guest printing through a UART has
 * its CR at the end of one read and its LF at the start of the next as often as
 * not. Remembering it only for the length of one call made each of those a
 * blank line. Omit `line` to decode one self-contained buffer.
 */
export function decodeGuest(bytes, line = { cr: false }) {
  let out = "";
  for (const byte of bytes) {
    const c = byte & 0x7f;
    if (c === 0x0d) out += "\n";
    else if (c === 0x0a) {
      if (!line.cr) out += "\n";
    } else if (c === 0x09) out += "\t";
    else if (c >= 0x20 && c < 0x7f) out += String.fromCharCode(c);
    line.cr = c === 0x0d;
  }
  return out;
}
