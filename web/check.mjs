#!/usr/bin/env node
// Verify the module the page loads, and the site that loads it, without a
// browser.
//
//   node web/check.mjs [path/to/rsemu.wasm] [path/to/cartridge.nes] [--site DIR]
//
// Three things a browser would find out the hard way, and one it cannot:
//
//   1. the module exports every symbol the glue calls, and imports nothing — a
//      module that loads but is missing a function fails silently at the
//      moment somebody clicks Boot;
//   2. the *built* site still asks for exactly those symbols, still fetches
//      ./rsemu.wasm, and references only assets that exist and only by
//      relative path — the site is published at /rsemu/ and served from / in
//      development, and an absolute asset URL is a 404 in one of the two;
//   3. the ABI works: boot a machine, run frames, take a save state, put it
//      back, read the console, and press a SNES pad's twelve buttons;
//   4. and the *picture* is a picture — the framebuffer is checked for more
//      than one distinct colour, which no export list can tell you.
//
// Check 2 replaces the element-id cross-reference this file used to do against
// the hand-written index.html. Single-file components have no stable element
// ids to cross-reference, but the thing that check was really protecting — the
// page and the module drifting apart without anyone noticing — is protected
// better by reading the built bundle, because that is the artifact that ships.
//
// It is deliberately runnable under node or deno, with no dependencies, so CI
// can gate on it the way it already gates on the export section.

import { readFileSync, existsSync, statSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join, resolve } from "node:path";
import { Rsemu } from "./src/rsemu.js";

const here = dirname(fileURLToPath(import.meta.url));

const argv = process.argv.slice(2);
const siteFlag = argv.indexOf("--site");
const siteArg = siteFlag >= 0 ? argv.splice(siteFlag, 2)[1] : null;
// The `jit-wasm` build is a *different* module from the one the page ships:
// the demo has no RISC-V board and no reason to carry a code generator, and
// the JIT harness has no reason to carry six consoles. `scripts/check.sh wasm`
// builds both and passes this one here.
const jitFlag = argv.indexOf("--jit");
const jitArg = jitFlag >= 0 ? argv.splice(jitFlag, 2)[1] : null;
const positional = argv.filter((a) => !a.startsWith("--"));

const wasmPath = positional[0] ?? "target/wasm32-unknown-unknown/release/rsemu.wasm";
const romPath = positional[1] ?? process.env.RSEMU_NES_TEST_ROM ?? null;
// Without --site, fall back to web/dist when it happens to be there, so a
// local `node web/check.mjs` after a build gets the site checks for free.
const sitePath = siteArg ?? (existsSync(join(here, "dist", "index.html")) ? join(here, "dist") : null);

let failures = 0;
const ok = (what) => console.log(`  ok   ${what}`);
const bad = (what) => {
  failures += 1;
  console.log(`  FAIL ${what}`);
};
const check = (cond, what) => (cond ? ok(what) : bad(what));

// ---------------------------------------------------------------------------
// 1. The module's own sections
// ---------------------------------------------------------------------------

const wasm = readFileSync(wasmPath);
console.log(`${wasmPath}: ${wasm.length} bytes`);
check(wasm.subarray(0, 4).toString("latin1") === "\0asm", "is a wasm module");

/** Minimal section walk: exports (id 7) and imports (id 2). */
function sections(bytes) {
  let i = 8;
  const uleb = () => {
    let r = 0,
      s = 0;
    for (;;) {
      const b = bytes[i++];
      r |= (b & 0x7f) << s;
      s += 7;
      if (!(b & 0x80)) return r;
    }
  };
  const exports = new Set();
  const imports = [];
  while (i < bytes.length) {
    const id = bytes[i++];
    const size = uleb();
    const end = i + size;
    if (id === 7) {
      for (let n = uleb(); n > 0; n--) {
        const len = uleb();
        exports.add(bytes.subarray(i, i + len).toString("utf8"));
        i += len;
        i += 1; // kind
        uleb(); // index
      }
    } else if (id === 2) {
      // Every import, not just the first: the module used to import nothing,
      // so a walk that stopped at one was enough to say so. A `jit-wasm` build
      // imports three, and "which three" is the check that matters.
      // Descriptors are core specification §5.5.5.
      const limits = () => {
        const flag = bytes[i++];
        uleb(); // min
        if (flag & 0x01) uleb(); // max
      };
      for (let n = uleb(); n > 0; n--) {
        const ml = uleb();
        const module = bytes.subarray(i, i + ml).toString("utf8");
        i += ml;
        const nl = uleb();
        const name = bytes.subarray(i, i + nl).toString("utf8");
        i += nl;
        imports.push(`${module}.${name}`);
        const kind = bytes[i++];
        if (kind === 0x00) uleb(); // typeidx
        else if (kind === 0x01) (i++, limits()); // reftype, then limits
        else if (kind === 0x02) limits();
        else if (kind === 0x03) i += 2; // valtype, mutability
        else {
          i = end; // an import kind this walk does not know: stop cleanly
          break;
        }
      }
    }
    i = end;
  }
  return { exports, imports };
}

const { exports, imports } = sections(wasm);
console.log(`  ${exports.size} exports, ${imports.length} imports`);

// What the glue actually calls, read out of the glue rather than duplicated
// here — a list maintained by hand is a list that goes stale.
const glue = readFileSync(join(here, "src", "rsemu.js"), "utf8");
const wanted = new Set([...glue.matchAll(/\bthis\.e\.(\w+)/g)].map((m) => m[1]));
check(wanted.size > 20, `rsemu.js calls ${wanted.size} exports`);
for (const name of [...wanted].sort()) {
  if (!exports.has(name)) bad(`export missing: ${name}`);
}
check(
  [...wanted].every((n) => exports.has(n)),
  "every export the page calls exists",
);
// The page passes `{}`, so the demo module must ask for nothing. A `jit-wasm`
// build is the one exception and it is an exact list: those three are the
// browser embedder (§1c below), and anything else arriving here is a
// dependency that crept in.
const JIT_IMPORTS = ["rsemu.jit_compile", "rsemu.jit_enter", "rsemu.jit_release"];
check(
  imports.every((n) => JIT_IMPORTS.includes(n)),
  imports.length === 0
    ? "the module imports nothing (the page passes {})"
    : `the module imports only the JIT embedder (${imports.join(", ")})`,
);

// ---------------------------------------------------------------------------
// 1b. The built site
// ---------------------------------------------------------------------------
//
// There is still no DOM here, so this cannot prove the page *behaves*. It can
// prove the things that silently half-work in a browser: a bundle that no
// longer talks to this ABI, an asset that did not get emitted, an absolute URL
// that only resolves at the domain root, and a .wasm that the bundler mangled
// or the assembly step forgot.

if (!sitePath) {
  console.log(
    "  SKIP the built site — pass --site DIR (or run `npm run build` in web/ first).\n" +
      "       Both CI workflows always pass it, so it is never skipped where it matters.",
  );
} else {
  const site = resolve(sitePath);
  console.log(`site: ${site}`);
  const indexPath = join(site, "index.html");
  check(existsSync(indexPath), "the site has an index.html");
  const html = existsSync(indexPath) ? readFileSync(indexPath, "utf8") : "";

  check(html.includes('id="app"'), "index.html has the mount point Vue asks for");
  check(
    !html.includes("/src/main.js"),
    "index.html is built, not the raw Vite entry (no /src/main.js)",
  );

  // Every local URL the document names must exist on disk, and must be
  // relative: the site lives at https://rsemu.github.io/rsemu/, so a leading
  // slash points at someone else's site root.
  const refs = [...html.matchAll(/\b(?:src|href)="([^"]+)"/g)]
    .map((m) => m[1])
    .filter((u) => !/^(?:https?:|data:|mailto:|#)/.test(u));
  check(refs.length > 0, `index.html references ${refs.length} local assets`);
  for (const url of refs) {
    if (url.startsWith("/")) {
      bad(`absolute asset URL "${url}" — it would 404 under the /rsemu/ subpath`);
    } else if (!existsSync(join(site, url))) {
      bad(`index.html references ${url}, which the site does not contain`);
    }
  }
  check(
    refs.every((u) => !u.startsWith("/") && existsSync(join(site, u))),
    "every asset it references is relative and present",
  );

  // The module has to sit next to index.html under exactly that name, because
  // the page fetches "./rsemu.wasm" and nothing rewrites it.
  const siteWasm = join(site, "rsemu.wasm");
  check(existsSync(siteWasm), "rsemu.wasm sits beside index.html");
  if (existsSync(siteWasm)) {
    const shipped = readFileSync(siteWasm);
    check(
      shipped.length === wasm.length && shipped.equals(wasm),
      "and it is byte-identical to the module checked above",
    );
    check(
      shipped.subarray(0, 4).toString("latin1") === "\0asm",
      "the bundler passed the .wasm through untouched",
    );
  }

  // The bundle is the artifact that ships, so ask *it* what ABI it speaks.
  // Property accesses survive minification, which is what makes this work.
  const scripts = refs.filter((u) => u.endsWith(".js"));
  check(scripts.length > 0, "the site ships a script bundle");
  const bundle = scripts.map((u) => readFileSync(join(site, u), "utf8")).join("\n");
  const called = new Set([...bundle.matchAll(/\brsemu_\w+/g)].map((m) => m[0]));
  console.log(`  the bundle names ${called.size} rsemu_* exports`);
  // `memory` is the one export that is not a function and not prefixed, so it
  // is checked by the shape of its only use rather than by name.
  const abi = [...wanted].filter((n) => n.startsWith("rsemu_")).sort();
  for (const name of abi) {
    if (!called.has(name)) bad(`the built bundle no longer calls ${name}`);
  }
  check(abi.every((n) => called.has(n)), `the built bundle calls all ${abi.length} of them`);
  check(bundle.includes(".memory.buffer"), "and still reads the module's exported memory");
  for (const name of [...called].sort()) {
    if (!exports.has(name)) bad(`the built bundle calls ${name}, which the module does not export`);
  }
  check(
    [...called].every((n) => exports.has(n)),
    "and calls nothing the module does not export",
  );
  check(bundle.includes("./rsemu.wasm"), "the bundle fetches ./rsemu.wasm relative to the page");

  const css = refs.filter((u) => u.endsWith(".css"));
  check(css.length > 0, "the site ships a stylesheet");
  const bytes = refs.reduce((n, u) => n + statSync(join(site, u)).size, 0);
  console.log(`  ${refs.length} assets, ${(bytes / 1024).toFixed(1)} KiB before the module`);
}

// ---------------------------------------------------------------------------
// 1c. The WebAssembly JIT, under this engine
// ---------------------------------------------------------------------------
//
// `src/jit/wasm/` lowers an IR block to a complete `WebAssembly.Module`.
// Everywhere else in the tree the only thing that runs one is
// `jit::wasm::exec`, a wasm interpreter written from the core specification —
// so every other test in this project proves the modules are *correct* and
// none of them proves they are *worth emitting*. That needs an engine that
// compiles them, and this is the only harness that has one.
//
// Three things are asked, in the order they can fail:
//
//   1. the module declares exactly the three `rsemu.jit_*` imports and the
//      four `rsemu_jit_*` exports `docs/techniques/wasm-jit.md` specifies, and
//      instantiates against `web/src/jit.js`;
//   2. a guest run under `engine = "jit-wasm"` hashes identically to the same
//      guest under `engine = "interp"` — with a count beside it saying blocks
//      really did run inside modules this engine compiled, because a hash that
//      matched by falling back to the interpreter would prove nothing;
//   3. how long each took.
//
// Node rather than a headless browser. The difference is nil for what is
// measured here: `WebAssembly.Module`, `Instance` and `Memory` are the *JS
// API* recommendation, which node implements through the same V8 that Chrome
// does, and nothing in this path touches the *Web* API half (no streaming
// compilation, no `fetch`, no worker, no `SharedArrayBuffer`). What it does
// not cover is a browser's own tiering policy and memory pressure, which are
// exactly the things a synthetic loop would not measure honestly anyway.

{
  const jitPath = jitArg ?? (imports.includes("rsemu.jit_compile") ? wasmPath : null);
  if (!jitPath) {
    console.log(
      "\n  SKIP the wasm JIT — pass --jit PATH to a build with `jit-wasm,cpu-riscv-lift`.\n" +
        "       `scripts/check.sh wasm` and the CI `wasm` job always pass it.",
    );
  } else {
    console.log(`\njit: ${jitPath}`);
    const jitWasm = readFileSync(jitPath);
    const jit = sections(jitWasm);

    const wantImports = ["rsemu.jit_compile", "rsemu.jit_enter", "rsemu.jit_release"];
    for (const name of wantImports) {
      if (!jit.imports.includes(name)) bad(`the JIT build does not import ${name}`);
    }
    check(
      wantImports.every((n) => jit.imports.includes(n)),
      `it imports all three of ${wantImports.join(", ")}`,
    );
    check(
      jit.imports.every((n) => wantImports.includes(n)),
      `and nothing else (${jit.imports.join(", ") || "none"})`,
    );
    const wantExports = [
      "rsemu_jit_enable",
      "rsemu_jit_slot",
      "rsemu_jit_load",
      "rsemu_jit_store",
      "rsemu_jit_note",
      "rsemu_jit_guest_run",
      "rsemu_jit_guest_stat",
      "memory",
    ];
    for (const name of wantExports) {
      if (!jit.exports.has(name)) bad(`the JIT build does not export ${name}`);
    }
    check(
      wantExports.every((n) => jit.exports.has(n)),
      `and exports all ${wantExports.length} the embedder needs`,
    );

    const { instantiateWithJit } = await import("./src/jit.js");
    const jitInstance = await instantiateWithJit(jitWasm);
    const j = jitInstance.exports;
    check(j.rsemu_jit_enable() === 1, "the browser embedder installs");

    // Three engines over the same guest and the same span. `interp` is the
    // oracle; `jit` is the portable IR backend, here because a disagreement
    // between it and `interp` would be a finding about the lifter rather than
    // about this backend and it is worth being able to tell them apart.
    const QUANTA = 2000;
    const BUDGET = 20000n;
    const run = (engine) => {
      const started = process.hrtime.bigint();
      const hash = j.rsemu_jit_guest_run(engine, QUANTA, BUDGET);
      const ns = process.hrtime.bigint() - started;
      return {
        hash,
        ms: Number(ns) / 1e6,
        blocks: j.rsemu_jit_guest_stat(0),
        compiled: j.rsemu_jit_guest_stat(1),
        instantiated: j.rsemu_jit_guest_stat(3),
        embedded: j.rsemu_jit_guest_stat(4),
        retired: j.rsemu_jit_guest_stat(5),
        instret: j.rsemu_jit_guest_stat(7),
      };
    };

    // A warm-up of each, discarded: V8 tiers up rsemu's own module while this
    // runs, and a first-call number would be a measurement of that rather than
    // of the backend. Small enough to cost little and large enough to reach
    // the optimising tier.
    for (const engine of [0, 1, 3]) j.rsemu_jit_guest_run(engine, 200, 2000n);

    const interp = run(0);
    const portable = run(1);
    const hosted = run(3);

    check(hosted.hash === interp.hash, "jit-wasm hashes what the interpreter hashes");
    check(portable.hash === interp.hash, "and so does the portable IR backend");
    check(
      hosted.instantiated > 0n,
      `this engine compiled ${hosted.instantiated} of the modules it was offered`,
    );
    check(
      hosted.embedded > 0n && hosted.embedded === hosted.compiled,
      `and ran every one of ${hosted.compiled} compiled blocks inside one ` +
        `(${hosted.embedded} entered)`,
    );
    check(interp.embedded === 0n, "while the interpreter entered none, as it must");

    // The number ROADMAP.md §11.4 asks for. Printed rather than asserted: a
    // gate on a wall-clock ratio is a gate on whoever's runner is busiest, and
    // the determinism checks above are the ones that must not flake.
    const rate = (r) => (Number(r.instret) / (r.ms * 1000)).toFixed(1);
    console.log(
      `  ${QUANTA} quanta x ${BUDGET} ticks, ${hosted.instret} guest instructions:`,
    );
    for (const [name, r] of [
      ["interp  ", interp],
      ["jit     ", portable],
      ["jit-wasm", hosted],
    ]) {
      const x = (interp.ms / r.ms).toFixed(2);
      console.log(`    ${name}  ${r.ms.toFixed(0).padStart(6)} ms   ${x}x   ${rate(r)} Minsn/s`);
    }
    ok(`jit-wasm is ${(interp.ms / hosted.ms).toFixed(2)}x the interpreter in this engine`);
  }
}

// ---------------------------------------------------------------------------
// 2. The ABI, exercised
// ---------------------------------------------------------------------------

const { instance } = await WebAssembly.instantiate(wasm, {});
const emu = new Rsemu(instance);

console.log(`  build: ${emu.version()}`);
check(emu.echo(0xdeadbeef) === 0xdeadbeef, "echo round-trips");

const machines = emu.machines();
console.log(`  machines: ${machines.map((m) => m.name).join(", ") || "(none)"}`);
if (machines.length === 0) {
  // The `--features wasm` build is the boundary and nothing else, and it is
  // the one CI compiles every commit. Everything above still applies to it;
  // there is simply no machine to run, which the page also says out loud.
  ok("boundary-only build: exports and ABI check out, no machines to run");
  console.log(
    failures === 0
      ? "\nall checks passed (build --features demo for the machines)"
      : `\n${failures} check(s) failed`,
  );
  process.exit(failures === 0 ? 0 : 1);
}

const nes = machines.find((m) => m.name.startsWith("nes"));
const apple1 = machines.find((m) => m.name === "apple1");
const gameboy = machines.find((m) => m.name === "gameboy");
const sms = machines.find((m) => m.name.startsWith("sms"));
const snes = machines.find((m) => m.name === "snes-ntsc");
const snesPal = machines.find((m) => m.name === "snes-pal");

if (nes) {
  const image = romPath ? new Uint8Array(readFileSync(romPath)) : minimalNrom();
  emu.boot(nes.index, image);
  check(emu.running, "the NES boots");
  check(emu.hasVideo, "it has a picture");
  check(emu.width === 256 && emu.height === 240, "256x240");

  let drawn = 0;
  for (let i = 0; i < 120; i++) if (emu.runFrame()) drawn++;
  check(drawn > 100, `${drawn} of 120 frames produced a picture`);

  const pixels = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  const colours = new Set();
  for (let i = 0; i < pixels.length; i += 4) {
    colours.add((pixels[i] << 16) | (pixels[i + 1] << 8) | pixels[i + 2]);
  }
  check(pixels.every((b, i) => i % 4 !== 3 || b === 255), "every pixel is opaque");
  console.log(`  ${colours.size} distinct colours in the last frame`);
  if (romPath) check(colours.size > 1, "a real cartridge draws more than one colour");

  // Sound. A headless check cannot listen, but it can prove there is something
  // to listen to and that listening changes nothing.
  check(emu.hasAudio, "it has an audio device");
  check(emu.audioChannels === 1, "mono, as an RP2A03 is");
  check(emu.audioSetRate(44100) && emu.audioRate === 44100, "the page can set the output rate");
  emu.audioConsume(emu.audioFrames());
  const before = emu.stateHash();
  emu.runFrames(30);
  const heard = emu.audioFrames();
  check(heard > 20000, `half a second produced ${heard} frames of audio at 44.1 kHz`);
  const pcm = emu.audioView(heard);
  check(
    pcm.every((v) => v >= -1 && v <= 1),
    "every sample is a normalised float in [-1, 1]",
  );
  check(emu.audioConsume(heard) === heard, "and the page drains what it copied");
  check(emu.audioDropped() === 0, "nothing was dropped");

  // The same thirty frames again with nobody reading the queue: the state hash
  // must be identical, or the audio path is moving guest state.
  emu.boot(nes.index, image);
  emu.runFrames(30);
  const ignored = emu.stateHash();
  emu.boot(nes.index, image);
  emu.audioSetRate(44100);
  emu.runFrames(30);
  let queued = emu.audioFrames();
  emu.audioConsume(queued);
  check(emu.stateHash() === ignored, "the state hash does not depend on the audio path");
  check(before !== ignored, "and the machine did advance, so that was not a tautology");

  const hash = emu.stateHash();
  const state = emu.save();
  check(state.length > 0, `save state is ${state.length} bytes`);
  emu.runFrames(5);
  check(emu.stateHash() !== hash, "running changes the state hash");
  emu.load(state);
  check(emu.stateHash() === hash, "and loading the snapshot restores it");

  check(emu.hasPad, "the NES has controllers to press");
  emu.setButtons(0, Rsemu.BUTTONS.start | Rsemu.BUTTONS.a);
  check(emu.buttons(0) === (Rsemu.BUTTONS.start | Rsemu.BUTTONS.a), "buttons are recorded");
  console.log(`  state hash: ${hash}, ${(emu.nowNs() / 1e6).toFixed(1)} ms of virtual time`);
  emu.shutdown();
}

// The other two cartridge machines. Neither carries a built-in image — a
// cartridge is the visitor's to supply — so the picture is checked against a
// ROM generated right here, exactly as the NES's is. Nothing is vendored.
for (const [machine, image, label, shape] of [
  [gameboy, gameboy && minimalGb(), "Game Boy", [160, 144]],
  [sms, sms && minimalSms(), "Master System", [256, 192]],
]) {
  if (!machine) continue;
  emu.boot(machine.index, image);
  check(emu.running, `the ${label} boots`);
  check(emu.hasVideo, `the ${label} has a picture`);
  check(
    emu.width === shape[0] && emu.height === shape[1],
    `${label}: ${emu.width}x${emu.height}, wanted ${shape[0]}x${shape[1]}`,
  );

  let drawn = 0;
  for (let i = 0; i < 120; i++) if (emu.runFrame()) drawn++;
  check(drawn > 100, `${drawn} of 120 ${label} frames produced a picture`);

  const pixels = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  check(
    pixels.length === shape[0] * shape[1] * 4,
    `${label}: four bytes a pixel, which is what ImageData holds`,
  );
  check(
    pixels.every((b, i) => i % 4 !== 3 || b === 255),
    `${label}: every pixel is opaque`,
  );
  const colours = new Set();
  for (let i = 0; i < pixels.length; i += 4) {
    colours.add((pixels[i] << 16) | (pixels[i + 1] << 8) | pixels[i + 2]);
  }
  check(colours.size > 1, `${label}: ${colours.size} distinct colours, so it drew something`);

  check(emu.hasPad, `the ${label} has controllers to press`);
  emu.setButtons(0, Rsemu.BUTTONS.start | Rsemu.BUTTONS.a);
  check(
    emu.buttons(0) === (Rsemu.BUTTONS.start | Rsemu.BUTTONS.a),
    `${label}: buttons are recorded`,
  );
  emu.setButtons(0, 0);

  const hash = emu.stateHash();
  const state = emu.save();
  check(state.length > 0, `${label}: save state is ${state.length} bytes`);
  emu.runFrames(5);
  check(emu.stateHash() !== hash, `${label}: running changes the state hash`);
  emu.load(state);
  check(emu.stateHash() === hash, `${label}: and loading the snapshot restores it`);
  emu.shutdown();
}

// ---------------------------------------------------------------------------
// 2a. The SNES, and a pad with twelve buttons
// ---------------------------------------------------------------------------
//
// The cartridge is generated below (`minimalSnes`): its NMI handler waits for
// the automatic joypad read and writes JOY1 into CGRAM colour 0, the backdrop,
// so the **picture is the pad**. Pressing a button through the ABI and reading
// the colour back off the framebuffer proves the whole path — `rsemu_set_buttons`,
// `host::input`'s translation into the pad's B-first order, the S-CPU's
// serial read at $4218, and the S-PPU's output — with no peek export, and it
// proves X, Y, L and R survive the trip as well as the eight the other
// consoles share.

/** JOY1 as the S-CPU's auto-read leaves it, from an ABI mask (fullsnes, "SNES Controllers"). */
function joy1(mask) {
  const B = Rsemu.BUTTONS;
  const bit = (b, v) => (mask & b ? v : 0);
  const high =
    bit(B.b, 0x80) | bit(B.y, 0x40) | bit(B.select, 0x20) | bit(B.start, 0x10) |
    bit(B.up, 0x08) | bit(B.down, 0x04) | bit(B.left, 0x02) | bit(B.right, 0x01);
  const low = bit(B.a, 0x80) | bit(B.x, 0x40) | bit(B.l, 0x20) | bit(B.r, 0x10);
  return { high, low };
}

/** The backdrop `minimalSnes` paints for `mask`, as the RGB the adapter emits. */
function snesBackdrop(mask) {
  const { high, low } = joy1(mask);
  const c = high | ((low >> 1) << 8);
  const ch = (shift) => {
    const v = (c >> shift) & 31;
    return (v << 3) | (v >> 2);
  };
  return [ch(0), ch(5), ch(10)];
}

if (snes) {
  emu.boot(snes.index, minimalSnes());
  check(emu.running, "the SNES boots");
  check(emu.hasVideo, "the SNES has a picture");
  check(emu.width === 256 && emu.height === 224, `SNES: ${emu.width}x${emu.height}, wanted 256x224`);
  const periodMs = emu.frameMs();
  check(periodMs > 16.6 && periodMs < 16.7, `SNES: ${periodMs.toFixed(4)} ms a frame, from its own crystal`);

  let drawn = 0;
  for (let i = 0; i < 30; i++) if (emu.runFrame()) drawn++;
  check(drawn > 25, `${drawn} of 30 SNES frames produced a picture`);

  check(emu.hasAudio, "the SNES has an audio device");
  check(emu.audioChannels === 2, "stereo, as the S-DSP is");
  emu.audioConsume(emu.audioFrames());
  emu.runFrames(30);
  const heard = emu.audioFrames();
  check(heard > 20000, `half a second of SNES produced ${heard} stereo frames`);
  const pcm = emu.audioView(heard);
  check(pcm.length === heard * 2, "interleaved, two samples a frame");
  check(pcm.every((v) => v >= -1 && v <= 1), "every SNES sample is a normalised float");
  emu.audioConsume(heard);

  check(emu.hasPad, "the SNES has controllers to press");
  const B = Rsemu.BUTTONS;
  const px = () => {
    const p = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
    return [p[0], p[1], p[2]];
  };
  for (const [label, mask] of [
    ["nothing", 0],
    ["B", B.b],
    ["A and Start", B.a | B.start],
    ["X, Y, L and R", B.x | B.y | B.l | B.r],
    ["Select and the d-pad", B.select | B.up | B.down | B.left | B.right],
    ["all twelve", 0xfff],
  ]) {
    emu.setButtons(0, mask);
    emu.runFrames(3);
    const got = px();
    const want = snesBackdrop(mask);
    check(
      got.join() === want.join(),
      `SNES pad: ${label} reaches $4218 (backdrop ${got.join(",")}, wanted ${want.join(",")})`,
    );
  }
  check(emu.buttons(0) === 0xfff, "and the module records all twelve bits");
  // The whole frame is the backdrop, so one colour is right here.
  const frame = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  check(frame.length === 256 * 224 * 4, "SNES: four bytes a pixel");
  check(frame.every((b, i) => i % 4 !== 3 || b === 255), "SNES: every pixel is opaque");
  emu.setButtons(0, 0);

  const hash = emu.stateHash();
  const state = emu.save();
  check(state.length > 0, `SNES: save state is ${state.length} bytes`);
  emu.runFrames(5);
  check(emu.stateHash() !== hash, "SNES: running changes the state hash");
  emu.load(state);
  check(emu.stateHash() === hash, "SNES: and loading the snapshot restores it");
  emu.shutdown();
}

if (snesPal) {
  emu.boot(snesPal.index, minimalSnes());
  check(emu.running && emu.hasPad, "the PAL SNES boots on the same cartridge");
  const periodMs = emu.frameMs();
  check(periodMs > 19.9 && periodMs < 20.1, `PAL SNES: ${periodMs.toFixed(4)} ms a frame`);
  emu.runFrames(3);
  emu.setButtons(0, faceButtons());
  emu.runFrames(3);
  const p = emu.bytes(instance.exports.rsemu_frame_ptr(), 4);
  check(
    [p[0], p[1], p[2]].join() === snesBackdrop(faceButtons()).join(),
    "and its pad reaches the machine too",
  );
  emu.shutdown();
}

// ---------------------------------------------------------------------------
// 2a'. A battery save, kept across a fresh boot
// ---------------------------------------------------------------------------
//
// `minimalSnesBattery` is a cartridge whose header says ROM+RAM+battery and
// whose program reads SRAM byte 0, adds one and stores it in byte 1. So byte 1
// is what the game *saw*: 1 on a cartridge nothing was kept for, and one more
// than whatever was written back into byte 0 before the first frame. The
// round trip runs through the page's own `BatteryKeeper` (`src/battery.js`)
// with a map standing in for IndexedDB, which node has not got — so what is
// proved is the page's path, not a second copy of it written for the test.

if (snes) {
  const { BatteryKeeper, MAX_DIRTY_MS } = await import("./src/battery.js");
  const shelf = new Map();
  const store = {
    get: async (key) => shelf.get(key) ?? null,
    put: async (entry) => {
      const record = { ...entry, saved: Date.now() };
      shelf.set(entry.key, record);
      return record;
    },
    del: async (key) => shelf.delete(key),
  };
  const keeper = new BatteryKeeper(store);
  const cart = minimalSnesBattery();
  const id = { key: "snes-ntsc|battery-check", machine: "snes-ntsc", label: "check" };

  // First visit: nothing kept, the game finds zero and saves 1.
  emu.boot(snes.index, cart);
  const rams = emu.nvrams();
  check(
    rams.length === 1 && rams[0].name === "cart" && rams[0].len === 2048,
    `SNES battery: one RAM, ${JSON.stringify(rams)}`,
  );
  let got = keeper.attach(emu, id, await keeper.lookup(id.key));
  check(got.restored.length === 0, "SNES battery: a first boot restores nothing");
  emu.runFrames(2);
  let sram = emu.nvramRead(0);
  check(sram[0] === 0 && sram[1] === 1, `SNES battery: the game saved ${sram[1]}, wanted 1`);
  check(keeper.poll(0) === null, "SNES battery: a change is not filed while it may still be changing");
  await keeper.poll(1);
  check(shelf.get(id.key)?.rams.cart[1] === 1, "SNES battery: and is filed once it holds still");

  // Between visits the page would have nothing but storage. Change byte 0 in
  // the kept save, as a later play session would have, and boot afresh.
  shelf.get(id.key).rams.cart[0] = 0x41;
  emu.boot(snes.index, cart);
  check(emu.nvramRead(0)[1] === 0, "SNES battery: a fresh machine starts with zeroed cells");
  got = keeper.attach(emu, id, await keeper.lookup(id.key));
  check(got.restored.join() === "cart", "SNES battery: the kept save is written back before the first frame");
  emu.runFrames(2);
  sram = emu.nvramRead(0);
  check(sram[1] === 0x42, `SNES battery: the game read the kept save (saw ${sram[1] - 1}, wanted 0x41)`);

  // A change that never stops is still filed, after MAX_DIRTY_MS.
  emu.nvramWrite(0, new Uint8Array(2048).fill(7));
  keeper.poll(10);
  emu.nvramWrite(0, new Uint8Array(2048).fill(8));
  check(keeper.poll(11) === null, "SNES battery: still changing, still waiting");
  emu.nvramWrite(0, new Uint8Array(2048).fill(9));
  await keeper.poll(10 + MAX_DIRTY_MS);
  check(shelf.get(id.key).rams.cart[0] === 9, "SNES battery: a RAM that never settles is filed anyway");

  // Leaving: `flush` reads before the machine goes, so a shutdown loses nothing.
  emu.nvramWrite(0, new Uint8Array(2048).fill(3));
  const leaving = keeper.flush();
  emu.shutdown();
  await leaving;
  check(shelf.get(id.key).rams.cart[0] === 3, "SNES battery: a flush keeps the last write");

  // Isolation: another cartridge's key finds nothing, and a kept save of the
  // wrong size is left alone rather than truncated into the RAM.
  emu.boot(snes.index, cart);
  const other = { ...id, key: "snes-ntsc|another-cartridge" };
  got = keeper.attach(emu, other, await keeper.lookup(other.key));
  check(
    got.restored.length === 0 && emu.nvramRead(0).every((b) => b === 0),
    "SNES battery: a different cartridge never gets this one's save",
  );
  got = keeper.attach(emu, id, { key: id.key, rams: { cart: new Uint8Array(1024) } });
  check(got.refused.join() === "cart", "SNES battery: a save of another size is refused");
  let threw = false;
  try {
    emu.nvramWrite(0, new Uint8Array(2047));
  } catch {
    threw = true;
  }
  check(threw, "SNES battery: and the module refuses one too");

  // Erase clears the RAM and the shelf; import replaces both.
  keeper.attach(emu, id, await keeper.lookup(id.key));
  await keeper.erase();
  check(!shelf.has(id.key) && emu.nvramRead(0).every((b) => b === 0), "SNES battery: erase forgets it");
  const imported = new Uint8Array(2048);
  imported[0] = 0x10;
  await keeper.importFile(imported);
  emu.reset();
  emu.runFrames(2);
  check(emu.nvramRead(0)[1] === 0x11, "SNES battery: an imported .srm is what the game reads");
  check(keeper.exportFile()[0] === 0x10, "SNES battery: and export hands the raw RAM back");
  keeper.detach();
  emu.shutdown();

  // A cartridge with no battery has nothing to keep.
  emu.boot(snes.index, minimalSnes());
  check(emu.nvrams().length === 0, "SNES battery: none on a cartridge without one");
  emu.shutdown();
}

/** A, B, X and Y: the four a PAL check presses. */
function faceButtons() {
  const B = Rsemu.BUTTONS;
  return B.a | B.b | B.x | B.y;
}

if (apple1) {
  emu.boot(apple1.index, null);
  check(emu.running, "the Apple 1 boots with no file at all");
  check(emu.hasConsole, "it has a console");
  check(!emu.hasPad, "and no controllers, so the page draws none");
  emu.runFrames(30);
  let text = decode(emu.consoleRead());
  emu.consoleWrite("\r");
  emu.runFrames(30);
  text += decode(emu.consoleRead());
  check(text.length > 0, `the monitor says something (${JSON.stringify(text.slice(0, 40))})`);
  emu.shutdown();
}

// ---------------------------------------------------------------------------
// 2b. The images the module carries, and the machines that boot on them
// ---------------------------------------------------------------------------
//
// This is the headline claim of the page — "press one button and you are
// typing at a monitor" — so it is checked rather than asserted. Every built-in
// image every machine offers is booted with **nothing uploaded**: no
// `rsemu_input_reserve`, no file, no bytes crossing in at all.

const withImages = machines.filter((m) => m.builtins.length > 0);
console.log(
  `  built-in images: ${
    withImages.map((m) => `${m.name} [${m.builtins.map((b) => b.name).join(", ")}]`).join("; ") ||
    "(none)"
  }`,
);
check(withImages.length > 0, "at least one machine runs with no file at all");

for (const m of withImages) {
  for (const b of m.builtins) {
    check(Boolean(b.name && b.summary && b.slot), `${m.name}/${b.name} describes itself`);
    check(
      m.media.length === 0 || m.builtins.every((i) => i.slot.length > 0),
      `${m.name}/${b.name} names the slot it fills`,
    );
    emu.bootBuiltin(m.index, b.index);
    check(emu.running, `${m.name} boots on ${b.name} with nothing uploaded`);
    check(
      emu.hasVideo || emu.hasConsole,
      `${m.name} on ${b.name} has something to look at (video ${emu.hasVideo}, console ${emu.hasConsole})`,
    );
    if (emu.hasVideo) {
      // The ABI promises RGBA whatever the display adapter would rather
      // produce, and `ImageData` would tear the picture apart otherwise.
      check(
        instance.exports.rsemu_frame_len() === emu.width * emu.height * 4,
        `${m.name}'s framebuffer is four bytes a pixel`,
      );
      let drew = 0;
      for (let i = 0; i < 240; i++) if (emu.runFrame()) drew++;
      const px = emu.bytes(
        instance.exports.rsemu_frame_ptr(),
        instance.exports.rsemu_frame_len(),
      );
      const seen = new Set();
      for (let i = 0; i < px.length; i += 4) seen.add((px[i] << 16) | (px[i + 1] << 8) | px[i + 2]);
      check(drew > 0, `${m.name} on ${b.name} produced ${drew} frames`);
      check(px.every((v, i) => i % 4 !== 3 || v === 255), `${m.name}'s picture is opaque`);
      check(seen.size > 1, `${m.name} on ${b.name} drew ${seen.size} colours, not one flat one`);
    }
    emu.shutdown();
  }
}

// ---------------------------------------------------------------------------
// 2c. The PC/AT, posting on rsemu's own BIOS
// ---------------------------------------------------------------------------
//
// The other machines with a built-in image carry a *monitor*: a couple of
// hundred bytes of 6502 that the catalog holds as a `&'static [u8]`. This one
// carries **firmware**, assembled by the module for this board at the moment it
// is asked for (`fw::pcbios::image_for_machine`), and it is the only entry in
// the catalog that boots real firmware with nothing uploaded.
//
// There is no OCR here and no font table, so what is checked is the *shape* of
// a POST screen and the identity of glyphs across it: the `B` of "BIOS" on the
// banner is the same nine-by-sixteen block of ink as the `B` of "Booting.", and
// the two `o`s of "Booting." are each other. A machine that hung, or drew a
// test pattern, or scrolled, fails every one of them.

// A build with `machine-pc-at` but not `fw-pcbios` is legal and carries no
// image, so the board and the firmware are two separate questions here.
const pcat = machines.find((m) => m.name === "pc-at");
const pcbios = pcat?.builtins.find((b) => b.name === "rsemu-bios") ?? null;
if (pcat && !pcbios) {
  console.log("  SKIP pc-at is in this build without fw-pcbios, so it carries no firmware");
}
if (pcat && pcbios) {
  check(pcbios.slot === "bios", "pc-at carries rsemu's own BIOS, for the `bios` slot");
  emu.bootBuiltin(pcat.index, pcbios.index);
  check(emu.running, "the PC/AT boots on it with nothing uploaded at all");
  check(emu.hasVideo, "it has a picture");
  // `pc.kbc` opens a character port, and every byte on it is a raw AT scan
  // code rather than text — so it is a keyboard, not a console, and a page
  // that put a terminal pane in front of it would show an empty screen.
  check(!emu.hasConsole, "and no console: its one character port is a keyboard");
  check(!emu.hasPad, "and no controllers");
  check(emu.width === 720 && emu.height === 400, `VGA text: ${emu.width}x${emu.height}`);
  const periodMs = Number(instance.exports.rsemu_frame_period_ns()) / 1e6;
  check(
    periodMs > 14 && periodMs < 15,
    `${periodMs.toFixed(3)} ms a frame — the CRTC's own 70 Hz, not the 60 Hz fallback`,
  );

  for (let i = 0; i < 240; i++) emu.runFrame();

  const W = emu.width;
  const px = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  const ink = (x, y) => {
    const i = (y * W + x) * 4;
    return Boolean(px[i] | px[i + 1] | px[i + 2]);
  };
  /** One 9x16 text cell's ink, as a string — a glyph fingerprint. */
  const cell = (cx, cy) => {
    let bits = "";
    for (let y = 0; y < 16; y++) {
      for (let x = 0; x < 9; x++) bits += ink(cx * 9 + x, cy * 16 + y) ? "1" : "0";
    }
    return bits;
  };
  const rowHasInk = (cy) => {
    for (let cx = 0; cx < 80; cx++) if (cell(cx, cy).includes("1")) return true;
    return false;
  };

  check(rowHasInk(0) && rowHasInk(1) && rowHasInk(2), "three lines of POST output");
  // Row 3 is the cursor, which blinks, so it is deliberately not asserted on.
  let below = 0;
  for (let cy = 4; cy < 25; cy++) if (rowHasInk(cy)) below++;
  check(below === 0, "and nothing below them — it posted, it did not scroll");

  // "rsemu BIOS, ...K base, ...K extended" / "Booting." / "No bootable device."
  check(cell(6, 0) === cell(0, 1), "the B of BIOS is the B of Booting.");
  check(cell(1, 1) === cell(2, 1), "the two o's of Booting. are the same glyph");
  check(cell(1, 2) === cell(1, 1), "and so is the o of No");
  check(cell(0, 2) !== cell(0, 1), "N and B are not");
  check(cell(0, 0) !== cell(0, 1), "nor r and B");

  const hash = emu.stateHash();
  const state = emu.save();
  check(state.length > 0, `pc-at: save state is ${state.length} bytes`);
  emu.runFrames(5);
  check(emu.stateHash() !== hash, "pc-at: running changes the state hash");
  emu.load(state);
  check(emu.stateHash() === hash, "pc-at: and loading the snapshot restores it");
  console.log(`  state hash after POST: ${hash}`);
  emu.shutdown();
}

// ---------------------------------------------------------------------------
// 2f. The second bay, and the keyboard
// ---------------------------------------------------------------------------
//
// `rsemu_boot` binds one uploaded image to one slot, so until `rsemu_stage_media`
// existed a PC could be handed rsemu's own BIOS *or* a diskette and never both
// — which is the only interesting case, since the BIOS is the one the module
// carries. This is that path end to end: a diskette staged into the `floppy`
// slot, the firmware bound from the module, and the guest's own boot sector
// running.
//
// The assertion is the *negative* of the POST screen's last one above. With
// every drive empty the third line is "No bootable device.", so `cell(0, 2)`
// is an N. With a bootable diskette in the drive the BIOS jumps to `0000:7c00`
// and the sector's own `INT 10h` prints a `B` there — the same glyph as the
// `B` of "Booting." on the line above it. No font table, at either end.

if (pcat && pcbios) {
  // By name and not by count. The count was five when this was written and is
  // six since `feat(machine): give pc-at and q35 a CD-ROM on a media slot`, and
  // a board gaining a bay is not a regression in the page — while a board
  // losing the one this section fills is. So the assertion is the set this
  // file actually depends on, and anything past it is reported rather than
  // failed.
  const need = ["bios", "vgabios", "floppy"];
  const names = pcat.slots.map((s) => s.name);
  const floppy = pcat.slots.find((s) => s.name === "floppy");
  check(
    need.every((n) => names.includes(n)),
    `pc-at declares ${names.length} media slots (${names.join(", ")}), ` +
      `${need.join(", ")} among them`,
  );

  // 1.44 MB, and eleven bytes of real mode in the first sector: teletype a
  // `B` through the BIOS's own INT 10h, halt, and loop. Hand-encoded, because
  // a fixture assembled by the module under test would agree with itself.
  const diskette = new Uint8Array(1_474_560);
  diskette.set([0xb4, 0x0e, 0xb0, 0x42, 0xb7, 0x00, 0xcd, 0x10, 0xf4, 0xeb, 0xfe], 0);
  diskette[510] = 0x55;
  diskette[511] = 0xaa;

  emu.stageMedia(pcat.index, floppy.index, diskette);
  emu.bootBuiltin(pcat.index, pcbios.index);
  check(emu.running, "the PC/AT boots on the module's BIOS with a staged diskette");
  for (let i = 0; i < 240; i++) emu.runFrame();

  const W2 = emu.width;
  const px2 = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  const cell2 = (cx, cy) => {
    let bits = "";
    for (let y = 0; y < 16; y++) {
      for (let x = 0; x < 9; x++) {
        const i = ((cy * 16 + y) * W2 + cx * 9 + x) * 4;
        bits += px2[i] | px2[i + 1] | px2[i + 2] ? "1" : "0";
      }
    }
    return bits;
  };
  check(
    cell2(0, 2) === cell2(0, 1),
    "INT 19h found the diskette and its boot sector printed a B",
  );

  // The keyboard, which is the other half of what this board could not do.
  // A key it has, both directions; a key it has not, no bytes at all.
  check(emu.hasKeyboard, "and the PC has an AT keyboard to type at");
  check(!emu.hasConsole, "which is not a console: on this board they are opposites");
  check(emu.key(0x41, true) && emu.key(0x41, false), "A goes down and comes back up");
  check(!emu.key(0xdeadbeef, true), "a key this keyboard has not got puts nothing on the wire");
  check(Rsemu.keysym("a") === 0x61, "printable ASCII keysyms are their own character codes");
  check(Rsemu.keysym("Enter") === 0xff0d, "and the named ones are X11's");
  check(Rsemu.keysym("Unidentified") === 0, "a key with no keysym is refused rather than guessed");

  // Staging is checked against the machine that boots, not ignored.
  let refused = false;
  try {
    emu.stageMedia(pcat.index, 99, new Uint8Array(4));
  } catch {
    refused = true;
  }
  check(refused, "a slot index the machine has not got is refused");

  emu.clearMedia();
  emu.bootBuiltin(pcat.index, pcbios.index);
  for (let i = 0; i < 240; i++) emu.runFrame();
  const px3 = emu.bytes(instance.exports.rsemu_frame_ptr(), instance.exports.rsemu_frame_len());
  const cell3 = (cx, cy) => {
    let bits = "";
    for (let y = 0; y < 16; y++) {
      for (let x = 0; x < 9; x++) {
        const i = ((cy * 16 + y) * emu.width + cx * 9 + x) * 4;
        bits += px3[i] | px3[i + 1] | px3[i + 2] ? "1" : "0";
      }
    }
    return bits;
  };
  check(cell3(0, 2) !== cell3(0, 1), "and ejecting it puts No bootable device. back");
  emu.shutdown();
}

// And the one that is the whole point: Woz's monitor of 1976, answering in the
// browser build. The bytes it prints are the ones the Apple-1 Operation
// Manual's own listing holds at $FF00 — nobody at rsemu chose them — and
// `src/dev/wdc/tests.rs` asserts the same transcript one layer down.
const beneater = machines.find((m) => m.name === "beneater-6502");
const wozmon = beneater?.builtins.find((b) => b.name === "wozmon");
if (beneater && wozmon) {
  emu.bootBuiltin(beneater.index, wozmon.index);
  check(emu.running && emu.hasConsole, "beneater-6502 boots the Woz Monitor, nothing uploaded");
  emu.runFrames(30);
  check(decode(emu.consoleRead()) === "\\\n", "it greets with a backslash, as it did in 1976");
  emu.consoleWrite("FF00.FF0F\r");
  emu.runFrames(90);
  const dump = decode(emu.consoleRead());
  check(
    dump.includes("FF00: D8 58 A0 7F A9 1F 8D 03"),
    `examining $FF00 prints the manual's own bytes (${JSON.stringify(dump.slice(-30))})`,
  );
  emu.consoleWrite("0300: AA BB CC\r");
  emu.runFrames(90);
  emu.consoleWrite("0300.0302\r");
  emu.runFrames(90);
  check(
    decode(emu.consoleRead()).includes("0300: AA BB CC"),
    "and depositing three bytes reads them back",
  );
  console.log(`  state hash after the Wozmon session: ${emu.stateHash()}`);
  emu.shutdown();
}

// ---------------------------------------------------------------------------
// 3. The page's own driver
// ---------------------------------------------------------------------------
//
// `session.js` is the half of the page Vue does not own: the frame loop, the
// canvas blit, the console pump and the keyboard. None of it needs a DOM to be
// worth testing — it needs a canvas context, a clock and a
// requestAnimationFrame — so it gets a handful of stubs and is driven for two
// seconds of loop time here.
//
// This is not a browser test and does not pretend to be one: Vue never renders,
// nothing is laid out, and `image-rendering: pixelated` is the browser's
// business alone. What it does prove is that the loop paces itself off the
// machine's own frame period, that whole frames reach putImageData, that a
// console machine's output reaches the pane, and that a key becomes a
// controller bit — every one of which used to be provable only by opening the
// page and looking at it.

globalThis.ImageData ??= class ImageData {
  constructor(data, width, height) {
    Object.assign(this, { data, width, height });
  }
};

let frameCallback = null;
globalThis.requestAnimationFrame = (cb) => ((frameCallback = cb), 1);
globalThis.cancelAnimationFrame = () => (frameCallback = null);
globalThis.addEventListener ??= () => {};
globalThis.removeEventListener ??= () => {};

// The real path through Rsemu.load, with its two browser-only halves supplied.
globalThis.fetch = async (url) =>
  new Response(readFileSync(url.startsWith(".") ? wasmPath : url), {
    headers: { "content-type": "application/wasm" },
  });
WebAssembly.instantiateStreaming = async (source) =>
  WebAssembly.instantiate(await (await source).arrayBuffer(), {});

const blits = [];
const fakeCanvas = {
  width: 0,
  height: 0,
  getContext: () => ({
    fillStyle: "",
    fillRect() {},
    putImageData: (image) => blits.push(image),
  }),
};

/** An event as the session reads one: a code, a key, and a target to ignore. */
const press = (fields) => ({ target: {}, preventDefault() {}, ...fields });

let clock = 1000;
/** Run the rAF loop for `ms` of make-believe wall time, one display frame at a time. */
function spin(ms, step = 1000 / 60) {
  const start = clock;
  while (clock - start < ms) {
    clock += step;
    frameCallback?.(clock);
  }
}

const { Session } = await import("./src/session.js");
const driver = new Session();
let consoleSeen = "";
driver.on({ console: (text) => (consoleSeen = text) });
await driver.load("./rsemu.wasm");
driver.attach(fakeCanvas);
check(driver.machines.length === machines.length, "the driver reads the same catalog");

if (nes) {
  driver.boot(nes, minimalNrom());
  check(fakeCanvas.width === 256 && fakeCanvas.height === 240, "the driver sizes the canvas");
  const before = blits.length;
  spin(2000);
  const drew = blits.length - before;
  // NTSC runs at 60.098 Hz against a 60 Hz display, so two seconds is ~120.
  check(drew > 100 && drew < 140, `${drew} blits in 2 s of loop time`);
  const last = blits[blits.length - 1];
  check(
    last?.width === 256 && last?.height === 240 && last?.data.length === 256 * 240 * 4,
    "each blit is a whole 256x240 RGBA frame",
  );
  check(driver.emu.nowNs() > 1.9e9, "and virtual time kept up with real time");

  // Pausing must stop the machine, not merely stop drawing it.
  driver.pause();
  const parked = driver.emu.frameSerial();
  spin(500);
  check(driver.emu.frameSerial() === parked, "pause stops the machine, not just the picture");
  driver.step();
  check(driver.emu.frameSerial() === parked + 1, "step advances exactly one frame");

  driver.key(press({ code: "KeyZ", key: "z" }), true);
  check(driver.emu.buttons(0) === Rsemu.BUTTONS.a, "Z presses A on controller 1");
  driver.key(press({ code: "KeyZ", key: "z" }), false);
  check(driver.emu.buttons(0) === 0, "and releasing it lets go");
  driver.key(press({ code: "ArrowLeft", key: "ArrowLeft", target: { tagName: "SELECT" } }), true);
  check(driver.emu.buttons(0) === 0, "but a key aimed at the machine picker is left alone");
  driver.key(press({ code: "ArrowLeft", key: "ArrowLeft" }), true);
  driver.releaseAll();
  check(driver.emu.buttons(0) === 0, "and losing focus never leaves a button stuck down");
}

// The page's own path to a built-in image: `session.boot(entry, null, image)`,
// which is what the idle screen's one-click buttons call.
if (beneater && wozmon) {
  driver.boot(beneater, null, wozmon);
  driver.consoleFocused = true;
  spin(500);
  for (const key of ["F", "F", "0", "0", ".", "F", "F", "0", "F", "Enter"]) {
    driver.key(press({ key }), true);
  }
  spin(1200);
  check(
    consoleSeen.includes("FF00: D8 58 A0 7F A9 1F 8D 03"),
    `the driver types at Wozmon and it answers (${JSON.stringify(consoleSeen.slice(-32))})`,
  );
  driver.shutdown();
}

// The PC/AT through the same driver, because its picture is not 256x240 and
// the canvas has to follow: a board whose geometry the session got wrong would
// blit a 720x400 frame into a 256x240 element and show a corner of a BIOS.
if (pcat && pcbios) {
  driver.boot(pcat, null, pcbios);
  check(
    fakeCanvas.width === 720 && fakeCanvas.height === 400,
    `the driver sizes the canvas to the VGA: ${fakeCanvas.width}x${fakeCanvas.height}`,
  );
  const before = blits.length;
  spin(2000);
  const drew = blits.length - before;
  // 70.09 Hz against a 60 Hz display and a four-frame catch-up cap, so two
  // seconds is a hundred and twenty-odd whole frames rather than 140.
  check(drew > 100 && drew < 160, `${drew} PC/AT blits in 2 s of loop time`);
  const last = blits[blits.length - 1];
  check(
    last?.width === 720 && last?.height === 400 && last?.data.length === 720 * 400 * 4,
    "each blit is a whole 720x400 RGBA frame",
  );
  check(!driver.hasConsole, "and the page draws no terminal pane for its keyboard port");

  // Keys reach a PC only while the *picture* has focus, and for a stronger
  // reason than the console's: the guest wants Tab and the arrow keys, which
  // are how the rest of the page is navigated.
  check(driver.hasKeyboard, "the driver knows this machine takes keys");
  driver.key(press({ key: "a" }), true);
  check(driver.keysDown.size === 0, "an unfocused picture does not swallow the page's keys");
  driver.screenFocused = true;
  driver.key(press({ key: "a" }), true);
  check(driver.keysDown.has(0x61), "a focused picture sends the keysym down");
  driver.key(press({ key: "Enter" }), true);
  check(driver.keysDown.has(0xff0d), "and Return by its X11 name");
  driver.key(press({ key: "a" }), false);
  check(!driver.keysDown.has(0x61), "releasing it takes it off the wire");
  driver.key(press({ key: "b", target: { tagName: "SELECT" } }), true);
  check(!driver.keysDown.has(0x62), "a key aimed at the machine picker is still left alone");
  driver.releaseAll();
  check(driver.keysDown.size === 0, "and losing the window releases every key still down");
  driver.screenFocused = false;
  driver.shutdown();
}

// The SNES through the driver: its own key map, and gamepads. The Gamepad API
// is a poll, so the session reads pads through a seam (`getGamepads`) and
// this hands it fakes shaped like the W3C standard mapping.
if (snes) {
  const { DEFAULT_KEYS } = await import("./src/settings.js");
  const B = Rsemu.BUTTONS;
  const fakePad = (index, id, down = [], axes = [0, 0]) => ({
    index,
    id,
    connected: true,
    mapping: "standard",
    axes,
    buttons: Array.from({ length: 17 }, (_, i) => ({
      pressed: down.includes(i),
      value: down.includes(i) ? 1 : 0,
    })),
  });
  let pads = [];
  let reported = [];
  const hotkeys = [];
  driver.getGamepads = () => pads;
  driver.on({ gamepads: (list) => (reported = list), hotkey: (h) => hotkeys.push(h) });

  driver.boot(snes, minimalSnes());
  check(
    fakeCanvas.width === 256 && fakeCanvas.height === 224,
    `the driver sizes the canvas to the SNES: ${fakeCanvas.width}x${fakeCanvas.height}`,
  );
  check(driver.family === "snes", "and knows it is a SNES");
  const before = blits.length;
  spin(1000);
  check(blits.length - before > 50, `${blits.length - before} SNES blits in 1 s of loop time`);

  check(DEFAULT_KEYS.snes.x[0] === "KeyS", "the SNES map puts X on S");
  driver.key(press({ code: "KeyS", key: "s" }), true);
  check(driver.emu.buttons(0) === B.x, "S presses X on a SNES, a button the NES map has not got");
  driver.key(press({ code: "KeyQ", key: "q" }), true);
  check(driver.emu.buttons(0) === (B.x | B.l), "and Q is L, held together with it");
  driver.key(press({ code: "KeyS", key: "s" }), false);
  driver.key(press({ code: "KeyQ", key: "q" }), false);
  check(driver.emu.buttons(0) === 0, "releasing both lets go");

  // A gamepad: Chrome's id, the left face button (Y), and the stick pushed up.
  pads = [fakePad(0, "Xbox Wireless Controller (STANDARD GAMEPAD Vendor: 045e Product: 02ea)", [2], [0, -1])];
  spin(50);
  check(
    reported.length === 1 && reported[0].name === "Xbox Wireless Controller" && reported[0].port === 0,
    `a connected pad is reported by name (${JSON.stringify(reported)})`,
  );
  check(driver.emu.buttons(0) === (B.y | B.up), "its left face button is Y and the stick is the d-pad");
  driver.key(press({ code: "KeyX", key: "x" }), true);
  check(driver.emu.buttons(0) === (B.y | B.up | B.a), "keyboard and gamepad press together");
  pads = [fakePad(0, pads[0].id, [], [0, 0])];
  spin(50);
  check(driver.emu.buttons(0) === B.a, "letting go of the pad leaves the key held");
  driver.key(press({ code: "KeyX", key: "x" }), false);
  check(driver.emu.buttons(0) === 0, "and the key's release lets go of the rest");

  // A second pad is controller 2; unplugging the first releases what it held.
  pads = [fakePad(0, "first", [4]), null, fakePad(2, "second", [5])];
  spin(50);
  check(
    reported.map((p) => p.port).join() === "0,1",
    "two pads, a hole between them: controller 1 and controller 2",
  );
  check(driver.emu.buttons(0) === B.l && driver.emu.buttons(1) === B.r, "L on pad 1, R on pad 2");
  pads = [null, null, fakePad(2, "second", [5])];
  spin(50);
  check(reported.length === 1, "unplugging one is noticed");
  check(driver.emu.buttons(0) === B.r && driver.emu.buttons(1) === 0, "and the survivor becomes controller 1");
  pads = [];
  spin(50);
  check(reported.length === 0 && driver.emu.buttons(0) === 0, "and with none left, nothing is held");

  // The page's own shortcuts. Function keys, and never the guest's.
  driver.key(press({ code: "F5", key: "F5" }), true);
  driver.key(press({ code: "F5", key: "F5" }), false);
  driver.key(press({ code: "F9", key: "F9", repeat: true }), true);
  driver.key(press({ code: "F9", key: "F9" }), true);
  check(hotkeys.join() === "save,load", `F5 and F9 reach the page once each (${hotkeys.join()})`);
  check(driver.emu.buttons(0) === 0, "and press nothing on the pad");

  // Remapping: the next key goes to the capture, not the guest; a function
  // key is refused and the capture keeps waiting.
  const keyCapture = driver.capture("key");
  driver.key(press({ code: "F5", key: "F5" }), true);
  driver.key(press({ code: "KeyK", key: "k" }), true);
  check((await keyCapture) === "KeyK", "a remap skips a reserved key and takes the next one");
  driver.key(press({ code: "KeyK", key: "k" }), false);
  check(driver.emu.buttons(0) === 0 && hotkeys.length === 2, "and neither reached the guest or the page");
  pads = [fakePad(0, "first", [3])];
  const padCapture = driver.capture("pad");
  spin(20);
  check(driver.capturing !== null, "a pad button already down does not answer a capture");
  pads = [fakePad(0, "first", [])];
  spin(20);
  pads = [fakePad(0, "first", [6])];
  spin(20);
  check((await padCapture) === 6, "the next one pressed does");
  pads = [];
  spin(20);

  // The settings reach the loop. Rebinding A to K, and the right trigger,
  // takes effect without a reboot.
  const { defaults, bindKey, bindPad } = await import("./src/settings.js");
  const custom = defaults();
  bindKey(custom, "snes", "a", "KeyK");
  bindPad(custom, "snes", "a", 7);
  driver.configure(custom);
  driver.key(press({ code: "KeyK", key: "k" }), true);
  check(driver.emu.buttons(0) === B.a, "a remapped key presses its new button");
  driver.key(press({ code: "KeyK", key: "k" }), false);
  driver.key(press({ code: "KeyX", key: "x" }), true);
  check(driver.emu.buttons(0) === 0, "and the old key no longer does");
  driver.key(press({ code: "KeyX", key: "x" }), false);
  pads = [fakePad(0, "first", [7])];
  spin(20);
  check(driver.emu.buttons(0) === B.a, "a remapped pad button presses its new button");
  pads = [];
  spin(20);
  driver.configure(defaults());

  // The picture the thumbnail is taken from.
  const picture = driver.picture();
  check(picture?.width === 256 && picture?.height === 224, "the session hands out the picture for a thumbnail");
  driver.shutdown();

  // A Game Boy has one matrix, so every pad is controller 1 there.
  if (gameboy) {
    driver.boot(gameboy, minimalGb());
    pads = [fakePad(0, "one", [1]), fakePad(1, "two", [0])];
    spin(50);
    check(
      reported.every((p) => p.port === 0) && driver.emu.buttons(0) === (B.a | B.b),
      "on a Game Boy both pads press controller 1",
    );
    pads = [];
    spin(20);
    driver.shutdown();
  }
  driver.getGamepads = () => [];
}

if (apple1) {
  driver.boot(apple1, null);
  driver.consoleFocused = true;
  spin(500);
  for (const key of ["F", "F", "0", "0", "Enter"]) driver.key(press({ key }), true);
  spin(700);
  check(consoleSeen.includes("RSMON"), "the monitor's banner reaches the console pane");
  check(
    consoleSeen.includes("FF00:"),
    `typing FF00 and Return dumps that address (${JSON.stringify(consoleSeen.slice(-30))})`,
  );
  driver.shutdown();
}

// The settings and the slot keys, on their own: pure functions, so they are
// checked here rather than trusted to a browser nobody runs in CI.
{
  const settingsMod = await import("./src/settings.js");
  const { familyOf, sanitize, defaults, bindKey, keyTable, reservedKey, HOTKEYS } = settingsMod;
  check(
    familyOf("snes-ntsc") === "snes" && familyOf("nes-pal") === "nes" &&
      familyOf("gameboy") === "gb" && familyOf("sms-ntsc") === "sms" && familyOf("pc-at") === null,
    "every pad machine has a family, and a PC has none",
  );
  check(
    Object.keys(HOTKEYS).every(reservedKey),
    "every page shortcut is a key no game map may take",
  );
  for (const family of ["nes", "gb", "sms", "snes"]) {
    const table = keyTable(defaults(), family);
    check(
      [...table.keys()].every((code) => !reservedKey(code)),
      `the default ${family} key map leaves the shortcuts alone`,
    );
  }
  const stored = sanitize({
    volume: 250,
    scale: 99,
    keys: { snes: { a: ["F5", "KeyP"], nonsense: ["KeyQ"] } },
    pads: { nes: { start: [9, -1, "x"] } },
  });
  check(stored.volume === 100 && stored.scale === "auto", "stored settings are clamped");
  check(stored.keys.snes.a.join() === "KeyP", "a stored map loses a reserved key");
  check(!("nonsense" in stored.keys.snes), "and a button the pad has not got");
  check(stored.pads.nes.start.join() === "9", "and a gamepad index that is not one");
  const s = defaults();
  check(!bindKey(s, "nes", "a", "F9"), "binding a function key is refused");
  bindKey(s, "nes", "a", "KeyX");
  check(
    s.keys.nes.a.join() === "KeyX" && !s.keys.nes.b.includes("KeyX"),
    "a key bound to one button is taken off the other",
  );
  check(sanitize(null).keys.snes.l.join() === "KeyQ", "with nothing stored, the defaults");

  const { cartKey, digest } = await import("./src/slots.js");
  const one = minimalSnes();
  const two = minimalSnes();
  two[0x7fc0] ^= 1;
  const d1 = await digest(one);
  check(d1 === (await digest(minimalSnes())), "a cartridge's digest is a property of its bytes");
  check(d1 !== (await digest(two)), "and one byte changes it");
  check(
    cartKey("snes-ntsc", [d1]) !== cartKey("snes-pal", [d1]),
    "the same cartridge on another machine files its slots elsewhere",
  );
}

// The console pane's decoder, on its own. Every board on this page today ends a
// line with a bare CR, so the other two endings have no machine here to
// exercise them — which is exactly why they are asserted directly: the first
// board with a 16550 on it would otherwise print as one unbroken line.
const { decodeGuest } = await import("./src/session.js");
const guest = (text) => Uint8Array.from(text, (c) => c.charCodeAt(0));
check(decodeGuest(guest("A\rB")) === "A\nB", "a bare CR is a newline (an Apple 1)");
check(decodeGuest(guest("A\nB")) === "A\nB", "a bare LF is a newline (a 16550)");
check(decodeGuest(guest("A\r\nB")) === "A\nB", "and CRLF is one newline, not two");
check(decodeGuest(guest("a\x00b\x07c")) === "abc", "control bytes are dropped");
check(decodeGuest(guest("\xc1\xc2")) === "AB", "and bit 7 is the keyboard's, not the text's");
// The pane is fed one `consoleRead` at a time, and a guest printing through a
// UART has its CR in one read and its LF in the next as often as not.
{
  const line = { cr: false };
  const split = decodeGuest(guest("A\r"), line) + decodeGuest(guest("\nB"), line);
  check(split === "A\nB", `a CRLF split across two reads is still one newline (${JSON.stringify(split)})`);
  const apart = decodeGuest(guest("A\r"), line) + decodeGuest(guest("B\n"), line);
  check(apart === "A\nB\n", "but only the LF immediately after the CR is its other half");
}

// The frame loop's arithmetic, on its own, because the loop itself needs a
// browser's requestAnimationFrame. The case that matters is the one a
// foreground tab never reaches: a tab that was hidden comes back owing minutes,
// and the cap has to *write off* what it does not run. Carrying it forward ran
// the machine at four times speed until the arrears were gone.
{
  const { owedFrames } = await import("./src/session.js");
  const period = 1000 / 60;
  // A foreground tab a little slower than the machine: the remainder is
  // carried, and over a minute no frame is lost or invented.
  let pending = 0;
  let ran = 0;
  for (let i = 0; i < 3600; i++) {
    const owed = owedFrames(pending, 16.7, period);
    pending = owed.pending;
    ran += owed.frames;
  }
  check(Math.abs(ran - (3600 * 16.7) / period) <= 1, `a steady tab runs exactly what it is owed (${ran} frames)`);
  // A minute in the background, then foreground ticks again.
  let owed = owedFrames(0.5, 60_000, period);
  check(owed.frames === 4, `a tab back from the background runs the cap, once (${owed.frames} frames)`);
  check(owed.pending === 0, `and owes nothing afterwards (${owed.pending} carried)`);
  ran = 0;
  pending = owed.pending;
  for (let i = 0; i < 600; i++) {
    owed = owedFrames(pending, period, period);
    pending = owed.pending;
    ran += owed.frames;
  }
  check(ran <= 601, `so the ten seconds after it are ten seconds, not forty (${ran} frames in 600 ticks)`);
  // A host too slow for the machine is over the cap every tick: it runs slow.
  owed = owedFrames(0, period * 9, period);
  check(owed.frames === 4 && owed.pending === 0, "a host that cannot keep up runs slow rather than owing more each tick");
  // Arrears within the cap are ordinary jitter and are kept.
  owed = owedFrames(0, period * 4.5, period);
  check(owed.frames === 4 && Math.abs(owed.pending - 0.5) < 1e-9, "arrears within the cap are carried exactly");
  // A clock that steps backwards owes nothing and runs nothing.
  owed = owedFrames(0, -50, period);
  check(owed.frames === 0 && owed.pending === 0, "a negative interval runs no frames and owes none");
}

console.log(failures === 0 ? "\nall checks passed" : `\n${failures} check(s) failed`);
process.exit(failures === 0 ? 0 : 1);

// ---------------------------------------------------------------------------

/** 7-bit ASCII with the era's bare carriage returns, as a host would show it. */
function decode(bytes) {
  let out = "";
  for (const b of bytes) {
    const c = b & 0x7f;
    if (c === 0x0d) out += "\n";
    else if (c >= 0x20 && c < 0x7f) out += String.fromCharCode(c);
  }
  return out;
}

/** 16 KiB of PRG, 8 KiB of CHR, and `JMP $C000` at the reset vector. */
function minimalNrom() {
  const image = new Uint8Array(16 + 16384 + 8192);
  image.set([0x4e, 0x45, 0x53, 0x1a, 1, 1], 0);
  image[16] = 0x4c;
  image[17] = 0x00;
  image[18] = 0xc0;
  image[16 + 0x3ffc] = 0x00;
  image[16 + 0x3ffd] = 0xc0;
  return image;
}

// A two-bank Game Boy cartridge whose program fills tile data and the tile map,
// turns the LCD on and then scrolls — the same shape as the one
// `tests/workload/mod.rs` generates for the frame-hash regression, so the
// browser is looking at the machine the native tests pin. The header checksum
// at $014D is computed rather than baked: the boot ROM is not emulated here,
// but `gb.cart` validates the header the way the console's does.
function minimalGb() {
  const rom = new Uint8Array(2 * 16384);
  rom.set([0x00, 0xc3, 0x50, 0x01], 0x100); // NOP ; JP $0150
  rom.set(
    [
      0x21, 0x00, 0x80, 0x0e, 0x00, 0x3e, 0x00, 0x77, 0x3c, 0x23, 0x0d, 0x20, 0xfa, // tile data
      0x21, 0x00, 0x98, 0x0e, 0x00, 0x3e, 0x00, 0x77, 0x3c, 0x23, 0x0d, 0x20, 0xfa, // tile map
      0x3e, 0xe4, 0xe0, 0x47, // BGP  = $E4
      0x3e, 0x91, 0xe0, 0x40, // LCDC = $91: on, background on, tiles at $8000
      0xf0, 0x42, 0x3c, 0xe0, 0x42, 0x18, 0xf9, // SCY++ forever
    ],
    0x150,
  );
  rom[0x147] = 0x00; // ROM only
  rom[0x148] = 0x00; // two banks
  rom[0x149] = 0x00; // no cartridge RAM
  let sum = 0;
  for (let i = 0x134; i < 0x14d; i++) sum = (sum - rom[i] - 1) & 0xff;
  rom[0x14d] = sum;
  return rom;
}

// A LoROM SNES cartridge whose picture is its controller: the NMI handler
// waits for the automatic joypad read to finish, then writes JOY1 into CGRAM
// colour 0 — the backdrop, which is all a screen with no layers enabled shows.
// `$4219` (B Y Select Start and the d-pad) is the colour's low byte and
// `$4218` shifted right once (A X L R) its high byte, so all twelve buttons
// land in the fifteen bits a colour has. Registers from fullsnes ("SNES I/O
// Map": INIDISP $2100, CGADD $2121, CGDATA $2122, NMITIMEN $4200, RDNMI $4210,
// HVBJOY $4212, JOY1 $4218); the header and vector layout are the ones
// `tests/snes_board.rs` uses.
//
//   8000 78           sei
//   8001 18           clc
//   8002 FB           xce             ; native, A/X/Y 8-bit
//   8003 A9 8F        lda #$8F
//   8005 8D 00 21     sta $2100       ; forced blank
//   8008 A9 0F        lda #$0F
//   800A 8D 00 21     sta $2100       ; display on, full brightness
//   800D A9 81        lda #$81
//   800F 8D 00 42     sta $4200       ; NMI and auto-joypad
//   8012 CB     idle: wai
//   8013 80 FD        bra idle
//   8015 AD 10 42 nmi: lda $4210      ; acknowledge
//   8018 AD 12 42 wait: lda $4212
//   801B 29 01        and #$01        ; auto-read still busy?
//   801D D0 F9        bne wait
//   801F 9C 21 21     stz $2121       ; CGADD 0
//   8022 AD 19 42     lda $4219
//   8025 8D 22 21     sta $2122       ; colour 0, low byte
//   8028 AD 18 42     lda $4218
//   802B 4A           lsr a
//   802C 8D 22 21     sta $2122       ; colour 0, high byte
//   802F 40           rti
function minimalSnes() {
  const rom = new Uint8Array(0x8000);
  rom.set(
    [
      0x78, 0x18, 0xfb, 0xa9, 0x8f, 0x8d, 0x00, 0x21, 0xa9, 0x0f, 0x8d, 0x00, 0x21, 0xa9, 0x81,
      0x8d, 0x00, 0x42, 0xcb, 0x80, 0xfd, 0xad, 0x10, 0x42, 0xad, 0x12, 0x42, 0x29, 0x01, 0xd0,
      0xf9, 0x9c, 0x21, 0x21, 0xad, 0x19, 0x42, 0x8d, 0x22, 0x21, 0xad, 0x18, 0x42, 0x4a, 0x8d,
      0x22, 0x21, 0x40,
    ],
    0,
  );
  rom.set(new TextEncoder().encode("RSEMU WEB PAD CHECK  "), 0x7fc0);
  rom[0x7fd5] = 0x20; // LoROM, slow
  rom.set([0x15, 0x80], 0x7fea); // native NMI
  rom.set([0x00, 0x80], 0x7ffc); // emulation reset
  return rom;
}

// A LoROM cartridge with 2 KiB of battery SRAM: `SEI / CLC / XCE /
// LDA $700000 / INC A / STA $700001 / BRA $`. LoROM SRAM is bank $70 (nocash,
// fullsnes, "SNES Cart LoROM Mapping"); the type byte 2 is ROM+RAM+battery and
// the size byte 1 is 1 KiB << 1.
function minimalSnesBattery() {
  const rom = new Uint8Array(0x8000);
  rom.set([0x78, 0x18, 0xfb, 0xaf, 0x00, 0x00, 0x70, 0x1a, 0x8f, 0x01, 0x00, 0x70, 0x80, 0xfe], 0);
  rom.set(new TextEncoder().encode("RSEMU WEB SRAM CHECK "), 0x7fc0);
  rom[0x7fd5] = 0x20; // LoROM, slow
  rom[0x7fd6] = 0x02; // ROM + RAM + battery
  rom[0x7fd8] = 0x01; // 2 KiB of SRAM
  rom.set([0x00, 0x80], 0x7ffc); // emulation reset
  return rom;
}

// And a two-bank Sega cartridge that sets mode 4, writes a palette, sixteen
// tile patterns and a full name table through the VDP's own ports, then moves
// the horizontal scroll once a frame. Also the workload the native regression
// pins, for the same reason.
function minimalSms() {
  const rom = new Uint8Array(2 * 16384).fill(0xff);
  rom.set(
    [
      0xf3, 0x31, 0xf0, 0xdf, // di ; ld sp,$dff0
      0x3e, 0x04, 0xd3, 0xbf, 0x3e, 0x80, 0xd3, 0xbf, // R0 = mode 4
      0x3e, 0x40, 0xd3, 0xbf, 0x3e, 0x81, 0xd3, 0xbf, // R1 = display on
      0x3e, 0xff, 0xd3, 0xbf, 0x3e, 0x82, 0xd3, 0xbf, // R2 = name table $3800
      0xaf, 0xd3, 0xbf, 0x3e, 0xc0, 0xd3, 0xbf, // CRAM address 0
      0x06, 0x20, 0x0e, 0x00, 0x79, 0xd3, 0xbe, 0x0c, 0x10, 0xfa, // 32 colours
      0xaf, 0xd3, 0xbf, 0x3e, 0x40, 0xd3, 0xbf, // VRAM address 0
      0x21, 0x00, 0x02, 0x0e, 0x00,
      0x79, 0xd3, 0xbe, 0xc6, 0x4d, 0x4f, 0x2b, 0x7c, 0xb5, 0x20, 0xf5, // 16 tiles
      0xaf, 0xd3, 0xbf, 0x3e, 0x78, 0xd3, 0xbf, // VRAM $3800
      0x21, 0x80, 0x03, 0x0e, 0x00,
      0x79, 0xe6, 0x0f, 0xd3, 0xbe, 0xaf, 0xd3, 0xbe, 0x0c, 0x2b, 0x7c, 0xb5, 0x20, 0xf2,
      0x0e, 0x00,
      0xdb, 0xbf, 0xe6, 0x80, 0x28, 0xfa, // wait for the frame flag
      0x79, 0xd3, 0xbf, 0x3e, 0x88, 0xd3, 0xbf, 0x0c, 0x18, 0xf0, // R8 = scroll
    ],
    0,
  );
  return rom;
}
