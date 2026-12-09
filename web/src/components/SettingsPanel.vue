<script setup>
// The settings: the picture's size and filtering, the stats, and the
// controller maps.
//
// It edits `settings` in place — App.vue's reactive copy, which it persists
// and hands to the session whenever it changes — so this component owns no
// state but which remap is waiting for a key. Volume and mute are persisted
// too, but their controls stay in the sound panel where a visitor looks.

import { computed, ref, watch } from "vue";
import {
  FAMILIES,
  FAMILY_BUTTONS,
  FAMILY_NAMES,
  bindKey,
  bindPad,
  buttonLabel,
  keyName,
  padButtonName,
  resetMap,
} from "../settings.js";

const props = defineProps({
  settings: { type: Object, required: true },
  /** The family that is running, which the remap table starts on. */
  family: { type: String, default: null },
  /**
   * `(kind) => Promise<code | index | null>`: the session's `capture`. A
   * prop rather than an import, so the component never holds the session.
   */
  capture: { type: Function, required: true },
});

const SCALES = ["auto", 1, 2, 3, 4, 5, 6];

const shown = ref(props.family ?? "nes");
watch(
  () => props.family,
  (f) => {
    if (f) shown.value = f;
  },
);

const rows = computed(() =>
  FAMILY_BUTTONS[shown.value].map((button) => ({
    button,
    label: buttonLabel(shown.value, button),
    keys: (props.settings.keys[shown.value][button] ?? []).map(keyName).join(" / ") || "—",
    pads:
      (props.settings.pads[shown.value][button] ?? []).map(padButtonName).join(" / ") || "—",
  })),
);

/** `{ kind, button }` while a remap waits for its key or pad button. */
const waiting = ref(null);

async function remap(kind, button) {
  waiting.value = { kind, button };
  const family = shown.value;
  const got = await props.capture(kind === "keys" ? "key" : "pad");
  // A second click elsewhere cancels the first capture, which resolves null;
  // only clear the marker if it is still ours.
  if (waiting.value?.kind === kind && waiting.value?.button === button) waiting.value = null;
  if (got === null || got === undefined) return;
  if (kind === "keys") bindKey(props.settings, family, button, got);
  else bindPad(props.settings, family, button, got);
}

function isWaiting(kind, button) {
  return waiting.value?.kind === kind && waiting.value?.button === button;
}

function reset(kind) {
  resetMap(props.settings, kind, shown.value);
}
</script>

<template>
  <div class="settings">
    <fieldset class="group">
      <legend>Display</legend>
      <div class="grid">
        <label for="scale">Scale</label>
        <select id="scale" v-model="settings.scale" class="mini">
          <option v-for="s in SCALES" :key="s" :value="s">
            {{ s === "auto" ? "Fit the space" : `×${s}` }}
          </option>
        </select>
      </div>
      <label class="check">
        <input v-model="settings.integer" type="checkbox" />
        Integer scaling <span class="dim">— whole multiples only</span>
      </label>
      <label class="check">
        <input v-model="settings.smooth" type="checkbox" />
        Smoothing <span class="dim">— bilinear rather than hard pixels</span>
      </label>
      <label class="check">
        <input v-model="settings.showStats" type="checkbox" />
        Show the stats panel
      </label>
      <label class="check">
        <input v-model="settings.fpsOverlay" type="checkbox" />
        Frames per second over the picture
      </label>
    </fieldset>

    <fieldset class="group">
      <legend>Controls</legend>
      <div class="grid">
        <label for="family">Pad</label>
        <select id="family" v-model="shown" class="mini">
          <option v-for="f in FAMILIES" :key="f" :value="f">{{ FAMILY_NAMES[f] }}</option>
        </select>
      </div>
      <table class="map">
        <thead>
          <tr>
            <th scope="col">Button</th>
            <th scope="col">Key</th>
            <th scope="col">Gamepad</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="r in rows" :key="r.button">
            <th scope="row">{{ r.label }}</th>
            <td>
              <button
                type="button"
                class="bind"
                :class="{ waiting: isWaiting('keys', r.button) }"
                :aria-label="`Remap ${r.label} on the keyboard, now ${r.keys}`"
                @click="remap('keys', r.button)"
              >
                {{ isWaiting("keys", r.button) ? "press a key…" : r.keys }}
              </button>
            </td>
            <td>
              <button
                type="button"
                class="bind"
                :class="{ waiting: isWaiting('pads', r.button) }"
                :aria-label="`Remap ${r.label} on the gamepad, now ${r.pads}`"
                @click="remap('pads', r.button)"
              >
                {{ isWaiting("pads", r.button) ? "press a button…" : r.pads }}
              </button>
            </td>
          </tr>
        </tbody>
      </table>
      <div class="row">
        <button class="btn" type="button" @click="reset('keys')">Default keys</button>
        <button class="btn" type="button" @click="reset('pads')">Default gamepad</button>
      </div>
      <p class="hint">
        Click a binding, then press the key or pad button; Escape cancels. Function keys,
        Tab and Escape stay the page's: <kbd>F5</kbd> quick-saves, <kbd>F9</kbd> quick-loads,
        <kbd>F6</kbd>/<kbd>F7</kbd> pick the slot. The left stick always steers the d-pad.
        Stored in this browser only.
      </p>
    </fieldset>
  </div>
</template>

<style scoped>
.settings {
  display: grid;
  gap: 0.75rem;
}

.group {
  display: grid;
  gap: 0.4rem;
  margin: 0;
  padding: 0.6rem 0.7rem;
  border: 1px solid var(--line);
  border-radius: var(--radius-sm);
}

.group legend {
  padding: 0 0.35rem;
  font-size: 0.68rem;
  font-weight: 650;
  letter-spacing: 0.07em;
  text-transform: uppercase;
  color: var(--fg-faint);
}

.grid {
  display: grid;
  grid-template-columns: 4rem minmax(0, 1fr);
  align-items: center;
  gap: 0.5rem;
  font-size: 0.82rem;
}

.mini {
  min-height: 1.8rem;
  padding: 0.1rem 0.4rem;
  font-size: 0.8rem;
}

.check {
  display: flex;
  align-items: baseline;
  gap: 0.45rem;
  font-size: 0.82rem;
  cursor: pointer;
}

.check input {
  margin: 0;
  accent-color: var(--accent);
}

.map {
  width: 100%;
  border-collapse: collapse;
  font-size: 0.8rem;
}

.map th,
.map td {
  padding: 0.15rem 0.2rem;
  text-align: left;
}

.map thead th {
  font-size: 0.66rem;
  font-weight: 650;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: var(--fg-faint);
}

.map tbody th {
  font-weight: 600;
  color: var(--fg);
}

.bind {
  width: 100%;
  min-height: 1.6rem;
  padding: 0.05rem 0.4rem;
  font: 500 0.76rem/1.4 var(--mono);
  text-align: left;
  color: var(--fg-dim);
  background: var(--panel-2);
  border: 1px solid var(--line-strong);
  border-radius: 4px;
  cursor: pointer;
}

.bind:hover {
  border-color: var(--accent);
}

.bind.waiting {
  color: var(--accent-fg);
  background: var(--accent);
  border-color: var(--accent);
}
</style>
