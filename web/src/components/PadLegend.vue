<script setup>
// The controller map, lit up as it is used.
//
// Showing the live mask is not decoration: the seam is a *level*, not an
// event. The console samples $4016 whenever the guest strobes it, so a button
// stays held until the page clears it — which is exactly what makes a recorded
// session replayable, and exactly the thing that looks like a bug when a key
// sticks and nothing on screen says so.

import { computed } from "vue";
import { BUTTONS } from "../session.js";
import { FAMILY_BUTTONS, buttonLabel, keyName } from "../settings.js";

const props = defineProps({
  held: { type: Number, default: 0 },
  live: { type: Boolean, default: false },
  /** nes, gb, sms or snes: which buttons this pad has and what they are called. */
  family: { type: String, default: "nes" },
  /** That family's keyboard map, button → codes, so the legend shows the keys in force. */
  keys: { type: Object, default: () => ({}) },
});

const emit = defineEmits(["press", "release"]);

/** Laid out the way the pad is, not the way the shift register is. */
const DPAD = [
  { bit: BUTTONS.up, glyph: "↑", name: "Up", button: "up", area: "u" },
  { bit: BUTTONS.left, glyph: "←", name: "Left", button: "left", area: "l" },
  { bit: BUTTONS.down, glyph: "↓", name: "Down", button: "down", area: "d" },
  { bit: BUTTONS.right, glyph: "→", name: "Right", button: "right", area: "r" },
];

/**
 * Every button that is not the d-pad, in the order the family lists them —
 * which for a SNES puts the diamond's Y B X A in pad order and the shoulders
 * last. Labels and keys follow the settings, so a remap shows up here.
 */
const FACE = computed(() =>
  (FAMILY_BUTTONS[props.family] ?? FAMILY_BUTTONS.nes)
    .filter((b) => !["up", "down", "left", "right"].includes(b))
    .map((b) => {
      const label = buttonLabel(props.family, b);
      return { bit: BUTTONS[b], glyph: label, name: label, key: keyName(props.keys?.[b]?.[0]) };
    }),
);

const arrowsDefault = computed(
  () =>
    ["up", "down", "left", "right"].map((b) => props.keys?.[b]?.[0]).join(",") ===
    "ArrowUp,ArrowDown,ArrowLeft,ArrowRight",
);

function hex(mask) {
  return "0x" + mask.toString(16).padStart(mask > 0xff ? 3 : 2, "0");
}
</script>

<template>
  <div class="pad">
    <div class="cluster dpad">
      <button
        v-for="b in DPAD"
        :key="b.name"
        type="button"
        class="key"
        :class="[`area-${b.area}`, { on: (held & b.bit) !== 0 }]"
        :disabled="!live"
        :aria-pressed="(held & b.bit) !== 0"
        :aria-label="`${b.name} — ${keyName(keys?.[b.button]?.[0])} key`"
        @pointerdown.prevent="emit('press', b.bit)"
        @pointerup.prevent="emit('release', b.bit)"
        @pointerleave="emit('release', b.bit)"
        @pointercancel="emit('release', b.bit)"
      >
        {{ b.glyph }}
      </button>
    </div>

    <div class="cluster face">
      <button
        v-for="b in FACE"
        :key="b.name"
        type="button"
        class="key wide"
        :class="{ on: (held & b.bit) !== 0 }"
        :disabled="!live"
        :aria-pressed="(held & b.bit) !== 0"
        :aria-label="`${b.name} — ${b.key} key`"
        @pointerdown.prevent="emit('press', b.bit)"
        @pointerup.prevent="emit('release', b.bit)"
        @pointerleave="emit('release', b.bit)"
        @pointercancel="emit('release', b.bit)"
      >
        <span>{{ b.glyph }}</span>
        <kbd>{{ b.key }}</kbd>
      </button>
    </div>
  </div>

  <p class="hint">
    {{ arrowsDefault ? "Arrow keys are the d-pad." : "The d-pad is on the keys you chose." }}
    The mask reaches the console's controller port as a <em>level</em> the guest samples
    when it strobes — currently <code class="mask">{{ hex(held) }}</code
    >. One pad for every machine, so each console takes what it has: a NES reads eight
    bits at <code>$4016</code>, a Game Boy the same eight through its
    <code>$FF00</code> matrix, a Master System six with Start as the console's Pause
    switch on <code>/NMI</code>, and a SNES all twelve through its auto-read at
    <code>$4218</code>.
  </p>
</template>

<style scoped>
.pad {
  display: flex;
  flex-wrap: wrap;
  gap: 1rem;
  align-items: center;
  justify-content: space-between;
}

.dpad {
  display: grid;
  grid-template-areas: ". u ." "l . r" ". d .";
  gap: 3px;
}

.area-u {
  grid-area: u;
}
.area-l {
  grid-area: l;
}
.area-d {
  grid-area: d;
}
.area-r {
  grid-area: r;
}

.face {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 4px;
  flex: 1 1 11rem;
}

.key {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 0.35rem;
  min-width: 2.1rem;
  min-height: 2.1rem;
  padding: 0.2rem 0.4rem;
  font: 600 0.8rem/1 var(--sans);
  color: var(--fg-dim);
  background: var(--panel-2);
  border: 1px solid var(--line-strong);
  border-radius: var(--radius-sm);
  cursor: pointer;
  user-select: none;
  touch-action: none;
  transition:
    background 90ms ease,
    color 90ms ease,
    border-color 90ms ease;
}

.key.wide {
  justify-content: space-between;
  padding-inline: 0.55rem;
}

.key:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

.key.on {
  color: var(--accent-fg);
  background: var(--accent);
  border-color: var(--accent);
}

.key.on kbd {
  color: var(--accent-fg);
  background: transparent;
  border-color: currentColor;
}

kbd {
  pointer-events: none;
}

.mask {
  color: var(--accent);
}
</style>
