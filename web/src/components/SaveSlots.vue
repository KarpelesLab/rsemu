<script setup>
// The quick-save slots for the cartridge that is running.
//
// Only this cartridge's slots are ever listed — App.vue asks `slots.js` for
// the records filed under the running machine and the digest of its media —
// so there is nothing on screen that could load another game's state, and
// `getSlot` refuses one anyway.

defineProps({
  /** `{ [slot]: record }` for this cartridge; a missing slot is empty. */
  records: { type: Object, default: () => ({}) },
  count: { type: Number, default: 4 },
  /** The slot F5 and F9 use. */
  selected: { type: Number, default: 0 },
  /** Whether a machine is running and its key is known. */
  live: { type: Boolean, default: false },
  supported: { type: Boolean, default: true },
});

const emit = defineEmits(["save", "load", "select", "remove"]);

function when(ms) {
  const d = new Date(ms);
  const today = new Date();
  const sameDay = d.toDateString() === today.toDateString();
  return sameDay
    ? d.toLocaleTimeString(undefined, { hour: "2-digit", minute: "2-digit", second: "2-digit" })
    : d.toLocaleString(undefined, {
        month: "short",
        day: "numeric",
        hour: "2-digit",
        minute: "2-digit",
      });
}
</script>

<template>
  <ol class="slots" :class="{ off: !live }">
    <li
      v-for="n in count"
      :key="n"
      class="slot"
      :class="{ selected: selected === n - 1 }"
      @click="emit('select', n - 1)"
    >
      <div class="thumb" aria-hidden="true">
        <img v-if="records[n - 1]?.thumb" :src="records[n - 1].thumb" alt="" />
        <span v-else>{{ n }}</span>
      </div>
      <div class="meta">
        <span class="name">Slot {{ n }}</span>
        <span class="time mono">{{ records[n - 1] ? when(records[n - 1].saved) : "empty" }}</span>
      </div>
      <div class="acts">
        <button
          class="btn mini"
          type="button"
          :disabled="!live || !supported"
          :aria-label="`Quick-save into slot ${n}`"
          @click.stop="emit('save', n - 1)"
        >
          Save
        </button>
        <button
          class="btn mini"
          type="button"
          :disabled="!live || !records[n - 1]"
          :aria-label="`Quick-load slot ${n}`"
          @click.stop="emit('load', n - 1)"
        >
          Load
        </button>
      </div>
    </li>
  </ol>
</template>

<style scoped>
.slots {
  display: grid;
  gap: 0.35rem;
  margin: 0;
  padding: 0;
  list-style: none;
}

.slots.off {
  opacity: 0.55;
}

.slot {
  display: grid;
  grid-template-columns: auto minmax(0, 1fr) auto;
  align-items: center;
  gap: 0.55rem;
  padding: 0.3rem;
  border: 1px solid var(--line);
  border-radius: var(--radius-sm);
  cursor: pointer;
}

.slot.selected {
  border-color: var(--accent);
  background: var(--accent-soft);
}

.thumb {
  display: grid;
  place-items: center;
  width: 56px;
  height: 42px;
  overflow: hidden;
  font: 600 0.8rem var(--mono);
  color: var(--fg-faint);
  background: var(--bezel);
  border-radius: 3px;
}

.thumb img {
  display: block;
  width: 100%;
  height: 100%;
}

.meta {
  display: grid;
  min-width: 0;
}

.name {
  font-size: 0.82rem;
  font-weight: 600;
}

.time {
  font-size: 0.72rem;
  color: var(--fg-dim);
}

.acts {
  display: flex;
  gap: 0.25rem;
}

.btn.mini {
  min-height: 1.7rem;
  padding: 0.1rem 0.5rem;
  font-size: 0.76rem;
}
</style>
