# Which future crate each part of `src/` goes to (docs/split/design.md §1.2).
#
# Read by `scripts/crate-boundaries.py` (exec'd, so it stays plain data plus
# two helpers). `M` maps a *unit* — the first path component under `src/`, or
# the first two for `cpu/`, `dev/`, `bus/`, `boards/`, `accel/`, `host/`,
# `jit/`, `fw/` — to its crate. `F` refines that per file where the design
# moves one file of a unit somewhere else; it is consulted first. A key in `F`
# ending in `/` is a directory prefix, anything else names one file.
M = {}
def g(crate, *units):
    for u in units: M[u]=crate
g('core','core','machine','host/chardev','host/clock','dev/medium','lib','dev/mod','cpu/mod','bus/mod','host/mod')
g('float','float'); g('ir','ir')
g('jit','jit/mod','jit/arm64','jit/cache','jit/dispatch','jit/fast','jit/tlb','jit/wasm','jit/x86')
for b in ['family','dsi','i2c','i8080','pci','spi','swi','uart','usb']: g('bus','bus/'+b)
for c in ['arm','x86','riscv','m68k','xtensa','mips','sh4a','mos6502','w65c816','z80','sm83','spc700']: g('cpu-'+c,'cpu/'+c)
for d in ['stm32','rp2','esp32','k210','samd51','nrf52','bcm2835','usb','mac','gb','sms','snes']: g('dev-'+d,'dev/'+d)
g('dev-rcar','dev/rcar','dev/sgx','dev/navi')
g('dev-pc','dev/pc','dev/q35'); g('fw-pcbios','fw/pcbios','fw/asm16','fw/mod')
g('dev-amiga','dev/amiga','dev/mos')
g('dev-nes','dev/nes','dev/ppu','dev/apu','dev/cart')
g('dev-apple','dev/apple','dev/apple1','dev/wdc')
g('dev-storage','dev/storage','dev/ata','dev/ahci','dev/nvme','dev/scsi','dev/wd33c93','dev/ncr5380','dev/ncr53c710','dev/disc','dev/sd','dev/flash','dev/psram','dev/blk','dev/dfuse')
g('dev-display','dev/display','dev/lcd','dev/sitronix','dev/solomon','dev/ilitek','dev/ultrachip','dev/sharp_memlcd','dev/dsipanel')
g('dev-secure','dev/secure','dev/atmel','dev/infineon','dev/tropic','dev/ds28c36','dev/st31','dev/st25dv','dev/st25r3916','dev/st21nfc')
g('dev-periph','dev/periph','dev/adp5587','dev/ak77xx','dev/axp192','dev/bq2560x','dev/bu21023','dev/cst3xx','dev/ft6x06','dev/gt911','dev/npm1300','dev/pca9420','dev/rx8581','dev/sgm7220','dev/stc3115','dev/thd89','dev/camera','dev/keypad','dev/gm65','dev/i2c_regfile','dev/i2c_bridge')
g('dev-platform','dev/platform','dev/riscv','dev/arm','dev/virtio','dev/uart','dev/dw_apb_i2c','dev/apb_bridge','dev/watchdog','dev/linuxboot','dev/linux_printk','dev/net')
g('host','host/audio','host/display','host/input','host/gdb','host/monitor','host/vnc','host/window','host/trace','host/listen','host/terminal','host/signal','host/media','host/nvram')
g('accel','accel/mod','accel/board','accel/cpu','accel/kvm','accel/preempt','accel/state','accel/sys','accel/tests')
g('usermode','usermode'); g('umbrella','wasm','ffi','bin','build_info')

# Per-file refinements, from the design's §1.2 row text and §2:
F = {
    # §1.2 row 45: the crate root, the module glue and the build facts are the
    # umbrella's. The `mod.rs` files of `dev/`, `cpu/`, `bus/`, `host/` only
    # declare modules; after the split they are the umbrella's re-export tree.
    'lib.rs': 'umbrella', 'dev/mod.rs': 'umbrella', 'cpu/mod.rs': 'umbrella',
    'bus/mod.rs': 'umbrella', 'host/mod.rs': 'umbrella', 'core/build.rs': 'umbrella',
    # §1.3: the composed catalog and the full migration table are the
    # umbrella's; `rsemu-core` keeps the `Catalog` *type* (§2.1), which lives
    # in `machine/compose.rs`. So core naming `catalog::…` or
    # `default_migrations` is an edge pointing up, and a device's test that
    # builds through the full catalog closes a cycle (§2.5).
    'machine/catalog.rs': 'umbrella', 'machine/catalog/': 'umbrella',
    'machine/migrate.rs': 'umbrella', 'machine/migrate/': 'umbrella',
    # §1.2 row 44. The ABI reads its catalog through two link-time hooks
    # (`ffi/provider.rs`, A11); rsemu's own definitions of them, over the full
    # composition, are the umbrella's.
    'ffi/': 'ffi', 'ffi.rs': 'ffi', 'ffi/compose.rs': 'umbrella',
    # §2.4: the signal disposition is a core seam, beside chardev and clock.
    'host/signal.rs': 'core', 'host/signal/': 'core',
    # §1.2 row 2: the seam halves of display, audio and input.
    'host/display/mod.rs': 'core',
    'host/audio/mod.rs': 'core', 'host/audio/filter.rs': 'core',
    'host/audio/resample.rs': 'core', 'host/audio/wav.rs': 'core',
    'host/input.rs': 'core',
    # §2.3 input: `Pads`/`PadSink` and the `MouseSink`/`mouse` aliases are the
    # umbrella's compatibility surface over the families' `PadPort`s.
    'host/input/compat.rs': 'umbrella', 'host/input/compat/': 'umbrella',
    # §2.3 gdb: the descriptor types are `core/debug.rs` and the maps live
    # with their cores (`cpu/<x>/gdb.rs`, A9). What is left of `arch.rs` is
    # the umbrella's: the old paths, and `all()`/`for_class`/`for_cpu` over
    # every map the build has.
    'host/gdb/arch.rs': 'umbrella', 'host/gdb/arch/': 'umbrella',
    # §2.3 trace: the per-CPU collectors are `cpu/<x>/trace.rs` (A10); the
    # list of every one, and `install` over it, are the umbrella's.
    'host/trace/compat.rs': 'umbrella', 'host/trace/compat/': 'umbrella',
    # §2.3 display/audio: the adapters live with their families; their old
    # `host::display::<name>` / `host::audio::<name>` paths are the umbrella's
    # re-exports.
    'host/display/compat.rs': 'umbrella', 'host/audio/compat.rs': 'umbrella',
    # §1.2 row 5: a bus bridge, so STM32 boards need not pull dev-platform.
    'dev/apb_bridge.rs': 'bus', 'dev/apb_bridge/': 'bus',
}

def crate_of(rel):
    """The crate a file under `src/` (path relative to `src/`) belongs to."""
    best = None
    for key, crate in F.items():
        if (key.endswith('/') and rel.startswith(key)) or rel == key:
            if best is None or len(key) > len(best[0]):
                best = (key, crate)
    if best:
        return best[1]
    parts = rel.split('/')
    two = {'cpu', 'dev', 'bus', 'boards', 'accel', 'host', 'jit', 'fw'}
    if parts[0] in two and len(parts) > 1:
        unit = parts[0] + '/' + parts[1].removesuffix('.rs')
    else:
        unit = parts[0].removesuffix('.rs')
    return M.get(unit, '?' + unit)
