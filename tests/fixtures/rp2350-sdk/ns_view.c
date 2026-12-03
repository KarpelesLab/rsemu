// tests/rp2350_ns_view.rs: what Non-secure code is confined to (datasheet
// §3.1.1, §10.6.1, §10.6.2).
//
// The Secure side gives the upper half of SRAM, SRAM8 and the top half of
// the flash to Non-secure state in the SAU, copies `ns_view_ns.S` there, and
// opens IO_BANK0 and PADS_BANK0 to Non-secure code in ACCESSCTRL — but
// GPIO_NSMASK0 grants it two pins only, GPIO2 and GPIO3, while the Secure
// side drives GPIO4 high. Then it calls the Non-secure functions one by one
// with BLXNS and prints what each saw: the SIO and the GPIO coprocessor
// showing and changing only the granted pins, the IO and pad registers of
// the others reading zero, the Non-secure SIO's own doorbells, and loads
// that ACCESSCTRL refuses — SRAM8, the ROM, the flash, the Non-secure
// mirror of the SIO — next to the same loads granted. Last, the DMA is
// shut out of SRAM6 alone, and copies a word of SRAM5 and fails on the next
// word of SRAM6.

#include <arm_cmse.h>
#include <stdio.h>
#include <string.h>

#include "hardware/dma.h"
#include "hardware/exception.h"
#include "hardware/gpio.h"
#include "hardware/regs/accessctrl.h"
#include "hardware/structs/accessctrl.h"
#include "hardware/structs/iobank0.h"
#include "hardware/structs/padsbank0.h"
#include "hardware/structs/sio.h"
#include "pico/stdlib.h"

#define NS_BASE 0x20040000u
#define NS_STACK_TOP 0x20048000u

#define REG(addr) (*(volatile uint32_t *)(addr))
#define SAU_CTRL REG(0xe000edd0)
#define SAU_RNR REG(0xe000edd8)
#define SAU_RBAR REG(0xe000eddc)
#define SAU_RLAR REG(0xe000ede0)
#define SHCSR REG(0xe000ed24)
#define CFSR REG(0xe000ed28)
#define NSACR REG(0xe000ed8c)
#define CPACR_NS REG(0xe002ed88)
#define SIO_NS_DOORBELL_IN REG(0xd0020188)

// ns_view_ns.S.
extern const uint8_t ns_view_blob[], ns_view_blob_end[];
extern const uint32_t ns_view_offsets[6];
enum { SIO_SET, GPIOC_CLEAR, IOBANK, PAD2, BELL, LOAD };

typedef uint32_t __attribute__((cmse_nonsecure_call)) (*ns_call_t)(uint32_t);

static uint32_t ns(int which, uint32_t arg) {
    ns_call_t f = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_view_offsets[which] + 1);
    return f(arg);
}

static volatile uint32_t faults;

// A BusFault from Non-secure code: count it, hand back 0xdead, and resume
// after the two-byte load.
static void busfault_handler(void) {
    uint32_t *frame;
    __asm volatile("mrs %0, msp_ns" : "=r"(frame));
    CFSR = CFSR;
    faults++;
    frame[0] = 0xdead;
    frame[6] += 2;
}

static void securefault_handler(void) {
    printf("s: securefault\n");
    printf("done\n");
    for (;;)
        __asm volatile("wfi");
}

static void sau(uint32_t n, uint32_t base, uint32_t limit) {
    SAU_RNR = n;
    SAU_RBAR = base;
    SAU_RLAR = (limit & ~0x1fu) | 1;
}

// One word copied by DMA channel 0: the channel's CTRL afterwards.
static uint32_t dma_word(const void *from, void *to) {
    dma_channel_config c = dma_channel_get_default_config(0);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    dma_channel_configure(0, &c, to, from, 1, true);
    for (int i = 0; i < 1000 && dma_channel_is_busy(0); i++)
        tight_loop_contents();
    uint32_t ctrl = dma_hw->ch[0].ctrl_trig;
    dma_channel_abort(0);
    // Write-one-to-clear the error flags for the next transfer.
    hw_set_bits(&dma_hw->ch[0].al1_ctrl, DMA_CH0_CTRL_TRIG_READ_ERROR_BITS);
    return ctrl;
}

int main(void) {
    stdio_init_all();
    printf("ns_view: start\n");

    memcpy((void *)NS_BASE, ns_view_blob, (size_t)(ns_view_blob_end - ns_view_blob));
    // The SAU (the ROM's region 7 covers the ROM): the upper half of SRAM,
    // SRAM8 and the top half of the flash Non-secure.
    sau(0, NS_BASE, 0x2007ffff);
    sau(1, 0x20080000, 0x20080fff);
    sau(2, 0x10200000, 0x103fffff);
    SAU_CTRL = 1;
    __asm volatile("dsb\n isb");

    // GPIO2 and GPIO3 for Non-secure code, GPIO4 Secure; all three SIO
    // outputs, GPIO4 high.
    for (uint pin = 2; pin <= 4; pin++) {
        gpio_init(pin);
        gpio_set_dir(pin, true);
    }
    gpio_put(4, true);
    accessctrl_hw->io_bank[0] = ACCESSCTRL_PASSWORD_BITS | 0xff;
    accessctrl_hw->pads_bank0 = ACCESSCTRL_PASSWORD_BITS | 0xff;
    accessctrl_hw->gpio_nsmask[0] = (1u << 2) | (1u << 3);
    // The GPIO coprocessor to Non-secure code, and enabled in its CPACR.
    NSACR |= 1u;
    CPACR_NS |= 3u;
    exception_set_exclusive_handler(BUSFAULT_EXCEPTION, busfault_handler);
    exception_set_exclusive_handler(SECUREFAULT_EXCEPTION, securefault_handler);
    SHCSR |= (1u << 19) | (1u << 17);
    __asm volatile("msr msp_ns, %0" : : "r"(NS_STACK_TOP));

    // The pins, through the SIO and the coprocessor.
    uint32_t seen = ns(SIO_SET, 0);
    printf("ns: sio out=%08lx\n", (unsigned long)seen);
    printf("s: sio out=%08lx\n", (unsigned long)(sio_hw->gpio_out & 0x1c));
    seen = ns(GPIOC_CLEAR, 0);
    printf("ns: gpioc out=%08lx\n", (unsigned long)seen);
    printf("s: sio out=%08lx\n", (unsigned long)(sio_hw->gpio_out & 0x1c));

    // The IO and pad registers.
    seen = ns(IOBANK, 0);
    printf("ns: ctrl2/4=%04lx\n", (unsigned long)seen);
    printf("s: ctrl4=%02lx\n", (unsigned long)(io_bank0_hw->io[4].ctrl & 0x1f));
    printf("ns: pad2=%02lx s: pad2=%02lx\n", (unsigned long)ns(PAD2, 0),
           (unsigned long)pads_bank0_hw->io[2]);

    // The SIO's two banks.
    seen = ns(BELL, 0);
    printf("ns: bell=%lx s: bell=%lx mirror=%lx\n", (unsigned long)seen,
           (unsigned long)sio_hw->doorbell_in_set, (unsigned long)SIO_NS_DOORBELL_IN);
    SIO_NS_DOORBELL_IN = 0;
    REG(0xd0020188 + 4) = 0xff; // DOORBELL_IN_CLR, through the mirror

    // Memories. SRAM8 to Secure code only, then open again.
    REG(0x20080000) = 0x8888;
    accessctrl_hw->sram[8] = ACCESSCTRL_PASSWORD_BITS | 0xfc;
    printf("ns: sram8=%lx", (unsigned long)ns(LOAD, 0x20080000));
    accessctrl_hw->sram[8] = ACCESSCTRL_PASSWORD_BITS | 0xff;
    printf(" then %lx\n", (unsigned long)ns(LOAD, 0x20080000));
    printf("ns: sram5=%d\n", ns(LOAD, NS_BASE + 0x14) != 0xdead);
    // The ROM: open from reset, then Secure-only.
    uint32_t rom = ns(LOAD, 0x10);
    accessctrl_hw->rom = ACCESSCTRL_PASSWORD_BITS | 0xfc;
    printf("ns: rom=%d then %lx\n", rom == REG(0x10), (unsigned long)ns(LOAD, 0x10));
    accessctrl_hw->rom = ACCESSCTRL_PASSWORD_BITS | 0xff;
    // The flash, likewise.
    uint32_t xip = ns(LOAD, 0x10200000);
    accessctrl_hw->xip_main = ACCESSCTRL_PASSWORD_BITS | 0xfc;
    printf("ns: xip=%lx then %lx\n", (unsigned long)xip, (unsigned long)ns(LOAD, 0x10200000));
    accessctrl_hw->xip_main = ACCESSCTRL_PASSWORD_BITS | 0xff;
    // The Non-secure SIO's mirror is not for Non-secure code.
    printf("ns: sio mirror=%lx\n", (unsigned long)ns(LOAD, 0xd0020000));
    printf("s: faults=%lu\n", (unsigned long)faults);

    // SRAM6 shut to the DMA: word 1 of the striped group is SRAM5, word 2
    // SRAM6 (address bits 3:2).
    static uint32_t into;
    REG(NS_BASE + 0x104) = 0x5555;
    REG(NS_BASE + 0x108) = 0x6666;
    accessctrl_hw->sram[6] = ACCESSCTRL_PASSWORD_BITS | (0xff & ~ACCESSCTRL_SRAM6_DMA_BITS);
    uint32_t five = dma_word((void *)(NS_BASE + 0x104), &into);
    printf("s: dma sram5 err=%d word=%lx\n", !!(five & DMA_CH0_CTRL_TRIG_READ_ERROR_BITS),
           (unsigned long)into);
    uint32_t six = dma_word((void *)(NS_BASE + 0x108), &into);
    printf("s: dma sram6 err=%d\n", !!(six & DMA_CH0_CTRL_TRIG_READ_ERROR_BITS));
    printf("s: sram6=%lx\n", (unsigned long)REG(NS_BASE + 0x108));
    accessctrl_hw->sram[6] = ACCESSCTRL_PASSWORD_BITS | 0xff;
    printf("done\n");
    for (;;)
        tight_loop_contents();
}
