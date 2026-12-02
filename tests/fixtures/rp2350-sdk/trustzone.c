// tests/rp2350_trustzone.rs: a Secure pico-sdk image that sets up a
// Non-secure world and uses it.
//
// The Secure side (this file, built `-mcmse`) copies a small Non-secure
// program (`trustzone_ns.S`) into the upper half of SRAM, gives that half to
// Non-secure state in the SAU, opens TIMER0 to it in ACCESSCTRL, routes
// TIMER0's first alarm interrupt to it in NVIC_ITNS, points VTOR_NS and
// MSP_NS at it, and calls it with BLXNS. The Non-secure program calls back
// through a secure gateway (an `SG` veneer, in `trustzone_ns.S`), takes its own timer
// interrupt, calls back again and returns. Then the Secure side calls a
// second Non-secure function that reads TIMER1, which ACCESSCTRL was never
// asked to open: the bus fabric refuses the access, and the Secure BusFault
// handler reports it and steps the Non-secure code over the load. Last, a
// third Non-secure function reads Secure memory, and the Secure side reports
// the SecureFault that raises.

#include <arm_cmse.h>
#include <stdio.h>
#include <string.h>

#include "hardware/exception.h"
#include "hardware/regs/accessctrl.h"
#include "hardware/structs/accessctrl.h"
#include "hardware/structs/scb.h"
#include "pico/stdlib.h"

#define NS_BASE 0x20040000u
#define NS_LIMIT 0x2007ffffu
#define NS_STACK_TOP 0x20048000u

// The PPB registers the SDK has no structure for.
#define REG(addr) (*(volatile uint32_t *)(addr))
#define SAU_CTRL REG(0xe000edd0)
#define SAU_RNR REG(0xe000edd8)
#define SAU_RBAR REG(0xe000eddc)
#define SAU_RLAR REG(0xe000ede0)
#define SFSR REG(0xe000ede4)
#define SFAR REG(0xe000ede8)
#define SHCSR REG(0xe000ed24)
#define CFSR REG(0xe000ed28)
#define BFAR REG(0xe000ed38)
#define NVIC_ITNS0 REG(0xe000e380)
#define VTOR_NS REG(0xe002ed08)

// trustzone_ns.S.
extern const uint8_t ns_blob[], ns_blob_end[];
extern const uint32_t ns_main_offset, ns_denied_offset, ns_fault_offset;

typedef uint32_t __attribute__((cmse_nonsecure_call)) (*ns_call_t)(uint32_t);

static volatile uint32_t gateway_calls;

// The gateway. `secure_log_veneer` is what the Non-secure side calls: an
// `SG`, then this in Secure state, then `BXNS` back. It is written out in
// `trustzone_ns.S` rather than left to `cmse_nonsecure_entry`, because the
// SDK's linker script has no place for the stubs the linker would make.
// `ns_caller` is whether the veneer was entered from Non-secure state.
extern void secure_log_veneer(void);

uint32_t secure_log(uint32_t code, uint32_t value, uint32_t ns_caller) {
    gateway_calls++;
    if (code == 1)
        printf("ns: hello ns_caller=%lu\n", (unsigned long)ns_caller);
    else
        printf("ns: timer irq %lx\n", (unsigned long)value);
    return gateway_calls;
}

// A BusFault taken from Non-secure code, in Secure state (AIRCR.BFHFNMINS is
// clear). The frame is on the Non-secure main stack: record what the fault
// was, hand the Non-secure code a marker in r0 and resume it after the
// two-byte load that faulted.
static volatile uint32_t denied_cfsr, denied_bfar;

static void busfault_handler(void) {
    uint32_t *frame;
    __asm volatile("mrs %0, msp_ns" : "=r"(frame));
    denied_cfsr = CFSR;
    denied_bfar = BFAR;
    CFSR = denied_cfsr;
    frame[0] = 0xdead;
    frame[6] += 2;
}

static void securefault_handler(void) {
    printf("s: securefault sfsr=%08lx sfar=%08lx\n", (unsigned long)SFSR, (unsigned long)SFAR);
    printf("done\n");
    for (;;)
        __asm volatile("wfi");
}

int main(void) {
    stdio_init_all();
    printf("trustzone: start\n");

    memcpy((void *)NS_BASE, ns_blob, (size_t)(ns_blob_end - ns_blob));

    // The SAU is on already (the boot ROM's region 7 covers the ROM). Region
    // 0 makes the upper half of SRAM Non-secure; region 1 makes the granule
    // holding the gateway's veneer Non-secure-callable.
    uintptr_t veneer = (uintptr_t)secure_log_veneer & ~1u;
    SAU_RNR = 0;
    SAU_RBAR = NS_BASE;
    SAU_RLAR = (NS_LIMIT & ~0x1fu) | 1;
    SAU_RNR = 1;
    SAU_RBAR = veneer & ~0x1fu;
    SAU_RLAR = (veneer & ~0x1fu) | 3;
    SAU_CTRL = 1;
    __asm volatile("dsb\n isb");
    printf("s: sau %08lx tt=%08lx\n", (unsigned long)SAU_RLAR,
           (unsigned long)cmse_TT((void *)NS_BASE).value);

    // TIMER0 to both worlds — and TIMER1, like every other peripheral, left
    // as it resets: Secure only. TIMER0's first alarm interrupt to the
    // Non-secure world, and somewhere to report a BusFault and a SecureFault.
    accessctrl_hw->timer[0] = ACCESSCTRL_PASSWORD_BITS | 0xff;
    printf("s: accessctrl timer0=%02lx timer1=%02lx\n", (unsigned long)accessctrl_hw->timer[0],
           (unsigned long)accessctrl_hw->timer[1]);
    NVIC_ITNS0 |= 1u << TIMER0_IRQ_0;
    exception_set_exclusive_handler(BUSFAULT_EXCEPTION, busfault_handler);
    exception_set_exclusive_handler(SECUREFAULT_EXCEPTION, securefault_handler);
    SHCSR |= (1u << 19) | (1u << 17);

    VTOR_NS = NS_BASE;
    __asm volatile("msr msp_ns, %0" : : "r"(NS_STACK_TOP));

    ns_call_t ns_main = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_main_offset + 1);
    uint32_t r = ns_main((uint32_t)(uintptr_t)secure_log_veneer);
    printf("s: back %lx calls=%lu\n", (unsigned long)r, (unsigned long)gateway_calls);

    ns_call_t ns_denied = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_denied_offset + 1);
    r = ns_denied(0);
    printf("s: denied %lx cfsr=%08lx bfar=%08lx\n", (unsigned long)r,
           (unsigned long)denied_cfsr, (unsigned long)denied_bfar);
    // The same register from here is an ordinary read.
    volatile uint32_t raw = REG(0x400b8028);
    (void)raw;
    printf("s: timer1 readable\n");

    ns_call_t ns_fault = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_fault_offset + 1);
    ns_fault(0);
    printf("s: no fault\n");
    printf("done\n");
    for (;;)
        tight_loop_contents();
}
