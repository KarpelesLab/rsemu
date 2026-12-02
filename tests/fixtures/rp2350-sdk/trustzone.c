// tests/rp2350_trustzone.rs: a Secure pico-sdk image that sets up a
// Non-secure world and uses it.
//
// The Secure side (this file, built `-mcmse`) copies a small Non-secure
// program (`trustzone_ns.S`) into the upper half of SRAM, gives that half to
// Non-secure state in the SAU, opens TIMER0 to it in ACCESSCTRL, routes
// TIMER0's first alarm interrupt to it in NVIC_ITNS, points VTOR_NS and
// MSP_NS at it, and calls it with BLXNS. The Non-secure program calls back
// through a secure gateway (an `SG` veneer, in `trustzone_ns.S`), takes its own timer
// interrupt, calls back again and returns; then the Secure side calls a
// second Non-secure function that reads Secure memory, and reports the
// SecureFault that raises.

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
#define NVIC_ITNS0 REG(0xe000e380)
#define VTOR_NS REG(0xe002ed08)

// trustzone_ns.S.
extern const uint8_t ns_blob[], ns_blob_end[];
extern const uint32_t ns_main_offset, ns_fault_offset;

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

    // TIMER0 to both worlds, its first alarm's interrupt to the Non-secure
    // one, and somewhere to report a SecureFault.
    accessctrl_hw->timer[0] = ACCESSCTRL_PASSWORD_BITS | 0xff;
    NVIC_ITNS0 |= 1u << TIMER0_IRQ_0;
    exception_set_exclusive_handler(SECUREFAULT_EXCEPTION, securefault_handler);
    SHCSR |= 1u << 19;

    VTOR_NS = NS_BASE;
    __asm volatile("msr msp_ns, %0" : : "r"(NS_STACK_TOP));

    ns_call_t ns_main = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_main_offset + 1);
    uint32_t r = ns_main((uint32_t)(uintptr_t)secure_log_veneer);
    printf("s: back %lx calls=%lu\n", (unsigned long)r, (unsigned long)gateway_calls);

    ns_call_t ns_fault = (ns_call_t)cmse_nsfptr_create(NS_BASE + ns_fault_offset + 1);
    ns_fault(0);
    printf("s: no fault\n");
    printf("done\n");
    for (;;)
        tight_loop_contents();
}
