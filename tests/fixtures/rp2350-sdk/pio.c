// The three PIO blocks through pico-sdk's own driver, for
// tests/rp2350_pio.rs. That test watches GP2, GP3 and GP6 from outside and
// times every edge, so the pin numbers and the dividers here are half of a
// contract: change one and change the other.
//
// Built with PICO_USE_GPIO_COPROCESSOR=0 (see CMakeLists.txt). The clock
// dividers are set with the integer/fraction calls: no floating point.
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "pio.pio.h"

#define SQUARE_PIN 2
#define UART_PIN 3
#define DATA_PIN 4
#define CLOCK_PIN 5
#define LED_PIN 6

static volatile unsigned irq_count;

static void on_pio1_irq(void) {
    irq_count++;
    pio_interrupt_clear(pio1, 0);
}

// One pin as a PIO output, low, the way the SDK's examples set one up.
static void output_pin(PIO pio, uint sm, uint pin) {
    pio_sm_set_pins_with_mask(pio, sm, 0, 1u << pin);
    pio_sm_set_consecutive_pindirs(pio, sm, pin, 1, true);
    pio_gpio_init(pio, pin);
}

int main(void) {
    stdio_init_all();
    printf("rp2350: pio\n");
    printf("pio version %u, %u instructions\n",
           (unsigned)((pio0->dbg_cfginfo >> 28) & 0xf),
           (unsigned)((pio0->dbg_cfginfo >> 16) & 0x3f));

    // ---- 1. a square wave on GP2: clk_sys / 125.5, four cycles a period ----
    {
        uint offset = pio_add_program(pio0, &square_program);
        pio_sm_config c = square_program_get_default_config(offset);
        sm_config_set_set_pins(&c, SQUARE_PIN, 1);
        sm_config_set_clkdiv_int_frac8(&c, 125, 128);
        output_pin(pio0, 0, SQUARE_PIN);
        pio_sm_init(pio0, 0, offset, &c);
        pio_sm_set_enabled(pio0, 0, true);
        busy_wait_us(2000);
        pio_sm_set_enabled(pio0, 0, false);
        pio_sm_set_pins_with_mask(pio0, 0, 0, 1u << SQUARE_PIN);
        pio_remove_program(pio0, &square_program, offset);
        printf("square done\n");
    }

    // ---- 2. a UART transmitter on GP3: 115200 baud, 8N1 ----
    {
        uint offset = pio_add_program(pio0, &uart_tx_program);
        pio_sm_config c = uart_tx_program_get_default_config(offset);
        sm_config_set_out_shift(&c, true, false, 32);
        sm_config_set_out_pins(&c, UART_PIN, 1);
        sm_config_set_sideset_pins(&c, UART_PIN);
        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
        // 150 MHz / (8 * 115200) = 162.76: 162 + 195/256.
        sm_config_set_clkdiv_int_frac8(&c, 162, 195);
        pio_sm_set_pins_with_mask(pio0, 1, 1u << UART_PIN, 1u << UART_PIN);
        pio_sm_set_consecutive_pindirs(pio0, 1, UART_PIN, 1, true);
        pio_gpio_init(pio0, UART_PIN);
        pio_sm_init(pio0, 1, offset, &c);
        pio_sm_set_enabled(pio0, 1, true);
        // More characters than the joined FIFO holds, so the blocking put
        // has to wait for the state machine.
        for (const char *s = "PIO says hi\n"; *s; s++)
            pio_sm_put_blocking(pio0, 1, (uint32_t)*s);
        while (!pio_sm_is_tx_fifo_empty(pio0, 1))
            tight_loop_contents();
        // The last character is still in the shifter: a character time.
        busy_wait_us(200);
        pio_sm_set_enabled(pio0, 1, false);
        printf("uart done\n");
    }

    // ---- 3. a serial link from one state machine to another, GP4/GP5 ----
    {
        uint out = pio_add_program(pio0, &shift_out_program);
        uint in = pio_add_program(pio0, &shift_in_program);
        pio_sm_config c = shift_out_program_get_default_config(out);
        sm_config_set_out_shift(&c, false, true, 32);
        sm_config_set_out_pins(&c, DATA_PIN, 1);
        sm_config_set_sideset_pins(&c, CLOCK_PIN);
        sm_config_set_clkdiv_int_frac8(&c, 3, 0);
        output_pin(pio0, 2, DATA_PIN);
        output_pin(pio0, 2, CLOCK_PIN);
        pio_sm_init(pio0, 2, out, &c);

        c = shift_in_program_get_default_config(in);
        sm_config_set_in_shift(&c, false, true, 32);
        sm_config_set_in_pins(&c, DATA_PIN);
        pio_sm_init(pio0, 3, in, &c);

        pio_enable_sm_mask_in_sync(pio0, (1u << 2) | (1u << 3));
        const uint32_t words[3] = {0xcafef00d, 0x12345678, 0x80000001};
        printf("link:");
        for (int i = 0; i < 3; i++) {
            pio_sm_put_blocking(pio0, 2, words[i]);
            printf(" %08x", (unsigned)pio_sm_get_blocking(pio0, 3));
        }
        printf("\n");
        pio_set_sm_mask_enabled(pio0, (1u << 2) | (1u << 3), false);
    }

    // ---- 4. interrupts from PIO1 ----
    {
        uint offset = pio_add_program(pio1, &five_irqs_program);
        pio_sm_config c = five_irqs_program_get_default_config(offset);
        sm_config_set_clkdiv_int_frac8(&c, 100, 0);
        pio_sm_init(pio1, 0, offset, &c);
        irq_set_exclusive_handler(PIO1_IRQ_0, on_pio1_irq);
        pio_set_irq0_source_enabled(pio1, pis_interrupt0, true);
        irq_set_enabled(PIO1_IRQ_0, true);
        pio_sm_set_enabled(pio1, 0, true);
        busy_wait_us(500);
        printf("irqs %u, flags %x, pc %u\n", irq_count, (unsigned)pio1->irq,
               pio_sm_get_pc(pio1, 0) - offset);
        irq_set_enabled(PIO1_IRQ_0, false);
        pio_sm_set_enabled(pio1, 0, false);
    }

    // ---- 5. FIFOs and forced instructions on PIO2 ----
    {
        uint offset = pio_add_program(pio2, &complement_program);
        pio_sm_config c = complement_program_get_default_config(offset);
        sm_config_set_out_shift(&c, true, true, 32);
        sm_config_set_in_shift(&c, true, true, 32);
        pio_sm_init(pio2, 3, offset, &c);
        // While it is still disabled: instructions written to SMx_INSTR.
        pio_sm_exec(pio2, 3, pio_encode_set(pio_x, 21));
        pio_sm_exec(pio2, 3, pio_encode_in(pio_x, 32));
        printf("exec %u", (unsigned)pio_sm_get(pio2, 3));
        pio_sm_exec(pio2, 3, pio_encode_mov_not(pio_isr, pio_x));
        pio_sm_exec(pio2, 3, pio_encode_push(false, false));
        printf(" %08x\n", (unsigned)pio_sm_get(pio2, 3));

        pio_sm_set_enabled(pio2, 3, true);
        printf("complement:");
        for (uint32_t v = 1; v; v <<= 13) {
            pio_sm_put_blocking(pio2, 3, v);
            printf(" %08x", (unsigned)pio_sm_get_blocking(pio2, 3));
        }
        printf("\n");

        // Fill both FIFOs: four results wait, one is in the shifter stalled,
        // one is in the OSR and four are queued behind it.
        for (uint32_t v = 0; v < 10; v++)
            pio_sm_put(pio2, 3, v);
        busy_wait_us(10);
        printf("levels tx %u rx %u, full %d, stalled %d\n",
               pio_sm_get_tx_fifo_level(pio2, 3), pio_sm_get_rx_fifo_level(pio2, 3),
               pio_sm_is_rx_fifo_full(pio2, 3),
               (pio2->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + 3))) != 0);
        pio_sm_set_enabled(pio2, 3, false);
        pio_sm_drain_tx_fifo(pio2, 3);
        pio_sm_clear_fifos(pio2, 3);
        printf("drained tx %u rx %u\n", pio_sm_get_tx_fifo_level(pio2, 3),
               pio_sm_get_rx_fifo_level(pio2, 3));
    }

    // ---- 6. WS2812 on GP6: 800 kHz, three pixels ----
    {
        pio_clear_instruction_memory(pio0);
        uint offset = pio_add_program(pio0, &ws2812_program);
        pio_sm_config c = ws2812_program_get_default_config(offset);
        sm_config_set_sideset_pins(&c, LED_PIN);
        sm_config_set_out_shift(&c, false, true, 24);
        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
        // 150 MHz / (800 kHz * 10 cycles) = 18.75.
        sm_config_set_clkdiv_int_frac8(&c, 18, 192);
        output_pin(pio0, 0, LED_PIN);
        pio_sm_init(pio0, 0, offset, &c);
        pio_sm_set_enabled(pio0, 0, true);
        const uint32_t grb[3] = {0x00ff00, 0x123456, 0xa5c30f};
        for (int i = 0; i < 3; i++)
            pio_sm_put_blocking(pio0, 0, grb[i] << 8);
        busy_wait_us(200);
        pio_sm_set_enabled(pio0, 0, false);
        printf("ws2812 done\n");
    }

    printf("done\n");
    for (;;) {
        __asm volatile("wfi");
    }
}
