/// The programs both boards keep running, from the survey, with what each
/// must print. An example that needs hardware a bare Pico 2 does not have
/// (a sensor, a display, a jumper between two pins, Wi-Fi), an OTP key, a
/// second board or a USB host for its device class is not here; neither is
/// a `no_flash` image, which is loaded into RAM over USB rather than run
/// from flash.
pub(crate) const EXAMPLES: &[Example] = &[
    Example {
        path: "adc/hello_adc/hello_adc",
        expect: &["ADC Example, measuring GPIO26", "Raw value: 0x000"],
        ..EXAMPLE
    },
    Example {
        path: "adc/onboard_temperature/onboard_temperature",
        expect: &["Onboard temperature = 27.1"],
        ..EXAMPLE
    },
    Example {
        path: "adc/dma_capture/adc_dma_capture",
        expect: &["Arming DMA", "Starting capture", "Capture finished"],
        ..EXAMPLE
    },
    Example {
        path: "clocks/detached_clk_peri/clocks_detached_clk_peri",
        expect: &[
            "Measuring system clock with frequency counter:133000 kHz",
            "Measuring system clock with frequency counter:66500 kHz",
        ],
        ..EXAMPLE
    },
    Example {
        path: "clocks/hello_48MHz/hello_48MHz",
        expect: &[
            "pll_sys  = 150000kHz",
            "pll_usb  = 48000kHz",
            "rosc     = 11000kHz",
            "clk_sys  = 48000kHz",
            "Hello, 48MHz",
        ],
        ..EXAMPLE
    },
    Example {
        path: "clocks/hello_resus/hello_resus",
        expect: &["Hello resus", "Resus event fired"],
        ..EXAMPLE
    },
    Example {
        path: "cmake/build_variants/build_variant2",
        expect: &["The common thing is 123", "The binary local thing is 789", "A little extra"],
        ..EXAMPLE
    },
    Example {
        path: "dcp/hello_dcp/hello_dcp",
        expect: &[
            "Hello, DCP!",
            "(1,2,3).(4,5,6)=32",
            "(1+pow(2,-20),2,3).(1-pow(2,-20),5,6)=28.999999999999091",
        ],
        not_on: &["rp2350a-riscv"],
        ..EXAMPLE
    },
    Example {
        path: "divider/hello_divider",
        expect: &["Hello, divider!", "123456/-321 = -384 remainder 192"],
        ..EXAMPLE
    },
    Example {
        path: "dma/control_blocks/dma_control_blocks",
        expect: &["Transferring one word at a time.", "DMA finished."],
        ..EXAMPLE
    },
    Example {
        path: "dma/hello_dma/hello_dma",
        expect: &["Hello, world! (from DMA)"],
        ..EXAMPLE
    },
    Example {
        path: "dma/sniff_crc/sniff_crc",
        expect: &["Completed DMA sniff of 13 byte buffer", "CRC32 check is good"],
        ..EXAMPLE
    },
    Example {
        path: "flash/partition_info/partition_info",
        expect: &["partitions:", "\"Read only Data\""],
        // On RISC-V the toolchain's newlib `stpcpy` stores a word to an
        // unaligned address, which Hazard3 traps (datasheet §3.8.4: it
        // "requires natural alignment of all accesses") as the model does.
        not_on: &["rp2350a-riscv"],
        ..EXAMPLE
    },
    Example {
        path: "flash/program/flash_program",
        expect: &["Generated random data:", "Programming successful!"],
        ..EXAMPLE
    },
    Example {
        path: "flash/runtime_flash_permissions/runtime_flash_permissions",
        expect: &[
            "Not permitted, as expected",
            "Read successful - read first 2 words",
            "Attempt to read later in flash",
            "Not permitted, as expected",
        ],
        ..EXAMPLE
    },
    Example {
        path: "flash/xip_stream/flash_xip_stream",
        expect: &["Starting DMA", "DMA complete", "Data check OK"],
        ..EXAMPLE
    },
    Example {
        path: "hello_world/serial/hello_serial",
        expect: &["Hello, world!\r\nHello, world!"],
        ..EXAMPLE
    },
    Example {
        path: "hello_world/usb/hello_usb",
        expect: &["Hello, world!\r\nHello, world!"],
        usb: true,
        ms: 3000,
        ..EXAMPLE
    },
    Example {
        path: "i2c/bus_scan/i2c_bus_scan",
        expect: &["I2C Bus Scan", "70 .  .  .", "Done."],
        ..EXAMPLE
    },
    Example {
        path: "interp/hello_interp/hello_interp",
        expect: &["9 times table:", "Masking:", "ACCUM0 = 1234abcd", "Lane result crossover:"],
        ..EXAMPLE
    },
    Example {
        path: "multicore/hello_multicore/hello_multicore",
        expect: &["It's all gone well on core 0!", "Its all gone well on core 1!"],
        ..EXAMPLE
    },
    Example {
        path: "multicore/multicore_runner/multicore_runner",
        expect: &["Factorial 10 is 3628800", "Fibonacci 10 is 55"],
        ..EXAMPLE
    },
    Example {
        path: "multicore/multicore_runner_queue/multicore_runner_queue",
        expect: &["Factorial 10 is 3628800", "Fibonacci 10 is 55"],
        ..EXAMPLE
    },
    Example {
        path: "otp/hello_otp/hello_otp",
        expect: &[
            "ECC Data read is \"Hello from OTP\"",
            "Overwrite of ECC data failed as expected",
            "OTP Software Lock Done",
            "Locked read failed as expected",
        ],
        ..EXAMPLE
    },
    Example {
        path: "pio/addition/pio_addition",
        expect: &["Doing some random additions:", "33 + 43 = 76"],
        ..EXAMPLE
    },
    Example {
        path: "pio/pio_blink/pio_blink",
        expect: &["Blinking pin 3 at 4 Hz"],
        ..EXAMPLE
    },
    Example {
        path: "pio/pwm/pio_pwm",
        expect: &["Level = 0", "Level = 1", "Level = 2"],
        ..EXAMPLE
    },
    Example {
        path: "pio/spi/pio_spi_loopback",
        expect: &["CPHA = 0, CPOL = 0", "OK", "CPHA = 1, CPOL = 1"],
        ..EXAMPLE
    },
    Example {
        path: "pio/i2c/pio_i2c_bus_scan",
        expect: &["PIO I2C Bus Scan"],
        ..EXAMPLE
    },
    Example {
        path: "pio/ws2812/pio_ws2812",
        expect: &["WS2812 Smoke Test, using pin 2"],
        ..EXAMPLE
    },
    Example {
        path: "reset/hello_reset/hello_reset",
        expect: &["Hello, reset!"],
        ..EXAMPLE
    },
    Example {
        path: "sha/mbedtls_sha256/mbedtls_sha256",
        expect: &["Test passed"],
        ..EXAMPLE
    },
    Example {
        path: "sha/sha256/hello_sha256",
        expect: &["Text: 445 bytes", "Result:"],
        ..EXAMPLE
    },
    Example {
        path: "spi/spi_dma/spi_dma",
        expect: &["Starting DMAs...", "Done. Checking...All good"],
        ..EXAMPLE
    },
    Example {
        path: "system/boot_info/boot_info",
        expect: &["boot_type: 0", "image launched"],
        ..EXAMPLE
    },
    Example {
        path: "system/narrow_io_write/narrow_io_write",
        expect: &["Should be 0xdeadbeef: 0xdeadbeef", "Should be 0xf00df00d: 0xf00df00d"],
        ..EXAMPLE
    },
    Example {
        path: "system/rand/rand",
        expect: &["Random 32bits", "Random 64bits", "Random 128bits"],
        ..EXAMPLE
    },
    Example {
        path: "system/unique_board_id/unique_board_id",
        expect: &["Unique identifier:"],
        ..EXAMPLE
    },
    Example {
        path: "timer/hello_timer/hello_timer",
        expect: &["Hello Timer!", " fired!", "Repeat at", "cancelled... 1", "Done"],
        ms: 13_000,
        ..EXAMPLE
    },
    Example {
        path: "timer/periodic_sampler/periodic_sampler",
        expect: &["Got 0: 100", "Got 1: 200", "Got 2: 300"],
        ..EXAMPLE
    },
    Example {
        path: "timer/timer_lowlevel/timer_lowlevel",
        expect: &["Timer lowlevel!", "Alarm IRQ fired"],
        ms: 3000,
        ..EXAMPLE
    },
    Example {
        path: "uart/hello_uart/hello_uart",
        expect: &["Hello, UART!"],
        ..EXAMPLE
    },
    Example {
        path: "watchdog/hello_watchdog/hello_watchdog",
        expect: &[
            "Clean boot",
            "Updating watchdog 4",
            "Waiting to be rebooted by watchdog",
            "Rebooted by Watchdog!",
        ],
        ..EXAMPLE
    },
];
