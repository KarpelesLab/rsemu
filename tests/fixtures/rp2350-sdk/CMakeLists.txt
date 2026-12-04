# The pico-sdk fixture for tests/rp2350_sdk.rs. Built by
# `scripts/fetch-testdata.sh rp2350-sdk` against a pinned pico-sdk; nothing
# here is compiled by `cargo test`.
cmake_minimum_required(VERSION 3.13)
# `-DPICO_PLATFORM=rp2350-riscv` builds the same sources for the Hazard3 cores
# (the `rp2350a-riscv` board; tests/rp2350_riscv.rs).
if(NOT DEFINED PICO_PLATFORM)
  set(PICO_PLATFORM rp2350-arm-s)
endif()
set(PICO_BOARD pico2)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(rsemu_rp2350_fixture C CXX ASM)
pico_sdk_init()

add_executable(hello hello.c)
target_link_libraries(hello pico_stdlib)
pico_enable_stdio_uart(hello 1)
pico_enable_stdio_usb(hello 0)
pico_add_extra_outputs(hello)

add_executable(system system.c)
target_link_libraries(system pico_stdlib pico_multicore hardware_flash hardware_watchdog)
pico_enable_stdio_uart(system 1)
pico_enable_stdio_usb(system 0)
pico_add_extra_outputs(system)

# tests/rp2350_spi_i2c.rs. GPIO goes through the SIO registers rather than
# coprocessor 0, so the chip-select pin needs nothing but `rp.sio`.
add_executable(bus bus.c)
target_link_libraries(bus pico_stdlib hardware_spi hardware_i2c)
target_compile_definitions(bus PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
pico_enable_stdio_uart(bus 1)
pico_enable_stdio_usb(bus 0)
pico_add_extra_outputs(bus)

# tests/rp2350_coproc.rs: the GPIO coprocessor and the double-precision
# coprocessor, both of which pico-sdk uses by default on Arm. The baud rate is
# only so that a few thousand lines of results do not take seconds to send.
add_executable(gpio_dcp gpio_dcp.c)
target_link_libraries(gpio_dcp pico_stdlib)
target_compile_definitions(gpio_dcp PRIVATE PICO_DEFAULT_UART_BAUD_RATE=921600)
pico_enable_stdio_uart(gpio_dcp 1)
pico_enable_stdio_usb(gpio_dcp 0)
pico_add_extra_outputs(gpio_dcp)

# tests/rp2350_dcp_random.rs: about a hundred thousand pseudo-random operand
# pairs through every `double` routine, hashed a chunk at a time.
add_executable(dcp_random dcp_random.c)
target_link_libraries(dcp_random pico_stdlib)
pico_enable_stdio_uart(dcp_random 1)
pico_enable_stdio_usb(dcp_random 0)
pico_add_extra_outputs(dcp_random)

# tests/rp2350_dma_pwm_adc.rs. The GPIO coprocessor is switched off so that
# nothing here depends on CP0.
add_executable(dma_pwm_adc dma_pwm_adc.c)
target_compile_definitions(dma_pwm_adc PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
target_link_libraries(dma_pwm_adc pico_stdlib hardware_dma hardware_pwm hardware_adc)
pico_enable_stdio_uart(dma_pwm_adc 1)
pico_enable_stdio_usb(dma_pwm_adc 0)
pico_add_extra_outputs(dma_pwm_adc)

# tests/rp2350_resets.rs: every peripheral reset through RESETS and brought
# back, then a watchdog reboot. GPIO goes through the SIO registers.
add_executable(resets resets.c)
target_compile_definitions(resets PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
target_link_libraries(resets pico_stdlib hardware_adc hardware_i2c hardware_pwm
    hardware_resets hardware_spi hardware_uart hardware_watchdog)
pico_enable_stdio_uart(resets 1)
pico_enable_stdio_usb(resets 0)
pico_add_extra_outputs(resets)

# tests/rp2350_pio.rs. The programs in pio.pio go through the SDK's own
# pioasm. Like `bus`, GPIO setup goes through the SIO registers.
add_executable(pio pio.c)
pico_generate_pio_header(pio ${CMAKE_CURRENT_LIST_DIR}/pio.pio)
target_link_libraries(pio pico_stdlib hardware_pio)
target_compile_definitions(pio PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
pico_enable_stdio_uart(pio 1)
pico_enable_stdio_usb(pio 0)
pico_add_extra_outputs(pio)

# tests/rp2350_hstx.rs: the HSTX polled, and as pico-examples'
# dvi_out_hstx_encoder drives it. GPIO goes through the SIO registers.
add_executable(hstx hstx.c)
target_compile_definitions(hstx PRIVATE PICO_USE_GPIO_COPROCESSOR=0
    PICO_DEFAULT_UART_BAUD_RATE=921600)
target_link_libraries(hstx pico_stdlib hardware_dma hardware_resets)
pico_enable_stdio_uart(hstx 1)
pico_enable_stdio_usb(hstx 0)
pico_add_extra_outputs(hstx)

# tests/rp2350_wires.rs: one peripheral receiving what another sends, bit by
# bit over a jumper.
add_executable(wires wires.c)
target_compile_definitions(wires PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
target_link_libraries(wires pico_stdlib hardware_uart hardware_spi)
pico_enable_stdio_uart(wires 1)
pico_enable_stdio_usb(wires 0)
pico_add_extra_outputs(wires)

# tests/rp2350_i2c_wires.rs: I2C master and slave, PIO I2C and PIO SPI over
# jumpers. i2c_wires.pio carries pico-examples' pio/i2c and pio/spi
# programs (BSD-3-Clause).
add_executable(i2c_wires i2c_wires.c)
pico_generate_pio_header(i2c_wires ${CMAKE_CURRENT_LIST_DIR}/i2c_wires.pio)
target_compile_definitions(i2c_wires PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
target_link_libraries(i2c_wires pico_stdlib hardware_i2c hardware_pio hardware_spi
    pico_i2c_slave)
pico_enable_stdio_uart(i2c_wires 1)
pico_enable_stdio_usb(i2c_wires 0)
pico_add_extra_outputs(i2c_wires)

# tests/rp2350_mtime.rs: the SIO's RISC-V platform timer, which both
# architectures can use.
add_executable(mtime mtime.c)
target_link_libraries(mtime pico_stdlib hardware_riscv_platform_timer)
pico_enable_stdio_uart(mtime 1)
pico_enable_stdio_usb(mtime 0)
pico_add_extra_outputs(mtime)

# tests/rp2350_uart_boot.rs: an image linked to run from SRAM, which the
# boot ROM's UART bootloader loads and boots.
add_executable(uart_ram uart_ram.c)
pico_set_binary_type(uart_ram no_flash)
target_link_libraries(uart_ram pico_stdlib)
pico_enable_stdio_uart(uart_ram 1)
pico_enable_stdio_usb(uart_ram 0)
pico_add_extra_outputs(uart_ram)

# tests/rp2350_timing.rs: how long the SDK's sleeps and alarms really take.
# The baud rate is only so that the results do not take long to send.
add_executable(timing timing.c)
target_compile_definitions(timing PRIVATE PICO_DEFAULT_UART_BAUD_RATE=921600)
target_link_libraries(timing pico_stdlib pico_multicore hardware_pwm)
pico_enable_stdio_uart(timing 1)
pico_enable_stdio_usb(timing 0)
pico_add_extra_outputs(timing)

# tests/rp2350_multicore.rs: what one core does to the other, and how long
# it takes to get there.
add_executable(multicore multicore.c)
target_compile_definitions(multicore PRIVATE PICO_DEFAULT_UART_BAUD_RATE=921600)
target_link_libraries(multicore pico_stdlib pico_multicore pico_sync pico_util)
pico_enable_stdio_uart(multicore 1)
pico_enable_stdio_usb(multicore 0)
pico_add_extra_outputs(multicore)

# tests/rp2350_usb.rs: stdio over USB — TinyUSB's CDC-ACM device (MIT, the
# SDK's lib/tinyusb submodule) on the RP2350's USB controller, enumerated and
# talked to by a host the test plays. UART0 carries the same text.
add_executable(usb_cdc usb_cdc.c)
target_link_libraries(usb_cdc pico_stdlib)
pico_enable_stdio_uart(usb_cdc 1)
pico_enable_stdio_usb(usb_cdc 1)
pico_add_extra_outputs(usb_cdc)

# tests/rp2350_bootsel.rs: firmware that reboots into the ROM's USB
# bootloader through the ROM's `reboot` function.
add_executable(bootsel bootsel.c)
target_link_libraries(bootsel pico_stdlib)
pico_enable_stdio_uart(bootsel 1)
pico_enable_stdio_usb(bootsel 0)
pico_add_extra_outputs(bootsel)

# tests/rp2350_usb_host.rs: the same controller as a host — TinyUSB's host
# stack and its HID class driver, configured by usb_host/tusb_config.h.
add_executable(usb_host usb_host.c)
target_include_directories(usb_host PRIVATE ${CMAKE_CURRENT_LIST_DIR}/usb_host)
target_link_libraries(usb_host pico_stdlib tinyusb_host)
pico_enable_stdio_uart(usb_host 1)
pico_enable_stdio_usb(usb_host 0)
pico_add_extra_outputs(usb_host)

# tests/rp2350_reboot.rs: each kind of reset the chip gives itself — watchdog
# timeout and reboot, a WDSEL subset, POWMAN's chip-level resets, SYSRESETREQ
# — and what survives it.
add_executable(reboot reboot.c)
target_link_libraries(reboot pico_stdlib hardware_pwm hardware_watchdog)
pico_enable_stdio_uart(reboot 1)
pico_enable_stdio_usb(reboot 0)
pico_add_extra_outputs(reboot)

# benches/rp2350_realtime.rs: one executable per firmware shape it times
# (perf.c says which is which).
foreach(shape sleep:1 pwm:2 busy:3 compute:4 pingpong:5 dual:6)
    string(REPLACE ":" ";" pair ${shape})
    list(GET pair 0 name)
    list(GET pair 1 number)
    add_executable(perf_${name} perf.c)
    target_compile_definitions(perf_${name} PRIVATE PERF_SHAPE=${number}
        PICO_USE_GPIO_COPROCESSOR=0)
    target_link_libraries(perf_${name} pico_stdlib pico_multicore hardware_pwm)
    pico_enable_stdio_uart(perf_${name} 1)
    pico_enable_stdio_usb(perf_${name} 0)
    pico_add_extra_outputs(perf_${name})
endforeach()

# tests/rp2350_trustzone.rs: a Secure image that sets up and calls a
# Non-secure world. `-mcmse` is what gives `cmse_nonsecure_entry` its `SG`
# veneer and `cmse_nonsecure_call` its `BLXNS`; the Non-secure half is an
# assembly blob the Secure side copies into Non-secure RAM.
# Arm only: a Hazard3 has no security states.
if(NOT PICO_PLATFORM STREQUAL "rp2350-riscv")
    add_executable(trustzone trustzone.c trustzone_ns.S)
    target_compile_options(trustzone PRIVATE -mcmse)
    target_link_libraries(trustzone pico_stdlib hardware_exception)
    pico_enable_stdio_uart(trustzone 1)
    pico_enable_stdio_usb(trustzone 0)
    pico_add_extra_outputs(trustzone)

    # tests/rp2350_ns_view.rs: what Non-secure code is confined to — its
    # granted pins through the SIO, the GPIO coprocessor, the IO and pad
    # registers, the Non-secure SIO, and the memories ACCESSCTRL refuses it.
    add_executable(ns_view ns_view.c ns_view_ns.S)
    target_compile_options(ns_view PRIVATE -mcmse)
    target_link_libraries(ns_view pico_stdlib hardware_exception hardware_dma)
    pico_enable_stdio_uart(ns_view 1)
    pico_enable_stdio_usb(ns_view 0)
    pico_add_extra_outputs(ns_view)
endif()

# tests/rp2350_lowpower.rs: the DORMANT state on either oscillator, woken by
# a pin or by the always-on timer, and the switched core powered down and
# brought back by the alarm.
add_executable(lowpower lowpower.c)
target_link_libraries(lowpower pico_stdlib hardware_powman hardware_xosc hardware_pll)
pico_enable_stdio_uart(lowpower 1)
pico_enable_stdio_usb(lowpower 0)
pico_add_extra_outputs(lowpower)

# tests/rp2350_clockgate.rs: the top-level clock gates and the SLEEP state —
# deep sleep with SLEEP_EN keeping the timer, with it keeping only POWMAN,
# and a plain wfi beside them.
add_executable(clockgate clockgate.c)
target_link_libraries(clockgate pico_stdlib hardware_powman hardware_pwm)
pico_enable_stdio_uart(clockgate 1)
pico_enable_stdio_usb(clockgate 0)
pico_add_extra_outputs(clockgate)

# tests/rp2350_secure_boot.rs: images the boot ROM has to *verify* — hashed,
# signed with a secp256k1 key whose SHA-256 goes into OTP, and a pair at two
# versions for the A and B partitions of secure_pt.json. Built for RISC-V
# too (tests/rp2350_riscv_secure_boot.rs): the ROM checks a hash on either
# architecture, and the OTP that enables secure boot is what forces the Arm
# cores (datasheet §3.9).
#
# picotool seals an image with Mbed TLS, which it finds in the SDK's
# lib/mbedtls submodule; `scripts/fetch-testdata.sh rp2350` checks that out.
# Without it there is no `picotool seal` and these targets are left out.
#
# The signing key is made here, into the build directory, so that no private
# key is in this repository; the OTP rows that go with it are written beside
# the image as secure_signed.otp.json, which is what the test programs.
if(EXISTS ${PICO_SDK_PATH}/lib/mbedtls/library)
    set(SECURE_KEY ${CMAKE_BINARY_DIR}/secure-test-key.pem)
    if(NOT EXISTS ${SECURE_KEY})
        find_program(OPENSSL_EXECUTABLE openssl REQUIRED)
        execute_process(
            COMMAND ${OPENSSL_EXECUTABLE} ecparam -name secp256k1 -genkey -noout -out ${SECURE_KEY}
            RESULT_VARIABLE secure_key_result)
        if(secure_key_result)
            message(FATAL_ERROR "openssl could not make a secp256k1 key for the secure-boot fixture")
        endif()
    endif()

    add_executable(secure_signed secure.c)
    target_link_libraries(secure_signed pico_stdlib)
    pico_enable_stdio_uart(secure_signed 1)
    pico_enable_stdio_usb(secure_signed 0)
    pico_sign_binary(secure_signed ${SECURE_KEY})
    pico_hash_binary(secure_signed)
    pico_set_otp_key_output_file(secure_signed ${CMAKE_BINARY_DIR}/secure_signed.otp.json)
    pico_add_extra_outputs(secure_signed)

    add_executable(secure_hashed secure.c)
    target_link_libraries(secure_hashed pico_stdlib)
    pico_enable_stdio_uart(secure_hashed 1)
    pico_enable_stdio_usb(secure_hashed 0)
    pico_hash_binary(secure_hashed)
    pico_add_extra_outputs(secure_hashed)

    foreach(version 1 2)
        add_executable(secure_v${version} secure.c)
        target_compile_definitions(secure_v${version} PRIVATE FIXTURE_VERSION=${version})
        target_link_libraries(secure_v${version} pico_stdlib)
        pico_enable_stdio_uart(secure_v${version} 1)
        pico_enable_stdio_usb(secure_v${version} 0)
        pico_set_binary_version(secure_v${version} MAJOR ${version} MINOR 0)
        pico_hash_binary(secure_v${version})
        pico_add_extra_outputs(secure_v${version})
    endforeach()

    # Not `.bin`: every `.bin` here is a firmware image to the tests that
    # run them all (tests/rp2350_resume.rs), and this is a partition table.
    add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/secure_pt.img
        COMMAND picotool partition create --quiet
            ${CMAKE_CURRENT_LIST_DIR}/secure_pt.json ${CMAKE_BINARY_DIR}/secure_pt.img -t bin
        DEPENDS picotool ${CMAKE_CURRENT_LIST_DIR}/secure_pt.json
        VERBATIM)
    add_custom_target(secure_pt ALL DEPENDS ${CMAKE_BINARY_DIR}/secure_pt.img)
endif()

# tests/rp2350_pinmux.rs: the UART, PWM, SPI and I2C signals on the pins.
# pinmux.pio carries pico-examples' uart_rx (BSD-3-Clause).
add_executable(pinmux pinmux.c)
pico_generate_pio_header(pinmux ${CMAKE_CURRENT_LIST_DIR}/pinmux.pio)
target_link_libraries(pinmux pico_stdlib hardware_pio hardware_pwm hardware_i2c
    hardware_spi hardware_uart)
pico_enable_stdio_uart(pinmux 1)
pico_enable_stdio_usb(pinmux 0)
pico_add_extra_outputs(pinmux)

# tests/rp2350_uart_timing.rs: the time a UART takes — frames, BUSY and TXFE,
# UARTEN in the middle of a character, the transmit interrupt's transition,
# the receive timeout in loopback, and a line of stdio.
add_executable(uart_timing uart_timing.c)
target_link_libraries(uart_timing pico_stdlib hardware_uart)
pico_enable_stdio_uart(uart_timing 1)
pico_enable_stdio_usb(uart_timing 0)
pico_add_extra_outputs(uart_timing)

# tests/rp2350_pin_waves.rs: waveforms on pins nobody observes, as software
# reads them — INTR's raw edge latch, a forced PIO instruction, SPI pins.
add_executable(pin_waves pin_waves.c)
target_link_libraries(pin_waves pico_stdlib hardware_pio hardware_pwm hardware_spi
    hardware_uart)
pico_enable_stdio_uart(pin_waves 1)
pico_enable_stdio_usb(pin_waves 0)
pico_add_extra_outputs(pin_waves)

# tests/rp2350_uart_rx.rs: the host's characters arriving at the line's rate —
# a frame apart, overrunning a reader too slow, the receive interrupt at its
# FIFO level, and DMAONERR holding the receive DMA request.
add_executable(uart_rx uart_rx.c)
target_link_libraries(uart_rx pico_stdlib hardware_uart hardware_dma)
pico_enable_stdio_uart(uart_rx 1)
pico_enable_stdio_usb(uart_rx 0)
pico_add_extra_outputs(uart_rx)

# tests/rp2350_i2c_fidelity.rs: two I2C masters contending, the START byte,
# disabling a master and a slave mid-transfer, spike suppression timed by a
# PIO pulse, I2C0 on the QSPI bank's USB pins, and the writes the hardware
# corrects. The PIO program is hand-assembled in the C source.
add_executable(i2c_fidelity i2c_fidelity.c)
target_compile_definitions(i2c_fidelity PRIVATE PICO_USE_GPIO_COPROCESSOR=0)
target_link_libraries(i2c_fidelity pico_stdlib hardware_i2c hardware_pio)
pico_enable_stdio_uart(i2c_fidelity 1)
pico_enable_stdio_usb(i2c_fidelity 0)
pico_add_extra_outputs(i2c_fidelity)
