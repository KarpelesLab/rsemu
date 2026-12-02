// tests/rp2350_usb_host.rs: the RP2350's USB controller as a host. TinyUSB's
// host stack enumerates whatever is plugged into the board and, if it is a
// HID device, prints each report it sends. Everything is said on UART0.
#include <stdio.h>
#include "pico/stdlib.h"
#include "tusb.h"

void tuh_mount_cb(uint8_t dev_addr) {
    uint16_t vid = 0, pid = 0;
    tuh_vid_pid_get(dev_addr, &vid, &pid);
    printf("mount %u %04x:%04x\n", dev_addr, vid, pid);
}

void tuh_umount_cb(uint8_t dev_addr) {
    printf("unmount %u\n", dev_addr);
}

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t idx, uint8_t const *report_desc, uint16_t desc_len) {
    (void)report_desc;
    printf("hid %u.%u protocol %u descriptor %u\n", dev_addr, idx,
           tuh_hid_interface_protocol(dev_addr, idx), desc_len);
    if (!tuh_hid_receive_report(dev_addr, idx)) {
        printf("receive failed\n");
    }
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t idx) {
    printf("hid %u.%u gone\n", dev_addr, idx);
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t idx, uint8_t const *report, uint16_t len) {
    printf("report");
    for (uint16_t i = 0; i < len; i++) {
        printf(" %02x", report[i]);
    }
    printf("\n");
    if (!tuh_hid_receive_report(dev_addr, idx)) {
        printf("receive failed\n");
    }
}

int main(void) {
    stdio_init_all();
    printf("rp2350: usb host\n");
    if (!tuh_init(0)) {
        printf("tuh_init failed\n");
    }
    printf("ready\n");
    for (;;) {
        tuh_task();
    }
}
