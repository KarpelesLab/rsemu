#!/bin/sh
# Build the ESP-IDF images tests/esp_idf.rs boots: ESP-IDF's own
# `hello_world` example (CC0) for the ESP32 and the ESP32-S3, each with its
# second-stage bootloader and a partition table, merged into a flash image
# the size of the board's part.
#
#   scripts/build-esp-idf-images.sh <out-dir> [idf-version]
#   RSEMU_ESP_IDF_IMAGES=<out-dir> cargo test --test esp_idf
#
# Needs Docker and Espressif's published `espressif/idf` image (ESP-IDF is
# Apache-2.0; its toolchain is GCC, run here as a tool). Nothing it writes is
# committed: the images are build products of somebody else's code.
#
# The partition table holds two OTA slots and no factory app, sized for the
# boards' flash: ota_0 at 0x10000, where the boot stand-in's `app-offset`
# looks too. It is where Jade's published firmware looks for it - 0x9000 on
# the ESP32 (Jade v1.1), 0x8000 on the S3 (Jade Plus) - so a Jade app image
# can be written over hello_world's at 0x10000 and booted by the same
# bootloader.
#
# Writes, per chip (esp32: 4 MiB flash; esp32s3: 8 MiB):
#   flash-<chip>.bin        the whole flash: bootloader, table, hello_world
#   bootloader-<chip>.bin   the second-stage bootloader alone
#   partitions-<chip>.bin   the partition table alone
set -eu

out=${1:?usage: $0 <out-dir> [idf-version]}
ver=${2:-v5.4.1}
mkdir -p "$out"
out=$(cd "$out" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

for chip in esp32 esp32s3; do
    case $chip in
        esp32) size=4MB; slot=0x1f0000; second=0x200000; table=0x9000 ;;
        esp32s3) size=8MB; slot=0x3f0000; second=0x400000; table=0x8000 ;;
    esac
    mkdir -p "$work/$chip"
    {
        echo "# Name,   Type, SubType, Offset,   Size"
        echo "nvs,      data, nvs,     $((table + 0x1000)),   0x4000"
        echo "otadata,  data, ota,     0xe000,   0x2000"
        echo "ota_0,    app,  ota_0,   0x10000,  $slot"
        echo "ota_1,    app,  ota_1,   $second,  $slot"
    } > "$work/$chip/partitions.csv"
    {
        echo "CONFIG_ESPTOOLPY_FLASHSIZE_$size=y"
        echo "CONFIG_PARTITION_TABLE_OFFSET=$table"
        echo "CONFIG_PARTITION_TABLE_CUSTOM=y"
        echo "CONFIG_PARTITION_TABLE_CUSTOM_FILENAME=\"partitions.csv\""
    } > "$work/$chip/sdkconfig.defaults"
    docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "$work/$chip:/cfg" -v "$out:/out" "espressif/idf:$ver" bash -c "
            set -e
            cp -r /opt/esp/idf/examples/get-started/hello_world /tmp/p
            cp /cfg/partitions.csv /cfg/sdkconfig.defaults /tmp/p/
            cd /tmp/p
            idf.py set-target $chip >/dev/null 2>&1
            idf.py build >/tmp/build.log 2>&1 || { tail -40 /tmp/build.log; exit 1; }
            cd build
            python -m esptool --chip $chip merge_bin --fill-flash-size $size \
                -o /out/flash-$chip.bin @flash_args >/dev/null
            cp bootloader/bootloader.bin /out/bootloader-$chip.bin
            cp partition_table/partition-table.bin /out/partitions-$chip.bin
        " >/dev/null
    echo "$out/flash-$chip.bin"
done
