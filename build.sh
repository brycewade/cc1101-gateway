#!/bin/sh
# Builds in the ESP-IDF container and copies the images to build/.
# Intermediate files stay in a Docker volume because the Mac mount is slow.
set -e
cd "$(dirname "$0")"
mkdir -p build
docker run --rm -v "$PWD":/project -v cc1101-build:/b -w /project \
  -e IDF_CCACHE_ENABLE=1 -e CCACHE_DIR=/b/ccache espressif/idf:v5.5.7 bash -ec '
  idf.py -B /b/out -D SDKCONFIG=/b/sdkconfig build
  cd /b/out
  cp --parents flash_args bootloader/bootloader.bin partition_table/partition-table.bin \
    ota_data_initial.bin cc1101_gateway.bin /project/build/'
