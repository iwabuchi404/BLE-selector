# CDC送受信診断 (Pro Micro nRF52840 / nice!nano 用)
# USB-CDCのTX/RX生死をLEDなしで確認する。 heartbeat TX + 受信エコー。
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cdc_diag)
target_sources(app PRIVATE src/main.c)
