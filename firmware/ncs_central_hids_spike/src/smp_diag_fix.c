/*
 * NCS 3.4.0 Zephyr SMP diagnostic symbol definitions.
 *
 * The Zephyr Bluetooth host smp.c in NCS 3.4.0 references these symbols as
 * extern but they are not defined anywhere in the SDK. Define them here to
 * satisfy the linker.
 */
#include <stdint.h>

volatile uint8_t smp_complete_status;
volatile uint8_t smp_local_fail_reason;
volatile uint8_t smp_peer_fail_reason;
