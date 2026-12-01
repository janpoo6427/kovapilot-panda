#include "config.h"
#include "can.h"

bool can_init(uint8_t can_number) { return true; }
void process_can(uint8_t can_number) { }
//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

typedef struct harness_configuration harness_configuration;
void can_tx_comms_resume_usb(void) { };
void can_tx_comms_resume_spi(void) { };
void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }

#include "health.h"
#include "sys/faults.h"
#include "libc.h"
#include "boards/board_declarations.h"
#ifdef LIBPANDA_FAKE_KEEP
// opendbc with SAFETY_KEEP_TX_HOOKS defines the real hooks in safety.h: they get other names here, so the stand-in below is
// what drivers/can_common.h calls in libpanda_keep.so (libpanda.so keeps the real ones)
#define safety_tx_kept opendbc_safety_tx_kept
#define safety_rx_tx_hook opendbc_safety_rx_tx_hook
#define safety_fwd_replace opendbc_safety_fwd_replace
#define safety_fwd_replace_source opendbc_safety_fwd_replace_source
#define safety_fwd_replace_wanted opendbc_safety_fwd_replace_wanted
#endif
#include "opendbc/safety/safety.h"
#ifdef LIBPANDA_FAKE_KEEP
#undef safety_tx_kept
#undef safety_rx_tx_hook
#undef safety_fwd_replace
#undef safety_fwd_replace_source
#undef safety_fwd_replace_wanted
#endif
#include "main_definitions.h"

#ifdef LIBPANDA_FAKE_KEEP
// KOVA, test only (libpanda_keep.so): stands in for a safety mode with SAFETY_KEEP_TX_HOOKS so the firmware side in
// drivers/can_common.h is tested on its own, with or without the opendbc hooks. It keeps one accepted frame of
// fake_keep_addr on bus 0 and hands it back when a frame with the same id comes in on bus 0, once.
#ifndef SAFETY_KEEP_TX_HOOKS
#define SAFETY_KEEP_TX_HOOKS
#endif
uint32_t fake_keep_addr = 0U;
uint32_t fake_keep_asked = 0U;
uint32_t fake_rx_tx_asked = 0U;
bool fake_kept_pending = false;
CANPacket_t fake_kept;
bool safety_tx_kept(const CANPacket_t *msg) {
  fake_keep_asked += 1U;
  bool keep = (fake_keep_addr != 0U) && (msg->addr == fake_keep_addr) && (msg->bus == 0U);
  if (keep) {
    fake_kept = *msg;
    fake_kept_pending = true;
  }
  return keep;
}
bool safety_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send) {
  fake_rx_tx_asked += 1U;
  bool send = fake_kept_pending && (msg->addr == fake_keep_addr) && (msg->bus == 0U);
  if (send) {
    *to_send = fake_kept;
    fake_kept_pending = false;
  }
  return send;
}

// KOVA kova_hdasync_1201 (SAFETY_FWD_REPLACE_HOOKS): a kept frame of fake_source_addr only gives bytes for forwarded copies
// (no wait for a received frame); can_fwd_replace puts 0x80 into byte 2 of a forwarded copy of fake_source_addr
#ifndef SAFETY_FWD_REPLACE_HOOKS
#define SAFETY_FWD_REPLACE_HOOKS
#endif
uint32_t fake_source_addr = 0U;
uint32_t fake_source_asked = 0U;
uint32_t fake_replace_asked = 0U;
bool safety_fwd_replace_source(const CANPacket_t *msg) {
  fake_source_asked += 1U;
  return (fake_source_addr != 0U) && (msg->addr == fake_source_addr);
}
bool safety_fwd_replace_wanted(const CANPacket_t *msg) {
  return (fake_source_addr != 0U) && (msg->addr == fake_source_addr);
}
bool safety_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  fake_replace_asked += 1U;
  bool replaced = (fake_source_addr != 0U) && (msg->addr == fake_source_addr);
  if (replaced) {
    to_send->data[2] = 0x80U;
  }
  return replaced;
}
#endif

#include "drivers/can_common.h"

can_ring *rx_q = &can_rx_q;
can_ring *tx1_q = &can_tx1_q;
can_ring *tx2_q = &can_tx2_q;
can_ring *tx3_q = &can_tx3_q;

#include "comms_definitions.h"
#include "can_comms.h"
