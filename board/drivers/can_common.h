#ifndef BOARD_DRIVERS_CAN_COMMON_H
#define BOARD_DRIVERS_CAN_COMMON_H

#include "board/drivers/drivers.h"
#include "opendbc/safety/ignition.h"

uint32_t safety_tx_blocked = 0;
uint32_t safety_rx_invalid = 0;
uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

bool can_silent = true;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#define CAN_RX_BUFFER_SIZE 4096U
#define CAN_TX_BUFFER_SIZE 416U

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#else  // kept for PC
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_BUFFER_SIZE)

// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};

// ********************* interrupt safe queue *********************
bool can_pop(can_ring *q, CANPacket_t *elem) {
  bool ret = false;

  ENTER_CRITICAL();
  if (q->w_ptr != q->r_ptr) {
    *elem = q->elems[q->r_ptr];
    if ((q->r_ptr + 1U) == q->fifo_size) {
      q->r_ptr = 0;
    } else {
      q->r_ptr += 1U;
    }
    ret = true;
  }
  EXIT_CRITICAL();

  return ret;
}

bool can_push(can_ring *q, const CANPacket_t *elem) {
  bool ret = false;
  uint32_t next_w_ptr;

  ENTER_CRITICAL();
  if ((q->w_ptr + 1U) == q->fifo_size) {
    next_w_ptr = 0;
  } else {
    next_w_ptr = q->w_ptr + 1U;
  }
  if (next_w_ptr != q->r_ptr) {
    q->elems[q->w_ptr] = *elem;
    q->w_ptr = next_w_ptr;
    ret = true;
  }
  EXIT_CRITICAL();
  if (!ret) {
    print("can_push failed!\n");
  }
  return ret;
}

uint32_t can_slots_empty(const can_ring *q) {
  uint32_t ret = 0;

  ENTER_CRITICAL();
  if (q->w_ptr >= q->r_ptr) {
    ret = q->fifo_size - 1U - q->w_ptr + q->r_ptr;
  } else {
    ret = q->r_ptr - q->w_ptr - 1U;
  }
  EXIT_CRITICAL();

  return ret;
}

void can_clear(can_ring *q) {
  ENTER_CRITICAL();
  q->w_ptr = 0;
  q->r_ptr = 0;
  EXIT_CRITICAL();
  // handle TX buffer full with zero ECUs awake on the bus
  refresh_can_tx_slots_available();
}

#ifdef SAFETY_KEEP_TX_HOOKS
// KOVA kept host frames (see can_send_kept_after_rx below): the id and bus of each frame the safety mode keeps now. Only a
// received frame with one of them runs the safety rx_tx hook; every other received frame costs one counter check. Asking
// the hook on every received frame (both safety copies, about 4,800 frames/s on the IONIQ 9) slowed the CAN interrupts
// until the camera bus TX queue overflowed and held the host frames back for 25 s (rlog 7c2--1, 2026-12-01 15:44:02,
// kova_drivefix_1201). The safety mode releases a kept frame only behind a received frame with its id on its bus
// (opendbc safety.h safety_rx_tx_hook), so nothing else changes.
#define CAN_KEPT_RX_SLOTS 4U
typedef struct {
  uint32_t addr;
  uint8_t bus;
  bool used;
} can_kept_rx_t;
static can_kept_rx_t can_kept_rx[CAN_KEPT_RX_SLOTS];
static volatile uint8_t can_kept_rx_cnt = 0U;

static void can_kept_rx_clear(void) {
  ENTER_CRITICAL();
  for (uint8_t i = 0U; i < CAN_KEPT_RX_SLOTS; i++) {
    can_kept_rx[i].used = false;
  }
  can_kept_rx_cnt = 0U;
  EXIT_CRITICAL();
}

// a frame with this id waits on this bus (once per id and bus)
static void can_kept_rx_add(uint32_t addr, uint8_t bus) {
  ENTER_CRITICAL();
  bool found = false;
  uint8_t free_slot = CAN_KEPT_RX_SLOTS;
  for (uint8_t i = 0U; i < CAN_KEPT_RX_SLOTS; i++) {
    if (can_kept_rx[i].used) {
      found = found || ((can_kept_rx[i].addr == addr) && (can_kept_rx[i].bus == bus));
    } else if (free_slot == CAN_KEPT_RX_SLOTS) {
      free_slot = i;
    } else {
    }
  }
  if (!found && (free_slot < CAN_KEPT_RX_SLOTS)) {
    can_kept_rx[free_slot].addr = addr;
    can_kept_rx[free_slot].bus = bus;
    can_kept_rx[free_slot].used = true;
    can_kept_rx_cnt += 1U;
  }
  EXIT_CRITICAL();
}

// true if a kept frame waits for this received frame (its id on its bus); the slot is freed, the safety mode decides
static bool can_kept_rx_take(const CANPacket_t *msg) {
  bool ret = false;
  if (can_kept_rx_cnt != 0U) {
    ENTER_CRITICAL();
    for (uint8_t i = 0U; i < CAN_KEPT_RX_SLOTS; i++) {
      if (can_kept_rx[i].used && (can_kept_rx[i].addr == msg->addr) && (can_kept_rx[i].bus == msg->bus)) {
        can_kept_rx[i].used = false;
        can_kept_rx_cnt -= 1U;
        ret = true;
      }
    }
    EXIT_CRITICAL();
  }
  return ret;
}
#endif

// assign CAN numbering
// bus num: CAN Bus numbers in panda, sent to/from USB
//    Min: 0; Max: 127; Bit 7 marks message as receipt (bus 129 is receipt for but 1)
// cans: Look up MCU can interface from bus number
// can number: numeric lookup for MCU CAN interfaces (0 = CAN1, 1 = CAN2, etc);
// bus_lookup: Translates from 'can number' to 'bus number'.
// can_num_lookup: Translates from 'bus number' to 'can number'.
// forwarding bus: If >= 0, forward all messages from this bus to the specified bus.

// Helpers
// Panda:       Bus 0=CAN1   Bus 1=CAN2   Bus 2=CAN3
bus_config_t bus_config[PANDA_CAN_CNT] = {
  { .bus_lookup = 0U, .can_num_lookup = 0U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 1U, .can_num_lookup = 1U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 2U, .can_num_lookup = 2U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
};

void can_init_all(void) {
  #ifdef SAFETY_KEEP_TX_HOOKS
  can_kept_rx_clear();
  #endif
  for (uint8_t i=0U; i < PANDA_CAN_CNT; i++) {
    bus_config[i].canfd_enabled = false;
    can_clear(can_queues[i]);
    (void)can_init(i);
  }
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

bool can_tx_check_min_slots_free(uint32_t min) {
  return
    (can_slots_empty(&can_tx1_q) >= min) &&
    (can_slots_empty(&can_tx2_q) >= min) &&
    (can_slots_empty(&can_tx3_q) >= min);
}

static uint8_t calculate_checksum(const uint8_t *dat, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= dat[i];
  }
  return checksum;
}

void can_set_checksum(CANPacket_t *packet) {
  packet->checksum = 0U;
  packet->checksum = calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet));
}

bool can_check_checksum(CANPacket_t *packet) {
  return (calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet)) == 0U);
}

// KOVA kept host frames (carrot panda can_common.h 355~360, fdcan.h 274~279): a safety mode may accept a host frame
// in its TX hook and keep it, then hand it back when a frame it waits for is received, so the kept frame goes out on
// that bus right behind it (Hyundai CAN-FD turn signal: our SPAS2 0x16A right behind the parking ECU's own).
// The safety mode decides everything: which frames it keeps, when one goes out, and what it carries. The firmware only
// holds back what the safety mode says it keeps and sends what its rx_tx hook returns. Built only when opendbc's
// safety.h declares the two hooks (SAFETY_KEEP_TX_HOOKS); without them nothing here changes.
#ifdef SAFETY_KEEP_TX_HOOKS
void can_send_kept_after_rx(const CANPacket_t *to_push);
#endif
#ifdef SAFETY_FWD_REPLACE_HOOKS
bool can_fwd_replace(const CANPacket_t *to_push, CANPacket_t *to_send);
#endif

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  bool tx_allowed = skip_tx_hook;
  uint8_t tx_bus = bus_number;
  if (!tx_allowed) {
    mpu_safety_open();
    tx_allowed = safety_tx_hook(to_push) != 0;
    #ifdef SAFETY_KEEP_TX_HOOKS
    if (tx_allowed && safety_tx_kept(to_push)) {
      // kept by the safety mode: not queued now and not returned as rejected (see can_send_kept_after_rx)
      tx_bus = PANDA_CAN_CNT;
      #ifdef SAFETY_FWD_REPLACE_HOOKS
      // a kept frame that only gives the bytes for forwarded copies (can_fwd_replace) waits for no received frame
      if (!safety_fwd_replace_source(to_push)) {
        can_kept_rx_add(to_push->addr, bus_number);
      }
      #else
      can_kept_rx_add(to_push->addr, bus_number);
      #endif
    }
    #endif
    mpu_safety_close();
  }
  if (tx_allowed) {
    if (tx_bus < PANDA_CAN_CNT) {
      // add CAN packet to send queue
      tx_buffer_overflow += can_push(can_queues[tx_bus], to_push) ? 0U : 1U;
      process_can(CAN_NUM_FROM_BUS_NUM(tx_bus));
    }
  } else {
    safety_tx_blocked += 1U;
    to_push->returned = 0U;
    to_push->rejected = 1U;

    // data changed
    can_set_checksum(to_push);
    rx_buffer_overflow += can_push(&can_rx_q, to_push) ? 0U : 1U;
  }
}

#ifdef SAFETY_KEEP_TX_HOOKS
// Called for every received frame right after the safety RX hook. Only a frame with the id and bus of a kept frame asks
// the safety mode (can_kept_rx_take above); the frame it returns goes out now on the bus the frame came in on, without the
// TX hook again (the safety mode accepted it when it kept it).
void can_send_kept_after_rx(const CANPacket_t *to_push) {
  if (can_kept_rx_take(to_push)) {
    CANPacket_t to_send = {0};
    mpu_safety_open();
    bool send = safety_rx_tx_hook(to_push, &to_send);
    mpu_safety_close();
    if (send) {
      can_set_checksum(&to_send);
      can_send(&to_send, to_push->bus, true);
    }
  }
}
#endif

#ifdef SAFETY_FWD_REPLACE_HOOKS
// KOVA forwarded copies with other bytes (kova_hdasync_1201, Hyundai CAN-FD: the driver CRUISE_BUTTONS towards the camera
// with our MAIN/LFA/SET press bit in the driver's own frame, the driver's counter and timing): called for every forwarded
// frame after the safety RX hook, before its panda checksum. The safety mode may change the bytes of to_send (same id, bus,
// length); only frames with the id and bus the mode names reach its hook (opendbc safety.h safety_fwd_replace), so every
// other forwarded frame costs one id check. Built only when opendbc's safety.h declares it (SAFETY_FWD_REPLACE_HOOKS).
// Returns true if the safety mode changed the bytes (the copy then carries host bytes, see can_forward).
bool can_fwd_replace(const CANPacket_t *to_push, CANPacket_t *to_send) {
  bool replaced = false;
  // the check only reads the safety setup (readable while the MPU region is closed): the region opens for the named frames only
  if (safety_fwd_replace_wanted(to_push)) {
    mpu_safety_open();
    replaced = safety_fwd_replace(to_push, to_send);
    mpu_safety_close();
  }
  return replaced;
}
#endif

// KOVA kova_txfix_1202 (janpoo 12/02 05:16, plan A): a forwarded frame (one bus to another) goes into the TX queue only while
// that queue keeps CAN_FWD_MIN_SLOTS_FREE slots free, one host SPI bulk (MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER) and a margin.
// The host may send while every TX queue has a bulk free (can_tx_check_min_slots_free, refresh_can_tx_slots_available), so
// forwarded frames alone can no longer push a queue to where panda refuses the host frames. Before, on the IONIQ 9 the camera
// bus queue filled with car-to-camera forwards (about 3,300 frames/s) whenever its TX slowed down, panda refused every host
// SPI write and our SCC_CONTROL, steering, camera MDPS mirror and cluster frames stopped for up to 5.4 s (rlog 000007c8
// 23:11:17.9, also 000007c2 and 000007c3; kova_txstall_1202). A forwarded frame dropped here counts in tx_buffer_overflow
// (pandaStates txBufferOverflow) like one dropped at a full queue. A copy the safety mode changed (can_fwd_replace: it carries
// host bytes, e.g. our CRUISE_BUTTONS press or cluster CCNC_0x161) is not dropped here. The safety checks are not changed.
#define CAN_FWD_MIN_SLOTS_FREE (MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER + 32U)

bool can_fwd_room(uint8_t bus_number) {
  bool ret = true;
  if (bus_number < PANDA_CAN_CNT) {
    ret = can_slots_empty(can_queues[bus_number]) >= CAN_FWD_MIN_SLOTS_FREE;
  }
  return ret;
}

// The forwarded copy of a received frame (fdcan.h receive, after the safety RX hook): the same id, length and bytes, the
// bytes the safety mode may change (can_fwd_replace), then into the TX queue of bus_fwd_num if there is room (above).
void can_forward(const CANPacket_t *to_push, uint8_t bus_fwd_num) {
  CANPacket_t to_send;

  to_send.fd = to_push->fd;
  to_send.returned = 0U;
  to_send.rejected = 0U;
  to_send.extended = to_push->extended;
  to_send.addr = to_push->addr;
  to_send.bus = to_push->bus;
  to_send.data_len_code = to_push->data_len_code;
  (void)memcpy(to_send.data, to_push->data, dlc_to_len[to_push->data_len_code]);
  bool host_bytes = false;
  #ifdef SAFETY_FWD_REPLACE_HOOKS
  host_bytes = can_fwd_replace(to_push, &to_send);
  #endif
  can_set_checksum(&to_send);

  if (host_bytes || can_fwd_room(bus_fwd_num)) {
    can_send(&to_send, bus_fwd_num, true);
  } else {
    tx_buffer_overflow += 1U;
  }
}

bool is_speed_valid(uint32_t speed, const uint32_t *all_speeds, uint8_t len) {
  bool ret = false;
  for (uint8_t i = 0U; i < len; i++) {
    if (all_speeds[i] == speed) {
      ret = true;
    }
  }
  return ret;
}

#endif  // BOARD_DRIVERS_CAN_COMMON_H
