#!/usr/bin/env python3
# KOVA: the firmware side of SAFETY_KEEP_TX_HOOKS (board/drivers/can_common.h) against the stand-in safety mode in
# tests/libpanda/panda.c (LIBPANDA_FAKE_KEEP, built as libpanda_keep.so). Before opendbc has the hooks the real
# firmware builds without them; libpanda.so (test_comms.py) covers that build.
# 판다가 '안전 코드가 맡아 둔 프레임'을 보내지 않고 기다렸다가, 안전 코드가 돌려줄 때 받은 버스로 바로 보내는지 본다.
import ctypes
import os
import unittest

from opendbc.car.structs import CarParams
from panda.tests.libpanda import libpanda_py

lib = ctypes.CDLL(os.path.join(os.path.dirname(os.path.abspath(libpanda_py.__file__)), "libpanda_keep.so"))
CANPacket = libpanda_py.CANPacket
PKT = ctypes.POINTER(CANPacket)
RING = ctypes.POINTER(libpanda_py.CANRing)

for name, argtypes, restype in (
  ("set_safety_hooks", [ctypes.c_uint16, ctypes.c_uint16], ctypes.c_int),
  ("can_pop", [RING, PKT], ctypes.c_bool),
  ("can_send", [PKT, ctypes.c_uint8, ctypes.c_bool], None),
  ("can_send_kept_after_rx", [PKT], None),
  ("can_fwd_replace", [PKT, PKT], ctypes.c_bool),
  ("can_forward", [PKT, ctypes.c_uint8], None),
  ("can_fwd_room", [ctypes.c_uint8], ctypes.c_bool),
  ("can_slots_empty", [RING], ctypes.c_uint32),
  ("can_tx_check_min_slots_free", [ctypes.c_uint32], ctypes.c_bool),
  ("comms_can_reset", [], None),
):
  func = getattr(lib, name)
  func.argtypes = argtypes
  func.restype = restype

QUEUES = {name: RING.in_dll(lib, name) for name in ("rx_q", "tx1_q", "tx2_q", "tx3_q")}
keep_addr = ctypes.c_uint32.in_dll(lib, "fake_keep_addr")
keep_asked = ctypes.c_uint32.in_dll(lib, "fake_keep_asked")
rx_tx_asked = ctypes.c_uint32.in_dll(lib, "fake_rx_tx_asked")
kept_pending = ctypes.c_bool.in_dll(lib, "fake_kept_pending")
source_addr = ctypes.c_uint32.in_dll(lib, "fake_source_addr")
source_asked = ctypes.c_uint32.in_dll(lib, "fake_source_asked")
replace_asked = ctypes.c_uint32.in_dll(lib, "fake_replace_asked")
tx_overflow = ctypes.c_uint32.in_dll(lib, "tx_buffer_overflow")
SPI_BULK = 170  # board/config.h MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER
FWD_MIN_FREE = SPI_BULK + 32  # board/drivers/can_common.h CAN_FWD_MIN_SLOTS_FREE

SPAS2 = 0x16A
SPAS1 = 0x165


def drain(name):
  out = []
  pkt = CANPacket()
  while lib.can_pop(QUEUES[name], pkt):
    out.append((pkt.addr, bytes(pkt.data[:len(OURS)]), pkt.bus, pkt.rejected))
  return out


OURS = bytes([0x12, 0x34, 0x05] + [0] * 13 + [0x60] + [0] * 15)  # 32 bytes, like SPAS2 with BLINKER_CONTROL 3
STOCK = bytes([0xAB, 0xCD, 0x04] + [0] * 29)


class TestKeepTx(unittest.TestCase):
  def setUp(self):
    lib.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    lib.comms_can_reset()
    keep_addr.value = 0
    kept_pending.value = False
    source_addr.value = 0
    # a slot left by an earlier test is freed by its received frame (the firmware asks the hook only for kept ids)
    for addr, dat in ((SPAS2, STOCK), (SPAS1, STOCK[:24])):
      for bus in (0, 1, 2):
        self.rx(addr, dat, bus)
    keep_asked.value = 0
    rx_tx_asked.value = 0
    replace_asked.value = 0
    source_asked.value = 0
    for name in QUEUES:
      drain(name)

  def send(self, addr, dat, bus, skip_tx_hook=False):
    lib.can_send(libpanda_py.make_CANPacket(addr, bus, dat), bus, skip_tx_hook)

  def rx(self, addr, dat, bus):
    lib.can_send_kept_after_rx(libpanda_py.make_CANPacket(addr, bus, dat))

  def test_not_kept_goes_out_now(self):
    # the safety mode does not keep it: same as before, straight into the TX queue
    self.send(SPAS2, OURS, 0)
    self.assertEqual(keep_asked.value, 1)
    self.assertEqual(drain("tx1_q"), [(SPAS2, OURS, 0, 0)])
    self.assertEqual(drain("rx_q"), [])

  def test_kept_waits_for_the_received_frame(self):
    keep_addr.value = SPAS2
    self.send(SPAS2, OURS, 0)
    # held back: not on the bus, not returned as rejected
    self.assertEqual(drain("tx1_q"), [])
    self.assertEqual(drain("rx_q"), [])
    # another id coming in does not release it
    self.rx(SPAS1, STOCK[:24], 0)
    self.assertEqual(drain("tx1_q"), [])
    # the stock SPAS2 comes in: ours goes out right behind it on the same bus, once
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(drain("tx1_q"), [(SPAS2, OURS, 0, 0)])
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(drain("tx1_q"), [])
    self.assertEqual(drain("rx_q"), [])

  def test_hook_asked_only_for_the_kept_id(self):
    # kova_drivefix_1201: nothing kept, the safety mode is never asked (every received frame used to ask it)
    for _ in range(5):
      self.rx(SPAS2, STOCK, 0)
      self.rx(SPAS1, STOCK[:24], 0)
      self.rx(0x12A, STOCK, 0)
    self.assertEqual(rx_tx_asked.value, 0)
    keep_addr.value = SPAS2
    self.send(SPAS2, OURS, 0)
    self.send(SPAS2, OURS, 0)  # a newer one replaces it, still one wait
    # other ids and the same id on another bus do not ask, the kept frame still waits
    self.rx(SPAS1, STOCK[:24], 0)
    self.rx(0x12A, STOCK, 0)
    self.rx(SPAS2, STOCK, 2)
    self.assertEqual(rx_tx_asked.value, 0)
    self.assertEqual(drain("tx1_q"), [])
    # the stock frame of that id on that bus asks once and releases it
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(rx_tx_asked.value, 1)
    self.assertEqual(drain("tx1_q"), [(SPAS2, OURS, 0, 0)])
    # released: the next stock frames do not ask until another frame is kept
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(rx_tx_asked.value, 1)
    self.send(SPAS2, OURS, 0)
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(rx_tx_asked.value, 2)
    self.assertEqual(drain("tx1_q"), [(SPAS2, OURS, 0, 0)])

  def test_rejected_frame_is_not_offered_to_keep(self):
    lib.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    keep_addr.value = SPAS2
    self.send(SPAS2, OURS, 0)
    self.assertEqual(keep_asked.value, 0)
    self.assertFalse(kept_pending.value)
    self.assertEqual(drain("tx1_q"), [])
    self.assertEqual(drain("rx_q"), [(SPAS2, OURS, 0, 1)])
    # nothing kept, so nothing goes out when the stock frame comes in
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(drain("tx1_q"), [])

  def test_forwarded_frame_is_not_offered_to_keep(self):
    # frames the panda forwards skip the TX hook and are never kept
    keep_addr.value = SPAS2
    self.send(SPAS2, STOCK, 0, skip_tx_hook=True)
    self.assertEqual(keep_asked.value, 0)
    self.assertEqual(drain("tx1_q"), [(SPAS2, STOCK, 0, 0)])

  def test_other_buses_unchanged(self):
    keep_addr.value = SPAS2
    self.send(SPAS2, OURS, 2)
    self.assertEqual(drain("tx3_q"), [(SPAS2, OURS, 2, 0)])
    self.assertFalse(kept_pending.value)

  # *** kova_hdasync_1201: SAFETY_FWD_REPLACE_HOOKS ***

  def test_fwd_replace_source_waits_for_no_frame(self):
    # a kept frame that only gives bytes for forwarded copies registers no wait: no received frame asks the rx_tx hook
    keep_addr.value = 0x1CF
    source_addr.value = 0x1CF
    self.send(0x1CF, OURS[:8], 0)
    self.assertEqual(keep_asked.value, 1)
    self.assertEqual(source_asked.value, 1)
    self.assertEqual(drain("tx1_q"), [])
    self.assertEqual(drain("rx_q"), [])
    for _ in range(3):
      self.rx(0x1CF, STOCK[:8], 0)
    self.assertEqual(rx_tx_asked.value, 0)
    self.assertEqual(drain("tx1_q"), [])
    # another kept id still waits for its received frame as before
    keep_addr.value = SPAS2
    self.send(SPAS2, OURS, 0)
    self.rx(SPAS2, STOCK, 0)
    self.assertEqual(rx_tx_asked.value, 1)
    self.assertEqual(drain("tx1_q"), [(SPAS2, OURS, 0, 0)])

  def test_fwd_replace_changes_only_the_named_frames(self):
    source_addr.value = 0x1CF
    for addr, replaced in ((0x1CF, True), (0x1AA, False)):
      rx = libpanda_py.make_CANPacket(addr, 0, STOCK[:8])
      out = libpanda_py.make_CANPacket(addr, 2, STOCK[:8])
      lib.can_fwd_replace(rx, out)
      self.assertEqual(bytes(out.data[:8]), STOCK[:2] + (b"\x80" if replaced else STOCK[2:3]) + STOCK[3:8], hex(addr))
    self.assertEqual(replace_asked.value, 1)  # asked only for the named frame (safety_fwd_replace_wanted)

  # *** kova_txfix_1202: forwarded frames leave room for the host (can_forward, CAN_FWD_MIN_SLOTS_FREE) ***
  # 넘김 프레임만으로는 보내기 줄을 콤마 SPI 문턱(빈 칸 170) 아래로 채우지 않고, 콤마 프레임은 그때도 들어가는지 본다.

  def forward(self, addr, dat, rx_bus, fwd_bus):
    lib.can_forward(libpanda_py.make_CANPacket(addr, rx_bus, dat), fwd_bus)

  def test_forward_stops_before_the_host_threshold(self):
    free0 = lib.can_slots_empty(QUEUES["tx3_q"])
    overflow0 = tx_overflow.value
    for _ in range(free0):
      self.forward(0x1AA, STOCK[:8], 0, 2)
    queued = free0 - lib.can_slots_empty(QUEUES["tx3_q"])
    # the queue keeps one SPI bulk (170) and the margin (32) free: 414 - 202 + 1 frames went in, the rest counted as dropped
    self.assertEqual(queued, free0 - FWD_MIN_FREE + 1)
    self.assertEqual(lib.can_slots_empty(QUEUES["tx3_q"]), FWD_MIN_FREE - 1)
    self.assertEqual(tx_overflow.value - overflow0, free0 - queued)
    self.assertTrue(lib.can_tx_check_min_slots_free(SPI_BULK))
    # host frames still go in (here the stand-in mode keeps nothing): up to a full queue, then counted as overflow
    for _ in range(FWD_MIN_FREE - 1):
      self.send(0x1AA, OURS[:8], 2)
    self.assertEqual(lib.can_slots_empty(QUEUES["tx3_q"]), 0)
    out = drain("tx3_q")
    self.assertEqual(len(out), free0)
    self.assertEqual([d[:8] for _, d, _, _ in out[-(FWD_MIN_FREE - 1):]], [OURS[:8]] * (FWD_MIN_FREE - 1))

  def test_forward_room_per_queue(self):
    # a full camera bus queue does not drop forwards to the car bus
    for _ in range(lib.can_slots_empty(QUEUES["tx3_q"])):
      self.forward(0x1AA, STOCK[:8], 0, 2)
    overflow0 = tx_overflow.value
    for _ in range(10):
      self.forward(0x1AB, STOCK[:8], 2, 0)
    self.assertEqual(tx_overflow.value, overflow0)
    self.assertEqual(len(drain("tx1_q")), 10)
    drain("tx3_q")

  def test_forward_with_host_bytes_not_dropped(self):
    # a copy the safety mode changed carries host bytes (our press, the cluster frame): it goes in like a host frame
    source_addr.value = 0x1CF
    for _ in range(lib.can_slots_empty(QUEUES["tx3_q"])):
      self.forward(0x1AA, STOCK[:8], 0, 2)
    overflow0 = tx_overflow.value
    self.forward(0x1AA, STOCK[:8], 0, 2)
    self.forward(0x1CF, STOCK[:8], 0, 2)
    self.assertEqual(tx_overflow.value - overflow0, 1)
    out = drain("tx3_q")
    self.assertEqual((out[-1][0], out[-1][1][:8]), (0x1CF, STOCK[:2] + b"\x80" + STOCK[3:8]))
    self.assertTrue(lib.can_fwd_room(1))
    self.assertTrue(lib.can_fwd_room(2))  # drained again

  def test_forward_copy_unchanged(self):
    self.forward(0x1AA, STOCK, 0, 2)
    self.assertEqual(drain("tx3_q"), [(0x1AA, STOCK, 0, 0)])


if __name__ == "__main__":
  unittest.main()
