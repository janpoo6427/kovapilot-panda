#!/usr/bin/env python3
# KOVA kova_pandapsirq_1212 (janpoo 12/12 08:48:26, plan 1581090763159113882): power save turns off the interrupts of the two
# CANs it does not keep, but every CAN re-init turns them back on (llcan_init ends with llcan_irq_enable). The firmware now
# calls kova_power_save_mask_can_irq() (board/main_comms.h) right after each re-init.
#  1) structure: every re-init in board/main.c and board/main_comms.h is followed by that call, the other re-init paths in
#     board/ are the known ones, and the call turns off the same two interrupts as set_power_save_state.
#  2) the real board/sys/power_saving.h, with the real is_car_safety_mode (board/main.c) and kova_power_save_mask_can_irq
#     (board/main.c and board/main_comms.h text as it is), compiled with the host gcc against stand-ins
#     (fake/board/sys/sys.h) that record the CAN interrupt and transceiver calls.
import os
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", ".."))
FAKE = os.path.join(os.path.dirname(os.path.realpath(__file__)), "fake")
MASK = "kova_power_save_mask_can_irq"
REINIT = re.compile(r"\b(can_init_all|can_init)\s*\(")
# Every CAN re-init in board/main.c and board/main_comms.h, by place. None of them is a first boot init: main() reaches the
# CANs only through set_safety_mode(SAFETY_SILENT, 0U), whose re-init is the first one here. A new one fails the test.
REINIT_SITES = {
  ("board/main.c", "set_safety_mode"): "can_init_all",
  ("board/main.c", "tick_handler"): "can_init_all",  # harness change; set_safety_mode right after re-inits again
  ("board/main_comms.h", "0xde"): "can_init",  # CAN speed
  ("board/main_comms.h", "0xe5"): "can_init_all",  # CAN loopback (ALLOW_DEBUG)
  ("board/main_comms.h", "0xf9"): "can_init",  # CAN FD data speed
  ("board/main_comms.h", "0xfc"): "can_init",  # CAN FD non-ISO
}
# Every call that ends in llcan_init (so llcan_irq_enable) anywhere in board/ outside board/body (the body firmware has no
# power save), as (file, called function): count. Definitions and declarations are not calls.
#  - main.c can_clear_send: inside set_safety_mode (ELM327), before its can_init_all and the mask.
#  - fdcan.h can_clear_send: in update_can_health_pkt, which clears only with error bits from that CAN's own interrupt
#    (can_rx); main_comms.h 0xc2 calls it with ir_reg 0. A CAN whose interrupts are off does not get there.
#  - can_common.h can_init (can_init_all), fdcan.h llcan_init (can_init), llcan_clear_send; llfdcan.h llcan_init (llcan_clear_send).
LLCAN_PATHS = {
  ("board/main.c", "can_init_all"): 2,
  ("board/main.c", "can_clear_send"): 1,
  ("board/main_comms.h", "can_init"): 3,
  ("board/main_comms.h", "can_init_all"): 1,
  ("board/drivers/can_common.h", "can_init"): 1,
  ("board/drivers/fdcan.h", "can_clear_send"): 1,
  ("board/drivers/fdcan.h", "llcan_clear_send"): 1,
  ("board/drivers/fdcan.h", "llcan_init"): 1,
  ("board/stm32h7/llfdcan.h", "llcan_init"): 1,
}
DEFINITION = re.compile(r"^(static\s+)?(inline\s+)?(void|bool|int|uint\w+)\s+\**\w+\s*\(")


def read(path):
  with open(os.path.join(ROOT, path)) as f:
    return f.read()


def code_lines(text):
  # (line number, code without the // comment) for every line with code
  out = []
  for n, line in enumerate(text.splitlines(), 1):
    code = line.split("//", 1)[0].strip()
    if code:
      out.append((n, code))
  return out


def tokens(text):
  text = "\n".join(line for line in re.sub(r"//[^\n]*", "", text).splitlines() if "print(" not in line)
  return re.findall(r"[A-Za-z_][A-Za-z0-9_]*|\d+U?|&&|!=|==|\S", text)


def block(toks, start):
  # tokens inside the braces that open at toks[start] == "{"
  assert toks[start] == "{"
  depth = 0
  for i in range(start, len(toks)):
    depth += {"{": 1, "}": -1}.get(toks[i], 0)
    if depth == 0:
      return toks[start + 1:i]
  raise AssertionError("no closing brace")


def function_tokens(text, signature):
  toks = tokens(text[text.index(signature):])
  return block(toks, toks.index("{"))


def site(path, lines, n):
  # main_comms.h: the 'case 0x..:' above; main.c: the function above
  for line in reversed(lines[:n]):
    if path.endswith("main_comms.h"):
      m = re.match(r"\s*case (0x[0-9a-f]+):", line)
    else:
      m = re.match(r"^(?:static\s+)?\w+\s+(\w+)\s*\([^;]*\)\s*\{", line)
    if m:
      return m.group(1)
  return None


class TestPowerSaveMaskStructure(unittest.TestCase):
  def test_every_reinit_is_followed_by_the_mask(self):
    found = {}
    for path in ("board/main.c", "board/main_comms.h"):
      text = read(path)
      lines = code_lines(text)
      for k, (n, code) in enumerate(lines):
        m = REINIT.search(code)
        if m is None:
          continue
        found[(path, site(path, text.splitlines(), n))] = m.group(1)
        self.assertEqual(lines[k + 1][1], f"{MASK}();", f"{path}:{n} '{code}' is not followed by {MASK}()")
    self.assertEqual(found, REINIT_SITES)

  def test_the_mask_is_called_only_there(self):
    calls = []
    for dirpath, _dirs, files in os.walk(os.path.join(ROOT, "board")):
      for fn in files:
        if fn.endswith((".c", ".h")):
          path = os.path.relpath(os.path.join(dirpath, fn), ROOT)
          calls += [(path, n) for n, code in code_lines(read(path)) if MASK in code and not DEFINITION.match(code)]
    self.assertEqual(len(calls), len(REINIT_SITES), calls)
    self.assertEqual({p for p, _ in calls}, {"board/main.c", "board/main_comms.h"})

  def test_the_other_paths_to_llcan_init_are_the_known_ones(self):
    found = {}
    callee = re.compile(r"\b(can_init_all|can_init|llcan_init|llcan_clear_send|can_clear_send)\s*\(")
    for dirpath, _dirs, files in os.walk(os.path.join(ROOT, "board")):
      if os.path.relpath(dirpath, ROOT).startswith(os.path.join("board", "body")):
        continue
      for fn in files:
        if fn.endswith((".c", ".h")):
          path = os.path.relpath(os.path.join(dirpath, fn), ROOT)
          for _n, code in code_lines(read(path)):
            if DEFINITION.match(code):
              continue
            for m in callee.finditer(code):
              found[(path, m.group(1))] = found.get((path, m.group(1)), 0) + 1
    self.assertEqual(found, LLCAN_PATHS)

  def test_the_mask_turns_off_the_same_two_as_power_save(self):
    sps = function_tokens(read("board/sys/power_saving.h"), "void set_power_save_state(bool enable)")
    # set_power_save_state: if (enable != power_save_enabled) { if (enable) { <the two off> } else { ... } ... }
    outer = block(sps, sps.index("{"))
    turn_on = block(outer, outer.index("{"))
    mask = function_tokens(read("board/main_comms.h"), f"static void {MASK}(void)")
    guard = tokens("if (power_save_enabled && !is_car_safety_mode(safety_setup.current_safety_mode))")
    self.assertEqual(mask[:len(guard)], guard)
    inner = block(mask, len(guard))
    self.assertEqual(len(mask), len(guard) + len(inner) + 2, "only the guarded block in the mask")
    self.assertEqual(inner, turn_on)
    self.assertEqual(inner.count("llcan_irq_disable"), 3)
    for name in ("llcan_irq_enable", "enable_can_transceiver", "enable_can_transceivers", "set_ir_power", "power_save_enabled"):
      self.assertNotIn(name, inner)

  def test_car_safety_mode_is_the_same(self):
    body = function_tokens(read("board/main.c"), "bool is_car_safety_mode(uint16_t mode)")
    self.assertEqual(body, tokens("return (mode != SAFETY_SILENT) && (mode != SAFETY_NOOUTPUT) && (mode != SAFETY_ALLOUTPUT) && "
                                  "(mode != SAFETY_ELM327);"))
    # the mask is defined right after the declaration it uses (no second declaration)
    comms = read("board/main_comms.h")
    self.assertEqual(comms.count("bool is_car_safety_mode(uint16_t mode);"), 1)
    self.assertLess(comms.index("bool is_car_safety_mode(uint16_t mode);"), comms.index(f"static void {MASK}(void)"))


SIM = r'''
#include <stdlib.h>
#include <string.h>
#include "board/sys/power_saving.h"

%(is_car_safety_mode)s

%(mask_function)s

static void show(const char *step) {
  printf("%%s irq=%%d%%d%%d xcvr=%%d%%d%%d%%d ic=%%d xc=%%d ir=%%d ps=%%d\n", step, fake_irq_on[0], fake_irq_on[1], fake_irq_on[2],
         fake_xcvr_on[1], fake_xcvr_on[2], fake_xcvr_on[3], fake_xcvr_on[4], fake_irq_calls, fake_xcvr_calls, fake_ir_calls,
         power_save_enabled);
}

int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    const char *s = argv[i];
    if (strncmp(s, "h=", 2) == 0) {
      harness.status = (uint8_t)atoi(&s[2]);
    } else if (strncmp(s, "m=", 2) == 0) {
      safety_setup.current_safety_mode = (uint16_t)atoi(&s[2]);
    } else if (strncmp(s, "r=", 2) == 0) {
      llcan_irq_enable(cans[atoi(&s[2])]);  // can_init(n): llcan_init ends with llcan_irq_enable
    } else if (strcmp(s, "reinit") == 0) {
      for (int c = 0; c < 3; c++) { llcan_irq_enable(cans[c]); }  // can_init_all
    } else if (strcmp(s, "boot") == 0) {
      for (int c = 0; c < 3; c++) { llcan_irq_enable(cans[c]); }
      enable_can_transceivers(true);
    } else if (strcmp(s, "on") == 0) {
      set_power_save_state(true);
    } else if (strcmp(s, "off") == 0) {
      set_power_save_state(false);
    } else if (strcmp(s, "mask") == 0) {
      %(mask)s();
    } else {
      return 2;
    }
    show(s);
  }
  return 0;
}
'''


class TestPowerSaveMaskSim(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    try:
      import opendbc
    except ImportError as e:
      raise unittest.SkipTest(f"opendbc not found: {e}") from e
    if shutil.which("gcc") is None:
      raise unittest.SkipTest("no host gcc")
    with open(os.path.join(opendbc.INCLUDE_PATH, "opendbc", "safety", "declarations.h")) as f:
      cls.modes = {k: int(v) for k, v in re.findall(r"#define SAFETY_(\w+) (\d+)U", f.read())}
    text = read("board/main.c")
    i = text.index("bool is_car_safety_mode(uint16_t mode) {")
    car = text[i:text.index("\n}\n", i) + 2]
    comms = read("board/main_comms.h")
    j = comms.index(f"static void {MASK}(void) {{")
    mask = comms[j:comms.index("\n}\n", j) + 2]
    cls.tmp = tempfile.mkdtemp()
    c = os.path.join(cls.tmp, "sim.c")
    with open(c, "w") as f:
      f.write(SIM % {"is_car_safety_mode": car, "mask_function": mask, "mask": MASK})
    cls.exe = os.path.join(cls.tmp, "sim")
    defs = [f"-DSAFETY_{k}={v}U" for k, v in cls.modes.items()]
    subprocess.check_call(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", f"-I{FAKE}", f"-I{ROOT}", *defs,
                           "-o", cls.exe, c])

  @classmethod
  def tearDownClass(cls):
    shutil.rmtree(cls.tmp)

  def run_steps(self, *steps):
    out = subprocess.check_output([self.exe, *[str(s) for s in steps]], encoding="utf8").splitlines()
    self.assertEqual(len(out), len(steps))
    res = []
    for line in out:
      name, *kv = line.split()
      d = dict(x.split("=") for x in kv)
      d["step"] = name
      res.append(d)
    return res

  def non_car_modes(self):
    return [self.modes[k] for k in ("SILENT", "NOOUTPUT", "ALLOUTPUT", "ELM327")]

  def test_a_flipped_power_save_reinit_then_mask(self):
    # FDCAN1 (camera side) and FDCAN2 off again, FDCAN3 (CAN ignition, Tesla 0x221 bus 0) on, no transceiver call
    for mode in self.non_car_modes():
      with self.subTest(mode=mode):
        _boot, on, reinit, mask = self.run_steps("h=2", f"m={mode}", "boot", "on", "reinit", "mask")[2:]
        self.assertEqual(on["irq"], "001")
        self.assertEqual(on["xcvr"], "0010")
        self.assertEqual(reinit["irq"], "111")
        self.assertEqual(mask["irq"], "001")
        self.assertEqual(mask["xcvr"], "0010")
        self.assertEqual(mask["xc"], reinit["xc"])
        self.assertEqual(mask["ir"], reinit["ir"])
        self.assertEqual(mask["ps"], "1")

  def test_a_one_can_reinit_then_mask(self):
    # 0xde / 0xf9 / 0xfc re-init one CAN
    for can, after in ((0, "101"), (1, "011"), (2, "001")):
      with self.subTest(can=can):
        r, mask = self.run_steps("h=2", f"m={self.modes['NOOUTPUT']}", "boot", "on", f"r={can}", "mask")[4:]
        self.assertEqual(r["irq"], after)
        self.assertEqual(mask["irq"], "001")
        self.assertEqual(mask["xc"], r["xc"])

  def test_b_power_save_off_nothing_changes(self):
    for h in (0, 1, 2):
      with self.subTest(harness=h):
        reinit, mask = self.run_steps(f"h={h}", f"m={self.modes['NOOUTPUT']}", "boot", "reinit", "mask")[3:]
        self.assertEqual(mask["irq"], "111")
        self.assertEqual(mask["xcvr"], "1111")
        self.assertEqual((mask["ic"], mask["xc"], mask["ir"], mask["ps"]), (reinit["ic"], reinit["xc"], reinit["ir"], "0"))

  def test_c_car_safety_mode_nothing_changes(self):
    for h in (1, 2):
      with self.subTest(harness=h):
        reinit, mask = self.run_steps(f"h={h}", f"m={self.modes['NOOUTPUT']}", "boot", "on", f"m={self.modes['TESLA']}", "reinit",
                                      "mask")[5:]
        self.assertEqual(reinit["irq"], "111")
        self.assertEqual(mask["irq"], "111")
        self.assertEqual((mask["ic"], mask["xc"], mask["ir"]), (reinit["ic"], reinit["xc"], reinit["ir"]))

  def test_d_not_flipped_power_save_reinit_then_mask(self):
    # FDCAN3 and FDCAN2 off again, FDCAN1 on (NC counts as not flipped, as in set_power_save_state)
    for h in (0, 1):
      with self.subTest(harness=h):
        on, reinit, mask = self.run_steps(f"h={h}", f"m={self.modes['NOOUTPUT']}", "boot", "on", "reinit", "mask")[3:]
        self.assertEqual(on["irq"], "100")
        self.assertEqual(on["xcvr"], "1000")
        self.assertEqual(reinit["irq"], "111")
        self.assertEqual(mask["irq"], "100")
        self.assertEqual(mask["xc"], reinit["xc"])

  def test_e_leaving_power_save_turns_all_on(self):
    for h in (1, 2):
      with self.subTest(harness=h):
        res = self.run_steps(f"h={h}", f"m={self.modes['NOOUTPUT']}", "boot", "on", "reinit", "mask", "off")
        self.assertEqual(res[-1]["irq"], "111")
        self.assertEqual(res[-1]["xcvr"], "1111")
        self.assertEqual(res[-1]["ps"], "0")
        # the same as leaving power save without the re-init and the mask (the base behaviour)
        base = self.run_steps(f"h={h}", f"m={self.modes['NOOUTPUT']}", "boot", "on", "off")
        self.assertEqual((res[-1]["irq"], res[-1]["xcvr"]), (base[-1]["irq"], base[-1]["xcvr"]))

  def test_the_mask_leaves_what_power_save_left(self):
    # after a re-init and the mask the interrupts are as power save set them, for every harness status and non-car mode
    for h in (0, 1, 2):
      for mode in self.non_car_modes():
        with self.subTest(harness=h, mode=mode):
          on = self.run_steps(f"h={h}", f"m={mode}", "boot", "on")[-1]
          mask = self.run_steps(f"h={h}", f"m={mode}", "boot", "on", "reinit", "mask")[-1]
          self.assertEqual((mask["irq"], mask["xcvr"], mask["ps"]), (on["irq"], on["xcvr"], on["ps"]))


if __name__ == "__main__":
  unittest.main()
