#!/usr/bin/env python3
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.disable_ecu import enable_ecu, make_ecu_reenable_msgs
from opendbc.car.hyundai.interface import CarInterface as HyundaiCarInterface
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP


class TestDisableEcuHandback(unittest.TestCase):
  def test_make_ecu_reenable_msgs_standard(self):
    msgs = make_ecu_reenable_msgs(0x7d0, 0)
    self.assertEqual(len(msgs), 2)
    self.assertEqual(msgs[0], CanData(0x7d0, b"\x03\x28\x80\x01\x00\x00\x00\x00", 0))
    self.assertEqual(msgs[1], CanData(0x7d0, b"\x02\x10\x01\x00\x00\x00\x00\x00", 0))

  def test_make_ecu_reenable_msgs_sub_addr(self):
    msgs = make_ecu_reenable_msgs(0x750, 0, sub_addr=0x0f)
    self.assertEqual(len(msgs), 2)
    self.assertEqual(msgs[0], CanData(0x750, b"\x0f\x03\x28\x80\x01\x00\x00\x00", 0))
    self.assertEqual(msgs[1], CanData(0x750, b"\x0f\x02\x10\x01\x00\x00\x00\x00", 0))

  def test_enable_ecu_receives_default_session_ack(self):
    sent = []
    rx_queue = [
      [],  # initial drain
      [[CanData(0x7d8, b"\x06\x50\x01\x00\x32\x01\xf4\x00", 0)]],
    ]

    def can_send(msgs):
      sent.extend(msgs)

    def can_recv(wait_for_one=False):
      return rx_queue.pop(0) if rx_queue else []

    ok = enable_ecu(can_recv, can_send, bus=0, addr=0x7d0, timeout=0.05, retry=1)
    self.assertTrue(ok)
    self.assertEqual(sent, [
      CanData(0x7d0, b"\x03\x28\x80\x01\x00\x00\x00\x00", 0),
      CanData(0x7d0, b"\x02\x10\x01\x00\x00\x00\x00\x00", 0),
    ])

  def test_enable_ecu_timeout_returns_false(self):
    sent = []

    def can_send(msgs):
      sent.extend(msgs)

    def can_recv(wait_for_one=False):
      return []

    ok = enable_ecu(can_recv, can_send, bus=0, addr=0x7d0, timeout=0.015, retry=2)
    self.assertFalse(ok)
    # 2 frames per attempt * 2 retries = 4 frames
    self.assertEqual(len(sent), 4)

  def test_hyundai_get_disabled_ecus_and_deinit(self):
    # Classic Hyundai/Kia Stinger with openpilot longitudinal
    CP = structs.CarParams(openpilotLongitudinalControl=True, flags=0)
    CP_SP = structs.CarParamsSP(flags=0)
    self.assertEqual(HyundaiCarInterface.get_disabled_ecus(CP, CP_SP), [(0x7d0, 0, None)])

    # Non-longitudinal -> no ECU disabled
    CP_no_long = structs.CarParams(openpilotLongitudinalControl=False, flags=0)
    self.assertEqual(HyundaiCarInterface.get_disabled_ecus(CP_no_long, CP_SP), [])

    # Camera SCC / Enhanced SCC -> no radar disabled
    CP_cam_scc = structs.CarParams(openpilotLongitudinalControl=True, flags=int(HyundaiFlags.CAMERA_SCC))
    self.assertEqual(HyundaiCarInterface.get_disabled_ecus(CP_cam_scc, CP_SP), [])
    CP_SP_escc = structs.CarParamsSP(flags=int(HyundaiFlagsSP.ENHANCED_SCC))
    self.assertEqual(HyundaiCarInterface.get_disabled_ecus(CP, CP_SP_escc), [])

    # CAN-FD LKA steer + blinkers
    CP_canfd = structs.CarParams(
      openpilotLongitudinalControl=True,
      flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_ENABLE_BLINKERS),
      safetyConfigs=[structs.CarParams.SafetyConfig()],
    )
    self.assertEqual(HyundaiCarInterface.get_disabled_ecus(CP_canfd, CP_SP), [(0x730, 1, None), (0x7B1, 1, None)])

    # deinit transmits enableRxAndTx + defaultSession for 0x7d0
    sent = []
    rx_queue = [[], [[CanData(0x7d8, b"\x02\x50\x01\x00\x00\x00\x00\x00", 0)]]]
    HyundaiCarInterface.deinit(
      CP,
      CP_SP,
      lambda wait_for_one=False: rx_queue.pop(0) if rx_queue else [],
      lambda msgs: sent.extend(msgs),
    )
    self.assertEqual(sent, [
      CanData(0x7d0, b"\x03\x28\x80\x01\x00\x00\x00\x00", 0),
      CanData(0x7d0, b"\x02\x10\x01\x00\x00\x00\x00\x00", 0),
    ])


if __name__ == "__main__":
  unittest.main()
