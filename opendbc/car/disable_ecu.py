import time

from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery

EXT_DIAG_REQUEST = b'\x10\x03'
EXT_DIAG_RESPONSE = b'\x50\x03'

DEFAULT_DIAG_REQUEST = b'\x10\x01'
DEFAULT_DIAG_RESPONSE = b'\x50\x01'

COM_CONT_RESPONSE = b''
COM_CONT_ENABLE_REQ = b'\x28\x80\x01'


def make_ecu_reenable_msgs(addr: int, bus: int, sub_addr: int | None = None) -> list[CanData]:
  """Build 8-byte ISO-TP single frames to immediately re-enable a UDS-disabled ECU:
  1. CommunicationControl(enableRxAndTx | suppressPosResp, normalCommunicationMessages)
  2. DiagnosticSessionControl(defaultSession)
  """
  if sub_addr is None:
    com_cont = bytes([len(COM_CONT_ENABLE_REQ)]) + COM_CONT_ENABLE_REQ
    default_sess = bytes([len(DEFAULT_DIAG_REQUEST)]) + DEFAULT_DIAG_REQUEST
  else:
    com_cont = bytes([sub_addr, len(COM_CONT_ENABLE_REQ)]) + COM_CONT_ENABLE_REQ
    default_sess = bytes([sub_addr, len(DEFAULT_DIAG_REQUEST)]) + DEFAULT_DIAG_REQUEST

  return [
    CanData(addr, com_cont.ljust(8, b'\x00'), bus),
    CanData(addr, default_sess.ljust(8, b'\x00'), bus),
  ]


def enable_ecu(can_recv, can_send, bus=0, addr=0x7d0, sub_addr=None, timeout=0.08, retry=2) -> bool:
  """Gracefully re-enable an ECU previously silenced with disable_ecu by sending
  CommunicationControl(enableRxAndTx) followed by DiagnosticSessionControl(defaultSession).
  """
  carlog.warning(f"ecu enable {hex(addr), sub_addr} ...")
  rx_addr = addr + 0x8
  com_cont_msg, default_sess_msg = make_ecu_reenable_msgs(addr, bus, sub_addr=sub_addr)

  for i in range(retry):
    try:
      can_recv()
      can_send([com_cont_msg])
      time.sleep(0.01)
      can_send([default_sess_msg])

      deadline = time.monotonic() + timeout
      while time.monotonic() < deadline:
        for packet in can_recv(wait_for_one=True):
          for msg in packet:
            if msg.src != bus or msg.address != rx_addr or len(msg.dat) < 3:
              continue
            offset = 1 if sub_addr is not None else 0
            if sub_addr is not None and msg.dat[0] != sub_addr:
              continue
            pci_len = msg.dat[offset] & 0x0F
            if (msg.dat[offset] >> 4) == 0 and pci_len >= 2 and msg.dat[offset + 1:offset + 3] == DEFAULT_DIAG_RESPONSE:
              carlog.warning(f"ecu enabled {hex(addr), sub_addr}")
              return True
    except Exception:
      carlog.exception("ecu enable exception")

    carlog.warning(f"ecu enable retry ({i + 1}) ...")
  carlog.warning(f"ecu enable completed without defaultSession ack {hex(addr), sub_addr}")
  return False


def disable_ecu(can_recv, can_send, bus=0, addr=0x7d0, sub_addr=None, com_cont_req=b'\x28\x83\x01', timeout=0.1, retry=10):
  """Silence an ECU by disabling sending and receiving messages using UDS 0x28.
  The ECU will stay silent as long as openpilot keeps sending Tester Present.

  This is used to disable the radar in some cars. Openpilot will emulate the radar.
  WARNING: THIS DISABLES AEB!"""
  carlog.warning(f"ecu disable {hex(addr), sub_addr} ...")

  for i in range(retry):
    try:
      query = IsoTpParallelQuery(can_send, can_recv, bus, [(addr, sub_addr)], [EXT_DIAG_REQUEST], [EXT_DIAG_RESPONSE])

      for _, _ in query.get_data(timeout).items():
        carlog.warning("communication control disable tx/rx ...")

        query = IsoTpParallelQuery(can_send, can_recv, bus, [(addr, sub_addr)], [com_cont_req], [COM_CONT_RESPONSE])
        query.get_data(0)

        carlog.warning("ecu disabled")
        return True

    except Exception:
      carlog.exception("ecu disable exception")

    carlog.error(f"ecu disable retry ({i + 1}) ...")
  carlog.error("ecu disable failed")
  return False
