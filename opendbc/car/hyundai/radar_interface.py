import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32
_RADAR_TRACK_ADDRS = tuple((addr, f"RADAR_TRACK_{addr:x}") for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT))

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.updated_messages = set()
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

    self.radar_off_can = CP.radarUnavailable
    self.rcp = get_radar_can_parser(CP)

    if self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  def update(self, can_strings):
    if self.radar_off_can or (self.rcp is None):
      return super().update(None)

    vls = self.rcp.update(can_strings)
    self.updated_messages.update(vls)

    if self.trigger_msg not in self.updated_messages:
      return None

    rr = self._update(self.updated_messages)
    self.updated_messages.clear()

    return rr

  def _update(self, updated_messages):
    ret = structs.RadarData()
    if self.rcp is None:
      return ret

    if not self.rcp.can_valid:
      ret.errors.canError = True

    if self.use_radar_interface_ext:
      return self.update_ext(ret)

    rcp_vl = self.rcp.vl
    pts = self.pts
    radians = math.radians
    cos = math.cos
    sin = math.sin
    for addr, track_name in _RADAR_TRACK_ADDRS:
      msg = rcp_vl[track_name]

      if addr not in pts:
        pt = structs.RadarData.RadarPoint()
        pt.trackId = self.track_id
        pts[addr] = pt
        self.track_id += 1

      state = msg['STATE']
      if state == 3 or state == 4:
        azimuth = radians(msg['AZIMUTH'])
        long_dist = msg['LONG_DIST']
        pt = pts[addr]
        pt.dRel = cos(azimuth) * long_dist
        pt.yRel = 0.5 * -sin(azimuth) * long_dist
        pt.vRel = msg['REL_SPEED']

      else:
        del pts[addr]

    ret.points = list(pts.values())
    return ret
