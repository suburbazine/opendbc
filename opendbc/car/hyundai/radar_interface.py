import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.radar_ext_ipc import write_mando_radar_ext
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
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

    if self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)

    rcp_vl = rcp.vl
    pts = self.pts
    radians = math.radians
    cos = math.cos
    sin = math.sin
    ext_tracks = []
    for addr, track_name in _RADAR_TRACK_ADDRS:
      msg = rcp_vl[track_name]

      if addr not in pts:
        pt = structs.RadarData.RadarPoint()
        pt.trackId = self.track_id
        pts[addr] = pt
        self.track_id += 1

      state = int(msg['STATE'])
      if state == 3 or state == 4:
        # Mando front radar DBC defines AZIMUTH at 0.2 deg/LSB while true hardware LSB is 0.1 deg.
        # Halving azimuth before cos/sin removes cos(2*theta) foreshortening on wide off-lane tracks.
        azimuth = radians(0.5 * msg['AZIMUTH'])
        long_dist = msg['LONG_DIST']
        rel_accel = msg.get('REL_ACCEL', 0.0)
        pt = pts[addr]
        pt.dRel = cos(azimuth) * long_dist
        pt.yRel = -sin(azimuth) * long_dist
        pt.vRel = msg['REL_SPEED']
        pt.aRel = rel_accel
        ext_tracks.append((
          pt.trackId,
          int(msg.get('UNKNOWN_1', 0)),
          state,
          int(msg.get('STATE_2', 0)),
          addr - RADAR_START_ADDR,
          rel_accel,
        ))
      else:
        del pts[addr]

    write_mando_radar_ext(ext_tracks)
    ret.points = list(pts.values())
    return ret
