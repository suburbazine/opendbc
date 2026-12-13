import math
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car.hyundai.radar_ext_ipc import (
  MandoTrackMeta,
  read_mando_radar_ext,
  write_mando_radar_ext,
)


class TestMandoRadarExtIpc(unittest.TestCase):
  def test_roundtrip_clamping_empty_and_staleness(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = os.path.join(tmp, "mando_radar_ext")
      write_mando_radar_ext(
        [
          (101, 12, 3, 3, 0, -1.42),
          (202, -6, 4, 0, 17, 0.34),
          (303, 999, 3, 2, 31, 0.0),
          (404, -999, 3, 1, 5, 2.5),
        ],
        path=path,
        mono_time=1000.0,
      )

      parsed = read_mando_radar_ext(path=path, now=1000.1)
      assert parsed is not None
      self.assertEqual(set(parsed.keys()), {101, 202, 303, 404})
      self.assertEqual(parsed[101].rcs_dbsm, 12)
      self.assertEqual(parsed[101].state, 3)
      self.assertEqual(parsed[101].state2, 3)
      self.assertEqual(parsed[101].slot, 0)
      self.assertAlmostEqual(parsed[101].rel_accel, -1.42, places=3)
      self.assertEqual(parsed[202].rcs_dbsm, -6)
      self.assertEqual(parsed[303].rcs_dbsm, 127)
      self.assertEqual(parsed[404].rcs_dbsm, -128)

      # Stale snapshot returns None
      self.assertIsNone(read_mando_radar_ext(path=path, now=1001.0, max_age_s=0.6))

      # Empty active tracks still writes valid fresh snapshot
      write_mando_radar_ext([], path=path, mono_time=1002.0)
      self.assertEqual(read_mando_radar_ext(path=path, now=1002.1), {})

  def test_corrupt_or_missing_file_returns_none(self):
    with tempfile.TemporaryDirectory() as tmp:
      missing = os.path.join(tmp, "does_not_exist")
      self.assertIsNone(read_mando_radar_ext(path=missing, now=10.0))

      bad = os.path.join(tmp, "bad")
      with open(bad, "wb") as f:
        f.write(b"NOPE0123456789")
      self.assertIsNone(read_mando_radar_ext(path=bad, now=10.0))

  def test_radar_interface_01deg_azimuth_and_rel_accel(self):
    try:
      from opendbc.car.hyundai.radar_interface import RADAR_MSG_COUNT, RADAR_START_ADDR, RadarInterface
    except Exception as e:
      self.skipTest(f"RadarInterface import unavailable in this env: {e}")

    vl = {}
    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      vl[f"RADAR_TRACK_{addr:x}"] = {
        "STATE": 0,
        "AZIMUTH": 0.0,
        "LONG_DIST": 0.0,
        "REL_SPEED": 0.0,
        "REL_ACCEL": 0.0,
        "UNKNOWN_1": 0,
        "STATE_2": 0,
      }
    # Wide off-axis target: DBC AZIMUTH=40.0 (true 20.0 deg), LONG_DIST=30.0 m
    vl["RADAR_TRACK_505"] = {
      "STATE": 3,
      "AZIMUTH": 40.0,
      "LONG_DIST": 30.0,
      "REL_SPEED": -2.5,
      "REL_ACCEL": -1.24,
      "UNKNOWN_1": 11,
      "STATE_2": 3,
    }
    rcp = SimpleNamespace(can_valid=True, vl=vl)
    ri = RadarInterface.__new__(RadarInterface)
    ri.pts = {}
    ri.track_id = 10
    ri.use_escc = False
    ri.CP = SimpleNamespace(flags=0)

    captured = []
    with mock.patch("opendbc.car.hyundai.radar_interface.write_mando_radar_ext", side_effect=captured.append):
      ret = ri._update(rcp, set())

    self.assertEqual(len(ret.points), 1)
    pt = ret.points[0]
    # 0x500..0x504 each allocate and discard a track_id before 0x505 gets 10 + 5 = 15
    self.assertEqual(pt.trackId, 15)
    self.assertAlmostEqual(pt.dRel, 30.0 * math.cos(math.radians(20.0)), places=4)
    self.assertAlmostEqual(pt.yRel, -30.0 * math.sin(math.radians(20.0)), places=4)
    self.assertAlmostEqual(pt.vRel, -2.5, places=4)
    self.assertEqual(len(captured), 1)
    self.assertEqual(captured[0], [(15, 11, 3, 3, 5, -1.24)])
    self.assertIsInstance(MandoTrackMeta(10, 11, 3, 3, 5, -1.24), MandoTrackMeta)


if __name__ == "__main__":
  unittest.main()
