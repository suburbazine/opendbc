"""Unit tests for Hyundai ADAS /dev/shm IPC (`HAEX` v1) and optional CANParser safety."""
from __future__ import annotations

import math
import os
import tempfile
import unittest

from opendbc.car.hyundai.adas_ext_ipc import (
  AVAIL_AVM,
  AVAIL_BSM,
  AVAIL_FCA,
  AVAIL_LKAS12,
  AVAIL_MFC,
  AVAIL_PARKING,
  DEFAULT_FCA_TTC_MS,
  HyundaiAdasExt,
  pack_hyundai_adas_ext,
  read_hyundai_adas_ext,
  write_hyundai_adas_ext,
)


class TestHyundaiAdasExtIpc(unittest.TestCase):
  def test_roundtrip_all_fields_and_staleness(self) -> None:
    sample = HyundaiAdasExt(
      avail_mask=AVAIL_BSM | AVAIL_PARKING | AVAIL_AVM | AVAIL_MFC | AVAIL_LKAS12 | AVAIL_FCA,
      bsm_stat=2,
      bsm_ind_left=1,
      bsm_ind_right=2,
      bsm_rcta_stat=1,
      bsm_rcta_left=1,
      bsm_rcta_right=2,
      bsm_rcw_stat=1,
      bsm_rcw_warning=2,
      bsm_sound_warn_stat=1,
      bsm_corner_warn_mask=0b1010,
      bsm_clu_sound_warn=1,
      pas_option=2,
      pas_system_on=1,
      pas_distance_mode=1,
      pas_fl=1,
      pas_fc=2,
      pas_fr=3,
      pas_rl=0,
      pas_rc=2,
      pas_rr=7,
      pas_front_sound=2,
      pas_rear_sound=3,
      pas_check_sound=1,
      avm_view=3,
      avm_ready=2,
      mfc_fcw_sys_state=2,
      mfc_fcw_warning=1,
      mfc_fcw_bas_req=1,
      mfc_fusion_state=1,
      mfc_ldws_left_warning=2,
      mfc_ldws_right_warning=0,
      mfc_sys_warning=4,
      mfc_hba_sys_state=2,
      mfc_hba_lamp=1,
      mfc_daw_status=3,
      mfc_tsr_status=1,
      mfc_tsr_speed_kph=90,
      fca_status=2,
      fca_warn=2,
      fca_cmd_act=1,
      fca_stop_req=1,
      fca_ttc_ms=820,
      fca_rel_vel_mps=-11.4,
    )

    with tempfile.TemporaryDirectory() as tmp:
      path = os.path.join(tmp, "hyundai_adas_ext")
      write_hyundai_adas_ext(sample, path=path, mono_time=250.0)

      got = read_hyundai_adas_ext(path=path, now=250.25)
      self.assertIsNotNone(got)
      assert got is not None
      self.assertAlmostEqual(got.mono_time, 250.0, places=6)
      self.assertEqual(got.avail_mask, sample.avail_mask)
      self.assertEqual(got.bsm_stat, 2)
      self.assertEqual(got.bsm_ind_left, 1)
      self.assertEqual(got.bsm_ind_right, 2)
      self.assertEqual(got.bsm_rcta_stat, 1)
      self.assertEqual(got.bsm_rcta_left, 1)
      self.assertEqual(got.bsm_rcta_right, 2)
      self.assertEqual(got.bsm_rcw_stat, 1)
      self.assertEqual(got.bsm_rcw_warning, 2)
      self.assertEqual(got.bsm_sound_warn_stat, 1)
      self.assertEqual(got.bsm_corner_warn_mask, 0b1010)
      self.assertEqual(got.bsm_clu_sound_warn, 1)
      self.assertEqual(got.pas_option, 2)
      self.assertEqual(got.pas_system_on, 1)
      self.assertEqual(got.pas_distance_mode, 1)
      self.assertEqual((got.pas_fl, got.pas_fc, got.pas_fr), (1, 2, 3))
      self.assertEqual((got.pas_rl, got.pas_rc, got.pas_rr), (0, 2, 7))
      self.assertEqual((got.pas_front_sound, got.pas_rear_sound, got.pas_check_sound), (2, 3, 1))
      self.assertEqual((got.avm_view, got.avm_ready), (3, 2))
      self.assertEqual(got.mfc_fcw_sys_state, 2)
      self.assertEqual(got.mfc_fcw_warning, 1)
      self.assertEqual(got.mfc_fcw_bas_req, 1)
      self.assertEqual(got.mfc_fusion_state, 1)
      self.assertEqual(got.mfc_ldws_left_warning, 2)
      self.assertEqual(got.mfc_ldws_right_warning, 0)
      self.assertEqual(got.mfc_sys_warning, 4)
      self.assertEqual(got.mfc_hba_sys_state, 2)
      self.assertEqual(got.mfc_hba_lamp, 1)
      self.assertEqual(got.mfc_daw_status, 3)
      self.assertEqual(got.mfc_tsr_status, 1)
      self.assertEqual(got.mfc_tsr_speed_kph, 90)
      self.assertEqual(got.fca_status, 2)
      self.assertEqual(got.fca_warn, 2)
      self.assertEqual(got.fca_cmd_act, 1)
      self.assertEqual(got.fca_stop_req, 1)
      self.assertEqual(got.fca_ttc_ms, 820)
      self.assertAlmostEqual(got.fca_rel_vel_mps, -11.4, places=4)

      # Stale and future-clock rejection
      self.assertIsNone(read_hyundai_adas_ext(path=path, now=250.9, max_age_s=0.6))
      self.assertIsNone(read_hyundai_adas_ext(path=path, now=248.5, max_age_s=0.6))

      # Corrupt magic / truncated payload
      with open(path, "wb") as f:
        f.write(b"BAD!" + pack_hyundai_adas_ext(sample, mono_time=250.0)[4:])
      self.assertIsNone(read_hyundai_adas_ext(path=path, now=250.1))

      with open(path, "wb") as f:
        f.write(b"HAEX\x01short")
      self.assertIsNone(read_hyundai_adas_ext(path=path, now=250.1))

    self.assertIsNone(read_hyundai_adas_ext(path=os.path.join(tmp, "missing"), now=250.1))

  def test_clamping_and_nan_sanitization(self) -> None:
    edge = HyundaiAdasExt(
      avail_mask=AVAIL_MFC | AVAIL_FCA,
      bsm_stat=-5,
      pas_fl=999,
      fca_ttc_ms=-10,
      fca_rel_vel_mps=math.nan,
    )
    with tempfile.TemporaryDirectory() as tmp:
      path = os.path.join(tmp, "hyundai_adas_ext")
      write_hyundai_adas_ext(edge, path=path, mono_time=10.0)
      got = read_hyundai_adas_ext(path=path, now=10.1)
      self.assertIsNotNone(got)
      assert got is not None
      self.assertEqual(got.bsm_stat, 0)
      self.assertEqual(got.pas_fl, 255)
      self.assertEqual(got.fca_ttc_ms, 0)
      self.assertEqual(got.fca_rel_vel_mps, 0.0)

  def test_carstate_optional_messages_preserve_can_valid(self) -> None:
    try:
      from opendbc.can import CANPacker
      from opendbc.car import Bus, structs
      from opendbc.car.hyundai.carstate import CarState
      from opendbc.car.hyundai.values import CAR, HyundaiFlags
    except (ModuleNotFoundError, ImportError) as e:
      self.skipTest(f"opendbc car/can runtime unavailable in bare Python: {e}")

    cp_struct = structs.CarParams(
      carFingerprint=CAR.KIA_STINGER,
      flags=int(HyundaiFlags.HAS_BSM | HyundaiFlags.USE_FCA),
      openpilotLongitudinalControl=True,
    )
    cp_sp = structs.CarParamsSP()
    cs = CarState(cp_struct, cp_sp)
    parsers = cs.get_can_parsers(cp_struct, cp_sp)
    pt = parsers[Bus.pt]
    cam = parsers[Bus.cam]

    # PAS11, AVM_HU_PE_00, FCA11 (alpha-long), LKAS12 must be ignore_alive=True
    for parser, name in ((pt, "PAS11"), (pt, "AVM_HU_PE_00"), (pt, "FCA11"), (cam, "LKAS12")):
      msg = parser.dbc.name_to_msg[name]
      state = parser.message_states[msg.address]
      self.assertTrue(state.ignore_alive, f"{name} must be ignore_alive=True")

    # LCA11 must NOT be pre-registered with ignore_alive=True when HAS_BSM is set
    lca_addr = pt.dbc.name_to_msg["LCA11"].address
    self.assertNotIn(lca_addr, pt.message_states)

    # Feed only CLU11 (bus 0) + LKAS11 (bus 2); PAS11/AVM/FCA11/LKAS12 absent -> can_valid stays True!
    packer = CANPacker(pt.dbc_name)
    _ = pt.vl["CLU11"]
    _ = cam.vl["LKAS11"]
    clu_addr, clu_dat, _ = packer.make_can_msg("CLU11", 0, {"CF_Clu_SPEED_UNIT": 1})
    lkas_addr, lkas_dat, _ = packer.make_can_msg("LKAS11", 2, {"CF_Lkas_HbaSysState": 1, "CF_Lkas_FcwCollisionWarning": 2})

    t_ns = 1_000_000_000
    for _ in range(10):
      pt.update([(t_ns, [(clu_addr, clu_dat, 0)])])
      cam.update([(t_ns, [(lkas_addr, lkas_dat, 2)])])
      t_ns += 20_000_000

    self.assertTrue(pt.can_valid)
    self.assertTrue(cam.can_valid)

    # Without PAS11/AVM/LCA11/FCA11/LKAS12, only AVAIL_MFC is set and fca_ttc_ms stays default 2550
    ext = cs._build_adas_ext(pt, cam)
    self.assertEqual(ext.avail_mask, AVAIL_MFC)
    self.assertEqual(ext.mfc_hba_sys_state, 1)
    self.assertEqual(ext.mfc_fcw_warning, 2)
    self.assertEqual(ext.fca_ttc_ms, DEFAULT_FCA_TTC_MS)

    # Now feed LCA11, PAS11, AVM_HU_PE_00 (bus 0) + LKAS12 (bus 2) + FCA11 (bus 0)
    _ = pt.vl["LCA11"]
    lca_addr, lca_dat, _ = packer.make_can_msg("LCA11", 0, {
      "CF_Lca_Stat": 2, "CF_Lca_IndLeft": 1, "CF_Lca_IndRight": 2,
      "CF_Rcta_Stat": 1, "CF_RCTA_IndRight": 2,
      "CF_FL_SndWan": 1, "CF_RR_SndWan": 1, "CF_SndWarnForClu": 1,
    })
    pas_addr, pas_dat, _ = packer.make_can_msg("PAS11", 0, {
      "CF_Gway_PASOption": 2, "CF_Gway_PASSystemOn": 1,
      "CF_Gway_PASDisplayFLH": 1, "CF_Gway_PASDisplayRCTR": 3, "CF_Gway_PASRsound": 2,
    })
    avm_addr, avm_dat, _ = packer.make_can_msg("AVM_HU_PE_00", 0, {"AVM_Ready": 2, "AVM_View": 4})
    fca_addr, fca_dat, _ = packer.make_can_msg("FCA11", 0, {
      "FCA_Status": 2, "CF_VSM_Warn": 1, "FCA_CmdAct": 1,
      "FCA_TimetoCollision": 750, "FCA_RelativeVelocity": -8.5,
    })
    lkas12_addr, lkas12_dat, _ = packer.make_can_msg("LKAS12", 2, {
      "CF_LkasDawStatus": 2, "CF_LkasTsrStatus": 1, "CF_Lkas_TsrSpeed_Display_Clu": 100,
    })
    pt.update([(t_ns, [
      (clu_addr, clu_dat, 0),
      (lca_addr, lca_dat, 0),
      (pas_addr, pas_dat, 0),
      (avm_addr, avm_dat, 0),
      (fca_addr, fca_dat, 0),
    ])])
    cam.update([(t_ns, [(lkas_addr, lkas_dat, 2), (lkas12_addr, lkas12_dat, 2)])])

    ext2 = cs._build_adas_ext(pt, cam)
    self.assertEqual(ext2.avail_mask, AVAIL_BSM | AVAIL_PARKING | AVAIL_AVM | AVAIL_MFC | AVAIL_LKAS12 | AVAIL_FCA)
    self.assertEqual(ext2.bsm_stat, 2)
    self.assertEqual((ext2.bsm_ind_left, ext2.bsm_ind_right), (1, 2))
    self.assertEqual(ext2.bsm_corner_warn_mask, 0b1001)
    self.assertEqual(ext2.bsm_clu_sound_warn, 1)
    self.assertEqual((ext2.pas_option, ext2.pas_system_on, ext2.pas_fl, ext2.pas_rc, ext2.pas_rear_sound), (2, 1, 1, 3, 2))
    self.assertEqual((ext2.avm_ready, ext2.avm_view), (2, 4))
    self.assertEqual((ext2.mfc_daw_status, ext2.mfc_tsr_status, ext2.mfc_tsr_speed_kph), (2, 1, 100))
    self.assertEqual((ext2.fca_status, ext2.fca_warn, ext2.fca_cmd_act, ext2.fca_ttc_ms), (2, 1, 1, 750))
    self.assertAlmostEqual(ext2.fca_rel_vel_mps, -8.5, places=1)


if __name__ == "__main__":
  unittest.main()
