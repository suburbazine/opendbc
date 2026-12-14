"""Lock-free atomic /dev/shm IPC for extended Hyundai/Kia ADAS telemetry.

Publishes DBC-verified signals from `LCA11` (BSM/RCTA/RCW), `PAS11` (8-sensor
ultrasonic parking assist), `AVM_HU_PE_00` (360° surround view), `LKAS11` /
`LKAS12` (OEM Mobileye MFC FCW/LDWS/HBA/DAW/TSR), and OEM `FCA11` (AEB/TTC)
from `CarState.update()` at 20 Hz without modifying `car.capnp` or triggering
a C++ rebuild. Consumed by `openpilot.sunnypilot.ar_bridge` for OpenRadar AR.
"""
from __future__ import annotations

import math
import os
import struct
import time
from dataclasses import dataclass

HYUNDAI_ADAS_EXT_PATH = "/dev/shm/hyundai_adas_ext"

_MAGIC = b"HAEX"
_VERSION = 1

# Availability bitmask flags in `avail_mask`
AVAIL_BSM = 1 << 0      # LCA11 (0x58B, Bus 0)
AVAIL_PARKING = 1 << 1  # PAS11 (0x436, Bus 0)
AVAIL_AVM = 1 << 2      # AVM_HU_PE_00 (0x55B, Bus 0)
AVAIL_MFC = 1 << 3      # LKAS11 (0x340, Bus 2 OEM MFC)
AVAIL_LKAS12 = 1 << 4   # LKAS12 (0x53E, Bus 2 OEM MFC)
AVAIL_FCA = 1 << 5      # OEM FCA11 (0x38D, Bus 0 or Bus 2)

# Fixed 61-byte little-endian binary record (HAEX v1):
#   header:  magic(4s), ver(u8), mono_time(f64), avail_mask(u8)          = 14 B
#   BSM:     11 x u8                                                      = 11 B
#   Parking: 14 x u8 (PAS11 x12 + AVM view & ready)                       = 14 B
#   MFC:     12 x u8 (LKAS11 x9 + LKAS12 x3)                              = 12 B
#   FCA:     4 x u8 + ttc_ms(u16) + rel_vel_mps(f32)                      = 10 B
#   Total                                                                 = 61 B
_FMT = "<4sBdB" + ("B" * 11) + ("B" * 14) + ("B" * 12) + "BBBBHf"
_SIZE = struct.calcsize(_FMT)
assert _SIZE == 61

DEFAULT_FCA_TTC_MS = 2550
STALE_TIMEOUT_S = 0.6
_HAS_SHM = os.path.isdir("/dev/shm")


@dataclass(frozen=True)
class HyundaiAdasExt:
  mono_time: float = 0.0
  avail_mask: int = 0

  # BSM / RCTA / RCW (LCA11 0x58B)
  bsm_stat: int = 0
  bsm_ind_left: int = 0
  bsm_ind_right: int = 0
  bsm_rcta_stat: int = 0
  bsm_rcta_left: int = 0
  bsm_rcta_right: int = 0
  bsm_rcw_stat: int = 0
  bsm_rcw_warning: int = 0
  bsm_sound_warn_stat: int = 0
  bsm_corner_warn_mask: int = 0
  bsm_clu_sound_warn: int = 0

  # Parking Assist (PAS11 0x436) + 360° AVM (AVM_HU_PE_00 0x55B)
  pas_option: int = 0
  pas_system_on: int = 0
  pas_distance_mode: int = 0
  pas_fl: int = 0
  pas_fc: int = 0
  pas_fr: int = 0
  pas_rl: int = 0
  pas_rc: int = 0
  pas_rr: int = 0
  pas_front_sound: int = 0
  pas_rear_sound: int = 0
  pas_check_sound: int = 0
  avm_view: int = 0
  avm_ready: int = 0

  # OEM Mobileye MFC (LKAS11 0x340 Bus 2 + LKAS12 0x53E Bus 2)
  mfc_fcw_sys_state: int = 0
  mfc_fcw_warning: int = 0
  mfc_fcw_bas_req: int = 0
  mfc_fusion_state: int = 0
  mfc_ldws_left_warning: int = 0
  mfc_ldws_right_warning: int = 0
  mfc_sys_warning: int = 0
  mfc_hba_sys_state: int = 0
  mfc_hba_lamp: int = 0
  mfc_daw_status: int = 0
  mfc_tsr_status: int = 0
  mfc_tsr_speed_kph: int = 0

  # OEM Forward Collision-Avoidance Assist (FCA11 0x38D)
  fca_status: int = 0
  fca_warn: int = 0
  fca_cmd_act: int = 0
  fca_stop_req: int = 0
  fca_ttc_ms: int = DEFAULT_FCA_TTC_MS
  fca_rel_vel_mps: float = 0.0


def _u8(val: int | float | bool) -> int:
  v = int(val)
  if v < 0:
    return 0
  if v > 255:
    return 255
  return v


def _u16(val: int | float) -> int:
  v = int(val)
  if v < 0:
    return 0
  if v > 65535:
    return 65535
  return v


def _f32(val: float) -> float:
  f = float(val)
  return f if math.isfinite(f) else 0.0


def _atomic_write(path: str, payload: bytes) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  try:
    with open(tmp, "wb") as f:
      f.write(payload)
    os.replace(tmp, path)
  except OSError:
    try:
      os.unlink(tmp)
    except OSError:
      pass


def pack_hyundai_adas_ext(state: HyundaiAdasExt, *, mono_time: float | None = None) -> bytes:
  """Serialize a `HyundaiAdasExt` snapshot into the 61-byte `HAEX` v1 wire format."""
  t = (time.monotonic() if state.mono_time <= 0.0 else state.mono_time) if mono_time is None else float(mono_time)
  return struct.pack(
    _FMT,
    _MAGIC,
    _VERSION,
    t,
    _u8(state.avail_mask),
    _u8(state.bsm_stat),
    _u8(state.bsm_ind_left),
    _u8(state.bsm_ind_right),
    _u8(state.bsm_rcta_stat),
    _u8(state.bsm_rcta_left),
    _u8(state.bsm_rcta_right),
    _u8(state.bsm_rcw_stat),
    _u8(state.bsm_rcw_warning),
    _u8(state.bsm_sound_warn_stat),
    _u8(state.bsm_corner_warn_mask),
    1 if state.bsm_clu_sound_warn else 0,
    _u8(state.pas_option),
    _u8(state.pas_system_on),
    _u8(state.pas_distance_mode),
    _u8(state.pas_fl),
    _u8(state.pas_fc),
    _u8(state.pas_fr),
    _u8(state.pas_rl),
    _u8(state.pas_rc),
    _u8(state.pas_rr),
    _u8(state.pas_front_sound),
    _u8(state.pas_rear_sound),
    _u8(state.pas_check_sound),
    _u8(state.avm_view),
    _u8(state.avm_ready),
    _u8(state.mfc_fcw_sys_state),
    _u8(state.mfc_fcw_warning),
    1 if state.mfc_fcw_bas_req else 0,
    _u8(state.mfc_fusion_state),
    _u8(state.mfc_ldws_left_warning),
    _u8(state.mfc_ldws_right_warning),
    _u8(state.mfc_sys_warning),
    _u8(state.mfc_hba_sys_state),
    1 if state.mfc_hba_lamp else 0,
    _u8(state.mfc_daw_status),
    _u8(state.mfc_tsr_status),
    _u8(state.mfc_tsr_speed_kph),
    _u8(state.fca_status),
    _u8(state.fca_warn),
    1 if state.fca_cmd_act else 0,
    1 if state.fca_stop_req else 0,
    _u16(state.fca_ttc_ms),
    _f32(state.fca_rel_vel_mps),
  )


def write_hyundai_adas_ext(
  state: HyundaiAdasExt,
  *,
  path: str = HYUNDAI_ADAS_EXT_PATH,
  mono_time: float | None = None,
) -> None:
  """Atomically publish extended Hyundai ADAS telemetry to `/dev/shm`."""
  if not _HAS_SHM and path == HYUNDAI_ADAS_EXT_PATH:
    return
  t = time.monotonic() if mono_time is None else float(mono_time)
  _atomic_write(path, pack_hyundai_adas_ext(state, mono_time=t))


def read_hyundai_adas_ext(
  *,
  path: str = HYUNDAI_ADAS_EXT_PATH,
  now: float | None = None,
  max_age_s: float = STALE_TIMEOUT_S,
) -> HyundaiAdasExt | None:
  """Read fresh extended Hyundai ADAS telemetry, or `None` if absent/stale/corrupt."""
  if not _HAS_SHM and path == HYUNDAI_ADAS_EXT_PATH:
    return None
  try:
    with open(path, "rb") as f:
      raw = f.read(_SIZE + 1)
  except OSError:
    return None

  if len(raw) != _SIZE:
    return None

  fields = struct.unpack_from(_FMT, raw, 0)
  magic, ver, mono_t = fields[0], fields[1], fields[2]
  if magic != _MAGIC or ver != _VERSION or not math.isfinite(mono_t):
    return None

  cur = time.monotonic() if now is None else float(now)
  if (cur - mono_t) > max_age_s or (mono_t - cur) > 1.0:
    return None

  return HyundaiAdasExt(
    mono_time=mono_t,
    avail_mask=fields[3],
    bsm_stat=fields[4],
    bsm_ind_left=fields[5],
    bsm_ind_right=fields[6],
    bsm_rcta_stat=fields[7],
    bsm_rcta_left=fields[8],
    bsm_rcta_right=fields[9],
    bsm_rcw_stat=fields[10],
    bsm_rcw_warning=fields[11],
    bsm_sound_warn_stat=fields[12],
    bsm_corner_warn_mask=fields[13],
    bsm_clu_sound_warn=fields[14],
    pas_option=fields[15],
    pas_system_on=fields[16],
    pas_distance_mode=fields[17],
    pas_fl=fields[18],
    pas_fc=fields[19],
    pas_fr=fields[20],
    pas_rl=fields[21],
    pas_rc=fields[22],
    pas_rr=fields[23],
    pas_front_sound=fields[24],
    pas_rear_sound=fields[25],
    pas_check_sound=fields[26],
    avm_view=fields[27],
    avm_ready=fields[28],
    mfc_fcw_sys_state=fields[29],
    mfc_fcw_warning=fields[30],
    mfc_fcw_bas_req=fields[31],
    mfc_fusion_state=fields[32],
    mfc_ldws_left_warning=fields[33],
    mfc_ldws_right_warning=fields[34],
    mfc_sys_warning=fields[35],
    mfc_hba_sys_state=fields[36],
    mfc_hba_lamp=fields[37],
    mfc_daw_status=fields[38],
    mfc_tsr_status=fields[39],
    mfc_tsr_speed_kph=fields[40],
    fca_status=fields[41],
    fca_warn=fields[42],
    fca_cmd_act=fields[43],
    fca_stop_req=fields[44],
    fca_ttc_ms=fields[45],
    fca_rel_vel_mps=fields[46] if math.isfinite(fields[46]) else 0.0,
  )
