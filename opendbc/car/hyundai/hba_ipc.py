"""Minimal standalone /dev/shm IPC helpers for Hyundai LKAS11 HBA supplementation.

Matches openpilot.sunnypilot.hba.ipc binary wire format without importing openpilot.
"""
import os
import struct
import time

HBA_CAR_STATE_PATH = "/dev/shm/hba_car_state"
HBA_CMD_PATH = "/dev/shm/hba_cmd"

_CAR_MAGIC = b"HBAC"
_CMD_MAGIC = b"HBAO"
_VERSION = 1

_CAR_FMT = "<4sBdBBBBBB"
_CMD_FMT = "<4sBdBBBf"
_CMD_SIZE = struct.calcsize(_CMD_FMT)
_STALE_TIMEOUT_S = 0.6
_HAS_SHM = os.path.isdir("/dev/shm")


def write_hba_car_state(
  hba_control_mode: bool,
  headlamp_low: bool,
  headlamp_high: bool,
  headlamp_high_sw: bool,
  stock_hba_state: int,
  stock_hba_lamp: int,
  path: str = HBA_CAR_STATE_PATH,
) -> None:
  if not _HAS_SHM and path == HBA_CAR_STATE_PATH:
    return
  payload = struct.pack(
    _CAR_FMT,
    _CAR_MAGIC,
    _VERSION,
    time.monotonic(),
    1 if hba_control_mode else 0,
    1 if headlamp_low else 0,
    1 if headlamp_high else 0,
    1 if headlamp_high_sw else 0,
    int(stock_hba_state) & 0xFF,
    int(stock_hba_lamp) & 0xFF,
  )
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


def read_hba_override(path: str = HBA_CMD_PATH, max_age_s: float = _STALE_TIMEOUT_S) -> int | None:
  """Return desired CF_Lkas_HbaSysState (1=low, 2=high) if fresh & active, else None (passthrough)."""
  if not _HAS_SHM and path == HBA_CMD_PATH:
    return None
  try:
    with open(path, "rb") as f:
      raw = f.read(_CMD_SIZE)
    if len(raw) != _CMD_SIZE:
      return None
    magic, ver, t, desired, mode, _reason, _conf = struct.unpack(_CMD_FMT, raw)
    if magic != _CMD_MAGIC or ver != _VERSION or mode == 0:
      return None
    now = time.monotonic()
    if now - t > max_age_s or t - now > 1.0:
      return None
    if desired in (1, 2):
      return desired
    return None
  except OSError:
    return None
