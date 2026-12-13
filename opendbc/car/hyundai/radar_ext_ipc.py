"""Lock-free atomic /dev/shm IPC for extended Mando front radar per-track metadata.

Publishes signals present in `hyundai_kia_mando_front_radar_generated` (`UNKNOWN_1` RCS in dBsm,
`STATE`, `STATE_2`, slot index, and `REL_ACCEL`) from `card`'s 20 Hz `RadarInterface` without
modifying `car.capnp` or forcing a C++ rebuild. Consumed by `ar_bridge` for OpenRadar AR.
"""
from __future__ import annotations

import os
import struct
import time
from collections.abc import Sequence
from dataclasses import dataclass

MANDO_RADAR_EXT_PATH = "/dev/shm/mando_radar_ext"

_MAGIC = b"MRDE"
_VERSION = 1
_HDR_FMT = "<4sBdB"  # magic(4s), ver(u8), mono_time(f64), count(u8) = 14 bytes
_REC_FMT = "<QbBBBf"  # track_id(u64), rcs_dbsm(i8), state(u8), state2(u8), slot(u8), rel_accel(f32) = 16 bytes
_HDR_SIZE = struct.calcsize(_HDR_FMT)
_REC_SIZE = struct.calcsize(_REC_FMT)
MAX_TRACKS = 32
STALE_TIMEOUT_S = 0.6


@dataclass(frozen=True)
class MandoTrackMeta:
  track_id: int
  rcs_dbsm: int
  state: int
  state2: int
  slot: int
  rel_accel: float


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


def write_mando_radar_ext(
  tracks: Sequence[tuple[int, int, int, int, int, float]],
  *,
  path: str = MANDO_RADAR_EXT_PATH,
  mono_time: float | None = None,
) -> None:
  """Atomically publish up to 32 active Mando radar track metadata entries to `/dev/shm`.

  Each tuple is `(track_id, rcs_dbsm, state, state2, slot, rel_accel)`.
  """
  t = time.monotonic() if mono_time is None else float(mono_time)
  items = tracks[:MAX_TRACKS]
  buf = bytearray(_HDR_SIZE + len(items) * _REC_SIZE)
  struct.pack_into(_HDR_FMT, buf, 0, _MAGIC, _VERSION, t, len(items))
  off = _HDR_SIZE
  for track_id, rcs_dbsm, state, state2, slot, rel_accel in items:
    rcs_clamped = max(-128, min(127, int(rcs_dbsm)))
    struct.pack_into(
      _REC_FMT,
      buf,
      off,
      int(track_id) & 0xFFFFFFFFFFFFFFFF,
      rcs_clamped,
      int(state) & 0xFF,
      int(state2) & 0xFF,
      int(slot) & 0xFF,
      float(rel_accel),
    )
    off += _REC_SIZE
  _atomic_write(path, bytes(buf))


def read_mando_radar_ext(
  *,
  path: str = MANDO_RADAR_EXT_PATH,
  now: float | None = None,
  max_age_s: float = STALE_TIMEOUT_S,
) -> dict[int, MandoTrackMeta] | None:
  """Read active Mando track metadata keyed by `track_id`, or `None` if absent/stale/corrupt."""
  try:
    with open(path, "rb") as f:
      raw = f.read(_HDR_SIZE + MAX_TRACKS * _REC_SIZE)
  except OSError:
    return None

  if len(raw) < _HDR_SIZE:
    return None
  magic, ver, t, count = struct.unpack_from(_HDR_FMT, raw, 0)
  if magic != _MAGIC or ver != _VERSION or count > MAX_TRACKS:
    return None
  if len(raw) < _HDR_SIZE + count * _REC_SIZE:
    return None

  cur = time.monotonic() if now is None else float(now)
  if (cur - t) > max_age_s or (t - cur) > 1.0:
    return None

  out: dict[int, MandoTrackMeta] = {}
  off = _HDR_SIZE
  for _ in range(count):
    track_id, rcs_dbsm, state, state2, slot, rel_accel = struct.unpack_from(_REC_FMT, raw, off)
    out[track_id] = MandoTrackMeta(
      track_id=track_id,
      rcs_dbsm=rcs_dbsm,
      state=state,
      state2=state2,
      slot=slot,
      rel_accel=rel_accel,
    )
    off += _REC_SIZE
  return out
