import re
import os
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import cache

from opendbc import DBC_PATH, get_generated_dbcs

# TODO: these should just be passed in along with the DBC file
from opendbc.car.honda.hondacan import honda_checksum
from opendbc.car.toyota.toyotacan import toyota_checksum
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.chrysler.chryslercan import chrysler_checksum, fca_giorgio_checksum
from opendbc.car.hyundai.hyundaican import hyundai_can_checksum
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.volkswagen.mlbcan import volkswagen_mlb_checksum
from opendbc.car.volkswagen.mqbcan import volkswagen_meb_alt_crc_checksum, volkswagen_mqb_meb_checksum, xor_checksum
from opendbc.car.tesla.teslacan import tesla_checksum
from opendbc.car.body.bodycan import body_checksum
from opendbc.car.byd.bydcan import byd_checksum
from opendbc.car.psa.psacan import psa_checksum
from opendbc.car.rivian.riviancan import rivian_checksum
from opendbc.car.ford.fordcan import FORD_CHECKSUM_FIELDS, ford_checksum
from opendbc.car.mg.mgcan import mg_checksum


class SignalType:
  DEFAULT = 0
  COUNTER = 1
  HONDA_CHECKSUM = 2
  TOYOTA_CHECKSUM = 3
  BODY_CHECKSUM = 4
  VOLKSWAGEN_MQB_MEB_CHECKSUM = 5
  XOR_CHECKSUM = 6
  SUBARU_CHECKSUM = 7
  CHRYSLER_CHECKSUM = 8
  HKG_CAN_FD_CHECKSUM = 9
  FCA_GIORGIO_CHECKSUM = 10
  TESLA_CHECKSUM = 11
  PSA_CHECKSUM = 12
  VOLKSWAGEN_MLB_CHECKSUM = 13
  BYD_CHECKSUM = 14
  RIVIAN_CHECKSUM = 15
  FORD_CHECKSUM = 16
  MG_CHECKSUM = 17
  HYUNDAI_CHECKSUM = 18


@dataclass(slots=True)
class Signal:
  name: str
  start_bit: int
  msb: int
  lsb: int
  size: int
  is_signed: bool
  factor: float
  offset: float
  is_little_endian: bool
  type: int = SignalType.DEFAULT
  calc_checksum: 'Callable[[int, Signal, bytearray], int] | None' = None
  checksum_fields: tuple['Signal', ...] = ()
  max_counter: int = field(init=False)  # a counter's last value before it wraps to 0
  counter_shift: int = 0  # where this signal's bits go in a counter split across signals
  _mask: int = field(init=False, repr=False, compare=False)
  _sign_bit: int = field(init=False, repr=False, compare=False)
  _sign_sub: int = field(init=False, repr=False, compare=False)
  _start_byte: int = field(init=False, repr=False, compare=False)
  _end_byte: int = field(init=False, repr=False, compare=False)
  _end_byte_p1: int = field(init=False, repr=False, compare=False)
  _lsb_byte: int = field(init=False, repr=False, compare=False)
  _lsb_bit: int = field(init=False, repr=False, compare=False)
  _single_byte: bool = field(init=False, repr=False, compare=False)
  _full_byte: bool = field(init=False, repr=False, compare=False)
  _byte_mask_inv: int = field(init=False, repr=False, compare=False)
  _be_end_bit: int = field(init=False, repr=False, compare=False)
  _is_unit_scale: bool = field(init=False, repr=False, compare=False)
  _is_counter: bool = field(init=False, repr=False, compare=False)

  def __post_init__(self) -> None:
    size = self.size
    mask = (1 << size) - 1
    self._mask = mask
    self.max_counter = mask
    if self.is_signed and size > 0:
      self._sign_bit = 1 << (size - 1)
      self._sign_sub = 1 << size
    else:
      self._sign_bit = 0
      self._sign_sub = 0
    lsb_byte = self.lsb // 8
    msb_byte = self.msb // 8
    self._lsb_byte = lsb_byte
    self._lsb_bit = self.lsb & 7
    if self.is_little_endian:
      self._start_byte = lsb_byte
      self._end_byte = msb_byte
      self._be_end_bit = 0
    else:
      self._start_byte = msb_byte
      self._end_byte = lsb_byte
      self._be_end_bit = (lsb_byte + 1) * 8 - self._lsb_bit
    self._end_byte_p1 = self._end_byte + 1
    self._single_byte = self._start_byte == self._end_byte
    self._full_byte = self._single_byte and self._lsb_bit == 0 and size == 8
    self._byte_mask_inv = (~(mask << self._lsb_bit)) & 0xFF if self._single_byte else 0
    self._is_unit_scale = self.factor == 1.0 and self.offset == 0.0
    self._is_counter = self.type == SignalType.COUNTER or self.name == "COUNTER"

  def get_raw_value(self, dat: bytes | bytearray) -> int:
    if self._end_byte < len(dat):
      if self._single_byte:
        if self._full_byte:
          return dat[self._start_byte]
        return (dat[self._start_byte] >> self._lsb_bit) & self._mask
      if self.is_little_endian:
        return (int.from_bytes(dat[self._start_byte:self._end_byte_p1], 'little') >> self._lsb_bit) & self._mask
      return (int.from_bytes(dat[self._start_byte:self._end_byte_p1], 'big') >> self._lsb_bit) & self._mask
    ret = 0
    i = self.msb // 8
    bits = self.size
    dat_len = len(dat)
    while 0 <= i < dat_len and bits > 0:
      lsb = self.lsb if self._lsb_byte == i else i * 8
      msb = self.msb if (self.msb // 8) == i else (i + 1) * 8 - 1
      size = msb - lsb + 1
      d = (dat[i] >> (lsb - (i * 8))) & ((1 << size) - 1)
      ret |= d << (bits - size)
      bits -= size
      i = i - 1 if self.is_little_endian else i + 1
    return ret


@dataclass(slots=True)
class Msg:
  name: str
  address: int
  size: int
  sigs: dict[str, Signal]
  counter_sig: Signal | None = field(default=None, init=False, repr=False, compare=False)
  counter_sigs: tuple[Signal, ...] = field(default=(), init=False, repr=False, compare=False)
  checksum_sig: Signal | None = field(default=None, init=False, repr=False, compare=False)
  checksum_sigs: tuple[Signal, ...] = field(default=(), init=False, repr=False, compare=False)
  _fast_le_pack: bool = field(default=False, init=False, repr=False, compare=False)


@dataclass(slots=True)
class Val:
  name: str
  address: int
  def_val: str


BO_RE = re.compile(r"^BO_ (\w+) (\w+) *: (\w+) (\w+)")
SG_RE = re.compile(r"^SG_ (\w+) : (\d+)\|(\d+)@(\d)([+-]) \(([0-9.+\-eE]+),([0-9.+\-eE]+)\) \[[0-9.+\-eE]+\|[0-9.+\-eE]+\] \".*\" .*")
SGM_RE = re.compile(r"^SG_ (\w+) (\w+) *: (\d+)\|(\d+)@(\d)([+-]) \(([0-9.+\-eE]+),([0-9.+\-eE]+)\) \[[0-9.+\-eE]+\|[0-9.+\-eE]+\] \".*\" .*")
VAL_RE = re.compile(r"^VAL_ (\w+) (\w+) (.*);")
VAL_SPLIT_RE = re.compile(r'["]+')


@cache
class DBC:
  def __init__(self, name: str):
    if os.path.exists(name):
      self._parse_file(name)
    else:
      dbc_path = os.path.join(DBC_PATH, name + ".dbc")
      if content := get_generated_dbcs().get(name):
        self._parse_content(name, content)
      elif os.path.exists(dbc_path):
        self._parse_file(dbc_path)
      else:
        raise FileNotFoundError(f"DBC not found: {name}")

  def _parse_file(self, path: str):
    self.name = os.path.basename(path).replace(".dbc", "")
    with open(path) as f:
      lines = f.readlines()
    self._parse_lines(lines)

  def _parse_content(self, name: str, content: str):
    self.name = name
    lines = content.splitlines(keepends=True)
    self._parse_lines(lines)

  def _parse_lines(self, lines: list[str]):

    self.checksum_state = checksum_state = get_checksum_state(self.name)
    be_bits = [j + i * 8 for i in range(64) for j in range(7, -1, -1)]
    self.msgs: dict[int, Msg] = {}
    self.addr_to_msg: dict[int, Msg] = {}
    self.name_to_msg: dict[str, Msg] = {}
    self.vals: list[Val] = []
    address = 0
    signals_temp: dict[int, dict[str, Signal]] = {}
    for line_num, line in enumerate(lines, 1):
      line = line.strip()
      if line.startswith("BO_ "):
        m = BO_RE.match(line)
        if not m:
          continue
        address = int(m.group(1), 0)
        msg_name = m.group(2)
        size = int(m.group(3), 0)
        sigs = {}
        self.msgs[address] = Msg(msg_name, address, size, sigs)
        self.addr_to_msg[address] = self.msgs[address]
        self.name_to_msg[msg_name] = self.msgs[address]
        signals_temp[address] = sigs
      elif line.startswith("SG_ "):
        m = SG_RE.search(line)
        offset = 0
        if not m:
          m = SGM_RE.search(line)
          if not m:
            continue
          offset = 1
        sig_name = m.group(1)
        start_bit = int(m.group(2 + offset))
        size = int(m.group(3 + offset))
        is_little_endian = m.group(4 + offset) == "1"
        is_signed = m.group(5 + offset) == "-"
        factor = float(m.group(6 + offset))
        offset_val = float(m.group(7 + offset))

        if is_little_endian:
          lsb = start_bit
          msb = start_bit + size - 1
        else:
          idx = be_bits.index(start_bit)
          lsb = be_bits[idx + size - 1]
          msb = start_bit

        sig = Signal(sig_name, start_bit, msb, lsb, size, is_signed, factor, offset_val, is_little_endian)
        set_signal_type(sig, checksum_state, self.name, line_num, address)
        signals_temp[address][sig_name] = sig
      elif line.startswith("VAL_ "):
        m = VAL_RE.search(line)
        if not m:
          continue
        val_addr = int(m.group(1), 0)
        sgname = m.group(2)
        defs = m.group(3)
        words = [w.strip() for w in VAL_SPLIT_RE.split(defs) if w.strip()]
        words = [w.upper().replace(" ", "_") for w in words]
        val_def = " ".join(words).strip()
        self.vals.append(Val(sgname, val_addr, val_def))
    for addr, sigs in signals_temp.items():
      msg = self.msgs[addr]
      msg.sigs = sigs
      if checksum_state and checksum_state.checksum_fields and addr in checksum_state.checksum_fields:
        fields = tuple(sigs[name] for name in checksum_state.checksum_fields[addr])
        for sig in sigs.values():
          if sig.calc_checksum:
            sig.checksum_fields = fields
      msg.counter_sigs = tuple(s for s in sigs.values() if s._is_counter)
      msg.counter_sig = msg.counter_sigs[0] if msg.counter_sigs else None
      msg.checksum_sigs = tuple(s for s in sigs.values() if s.calc_checksum is not None)
      msg.checksum_sig = msg.checksum_sigs[0] if msg.checksum_sigs else None
      all_le_in_bounds = msg.size > 0
      used_bits = 0
      max_bit = msg.size * 8
      for s in sigs.values():
        if not s.is_little_endian or s.msb >= max_bit:
          all_le_in_bounds = False
          break
        sig_bits = s._mask << s.lsb
        if used_bits & sig_bits:
          all_le_in_bounds = False
          break
        used_bits |= sig_bits
      msg._fast_le_pack = all_le_in_bounds


# ***** checksum functions *****

def tesla_setup_signal(sig: Signal, dbc_name: str, line_num: int) -> None:
  if sig.name.endswith("Counter"):
    sig.type = SignalType.COUNTER
  elif sig.name.endswith("Checksum"):
    sig.type = SignalType.TESLA_CHECKSUM
    sig.calc_checksum = tesla_checksum


def ford_setup_signal(sig: Signal, dbc_name: str, line_num: int) -> None:
  if sig.name in ("VehVActlBrk_No_Cnt", "VehVActlEng_No_Cnt", "VehRollYaw_No_Cnt"):
    sig.type = SignalType.COUNTER


def rivian_setup_signal(sig: Signal, dbc_name: str, line_num: int) -> None:
  if sig.name.endswith("Counter"):
    sig.type = SignalType.COUNTER
    sig.max_counter = 14  # 0 to 14, despite the 4-bit field


def mg_setup_signal(sig: Signal, dbc_name: str, line_num: int) -> None:
  if sig.name in ("VehSpdAvgAlvRCHSC2", "ChLKAAlvRCHSC2", "BrkPdlAppdRCHSC2", "EPTAccelActuPosAlvRCHSC2", "ACCSysAlvRlngCtr_SCSHSC2"):
    sig.type = SignalType.COUNTER


def hyundai_setup_signal(sig: Signal, dbc_name: str, line_num: int) -> None:
  if ((sig.name == "Checksum" and sig.size == 4) or sig.name in ("CheckSum_TCS3", "CR_VSM_ChkSum") or
      sig.name.startswith("WHL_SPD_Checksum_")):
    sig.type = SignalType.HYUNDAI_CHECKSUM
    sig.calc_checksum = hyundai_can_checksum
  elif sig.name in ("AliveCounter", "AliveCounterTCS", "CR_VSM_Alive", "CF_Clu_AliveCnt1"):
    sig.type = SignalType.COUNTER
  elif sig.name in ("WHL_SPD_AliveCounter_LSB", "WHL_SPD_AliveCounter_MSB"):
    # one 4-bit counter, split in two
    sig.type = SignalType.COUNTER
    sig.max_counter = 15
    sig.counter_shift = 2 if sig.name.endswith("_MSB") else 0


@dataclass
class ChecksumState:
  checksum_type: int
  calc_checksum: Callable[[int, Signal, bytearray], int] | None
  setup_signal: Callable[[Signal, str, int], None] | None = None
  ignore_checksum: bool = False
  ignore_counter: bool = False
  checksum_pattern: str = r"^CHECKSUM$"
  checksum_fields: dict[int, tuple[str, ...]] | None = None


def get_checksum_state(dbc_name: str) -> ChecksumState | None:
  if dbc_name.startswith(("honda_", "acura_")):
    return ChecksumState(SignalType.HONDA_CHECKSUM, honda_checksum)
  elif dbc_name.startswith(("toyota_", "lexus_")):
    return ChecksumState(SignalType.TOYOTA_CHECKSUM, toyota_checksum)
  elif dbc_name == "hyundai_can_generated":
    # TODO: some cars set them and some don't. check them on the ones that do set them
    return ChecksumState(SignalType.HYUNDAI_CHECKSUM, hyundai_can_checksum, hyundai_setup_signal, ignore_checksum=True, ignore_counter=True)
  elif dbc_name.startswith("hyundai_canfd_generated"):
    return ChecksumState(SignalType.HKG_CAN_FD_CHECKSUM, hkg_can_fd_checksum)
  elif dbc_name.startswith("vw_meb_2024"):
    return ChecksumState(SignalType.VOLKSWAGEN_MQB_MEB_CHECKSUM, volkswagen_meb_alt_crc_checksum)
  elif dbc_name.startswith(("vw_mqb", "vw_mqbevo", "vw_meb")):
    return ChecksumState(SignalType.VOLKSWAGEN_MQB_MEB_CHECKSUM, volkswagen_mqb_meb_checksum)
  elif dbc_name.startswith("vw_mlb"):
    return ChecksumState(SignalType.VOLKSWAGEN_MLB_CHECKSUM, volkswagen_mlb_checksum)
  elif dbc_name.startswith("vw_pq"):
    return ChecksumState(SignalType.XOR_CHECKSUM, xor_checksum)
  elif dbc_name.startswith("subaru_global_"):
    return ChecksumState(SignalType.SUBARU_CHECKSUM, subaru_checksum)
  elif dbc_name.startswith("chrysler_"):
    return ChecksumState(SignalType.CHRYSLER_CHECKSUM, chrysler_checksum)
  elif dbc_name.startswith("fca_giorgio"):
    return ChecksumState(SignalType.FCA_GIORGIO_CHECKSUM, fca_giorgio_checksum)
  elif dbc_name.startswith("comma_body"):
    return ChecksumState(SignalType.BODY_CHECKSUM, body_checksum)
  elif dbc_name.startswith("tesla_model3_party"):
    return ChecksumState(SignalType.TESLA_CHECKSUM, tesla_checksum, tesla_setup_signal)
  elif dbc_name.startswith("psa_"):
    return ChecksumState(SignalType.PSA_CHECKSUM, psa_checksum)
  elif dbc_name.startswith("byd_"):
    return ChecksumState(SignalType.BYD_CHECKSUM, byd_checksum)
  elif dbc_name == "ford_lincoln_base_pt":
    # Other _Cs fields are optional or use model-specific checksum algorithms.
    return ChecksumState(SignalType.FORD_CHECKSUM, ford_checksum, ford_setup_signal, checksum_pattern=r"_Cs$",
                         checksum_fields=FORD_CHECKSUM_FIELDS)
  elif dbc_name == "mg":
    return ChecksumState(SignalType.MG_CHECKSUM, mg_checksum, mg_setup_signal, checksum_pattern=r"Chksm|^ChLKARespToqPVHSC2$")
  elif dbc_name == "rivian_primary_actuator":
    return ChecksumState(SignalType.RIVIAN_CHECKSUM, rivian_checksum, rivian_setup_signal, checksum_pattern=r"_Checksum$")
  return None


def set_signal_type(sig: Signal, chk: ChecksumState | None, dbc_name: str, line_num: int, address: int) -> None:
  sig.calc_checksum = None
  if chk:
    if chk.setup_signal:
      chk.setup_signal(sig, dbc_name, line_num)
    if (re.search(chk.checksum_pattern, sig.name) and
        (chk.checksum_fields is None or address in chk.checksum_fields)):
      sig.type = chk.checksum_type
      sig.calc_checksum = chk.calc_checksum
    elif sig.name == "COUNTER":
      sig.type = SignalType.COUNTER
  sig._is_counter = sig.type == SignalType.COUNTER or sig.name == "COUNTER"
