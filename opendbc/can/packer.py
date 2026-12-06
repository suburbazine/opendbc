from collections.abc import Mapping
from math import floor

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Msg, Signal


class CANPacker:
  def __init__(self, dbc_name: str):
    self.dbc = DBC(dbc_name)
    self.counters: dict[int, int] = {}

  def _pack_msg(self, msg: Msg, values: Mapping[str, float]) -> bytearray:
    address = msg.address
    sigs = msg.sigs
    counter_sigs = msg.counter_sigs
    counter_set = False
    if msg._fast_le_pack:
      raw_int = 0
      for name, value in values.items():
        sig = sigs.get(name)
        if sig is None:
          carlog.error(f"unknown signal {name=} in {msg.name}")
          continue
        if sig._is_unit_scale:
          ival = int(value) if type(value) is int or type(value) is bool else floor(value + 0.5)
        else:
          ival = floor((value - sig.offset) / sig.factor + 0.5)
        raw_int |= (ival & sig._mask) << sig.lsb
        if sig._is_counter:
          counter_set = True
      if counter_sigs:
        if counter_set:
          if len(counter_sigs) == 1:
            sc = counter_sigs[0]
            self.counters[address] = (raw_int >> sc.lsb) & sc._mask
          else:
            self.counters[address] = sum((((raw_int >> sc.lsb) & sc._mask) << sc.counter_shift) for sc in counter_sigs)
        else:
          cnt = self.counters.get(address, 0)
          if len(counter_sigs) == 1:
            sc = counter_sigs[0]
            raw_int |= (cnt & sc._mask) << sc.lsb
          else:
            for sc in counter_sigs:
              raw_int |= ((cnt >> sc.counter_shift) & sc._mask) << sc.lsb
          self.counters[address] = (cnt + 1) % (counter_sigs[0].max_counter + 1)
      dat = bytearray(raw_int.to_bytes(msg.size, 'little'))
    else:
      dat = bytearray(msg.size)
      for name, value in values.items():
        sig = sigs.get(name)
        if sig is None:
          carlog.error(f"unknown signal {name=} in {msg.name}")
          continue
        if sig._is_unit_scale:
          ival = int(value) if type(value) is int or type(value) is bool else floor(value + 0.5)
        else:
          ival = floor((value - sig.offset) / sig.factor + 0.5)
        if ival < 0:
          ival = (1 << sig.size) + ival
        set_value(dat, sig, ival)
        if sig._is_counter:
          counter_set = True
      if counter_sigs:
        if counter_set:
          self.counters[address] = sum(s.get_raw_value(dat) << s.counter_shift for s in counter_sigs)
        else:
          cnt = self.counters.get(address, 0)
          for sc in counter_sigs:
            set_value(dat, sc, cnt >> sc.counter_shift)
          self.counters[address] = (cnt + 1) % (counter_sigs[0].max_counter + 1)
    for sig_checksum in msg.checksum_sigs:
      checksum = sig_checksum.calc_checksum(address, sig_checksum, dat)
      set_value(dat, sig_checksum, checksum)
    return dat

  def pack(self, address: int, values: Mapping[str, float]) -> bytearray:
    msg = self.dbc.addr_to_msg.get(address)
    if msg is None:
      carlog.error(f"msg not found for {address=}")
      return bytearray()
    return self._pack_msg(msg, values)

  def make_can_msg(self, name_or_addr, bus: int, values: Mapping[str, float]):
    if isinstance(name_or_addr, int):
      msg = self.dbc.addr_to_msg.get(name_or_addr)
      if msg is None:
        carlog.error(f"msg not found for address={name_or_addr}")
        return 0, b'', bus
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        carlog.error(f"msg not found for {name_or_addr=}")
        return 0, b'', bus
    if msg.size == 0:
      return 0, b'', bus
    # Direct bytes path when all-LE non-overlapping with no DBC checksum & <=1 counter (avoids bytearray + copy)
    if msg._fast_le_pack and not msg.checksum_sigs and len(msg.counter_sigs) <= 1:
      address = msg.address
      sigs = msg.sigs
      raw_int = 0
      counter_set = False
      for name, value in values.items():
        sig = sigs.get(name)
        if sig is None:
          carlog.error(f"unknown signal {name=} in {msg.name}")
          continue
        if sig._is_unit_scale:
          ival = int(value) if type(value) is int or type(value) is bool else floor(value + 0.5)
        else:
          ival = floor((value - sig.offset) / sig.factor + 0.5)
        raw_int |= (ival & sig._mask) << sig.lsb
        if sig._is_counter:
          self.counters[address] = ival & sig._mask
          counter_set = True
      sig_counter = msg.counter_sig
      if sig_counter is not None and not counter_set:
        cnt = self.counters.get(address, 0)
        raw_int |= (cnt & sig_counter._mask) << sig_counter.lsb
        self.counters[address] = (cnt + 1) % (sig_counter.max_counter + 1)
      return address, raw_int.to_bytes(msg.size, 'little'), bus
    dat = self._pack_msg(msg, values)
    return msg.address, bytes(dat), bus


def set_value(msg: bytearray, sig: Signal, ival: int) -> None:
  msg_len = len(msg)
  if sig._single_byte:
    b = sig._lsb_byte
    if 0 <= b < msg_len:
      if sig._full_byte:
        msg[b] = ival & 0xFF
      else:
        msg[b] = (msg[b] & sig._byte_mask_inv) | ((ival & sig._mask) << sig._lsb_bit)
    return
  i = sig._lsb_byte
  bits = sig.size
  if bits < 64:
    ival &= sig._mask
  lsb_byte = sig._lsb_byte
  lsb_bit = sig._lsb_bit
  step = 1 if sig.is_little_endian else -1
  while 0 <= i < msg_len and bits > 0:
    shift = lsb_bit if lsb_byte == i else 0
    size = 8 - shift
    if bits < size:
      size = bits
    mask = ((1 << size) - 1) << shift
    msg[i] = (msg[i] & ~mask) | ((ival & ((1 << size) - 1)) << shift)
    bits -= size
    ival >>= size
    i += step


CANPacker._set_value = staticmethod(set_value)
