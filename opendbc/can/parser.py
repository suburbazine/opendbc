import math
import numbers
from collections import defaultdict, deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal


MAX_BAD_COUNTER = 5
CAN_INVALID_CNT = 5


@dataclass(slots=True)
class MessageState:
  address: int
  name: str
  size: int
  signals: list[Signal]
  ignore_alive: bool = False
  ignore_checksum: bool = False
  ignore_counter: bool = False
  frequency: float = 0.0
  timeout_threshold: float = 1e5  # default to 1Hz threshold
  vals: list[float] = field(default_factory=list)
  all_vals: list[list[float]] = field(default_factory=list)
  timestamps: deque[int] = field(default_factory=lambda: deque(maxlen=500))
  counter: int = 0
  counter_fail: int = 0
  first_seen_nanos: int = 0
  last_warning_log_nanos: int = 0
  _last_ts: int = field(default=0, init=False, repr=False, compare=False)
  _dirty: bool = field(default=False, init=False, repr=False, compare=False)
  _learn_freq: bool = field(default=True, init=False, repr=False, compare=False)
  _max_byte: int = field(default=-1, init=False, repr=False, compare=False)
  _has_le: bool = field(default=False, init=False, repr=False, compare=False)
  _has_be: bool = field(default=False, init=False, repr=False, compare=False)
  _check_sigs: tuple[Signal, ...] = field(default=(), init=False, repr=False, compare=False)
  _le_unsigned_specs: tuple = field(default=(), init=False, repr=False, compare=False)
  _le_signed_specs: tuple = field(default=(), init=False, repr=False, compare=False)
  _be_unsigned_specs: tuple = field(default=(), init=False, repr=False, compare=False)
  _be_signed_specs: tuple = field(default=(), init=False, repr=False, compare=False)
  _vl_dict: dict[str, float] | None = field(default=None, init=False, repr=False, compare=False)
  _parser: 'CANParser | None' = field(default=None, init=False, repr=False, compare=False)

  def __post_init__(self) -> None:
    sigs = self.signals
    self._learn_freq = self.frequency < 1e-5
    self._max_byte = max((s._end_byte for s in sigs), default=-1)
    self._check_sigs = tuple(s for s in sigs if s.calc_checksum is not None or s.type == 1)
    self._has_le = any(s.is_little_endian for s in sigs)
    self._has_be = any(not s.is_little_endian for s in sigs)

  def _bind(self, parser: 'CANParser', vl_dict: dict[str, float], vl_all_dict: dict[str, list[float]]) -> None:
    sigs = self.signals
    self._parser = parser
    self._vl_dict = vl_dict
    self.vals = [0.0] * len(sigs)
    self.all_vals = [[] for _ in sigs]
    le_u = []
    le_s = []
    be_u = []
    be_s = []
    for i, sig in enumerate(sigs):
      av = self.all_vals[i]
      vl_all_dict[sig.name] = av
      append_all = av.append
      if sig.is_little_endian:
        if sig.is_signed:
          le_s.append((i, sig.name, sig.lsb, sig._mask, sig._sign_bit, sig._sign_sub, sig.factor, sig.offset, append_all))
        else:
          le_u.append((i, sig.name, sig.lsb, sig._mask, sig.factor, sig.offset, append_all))
      else:
        if sig.is_signed:
          be_s.append((i, sig.name, sig._be_end_bit, sig._mask, sig._sign_bit, sig._sign_sub, sig.factor, sig.offset, append_all))
        else:
          be_u.append((i, sig.name, sig._be_end_bit, sig._mask, sig.factor, sig.offset, append_all))
    self._le_unsigned_specs = tuple(le_u)
    self._le_signed_specs = tuple(le_s)
    self._be_unsigned_specs = tuple(be_u)
    self._be_signed_specs = tuple(be_s)
    self._learn_freq = self.frequency < 1e-5

  def rate_limited_log(self, last_update_nanos: int, msg: str) -> None:
    if (last_update_nanos - self.last_warning_log_nanos) >= 1_000_000_000:
      carlog.warning(f"CANParser: {hex(self.address)} {self.name} {msg}")
      self.last_warning_log_nanos = last_update_nanos

  def _check_signals(self, nanos: int, dat: bytes) -> bool:
    checksum_failed = False
    counter_failed = False
    ignore_checksum = self.ignore_checksum
    ignore_counter = self.ignore_counter
    if ignore_checksum and ignore_counter:
      return True
    counter = 0
    counter_sig = None
    for sig in self._check_sigs:
      tmp = sig.get_raw_value(dat)
      if sig.is_signed and tmp >= sig._sign_bit:
        tmp -= sig._sign_sub
      if not ignore_checksum and sig.calc_checksum is not None:
        expected_checksum = sig.calc_checksum(self.address, sig, bytearray(dat))
        if tmp != expected_checksum:
          checksum_failed = True
          self.rate_limited_log(nanos, f"checksum failed: received {hex(tmp)}, calculated {hex(expected_checksum)}")
      if not ignore_counter and sig.type == 1:  # COUNTER, which may be split across signals
        counter |= tmp << sig.counter_shift
        counter_sig = sig
    if not ignore_counter and counter_sig is not None:
      counter_failed = not self.update_counter(counter, counter_sig.max_counter)
    return not (checksum_failed or counter_failed)

  def _maybe_learn_freq(self) -> None:
    if self.frequency >= 1e-5:
      self._learn_freq = False
      return
    ts = self.timestamps
    n = len(ts)
    if n >= 3:
      dt = (ts[-1] - ts[0]) * 1e-9
      if (dt > 1.0 or (ts.maxlen is not None and n >= ts.maxlen)) and dt != 0:
        self.frequency = min(n / dt, 100.0)
        self.timeout_threshold = (1_000_000_000 / self.frequency) * 10
        self._learn_freq = False
        if self._parser is not None:
          self._parser._update_bus_timeout_cache()

  def _parse_bound(self, nanos: int, dat: bytes) -> bool:
    if self.first_seen_nanos == 0:
      self.first_seen_nanos = nanos

    if self._check_sigs and not self._check_signals(nanos, dat):
      return False

    vl = self._vl_dict
    vals = self.vals
    dat_len = len(dat)
    if dat_len > self._max_byte:
      if self._has_le:
        le_int = int.from_bytes(dat, 'little')
        for i, name, lsb, mask, factor, offset, append_all in self._le_unsigned_specs:
          v = ((le_int >> lsb) & mask) * factor + offset
          vl[name] = v
          vals[i] = v
          append_all(v)
        for i, name, lsb, mask, sign_bit, sign_sub, factor, offset, append_all in self._le_signed_specs:
          tmp = (le_int >> lsb) & mask
          if tmp >= sign_bit:
            tmp -= sign_sub
          v = tmp * factor + offset
          vl[name] = v
          vals[i] = v
          append_all(v)
      if self._has_be:
        be_int = int.from_bytes(dat, 'big')
        dat_bits = dat_len << 3
        for i, name, be_end_bit, mask, factor, offset, append_all in self._be_unsigned_specs:
          v = ((be_int >> (dat_bits - be_end_bit)) & mask) * factor + offset
          vl[name] = v
          vals[i] = v
          append_all(v)
        for i, name, be_end_bit, mask, sign_bit, sign_sub, factor, offset, append_all in self._be_signed_specs:
          tmp = (be_int >> (dat_bits - be_end_bit)) & mask
          if tmp >= sign_bit:
            tmp -= sign_sub
          v = tmp * factor + offset
          vl[name] = v
          vals[i] = v
          append_all(v)
    else:
      all_vals = self.all_vals
      for i, sig in enumerate(self.signals):
        tmp = sig.get_raw_value(dat)
        if sig.is_signed and tmp >= sig._sign_bit:
          tmp -= sig._sign_sub
        v = tmp * sig.factor + sig.offset
        vl[sig.name] = v
        vals[i] = v
        all_vals[i].append(v)

    self._last_ts = nanos
    self.timestamps.append(nanos)
    if self._learn_freq:
      self._maybe_learn_freq()
    return True

  def parse(self, nanos: int, dat: bytes) -> bool:
    if self._vl_dict is not None:
      return self._parse_bound(nanos, dat)

    if self.first_seen_nanos == 0:
      self.first_seen_nanos = nanos

    if self._check_sigs and not self._check_signals(nanos, dat):
      return False

    if not self.vals:
      self.vals = [0.0] * len(self.signals)
      self.all_vals = [[] for _ in self.signals]

    vals = self.vals
    all_vals = self.all_vals
    for i, sig in enumerate(self.signals):
      tmp = sig.get_raw_value(dat)
      if sig.is_signed and tmp >= sig._sign_bit:
        tmp -= sig._sign_sub
      v = tmp * sig.factor + sig.offset
      vals[i] = v
      all_vals[i].append(v)

    self._last_ts = nanos
    self.timestamps.append(nanos)
    if self._learn_freq:
      self._maybe_learn_freq()
    return True

  def update_counter(self, cur_count: int, max_counter: int) -> bool:
    if (self.counter + 1) % (max_counter + 1) != cur_count:
      self.counter_fail = min(self.counter_fail + 1, MAX_BAD_COUNTER)
    elif self.counter_fail > 0:
      self.counter_fail -= 1
    self.counter = cur_count
    return self.counter_fail < MAX_BAD_COUNTER

  def valid(self, current_nanos: int, bus_timeout: bool) -> bool:
    if self.ignore_alive:
      return True
    if not self.timestamps:
      return False
    if (current_nanos - self._last_ts) > self.timeout_threshold:
      return False
    return True


class _TSDict(Mapping[str, int]):
  __slots__ = ('_keys', '_key_set', '_state')

  def __init__(self, signal_names: list[str], state: MessageState):
    self._keys = tuple(signal_names)
    self._key_set = frozenset(signal_names)
    self._state = state

  def __getitem__(self, key: str) -> int:
    if key not in self._key_set:
      raise KeyError(key)
    return self._state._last_ts

  def __iter__(self):
    return iter(self._keys)

  def __len__(self) -> int:
    return len(self._keys)

  def __contains__(self, key: object) -> bool:
    return key in self._key_set

  def copy(self) -> dict[str, int]:
    ts = self._state._last_ts
    return {k: ts for k in self._keys}

  def __repr__(self) -> str:
    return repr(self.copy())


class VLDict(dict):
  def __init__(self, parser):
    super().__init__()
    self.parser = parser

  def __missing__(self, key):
    self.parser._add_message(key)
    return dict.__getitem__(self, key)


class CANParser:
  def __init__(self, dbc_name: str, messages: Sequence[tuple[str | int, float]], bus: int):
    self.dbc_name: str = dbc_name
    self.bus: int = bus
    self.dbc = DBC(dbc_name)

    self.vl: dict[int | str, dict[str, float]] = VLDict(self)
    self.vl_all: dict[int | str, dict[str, list[float]]] = {}
    self.ts_nanos: dict[int | str, dict[str, int]] = {}
    self.addresses: set[int] = set()
    self.message_states: dict[int, MessageState] = {}
    self._states: list[MessageState] = []
    self._dirty_states: list[MessageState] = []
    self._all_ignore_alive: bool = True
    self._bus_timeout_threshold: float = 500 * 1_000_000

    for name_or_addr, freq in messages:
      if isinstance(name_or_addr, numbers.Number):
        msg = self.dbc.addr_to_msg.get(int(name_or_addr))
      else:
        msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        raise RuntimeError(f"could not find message {name_or_addr!r} in DBC {dbc_name}")
      if msg.address in self.addresses:
        raise RuntimeError("Duplicate Message Check: %d" % msg.address)

      self._add_message(name_or_addr, freq)

    self.can_invalid_cnt: int = CAN_INVALID_CNT
    self.last_nonempty_nanos: int = 0
    self._last_update_nanos: int = 0
    self._last_invalid_log_nanos: int | None = None

  def _update_bus_timeout_cache(self) -> None:
    states = self._states
    self._all_ignore_alive = all(s.ignore_alive for s in states)
    threshold: float = 500 * 1_000_000
    for st in states:
      if 0 < st.timeout_threshold < threshold:
        threshold = st.timeout_threshold
    self._bus_timeout_threshold = threshold

  def _add_message(self, name_or_addr: str | int, freq: float | None = None) -> None:
    if isinstance(name_or_addr, numbers.Number):
      msg = self.dbc.addr_to_msg.get(int(name_or_addr))
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
    assert msg is not None
    assert msg.address not in self.addresses

    self.addresses.add(msg.address)
    signal_names = list(msg.sigs.keys())
    signals_dict = {s: 0.0 for s in signal_names}
    dict.__setitem__(self.vl, msg.address, signals_dict)
    dict.__setitem__(self.vl, msg.name, signals_dict)
    vl_all_dict: dict[str, list[float]] = defaultdict(list)
    self.vl_all[msg.address] = vl_all_dict
    self.vl_all[msg.name] = vl_all_dict

    state = MessageState(
      address=msg.address,
      name=msg.name,
      size=msg.size,
      signals=list(msg.sigs.values()),
      ignore_alive=freq is not None and math.isnan(freq),
      ignore_checksum=self.dbc.checksum_state.ignore_checksum if self.dbc.checksum_state else False,
      ignore_counter=self.dbc.checksum_state.ignore_counter if self.dbc.checksum_state else False,
    )
    if freq is not None and freq > 0:
      state.frequency = freq
    else:
      # if frequency not specified, assume 1Hz until we learn it
      freq = 1
    state.timeout_threshold = (1_000_000_000 / freq) * 10
    state._bind(self, signals_dict, vl_all_dict)

    ts_dict = _TSDict(signal_names, state)
    self.ts_nanos[msg.address] = ts_dict
    self.ts_nanos[msg.name] = ts_dict

    self.message_states[msg.address] = state
    self._states.append(state)
    self._update_bus_timeout_cache()

  @property
  def bus_timeout(self) -> bool:
    return ((self._last_update_nanos - self.last_nonempty_nanos) > self._bus_timeout_threshold) and not self._all_ignore_alive

  @property
  def can_valid(self) -> bool:
    valid = True
    counters_valid = True
    last_update = self._last_update_nanos
    invalid_messages: list[int] | None = None
    for state in self._states:
      if state.counter_fail >= MAX_BAD_COUNTER:
        counters_valid = False
        state.rate_limited_log(last_update, f"counter invalid, {state.counter_fail=} {MAX_BAD_COUNTER=}")
      if not state.ignore_alive and (not state.timestamps or (last_update - state._last_ts) > state.timeout_threshold):
        valid = False
        if invalid_messages is None:
          invalid_messages = [state.address]
        else:
          invalid_messages.append(state.address)

    if invalid_messages and (self._last_invalid_log_nanos is None or
                             last_update - self._last_invalid_log_nanos >= 10_000_000_000):
      messages = ', '.join(f"{hex(addr)} {self.message_states[addr].name}" for addr in sorted(invalid_messages))
      carlog.warning(f"CANParser: bus {self.bus} not valid (timeout or missing): {messages}")
      self._last_invalid_log_nanos = last_update

    # TODO: probably only want to increment this once per update() call
    self.can_invalid_cnt = 0 if valid else min(self.can_invalid_cnt + 1, CAN_INVALID_CNT)
    return self.can_invalid_cnt < CAN_INVALID_CNT and counters_valid

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]

    dirty = self._dirty_states
    if dirty:
      for st in dirty:
        for av in st.all_vals:
          av.clear()
        st._dirty = False
      dirty.clear()

    updated_addrs: set[int] = set()
    bus = self.bus
    get_state = self.message_states.get
    for entry in strings:
      t = entry[0]
      frames = entry[1]
      bus_empty = True
      for address, dat, src in frames:
        if src != bus:
          continue
        bus_empty = False
        state = get_state(address)
        if state is None or len(dat) > 64:
          continue
        if state._parse_bound(t, dat):
          updated_addrs.add(address)
          if not state._dirty:
            state._dirty = True
            dirty.append(state)

      if not bus_empty:
        self.last_nonempty_nanos = t

      self._last_update_nanos = t

    return updated_addrs


class CANDefine:
  def __init__(self, dbc_name: str):
    dbc = DBC(dbc_name)

    dv = defaultdict(dict)
    for val in dbc.vals:
      sgname = val.name
      address = val.address
      msg = dbc.addr_to_msg.get(address)
      if msg is None:
        raise KeyError(address)
      msgname = msg.name
      parts = val.def_val.split()
      values = [int(v) for v in parts[::2]]
      defs = parts[1::2]
      dv[address][sgname] = dict(zip(values, defs, strict=True))
      dv[msgname][sgname] = dv[address][sgname]

    self.dv = dict(dv)
