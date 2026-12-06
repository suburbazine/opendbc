from dataclasses import dataclass as _dataclass, field, is_dataclass
from enum import Enum, StrEnum as _StrEnum, auto
from inspect import get_annotations
from typing import dataclass_transform, get_origin

import os
import capnp
from opendbc.car.common.basedir import BASEDIR

capnp.remove_import_hook()
car = capnp.load(os.path.join(BASEDIR, "car.capnp"), imports=[BASEDIR])

CarState = car.CarState
RadarData = car.RadarData
CarControl = car.CarControl
CarParams = car.CarParams

CarStateT = capnp.lib.capnp._StructModule
RadarDataT = capnp.lib.capnp._StructModule
CarControlT = capnp.lib.capnp._StructModule
CarParamsT = capnp.lib.capnp._StructModule

# sunnypilot structs

AUTO_OBJ = object()


def auto_field():
  return AUTO_OBJ


_IMMUTABLE_AUTO_TYPES = (int, float, str, bytes, tuple, bool)


@dataclass_transform()
def auto_dataclass(cls=None, /, **kwargs):
  cls_annotations = get_annotations(cls)
  for name, typ in cls_annotations.items():
    current_value = getattr(cls, name)
    if current_value is AUTO_OBJ:
      origin_typ = get_origin(typ) or typ
      if isinstance(origin_typ, str):
        raise TypeError(f"Forward references are not supported for auto_field: '{origin_typ}'. Use a default_factory with lambda instead.")
      elif origin_typ in _IMMUTABLE_AUTO_TYPES:
        setattr(cls, name, field(default=origin_typ()))
      elif origin_typ is list or is_dataclass(origin_typ):
        setattr(cls, name, field(default_factory=origin_typ))
      elif issubclass(origin_typ, Enum):  # first enum is the default
        setattr(cls, name, field(default=next(iter(origin_typ))))
      else:
        raise TypeError(f"Unsupported type for auto_field: {origin_typ}")

  kwargs.setdefault('slots', True)
  return _dataclass(cls, **kwargs)


class StrEnum(_StrEnum):
  @staticmethod
  def _generate_next_value_(name, start, count, last_values):
    # auto() defaults to name.lower()
    return name


@auto_dataclass
class CarParamsSP:
  @auto_dataclass
  class NeuralNetworkLateralControl:
    @auto_dataclass
    class Model:
      path: str = auto_field()
      name: str = auto_field()

    model: 'CarParamsSP.NeuralNetworkLateralControl.Model' = field(default_factory=Model)
    fuzzyFingerprint: bool = auto_field()

  flags: int = auto_field()        # flags for car specific quirks
  safetyParam: int = auto_field()  # flags for custom safety flags
  pcmCruiseSpeed: bool = auto_field()
  intelligentCruiseButtonManagementAvailable: bool = auto_field()
  enableGasInterceptor: bool = auto_field()

  neuralNetworkLateralControl: 'CarParamsSP.NeuralNetworkLateralControl' = field(default_factory=NeuralNetworkLateralControl)


@auto_dataclass
class ModularAssistiveDrivingSystem:
  class ModularAssistiveDrivingSystemState(StrEnum):
    disabled = auto()
    paused = auto()
    enabled = auto()
    softDisabling = auto()
    overriding = auto()

  state: 'ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState' = ModularAssistiveDrivingSystemState.disabled
  enabled: bool = auto_field()
  active: bool = auto_field()
  available: bool = auto_field()


@auto_dataclass
class IntelligentCruiseButtonManagement:
  class IntelligentCruiseButtonManagementState(StrEnum):
    inactive = auto()
    preActive = auto()
    increasing = auto()
    decreasing = auto()
    holding = auto()

  class SendButtonState(StrEnum):
    none = auto()
    increase = auto()
    decrease = auto()

  state: 'IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState' = IntelligentCruiseButtonManagementState.inactive
  sendButton: 'IntelligentCruiseButtonManagement.SendButtonState' = SendButtonState.none
  vTarget: float = auto_field()


@auto_dataclass
class LeadData:
  dRel: float = auto_field()
  yRel: float = auto_field()
  vRel: float = auto_field()
  aRel: float = auto_field()
  vLead: float = auto_field()
  dPath: float = auto_field()
  vLat: float = auto_field()
  vLeadK: float = auto_field()
  aLeadK: float = auto_field()
  fcw: bool = auto_field()
  status: bool = auto_field()
  aLeadTau: float = auto_field()
  modelProb: float = auto_field()
  radar: bool = auto_field()
  radarTrackId: int = auto_field()

  aLeadDEPRECATED: float = auto_field()


@auto_dataclass
class CarControlSP:
  class ParamType(StrEnum):
    string = auto()
    bool = auto()
    int = auto()
    float = auto()
    time = auto()
    json = auto()
    bytes = auto()

  @auto_dataclass
  class Param:
    key: str = auto_field()
    value: bytes = auto_field()
    type: 'CarControlSP.ParamType' = field(default_factory=lambda: CarControlSP.ParamType.string)

  mads: 'ModularAssistiveDrivingSystem' = field(default_factory=ModularAssistiveDrivingSystem)
  params: list['CarControlSP.Param'] = auto_field()
  leadOne: 'LeadData' = field(default_factory=LeadData)
  leadTwo: 'LeadData' = field(default_factory=LeadData)
  intelligentCruiseButtonManagement: 'IntelligentCruiseButtonManagement' = field(default_factory=IntelligentCruiseButtonManagement)


@auto_dataclass
class CarStateSP:
  speedLimit: float = auto_field()
