"""執行器登記表：行為樹 YAML 的 type 名稱 → Task 類別。新增執行器時加在這裡。"""
from .avoid import Dodge
from .base import Status, Task, params_of
from .basic import Cruise, CruiseDistance, Dive, Hold, TurnTo
from .drum import ApproachTarget, CenterOver, FindDrum, LineUp, SweepMat
from .flare import ApproachFlare, GoToPoint, ScanFor, Search
from .gate import AlignTo, ApproachGate, CenterGate, FindGate

TASKS = {cls.__name__: cls for cls in (Hold, Dive, TurnTo, Cruise, FindGate, AlignTo, CenterGate, ApproachGate,
                                       FindDrum, LineUp, ApproachTarget, CenterOver, SweepMat, ScanFor, Search, ApproachFlare,
                                       GoToPoint, CruiseDistance, Dodge)}

__all__ = ['TASKS', 'Status', 'Task', 'params_of']
