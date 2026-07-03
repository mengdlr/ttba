import json
import math
import os
import socket
import threading
import time
import traceback
from enum import Enum
from ophyd import Device, Component, EpicsSignal, EpicsSignalRO, \
    EpicsMotor, PositionerBase, PVPositioner, PVPositionerPC, get_cl
from ophyd.device import Staged, required_for_connection
from ophyd.signal import AttributeSignal
from ophyd.status import Status, wait as status_wait
from ophyd.utils.epics_pvs import AlarmSeverity, \
   data_shape, data_type, raise_if_disconnected
from .common import AttrDict, fn_wait, masked_attr

def para_move(mposs):
    try:
        assert fn_wait([m.set(p).wait for m, p in mposs.items()])
    except KeyboardInterrupt:
        assert fn_wait([m.stop for m in mposs], abort = False)
        raise

class LoadComponent(Component):
    ping_suffix = None

    @classmethod
    def new_suffix(cls, ping_suffix):
        return type(cls.__name__, (cls,), {"ping_suffix": ping_suffix})

    def __init__(self, *args, **kwargs):
        if "ping_suffix" in kwargs:
            self.ping_suffix = kwargs.pop("ping_suffix")

    def ping(self, timeout = 1.0):
        return get_cl().get_pv((self.suffix or "") +
            (self.ping_suffix or "")).connect(timeout = timeout)

    def load(self, name):
        return self.cls(name = name, **self.kwargs) if self.suffix is None \
            else self.cls(self.suffix, name = name, **self.kwargs)

class TcpComponent(LoadComponent):
    def ping(self, timeout = 1.0):
        with socket.socket(socket.AF_INET) as sock:
            sock.settimeout(timeout)
            try:
                sock.connect((self.suffix, self.ping_suffix))
                return True
            except:
                return False

class DeviceLoader(object):
    def __init__(self, devs = None):
        self.bind(devs)

    def bind(self, devs):
        if devs is not None:
            self.cpts, self.devs = {}, {d: {} for d in devs}
            for d in self.devs:
                self.cpts.update([(d + "." + k, d[k]) for k in self.devs[d]])
        return self.cpts, list(self.devs.values())

    def ping(self, cpts, timeout = None):
        sts = fn_wait((lambda:
            (lambda cpt: cpt.ping(timeout))(self.cpts[cpt])
        ) for cpt in cpts)
        return [cpt for cpt, st in zip(cpt, sts) if st]

    def unload(self, cpts):
        for cpt in cpts:
            d, k = cpt.split(".", 1)
            self.devs[d][k].destroy()
            self.devs[d].pop(k)

    def load(self, cpts):
        for cpt in cpts:
            d, k = cpt.split(".", 1)
            self.devs[d][k] = self.cpts[cpt].load()
        for cpt in cpts:
            d, k = cpt.split(".", 1)
            self.devs[d][k].wait_for_connection()

    def auto_load(self):
        cpts0 = set(d + "." + k for d in self.devs for k in d)
        cpts1 = set(self.ping())
        diff = sorted(cpts1 - cpts0), sorted(cpts0 - cpts1)
        self.unload(diff[1])
        self.load(diff[0])
        return diff

class ThrottleMonitor(Device):
    monitor_period, _monitor_period = Component(AttributeSignal,
        attr = "_monitor_period", kind = "config"), 0.0

    def maybe_monitor(self, _timestamp, timestamp):
        if timestamp < _timestamp[0] + self._monitor_period:
            return False
        _timestamp[0] = timestamp
        return True

class SimpleDet(Device):
    value = Component(EpicsSignalRO, "")

class MonitorMotor(ThrottleMonitor):
    def monitor(self, dnotify):
        _timestamp = [0.0]
        def cb(*, value, timestamp, **kwargs):
            if value is not None and self.maybe_monitor(_timestamp, timestamp):
                dnotify("monitor/position", {
                    "data": {self.name: value},
                    "timestamps": {self.name: timestamp}
                })
        return self.subscribe(cb)

class MyEpicsMotor(MonitorMotor, EpicsMotor):
    motor_done_move = Component(EpicsSignalRO, ".DMOV",
        kind = "omitted", auto_monitor = True)
    jog_forward, jog_reverse = [Component(EpicsSignal, suffix,
        kind = "omitted", auto_monitor = True) for suffix in [".JOGF", ".JOGR"]]
    ref_forward, ref_reverse = [Component(EpicsSignal, suffix,
        kind = "omitted", lazy = True) for suffix in [":FREF", ":RREF"]]
    _home_directions = {
        "forward": "home_forward", "reverse": "home_reverse",
        "fwdlimit": "jog_forward", "revlimit": "jog_reverse",
        "fwdref": "ref_forward", "revref": "ref_reverse",
    }
    _homing_direction, _homing_directions = "", ("fwdlimit", "revlimit")

    def _move_changed_base(self, timestamp, done, **kwargs):
        was_moving, self._moving, started = self._moving, not done, False
        if not self._started_moving:
            started = self._started_moving = (not was_moving and self._moving)
        if started:
            self._run_subs(sub_type = self.SUB_START,
                timestamp = timestamp, value = done, **kwargs)
        elif was_moving and not self._moving:
            success = True
            if self.direction_of_travel.get():
                if self.high_limit_switch.get(use_monitor = False) \
                    and self._homing_direction != "fwdlimit":
                    success = False
            else:
                if self.low_limit_switch.get(use_monitor = False) \
                    and self._homing_direction != "revlimit":
                    success = False
            severity = self.readback.alarm_severity
            if severity != AlarmSeverity.NO_ALARM and \
                severity > self.tolerated_alarm:
                success = False
            self._homing_direction = ""
            self._done_moving(success = success,
                timestamp = timestamp, value = done)

    @required_for_connection
    @motor_done_move.sub_value
    def _move_changed(self, timestamp = None,
        value = None, sub_type = None, **kwargs):
        if not self._homing_direction and value is not None:
            self._move_changed_base(timestamp, bool(value))

    @jog_forward.sub_value
    def _jogf_changed(self, timestamp = None, value = None, **kwargs):
        if self._homing_direction == "fwdlimit" and value is not None:
            self._move_changed_base(timestamp, not value)

    @jog_reverse.sub_value
    def _jogr_changed(self, timestamp = None, value = None, **kwargs):
        if self._homing_direction == "revlimit" and value is not None:
            self._move_changed_base(timestamp, not value)

    @raise_if_disconnected
    def move(self, position, wait = True, **kwargs):
        self._started_moving, self._homing_direction = False, ""
        status = PositionerBase.move(self, position, **kwargs)
        self.setpoint.put(position, wait = False)
        try:
            if wait:
                status_wait(status)
        except KeyboardInterrupt:
            self.stop()
            raise
        return status

    @raise_if_disconnected
    def home(self, direction, wait = True, **kwargs):
        sig = getattr(self, self._home_directions[direction])
        self._started_moving, self._homing_direction = False, \
            direction if direction in self._homing_directions else ""
        position = (self.low_limit + self.high_limit) / 2
        status = PositionerBase.move(self, position, **kwargs)
        sig.put(1, wait = False)
        try:
            if wait:
                status_wait(status)
        except KeyboardInterrupt:
            self.stop()
            raise
        return status

class DrefEpicsMotor(MyEpicsMotor):
    ref_done = Component(EpicsSignalRO, ":DREF",
        kind = "omitted", auto_monitor = True)
    _homing_directions = ("fwdlimit", "revlimit", "fwdref", "revref")

    @ref_done.sub_value
    def _dref_changed(self, timestamp = None, value = None, **kwargs):
        if self._homing_direction in ["fwdref", "revref"] and value is not None:
            self._move_changed_base(timestamp, bool(value))

class EpicsMotorRO(MyEpicsMotor):
    setpoint = Component(EpicsSignalRO, ".VAL", auto_monitor = True)
    offset, offset_dir, velocity, acceleration, motor_egu, motor_eres = \
        [Component(EpicsSignalRO, suffix, kind = "config", auto_monitor = True)
            for suffix in [".OFF", ".DIR", ".VELO", ".ACCL", ".EGU", ".ERES"]]
    offset_freeze_switch, set_use_switch, \
        high_limit_travel, low_limit_travel, direction_of_travel = \
        [Component(EpicsSignalRO, suffix, kind = "omitted", auto_monitor = True)
            for suffix in [".FOFF", ".SET", ".HLM", ".LLM", ".TDIR"]]
    motor_stop, home_forward, home_reverse = \
        [Component(EpicsSignalRO, suffix, kind = "omitted")
            for suffix in [".STOP", ".HOMF", ".HOMR"]]
    stop = move = set_current_position = home = set_lim = masked_attr

class ErrorPositioner(PVPositioner):
    error, error_value = None, 1

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        assert self.error is not None
        self._event, self._error = threading.Event(), True
        self._event.set()

    def move(self, position, wait = True, timeout = None, moved_cb = None):
        self.stop_signal.wait_for_connection()
        self._event.clear()
        self._error = True
        try:
            status = PositionerBase.move\
                (self, position, timeout = timeout, moved_cb = moved_cb)
            self._setup_move(position)
            self._error = self.error.get() == self.error_value
        finally:
            self._event.set()
        try:
            if wait:
                status_wait(status)
        except KeyboardInterrupt:
            self.stop()
            raise
        return status

    def _done_moving(self, success = True,
        timestamp = None, value = None, **kwargs):
        if not self._event.wait(timeout = 1.0) or self._error:
            success = False
        if success:
            self._run_subs(sub_type = self.SUB_DONE,
                timestamp = timestamp, value = value)
        self._run_subs(sub_type = self._SUB_REQ_DONE,
            success = success, timestamp = timestamp)
        self._reset_sub(self._SUB_REQ_DONE)

class QueueMotor(MonitorMotor, ErrorPositioner):
    setpoint = Component(EpicsSignal, "val")
    readback = Component(EpicsSignalRO, "rbv",
        kind = "hinted", auto_monitor = True)
    done = stop_signal = Component(EpicsSignal, "dmov",
        kind = "omitted", auto_monitor = True)
    error = Component(EpicsSignal, "err", kind = "omitted")
    done_value = stop_value = error_value = 1

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.readback.name = self.name

class MonoEnergy(PVPositionerPC):
    setpoint = Component(EpicsSignal, "EAO")
    readback = Component(EpicsSignalRO, "ERdbkAO",
        kind = "hinted", auto_monitor = True)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.readback.name = self.name

class HREnergy(MonoEnergy):
    auto = Component(EpicsSignal, "ModeBO", kind = "omitted")

    def __init__(self, prefix = "", *, name, resetter,
        delta = (1.0, 1e-5), settle_time = None, timeout = None, **kwargs):
        super().__init__(prefix = prefix, name = name,
            settle_time = settle_time, timeout = timeout, **kwargs)
        self.resetter, self.delta = resetter, delta

    def reset(self):
        self.resetter.set(self.resetter.position + self.delta[0]).wait()
        self.setpoint.put(self.position + self.delta[1])
        time.sleep(self.settle_time)
        self.auto.set(1).wait()

    def stage(self):
        super().stage()
        self.reset()

class SerialEnergy(PositionerBase):
    egu, _stopping = "", False

    def __init__(self, *args, motors, **kwargs):
        super().__init__(*args, **kwargs)
        self._motors = motors
        self._name_map = AttrDict\
            ((m.vname().split(".", 1)[-1], m) for m in motors)

    def read(self, dot = False):
        return dict([(self.vname(dot),
            {"value": self.position, "timestamp": time.time()})])

    def describe(self, dot = False):
        return dict([(self.vname(dot), {
            'source': "ENERGY:%s" % type(self).__name__,
            'dtype': data_type(self.position),
            'shape': data_shape(self.position),
        })])

    def read_configuration(self, dot = False, fast = False):
        return {}

    def describe_configuration(self, dot = False):
        return {}

    def stop(self, *, success = False):
        self._stopping = True
        assert fn_wait([
            (lambda m: lambda: m.stop(success = success))(m)
            for m in self._motors
        ], abort = False)

    def _para_move(self, pos, motors):
        def waiter(m):
            m = self._name_map.get(m, m)
            assert hasattr(m, "move"), m
            return lambda: m.move(pos[m])
        assert fn_wait([waiter(m) for m in motors])
        if self._stopping:
            raise StopIteration()

    def _move(self, value):
        pass

    def _move_base(self, value):
        success = True
        try:
            self._move(value)
        except Exception as e:
            if not isinstance(e, StopIteration):
                # With `raise', the .wait() traceback would get mixed up here.
                traceback.print_exc()
                success = False
        finally:
            self._moving = False
            self._set_position(value)
            self._done_moving(success = success,
                timestamp = time.time(), value = value)

    def move(self, value, *, wait = True, timeout = None, moved_cb = None):
        status = super().move(value, timeout = timeout, moved_cb = moved_cb)
        self._run_subs(sub_type = self.SUB_START, timestamp = time.time())
        self._moving, self._stopping = True, False
        threading.Thread(daemon = True,
            target = self._move_base, args = (value,)).start()
        try:
            if wait:
                status_wait(status)
        except KeyboardInterrupt:
            self.stop()
            raise
        return status

class LinearEnergy(SerialEnergy):
    _energy_unit, _energy_tol = 1e3, 1e-2

    def __init__(self, *args, energy = None, store = "", **kwargs):
        super().__init__(*args, **kwargs)
        self._energy, self._mode, self._calib_map = energy, None, {}
        self._store = store and os.path.expanduser(store)
        if self._store:
            try:
                self._load()
            except:
                self._save()

    def _save(self, store = ""):
        store = os.path.expanduser(store) if store else self._store
        open(store, "w").write(json.dumps({
            "calib_map": self._calib_map,
            "motors": [m.vname() for m in self._motors],
            "mode": self._mode,
        }, sort_keys = True, indent = 1) + "\n")

    def _load(self, store = ""):
        store = os.path.expanduser(store) if store else self._store
        data = json.load(open(store))
        assert data["motors"] == [m.vname() for m in self._motors]
        self._calib_map, self._mode = data["calib_map"], data["mode"]

    def _find(self, emap, value, approx):
        for i, (v, pos) in enumerate(emap):
            if value <= v:
                break
        else:
            i = len(emap)
        if not approx:
            return i
        if i and abs(value - emap[i - 1][0]) <= self._energy_tol:
            return i - 1, True
        if i < len(emap) and abs(value - emap[i][0]) <= self._energy_tol:
            return i, True
        return i, False

    def calibrate(self, value = None, mode = None):
        empty = value is None and mode is not None
        if value is None:
            value = self._energy and self._energy.position * self._energy_unit
        if mode is None:
            mode = self._mode
        assert mode is not None and (value is not None or empty)
        self._mode, emap = mode, self._calib_map.setdefault(mode, [])
        if empty:
            self._save()
            return
        i, close = self._find(emap, value, True)
        pos = [value / self._energy_unit if m == self._energy
            else m.position for m in self._motors]
        if close:
            emap[i] = [value, pos]
        else:
            emap.insert(i, [value, pos])
        self._set_position(value)
        self._save()

    def uncalibrate(self, value = None, mode = None):
        if value is None:
            self._calib_map.pop(mode)
            if mode == self._mode:
                self._mode = None
        else:
            emap = self._calib_map[self._mode if mode is None else mode]
            i, close = self._find(emap, value, True)
            assert close
            emap.pop(i)
        self._save()

    def _pos(self, value):
        emap = self._calib_map[self._mode]
        n = len(emap)
        if not n:
            return {m: m.position for m in self._motors}
        elif n == 1:
            return {m: p for m, p in zip(self._motors, emap[0][1])}
        i = max(0, min(n - 2, self._find(emap, value, False) - 1))
        x = (emap[i + 1][0] - value) / (emap[i + 1][0] - emap[i][0])
        return {m: x * p0 + (1.0 - x) * p1 for m, p0, p1 in zip
            (self._motors, emap[i][1], emap[i + 1][1])}

    def _move(self, value):
        pos = self._pos(value)
        self._para_move(pos, list(pos))

class AttrStore(object):
    def __init__(self, store, attrs):
        self.store, self.attrs = os.path.expanduser(store), attrs
        if self.store:
            try:
                self.load()
            except:
                self.save()

    def load(self):
        store = json.load(open(self.store))
        store = [(k, store[k.vname()]) for k in self.attrs]
        assert fn_wait([k.set(v).wait for k, v in store])

    def save(self):
        open(self.store, "w").write(json.dumps(
            {k.vname(): k.get() for k in self.attrs},
            sort_keys = True, indent = 1
        ) + "\n")

class CounterBase(Device):
    _acquire_time = 0.0
    acquire_start = acquire_stop = lambda self: None
    acquire_time = \
        Component(AttributeSignal, attr = "_acquire_time", kind = "config")

    def __init__(self, prefix = "", *, name, **kwargs):
        super().__init__(prefix = prefix, name = name, **kwargs)

    def trigger(self):
        self.acquire_start()
        status = Status(self)
        def stop():
            try:
                self.acquire_stop()
            except Exception as exc:
                status.set_exception(exc)
                raise
            status.set_finished()
        threading.Timer(self._acquire_time, stop).start()
        return status

class CounterSoft(CounterBase):
    def acquire_start(self):
        self.clear.put("1")
        self.starter.put("1")

    def acquire_stop(self):
        self.stopper.put("1")

class CounterHard(CounterSoft):
    busy, settle_time, status = None, 0.01, None
    is_busy = lambda self, val: val

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.busy = getattr(self, self.busy)

    def acquire_cb(self, *, value, old_value, **kwargs):
        if self.status is None:
            return
        value, old_value = self.is_busy(value), self.is_busy(old_value)
        if old_value and not value:
            status, self.status = self.status, None
            if status:
                status.set_finished()

    def stage(self):
        if hasattr(self, "timer_enable"):
            self.timer_enable.put("1")
        self.busy.subscribe(self.acquire_cb)
        super().stage()

    def unstage(self):
        super().unstage()
        self.busy.clear_sub(self.acquire_cb)
        self.acquire_stop()

    def trigger(self):
        assert self._staged == Staged.yes
        self.timer_set()
        self.status = status = Status(self, settle_time = self.settle_time)
        self.acquire_start()
        return status

class CounterNct(CounterHard):
    count0, count1, count2, count3, count4, count5, count6, count7 = \
        [Component(EpicsSignal, "Count%02d" % i) for i in range(8)]
    clear = Component(EpicsSignal, "ClearCounter", kind = "omitted")
    starter = Component(EpicsSignal, "Start", kind = "omitted")
    stopper = Component(EpicsSignal, "Stop", kind = "omitted")
    timer_enable = Component(EpicsSignal, "EnableTimerStop", kind = "omitted")
    timer = Component(EpicsSignal, "PreSetTimerUs", kind = "omitted")
    mod = Component(EpicsSignal, "Mod", kind = "omitted")
    timer_set = lambda self: self.timer.put(round(1e6 * self._acquire_time))
    busy, settle_time = "mod", 0.16

class Counter974(CounterHard):
    preset, ratio = (0, 0, 0), masked_attr
    acquire_time = Component(AttributeSignal,
        attr = "_acquire_time", kind = "config", rtolerance = 0.01)
    count1, count2, count3, count4 = \
        [Component(EpicsSignal, "showCount%d" % i) for i in range(1, 5)]
    clear = Component(EpicsSignal, "clearCounters", kind = "omitted")
    starter = Component(EpicsSignal, "start", kind = "omitted")
    stopper = Component(EpicsSignal, "stop", kind = "omitted")
    timer = Component(EpicsSignal, "setCountPreset", kind = "omitted")
    timer_set = lambda self: self.timer.put("%d,%d" % self.preset[:2])
    is_busy = lambda self, val: isinstance(val, int) and val < self.preset[2]
    busy = "count1"

    @property
    def _acquire_time(self):
        return 0.1 * self.preset[2]

    @_acquire_time.setter
    def _acquire_time(self, x):
        if x < 0.099:
            preset = 0, 0, 0
        else:
            y = 10.1 * x
            n = math.floor(math.log(y, 10))
            m = round(y / (10 ** n))
            preset = m, n, m * (10 ** n)
        assert abs(x - 0.1 * preset[2]) <= 0.0099 * x, \
            "Counter974's `acquire_time' must be m*10^n times 0.1"
        self.preset = preset

class SR570(Device):
    blank, bias_enable, gain_mode, gain_uncal, offset_enable, offset_uncal = \
        [Component(EpicsSignal, pv, kind = "config") for pv in [
            "Out:Blank-Sel", "Bias-Sel", "Gain-Sel",
            "Gain:Cal-Sel", "Offset-Sel", "Offset:Cal-Sel"
        ]]
    bias, gain_fine, offset_fine, filter_mode, filter_low, filter_high = \
        [Component(EpicsSignal, pv, kind = "normal") for pv in [
            "Bias-SP", "Gain:Fine-SP", "Offset:Fine-SP",
            "Filter-Sel", "Filter:Low-Sel", "Filter:High-Sel"
        ]]
    gain_invert, gain_decade, gain_val, \
    offset_sign, offset_decade, offset_val = \
        [Component(EpicsSignal, pv, kind = "omitted") for pv in [
            "Out:Invert-Sel", "Gain:Decade-SP", "Gain:Val-SP",
            "Offset:Sign-Sel", "Offset:Decade-SP", "Offset:Val-SP"
        ]]
    gain, offset = \
        [Component(AttributeSignal, attr = attr, kind = "normal",
            rtolerance = 0.01) for attr in ["_gain", "_offset"]]
    _gain_raw, _offset_raw = 1, 1

    @property
    def _gain(self):
        return self._gain_raw

    @_gain.setter
    def _gain(self, x):
        y, sign = 1.01 * abs(x), -1 if x < 0 else 1
        decade = math.floor(math.log(y, 10))
        val = round(y / (10 ** decade))
        raw = val * (10 ** decade) * sign
        assert 0 <= decade <= 8 and val in [1, 2, 5] \
            and abs(x - raw) <= 0.0099 * abs(x), \
            "SR570's `gain' must be (+|-)(1|2|5)*10^(0..8) pA/V"
        self.gain_invert.put(1 if sign < 0 else 0)
        self.gain_decade.put(decade)
        self.gain_val.put([1, 2, 5].index(val))
        self._gain_raw = raw

    @property
    def _offset(self):
        return self._offset_raw

    @_offset.setter
    def _offset(self, x):
        y, sign = 1.01 * abs(x), -1 if x < 0 else 1
        decade = math.floor(math.log(y, 10))
        val = round(y / (10 ** decade))
        raw = val * (10 ** decade) * sign
        assert 0 <= decade <= 9 and val in [1, 2, 5] \
            and abs(x - raw) <= 0.0099 * abs(x), \
            "SR570's `offset' must be (+|-)(1|2|5)*10^(0..9) pA"
        self.offset_sign.put(0 if sign < 0 else 1)
        self.offset_decade.put(decade)
        self.offset_val.put([1, 2, 5].index(val))
        self._offset_raw = raw

