# -*- coding: utf-8 -*-
"""
Hardware module for the Multifields Technologies MC.NewtonLT.06 stick-slip positioner controller
(cryogenic Linear25-x/z stages with resistive position encoders).

Protocol (from the vendor manual, verified on the Zapdos controller 2026-11-27):
  - USB virtual COM port (FTDI, 115200 8N1, no flow control) or raw TCP (default
    192.168.1.199:5000). Only one of the two is active; select it on the touch screen.
  - Commands are bracketed, case-sensitive, fixed-width ASCII strings without terminator,
    e.g. "[ch1:1]", "[volt:+030V]", "[freq:02000Hz]", "[+:000100]", "[stop]".
  - Set commands are not acknowledged; queries reply with a bracketed string, e.g.
    "[v?]" -> "[+1.354905v]", "[check:pos?]" -> "[pos:0.000725]\r\n", "[read:pulse?]" -> "[000000]".
  - The six outputs are relay-multiplexed: only ONE channel can be connected at a time.
    Drive parameters must be re-sent after every channel switch.
  - Timing: >=5 ms between commands, >=30 ms after a step command, >=100 ms after a channel
    switch before reading the sensor.
  - Positions from "[check:pos?]" and targets of "[movetarget:x]" use the Range/Origin calibration
    stored in the controller (touch screen), in mm.

Example config for copy-paste:

    newton_lt:
        module.Class: 'motor.multifields_newton_lt.MultifieldsNewtonLT'
        options:
            visa_address: 'ASRL5::INSTR'     # or 'TCPIP0::192.168.1.199::5000::SOCKET'
            max_voltage: 60                  # hard software limit in V (30 V RT, ~150 V at 4 K)
            frequency_range: [1, 2000]       # Hz
            drive_mode: 'step'               # 'step' or 'slide'
            target_tolerance: 1e-6           # m, closed-loop move_to is done within this distance
            stall_timeout: 2                 # s without position change ends a move_to
            axes:
                x:
                    channel: 1
                    voltage: 30              # V, start value
                    frequency: 2000          # Hz, start value
                    capacitance: 10          # nF, controller setting
                    position_range: [-5.0e-3, 5.92e-3]   # m, from Range 10.92 mm / Origin 5 mm
                y:
                    channel: 2
                z:
                    channel: 3

This file is part of qudi.

Qudi is free software: you can redistribute it and/or modify it under the terms of
the GNU Lesser General Public License as published by the Free Software Foundation,
either version 3 of the License, or (at your option) any later version.

Qudi is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
See the GNU Lesser General Public License for more details.

You should have received a copy of the GNU Lesser General Public License along with qudi.
If not, see <https://www.gnu.org/licenses/>.
"""

import re
import time
from typing import Dict, Optional, Tuple

import pyvisa

from qudi.core.configoption import ConfigOption
from qudi.util.mutex import RecursiveMutex
from qudi.interface.stick_slip_positioner_interface import StickSlipPositionerInterface
from qudi.interface.stick_slip_positioner_interface import PositionerAxisConstraints


class MultifieldsNewtonLT(StickSlipPositionerInterface):
    """Multifields MC.NewtonLT.06 controller. See module docstring for the config."""

    _visa_address = ConfigOption(name='visa_address', default='ASRL5::INSTR', missing='warn')
    _axes_config = ConfigOption(name='axes', missing='error')
    _max_voltage = ConfigOption(name='max_voltage', default=60.0, missing='warn')
    _frequency_range = ConfigOption(name='frequency_range', default=(1, 2000), missing='nothing')
    _drive_mode = ConfigOption(name='drive_mode', default='step', missing='nothing')
    _target_tolerance = ConfigOption(name='target_tolerance', default=1e-6, missing='nothing')
    _stall_timeout = ConfigOption(name='stall_timeout', default=2.0, missing='nothing')
    _io_timeout = ConfigOption(name='io_timeout', default=1.0, missing='nothing')

    _MAX_STEPS = 999999
    _CONTROLLER_MAX_VOLTAGE = 200
    _WAIT_DEFAULT = 0.005   # s between commands
    _WAIT_STEP = 0.03       # s after a step/move command
    _WAIT_SWITCH = 0.1      # s after a channel switch before reading

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._lock = RecursiveMutex()
        self._rm = None
        self._inst = None
        self._ready_time = 0.
        self._open_channel = None
        self._axes = dict()          # name -> dict(channel, capacitance)
        self._drive = dict()         # name -> [voltage, frequency]
        self._constraints = dict()
        self._motion = dict()        # name -> None | 'steps' | 'continuous' | 'target'
        self._target = dict()        # name -> dict(target, last_pos, last_change)

    # ---------------------------------------------------------------- activation
    def on_activate(self):
        if self._drive_mode not in ('step', 'slide'):
            raise ValueError(f'drive_mode must be "step" or "slide", not "{self._drive_mode}"')
        max_v = float(self._max_voltage)
        if not 0 < max_v <= self._CONTROLLER_MAX_VOLTAGE:
            raise ValueError(f'max_voltage must be in (0, {self._CONTROLLER_MAX_VOLTAGE}] V')
        f_min, f_max = (float(f) for f in self._frequency_range)

        channels = set()
        for name, cfg in self._axes_config.items():
            cfg = dict() if cfg is None else dict(cfg)
            channel = int(cfg['channel'])
            if not 1 <= channel <= 6 or channel in channels:
                raise ValueError(f'Axis "{name}": channel must be unique and in 1..6')
            channels.add(channel)
            self._axes[name] = {'channel': channel,
                                'capacitance': int(round(cfg.get('capacitance', 10)))}
            voltage = min(max(float(cfg.get('voltage', 30)), 0.), max_v)
            frequency = min(max(float(cfg.get('frequency', 2000)), f_min), f_max)
            self._drive[name] = [voltage, frequency]
            pos_range = tuple(float(p) for p in cfg.get('position_range', (-5.0e-3, 5.92e-3)))
            self._constraints[name] = PositionerAxisConstraints(
                name=name,
                unit='m',
                position_range=pos_range,
                voltage_range=(0., max_v),
                frequency_range=(f_min, f_max),
                max_steps=self._MAX_STEPS,
            )
            self._motion[name] = None

        self._rm = pyvisa.ResourceManager()
        kwargs = dict(write_termination='', read_termination=']',
                      timeout=int(1000 * self._io_timeout))
        if self._visa_address.upper().startswith('ASRL'):
            kwargs.update(baud_rate=115200,
                          data_bits=8,
                          parity=pyvisa.constants.Parity.none,
                          stop_bits=pyvisa.constants.StopBits.one,
                          flow_control=pyvisa.constants.VI_ASRL_FLOW_NONE)
        self._inst = self._rm.open_resource(self._visa_address, **kwargs)
        self._ready_time = 0.
        self._open_channel = None
        idn = self._query('[*IDN?]')
        if 'Newton' not in idn:
            self.log.warning(f'Unexpected identification from controller: "{idn}"')
        else:
            self.log.info(f'Connected to {idn} at {self._visa_address}')

    def on_deactivate(self):
        try:
            self.stop()
            self._close_channel()
        except Exception:
            self.log.exception('Error while stopping / disconnecting the positioner')
        finally:
            try:
                self._inst.close()
            finally:
                self._rm.close()
                self._inst = None
                self._rm = None

    # ---------------------------------------------------------------- low level I/O
    def _wait_ready(self):
        delay = self._ready_time - time.perf_counter()
        if delay > 0:
            time.sleep(delay)

    def _write(self, cmd: str, wait: float = _WAIT_DEFAULT) -> None:
        with self._lock:
            self._wait_ready()
            self._inst.write_raw(cmd.encode('ascii'))
            self._ready_time = time.perf_counter() + max(wait, self._WAIT_DEFAULT)

    def _query(self, cmd: str) -> str:
        """Send a query and return the reply content without brackets/whitespace."""
        with self._lock:
            self._wait_ready()
            self._inst.flush(pyvisa.constants.VI_READ_BUF_DISCARD)
            self._inst.write_raw(cmd.encode('ascii'))
            reply = self._inst.read()   # reads up to and including ']' (stripped)
            self._ready_time = time.perf_counter() + self._WAIT_DEFAULT
            return reply.strip().lstrip('[').strip()

    def _close_channel(self) -> None:
        with self._lock:
            if self._open_channel is not None:
                self._write(f'[ch{self._open_channel}:0]')
                self._open_channel = None

    def _select_axis(self, axis: str) -> None:
        """Connect the channel of `axis` and (re-)send its drive parameters."""
        with self._lock:
            if axis not in self._axes:
                raise KeyError(f'Unknown axis "{axis}". Available: {list(self._axes)}')
            channel = self._axes[axis]['channel']
            if self._open_channel == channel:
                return
            moving = [ax for ax, m in self._motion.items() if m is not None]
            if moving:
                raise RuntimeError(f'Cannot switch to axis "{axis}" while axis "{moving[0]}" '
                                   f'is moving. Stop it first.')
            self._close_channel()
            self._write(f'[ch{channel}:1]', wait=self._WAIT_SWITCH)
            self._open_channel = channel
            self._write('[-step-]' if self._drive_mode == 'step' else '[-slid-]')
            self._write(f'[cap:{self._axes[axis]["capacitance"]:03d}nF]')
            self._send_drive_parameters(axis)
            # the sensor ADC needs a full sample period after the switch
            self._ready_time = max(self._ready_time, time.perf_counter() + self._WAIT_SWITCH)

    def _send_drive_parameters(self, axis: str) -> None:
        voltage, frequency = self._drive[axis]
        self._write(f'[freq:{int(round(frequency)):05d}Hz]')
        self._write(f'[volt:+{int(round(voltage)):03d}V]')

    def _read_position(self, axis: str) -> float:
        self._select_axis(axis)
        reply = self._query('[check:pos?]')
        match = re.search(r'pos:\s*([-+]?\d+(?:\.\d*)?)', reply)
        if match is None:
            raise RuntimeError(f'Could not parse position reply "{reply}"')
        return float(match.group(1)) * 1e-3   # mm -> m

    # ---------------------------------------------------------------- interface
    @property
    def constraints(self) -> Dict[str, PositionerAxisConstraints]:
        return self._constraints.copy()

    @property
    def active_axis(self) -> Optional[str]:
        for name, cfg in self._axes.items():
            if cfg['channel'] == self._open_channel:
                return name
        return None

    def get_position(self, axis: str) -> float:
        with self._lock:
            return self._read_position(axis)

    def get_sensor_voltage(self, axis: str) -> float:
        """Raw resistive-encoder voltage (0..2.5 V). Not part of the interface."""
        with self._lock:
            self._select_axis(axis)
            reply = self._query('[v?]')
            return float(reply.rstrip('vV '))

    def get_drive_parameters(self, axis: str) -> Tuple[float, float]:
        return tuple(self._drive[axis])

    def set_drive_parameters(self, axis: str, voltage: Optional[float] = None,
                             frequency: Optional[float] = None) -> Tuple[float, float]:
        with self._lock:
            constr = self._constraints[axis]
            if voltage is not None:
                v_min, v_max = constr.voltage_range
                if not v_min <= voltage <= v_max:
                    self.log.warning(f'Voltage {voltage} V for axis "{axis}" out of range '
                                     f'[{v_min}, {v_max}] V. Clipping.')
                self._drive[axis][0] = float(round(min(max(voltage, v_min), v_max)))
            if frequency is not None:
                f_min, f_max = constr.frequency_range
                if not f_min <= frequency <= f_max:
                    self.log.warning(f'Frequency {frequency} Hz for axis "{axis}" out of range '
                                     f'[{f_min}, {f_max}] Hz. Clipping.')
                self._drive[axis][1] = float(round(min(max(frequency, f_min), f_max)))
            if self._open_channel == self._axes[axis]['channel']:
                self._send_drive_parameters(axis)
            return tuple(self._drive[axis])

    def move_steps(self, axis: str, steps: int) -> None:
        steps = int(steps)
        if steps == 0:
            return
        if abs(steps) > self._MAX_STEPS:
            raise ValueError(f'At most {self._MAX_STEPS} steps per command')
        with self._lock:
            self._select_axis(axis)
            sign = '+' if steps > 0 else '-'
            self._write(f'[{sign}:{abs(steps):06d}]', wait=self._WAIT_STEP)
            self._motion[axis] = 'steps'

    def move_continuous(self, axis: str, direction: int) -> None:
        if direction == 0:
            return
        with self._lock:
            self._select_axis(axis)
            self._write('[+:000000]' if direction > 0 else '[-:000000]', wait=self._WAIT_STEP)
            self._motion[axis] = 'continuous'

    def move_to(self, axis: str, position: float) -> None:
        p_min, p_max = self._constraints[axis].position_range
        if not p_min <= position <= p_max:
            raise ValueError(f'Target {position} m for axis "{axis}" outside '
                             f'[{p_min}, {p_max}] m')
        with self._lock:
            self._select_axis(axis)
            start = self._read_position(axis)
            self._write(f'[movetarget:{position * 1e3:.6f}]', wait=self._WAIT_STEP)
            self._motion[axis] = 'target'
            self._target[axis] = {'target': position,
                                  'last_pos': start,
                                  'last_change': time.perf_counter()}

    def stop(self) -> None:
        with self._lock:
            self._write('[stop]', wait=self._WAIT_STEP)
            for axis in self._motion:
                self._motion[axis] = None

    def is_moving(self, axis: str) -> bool:
        with self._lock:
            motion = self._motion.get(axis)
            if motion is None:
                return False
            if motion == 'continuous':
                return True
            if motion == 'steps':
                reply = self._query('[read:pulse?]')
                try:
                    remaining = int(reply)
                except ValueError:
                    self.log.warning(f'Could not parse pulse reply "{reply}"')
                    return True
                if remaining <= 0:
                    self._motion[axis] = None
                return remaining > 0
            # closed-loop move_to: done when at target or position stalls
            info = self._target[axis]
            pos = self._read_position(axis)
            now = time.perf_counter()
            if abs(pos - info['target']) <= self._target_tolerance:
                self._motion[axis] = None
                return False
            if abs(pos - info['last_pos']) > self._target_tolerance / 2:
                info['last_pos'] = pos
                info['last_change'] = now
            elif now - info['last_change'] > self._stall_timeout:
                self.log.warning(f'Axis "{axis}" stopped {abs(pos - info["target"]) * 1e6:.1f} '
                                 f'um away from the target. Stopping.')
                self.stop()
                return False
            return True
