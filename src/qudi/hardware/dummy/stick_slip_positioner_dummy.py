# -*- coding: utf-8 -*-
"""
Dummy stick-slip positioner for testing logic and GUI without hardware.
Simulates relay-multiplexed axes (one active axis at a time) like the Multifields Newton LT.

Example config for copy-paste:

    positioner_dummy:
        module.Class: 'dummy.stick_slip_positioner_dummy.StickSlipPositionerDummy'
        options:
            axes: ['x', 'y', 'z']
            position_range: [-5.0e-3, 5.92e-3]   # m
            max_voltage: 60
            step_size_at_30V: 50e-9              # m per step at 30 V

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

import time
from typing import Dict, Optional, Tuple

import numpy as np

from qudi.core.configoption import ConfigOption
from qudi.util.mutex import RecursiveMutex
from qudi.interface.stick_slip_positioner_interface import StickSlipPositionerInterface
from qudi.interface.stick_slip_positioner_interface import PositionerAxisConstraints


class StickSlipPositionerDummy(StickSlipPositionerInterface):
    """Dummy positioner. See module docstring for the config."""

    _axis_names = ConfigOption(name='axes', default=['x', 'y', 'z'], missing='nothing')
    _position_range = ConfigOption(name='position_range', default=(-5.0e-3, 5.92e-3),
                                   missing='nothing')
    _max_voltage = ConfigOption(name='max_voltage', default=60.0, missing='nothing')
    _step_size_30v = ConfigOption(name='step_size_at_30V', default=50e-9, missing='nothing')

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._lock = RecursiveMutex()
        self._constraints = dict()
        self._pos = dict()
        self._drive = dict()
        self._motion = dict()   # axis -> None or dict(t0, start, velocity, end)
        self._active = None

    def on_activate(self):
        p_min, p_max = (float(p) for p in self._position_range)
        rng = np.random.default_rng()
        for name in self._axis_names:
            self._constraints[name] = PositionerAxisConstraints(
                name=name, unit='m', position_range=(p_min, p_max),
                voltage_range=(0., float(self._max_voltage)), frequency_range=(1., 2000.),
                max_steps=999999)
            self._pos[name] = float(rng.uniform(p_min, p_max) / 2)
            self._drive[name] = [30., 1000.]
            self._motion[name] = None
        self._active = None

    def on_deactivate(self):
        self.stop()

    def _update(self, axis: str) -> None:
        m = self._motion[axis]
        if m is None:
            return
        p_min, p_max = self._constraints[axis].position_range
        pos = m['start'] + m['velocity'] * (time.perf_counter() - m['t0'])
        end = m['end']
        if end is not None and (pos - end) * np.sign(m['velocity']) >= 0:
            pos = end
            self._motion[axis] = None
        if not p_min <= pos <= p_max:   # end stop
            pos = min(max(pos, p_min), p_max)
            self._motion[axis] = None if m['end'] is not None else m
        self._pos[axis] = pos

    def _step_velocity(self, axis: str) -> float:
        voltage, frequency = self._drive[axis]
        return self._step_size_30v * voltage / 30 * frequency

    def _select(self, axis: str) -> None:
        if axis not in self._constraints:
            raise KeyError(f'Unknown axis "{axis}"')
        if self._active != axis:
            if any(self._motion[ax] is not None for ax in self._motion):
                raise RuntimeError('Cannot switch axis while moving. Stop first.')
            self._active = axis
            time.sleep(0.1)

    @property
    def constraints(self) -> Dict[str, PositionerAxisConstraints]:
        return self._constraints.copy()

    @property
    def active_axis(self) -> Optional[str]:
        return self._active

    def get_position(self, axis: str) -> float:
        with self._lock:
            self._select(axis)
            self._update(axis)
            return self._pos[axis] + float(np.random.normal(0, 2e-7))

    def get_drive_parameters(self, axis: str) -> Tuple[float, float]:
        return tuple(self._drive[axis])

    def set_drive_parameters(self, axis: str, voltage: Optional[float] = None,
                             frequency: Optional[float] = None) -> Tuple[float, float]:
        with self._lock:
            c = self._constraints[axis]
            if voltage is not None:
                self._drive[axis][0] = float(round(min(max(voltage, c.voltage_range[0]),
                                                       c.voltage_range[1])))
            if frequency is not None:
                self._drive[axis][1] = float(round(min(max(frequency, c.frequency_range[0]),
                                                       c.frequency_range[1])))
            return tuple(self._drive[axis])

    def move_steps(self, axis: str, steps: int) -> None:
        with self._lock:
            self._select(axis)
            if steps == 0:
                return
            step = self._step_size_30v * self._drive[axis][0] / 30
            velocity = np.sign(steps) * self._step_velocity(axis)
            self._motion[axis] = {'t0': time.perf_counter(), 'start': self._pos[axis],
                                  'velocity': velocity, 'end': self._pos[axis] + steps * step}

    def move_continuous(self, axis: str, direction: int) -> None:
        with self._lock:
            self._select(axis)
            if direction == 0:
                return
            velocity = np.sign(direction) * self._step_velocity(axis)
            self._motion[axis] = {'t0': time.perf_counter(), 'start': self._pos[axis],
                                  'velocity': velocity, 'end': None}

    def move_to(self, axis: str, position: float) -> None:
        with self._lock:
            self._select(axis)
            p_min, p_max = self._constraints[axis].position_range
            if not p_min <= position <= p_max:
                raise ValueError(f'Target {position} m outside [{p_min}, {p_max}] m')
            self._update(axis)
            velocity = np.sign(position - self._pos[axis]) * self._step_velocity(axis)
            self._motion[axis] = {'t0': time.perf_counter(), 'start': self._pos[axis],
                                  'velocity': velocity, 'end': position}

    def stop(self) -> None:
        with self._lock:
            for axis in self._motion:
                self._update(axis)
                self._motion[axis] = None

    def is_moving(self, axis: str) -> bool:
        with self._lock:
            self._update(axis)
            return self._motion[axis] is not None
