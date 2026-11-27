# -*- coding: utf-8 -*-
"""
Logic module for simple manual control of stick-slip piezo positioners
(StickSlipPositionerInterface), e.g. the Multifields Newton LT cryogenic stages.

Only the axis that is currently connected to the drive electronics is polled, so a
relay-multiplexed controller does not switch channels in the background. Other axes show
their last known position until they are used or `refresh_positions` is called.

Example config for copy-paste:

    positioner_logic:
        module.Class: 'positioner_logic.PositionerLogic'
        options:
            poll_interval: 0.3                # s
            max_continuous_move_time: 30      # s, continuous moves are stopped after this time
        connect:
            positioner: newton_lt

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

from PySide6 import QtCore

from qudi.core.module import LogicBase
from qudi.core.connector import Connector
from qudi.core.configoption import ConfigOption
from qudi.util.mutex import RecursiveMutex
from qudi.interface.stick_slip_positioner_interface import PositionerAxisConstraints


class PositionerLogic(LogicBase):
    """Manual control of a stick-slip positioner. See module docstring for the config."""

    _positioner = Connector(name='positioner', interface='StickSlipPositionerInterface')

    _poll_interval = ConfigOption(name='poll_interval', default=0.3, missing='nothing')
    _max_continuous_time = ConfigOption(name='max_continuous_move_time', default=30.0,
                                        missing='nothing')

    sigPositionsChanged = QtCore.Signal(dict)              # {axis: position in m}
    sigMovingChanged = QtCore.Signal(dict)                 # {axis: bool}
    sigActiveAxisChanged = QtCore.Signal(object)           # axis name or None
    sigDriveParametersChanged = QtCore.Signal(str, float, float)  # axis, voltage, frequency
    sigPositionsRefreshed = QtCore.Signal(dict)            # {axis: position} after refresh_positions

    _sigStartPolling = QtCore.Signal()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._lock = RecursiveMutex()
        self._timer = None
        self._polling = False
        self._error_count = 0
        self._positions = dict()
        self._moving = dict()
        self._drive = dict()
        self._active_axis = None
        self._continuous_start = None

    # ---------------------------------------------------------------- activation
    def on_activate(self):
        hw = self._positioner()
        self._positions = {ax: float('nan') for ax in hw.constraints}
        self._moving = {ax: False for ax in hw.constraints}
        self._drive = {ax: tuple(hw.get_drive_parameters(ax)) for ax in hw.constraints}
        self._active_axis = hw.active_axis
        self._continuous_start = None
        self._error_count = 0

        self._timer = QtCore.QTimer()
        self._timer.setSingleShot(True)
        self._timer.setInterval(int(round(1000 * self._poll_interval)))
        self._timer.timeout.connect(self._poll, QtCore.Qt.ConnectionType.QueuedConnection)
        self._sigStartPolling.connect(self._start_polling, QtCore.Qt.ConnectionType.QueuedConnection)
        self._polling = True
        self._sigStartPolling.emit()

    def on_deactivate(self):
        self._polling = False
        self._timer.stop()
        self._timer.timeout.disconnect()
        self._sigStartPolling.disconnect()
        try:
            self._positioner().stop()
        except Exception:
            self.log.exception('Error while stopping positioner on deactivation')

    # ---------------------------------------------------------------- properties
    @property
    def constraints(self) -> Dict[str, PositionerAxisConstraints]:
        return self._positioner().constraints

    @property
    def axes(self) -> Tuple[str, ...]:
        return tuple(self._positions)

    @property
    def positions(self) -> Dict[str, float]:
        return self._positions.copy()

    @property
    def moving(self) -> Dict[str, bool]:
        return self._moving.copy()

    @property
    def drive_parameters(self) -> Dict[str, Tuple[float, float]]:
        return self._drive.copy()

    @property
    def active_axis(self) -> Optional[str]:
        return self._active_axis

    # ---------------------------------------------------------------- polling
    @QtCore.Slot()
    def _start_polling(self):
        self._poll()

    @QtCore.Slot()
    def _poll(self):
        with self._lock:
            if not self._polling:
                return
            try:
                self._update_state()
                self._error_count = 0
            except Exception:
                self._error_count += 1
                self.log.exception('Error while polling the positioner')
                if self._error_count >= 3:
                    self.log.error('Positioner polling stopped after repeated errors. '
                                   'Use "Read all positions" to restart it.')
                    self._polling = False
                    return
            self._timer.start()

    def _update_state(self) -> None:
        hw = self._positioner()
        axis = hw.active_axis
        self._set_active_axis(axis)
        if axis is None:
            return
        moving = hw.is_moving(axis)
        position = hw.get_position(axis)
        self._update_position(axis, position)
        if (moving and self._continuous_start is not None
                and time.monotonic() - self._continuous_start > self._max_continuous_time):
            self.log.warning(f'Continuous move of axis "{axis}" stopped after '
                             f'{self._max_continuous_time} s (max_continuous_move_time).')
            hw.stop()
            moving = False
        self._set_moving(axis, moving)

    def _set_active_axis(self, axis: Optional[str]) -> None:
        if axis != self._active_axis:
            self._active_axis = axis
            self.sigActiveAxisChanged.emit(axis)

    def _update_position(self, axis: str, position: float) -> None:
        self._positions[axis] = position
        self.sigPositionsChanged.emit({axis: position})

    def _set_moving(self, axis: str, moving: bool) -> None:
        if not moving and self._moving[axis]:
            self._continuous_start = None
        if moving != self._moving[axis]:
            self._moving[axis] = moving
            self.sigMovingChanged.emit({axis: moving})

    def _ensure_polling(self) -> None:
        if not self._polling:
            self._polling = True
            self._error_count = 0
            self._timer.start()

    # ---------------------------------------------------------------- commands (slots)
    @QtCore.Slot(str, int)
    def move_steps(self, axis: str, steps: int) -> None:
        with self._lock:
            try:
                self._positioner().move_steps(axis, int(steps))
            except Exception:
                self.log.exception(f'Moving axis "{axis}" by {steps} steps failed')
                return
            self._continuous_start = None
            self._after_move_command(axis)

    @QtCore.Slot(str, int)
    def move_continuous(self, axis: str, direction: int) -> None:
        with self._lock:
            try:
                self._positioner().move_continuous(axis, int(direction))
            except Exception:
                self.log.exception(f'Continuous move of axis "{axis}" failed')
                return
            self._continuous_start = time.monotonic()
            self._after_move_command(axis)

    @QtCore.Slot(str, float)
    def move_to(self, axis: str, position: float) -> None:
        with self._lock:
            try:
                self._positioner().move_to(axis, float(position))
            except Exception:
                self.log.exception(f'Moving axis "{axis}" to {position} m failed')
                return
            self._continuous_start = None
            self._after_move_command(axis)

    def _after_move_command(self, axis: str) -> None:
        self._set_active_axis(axis)
        self._set_moving(axis, True)
        self._ensure_polling()

    @QtCore.Slot()
    def stop(self) -> None:
        with self._lock:
            try:
                self._positioner().stop()
            except Exception:
                self.log.exception('Stopping the positioner failed')
            self._continuous_start = None
            for axis in self._moving:
                self._set_moving(axis, False)

    @QtCore.Slot(str, float)
    def set_voltage(self, axis: str, voltage: float) -> None:
        self._set_drive(axis, voltage=voltage)

    @QtCore.Slot(str, float)
    def set_frequency(self, axis: str, frequency: float) -> None:
        self._set_drive(axis, frequency=frequency)

    def _set_drive(self, axis: str, voltage: Optional[float] = None,
                   frequency: Optional[float] = None) -> None:
        with self._lock:
            try:
                v, f = self._positioner().set_drive_parameters(axis, voltage=voltage,
                                                               frequency=frequency)
            except Exception:
                self.log.exception(f'Setting drive parameters of axis "{axis}" failed')
                v, f = self._positioner().get_drive_parameters(axis)
            self._drive[axis] = (v, f)
            self.sigDriveParametersChanged.emit(axis, v, f)

    @QtCore.Slot()
    def refresh_positions(self) -> None:
        """Read the position of every axis once. Switches through all channels, so it is refused
        while an axis is moving."""
        with self._lock:
            if any(self._moving.values()):
                self.log.warning('Cannot read all positions while an axis is moving.')
                return
            hw = self._positioner()
            previous = hw.active_axis
            try:
                for axis in self._positions:
                    self._update_position(axis, hw.get_position(axis))
                if previous is not None:   # return to the axis that was in use
                    self._update_position(previous, hw.get_position(previous))
            except Exception:
                self.log.exception('Reading positions failed')
            else:
                self.sigPositionsRefreshed.emit(self._positions.copy())
            self._set_active_axis(hw.active_axis)
            self._ensure_polling()
