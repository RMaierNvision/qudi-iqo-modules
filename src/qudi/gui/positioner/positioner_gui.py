# -*- coding: utf-8 -*-
"""
Simple GUI for manual control of stick-slip piezo positioners (PositionerLogic).

Per axis: position readout, drive voltage/frequency, step N up/down, hold-to-jog continuous
movement and a closed-loop "go to" target. A global STOP stops everything.

Example config for copy-paste:

    positioner_gui:
        module.Class: 'positioner.positioner_gui.PositionerGui'
        connect:
            positioner_logic: positioner_logic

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

import math
import os
from functools import partial

from PySide6 import QtCore, QtGui, QtWidgets

from qudi.core.connector import Connector
from qudi.core.module import GuiBase
from qudi.util.paths import get_artwork_dir
from qudi.util.widgets.scientific_spinbox import ScienDSpinBox


class AxisControlRow:
    """Widgets of one axis row in the grid."""

    def __init__(self, axis, constraints, parent=None):
        self.axis = axis
        self.name_label = QtWidgets.QLabel(axis)
        font = self.name_label.font()
        font.setBold(True)
        font.setPointSize(font.pointSize() + 2)
        self.name_label.setFont(font)
        self.name_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)

        self.position_label = QtWidgets.QLabel('---')
        self.position_label.setFont(font)
        self.position_label.setMinimumWidth(130)
        self.position_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight |
                                         QtCore.Qt.AlignmentFlag.AlignVCenter)
        self.position_label.setToolTip('Position from the controller (Range/Origin calibration '
                                       'of the touch screen). Grey = last known value, axis not '
                                       'connected.')

        self.status_label = QtWidgets.QLabel('')
        self.status_label.setMinimumWidth(60)

        self.voltage_spinbox = QtWidgets.QSpinBox()
        self.voltage_spinbox.setRange(*(int(v) for v in constraints.voltage_range))
        self.voltage_spinbox.setSuffix(' V')
        self.voltage_spinbox.setKeyboardTracking(False)
        self.voltage_spinbox.setToolTip('Drive voltage. About 30 V at room temperature, '
                                        'up to about 150 V at 4 K.')

        self.frequency_spinbox = QtWidgets.QSpinBox()
        self.frequency_spinbox.setRange(*(int(f) for f in constraints.frequency_range))
        self.frequency_spinbox.setSuffix(' Hz')
        self.frequency_spinbox.setSingleStep(100)
        self.frequency_spinbox.setKeyboardTracking(False)

        self.steps_spinbox = QtWidgets.QSpinBox()
        self.steps_spinbox.setRange(1, int(constraints.max_steps))
        self.steps_spinbox.setValue(10)
        self.steps_spinbox.setToolTip('Number of steps for the - / + buttons')
        self.step_minus_button = QtWidgets.QPushButton('- steps')
        self.step_plus_button = QtWidgets.QPushButton('+ steps')

        self.jog_minus_button = QtWidgets.QPushButton('<< hold')
        self.jog_plus_button = QtWidgets.QPushButton('hold >>')
        for button in (self.jog_minus_button, self.jog_plus_button):
            button.setToolTip('Moves continuously while the button is held down')

        self.target_spinbox = ScienDSpinBox()
        self.target_spinbox.setSuffix('m')
        self.target_spinbox.setRange(*constraints.position_range)
        self.target_spinbox.setDecimals(4)
        self.target_spinbox.setMinimumWidth(110)
        self.go_button = QtWidgets.QPushButton('Go')
        self.go_button.setToolTip('Closed-loop move to the target using the controller')
        self.go_button.setEnabled(constraints.supports_move_to)
        self.target_spinbox.setEnabled(constraints.supports_move_to)

    @property
    def control_widgets(self):
        return (self.voltage_spinbox, self.frequency_spinbox, self.steps_spinbox,
                self.step_minus_button, self.step_plus_button, self.jog_minus_button,
                self.jog_plus_button, self.target_spinbox, self.go_button)


class PositionerMainWindow(QtWidgets.QMainWindow):
    """Main window of the positioner GUI."""

    HEADERS = ('Axis', 'Position', '', 'Voltage', 'Frequency', 'Steps', '', '', 'Jog', '',
               'Target', '')

    def __init__(self, constraints, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.setWindowTitle('qudi: Positioner')

        menu_bar = QtWidgets.QMenuBar(self)
        self.setMenuBar(menu_bar)
        menu = menu_bar.addMenu('File')
        self.action_close = QtGui.QAction('Close')
        self.action_close.setIcon(QtGui.QIcon(os.path.join(get_artwork_dir(), 'icons',
                                                           'application-exit')))
        self.action_close.triggered.connect(self.close)
        menu.addAction(self.action_close)

        grid = QtWidgets.QGridLayout()
        for col, text in enumerate(self.HEADERS):
            label = QtWidgets.QLabel(text)
            label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(label, 0, col)

        self.rows = dict()
        for row_index, (axis, constr) in enumerate(constraints.items(), start=1):
            row = AxisControlRow(axis, constr)
            widgets = (row.name_label, row.position_label, row.status_label,
                       row.voltage_spinbox, row.frequency_spinbox, row.steps_spinbox,
                       row.step_minus_button, row.step_plus_button, row.jog_minus_button,
                       row.jog_plus_button, row.target_spinbox, row.go_button)
            for col, widget in enumerate(widgets):
                grid.addWidget(widget, row_index, col)
            self.rows[axis] = row

        self.stop_button = QtWidgets.QPushButton('STOP')
        font = self.stop_button.font()
        font.setBold(True)
        font.setPointSize(font.pointSize() + 4)
        self.stop_button.setFont(font)
        self.stop_button.setMinimumHeight(50)
        self.stop_button.setStyleSheet('QPushButton {background-color: #c0392b; color: white;}')
        self.refresh_button = QtWidgets.QPushButton('Read all positions')
        self.refresh_button.setToolTip('Switches through all axes once to read their positions')
        self.active_axis_label = QtWidgets.QLabel('Connected axis: none')

        bottom = QtWidgets.QHBoxLayout()
        bottom.addWidget(self.active_axis_label)
        bottom.addStretch(1)
        bottom.addWidget(self.refresh_button)
        bottom.addWidget(self.stop_button, 2)

        layout = QtWidgets.QVBoxLayout()
        layout.addLayout(grid)
        layout.addLayout(bottom)
        central = QtWidgets.QWidget()
        central.setLayout(layout)
        self.setCentralWidget(central)


class PositionerGui(GuiBase):
    """GUI for manual positioner control. See module docstring for the config."""

    _positioner_logic = Connector(name='positioner_logic', interface='PositionerLogic')

    sigMoveSteps = QtCore.Signal(str, int)
    sigMoveContinuous = QtCore.Signal(str, int)
    sigMoveTo = QtCore.Signal(str, float)
    sigStop = QtCore.Signal()
    sigSetVoltage = QtCore.Signal(str, float)
    sigSetFrequency = QtCore.Signal(str, float)
    sigRefresh = QtCore.Signal()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._mw = None

    def on_activate(self):
        logic = self._positioner_logic()
        self._mw = PositionerMainWindow(logic.constraints)

        for axis, row in self._mw.rows.items():
            row.step_minus_button.clicked.connect(partial(self._step_clicked, axis, -1))
            row.step_plus_button.clicked.connect(partial(self._step_clicked, axis, +1))
            row.jog_minus_button.pressed.connect(partial(self.sigMoveContinuous.emit, axis, -1))
            row.jog_plus_button.pressed.connect(partial(self.sigMoveContinuous.emit, axis, +1))
            row.jog_minus_button.released.connect(self.sigStop.emit)
            row.jog_plus_button.released.connect(self.sigStop.emit)
            row.go_button.clicked.connect(partial(self._go_clicked, axis))
            row.voltage_spinbox.valueChanged.connect(partial(self._voltage_edited, axis))
            row.frequency_spinbox.valueChanged.connect(partial(self._frequency_edited, axis))
        self._mw.stop_button.clicked.connect(self.sigStop.emit)
        self._mw.refresh_button.clicked.connect(self.sigRefresh.emit)

        self.sigMoveSteps.connect(logic.move_steps, QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigMoveContinuous.connect(logic.move_continuous,
                                       QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigMoveTo.connect(logic.move_to, QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigStop.connect(logic.stop, QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigSetVoltage.connect(logic.set_voltage, QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigSetFrequency.connect(logic.set_frequency, QtCore.Qt.ConnectionType.QueuedConnection)
        self.sigRefresh.connect(logic.refresh_positions, QtCore.Qt.ConnectionType.QueuedConnection)

        logic.sigPositionsChanged.connect(self._positions_updated,
                                          QtCore.Qt.ConnectionType.QueuedConnection)
        logic.sigMovingChanged.connect(self._moving_updated,
                                       QtCore.Qt.ConnectionType.QueuedConnection)
        logic.sigActiveAxisChanged.connect(self._active_axis_updated,
                                           QtCore.Qt.ConnectionType.QueuedConnection)
        logic.sigDriveParametersChanged.connect(self._drive_parameters_updated,
                                                QtCore.Qt.ConnectionType.QueuedConnection)
        logic.sigPositionsRefreshed.connect(self._set_targets_to_positions,
                                            QtCore.Qt.ConnectionType.QueuedConnection)

        # initial state
        for axis, (voltage, frequency) in logic.drive_parameters.items():
            self._drive_parameters_updated(axis, voltage, frequency)
        self._positions_updated(logic.positions)
        self._active_axis_updated(logic.active_axis)
        self._moving_updated(logic.moving)
        self.show()

    def on_deactivate(self):
        logic = self._positioner_logic()
        logic.sigPositionsChanged.disconnect(self._positions_updated)
        logic.sigMovingChanged.disconnect(self._moving_updated)
        logic.sigActiveAxisChanged.disconnect(self._active_axis_updated)
        logic.sigDriveParametersChanged.disconnect(self._drive_parameters_updated)
        logic.sigPositionsRefreshed.disconnect(self._set_targets_to_positions)
        for sig in (self.sigMoveSteps, self.sigMoveContinuous, self.sigMoveTo, self.sigStop,
                    self.sigSetVoltage, self.sigSetFrequency, self.sigRefresh):
            sig.disconnect()
        self._mw.close()
        self._mw.deleteLater()
        self._mw = None

    def show(self):
        self._mw.show()
        self._mw.activateWindow()
        self._mw.raise_()

    # ---------------------------------------------------------------- user input
    def _step_clicked(self, axis, direction):
        steps = self._mw.rows[axis].steps_spinbox.value()
        self.sigMoveSteps.emit(axis, direction * steps)

    def _go_clicked(self, axis):
        self.sigMoveTo.emit(axis, float(self._mw.rows[axis].target_spinbox.value()))

    def _voltage_edited(self, axis, value):
        self.sigSetVoltage.emit(axis, float(value))

    def _frequency_edited(self, axis, value):
        self.sigSetFrequency.emit(axis, float(value))

    # ---------------------------------------------------------------- logic updates
    @QtCore.Slot(dict)
    def _positions_updated(self, positions):
        for axis, position in positions.items():
            label = self._mw.rows[axis].position_label
            if position is None or math.isnan(position):
                label.setText('---')
            else:
                label.setText(f'{position * 1e3:.4f} mm')

    @QtCore.Slot(dict)
    def _set_targets_to_positions(self, positions):
        """After "Read all positions": copy the current positions into the target fields."""
        for axis, position in positions.items():
            if position is not None and not math.isnan(position):
                self._mw.rows[axis].target_spinbox.setValue(position)

    @QtCore.Slot(object)
    def _active_axis_updated(self, active_axis):
        self._mw.active_axis_label.setText(f'Connected axis: {active_axis or "none"}')
        for axis, row in self._mw.rows.items():
            color = '' if axis == active_axis else 'color: grey;'
            row.position_label.setStyleSheet(color)

    @QtCore.Slot(dict)
    def _moving_updated(self, moving):
        logic = self._positioner_logic()
        all_moving = logic.moving
        all_moving.update(moving)
        moving_axis = next((ax for ax, m in all_moving.items() if m), None)
        for axis, row in self._mw.rows.items():
            is_moving = all_moving.get(axis, False)
            row.status_label.setText('MOVING' if is_moving else '')
            row.status_label.setStyleSheet('color: orange; font-weight: bold;' if is_moving else '')
            # only one axis can be driven at a time: lock the other rows while one moves
            enabled = moving_axis is None or moving_axis == axis
            for widget in row.control_widgets:
                if widget in (row.jog_minus_button, row.jog_plus_button):
                    widget.setEnabled(enabled)
                elif widget in (row.voltage_spinbox, row.frequency_spinbox):
                    widget.setEnabled(True)
                else:
                    widget.setEnabled(enabled and not is_moving)
        self._mw.refresh_button.setEnabled(moving_axis is None)

    @QtCore.Slot(str, float, float)
    def _drive_parameters_updated(self, axis, voltage, frequency):
        row = self._mw.rows[axis]
        for spinbox, value in ((row.voltage_spinbox, voltage),
                               (row.frequency_spinbox, frequency)):
            spinbox.blockSignals(True)
            spinbox.setValue(int(round(value)))
            spinbox.blockSignals(False)
