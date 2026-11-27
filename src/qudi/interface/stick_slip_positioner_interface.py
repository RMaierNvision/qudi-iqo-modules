# -*- coding: utf-8 -*-
"""
Interface for open/closed-loop stick-slip (inertial) piezo positioners such as the Multifields
Newton LT, attocube ANC or similar coarse positioners.

Unlike MotorInterface this interface exposes what such positioners actually offer:
stepping a number of pulses, moving continuously until stopped, driving voltage and frequency,
and (if a position sensor is present) reading the position / closed-loop approach to a target.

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

from abc import abstractmethod
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from qudi.core.module import Base


@dataclass(frozen=True)
class PositionerAxisConstraints:
    """Constraints of a single positioner axis. Positions are in SI units (m, or degree for
    rotators)."""
    name: str
    unit: str
    position_range: Tuple[float, float]
    voltage_range: Tuple[float, float]
    frequency_range: Tuple[float, float]
    max_steps: int
    has_position_sensor: bool = True
    supports_move_to: bool = True


class StickSlipPositionerInterface(Base):
    """Control of stick-slip piezo positioners.

    All axes are addressed by the names given in the hardware config. A hardware may only be able
    to address one axis at a time (e.g. a relay-multiplexed controller). In that case the axis
    that was used last is reported by `active_axis`, and reading another axis switches to it.
    """

    @property
    @abstractmethod
    def constraints(self) -> Dict[str, PositionerAxisConstraints]:
        """Constraints for every axis, keyed by axis name."""
        pass

    @property
    @abstractmethod
    def active_axis(self) -> Optional[str]:
        """Name of the axis that is currently connected to the drive electronics (None if no axis
        is connected). Hardware that can drive all axes simultaneously may return None."""
        pass

    @abstractmethod
    def get_position(self, axis: str) -> float:
        """Current position of the axis in SI units (m or degree). Raises if no sensor."""
        pass

    @abstractmethod
    def get_drive_parameters(self, axis: str) -> Tuple[float, float]:
        """Drive (voltage in V, frequency in Hz) used for this axis."""
        pass

    @abstractmethod
    def set_drive_parameters(self, axis: str, voltage: Optional[float] = None,
                             frequency: Optional[float] = None) -> Tuple[float, float]:
        """Set drive voltage (V) and/or frequency (Hz) for the axis. Values are clipped to the
        constraints. Returns the (voltage, frequency) actually set."""
        pass

    @abstractmethod
    def move_steps(self, axis: str, steps: int) -> None:
        """Move by a number of steps. The sign of `steps` gives the direction. Returns
        immediately; use `is_moving` to check for completion."""
        pass

    @abstractmethod
    def move_continuous(self, axis: str, direction: int) -> None:
        """Move continuously in positive (direction > 0) or negative (direction < 0) direction
        until `stop` is called. Returns immediately."""
        pass

    @abstractmethod
    def move_to(self, axis: str, position: float) -> None:
        """Closed-loop move to an absolute position (SI units). Returns immediately."""
        pass

    @abstractmethod
    def stop(self) -> None:
        """Stop all motion immediately."""
        pass

    @abstractmethod
    def is_moving(self, axis: str) -> bool:
        """True while the axis is still moving."""
        pass
