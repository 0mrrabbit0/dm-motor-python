"""Test and validation adapters for tactile streams."""

from .mock import MockTactileSensor
from .validation import validate_output

__all__ = ["MockTactileSensor", "validate_output"]
