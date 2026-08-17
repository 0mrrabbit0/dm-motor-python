"""XenseSDK adapter loaded only when tactile hardware is requested."""

from .sensor import DualXenseReader, XenseSensor

__all__ = ["DualXenseReader", "XenseSensor"]
