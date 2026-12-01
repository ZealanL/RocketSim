"""Protocol records and codecs for the detached viewer.

The wire format is versioned and private. Use these functions to decode or
encode complete messages. A decode returns ``None`` when the input ends before
one full message. A malformed message raises :class:`ProtocolError`.

Records for physics frames, scene metadata, and retained-scene updates use the
serde shape of the Rust protocol types. For example, a frame message is
``{"Frame": {...}}``. A control message has a typed :class:`ControlMsg`
parser.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from rocketsim import _native

# Keep this name short for callers. The native class is private to the
# extension module.
ProtocolError = _native.VisProtocolError

# Protocol limits and flags.
DEFAULT_VIEWER_ADDR = _native.DEFAULT_VIEWER_ADDR
DEFAULT_PORT = _native.DEFAULT_PORT
PROTOCOL_VERSION = _native.PROTOCOL_VERSION
MAX_SCENE_BYTES = _native.MAX_SCENE_BYTES
MAX_CONTROL_BYTES = _native.MAX_CONTROL_BYTES
MAX_SIM_MSG_BYTES = _native.MAX_SIM_MSG_BYTES
MAX_DEBUG_SYNC_BYTES = _native.MAX_DEBUG_SYNC_BYTES
DEBUG_CHUNK_SIZE = _native.DEBUG_CHUNK_SIZE
MAX_CHUNKS_PER_TRANSFER = _native.MAX_CHUNKS_PER_TRANSFER
MAX_CUSTOM_ACTIONS = _native.MAX_CUSTOM_ACTIONS
MAX_CUSTOM_ACTION_NAME_BYTES = _native.MAX_CUSTOM_ACTION_NAME_BYTES
MAX_CUSTOM_ACTION_KEY_BYTES = _native.MAX_CUSTOM_ACTION_KEY_BYTES
MAX_CUSTOM_ACTION_DEFAULT_KEYS = _native.MAX_CUSTOM_ACTION_DEFAULT_KEYS
MAX_CUSTOM_BUTTON_LABEL_BYTES = _native.MAX_CUSTOM_BUTTON_LABEL_BYTES
MAX_CAR_NAMES = _native.MAX_CAR_NAMES
MAX_CAR_NAME_BYTES = _native.MAX_CAR_NAME_BYTES

MUT_UNLIMITED_BOOST = _native.MUT_UNLIMITED_BOOST
MUT_BOOST_RECHARGE = _native.MUT_BOOST_RECHARGE
MUT_UNLIMITED_FLIPS = _native.MUT_UNLIMITED_FLIPS
MUT_UNLIMITED_DOUBLE_JUMPS = _native.MUT_UNLIMITED_DOUBLE_JUMPS
MUT_KNOWN_MASK = _native.MUT_KNOWN_MASK

ACTION_RESET = _native.ACTION_RESET
ACTION_DRIBBLE = _native.ACTION_DRIBBLE
ACTION_BALL_LAUNCH = _native.ACTION_BALL_LAUNCH

TICK_HZ = _native.TICK_HZ
TICK_INTERVAL = _native.TICK_INTERVAL


def _types_module() -> Any:
    from rocketsim import _types

    return _types


def _get(raw: Any, name: str, default: Any = None) -> Any:
    if isinstance(raw, Mapping):
        return raw.get(name, default)
    return getattr(raw, name, default)


def _car_controls(raw: Any) -> Any:
    """Convert a serde-shaped or native control record to a typed object."""
    types = _types_module()
    controls_type = types.CarControls
    if raw is None:
        return controls_type()
    if isinstance(raw, controls_type):
        return raw
    from_native = getattr(controls_type, "_from_native", None)
    if from_native is not None:
        try:
            return from_native(raw)
        except Exception:
            if isinstance(raw, Mapping):
                return controls_type(**raw)
            raise
    if isinstance(raw, Mapping):
        return controls_type(**raw)
    return raw


def _controls_payload(controls: Any) -> Any:
    """Convert typed controls to the native input shape."""
    types = _types_module()
    to_native = getattr(types, "to_native", None)
    if to_native is not None:
        converted = to_native(controls)
        if converted is not None:
            return converted
    return controls


@dataclass
class ControlMsg:
    """Driving controls and action requests from a viewer.

    ``car_index`` selects the driven car. ``spectated_car`` reports the car the
    viewer is watching. It can be ``None`` for a free camera. The simulation
    must apply the message; this object does not change an arena.
    """

    car_index: int = 0
    controls: Any = None
    buttons: int = 0
    mutators: int = 0
    seq: int = 0
    generation: int = 0
    spectated_car: int | None = None
    custom_presses: int = 0

    def __post_init__(self) -> None:
        if self.controls is None:
            self.controls = _types_module().CarControls()

    @classmethod
    def _from_native(cls, raw: Any) -> ControlMsg:
        """Build a message from a native or serde-shaped record."""
        if isinstance(raw, cls):
            return raw
        spectated = _get(raw, "spectated_car", None)
        return cls(
            car_index=int(_get(raw, "car_index", 0)),
            controls=_car_controls(_get(raw, "controls", None)),
            buttons=int(_get(raw, "buttons", 0)),
            mutators=int(_get(raw, "mutators", 0)),
            seq=int(_get(raw, "seq", 0)),
            generation=int(_get(raw, "generation", 0)),
            spectated_car=None if spectated is None else int(spectated),
            custom_presses=int(_get(raw, "custom_presses", 0)),
        )

    def _to_payload(self) -> dict[str, Any]:
        """Return the native input record for this message."""
        return {
            "car_index": int(self.car_index),
            "controls": _controls_payload(self.controls),
            "buttons": int(self.buttons),
            "mutators": int(self.mutators),
            "seq": int(self.seq),
            "generation": int(self.generation),
            "spectated_car": None
            if self.spectated_car is None
            else int(self.spectated_car),
            "custom_presses": int(self.custom_presses),
        }

    def to_dict(self) -> dict[str, Any]:
        """Return a plain record with typed controls converted to native form."""
        return self._to_payload()


@dataclass(frozen=True)
class CustomActionButtonDef:
    """Optional on-screen button for a custom action."""

    label: str = ""

    def to_payload(self) -> dict[str, Any]:
        return {"label": self.label}

    @classmethod
    def _from_native(cls, raw: Any) -> CustomActionButtonDef:
        if isinstance(raw, cls):
            return raw
        return cls(label=str(_get(raw, "label", "")))


@dataclass(frozen=True)
class CustomActionDef:
    """A named action that the viewer can bind and press.

    Declarations keep the supplied order. Each action has up to two default
    keyboard keys and an optional on-screen button.
    """

    name: str
    default_keys: tuple[str, ...] = ()
    button: CustomActionButtonDef | None = None

    def to_payload(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "default_keys": list(self.default_keys),
            "button": None if self.button is None else self.button.to_payload(),
        }

    @classmethod
    def _from_native(cls, raw: Any) -> CustomActionDef:
        if isinstance(raw, cls):
            return raw
        button = _get(raw, "button", None)
        return cls(
            name=str(_get(raw, "name", "")),
            default_keys=tuple(str(key) for key in _get(raw, "default_keys", ()) or ()),
            button=None
            if button is None
            else CustomActionButtonDef._from_native(button),
        )


@dataclass(frozen=True)
class CustomActionDecl:
    """Revision and ordered actions from a viewer snapshot."""

    revision: int
    actions: tuple[CustomActionDef, ...]

    @classmethod
    def _from_native(cls, raw: Any) -> CustomActionDecl:
        return cls(
            revision=int(_get(raw, "rev", _get(raw, "revision", 0))),
            actions=tuple(
                CustomActionDef._from_native(action)
                for action in (_get(raw, "actions", ()) or ())
            ),
        )


@dataclass(frozen=True)
class CarNameDecl:
    """Revision and car index/name pairs from a viewer snapshot."""

    revision: int
    names: tuple[tuple[int, str], ...]

    @classmethod
    def _from_native(cls, raw: Any) -> CarNameDecl:
        pairs = []
        for item in _get(raw, "names", ()) or ():
            if isinstance(item, Mapping):
                index = item.get("index", item.get("car_index", 0))
                name = item.get("name", "")
            else:
                index, name = item
            pairs.append((int(index), str(name)))
        return cls(
            revision=int(_get(raw, "rev", _get(raw, "revision", 0))),
            names=tuple(pairs),
        )


def _control_payload(message: Any) -> Any:
    if isinstance(message, ControlMsg):
        return message._to_payload()
    to_payload = getattr(message, "_to_payload", None)
    if to_payload is not None:
        return to_payload()
    return message


def _wire_payload(message: Any) -> Any:
    to_payload = getattr(message, "to_payload", None)
    if to_payload is not None:
        return to_payload()
    return message


def encode_control(message: Any) -> bytes:
    """Encode one control message.

    Accept a :class:`ControlMsg` or a compatible mapping. Invalid values raise
    :class:`ValueError` or :class:`ProtocolError`.
    """
    return _native.vis_encode_control(_control_payload(message))


def decode_control(
    data: bytes | bytearray | memoryview,
) -> tuple[ControlMsg, int] | None:
    """Decode one control message from the start of ``data``.

    Return ``(message, consumed_bytes)`` or ``None`` when the input is
    incomplete. Malformed input raises :class:`ProtocolError`.
    """
    decoded = _native.vis_decode_control(bytes(data))
    if decoded is None:
        return None
    raw, consumed = decoded
    return ControlMsg._from_native(raw), int(consumed)


def encode_sim(message: Any) -> bytes:
    """Encode one multiplexed simulation message.

    The message uses the serde shape of ``SimMsg``. The native encoder validates
    the encoded message with the protocol decoder.
    """
    return _native.vis_encode_sim(_wire_payload(message))


def decode_sim(
    data: bytes | bytearray | memoryview,
) -> tuple[dict[str, Any], int] | None:
    """Decode one multiplexed simulation message.

    Return ``(record, consumed_bytes)`` or ``None`` when the input is
    incomplete. Malformed input raises :class:`ProtocolError`.
    """
    decoded = _native.vis_decode_sim(bytes(data))
    if decoded is None:
        return None
    record, consumed = decoded
    return record, int(consumed)


def encode_debug_sync(message: Any) -> bytes:
    """Encode a retained-scene publication after validation."""
    return _native.vis_encode_debug_sync(_wire_payload(message))


def decode_debug_sync(data: bytes | bytearray | memoryview) -> dict[str, Any]:
    """Decode and validate one retained-scene publication."""
    return _native.vis_decode_debug_sync(bytes(data))


def split_debug_sync(
    data: bytes | bytearray | memoryview, transfer_id: int
) -> list[dict[str, Any]]:
    """Split encoded retained-scene bytes into chunk messages."""
    return _native.vis_split_debug_sync(bytes(data), int(transfer_id))


__all__ = [
    "ACTION_BALL_LAUNCH",
    "ACTION_DRIBBLE",
    "ACTION_RESET",
    "DEBUG_CHUNK_SIZE",
    "DEFAULT_PORT",
    "DEFAULT_VIEWER_ADDR",
    "MAX_CAR_NAMES",
    "MAX_CAR_NAME_BYTES",
    "MAX_CHUNKS_PER_TRANSFER",
    "MAX_CONTROL_BYTES",
    "MAX_CUSTOM_ACTIONS",
    "MAX_CUSTOM_ACTION_DEFAULT_KEYS",
    "MAX_CUSTOM_ACTION_KEY_BYTES",
    "MAX_CUSTOM_ACTION_NAME_BYTES",
    "MAX_CUSTOM_BUTTON_LABEL_BYTES",
    "MAX_DEBUG_SYNC_BYTES",
    "MAX_SCENE_BYTES",
    "MAX_SIM_MSG_BYTES",
    "MUT_BOOST_RECHARGE",
    "MUT_KNOWN_MASK",
    "MUT_UNLIMITED_BOOST",
    "MUT_UNLIMITED_DOUBLE_JUMPS",
    "MUT_UNLIMITED_FLIPS",
    "PROTOCOL_VERSION",
    "TICK_HZ",
    "TICK_INTERVAL",
    "CarNameDecl",
    "ControlMsg",
    "CustomActionButtonDef",
    "CustomActionDecl",
    "CustomActionDef",
    "ProtocolError",
    "decode_control",
    "decode_debug_sync",
    "decode_sim",
    "encode_control",
    "encode_debug_sync",
    "encode_sim",
    "split_debug_sync",
]
