"""Retained debug rendering for RocketSim v3.

Use :class:`DebugRenderer` for persistent or frame-scoped drawings. A
detached renderer needs no viewer::

    from rocketsim.vis.debug import Color, DebugRenderer

    renderer = DebugRenderer()
    with renderer.draw_group("axis") as draw:
        draw.line((0, 0, 0), (0, 0, 100), color=Color.GREEN)

A drawing commits only after its ``with`` body completes without an error.
Use :meth:`DebugRenderer.snapshot` to inspect retained state. Snapshots share
native ``Arc`` storage, so polling them does not copy scene geometry.

All submission rules run in Rust. Invalid names, colors, widths, anchors,
transforms, lifetimes, missing resources, stale item handles, and scene limits
raise a subclass of :class:`DebugError`.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum
from types import MappingProxyType, TracebackType
from typing import Any, ClassVar, TypeAlias, cast

# Ruff flags deliberate enum aliases that mirror the Rust variant names.
# ruff: noqa: PIE796
from .. import _native
from .._types import Mat3, Vec3

Vec3Like: TypeAlias = "Vec3 | Sequence[float]"
Mat3Like: TypeAlias = "Mat3 | Sequence[Sequence[float]] | Sequence[float]"
ColorLike: TypeAlias = "Color | Sequence[float]"

IDENTITY_ROTATION: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)

FRAME_GROUP = _native.DRAW_FRAME_GROUP

# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------

DebugError = _native.DebugError
DebugValidationError = _native.DebugValidationError
DebugInvalidNameError = _native.DebugInvalidNameError
DebugNotFoundError = _native.DebugNotFoundError
DebugResourceInUseError = _native.DebugResourceInUseError
DebugStaleHandleError = _native.DebugStaleHandleError
DebugPayloadTooLargeError = _native.DebugPayloadTooLargeError

# ---------------------------------------------------------------------------
# Limits
# ---------------------------------------------------------------------------

MAX_GROUPS = _native.MAX_GROUPS
MAX_ITEMS_PER_GROUP = _native.MAX_ITEMS_PER_GROUP
MAX_TOTAL_ITEMS = _native.MAX_TOTAL_ITEMS
MAX_POLYLINE_POINTS = _native.MAX_POLYLINE_POINTS
MAX_MESH_VERTICES = _native.MAX_MESH_VERTICES
MAX_MESH_INDICES = _native.MAX_MESH_INDICES
MAX_MESHES = _native.MAX_MESHES
MAX_TEXTURES = _native.MAX_TEXTURES
MAX_TEXTURE_DIM = _native.MAX_TEXTURE_DIM
MAX_TEXTURE_BYTES = _native.MAX_TEXTURE_BYTES
MAX_TEXT_LEN = _native.MAX_TEXT_LEN
MAX_NAME_LEN = _native.MAX_NAME_LEN
MAX_DEBUG_BYTES = _native.MAX_DEBUG_BYTES

# ---------------------------------------------------------------------------
# Value records
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Color:
    """A linear RGBA color with components in ``0..=1``.

    The constructor does not validate. Submission validates the color and
    raises :class:`DebugValidationError` for a non-finite or out-of-range value.
    """

    r: float
    g: float
    b: float
    a: float = 1.0

    def to_native(self) -> tuple[float, float, float, float]:
        """Return ``(r, g, b, a)`` for native conversion."""

        return (self.r, self.g, self.b, self.a)

    def with_alpha(self, alpha: float) -> Color:
        """Return this color with a different alpha."""

        return Color(self.r, self.g, self.b, alpha)

    @classmethod
    def rgb(cls, r: float, g: float, b: float) -> Color:
        """Create an opaque color."""

        return cls(r, g, b, 1.0)

    @classmethod
    def rgba(cls, r: float, g: float, b: float, a: float) -> Color:
        """Create a color with an explicit alpha."""

        return cls(r, g, b, a)

    @classmethod
    def from_array(cls, values: Sequence[float]) -> Color:
        """Create a color from three or four components."""

        if len(values) == 3:
            return cls.rgb(float(values[0]), float(values[1]), float(values[2]))
        if len(values) == 4:
            return cls(
                float(values[0]),
                float(values[1]),
                float(values[2]),
                float(values[3]),
            )
        raise ValueError("a color needs three or four components")

    # Named constants are assigned after the class body.
    WHITE: ClassVar[Color]
    BLACK: ClassVar[Color]
    TRANSPARENT: ClassVar[Color]
    RED: ClassVar[Color]
    GREEN: ClassVar[Color]
    BLUE: ClassVar[Color]
    YELLOW: ClassVar[Color]
    CYAN: ClassVar[Color]
    MAGENTA: ClassVar[Color]
    ORANGE: ClassVar[Color]


Color.WHITE = Color(1.0, 1.0, 1.0, 1.0)
Color.BLACK = Color(0.0, 0.0, 0.0, 1.0)
Color.TRANSPARENT = Color(0.0, 0.0, 0.0, 0.0)
Color.RED = Color(1.0, 0.0, 0.0, 1.0)
Color.GREEN = Color(0.0, 1.0, 0.0, 1.0)
Color.BLUE = Color(0.0, 0.5, 1.0, 1.0)
Color.YELLOW = Color(1.0, 1.0, 0.0, 1.0)
Color.CYAN = Color(0.0, 1.0, 1.0, 1.0)
Color.MAGENTA = Color(1.0, 0.0, 1.0, 1.0)
Color.ORANGE = Color(1.0, 0.5, 0.0, 1.0)


class palette:
    """Common colors and color helpers.

    The names and values match ``rocketsim_vis::debug::palette``.
    """

    WHITE = Color.WHITE
    BLACK = Color.BLACK
    RED = Color.RED
    GREEN = Color.GREEN
    BLUE = Color.BLUE
    YELLOW = Color.YELLOW
    CYAN = Color.CYAN
    MAGENTA = Color.MAGENTA
    ORANGE = Color.ORANGE
    PURPLE = Color.rgb(0.6, 0.2, 0.9)
    LIME = Color.rgb(0.6, 1.0, 0.2)
    TEAM_BLUE = Color.rgb(0.15, 0.45, 1.0)
    TEAM_ORANGE = Color.rgb(1.0, 0.55, 0.1)
    BALL_WHITE = Color.WHITE
    GHOST = Color.rgba(1.0, 1.0, 1.0, 0.25)

    @staticmethod
    def team(blue: bool) -> Color:
        """Return the team blue color when ``blue`` is true."""

        return palette.TEAM_BLUE if blue else palette.TEAM_ORANGE

    @staticmethod
    def with_alpha(color: Color, alpha: float) -> Color:
        """Return ``color`` with a different alpha."""

        return color.with_alpha(alpha)

    @staticmethod
    def rainbow(turns: float) -> Color:
        """Return an opaque rainbow color for a hue in turns."""

        h = ((turns % 1.0) + 1.0) % 1.0 * 6.0
        c = 1.0
        x = c * (1.0 - abs((h % 2.0) - 1.0))
        index = int(h)
        if index == 0:
            return Color.rgb(c, x, 0.0)
        if index == 1:
            return Color.rgb(x, c, 0.0)
        if index == 2:
            return Color.rgb(0.0, c, x)
        if index == 3:
            return Color.rgb(0.0, x, c)
        if index == 4:
            return Color.rgb(x, 0.0, c)
        return Color.rgb(c, 0.0, x)


class DepthMode(str, Enum):
    """Depth handling for one item."""

    TEST = "test"
    ALWAYS = "always"
    XRAY = "xray"

    # Aliases that match the Rust variant names.
    Test = "test"
    Always = "always"
    Xray = "xray"


class TextAlign(str, Enum):
    """Horizontal label alignment."""

    LEFT = "left"
    CENTER = "center"
    RIGHT = "right"

    Left = "left"
    Center = "center"
    Right = "right"


@dataclass(frozen=True, slots=True)
class Width:
    """Explicit line or point width.

    ``unit`` is ``"px"`` for screen pixels or ``"world"`` for Unreal units.
    """

    value: float
    unit: str = "px"

    def to_native(self) -> tuple[str, float]:
        """Return ``(unit, value)`` for native conversion."""

        return (self.unit, self.value)

    @classmethod
    def pixels(cls, value: float) -> Width:
        """Create a width in screen pixels."""

        return cls(float(value), "px")

    @classmethod
    def world(cls, value: float) -> Width:
        """Create a width in Unreal units."""

        return cls(float(value), "world")

    Pixels = pixels
    World = world


def _vec3_tuple(value: Vec3Like) -> tuple[float, float, float]:
    """Convert a tuple, sequence, Vec3, or ``to_native`` value to a 3-tuple."""

    if not isinstance(value, (str, bytes, bytearray, Mapping)) and hasattr(
        value, "__iter__"
    ):
        values = tuple(float(component) for component in value)  # type: ignore[union-attr]
        if len(values) != 3:
            raise ValueError("a vector needs three components")
        return values  # type: ignore[return-value]
    if hasattr(value, "to_native"):
        return _vec3_tuple(cast(Any, value).to_native())
    if all(hasattr(value, axis) for axis in ("x", "y", "z")):
        return (
            float(cast(Any, value).x),
            float(cast(Any, value).y),
            float(cast(Any, value).z),
        )
    raise TypeError("expected a 3-element vector")


@dataclass(frozen=True, slots=True)
class Anchor:
    """A reference frame for a group or a line endpoint."""

    kind: str = "world"
    car_id: int | None = None
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)

    @classmethod
    def world(cls) -> Anchor:
        """Return the fixed world reference frame."""

        return cls("world")

    @classmethod
    def ball(cls, offset: Vec3Like = (0.0, 0.0, 0.0)) -> Anchor:
        """Return a ball anchor with a local offset."""

        return cls("ball", None, _vec3_tuple(offset))

    @classmethod
    def car(
        cls,
        car_id: int,
        offset: Vec3Like = (0.0, 0.0, 0.0),
    ) -> Anchor:
        """Return a car anchor for a stable car id."""

        return cls("car", int(car_id), _vec3_tuple(offset))

    World = world
    Ball = ball
    Car = car

    def to_native(self) -> dict[str, Any]:
        """Return a mapping for native conversion."""

        return {"kind": self.kind, "car_id": self.car_id, "offset": self.offset}


@dataclass(frozen=True, slots=True)
class Lifetime:
    """Expiry rule for a retained group."""

    kind: str = "persistent"
    value: float | int | None = None

    @classmethod
    def persistent(cls) -> Lifetime:
        """Keep the group until replacement or clear."""

        return cls("persistent")

    @classmethod
    def frame(cls) -> Lifetime:
        """Keep the group through the next simulation update."""

        return cls("frame")

    @classmethod
    def ticks(cls, count: int) -> Lifetime:
        """Expire after ``count`` simulation updates."""

        return cls("ticks", int(count))

    @classmethod
    def seconds(cls, seconds: float) -> Lifetime:
        """Expire after a number of wall-clock seconds."""

        return cls("seconds", float(seconds))

    Ticks = ticks
    Seconds = seconds

    def to_native(self) -> dict[str, Any]:
        """Return a mapping for native conversion."""

        return {"kind": self.kind, "value": self.value}


Lifetime.PERSISTENT = Lifetime.persistent()  # type: ignore[attr-defined]
Lifetime.Persistent = Lifetime.PERSISTENT  # type: ignore[attr-defined]
Lifetime.FRAME = Lifetime.frame()  # type: ignore[attr-defined]
Lifetime.Frame = Lifetime.FRAME  # type: ignore[attr-defined]


@dataclass(frozen=True, slots=True)
class GroupTransform:
    """Group placement in Unreal units.

    ``rotation`` is a row-major matrix. Apply scale, then rotation, then
    translation. The default is the identity transform.
    """

    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation: Mat3Like = IDENTITY_ROTATION
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)

    @classmethod
    def identity(cls) -> GroupTransform:
        """Return zero translation, identity rotation, and unit scale."""

        return cls()

    @classmethod
    def from_position(cls, position: Vec3Like) -> GroupTransform:
        """Return an identity rotation and scale with a translation."""

        return cls(_vec3_tuple(position))

    @classmethod
    def from_position_scale(
        cls,
        position: Vec3Like,
        scale: float,
    ) -> GroupTransform:
        """Return an identity rotation with a translation and uniform scale."""

        return cls(_vec3_tuple(position), IDENTITY_ROTATION, (scale, scale, scale))

    def to_native(self) -> dict[str, Any]:
        """Return a mapping for native conversion."""

        return {
            "position": self.position,
            "rotation": self.rotation,
            "scale": self.scale,
        }


@dataclass(frozen=True, slots=True)
class GroupOptions:
    """Visibility, anchor, transform, and lifetime for a group."""

    visible: bool = True
    anchor: Anchor = field(default_factory=Anchor.world)
    transform: GroupTransform = field(default_factory=GroupTransform.identity)
    lifetime: Lifetime = Lifetime.PERSISTENT  # type: ignore[attr-defined]


class BuiltinMesh(str, Enum):
    """Mesh identifiers that the viewer provides."""

    BALL = "@builtin/ball"
    PUCK = "@builtin/puck"
    CAR_OCTANE = "@builtin/car_octane"
    CAR_DOMINUS = "@builtin/car_dominus"
    CAR_BREAKOUT = "@builtin/car_breakout"
    CAR_MERC = "@builtin/car_merc"

    Ball = "@builtin/ball"
    Puck = "@builtin/puck"
    CarOctane = "@builtin/car_octane"
    CarDominus = "@builtin/car_dominus"
    CarBreakout = "@builtin/car_breakout"
    CarMerc = "@builtin/car_merc"

    @property
    def id(self) -> str:
        """Return the reserved identifier."""

        return self.value


class BuiltinTexture(str, Enum):
    """Texture identifiers that the viewer provides."""

    BALL = "@builtin/ball"
    CAR_BLUE = "@builtin/car_blue"
    CAR_ORANGE = "@builtin/car_orange"

    Ball = "@builtin/ball"
    CarBlue = "@builtin/car_blue"
    CarOrange = "@builtin/car_orange"

    @property
    def id(self) -> str:
        """Return the reserved identifier."""

        return self.value


MeshResource = _native.MeshResource
TextureResource = _native.TextureResource


# ---------------------------------------------------------------------------
# Snapshot records
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class ItemRecord:
    """One retained drawing item in a snapshot.

    ``kind`` is the Rust item variant, for example ``"Line"`` or ``"Instance"``.
    ``data`` holds the serialized fields for that variant.
    """

    kind: str
    data: Mapping[str, Any]

    @classmethod
    def _from_native(cls, value: Any) -> ItemRecord:
        if isinstance(value, Mapping) and len(value) == 1:
            kind, data = next(iter(value.items()))
            return cls(
                str(kind), data if isinstance(data, Mapping) else {"value": data}
            )
        return cls("Unknown", {"value": value})

    def __getitem__(self, key: str) -> Any:
        return self.data[key]

    def get(self, key: str, default: Any = None) -> Any:
        return self.data.get(key, default)


def _wrap_items(values: Sequence[Any]) -> tuple[ItemRecord, ...]:
    return tuple(ItemRecord._from_native(value) for value in values)


def _anchor_from_native(value: Any) -> Anchor:
    if value == "World":
        return Anchor.world()
    if isinstance(value, Mapping):
        if "Ball" in value:
            data = value["Ball"]
            offset = (
                data.get("offset", (0.0, 0.0, 0.0)) if isinstance(data, Mapping) else ()
            )
            return Anchor.ball(tuple(offset))
        if "Car" in value:
            data = value["Car"]
            if isinstance(data, Mapping):
                return Anchor.car(
                    int(data.get("car_id", 0)), tuple(data.get("offset", ()))
                )
        if "kind" in value:
            kind = str(value["kind"]).lower()
            offset = tuple(value.get("offset", (0.0, 0.0, 0.0)))
            if kind == "ball":
                return Anchor.ball(offset)
            if kind == "car":
                return Anchor.car(int(value.get("car_id", 0)), offset)
    return Anchor.world()


def _transform_from_native(value: Any) -> GroupTransform:
    if isinstance(value, Mapping):
        position = tuple(value.get("position", (0.0, 0.0, 0.0)))
        rotation = value.get("rotation", IDENTITY_ROTATION)
        scale = tuple(value.get("scale", (1.0, 1.0, 1.0)))
        return GroupTransform(
            cast(tuple[float, float, float], position),
            rotation,
            cast(tuple[float, float, float], scale),
        )
    return GroupTransform.identity()


def _lifetime_from_native(value: Any) -> Lifetime:
    if value == "Persistent":
        return Lifetime.PERSISTENT  # type: ignore[attr-defined]
    if value == "Frame":
        return Lifetime.FRAME  # type: ignore[attr-defined]
    if isinstance(value, Mapping):
        if "Ticks" in value:
            return Lifetime.ticks(int(value["Ticks"]))
        if "Seconds" in value:
            return Lifetime.seconds(float(value["Seconds"]))
        if "kind" in value:
            kind = str(value["kind"]).lower()
            raw = value.get("value")
            if kind == "ticks":
                return Lifetime.ticks(int(raw))
            if kind == "seconds":
                return Lifetime.seconds(float(raw))
            if kind == "frame":
                return Lifetime.FRAME  # type: ignore[attr-defined]
    return Lifetime.PERSISTENT  # type: ignore[attr-defined]


# ---------------------------------------------------------------------------
# Draw list and fluent items
# ---------------------------------------------------------------------------


class ItemRef:
    """A handle for one item in a :class:`Draw`.

    Styling methods change the native item directly and return this handle.
    """

    __slots__ = ("_draw", "index")

    def __init__(self, draw: Draw, index: int) -> None:
        self._draw = draw
        self.index = index

    def __repr__(self) -> str:
        return f"ItemRef(index={self.index})"

    def color(self, value: ColorLike) -> ItemRef:
        """Set the item color, fill, or instance tint."""

        self._draw._raw.set_color(self.index, value)
        return self

    def width(self, value: float | Width) -> ItemRef:
        """Set line or polyline width."""

        self._draw._raw.set_width(self.index, value)
        return self

    def width_px(self, value: float) -> ItemRef:
        """Set line or polyline width in screen pixels."""

        return self.width(Width.pixels(value))

    def width_world(self, value: float) -> ItemRef:
        """Set line or polyline width in Unreal units."""

        return self.width(Width.world(value))

    def depth(self, value: DepthMode | str | int) -> ItemRef:
        """Set the depth mode."""

        self._draw._raw.set_depth(self.index, value)
        return self

    def size_px(self, value: float) -> ItemRef:
        """Set point size in screen pixels."""

        self._draw._raw.set_point_size(self.index, Width.pixels(value))
        return self

    def size_world(self, value: float) -> ItemRef:
        """Set point size in Unreal units."""

        self._draw._raw.set_point_size(self.index, Width.world(value))
        return self

    def size(self, value: float) -> ItemRef:
        """Set label font size in viewer logical points."""

        self._draw._raw.set_label_size(self.index, float(value))
        return self

    def align(self, value: TextAlign | str) -> ItemRef:
        """Set label horizontal alignment."""

        self._draw._raw.set_label_align(self.index, value)
        return self

    def background(self, value: ColorLike | None) -> ItemRef:
        """Set a label background, or ``None`` for no background."""

        self._draw._raw.set_label_background(self.index, value)
        return self

    def start_anchor(self, value: Anchor | None) -> ItemRef:
        """Anchor the line start, or ``None`` to inherit the group anchor."""

        self._draw._raw.set_start_anchor(self.index, value)
        return self

    def end_anchor(self, value: Anchor | None) -> ItemRef:
        """Anchor the line end, or ``None`` to inherit the group anchor."""

        self._draw._raw.set_end_anchor(self.index, value)
        return self

    def closed(self, value: bool = True) -> ItemRef:
        """Set whether a polyline joins its last point to its first."""

        self._draw._raw.set_closed(self.index, bool(value))
        return self

    def fill(self, value: ColorLike) -> ItemRef:
        """Set the rectangle fill color."""

        self._draw._raw.set_color(self.index, value)
        return self

    def tint(self, value: ColorLike) -> ItemRef:
        """Set the instance color multiplier."""

        self._draw._raw.set_color(self.index, value)
        return self

    def border(self, color: ColorLike, width: float | Width = 1.0) -> ItemRef:
        """Set a rectangle border."""

        self._draw._raw.set_rect_border(self.index, color, width)
        return self

    def no_border(self) -> ItemRef:
        """Remove a rectangle border."""

        self._draw._raw.clear_rect_border(self.index)
        return self


class Draw:
    """An ordered list of drawing items for one group.

    The draw context supplies one of these objects. Methods append items and
    return an :class:`ItemRef` for optional fluent styling. Nothing reaches
    the renderer until the surrounding context exits without an error.
    """

    __slots__ = ("_raw",)

    def __init__(self, raw: Any | None = None) -> None:
        self._raw = _native.DrawList() if raw is None else raw

    @property
    def raw(self) -> Any:
        """Return the native draw list."""

        return self._raw

    def __len__(self) -> int:
        return len(self._raw)

    def is_empty(self) -> bool:
        """Return whether the drawing has no items."""

        return bool(self._raw.is_empty())

    def __getitem__(self, index: int) -> ItemRecord:
        return ItemRecord._from_native(self._raw[index])

    def __iter__(self) -> Iterator[ItemRecord]:
        return iter(self.items)

    def __repr__(self) -> str:
        return f"Draw(items={len(self)})"

    @property
    def items(self) -> tuple[ItemRecord, ...]:
        """Return the current items as read-only records."""

        return _wrap_items(self._raw.items())

    def estimated_bytes(self) -> int:
        """Return the native retained-byte estimate."""

        return self._raw.estimated_bytes()

    def clear(self) -> None:
        """Remove all items from this drawing."""

        self._raw.clear()

    def validate(self, group: str = "draw") -> None:
        """Validate the list with Rust submission rules."""

        self._raw.validate(group)

    def line(
        self,
        start: Vec3Like,
        end: Vec3Like,
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
        start_anchor: Anchor | None = None,
        end_anchor: Anchor | None = None,
    ) -> ItemRef:
        """Append a line between two group-local points."""

        index = self._raw.line(
            start,
            end,
            color=color,
            width=width,
            depth=depth,
            start_anchor=start_anchor,
            end_anchor=end_anchor,
        )
        return ItemRef(self, index)

    def anchored_line(
        self,
        start: Vec3Like,
        end: Vec3Like,
        anchors: tuple[Anchor, Anchor],
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append a line with a separate anchor for each endpoint."""

        index = self._raw.anchored_line(
            start,
            end,
            anchors,
            color=color,
            width=width,
            depth=depth,
        )
        return ItemRef(self, index)

    def polyline(
        self,
        points: Sequence[Vec3Like],
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
        closed: bool = False,
    ) -> ItemRef:
        """Append a connected line strip."""

        index = self._raw.polyline(
            points,
            color=color,
            width=width,
            depth=depth,
            closed=closed,
        )
        return ItemRef(self, index)

    def point(
        self,
        pos: Vec3Like,
        *,
        color: ColorLike = Color.WHITE,
        size: float | Width = 4.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append a square point sprite."""

        index = self._raw.point(pos, color=color, size=size, depth=depth)
        return ItemRef(self, index)

    def mesh(
        self,
        positions: Sequence[Vec3Like],
        colors: Sequence[ColorLike],
        indices: Sequence[int],
        *,
        normals: Sequence[Vec3Like] | None = None,
        uvs: Sequence[Sequence[float]] | None = None,
        texture: str | BuiltinTexture | None = None,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append an inline indexed triangle mesh."""

        index = self._raw.mesh(
            positions,
            colors,
            indices,
            normals=normals,
            uvs=uvs,
            texture=texture,
            depth=depth,
        )
        return ItemRef(self, index)

    def instance(
        self,
        mesh: str | BuiltinMesh,
        position: Vec3Like = (0.0, 0.0, 0.0),
        rotation: Mat3Like = IDENTITY_ROTATION,
        scale: Vec3Like = (1.0, 1.0, 1.0),
        *,
        tint: ColorLike = Color.WHITE,
        texture: str | BuiltinTexture | None = None,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append an instance of a reusable or built-in mesh."""

        index = self._raw.instance(
            mesh,
            position=position,
            rotation=rotation,
            scale=scale,
            tint=tint,
            texture=texture,
            depth=depth,
        )
        return ItemRef(self, index)

    def text_2d(
        self,
        pos: Sequence[float],
        text: str,
        *,
        size: float = 16.0,
        align: TextAlign | str = TextAlign.LEFT,
        color: ColorLike = Color.WHITE,
        bg: ColorLike | None = None,
    ) -> ItemRef:
        """Append a screen label at viewport fractions."""

        index = self._raw.label_screen(
            text,
            pos,
            size=size,
            align=align,
            color=color,
            bg=bg,
        )
        return ItemRef(self, index)

    def text_3d(
        self,
        pos: Vec3Like,
        text: str,
        *,
        size: float = 16.0,
        align: TextAlign | str = TextAlign.LEFT,
        color: ColorLike = Color.WHITE,
        bg: ColorLike | None = None,
    ) -> ItemRef:
        """Append a projected world label."""

        index = self._raw.label_world(
            text,
            pos,
            size=size,
            align=align,
            color=color,
            bg=bg,
        )
        return ItemRef(self, index)

    def label_screen(
        self,
        text: str,
        pos: Sequence[float],
        *,
        size: float = 16.0,
        align: TextAlign | str = TextAlign.LEFT,
        color: ColorLike = Color.WHITE,
        bg: ColorLike | None = None,
    ) -> ItemRef:
        """Append a screen label. This is the raw-helper argument order."""

        return self.text_2d(
            pos,
            text,
            size=size,
            align=align,
            color=color,
            bg=bg,
        )

    def label_world(
        self,
        text: str,
        pos: Vec3Like,
        *,
        size: float = 16.0,
        align: TextAlign | str = TextAlign.LEFT,
        color: ColorLike = Color.WHITE,
        bg: ColorLike | None = None,
    ) -> ItemRef:
        """Append a projected world label. This is the raw-helper argument order."""

        return self.text_3d(
            pos,
            text,
            size=size,
            align=align,
            color=color,
            bg=bg,
        )

    def rect(
        self,
        min: Sequence[float],
        max: Sequence[float],
        *,
        fill: ColorLike = Color.WHITE,
        border: tuple[ColorLike, float | Width] | None = None,
        texture: str | BuiltinTexture | None = None,
    ) -> ItemRef:
        """Append a screen rectangle using viewport fractions."""

        index = self._raw.rect(
            min,
            max,
            fill=fill,
            border=border,
            texture=texture,
        )
        return ItemRef(self, index)

    def box_edges(
        self,
        center: Vec3Like,
        half: Vec3Like,
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> tuple[ItemRef, ...]:
        """Append the 12 edges of an axis-aligned box."""

        indices = self._raw.box_edges(
            center,
            half,
            color=color,
            width=width,
            depth=depth,
        )
        return tuple(ItemRef(self, index) for index in indices)

    def box_solid(
        self,
        center: Vec3Like,
        half: Vec3Like,
        *,
        color: ColorLike = Color.WHITE,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append one solid axis-aligned box mesh."""

        index = self._raw.box_solid(center, half, color=color, depth=depth)
        return ItemRef(self, index)

    def circle(
        self,
        center: Vec3Like,
        radius: float,
        *,
        axis_u: Vec3Like = (1.0, 0.0, 0.0),
        axis_v: Vec3Like = (0.0, 1.0, 0.0),
        segments: int = 32,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append a closed circle polyline."""

        index = self._raw.circle(
            center,
            radius,
            axis_u=axis_u,
            axis_v=axis_v,
            segments=segments,
            color=color,
            width=width,
            depth=depth,
        )
        return ItemRef(self, index)

    def sphere_lines(
        self,
        center: Vec3Like,
        radius: float,
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> tuple[ItemRef, ...]:
        """Append a wireframe sphere made from three great circles."""

        indices = self._raw.sphere_lines(
            center,
            radius,
            color=color,
            width=width,
            depth=depth,
        )
        return tuple(ItemRef(self, index) for index in indices)

    def sphere_solid(
        self,
        center: Vec3Like,
        radius: float,
        *,
        color: ColorLike = Color.WHITE,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> ItemRef:
        """Append one solid sphere mesh."""

        index = self._raw.sphere_solid(center, radius, color=color, depth=depth)
        return ItemRef(self, index)

    def arrow(
        self,
        start: Vec3Like,
        end: Vec3Like,
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> tuple[ItemRef, ...]:
        """Append an arrow shaft and wireframe head."""

        indices = self._raw.arrow(
            start,
            end,
            color=color,
            width=width,
            depth=depth,
        )
        return tuple(ItemRef(self, index) for index in indices)

    def grid(
        self,
        origin: Vec3Like,
        extent: float,
        step: float,
        *,
        color: ColorLike = Color.WHITE,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> tuple[ItemRef, ...]:
        """Append an XY grid at the origin Z position."""

        indices = self._raw.grid(
            origin,
            extent,
            step,
            color=color,
            width=width,
            depth=depth,
        )
        return tuple(ItemRef(self, index) for index in indices)

    def axes(
        self,
        origin: Vec3Like,
        length: float,
        *,
        width: float | Width = 2.0,
        depth: DepthMode | str | int = DepthMode.TEST,
    ) -> tuple[ItemRef, ...]:
        """Append an RGB axes triad."""

        indices = self._raw.axes(origin, length, width=width, depth=depth)
        return tuple(ItemRef(self, index) for index in indices)


DrawList = _native.DrawList


# ---------------------------------------------------------------------------
# Handles
# ---------------------------------------------------------------------------


class GroupHandle:
    """A live handle for one named group."""

    __slots__ = ("_name", "_renderer")

    def __init__(self, renderer: DebugRenderer, name: str) -> None:
        self._renderer = renderer
        self._name = name

    def __repr__(self) -> str:
        return f"GroupHandle({self._name!r})"

    @property
    def name(self) -> str:
        """Return the group name."""

        return self._name

    def draw(
        self,
        options: GroupOptions | None = None,
        *,
        visible: bool = True,
        anchor: Anchor | None = None,
        transform: GroupTransform | None = None,
        lifetime: Lifetime | str | None = None,
    ) -> _DrawContext:
        """Return a context that replaces this group on success."""

        return self._renderer.draw_group(
            self._name,
            options,
            visible=visible,
            anchor=anchor,
            transform=transform,
            lifetime=lifetime,
        )

    def replace(
        self,
        draw: Draw | Any | None = None,
        options: GroupOptions | None = None,
        *,
        visible: bool = True,
        anchor: Anchor | None = None,
        transform: GroupTransform | None = None,
        lifetime: Lifetime | str | None = None,
    ) -> int:
        """Replace this group and return the new revision."""

        return self._renderer.replace_group(
            self._name,
            draw,
            options,
            visible=visible,
            anchor=anchor,
            transform=transform,
            lifetime=lifetime,
        )

    def clear(self) -> bool:
        """Remove this group. Return ``True`` when it existed."""

        return cast(bool, self._renderer._raw.clear_group(self._name))

    def set_visible(self, visible: bool) -> None:
        """Set visibility without restarting the group lifetime."""

        self._renderer._raw.set_group_visible(self._name, bool(visible))

    def set_transform(
        self,
        transform: GroupTransform | None = None,
        *,
        position: Vec3Like | None = None,
        rotation: Mat3Like | None = None,
        scale: Vec3Like | None = None,
    ) -> None:
        """Set the group transform without restarting its lifetime."""

        self._renderer.set_group_transform(
            self._name,
            transform,
            position=position,
            rotation=rotation,
            scale=scale,
        )

    def set_anchor(self, anchor: Anchor) -> None:
        """Set the group anchor without restarting its lifetime."""

        self._renderer._raw.set_group_anchor(self._name, anchor)


class MeshHandle:
    """A live handle for one reusable mesh id."""

    __slots__ = ("_id", "_renderer")

    def __init__(self, renderer: DebugRenderer, mesh_id: str) -> None:
        self._renderer = renderer
        self._id = mesh_id

    def __repr__(self) -> str:
        return f"MeshHandle({self._id!r})"

    @property
    def id(self) -> str:
        """Return the mesh id."""

        return self._id

    def insert(self, resource: MeshResource) -> int:
        """Insert or replace this mesh resource."""

        if not isinstance(resource, _native.MeshResource):
            raise TypeError("insert needs a MeshResource")
        if resource.id != self._id:
            raise DebugInvalidNameError(
                f"resource id {resource.id!r} does not match handle {self._id!r}"
            )
        return cast(int, self._renderer._raw.insert_mesh(resource))

    def remove(self) -> bool:
        """Remove this mesh. Return ``True`` when it existed."""

        return cast(bool, self._renderer._raw.remove_mesh(self._id))


class TextureHandle:
    """A live handle for one reusable texture id."""

    __slots__ = ("_id", "_renderer")

    def __init__(self, renderer: DebugRenderer, texture_id: str) -> None:
        self._renderer = renderer
        self._id = texture_id

    def __repr__(self) -> str:
        return f"TextureHandle({self._id!r})"

    @property
    def id(self) -> str:
        """Return the texture id."""

        return self._id

    def insert(self, resource: TextureResource) -> int:
        """Insert or replace this texture resource."""

        if not isinstance(resource, _native.TextureResource):
            raise TypeError("insert needs a TextureResource")
        if resource.id != self._id:
            raise DebugInvalidNameError(
                f"resource id {resource.id!r} does not match handle {self._id!r}"
            )
        return cast(int, self._renderer._raw.insert_texture(resource))

    def remove(self) -> bool:
        """Remove this texture. Return ``True`` when it existed."""

        return cast(bool, self._renderer._raw.remove_texture(self._id))


class ItemHandle:
    """A handle for one item at a captured group geometry revision."""

    __slots__ = ("_raw",)

    def __init__(self, raw: Any) -> None:
        self._raw = raw

    def __repr__(self) -> str:
        return f"ItemHandle(group={self.group!r}, index={self.index})"

    @property
    def group(self) -> str:
        """Return the group name."""

        return cast(str, self._raw.group)

    @property
    def index(self) -> int:
        """Return the item index."""

        return cast(int, self._raw.index)

    def set(self, draw: Draw | Any, index: int = 0) -> None:
        """Replace this item from one item of ``draw``.

        The group lifetime is preserved. Raises :class:`DebugStaleHandleError`
        when the group geometry changed after this handle was created.
        """

        self._raw.set(_ensure_draw(draw), index)

    def remove(self) -> None:
        """Remove this item. Raises :class:`DebugStaleHandleError` when stale."""

        self._raw.remove()


# ---------------------------------------------------------------------------
# Snapshot wrappers
# ---------------------------------------------------------------------------


class DebugGroup:
    """A read-only retained group from a :class:`DebugScene`."""

    __slots__ = ("_raw",)

    def __init__(self, raw: Any) -> None:
        self._raw = raw

    def __repr__(self) -> str:
        return (
            f"DebugGroup(name={self.name!r}, items={len(self)}, "
            f"revision={self.revision})"
        )

    def __len__(self) -> int:
        return cast(int, len(self._raw))

    @property
    def name(self) -> str:
        """Return the group name."""

        return cast(str, self._raw.name)

    @property
    def visible(self) -> bool:
        """Return whether the group is visible."""

        return cast(bool, self._raw.visible)

    @property
    def revision(self) -> int:
        """Return the group revision."""

        return cast(int, self._raw.revision)

    @property
    def geometry_revision(self) -> int:
        """Return the revision of the item geometry."""

        return cast(int, self._raw.geometry_revision)

    @property
    def expires_tick(self) -> int | None:
        """Return the absolute tick deadline, if present."""

        return cast(int | None, self._raw.expires_tick)

    @property
    def expires_at_ms(self) -> int | None:
        """Return the absolute Unix-millisecond deadline, if present."""

        return cast(int | None, self._raw.expires_at_ms)

    @property
    def anchor(self) -> Anchor:
        """Return the group anchor."""

        return _anchor_from_native(self._raw.anchor)

    @property
    def transform(self) -> GroupTransform:
        """Return the group transform."""

        return _transform_from_native(self._raw.transform)

    @property
    def lifetime(self) -> Lifetime:
        """Return the group lifetime."""

        return _lifetime_from_native(self._raw.lifetime)

    @property
    def items_count(self) -> int:
        """Return the number of items."""

        return cast(int, self._raw.items_count)

    @property
    def items(self) -> tuple[ItemRecord, ...]:
        """Return the items as read-only records."""

        return _wrap_items(self._raw.items())

    def item(self, index: int) -> ItemRecord | None:
        """Return one item, or ``None`` when the index is out of range."""

        value = self._raw.item(index)
        return None if value is None else ItemRecord._from_native(value)

    def estimated_bytes(self) -> int:
        """Return the native retained-byte estimate."""

        return cast(int, self._raw.estimated_bytes())

    def to_dict(self) -> dict[str, Any]:
        """Return the raw serialized group data."""

        return cast(dict[str, Any], self._raw.to_dict())


class DebugScene:
    """An immutable retained-scene snapshot.

    The native snapshot holds one ``Arc<DebugScene>``. Reading or polling this
    object does not copy group geometry.
    """

    __slots__ = ("_raw",)

    def __init__(self) -> None:
        self._raw = _native.DebugScene()

    @classmethod
    def _from_native(cls, raw: Any) -> DebugScene:
        """Wrap a native scene. Transport code uses this method."""

        if isinstance(raw, cls):
            return raw
        if not isinstance(raw, _native.DebugScene):
            raise TypeError("_from_native needs a native DebugScene")
        scene = cls.__new__(cls)
        scene._raw = raw
        return scene

    @property
    def raw(self) -> Any:
        """Return the native scene."""

        return self._raw

    def __repr__(self) -> str:
        return (
            f"DebugScene(revision={self.revision}, groups={self.group_count()}, "
            f"meshes={len(self.meshes)}, textures={len(self.textures)})"
        )

    def __len__(self) -> int:
        return self.group_count()

    def __getitem__(self, name: str) -> DebugGroup:
        group = self.get_group(name)
        if group is None:
            raise KeyError(name)
        return group

    def __iter__(self) -> Iterator[str]:
        return iter(self.group_names())

    @property
    def revision(self) -> int:
        """Return the global scene revision."""

        return cast(int, self._raw.revision)

    @property
    def is_empty(self) -> bool:
        """Return whether groups and resources are all empty."""

        return cast(bool, self._raw.is_empty)

    def group_count(self) -> int:
        """Return the number of named groups."""

        return cast(int, self._raw.group_count())

    def total_items(self) -> int:
        """Return the total number of items across groups."""

        return cast(int, self._raw.total_items())

    def estimated_bytes(self) -> int:
        """Return the native retained-byte estimate."""

        return cast(int, self._raw.estimated_bytes())

    def is_same(self, other: DebugScene) -> bool:
        """Return whether both wrappers share one native scene."""

        if not isinstance(other, DebugScene):
            return False
        return cast(bool, self._raw.is_same(other._raw))

    def group_names(self) -> tuple[str, ...]:
        """Return the group names."""

        return tuple(self._raw.group_names())

    def mesh_ids(self) -> tuple[str, ...]:
        """Return the mesh ids."""

        return tuple(self._raw.mesh_ids())

    def texture_ids(self) -> tuple[str, ...]:
        """Return the texture ids."""

        return tuple(self._raw.texture_ids())

    @property
    def groups(self) -> Mapping[str, DebugGroup]:
        """Return groups keyed by name."""

        return MappingProxyType(
            {
                name: DebugGroup(raw)
                for name, raw in cast(dict[str, Any], self._raw.groups()).items()
            }
        )

    @property
    def meshes(self) -> Mapping[str, MeshResource]:
        """Return reusable meshes keyed by id."""

        return MappingProxyType(cast(dict[str, MeshResource], self._raw.meshes()))

    @property
    def textures(self) -> Mapping[str, TextureResource]:
        """Return reusable textures keyed by id."""

        return MappingProxyType(cast(dict[str, TextureResource], self._raw.textures()))

    def get_group(self, name: str) -> DebugGroup | None:
        """Return one group, or ``None`` when it is absent."""

        raw = self._raw.get_group(name)
        return None if raw is None else DebugGroup(raw)

    def get_mesh(self, mesh_id: str) -> MeshResource | None:
        """Return one mesh, or ``None`` when it is absent."""

        return cast(MeshResource | None, self._raw.get_mesh(mesh_id))

    def get_texture(self, texture_id: str) -> TextureResource | None:
        """Return one texture, or ``None`` when it is absent."""

        return cast(TextureResource | None, self._raw.get_texture(texture_id))

    def to_dict(self) -> dict[str, Any]:
        """Return the raw serialized scene data."""

        return cast(dict[str, Any], self._raw.to_dict())


# ---------------------------------------------------------------------------
# Draw context
# ---------------------------------------------------------------------------


class _DrawContext:
    """Context manager that commits a drawing only on a clean exit."""

    __slots__ = (
        "_draw",
        "_entered",
        "_exited",
        "_frame",
        "_name",
        "_options",
        "_renderer",
        "revision",
    )

    def __init__(
        self,
        renderer: DebugRenderer,
        name: str,
        options: Mapping[str, Any],
        *,
        frame: bool = False,
    ) -> None:
        self._renderer = renderer
        self._name = name
        self._options = dict(options)
        self._frame = frame
        self._draw: Draw | None = None
        self._entered = False
        self._exited = False
        self.revision: int | None = None

    def __enter__(self) -> Draw:
        if self._entered:
            raise RuntimeError("draw context has already been entered")
        self._entered = True
        self._draw = Draw()
        return self._draw

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> bool:
        if self._exited:
            raise RuntimeError("draw context has already exited")
        self._exited = True
        if exc_type is not None:
            return False
        if self._draw is None:
            raise RuntimeError("draw context was not entered")
        if self._frame:
            self.revision = cast(
                int, self._renderer._raw.replace_frame(self._draw._raw)
            )
        else:
            self.revision = cast(
                int,
                self._renderer._raw.replace_group(
                    self._name,
                    self._draw._raw,
                    **self._options,
                ),
            )
        return False

    @property
    def draw(self) -> Draw | None:
        """Return the drawing after the context is entered."""

        return self._draw


# ---------------------------------------------------------------------------
# Renderer wrapper
# ---------------------------------------------------------------------------


def _ensure_draw(draw: Draw | Any | None) -> Any:
    if draw is None:
        return _native.DrawList()
    if isinstance(draw, Draw):
        return draw._raw
    if isinstance(draw, _native.DrawList):
        return draw
    raise TypeError("expected a Draw, a native DrawList, or None")


def _options(
    *,
    visible: bool = True,
    anchor: Anchor | None = None,
    transform: GroupTransform | None = None,
    lifetime: Lifetime | str | None = None,
    options: GroupOptions | None = None,
) -> dict[str, Any]:
    if options is not None:
        return {
            "visible": bool(options.visible),
            "anchor": options.anchor,
            "transform": options.transform,
            "lifetime": options.lifetime,
        }
    return {
        "visible": bool(visible),
        "anchor": anchor,
        "transform": transform,
        "lifetime": lifetime,
    }


class DebugRenderer:
    """A handle for retained debug drawings.

    ``DebugRenderer()`` creates a detached renderer. Transport code wraps an
    attached renderer with :meth:`_from_native`.
    """

    __slots__ = ("_raw",)

    def __init__(self) -> None:
        self._raw = _native.DebugRenderer()

    @classmethod
    def _from_native(cls, raw: Any) -> DebugRenderer:
        """Wrap a native renderer. Transport code uses this method."""

        if isinstance(raw, cls):
            return raw
        if not isinstance(raw, _native.DebugRenderer):
            raise TypeError("_from_native needs a native DebugRenderer")
        renderer = cls.__new__(cls)
        renderer._raw = raw
        return renderer

    @property
    def raw(self) -> Any:
        """Return the native renderer."""

        return self._raw

    def __repr__(self) -> str:
        return f"DebugRenderer(tick={self.current_tick}, groups={self.group_count()})"

    @property
    def current_tick(self) -> int:
        """Return the update count used for tick lifetimes."""

        return cast(int, self._raw.current_tick)

    def advance_tick(self) -> None:
        """Advance the detached renderer tick by one."""

        self._raw.advance_tick()

    def prune_expired(self) -> int:
        """Remove expired groups now and return the number removed."""

        return cast(int, self._raw.prune_expired())

    def group_count(self) -> int:
        """Return the group count after pruning expired groups."""

        return cast(int, self._raw.group_count())

    def group(self, name: str) -> GroupHandle:
        """Return a live handle for one group name."""

        return GroupHandle(self, name)

    def mesh(self, mesh_id: str) -> MeshHandle:
        """Return a live handle for one mesh id."""

        return MeshHandle(self, mesh_id)

    def texture(self, texture_id: str) -> TextureHandle:
        """Return a live handle for one texture id."""

        return TextureHandle(self, texture_id)

    def item(self, group: str, index: int) -> ItemHandle:
        """Return an item handle at the current group geometry revision."""

        return ItemHandle(self._raw.item(group, int(index)))

    def draw_group(
        self,
        name: str,
        options: GroupOptions | None = None,
        *,
        visible: bool = True,
        anchor: Anchor | None = None,
        transform: GroupTransform | None = None,
        lifetime: Lifetime | str | None = None,
    ) -> _DrawContext:
        """Return a context that replaces ``name`` when the body succeeds."""

        return _DrawContext(
            self,
            name,
            _options(
                visible=visible,
                anchor=anchor,
                transform=transform,
                lifetime=lifetime,
                options=options,
            ),
        )

    def draw_frame(self) -> _DrawContext:
        """Return a context that replaces the frame-scoped drawing."""

        return _DrawContext(self, FRAME_GROUP, {}, frame=True)

    def replace_group(
        self,
        name: str,
        draw: Draw | Any | None = None,
        options: GroupOptions | None = None,
        *,
        visible: bool = True,
        anchor: Anchor | None = None,
        transform: GroupTransform | None = None,
        lifetime: Lifetime | str | None = None,
    ) -> int:
        """Replace or create a group and return the new revision."""

        return cast(
            int,
            self._raw.replace_group(
                name,
                _ensure_draw(draw),
                **_options(
                    visible=visible,
                    anchor=anchor,
                    transform=transform,
                    lifetime=lifetime,
                    options=options,
                ),
            ),
        )

    def replace_frame(self, draw: Draw | Any | None = None) -> int:
        """Replace the frame-scoped drawing and return the new revision."""

        return cast(int, self._raw.replace_frame(_ensure_draw(draw)))

    def clear_group(self, name: str) -> bool:
        """Remove one group. Return ``True`` when it existed."""

        return cast(bool, self._raw.clear_group(name))

    def clear_all(self) -> None:
        """Remove all groups, meshes, and textures."""

        self._raw.clear_all()

    def clear_groups(self) -> None:
        """Remove all groups and keep reusable resources."""

        self._raw.clear_groups()

    def set_group_visible(self, name: str, visible: bool) -> None:
        """Set visibility without restarting the group lifetime."""

        self._raw.set_group_visible(name, bool(visible))

    def set_group_transform(
        self,
        name: str,
        transform: GroupTransform | None = None,
        *,
        position: Vec3Like | None = None,
        rotation: Mat3Like | None = None,
        scale: Vec3Like | None = None,
    ) -> None:
        """Set a group transform without restarting its lifetime."""

        if transform is None:
            transform = GroupTransform(
                (0.0, 0.0, 0.0) if position is None else _vec3_tuple(position),
                IDENTITY_ROTATION if rotation is None else rotation,
                (1.0, 1.0, 1.0) if scale is None else _vec3_tuple(scale),
            )
        self._raw.set_group_transform(name, transform)

    def set_group_anchor(self, name: str, anchor: Anchor) -> None:
        """Set a group anchor without restarting its lifetime."""

        self._raw.set_group_anchor(name, anchor)

    def insert_mesh(self, resource: MeshResource) -> int:
        """Insert or replace a reusable mesh."""

        if not isinstance(resource, _native.MeshResource):
            raise TypeError("insert_mesh needs a MeshResource")
        return cast(int, self._raw.insert_mesh(resource))

    def remove_mesh(self, mesh_id: str) -> bool:
        """Remove a mesh. Raises :class:`DebugResourceInUseError` while used."""

        return cast(bool, self._raw.remove_mesh(mesh_id))

    def insert_texture(self, resource: TextureResource) -> int:
        """Insert or replace a reusable texture."""

        if not isinstance(resource, _native.TextureResource):
            raise TypeError("insert_texture needs a TextureResource")
        return cast(int, self._raw.insert_texture(resource))

    def remove_texture(self, texture_id: str) -> bool:
        """Remove a texture. Raises :class:`DebugResourceInUseError` while used."""

        return cast(bool, self._raw.remove_texture(texture_id))

    def snapshot(self) -> DebugScene:
        """Return the current retained scene.

        The wrapper shares the native ``Arc`` scene. Repeated polls with no
        scene change reuse the same native allocation.
        """

        return DebugScene._from_native(self._raw.snapshot())


__all__ = [
    "FRAME_GROUP",
    "IDENTITY_ROTATION",
    "MAX_DEBUG_BYTES",
    "MAX_GROUPS",
    "MAX_ITEMS_PER_GROUP",
    "MAX_MESHES",
    "MAX_MESH_INDICES",
    "MAX_MESH_VERTICES",
    "MAX_NAME_LEN",
    "MAX_POLYLINE_POINTS",
    "MAX_TEXTURES",
    "MAX_TEXTURE_BYTES",
    "MAX_TEXTURE_DIM",
    "MAX_TEXT_LEN",
    "MAX_TOTAL_ITEMS",
    "Anchor",
    "BuiltinMesh",
    "BuiltinTexture",
    "Color",
    "DebugError",
    "DebugGroup",
    "DebugInvalidNameError",
    "DebugNotFoundError",
    "DebugPayloadTooLargeError",
    "DebugRenderer",
    "DebugResourceInUseError",
    "DebugScene",
    "DebugStaleHandleError",
    "DebugValidationError",
    "DepthMode",
    "Draw",
    "DrawList",
    "GroupHandle",
    "GroupOptions",
    "GroupTransform",
    "ItemHandle",
    "ItemRecord",
    "ItemRef",
    "Lifetime",
    "Mat3",
    "MeshHandle",
    "MeshResource",
    "TextAlign",
    "TextureHandle",
    "TextureResource",
    "Vec3",
    "Width",
    "palette",
]
