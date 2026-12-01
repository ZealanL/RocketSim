//! Python bindings for the retained debug renderer.
//!
//! The native classes in this module are private building blocks. The public
//! Python API lives in `rocketsim.vis.debug`. Transport code can construct
//! [`PyDebugRenderer`] and [`PyDebugScene`] from Rust values and pass them to
//! the Python wrappers through their `_from_native` class methods.
//!
//! Submissions validate through `rocketsim_vis::debug`. A draw context in
//! Python commits only after its body completes without an error.

use std::sync::Arc;

use pyo3::{
    Py, PyAny, PyResult, create_exception,
    exceptions::{PyException, PyIndexError, PyTypeError, PyValueError},
    prelude::*,
    types::{PyBytes, PyDict, PyList},
};
use rocketsim_vis::debug::{
    Anchor, Color, DebugError as CoreDebugError, DebugGroup, DebugItem, DebugRenderer, DebugScene,
    DepthMode, DrawList, GroupOptions, GroupTransform, ItemHandle as CoreItemHandle, Lifetime,
    MAX_DEBUG_BYTES, MAX_GROUPS, MAX_ITEMS_PER_GROUP, MAX_MESH_INDICES, MAX_MESH_VERTICES,
    MAX_MESHES, MAX_NAME_LEN, MAX_POLYLINE_POINTS, MAX_TEXT_LEN, MAX_TEXTURE_BYTES,
    MAX_TEXTURE_DIM, MAX_TEXTURES, MAX_TOTAL_ITEMS, MeshResource, RectBorder, TextAlign,
    TextureResource, Width,
};

create_exception!(
    rocketsim._native,
    DebugError,
    PyException,
    "Base error for debug submissions."
);
create_exception!(rocketsim._native, DebugValidationError, DebugError);
create_exception!(rocketsim._native, DebugInvalidNameError, DebugError);
create_exception!(rocketsim._native, DebugNotFoundError, DebugError);
create_exception!(rocketsim._native, DebugResourceInUseError, DebugError);
create_exception!(rocketsim._native, DebugStaleHandleError, DebugError);
create_exception!(rocketsim._native, DebugPayloadTooLargeError, DebugError);

/// Group name reserved for frame-scoped drawings.
const FRAME_GROUP: &str = "debug/frame";

fn map_debug_err(error: CoreDebugError) -> PyErr {
    let message = error.to_string();
    match &error {
        CoreDebugError::InvalidName(_)
        | CoreDebugError::ReservedResourceId(_)
        | CoreDebugError::ResourceIdMismatch { .. } => DebugInvalidNameError::new_err(message),
        CoreDebugError::GroupNotFound(_)
        | CoreDebugError::MeshNotFound(_)
        | CoreDebugError::TextureNotFound(_) => DebugNotFoundError::new_err(message),
        CoreDebugError::ResourceInUse(_) => DebugResourceInUseError::new_err(message),
        CoreDebugError::StaleHandle => DebugStaleHandleError::new_err(message),
        CoreDebugError::PayloadTooLarge { .. } => DebugPayloadTooLargeError::new_err(message),
        _ => DebugValidationError::new_err(message),
    }
}

// ---------------------------------------------------------------------------
// Value extraction helpers
// ---------------------------------------------------------------------------

fn sequence_values<'py>(value: &Bound<'py, PyAny>) -> PyResult<Vec<Bound<'py, PyAny>>> {
    let mut values = Vec::new();
    for item in value.try_iter()? {
        values.push(item?);
    }
    Ok(values)
}

fn as_f32(value: &Bound<'_, PyAny>, what: &str) -> PyResult<f32> {
    value
        .extract::<f32>()
        .map_err(|_| PyTypeError::new_err(format!("{what} must be a number")))
}

fn as_u32(value: &Bound<'_, PyAny>, what: &str) -> PyResult<u32> {
    value
        .extract::<u32>()
        .map_err(|_| PyTypeError::new_err(format!("{what} must be a non-negative integer")))
}

fn get_f32(value: &Bound<'_, PyAny>, name: &str) -> Option<f32> {
    value.getattr(name).ok()?.extract::<f32>().ok()
}

fn get_u32(value: &Bound<'_, PyAny>, name: &str) -> Option<u32> {
    value.getattr(name).ok()?.extract::<u32>().ok()
}

fn get_str(value: &Bound<'_, PyAny>, name: &str) -> Option<String> {
    value.getattr(name).ok()?.extract::<String>().ok()
}

fn dict_get<'py>(dict: &Bound<'py, PyDict>, key: &str) -> Option<Bound<'py, PyAny>> {
    dict.get_item(key).ok().flatten()
}

/// Return a lower-case value or name for a string-like Python object.
fn value_key(value: &Bound<'_, PyAny>, what: &str) -> PyResult<String> {
    if let Some(text) = get_str(value, "value") {
        return Ok(text.to_ascii_lowercase());
    }
    if let Ok(text) = value.extract::<String>() {
        return Ok(text.to_ascii_lowercase());
    }
    if let Some(text) = get_str(value, "name") {
        return Ok(text.to_ascii_lowercase());
    }
    Err(PyTypeError::new_err(format!(
        "{what} must be a string or an enum"
    )))
}

fn vec2_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<[f32; 2]> {
    if let Ok(items) = sequence_values(value)
        && items.len() == 2
        && let (Ok(x), Ok(y)) = (items[0].extract::<f32>(), items[1].extract::<f32>())
    {
        return Ok([x, y]);
    }
    if let Ok(dict) = value.cast::<PyDict>()
        && let (Some(x), Some(y)) = (dict_get(dict, "x"), dict_get(dict, "y"))
    {
        return Ok([as_f32(&x, "x")?, as_f32(&y, "y")?]);
    }
    if let (Some(x), Some(y)) = (get_f32(value, "x"), get_f32(value, "y")) {
        return Ok([x, y]);
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return vec2_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err("expected a 2-element vector"))
}

fn vec2(value: &Bound<'_, PyAny>) -> PyResult<[f32; 2]> {
    vec2_depth(value, 0)
}

fn vec3_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<[f32; 3]> {
    if let Ok(items) = sequence_values(value)
        && items.len() == 3
        && let (Ok(x), Ok(y), Ok(z)) = (
            items[0].extract::<f32>(),
            items[1].extract::<f32>(),
            items[2].extract::<f32>(),
        )
    {
        return Ok([x, y, z]);
    }
    if let Ok(dict) = value.cast::<PyDict>()
        && let (Some(x), Some(y), Some(z)) = (
            dict_get(dict, "x"),
            dict_get(dict, "y"),
            dict_get(dict, "z"),
        )
    {
        return Ok([as_f32(&x, "x")?, as_f32(&y, "y")?, as_f32(&z, "z")?]);
    }
    if let (Some(x), Some(y), Some(z)) = (
        get_f32(value, "x"),
        get_f32(value, "y"),
        get_f32(value, "z"),
    ) {
        return Ok([x, y, z]);
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return vec3_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err("expected a 3-element vector"))
}

fn vec3(value: &Bound<'_, PyAny>) -> PyResult<[f32; 3]> {
    vec3_depth(value, 0)
}

fn vec3_list(value: &Bound<'_, PyAny>) -> PyResult<Vec<[f32; 3]>> {
    let mut out = Vec::new();
    for item in value.try_iter()? {
        out.push(vec3(&item?)?);
    }
    Ok(out)
}

fn vec2_list(value: &Bound<'_, PyAny>) -> PyResult<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for item in value.try_iter()? {
        out.push(vec2(&item?)?);
    }
    Ok(out)
}

fn u32_list(value: &Bound<'_, PyAny>) -> PyResult<Vec<u32>> {
    let mut out = Vec::new();
    for item in value.try_iter()? {
        out.push(as_u32(&item?, "index")?);
    }
    Ok(out)
}

const IDENTITY_ROTATION: [[f32; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn transpose3(matrix: [[f32; 3]; 3]) -> [[f32; 3]; 3] {
    [
        [matrix[0][0], matrix[1][0], matrix[2][0]],
        [matrix[0][1], matrix[1][1], matrix[2][1]],
        [matrix[0][2], matrix[1][2], matrix[2][2]],
    ]
}

fn three_rows(value: &Bound<'_, PyAny>) -> PyResult<Option<[[f32; 3]; 3]>> {
    if let Ok(flat) = value.extract::<[f32; 9]>() {
        return Ok(Some([
            [flat[0], flat[1], flat[2]],
            [flat[3], flat[4], flat[5]],
            [flat[6], flat[7], flat[8]],
        ]));
    }
    if let Ok(rows) = value.extract::<[[f32; 3]; 3]>() {
        return Ok(Some(rows));
    }
    if let Ok(items) = sequence_values(value) {
        if items.len() == 9 {
            let mut values = [0.0f32; 9];
            for (index, item) in items.iter().enumerate() {
                values[index] = as_f32(item, "matrix element")?;
            }
            return Ok(Some([
                [values[0], values[1], values[2]],
                [values[3], values[4], values[5]],
                [values[6], values[7], values[8]],
            ]));
        }
        if items.len() == 3 {
            let mut rows = IDENTITY_ROTATION;
            for (index, item) in items.iter().enumerate() {
                match vec3(item) {
                    Ok(row) => rows[index] = row,
                    Err(_) => return Ok(None),
                }
            }
            return Ok(Some(rows));
        }
    }
    Ok(None)
}

fn mat3_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<[[f32; 3]; 3]> {
    // The core `_types.Mat3` stores column vectors. The debug API stores rows.
    if let (Ok(x_axis), Ok(y_axis), Ok(z_axis)) = (
        value.getattr("x_axis"),
        value.getattr("y_axis"),
        value.getattr("z_axis"),
    ) {
        let columns = [vec3(&x_axis)?, vec3(&y_axis)?, vec3(&z_axis)?];
        return Ok([
            [columns[0][0], columns[1][0], columns[2][0]],
            [columns[0][1], columns[1][1], columns[2][1]],
            [columns[0][2], columns[1][2], columns[2][2]],
        ]);
    }
    if let Ok(rows) = value.getattr("rows")
        && let Some(rows) = three_rows(&rows)?
    {
        return Ok(rows);
    }
    if let Ok(columns) = value.getattr("columns")
        && let Some(columns) = three_rows(&columns)?
    {
        return Ok(transpose3(columns));
    }
    if let Some(rows) = three_rows(value)? {
        return Ok(rows);
    }
    if let Ok(matrix) = value.getattr("matrix")
        && let Some(rows) = three_rows(&matrix)?
    {
        return Ok(rows);
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        if let Some(rows) = dict_get(dict, "rows")
            && let Some(rows) = three_rows(&rows)?
        {
            return Ok(rows);
        }
        if let Some(columns) = dict_get(dict, "columns")
            && let Some(columns) = three_rows(&columns)?
        {
            return Ok(transpose3(columns));
        }
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return mat3_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err("expected a 3 by 3 matrix"))
}

fn mat3(value: &Bound<'_, PyAny>) -> PyResult<[[f32; 3]; 3]> {
    mat3_depth(value, 0)
}

fn color_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<Color> {
    if let Ok(values) = value.extract::<[f32; 4]>() {
        return Ok(Color::from_array(values));
    }
    if let Ok(values) = value.extract::<[f32; 3]>() {
        return Ok(Color::rgb(values[0], values[1], values[2]));
    }
    if let (Some(r), Some(g), Some(b)) = (
        get_f32(value, "r"),
        get_f32(value, "g"),
        get_f32(value, "b"),
    ) {
        return Ok(Color::new(r, g, b, get_f32(value, "a").unwrap_or(1.0)));
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        if let (Some(r), Some(g), Some(b)) = (
            dict_get(dict, "r"),
            dict_get(dict, "g"),
            dict_get(dict, "b"),
        ) {
            let a = dict_get(dict, "a")
                .map(|value| as_f32(&value, "alpha"))
                .transpose()?
                .unwrap_or(1.0);
            return Ok(Color::new(
                as_f32(&r, "red")?,
                as_f32(&g, "green")?,
                as_f32(&b, "blue")?,
                a,
            ));
        }
        if let Some(values) = dict_get(dict, "rgba")
            && let Ok(values) = values.extract::<[f32; 4]>()
        {
            return Ok(Color::from_array(values));
        }
    }
    if let Ok(items) = sequence_values(value) {
        if items.len() == 3
            && let (Ok(r), Ok(g), Ok(b)) = (
                items[0].extract::<f32>(),
                items[1].extract::<f32>(),
                items[2].extract::<f32>(),
            )
        {
            return Ok(Color::rgb(r, g, b));
        }
        if items.len() == 4
            && let (Ok(r), Ok(g), Ok(b), Ok(a)) = (
                items[0].extract::<f32>(),
                items[1].extract::<f32>(),
                items[2].extract::<f32>(),
                items[3].extract::<f32>(),
            )
        {
            return Ok(Color::new(r, g, b, a));
        }
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return color_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err(
        "expected a color as (r, g, b[, a]) or an object with r, g, b, a",
    ))
}

fn parse_color(value: &Bound<'_, PyAny>) -> PyResult<Color> {
    color_depth(value, 0)
}

fn color_or(value: Option<&Bound<'_, PyAny>>, default: Color) -> PyResult<Color> {
    match value {
        Some(value) if !value.is_none() => parse_color(value),
        _ => Ok(default),
    }
}

fn color_list(value: &Bound<'_, PyAny>) -> PyResult<Vec<Color>> {
    let mut out = Vec::new();
    for item in value.try_iter()? {
        out.push(parse_color(&item?)?);
    }
    Ok(out)
}

fn resource_id(value: &Bound<'_, PyAny>, what: &str) -> PyResult<String> {
    if let Some(text) = get_str(value, "value") {
        return Ok(text);
    }
    if let Ok(text) = value.extract::<String>() {
        return Ok(text);
    }
    if let Ok(attribute) = value.getattr("id") {
        if attribute.is_callable() {
            if let Ok(text) = attribute.call0()?.extract::<String>() {
                return Ok(text);
            }
        } else if let Ok(text) = attribute.extract::<String>() {
            return Ok(text);
        }
    }
    Err(PyTypeError::new_err(format!(
        "{what} must be a string or a built-in asset"
    )))
}

fn optional_resource_id(value: Option<&Bound<'_, PyAny>>, what: &str) -> PyResult<Option<String>> {
    match value {
        Some(value) if !value.is_none() => Ok(Some(resource_id(value, what)?)),
        _ => Ok(None),
    }
}

fn width_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<Width> {
    if let Ok(number) = value.extract::<f32>() {
        return Ok(Width::Pixels(number));
    }
    if let Ok(unit) = value.getattr("unit")
        && let Some(number) = get_f32(value, "value")
    {
        return match value_key(&unit, "width unit")?.as_str() {
            "px" | "pixel" | "pixels" | "points" => Ok(Width::Pixels(number)),
            "world" | "uu" | "units" => Ok(Width::World(number)),
            other => Err(PyValueError::new_err(format!(
                "unknown width unit {other:?}"
            ))),
        };
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        if let Some(number) = dict_get(dict, "pixels").or_else(|| dict_get(dict, "px")) {
            return Ok(Width::Pixels(as_f32(&number, "width")?));
        }
        if let Some(number) = dict_get(dict, "world").or_else(|| dict_get(dict, "uu")) {
            return Ok(Width::World(as_f32(&number, "width")?));
        }
    }
    if let Ok(items) = sequence_values(value)
        && items.len() == 2
        && let Ok(unit) = value_key(&items[0], "width unit")
        && let Ok(number) = as_f32(&items[1], "width")
    {
        return match unit.as_str() {
            "px" | "pixel" | "pixels" | "points" => Ok(Width::Pixels(number)),
            "world" | "uu" | "units" => Ok(Width::World(number)),
            other => Err(PyValueError::new_err(format!(
                "unknown width unit {other:?}"
            ))),
        };
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return width_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err(
        "expected a number or a Width as (unit, value)",
    ))
}

fn width_or(value: Option<&Bound<'_, PyAny>>, default: Width) -> PyResult<Width> {
    match value {
        Some(value) if !value.is_none() => width_depth(value, 0),
        _ => Ok(default),
    }
}

fn depth_or(value: Option<&Bound<'_, PyAny>>, default: DepthMode) -> PyResult<DepthMode> {
    let Some(value) = value else {
        return Ok(default);
    };
    if value.is_none() {
        return Ok(default);
    }
    if let Ok(number) = value.extract::<i64>() {
        return match number {
            0 => Ok(DepthMode::Test),
            1 => Ok(DepthMode::Always),
            2 => Ok(DepthMode::Xray),
            other => Err(PyValueError::new_err(format!(
                "unknown depth mode number {other}"
            ))),
        };
    }
    match value_key(value, "depth mode")?.as_str() {
        "test" | "depth_test" | "depth" => Ok(DepthMode::Test),
        "always" | "no_depth" | "over" => Ok(DepthMode::Always),
        "xray" | "x_ray" => Ok(DepthMode::Xray),
        other => Err(PyValueError::new_err(format!(
            "unknown depth mode {other:?}"
        ))),
    }
}

fn align_or(value: Option<&Bound<'_, PyAny>>, default: TextAlign) -> PyResult<TextAlign> {
    let Some(value) = value else {
        return Ok(default);
    };
    if value.is_none() {
        return Ok(default);
    }
    match value_key(value, "text alignment")?.as_str() {
        "left" => Ok(TextAlign::Left),
        "center" | "centre" | "middle" => Ok(TextAlign::Center),
        "right" => Ok(TextAlign::Right),
        other => Err(PyValueError::new_err(format!(
            "unknown text alignment {other:?}"
        ))),
    }
}

fn anchor_kind(kind: &str, value: &Bound<'_, PyAny>) -> PyResult<Anchor> {
    let offset = match value.getattr("offset") {
        Ok(offset) if !offset.is_none() => vec3(&offset)?,
        _ => [0.0; 3],
    };
    match kind {
        "world" | "fixed" | "none" => Ok(Anchor::World),
        "ball" => Ok(Anchor::Ball { offset }),
        "car" | "car_id" => {
            let car_id = get_u32(value, "car_id")
                .or_else(|| get_u32(value, "id"))
                .ok_or_else(|| PyValueError::new_err("car anchor needs a car_id"))?;
            Ok(Anchor::Car { car_id, offset })
        }
        other => Err(PyValueError::new_err(format!(
            "unknown anchor kind {other:?}"
        ))),
    }
}

fn anchor_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<Anchor> {
    if let Ok(text) = value.extract::<String>() {
        return match text.to_ascii_lowercase().as_str() {
            "world" | "fixed" => Ok(Anchor::World),
            "ball" => Ok(Anchor::Ball { offset: [0.0; 3] }),
            other => Err(PyValueError::new_err(format!(
                "unknown anchor kind {other:?}"
            ))),
        };
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        if dict_get(dict, "World").is_some() {
            return Ok(Anchor::World);
        }
        if let Some(ball) = dict_get(dict, "Ball") {
            let offset = if let Ok(dict) = ball.cast::<PyDict>() {
                dict_get(dict, "offset")
                    .map(|value| vec3(&value))
                    .transpose()?
                    .unwrap_or([0.0; 3])
            } else {
                [0.0; 3]
            };
            return Ok(Anchor::Ball { offset });
        }
        if let Some(car) = dict_get(dict, "Car") {
            let dict = car
                .cast::<PyDict>()
                .map_err(|_| PyTypeError::new_err("car anchor must be a mapping"))?;
            let car_id = dict_get(dict, "car_id")
                .map(|value| as_u32(&value, "car_id"))
                .transpose()?
                .ok_or_else(|| PyValueError::new_err("car anchor needs a car_id"))?;
            let offset = dict_get(dict, "offset")
                .map(|value| vec3(&value))
                .transpose()?
                .unwrap_or([0.0; 3]);
            return Ok(Anchor::Car { car_id, offset });
        }
        let kind = dict_get(dict, "kind")
            .or_else(|| dict_get(dict, "type"))
            .ok_or_else(|| PyValueError::new_err("anchor mapping needs a kind"))?;
        let kind = value_key(&kind, "anchor kind")?;
        return match kind.as_str() {
            "world" | "fixed" | "none" => Ok(Anchor::World),
            "ball" => Ok(Anchor::Ball {
                offset: dict_get(dict, "offset")
                    .map(|value| vec3(&value))
                    .transpose()?
                    .unwrap_or([0.0; 3]),
            }),
            "car" | "car_id" => Ok(Anchor::Car {
                car_id: dict_get(dict, "car_id")
                    .or_else(|| dict_get(dict, "id"))
                    .map(|value| as_u32(&value, "car_id"))
                    .transpose()?
                    .ok_or_else(|| PyValueError::new_err("car anchor needs a car_id"))?,
                offset: dict_get(dict, "offset")
                    .map(|value| vec3(&value))
                    .transpose()?
                    .unwrap_or([0.0; 3]),
            }),
            other => Err(PyValueError::new_err(format!(
                "unknown anchor kind {other:?}"
            ))),
        };
    }
    if let Ok(kind) = value.getattr("kind") {
        let kind = value_key(&kind, "anchor kind")?;
        return anchor_kind(&kind, value);
    }
    if let Ok(items) = sequence_values(value) {
        if items.is_empty() {
            return Ok(Anchor::World);
        }
        let kind = value_key(&items[0], "anchor kind")?;
        return match kind.as_str() {
            "world" | "fixed" | "none" => Ok(Anchor::World),
            "ball" => Ok(Anchor::Ball {
                offset: items.get(1).map(vec3).transpose()?.unwrap_or([0.0; 3]),
            }),
            "car" | "car_id" => Ok(Anchor::Car {
                car_id: items
                    .get(1)
                    .map(|value| as_u32(value, "car_id"))
                    .transpose()?
                    .ok_or_else(|| PyValueError::new_err("car anchor needs a car_id"))?,
                offset: items.get(2).map(vec3).transpose()?.unwrap_or([0.0; 3]),
            }),
            other => Err(PyValueError::new_err(format!(
                "unknown anchor kind {other:?}"
            ))),
        };
    }
    if depth < 2
        && let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return anchor_depth(&method.call0()?, depth + 1);
    }
    Err(PyTypeError::new_err("expected an Anchor"))
}

fn anchor_or(value: Option<&Bound<'_, PyAny>>, default: Anchor) -> PyResult<Anchor> {
    match value {
        Some(value) if !value.is_none() => anchor_depth(value, 0),
        _ => Ok(default),
    }
}

fn lifetime_or(value: Option<&Bound<'_, PyAny>>, default: Lifetime) -> PyResult<Lifetime> {
    let Some(value) = value else {
        return Ok(default);
    };
    if value.is_none() {
        return Ok(default);
    }
    if let Ok(text) = value.extract::<String>() {
        return match text.to_ascii_lowercase().as_str() {
            "persistent" | "keep" => Ok(Lifetime::Persistent),
            "frame" | "debug/frame" => Ok(Lifetime::Frame),
            other => Err(PyValueError::new_err(format!("unknown lifetime {other:?}"))),
        };
    }
    if let Ok(ticks) = value.extract::<i64>() {
        if ticks < 0 || ticks > i64::from(u32::MAX) {
            return Err(PyValueError::new_err("tick lifetime is out of range"));
        }
        return Ok(Lifetime::Ticks(ticks as u32));
    }
    if let Ok(seconds) = value.extract::<f32>() {
        return Ok(Lifetime::Seconds(seconds));
    }
    if let Ok(kind) = value.getattr("kind") {
        let kind = value_key(&kind, "lifetime kind")?;
        let number = value.getattr("value").ok();
        return match kind.as_str() {
            "persistent" => Ok(Lifetime::Persistent),
            "frame" => Ok(Lifetime::Frame),
            "ticks" => Ok(Lifetime::Ticks(
                number
                    .as_ref()
                    .ok_or_else(|| PyValueError::new_err("tick lifetime needs a count"))?
                    .extract::<u32>()?,
            )),
            "seconds" => Ok(Lifetime::Seconds(
                number
                    .as_ref()
                    .ok_or_else(|| PyValueError::new_err("seconds lifetime needs a value"))?
                    .extract::<f32>()?,
            )),
            other => Err(PyValueError::new_err(format!(
                "unknown lifetime kind {other:?}"
            ))),
        };
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        if let Some(ticks) = dict_get(dict, "Ticks") {
            return Ok(Lifetime::Ticks(as_u32(&ticks, "tick count")?));
        }
        if let Some(seconds) = dict_get(dict, "Seconds") {
            return Ok(Lifetime::Seconds(as_f32(&seconds, "seconds")?));
        }
        if let Some(kind) = dict_get(dict, "kind") {
            let kind = value_key(&kind, "lifetime kind")?;
            let number = dict_get(dict, "value");
            return match kind.as_str() {
                "persistent" => Ok(Lifetime::Persistent),
                "frame" => Ok(Lifetime::Frame),
                "ticks" => Ok(Lifetime::Ticks(as_u32(
                    number
                        .as_ref()
                        .ok_or_else(|| PyValueError::new_err("tick lifetime needs a count"))?,
                    "tick count",
                )?)),
                "seconds" => Ok(Lifetime::Seconds(as_f32(
                    number
                        .as_ref()
                        .ok_or_else(|| PyValueError::new_err("seconds lifetime needs a value"))?,
                    "seconds",
                )?)),
                other => Err(PyValueError::new_err(format!(
                    "unknown lifetime kind {other:?}"
                ))),
            };
        }
    }
    if let Ok(items) = sequence_values(value) {
        if items.is_empty() {
            return Ok(Lifetime::Persistent);
        }
        let kind = value_key(&items[0], "lifetime kind")?;
        return match kind.as_str() {
            "persistent" => Ok(Lifetime::Persistent),
            "frame" => Ok(Lifetime::Frame),
            "ticks" | "tick" => Ok(Lifetime::Ticks(as_u32(
                items
                    .get(1)
                    .ok_or_else(|| PyValueError::new_err("tick lifetime needs a count"))?,
                "tick count",
            )?)),
            "seconds" | "second" | "secs" => Ok(Lifetime::Seconds(as_f32(
                items
                    .get(1)
                    .ok_or_else(|| PyValueError::new_err("seconds lifetime needs a value"))?,
                "seconds",
            )?)),
            other => Err(PyValueError::new_err(format!(
                "unknown lifetime kind {other:?}"
            ))),
        };
    }
    Err(PyTypeError::new_err("expected a Lifetime"))
}

fn transform_or(value: Option<&Bound<'_, PyAny>>) -> PyResult<GroupTransform> {
    let Some(value) = value else {
        return Ok(GroupTransform::identity());
    };
    if value.is_none() {
        return Ok(GroupTransform::identity());
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        let position = dict_get(dict, "position")
            .map(|value| vec3(&value))
            .transpose()?
            .unwrap_or([0.0; 3]);
        let rotation = dict_get(dict, "rotation")
            .map(|value| mat3(&value))
            .transpose()?
            .unwrap_or(IDENTITY_ROTATION);
        let scale = dict_get(dict, "scale")
            .map(|value| vec3(&value))
            .transpose()?
            .unwrap_or([1.0; 3]);
        return Ok(GroupTransform {
            position,
            rotation,
            scale,
        });
    }
    if let Ok(position) = value.getattr("position") {
        let position = vec3(&position)?;
        let rotation = match value.getattr("rotation") {
            Ok(rotation) => mat3(&rotation)?,
            Err(_) => IDENTITY_ROTATION,
        };
        let scale = match value.getattr("scale") {
            Ok(scale) => vec3(&scale)?,
            Err(_) => [1.0; 3],
        };
        return Ok(GroupTransform {
            position,
            rotation,
            scale,
        });
    }
    if let Ok(items) = sequence_values(value)
        && items.len() == 3
    {
        return Ok(GroupTransform {
            position: vec3(&items[0])?,
            rotation: mat3(&items[1])?,
            scale: vec3(&items[2])?,
        });
    }
    if let Ok(method) = value.getattr("to_native")
        && method.is_callable()
    {
        return transform_or(Some(&method.call0()?));
    }
    Err(PyTypeError::new_err("expected a GroupTransform"))
}

fn border_or(value: Option<&Bound<'_, PyAny>>) -> PyResult<Option<RectBorder>> {
    let Some(value) = value else {
        return Ok(None);
    };
    if value.is_none() {
        return Ok(None);
    }
    if let Ok(dict) = value.cast::<PyDict>() {
        let color_value = dict_get(dict, "color")
            .ok_or_else(|| PyValueError::new_err("rect border needs a color"))?;
        let width = dict_get(dict, "width")
            .map(|value| width_or(Some(&value), Width::Pixels(1.0)))
            .transpose()?
            .unwrap_or(Width::Pixels(1.0));
        return Ok(Some(RectBorder {
            color: parse_color(&color_value)?,
            width,
        }));
    }
    if let Ok(color_value) = value.getattr("color") {
        let width = match value.getattr("width") {
            Ok(width) => width_or(Some(&width), Width::Pixels(1.0))?,
            Err(_) => Width::Pixels(1.0),
        };
        return Ok(Some(RectBorder {
            color: parse_color(&color_value)?,
            width,
        }));
    }
    if let Ok(items) = sequence_values(value)
        && items.len() == 2
    {
        return Ok(Some(RectBorder {
            color: parse_color(&items[0])?,
            width: width_or(Some(&items[1]), Width::Pixels(1.0))?,
        }));
    }
    Err(PyTypeError::new_err(
        "expected a rect border as (color, width)",
    ))
}

fn group_options(
    visible: bool,
    anchor: Option<&Bound<'_, PyAny>>,
    transform: Option<&Bound<'_, PyAny>>,
    lifetime: Option<&Bound<'_, PyAny>>,
) -> PyResult<GroupOptions> {
    Ok(GroupOptions {
        visible,
        anchor: anchor_or(anchor, Anchor::World)?,
        transform: transform_or(transform)?,
        lifetime: lifetime_or(lifetime, Lifetime::Persistent)?,
    })
}

fn item_at(list: &DrawList, index: usize) -> PyResult<DebugItem> {
    list.items
        .get(index)
        .cloned()
        .ok_or_else(|| PyIndexError::new_err(format!("draw item index {index} is out of range")))
}

// ---------------------------------------------------------------------------
// DrawList
// ---------------------------------------------------------------------------

/// Native draw-list builder used by the Python `Draw` wrapper.
#[pyclass(name = "DrawList", module = "rocketsim._native")]
#[derive(Debug, Default)]
pub(crate) struct PyDrawList {
    inner: DrawList,
}

impl PyDrawList {
    fn item_mut(&mut self, index: usize) -> PyResult<&mut DebugItem> {
        self.inner.items.get_mut(index).ok_or_else(|| {
            PyIndexError::new_err(format!("draw item index {index} is out of range"))
        })
    }

    fn indices_since(&self, start: usize) -> Vec<usize> {
        (start..self.inner.len()).collect()
    }
}

#[pymethods]
impl PyDrawList {
    #[new]
    fn py_new() -> Self {
        Self::default()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __getitem__(&self, py: Python<'_>, index: isize) -> PyResult<Py<PyAny>> {
        let len = self.inner.len() as isize;
        let index = if index < 0 { len + index } else { index };
        if index < 0 || index >= len {
            return Err(PyIndexError::new_err("draw item index is out of range"));
        }
        Ok(crate::convert::to_py(py, &self.inner.items[index as usize])?.unbind())
    }

    fn __repr__(&self) -> String {
        format!("DrawList(items={})", self.inner.len())
    }

    fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    fn clear(&mut self) {
        self.inner.clear();
    }

    fn estimated_bytes(&self) -> usize {
        self.inner.estimated_bytes()
    }

    fn validate(&self, group: &str) -> PyResult<()> {
        self.inner.validate(group).map_err(map_debug_err)
    }

    fn items(&self, py: Python<'_>) -> PyResult<Vec<Py<PyAny>>> {
        let mut out = Vec::with_capacity(self.inner.len());
        for item in &self.inner.items {
            out.push(crate::convert::to_py(py, item)?.unbind());
        }
        Ok(out)
    }

    fn item(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &item_at(&self.inner, index)?)?.unbind())
    }

    #[pyo3(signature = (start, end, *, color=None, width=None, depth=None, start_anchor=None, end_anchor=None))]
    #[allow(clippy::too_many_arguments)]
    fn line(
        &mut self,
        start: &Bound<'_, PyAny>,
        end: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
        start_anchor: Option<Bound<'_, PyAny>>,
        end_anchor: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let color = color_or(color.as_ref(), Color::WHITE)?;
        let width = width_or(width.as_ref(), Width::Pixels(2.0))?;
        let depth = depth_or(depth.as_ref(), DepthMode::Test)?;
        self.inner
            .line(vec3(start)?, vec3(end)?, color, width, depth);
        let index = self.inner.len() - 1;
        if let DebugItem::Line(item) = &mut self.inner.items[index] {
            if let Some(anchor) = start_anchor.as_ref()
                && !anchor.is_none()
            {
                item.start_anchor = Some(anchor_or(Some(anchor), Anchor::World)?);
            }
            if let Some(anchor) = end_anchor.as_ref()
                && !anchor.is_none()
            {
                item.end_anchor = Some(anchor_or(Some(anchor), Anchor::World)?);
            }
        }
        Ok(index)
    }

    #[pyo3(signature = (start, end, anchors, *, color=None, width=None, depth=None))]
    fn anchored_line(
        &mut self,
        start: &Bound<'_, PyAny>,
        end: &Bound<'_, PyAny>,
        anchors: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let anchors = sequence_values(anchors)?;
        if anchors.len() != 2 {
            return Err(PyValueError::new_err(
                "anchored_line needs a (start, end) anchor pair",
            ));
        }
        let color = color_or(color.as_ref(), Color::WHITE)?;
        let width = width_or(width.as_ref(), Width::Pixels(2.0))?;
        let depth = depth_or(depth.as_ref(), DepthMode::Test)?;
        self.inner.anchored_line(
            vec3(start)?,
            vec3(end)?,
            (
                anchor_or(Some(&anchors[0]), Anchor::World)?,
                anchor_or(Some(&anchors[1]), Anchor::World)?,
            ),
            color,
            width,
            depth,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (points, *, color=None, width=None, depth=None, closed=false))]
    fn polyline(
        &mut self,
        points: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
        closed: bool,
    ) -> PyResult<usize> {
        let color = color_or(color.as_ref(), Color::WHITE)?;
        let width = width_or(width.as_ref(), Width::Pixels(2.0))?;
        let depth = depth_or(depth.as_ref(), DepthMode::Test)?;
        self.inner
            .polyline(vec3_list(points)?, color, width, depth, closed);
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (pos, *, color=None, size=None, depth=None))]
    fn point(
        &mut self,
        pos: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        size: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let color = color_or(color.as_ref(), Color::WHITE)?;
        let size = width_or(size.as_ref(), Width::Pixels(4.0))?;
        let depth = depth_or(depth.as_ref(), DepthMode::Test)?;
        self.inner.point(vec3(pos)?, color, size, depth);
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (positions, colors, indices, *, normals=None, uvs=None, texture=None, depth=None))]
    #[allow(clippy::too_many_arguments)]
    fn mesh(
        &mut self,
        positions: &Bound<'_, PyAny>,
        colors: &Bound<'_, PyAny>,
        indices: &Bound<'_, PyAny>,
        normals: Option<Bound<'_, PyAny>>,
        uvs: Option<Bound<'_, PyAny>>,
        texture: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let normals = match normals.as_ref() {
            Some(value) if !value.is_none() => Some(vec3_list(value)?),
            _ => None,
        };
        let uvs = match uvs.as_ref() {
            Some(value) if !value.is_none() => Some(vec2_list(value)?),
            _ => None,
        };
        self.inner.mesh(
            vec3_list(positions)?,
            color_list(colors)?,
            normals,
            uvs,
            u32_list(indices)?,
            optional_resource_id(texture.as_ref(), "texture")?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (mesh, position=None, rotation=None, scale=None, *, tint=None, texture=None, depth=None))]
    #[allow(clippy::too_many_arguments)]
    fn instance(
        &mut self,
        mesh: &Bound<'_, PyAny>,
        position: Option<Bound<'_, PyAny>>,
        rotation: Option<Bound<'_, PyAny>>,
        scale: Option<Bound<'_, PyAny>>,
        tint: Option<Bound<'_, PyAny>>,
        texture: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let position = match position.as_ref() {
            Some(value) if !value.is_none() => vec3(value)?,
            _ => [0.0; 3],
        };
        let rotation = match rotation.as_ref() {
            Some(value) if !value.is_none() => mat3(value)?,
            _ => IDENTITY_ROTATION,
        };
        let scale = match scale.as_ref() {
            Some(value) if !value.is_none() => vec3(value)?,
            _ => [1.0; 3],
        };
        self.inner.instance(
            resource_id(mesh, "mesh")?,
            position,
            rotation,
            scale,
            color_or(tint.as_ref(), Color::WHITE)?,
            optional_resource_id(texture.as_ref(), "texture")?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (text, pos, *, size=16.0, align=None, color=None, bg=None))]
    fn label_screen(
        &mut self,
        text: &str,
        pos: &Bound<'_, PyAny>,
        size: f32,
        align: Option<Bound<'_, PyAny>>,
        color: Option<Bound<'_, PyAny>>,
        bg: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let background = match bg.as_ref() {
            Some(value) if !value.is_none() => Some(parse_color(value)?),
            _ => None,
        };
        self.inner.label_screen(
            text,
            vec2(pos)?,
            size,
            align_or(align.as_ref(), TextAlign::Left)?,
            color_or(color.as_ref(), Color::WHITE)?,
            background,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (text, pos, *, size=16.0, align=None, color=None, bg=None))]
    fn label_world(
        &mut self,
        text: &str,
        pos: &Bound<'_, PyAny>,
        size: f32,
        align: Option<Bound<'_, PyAny>>,
        color: Option<Bound<'_, PyAny>>,
        bg: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let background = match bg.as_ref() {
            Some(value) if !value.is_none() => Some(parse_color(value)?),
            _ => None,
        };
        self.inner.label_world(
            text,
            vec3(pos)?,
            size,
            align_or(align.as_ref(), TextAlign::Left)?,
            color_or(color.as_ref(), Color::WHITE)?,
            background,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (min, max, *, fill=None, border=None, texture=None))]
    fn rect(
        &mut self,
        min: &Bound<'_, PyAny>,
        max: &Bound<'_, PyAny>,
        fill: Option<Bound<'_, PyAny>>,
        border: Option<Bound<'_, PyAny>>,
        texture: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        self.inner.rect(
            vec2(min)?,
            vec2(max)?,
            color_or(fill.as_ref(), Color::WHITE)?,
            border_or(border.as_ref())?,
            optional_resource_id(texture.as_ref(), "texture")?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (center, half, *, color=None, width=None, depth=None))]
    fn box_edges(
        &mut self,
        center: &Bound<'_, PyAny>,
        half: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Vec<usize>> {
        let start = self.inner.len();
        self.inner.box_edges(
            vec3(center)?,
            vec3(half)?,
            color_or(color.as_ref(), Color::WHITE)?,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.indices_since(start))
    }

    #[pyo3(signature = (center, half, *, color=None, depth=None))]
    fn box_solid(
        &mut self,
        center: &Bound<'_, PyAny>,
        half: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        self.inner.box_solid(
            vec3(center)?,
            vec3(half)?,
            color_or(color.as_ref(), Color::WHITE)?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (center, radius, *, axis_u=None, axis_v=None, segments=32, color=None, width=None, depth=None))]
    #[allow(clippy::too_many_arguments)]
    fn circle(
        &mut self,
        center: &Bound<'_, PyAny>,
        radius: f32,
        axis_u: Option<Bound<'_, PyAny>>,
        axis_v: Option<Bound<'_, PyAny>>,
        segments: usize,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        let axis_u = match axis_u.as_ref() {
            Some(value) if !value.is_none() => vec3(value)?,
            _ => [1.0, 0.0, 0.0],
        };
        let axis_v = match axis_v.as_ref() {
            Some(value) if !value.is_none() => vec3(value)?,
            _ => [0.0, 1.0, 0.0],
        };
        self.inner.circle(
            vec3(center)?,
            radius,
            axis_u,
            axis_v,
            segments,
            color_or(color.as_ref(), Color::WHITE)?,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (center, radius, *, color=None, width=None, depth=None))]
    fn sphere_lines(
        &mut self,
        center: &Bound<'_, PyAny>,
        radius: f32,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Vec<usize>> {
        let start = self.inner.len();
        self.inner.sphere_lines(
            vec3(center)?,
            radius,
            color_or(color.as_ref(), Color::WHITE)?,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.indices_since(start))
    }

    #[pyo3(signature = (center, radius, *, color=None, depth=None))]
    fn sphere_solid(
        &mut self,
        center: &Bound<'_, PyAny>,
        radius: f32,
        color: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<usize> {
        self.inner.sphere_solid(
            vec3(center)?,
            radius,
            color_or(color.as_ref(), Color::WHITE)?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.inner.len() - 1)
    }

    #[pyo3(signature = (start, end, *, color=None, width=None, depth=None))]
    fn arrow(
        &mut self,
        start: &Bound<'_, PyAny>,
        end: &Bound<'_, PyAny>,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Vec<usize>> {
        let first = self.inner.len();
        self.inner.arrow(
            vec3(start)?,
            vec3(end)?,
            color_or(color.as_ref(), Color::WHITE)?,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.indices_since(first))
    }

    #[pyo3(signature = (origin, extent, step, *, color=None, width=None, depth=None))]
    fn grid(
        &mut self,
        origin: &Bound<'_, PyAny>,
        extent: f32,
        step: f32,
        color: Option<Bound<'_, PyAny>>,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Vec<usize>> {
        let start = self.inner.len();
        self.inner.grid(
            vec3(origin)?,
            extent,
            step,
            color_or(color.as_ref(), Color::WHITE)?,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.indices_since(start))
    }

    #[pyo3(signature = (origin, length, *, width=None, depth=None))]
    fn axes(
        &mut self,
        origin: &Bound<'_, PyAny>,
        length: f32,
        width: Option<Bound<'_, PyAny>>,
        depth: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Vec<usize>> {
        let start = self.inner.len();
        self.inner.axes(
            vec3(origin)?,
            length,
            width_or(width.as_ref(), Width::Pixels(2.0))?,
            depth_or(depth.as_ref(), DepthMode::Test)?,
        );
        Ok(self.indices_since(start))
    }

    fn set_color(&mut self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = parse_color(value)?;
        match self.item_mut(index)? {
            DebugItem::Line(item) => item.color = value,
            DebugItem::Polyline(item) => item.color = value,
            DebugItem::Point(item) => item.color = value,
            DebugItem::Label(item) => item.color = value,
            DebugItem::Rect(item) => item.fill = value,
            DebugItem::Instance(item) => item.tint = value,
            DebugItem::Mesh(_) => {
                return Err(PyTypeError::new_err(
                    "inline mesh colors are stored for each vertex",
                ));
            }
        }
        Ok(())
    }

    fn set_width(&mut self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = width_or(Some(value), Width::Pixels(2.0))?;
        match self.item_mut(index)? {
            DebugItem::Line(item) => item.width = value,
            DebugItem::Polyline(item) => item.width = value,
            _ => {
                return Err(PyTypeError::new_err("width applies to lines and polylines"));
            }
        }
        Ok(())
    }

    fn set_point_size(&mut self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = width_or(Some(value), Width::Pixels(4.0))?;
        match self.item_mut(index)? {
            DebugItem::Point(item) => item.size = value,
            _ => return Err(PyTypeError::new_err("point size applies to points")),
        }
        Ok(())
    }

    fn set_depth(&mut self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = depth_or(Some(value), DepthMode::Test)?;
        match self.item_mut(index)? {
            DebugItem::Line(item) => item.depth = value,
            DebugItem::Polyline(item) => item.depth = value,
            DebugItem::Point(item) => item.depth = value,
            DebugItem::Mesh(item) => item.depth = value,
            DebugItem::Instance(item) => item.depth = value,
            _ => {
                return Err(PyTypeError::new_err(
                    "depth applies to world geometry items",
                ));
            }
        }
        Ok(())
    }

    #[pyo3(signature = (index, start_anchor=None, end_anchor=None))]
    fn set_anchors(
        &mut self,
        index: usize,
        start_anchor: Option<Bound<'_, PyAny>>,
        end_anchor: Option<Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        let start_anchor = match start_anchor.as_ref() {
            Some(value) if !value.is_none() => Some(anchor_or(Some(value), Anchor::World)?),
            _ => None,
        };
        let end_anchor = match end_anchor.as_ref() {
            Some(value) if !value.is_none() => Some(anchor_or(Some(value), Anchor::World)?),
            _ => None,
        };
        match self.item_mut(index)? {
            DebugItem::Line(item) => {
                item.start_anchor = start_anchor;
                item.end_anchor = end_anchor;
            }
            _ => return Err(PyTypeError::new_err("anchors apply to lines")),
        }
        Ok(())
    }

    #[pyo3(signature = (index, value=None))]
    fn set_start_anchor(&mut self, index: usize, value: Option<Bound<'_, PyAny>>) -> PyResult<()> {
        let value = match value.as_ref() {
            Some(value) if !value.is_none() => Some(anchor_or(Some(value), Anchor::World)?),
            _ => None,
        };
        match self.item_mut(index)? {
            DebugItem::Line(item) => item.start_anchor = value,
            _ => return Err(PyTypeError::new_err("anchors apply to lines")),
        }
        Ok(())
    }

    #[pyo3(signature = (index, value=None))]
    fn set_end_anchor(&mut self, index: usize, value: Option<Bound<'_, PyAny>>) -> PyResult<()> {
        let value = match value.as_ref() {
            Some(value) if !value.is_none() => Some(anchor_or(Some(value), Anchor::World)?),
            _ => None,
        };
        match self.item_mut(index)? {
            DebugItem::Line(item) => item.end_anchor = value,
            _ => return Err(PyTypeError::new_err("anchors apply to lines")),
        }
        Ok(())
    }

    fn set_closed(&mut self, index: usize, value: bool) -> PyResult<()> {
        match self.item_mut(index)? {
            DebugItem::Polyline(item) => item.closed = value,
            _ => return Err(PyTypeError::new_err("closed applies to polylines")),
        }
        Ok(())
    }

    fn set_label_size(&mut self, index: usize, value: f32) -> PyResult<()> {
        match self.item_mut(index)? {
            DebugItem::Label(item) => item.size = value,
            _ => return Err(PyTypeError::new_err("label size applies to labels")),
        }
        Ok(())
    }

    fn set_label_align(&mut self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = align_or(Some(value), TextAlign::Left)?;
        match self.item_mut(index)? {
            DebugItem::Label(item) => item.align = value,
            _ => return Err(PyTypeError::new_err("alignment applies to labels")),
        }
        Ok(())
    }

    #[pyo3(signature = (index, value=None))]
    fn set_label_background(
        &mut self,
        index: usize,
        value: Option<Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        let value = match value.as_ref() {
            Some(value) if !value.is_none() => Some(parse_color(value)?),
            _ => None,
        };
        match self.item_mut(index)? {
            DebugItem::Label(item) => item.bg = value,
            _ => {
                return Err(PyTypeError::new_err("background applies to labels"));
            }
        }
        Ok(())
    }

    #[pyo3(signature = (index, color_value, width=None))]
    fn set_rect_border(
        &mut self,
        index: usize,
        color_value: &Bound<'_, PyAny>,
        width: Option<Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        let border = RectBorder {
            color: parse_color(color_value)?,
            width: width_or(width.as_ref(), Width::Pixels(1.0))?,
        };
        match self.item_mut(index)? {
            DebugItem::Rect(item) => item.border = Some(border),
            _ => return Err(PyTypeError::new_err("borders apply to rectangles")),
        }
        Ok(())
    }

    fn clear_rect_border(&mut self, index: usize) -> PyResult<()> {
        match self.item_mut(index)? {
            DebugItem::Rect(item) => item.border = None,
            _ => return Err(PyTypeError::new_err("borders apply to rectangles")),
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Item handle
// ---------------------------------------------------------------------------

/// Native item handle. The Python wrapper owns the public type.
#[pyclass(name = "ItemHandle", module = "rocketsim._native")]
pub(crate) struct PyItemHandle {
    inner: CoreItemHandle,
    group: String,
    index: usize,
}

#[pymethods]
impl PyItemHandle {
    #[getter]
    fn group(&self) -> &str {
        &self.group
    }

    #[getter]
    fn index(&self) -> usize {
        self.index
    }

    #[pyo3(signature = (draw, index=0))]
    fn set(&self, draw: &PyDrawList, index: usize) -> PyResult<()> {
        self.inner
            .set(item_at(&draw.inner, index)?)
            .map_err(map_debug_err)
    }

    fn remove(&self) -> PyResult<()> {
        self.inner.remove().map_err(map_debug_err)
    }

    fn __repr__(&self) -> String {
        format!("ItemHandle(group={:?}, index={})", self.group, self.index)
    }
}

// ---------------------------------------------------------------------------
// Renderer
// ---------------------------------------------------------------------------

/// Native renderer wrapper. Attach transport constructs this type.
#[pyclass(name = "DebugRenderer", module = "rocketsim._native")]
#[derive(Debug)]
pub(crate) struct PyDebugRenderer {
    inner: DebugRenderer,
}

impl PyDebugRenderer {
    pub(crate) fn new(inner: DebugRenderer) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyDebugRenderer {
    #[new]
    fn py_new() -> Self {
        Self::new(DebugRenderer::new_detached())
    }

    fn __repr__(&self) -> String {
        format!(
            "DebugRenderer(tick={}, groups={})",
            self.inner.current_tick(),
            self.inner.group_count()
        )
    }

    #[getter]
    fn current_tick(&self) -> u64 {
        self.inner.current_tick()
    }

    fn advance_tick(&self) {
        self.inner.advance_tick();
    }

    fn prune_expired(&self) -> usize {
        self.inner.prune_expired()
    }

    fn group_count(&self) -> usize {
        self.inner.group_count()
    }

    #[pyo3(signature = (name, draw, *, visible=true, anchor=None, transform=None, lifetime=None))]
    fn replace_group(
        &self,
        name: &str,
        draw: &PyDrawList,
        visible: bool,
        anchor: Option<Bound<'_, PyAny>>,
        transform: Option<Bound<'_, PyAny>>,
        lifetime: Option<Bound<'_, PyAny>>,
    ) -> PyResult<u64> {
        let options = group_options(
            visible,
            anchor.as_ref(),
            transform.as_ref(),
            lifetime.as_ref(),
        )?;
        self.inner
            .replace_group(name, draw.inner.clone(), options)
            .map_err(map_debug_err)
    }

    fn replace_frame(&self, draw: &PyDrawList) -> PyResult<u64> {
        self.inner
            .replace_frame(draw.inner.clone())
            .map_err(map_debug_err)
    }

    fn clear_group(&self, name: &str) -> PyResult<bool> {
        self.inner.clear_group(name).map_err(map_debug_err)
    }

    fn clear_all(&self) {
        self.inner.clear_all();
    }

    fn clear_groups(&self) {
        self.inner.clear_groups();
    }

    fn set_group_visible(&self, name: &str, visible: bool) -> PyResult<()> {
        self.inner
            .set_group_visible(name, visible)
            .map_err(map_debug_err)
    }

    fn set_group_transform(&self, name: &str, transform: &Bound<'_, PyAny>) -> PyResult<()> {
        self.inner
            .set_group_transform(name, transform_or(Some(transform))?)
            .map_err(map_debug_err)
    }

    fn set_group_anchor(&self, name: &str, anchor: &Bound<'_, PyAny>) -> PyResult<()> {
        self.inner
            .set_group_anchor(name, anchor_or(Some(anchor), Anchor::World)?)
            .map_err(map_debug_err)
    }

    fn insert_mesh(&self, mesh: &PyMeshResource) -> PyResult<u64> {
        self.inner
            .insert_mesh((*mesh.inner).clone())
            .map_err(map_debug_err)
    }

    fn remove_mesh(&self, id: &str) -> PyResult<bool> {
        self.inner.remove_mesh(id).map_err(map_debug_err)
    }

    fn insert_texture(&self, texture: &PyTextureResource) -> PyResult<u64> {
        self.inner
            .insert_texture((*texture.inner).clone())
            .map_err(map_debug_err)
    }

    fn remove_texture(&self, id: &str) -> PyResult<bool> {
        self.inner.remove_texture(id).map_err(map_debug_err)
    }

    fn item(&self, group: &str, index: usize) -> PyItemHandle {
        PyItemHandle {
            inner: self.inner.item(group.to_string(), index),
            group: group.to_string(),
            index,
        }
    }

    fn snapshot(&self) -> PyDebugScene {
        PyDebugScene::new(self.inner.snapshot())
    }
}

// ---------------------------------------------------------------------------
// Resources
// ---------------------------------------------------------------------------

/// Native reusable mesh resource.
#[pyclass(name = "MeshResource", module = "rocketsim._native")]
#[derive(Debug)]
pub(crate) struct PyMeshResource {
    inner: Arc<MeshResource>,
}

impl PyMeshResource {
    fn from_shared(inner: Arc<MeshResource>) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyMeshResource {
    #[new]
    #[pyo3(signature = (id, positions, colors, normals=None, uvs=None, indices=None))]
    fn py_new(
        id: String,
        positions: &Bound<'_, PyAny>,
        colors: &Bound<'_, PyAny>,
        normals: Option<Bound<'_, PyAny>>,
        uvs: Option<Bound<'_, PyAny>>,
        indices: Option<Bound<'_, PyAny>>,
    ) -> PyResult<Self> {
        let mut normals = normals;
        let mut indices = indices;
        let has_uvs = uvs.as_ref().is_some_and(|value| !value.is_none());
        // Also accept the compact Python order (id, positions, colors, indices).
        if indices.is_none()
            && !has_uvs
            && let Some(value) = normals.as_ref().filter(|value| !value.is_none())
            && vec3_list(value).is_err()
            && u32_list(value).is_ok()
        {
            indices = normals.take();
        }
        let normals = match normals.as_ref() {
            Some(value) if !value.is_none() => Some(vec3_list(value)?),
            _ => None,
        };
        let uvs = match uvs.as_ref() {
            Some(value) if !value.is_none() => Some(vec2_list(value)?),
            _ => None,
        };
        let indices = indices
            .as_ref()
            .ok_or_else(|| PyValueError::new_err("mesh needs indices"))?;
        let resource = MeshResource::new(
            id,
            vec3_list(positions)?,
            color_list(colors)?,
            normals,
            uvs,
            u32_list(indices)?,
        )
        .map_err(map_debug_err)?;
        Ok(Self {
            inner: Arc::new(resource),
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "MeshResource(id={:?}, vertices={}, indices={})",
            self.inner.id,
            self.inner.positions.len(),
            self.inner.indices.len()
        )
    }

    #[getter]
    fn id(&self) -> &str {
        &self.inner.id
    }

    #[getter]
    fn revision(&self) -> u64 {
        self.inner.revision
    }

    #[getter]
    fn positions(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &self.inner.positions)?.unbind())
    }

    #[getter]
    fn colors(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let list = PyList::empty(py);
        for value in &self.inner.colors {
            list.append((value.r, value.g, value.b, value.a))?;
        }
        Ok(list.into_any().unbind())
    }

    #[getter]
    fn normals(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        crate::convert::to_py(py, &self.inner.normals).map(|value| value.unbind())
    }

    #[getter]
    fn uvs(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        crate::convert::to_py(py, &self.inner.uvs).map(|value| value.unbind())
    }

    #[getter]
    fn indices(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        crate::convert::to_py(py, &self.inner.indices).map(|value| value.unbind())
    }

    fn estimated_bytes(&self) -> usize {
        self.inner.estimated_bytes()
    }

    fn to_dict(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &*self.inner)?.unbind())
    }
}

/// Native reusable RGBA texture resource.
#[pyclass(name = "TextureResource", module = "rocketsim._native")]
#[derive(Debug)]
pub(crate) struct PyTextureResource {
    inner: Arc<TextureResource>,
}

impl PyTextureResource {
    fn from_shared(inner: Arc<TextureResource>) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyTextureResource {
    #[new]
    fn py_new(id: String, width: u32, height: u32, rgba: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rgba = match rgba.cast::<PyBytes>() {
            Ok(bytes) => bytes.as_bytes().to_vec(),
            Err(_) => rgba.extract::<Vec<u8>>().map_err(|_| {
                PyTypeError::new_err("rgba must be bytes or a sequence of 0..=255 values")
            })?,
        };
        let resource = TextureResource::new(id, width, height, rgba).map_err(map_debug_err)?;
        Ok(Self {
            inner: Arc::new(resource),
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "TextureResource(id={:?}, width={}, height={})",
            self.inner.id, self.inner.width, self.inner.height
        )
    }

    #[getter]
    fn id(&self) -> &str {
        &self.inner.id
    }

    #[getter]
    fn width(&self) -> u32 {
        self.inner.width
    }

    #[getter]
    fn height(&self) -> u32 {
        self.inner.height
    }

    #[getter]
    fn rgba<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.inner.rgba)
    }

    #[getter]
    fn revision(&self) -> u64 {
        self.inner.revision
    }

    fn estimated_bytes(&self) -> usize {
        self.inner.estimated_bytes()
    }

    fn to_dict(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &*self.inner)?.unbind())
    }
}

// ---------------------------------------------------------------------------
// Snapshot inspection
// ---------------------------------------------------------------------------

/// Arc-backed group view for snapshot inspection.
#[pyclass(name = "DebugGroup", module = "rocketsim._native")]
#[derive(Debug)]
pub(crate) struct PyDebugGroup {
    inner: Arc<DebugGroup>,
}

#[pymethods]
impl PyDebugGroup {
    fn __repr__(&self) -> String {
        format!(
            "DebugGroup(name={:?}, items={}, revision={})",
            self.inner.name,
            self.inner.items.len(),
            self.inner.revision
        )
    }

    fn __len__(&self) -> usize {
        self.inner.items.len()
    }

    #[getter]
    fn name(&self) -> &str {
        &self.inner.name
    }

    #[getter]
    fn visible(&self) -> bool {
        self.inner.visible
    }

    #[getter]
    fn revision(&self) -> u64 {
        self.inner.revision
    }

    #[getter]
    fn geometry_revision(&self) -> u64 {
        self.inner.geometry_revision
    }

    #[getter]
    fn expires_tick(&self) -> Option<u64> {
        self.inner.expires_tick
    }

    #[getter]
    fn expires_at_ms(&self) -> Option<u64> {
        self.inner.expires_at_ms
    }

    #[getter]
    fn anchor(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &self.inner.anchor)?.unbind())
    }

    #[getter]
    fn transform(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &self.inner.transform)?.unbind())
    }

    #[getter]
    fn lifetime(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &self.inner.lifetime)?.unbind())
    }

    #[getter]
    fn items_count(&self) -> usize {
        self.inner.items.len()
    }

    fn items(&self, py: Python<'_>) -> PyResult<Vec<Py<PyAny>>> {
        let mut out = Vec::with_capacity(self.inner.items.len());
        for item in self.inner.items.iter() {
            out.push(crate::convert::to_py(py, item)?.unbind());
        }
        Ok(out)
    }

    fn item(&self, py: Python<'_>, index: usize) -> PyResult<Option<Py<PyAny>>> {
        match self.inner.items.get(index) {
            Some(item) => Ok(Some(crate::convert::to_py(py, item)?.unbind())),
            None => Ok(None),
        }
    }

    fn estimated_bytes(&self) -> usize {
        self.inner.estimated_bytes()
    }

    fn to_dict(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &*self.inner)?.unbind())
    }
}

/// Arc-backed retained scene. Polling reuses the stored `Arc` and does not
/// copy geometry.
#[pyclass(name = "DebugScene", module = "rocketsim._native")]
#[derive(Debug)]
pub(crate) struct PyDebugScene {
    inner: Arc<DebugScene>,
}

impl PyDebugScene {
    pub(crate) fn new(inner: Arc<DebugScene>) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyDebugScene {
    #[new]
    fn py_new() -> Self {
        Self::new(Arc::new(DebugScene::empty()))
    }

    fn __repr__(&self) -> String {
        format!(
            "DebugScene(revision={}, groups={}, meshes={}, textures={})",
            self.inner.revision,
            self.inner.groups.len(),
            self.inner.meshes.len(),
            self.inner.textures.len()
        )
    }

    fn __len__(&self) -> usize {
        self.inner.groups.len()
    }

    #[getter]
    fn revision(&self) -> u64 {
        self.inner.revision
    }

    #[getter]
    fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    fn group_count(&self) -> usize {
        self.inner.group_count()
    }

    fn total_items(&self) -> usize {
        self.inner.total_items()
    }

    fn estimated_bytes(&self) -> usize {
        self.inner.estimated_bytes()
    }

    fn is_same(&self, other: &PyDebugScene) -> bool {
        Arc::ptr_eq(&self.inner, &other.inner)
    }

    fn group_names(&self) -> Vec<String> {
        self.inner.groups.keys().cloned().collect()
    }

    fn mesh_ids(&self) -> Vec<String> {
        self.inner.meshes.keys().cloned().collect()
    }

    fn texture_ids(&self) -> Vec<String> {
        self.inner.textures.keys().cloned().collect()
    }

    fn get_group(&self, py: Python<'_>, name: &str) -> PyResult<Option<Py<PyDebugGroup>>> {
        match self.inner.groups.get(name) {
            Some(group) => Ok(Some(Py::new(
                py,
                PyDebugGroup {
                    inner: group.clone(),
                },
            )?)),
            None => Ok(None),
        }
    }

    fn get_mesh(&self, py: Python<'_>, id: &str) -> PyResult<Option<Py<PyMeshResource>>> {
        match self.inner.meshes.get(id) {
            Some(mesh) => Ok(Some(Py::new(
                py,
                PyMeshResource::from_shared(mesh.clone()),
            )?)),
            None => Ok(None),
        }
    }

    fn get_texture(&self, py: Python<'_>, id: &str) -> PyResult<Option<Py<PyTextureResource>>> {
        match self.inner.textures.get(id) {
            Some(texture) => Ok(Some(Py::new(
                py,
                PyTextureResource::from_shared(texture.clone()),
            )?)),
            None => Ok(None),
        }
    }

    fn groups(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let dict = PyDict::new(py);
        for (name, group) in &self.inner.groups {
            dict.set_item(
                name.as_str(),
                Py::new(
                    py,
                    PyDebugGroup {
                        inner: group.clone(),
                    },
                )?,
            )?;
        }
        Ok(dict.into_any().unbind())
    }

    fn meshes(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let dict = PyDict::new(py);
        for (id, mesh) in &self.inner.meshes {
            dict.set_item(
                id.as_str(),
                Py::new(py, PyMeshResource::from_shared(mesh.clone()))?,
            )?;
        }
        Ok(dict.into_any().unbind())
    }

    fn textures(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let dict = PyDict::new(py);
        for (id, texture) in &self.inner.textures {
            dict.set_item(
                id.as_str(),
                Py::new(py, PyTextureResource::from_shared(texture.clone()))?,
            )?;
        }
        Ok(dict.into_any().unbind())
    }

    fn to_dict(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(crate::convert::to_py(py, &*self.inner)?.unbind())
    }
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

pub(crate) fn register(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyDebugRenderer>()?;
    module.add_class::<PyDebugScene>()?;
    module.add_class::<PyDebugGroup>()?;
    module.add_class::<PyDrawList>()?;
    module.add_class::<PyMeshResource>()?;
    module.add_class::<PyTextureResource>()?;
    module.add_class::<PyItemHandle>()?;

    let py = module.py();
    module.add("DebugError", py.get_type::<DebugError>())?;
    module.add(
        "DebugValidationError",
        py.get_type::<DebugValidationError>(),
    )?;
    module.add(
        "DebugInvalidNameError",
        py.get_type::<DebugInvalidNameError>(),
    )?;
    module.add("DebugNotFoundError", py.get_type::<DebugNotFoundError>())?;
    module.add(
        "DebugResourceInUseError",
        py.get_type::<DebugResourceInUseError>(),
    )?;
    module.add(
        "DebugStaleHandleError",
        py.get_type::<DebugStaleHandleError>(),
    )?;
    module.add(
        "DebugPayloadTooLargeError",
        py.get_type::<DebugPayloadTooLargeError>(),
    )?;

    module.add("DRAW_FRAME_GROUP", FRAME_GROUP)?;
    module.add("MAX_GROUPS", MAX_GROUPS)?;
    module.add("MAX_ITEMS_PER_GROUP", MAX_ITEMS_PER_GROUP)?;
    module.add("MAX_TOTAL_ITEMS", MAX_TOTAL_ITEMS)?;
    module.add("MAX_POLYLINE_POINTS", MAX_POLYLINE_POINTS)?;
    module.add("MAX_MESH_VERTICES", MAX_MESH_VERTICES)?;
    module.add("MAX_MESH_INDICES", MAX_MESH_INDICES)?;
    module.add("MAX_MESHES", MAX_MESHES)?;
    module.add("MAX_TEXTURES", MAX_TEXTURES)?;
    module.add("MAX_TEXTURE_DIM", MAX_TEXTURE_DIM)?;
    module.add("MAX_TEXTURE_BYTES", MAX_TEXTURE_BYTES)?;
    module.add("MAX_TEXT_LEN", MAX_TEXT_LEN)?;
    module.add("MAX_NAME_LEN", MAX_NAME_LEN)?;
    module.add("MAX_DEBUG_BYTES", MAX_DEBUG_BYTES)?;
    Ok(())
}
