//! Map an RLPR v12 group 4 collision snapshot to a replay restore state.
//!
//! The reader in `rlpr::collision_snapshot` gives a portable view of the native
//! Bullet collision state. This module selects the part of that view that maps
//! to RocketSim bodies without a guess:
//!
//! - a manifold whose two bodies are the ball and a car, or two cars;
//! - the retained points of that manifold, in stored dispatcher order.
//!
//! A capture does not identify most static shapes or their triangles. The
//! extractor keeps world slots for uniquely matched Soccar planes and meshes.
//! A slot can carry captured points in `(dynamic, static)` order. The seed
//! checks each static anchor against the captured world point. If a plane
//! uses a different local frame, the restore can convert the world point.
//!
//! # Fields that the restore does not carry
//!
//! - Solver warm-start impulses. The verified point field mask `0x013f` does
//!   not contain them.
//! - Contact friction and restitution. RocketSim rebuilds them from the
//!   coefficients for each pair of bodies.
//! - Broadphase edges and pair membership. The RocketSim broadphase keeps its
//!   own edges and pairs. The restore can order existing pairs from a verified
//!   seed without adding pairs.
//!
//! A verified handles section can restore relative dynamic proxy order. The
//! restore uses the recorded IDs as sort keys only. It does not write them into
//! the broadphase table or change body state. Use [`native_proxy_order`] for
//! that restore.
//!
//! A returned state is a partial restore. Do not report it as a complete
//! native collision checkpoint.
//!
//! # Row phase
//!
//! Use the collision group of the state row itself.
//!
//! The recorder runs `core::on_tick_start` before it calls the game level
//! tick. The row body state and the collision group are both read in that
//! function (`rl_phys_record/src/core/hooks.cpp` and `core/core.cpp`). The row
//! body state is the post-step state of the previous tick, and the recorded
//! manifolds are the ones that the previous tick left. Row `N` therefore holds
//! the collision state that exists at the start of the step from row `N` to
//! row `N + 1`.
//!
//! Do not use row `N + 1`. Its manifolds have already run the dispatch for the
//! step out of row `N`, so they are the result of the transition and not its
//! input.
//!
//! A contact world witness is only recomputed during a collision dispatch. A
//! witness in row `N` therefore describes the body pose of row `N - 1`. This
//! is correct state, not an error: the next dispatch refreshes the witness
//! from the local anchor. The local anchor and the normal are the durable
//! values.
//!
//! Measured on the 2026-11-03 corpus, the row `N - 1` fit has a mean residual
//! of 2.0e-4 bt, and the row `N` fit reaches 0.73 bt.
//! [`classify_witness_phase`] reports that difference. It is a diagnostic for
//! a recorder change. The restore does not reject a row from it: a turning
//! body can make a valid stale witness fit the current pose by a hair.

// Standalone extraction and witness diagnostics are not all used by the CLI.
#![allow(dead_code)]

use std::fmt::{self, Display, Formatter};

use glam::Vec3A;
use rocketsim_test::{
    replay::collision::{
        CollisionReplayManifold, CollisionReplayPoint, CollisionReplayState, ReplayBodyRef,
        SeedWorldPair, SeedWorldSlot, SoccarPlane, is_soccar_world_mesh_aabb,
    },
    rlpr::{
        CollisionBody, CollisionBodyRole, CollisionLayoutId, CollisionManifold,
        CollisionManifoldOrder, CollisionSectionReport, CollisionSectionStatus, CollisionSnapshot,
        collision_snapshot::{
            POINT_FIELD_CORE_MASK, POINT_FIELD_DISTANCE, POINT_FIELD_LOCAL_A, POINT_FIELD_LOCAL_B,
            POINT_FIELD_NORMAL_B, POINT_FIELD_WORLD_A, POINT_FIELD_WORLD_B, SCHEMA_VERSION,
            SECTION_BODIES, SECTION_HANDLES, SECTION_MANIFOLDS, SECTION_PAIRS,
        },
        tick_record::TickRecord,
    },
};

/// Point fields that a restore needs.
///
/// The verified build has all of them. A capture without one of them cannot
/// place a contact point, so the whole snapshot is refused.
pub const REQUIRED_POINT_FIELDS: u32 = POINT_FIELD_LOCAL_A
    | POINT_FIELD_LOCAL_B
    | POINT_FIELD_WORLD_A
    | POINT_FIELD_WORLD_B
    | POINT_FIELD_NORMAL_B
    | POINT_FIELD_DISTANCE;

/// Sections that a restore needs.
pub const REQUIRED_SECTIONS: u16 = SECTION_BODIES | SECTION_MANIFOLDS;

/// Highest accepted recorded car slot.
const MAX_CAR_SLOT: u8 = 7;
/// Number of car slots from zero to [`MAX_CAR_SLOT`].
const MAX_CAR_SLOTS: usize = MAX_CAR_SLOT as usize + 1;

/// Coverage of one extraction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollisionReplaySummary {
    /// Manifold records in the capture.
    pub native_manifolds: usize,
    /// Manifolds that map to RocketSim bodies.
    pub covered_manifolds: usize,
    /// Manifolds that the restore does not cover.
    pub skipped_manifolds: usize,
    /// Skipped manifolds with a static or unknown body.
    pub skipped_unmappable_manifolds: usize,
    /// Skipped manifolds that name an unavailable car slot.
    pub skipped_unavailable_manifolds: usize,
    /// Contact points in the capture.
    pub native_points: usize,
    /// Contact points in the covered manifolds.
    pub covered_points: usize,
    /// Verified point field mask of the capture.
    pub point_field_mask: u32,
}

impl CollisionReplaySummary {
    /// True when every captured manifold maps to RocketSim bodies.
    #[must_use]
    pub fn is_complete_manifold_set(&self) -> bool {
        self.skipped_manifolds == 0
    }
}

impl Display for CollisionReplaySummary {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "covered {}/{} manifolds ({} static, {} unavailable) and {}/{} points, point mask {:#06x}",
            self.covered_manifolds,
            self.native_manifolds,
            self.skipped_unmappable_manifolds,
            self.skipped_unavailable_manifolds,
            self.covered_points,
            self.native_points,
            self.point_field_mask
        )
    }
}

/// One successful extraction.
#[derive(Clone, Debug, PartialEq)]
pub struct CollisionReplayExtract {
    /// The covered manifolds, in stored dispatcher order.
    pub state: CollisionReplayState,
    /// Coverage of the capture.
    pub summary: CollisionReplaySummary,
    /// Slots for verified world pairs, in dispatcher order.
    pub world_slots: Vec<SeedWorldSlot>,
    /// Dispatched pairs in captured broadphase order. Each has a dynamic body.
    pub pair_order: Vec<(CapturedPairBody, CapturedPairBody)>,
}

/// One side of a captured broadphase pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CapturedPairBody {
    /// The ball or an available car.
    Dynamic(ReplayBodyRef),
    /// A Soccar static body with unique captured bounds.
    World {
        /// Captured AABB minimum, in Bullet units.
        min: Vec3A,
        /// Captured AABB maximum, in Bullet units.
        max: Vec3A,
    },
}

fn verified_seed_snapshot(tick: &TickRecord, sections: u16) -> Option<&CollisionSnapshot> {
    let snapshot = tick.replay_state.as_ref()?.collision_snapshot.as_ref()?;
    (snapshot.schema_version == SCHEMA_VERSION
        && snapshot.build_identified
        && snapshot.layout_id == CollisionLayoutId::Current20261102
        && !snapshot.limits_clamped
        && snapshot.verified_sections & sections == sections)
        .then_some(snapshot)
}

/// Native order of the car bodies in one seed.
pub struct NativeCarBodyOrder {
    /// Available car slots in body array order, not proxy ID order.
    pub car_slots: Vec<usize>,
    /// Whether the ball comes before all of the cars in the body array.
    pub ball_first: bool,
}

/// Read the verified seed body array. Do not sort by catalog index.
pub fn native_car_body_order(
    tick: &TickRecord,
    car_available: &[bool],
) -> Option<NativeCarBodyOrder> {
    let count = car_available.iter().filter(|&&available| available).count();
    if count < 2 {
        return None;
    }
    let bodies = verified_seed_snapshot(tick, SECTION_BODIES)?
        .bodies
        .as_ref()?;
    if !section_ok(&bodies.report) {
        return None;
    }
    let entries = catalog(&bodies.records).ok()?;
    let ball_first = entries
        .iter()
        .map(|(_, body)| body)
        .find(|body| matches!(body, CatalogBody::Ball | CatalogBody::Car { .. }))
        .is_some_and(|body| matches!(body, CatalogBody::Ball));
    let car_slots: Vec<_> = entries
        .into_iter()
        .filter_map(|(_, body)| match map_body(body, car_available) {
            MapResult::Mapped(ReplayBodyRef::Car { slot }) => Some(usize::from(slot)),
            _ => None,
        })
        .collect();
    (car_slots.len() == count).then_some(NativeCarBodyOrder {
        car_slots,
        ball_first,
    })
}

/// Native broadphase proxy order for one seed row.
pub struct NativeProxyOrder {
    /// Available car slots in ascending native proxy ID order.
    pub car_slots: Vec<usize>,
    /// Number of cars that precede the ball.
    pub ball_position: usize,
}

/// Read the native broadphase proxy order from one seed row.
///
/// Returns `None` unless the row has a verified handles section and a complete
/// body catalog. Returns `None` if an available car or the ball has no unique
/// ID, or if two records use the same ID. The caller must not guess a missing
/// ID. The returned order does not include the numeric IDs.
///
/// The call reads the seed row only. It does not read a scored target row.
#[must_use]
pub fn native_proxy_order(tick: &TickRecord, car_available: &[bool]) -> Option<NativeProxyOrder> {
    let snapshot = verified_seed_snapshot(tick, SECTION_BODIES | SECTION_HANDLES)?;
    let bodies = snapshot.bodies.as_ref()?;
    let handles = snapshot.handles.as_ref()?;
    if !section_ok(&bodies.report) || !section_ok(&handles.report) {
        return None;
    }

    let entries = catalog(&bodies.records).ok()?;
    let count = car_available.iter().filter(|&&available| available).count();
    let mut ordered = Vec::with_capacity(count + 1);
    for handle in &handles.records {
        let catalog_body = lookup(&entries, handle.client_catalog_index).ok()?;
        let MapResult::Mapped(body) = map_body(catalog_body, car_available) else {
            continue;
        };
        let id = handle.unique_id;
        if id == 0
            || ordered
                .iter()
                .any(|&(other_id, other_body)| id == other_id || body == other_body)
        {
            return None;
        }
        ordered.push((id, body));
    }
    if ordered.len() != count + 1 {
        return None;
    }

    ordered.sort_unstable_by_key(|&(id, _)| id);
    let ball_position = ordered
        .iter()
        .position(|&(_, body)| body == ReplayBodyRef::Ball)?;
    let car_slots = ordered
        .into_iter()
        .filter_map(|(_, body)| match body {
            ReplayBodyRef::Car { slot } => Some(usize::from(slot)),
            ReplayBodyRef::Ball => None,
        })
        .collect();
    Some(NativeProxyOrder {
        car_slots,
        ball_position,
    })
}

/// Read the stored dynamic proxy bounds in the captured body order.
/// Do not use a pose to recalculate these bounds. They belong to the last
/// collision detection, before the checkpoint pose was integrated.
pub fn native_proxy_bounds(
    tick: &TickRecord,
    car_available: &[bool],
) -> Option<Vec<(ReplayBodyRef, Vec3A, Vec3A)>> {
    let bodies = verified_seed_snapshot(tick, SECTION_BODIES)?
        .bodies
        .as_ref()?;
    if !section_ok(&bodies.report) {
        return None;
    }
    let entries = catalog(&bodies.records).ok()?;
    let mut bounds = Vec::new();
    for body in &bodies.records {
        let MapResult::Mapped(id) =
            map_body(lookup(&entries, body.catalog_index).ok()?, car_available)
        else {
            continue;
        };
        if !body.has_broadphase_handle || body.broadphase_unique_id <= 0 {
            return None;
        }
        bounds.push((id, body.stored_aabb_min.into(), body.stored_aabb_max.into()));
    }
    Some(bounds)
}

/// Why a capture was not restored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionReplaySkip {
    /// The row has no collision snapshot.
    NoSnapshot,
    /// The state row index is outside the recording.
    MissingRow,
    /// The schema version is not the verified version.
    UnknownSchema {
        /// Version from the capture.
        version: u16,
    },
    /// The capture does not identify the build.
    UnidentifiedBuild,
    /// The capture layout is not the verified layout.
    UnverifiedLayout {
        /// Layout from the capture.
        layout: CollisionLayoutId,
    },
    /// The capture sets the limit-clamped flag.
    LimitsClamped,
    /// A required section is not verified for the build.
    SectionNotVerified {
        /// Verified section mask.
        verified: u16,
    },
    /// The bodies section is absent or incomplete.
    BodiesIncomplete,
    /// The manifolds section is absent or incomplete.
    ManifoldsIncomplete,
    /// The manifold order is not the stored dispatcher order.
    NotDispatcherOrder {
        /// Order from the capture.
        order: CollisionManifoldOrder,
    },
    /// A point field mask misses a required field or holds an unverified
    /// field.
    PointFieldsUnverified {
        /// Point field mask of the manifold.
        mask: u32,
    },
    /// Two body records use the same catalog index.
    DuplicateCatalogIndex {
        /// The repeated catalog index.
        catalog_index: i32,
    },
    /// The capture holds more than one ball body.
    AmbiguousBall,
    /// Two car bodies use the same car slot.
    DuplicateCarSlot {
        /// The repeated car slot.
        car_slot: u8,
    },
    /// A manifold names a catalog index without a body record.
    UnknownCatalogIndex {
        /// The missing catalog index.
        catalog_index: i32,
    },
    /// A manifold point count contradicts its record.
    PointCountMismatch {
        /// Index of the manifold in the stored order.
        manifold: usize,
    },
    /// A required point field is absent from a point.
    PointFieldMissing {
        /// Index of the manifold in the stored order.
        manifold: usize,
        /// Index of the point in the manifold.
        point: usize,
    },
    /// The capture holds the same covered body pair twice.
    DuplicatePair {
        /// Index of the second manifold in the stored order.
        manifold: usize,
    },
}

impl Display for CollisionReplaySkip {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSnapshot => formatter.write_str("the row has no collision snapshot"),
            Self::MissingRow => formatter.write_str("the state row index is outside the recording"),
            Self::UnknownSchema { version } => {
                write!(
                    formatter,
                    "collision schema {version} is not {SCHEMA_VERSION}"
                )
            }
            Self::UnidentifiedBuild => formatter.write_str("the collision capture has no build"),
            Self::UnverifiedLayout { layout } => {
                write!(
                    formatter,
                    "collision layout {layout:?} is not the verified layout"
                )
            }
            Self::LimitsClamped => formatter.write_str("a collision limit clamped a native count"),
            Self::SectionNotVerified { verified } => write!(
                formatter,
                "collision section mask {verified:#06x} misses {REQUIRED_SECTIONS:#06x}"
            ),
            Self::BodiesIncomplete => {
                formatter.write_str("the collision body section is incomplete")
            }
            Self::ManifoldsIncomplete => {
                formatter.write_str("the collision manifold section is incomplete")
            }
            Self::NotDispatcherOrder { order } => {
                write!(
                    formatter,
                    "collision manifold order {order:?} is not stored order"
                )
            }
            Self::PointFieldsUnverified { mask } => write!(
                formatter,
                "collision point mask {mask:#06x} is not verified"
            ),
            Self::DuplicateCatalogIndex { catalog_index } => {
                write!(formatter, "catalog index {catalog_index} is not unique")
            }
            Self::AmbiguousBall => formatter.write_str("the capture holds more than one ball"),
            Self::DuplicateCarSlot { car_slot } => {
                write!(formatter, "car slot {car_slot} is not unique")
            }
            Self::UnknownCatalogIndex { catalog_index } => {
                write!(formatter, "catalog index {catalog_index} has no body")
            }
            Self::PointCountMismatch { manifold } => {
                write!(
                    formatter,
                    "manifold {manifold} point count contradicts its record"
                )
            }
            Self::PointFieldMissing { manifold, point } => {
                write!(
                    formatter,
                    "manifold {manifold} point {point} misses a required field"
                )
            }
            Self::DuplicatePair { manifold } => {
                write!(formatter, "manifold {manifold} repeats a covered body pair")
            }
        }
    }
}

impl std::error::Error for CollisionReplaySkip {}

/// One body record that a manifold can name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CatalogBody {
    Ball,
    Car {
        slot: u8,
    },
    /// A static body, an unknown body, or a car without a valid slot.
    Other,
}

/// The result of a catalog body lookup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MapResult {
    /// The body maps to an arena body.
    Mapped(ReplayBodyRef),
    /// The body is a car slot without an arena car.
    Unavailable,
    /// The body cannot map to an arena body.
    Unmappable,
}

fn map_body(body: CatalogBody, car_available: &[bool]) -> MapResult {
    match body {
        CatalogBody::Ball => MapResult::Mapped(ReplayBodyRef::Ball),
        CatalogBody::Car { slot }
            if car_available
                .get(usize::from(slot))
                .copied()
                .unwrap_or(false) =>
        {
            MapResult::Mapped(ReplayBodyRef::Car { slot })
        }
        CatalogBody::Car { .. } => MapResult::Unavailable,
        CatalogBody::Other => MapResult::Unmappable,
    }
}

/// Map a car slot or the ball to a small key for pair de-duplication.
fn pair_key(body: ReplayBodyRef) -> u8 {
    match body {
        ReplayBodyRef::Ball => u8::MAX,
        ReplayBodyRef::Car { slot } => slot,
    }
}

/// Build the catalog lookup table from the body records.
fn catalog(records: &[CollisionBody]) -> Result<Vec<(i32, CatalogBody)>, CollisionReplaySkip> {
    let mut entries: Vec<(i32, CatalogBody)> = Vec::with_capacity(records.len());
    let mut has_ball = false;
    let mut car_slots = [false; MAX_CAR_SLOTS];

    for record in records {
        // An uncatalogued body has a negative catalog index. The Soccar world
        // statics all share `-1`. Such a body can never map to an arena body,
        // so it has no lookup entry and no uniqueness requirement.
        if record.catalog_index < 0 {
            continue;
        }

        if entries
            .iter()
            .any(|&(index, _)| index == record.catalog_index)
        {
            return Err(CollisionReplaySkip::DuplicateCatalogIndex {
                catalog_index: record.catalog_index,
            });
        }

        if record.role == CollisionBodyRole::Ball {
            if has_ball {
                return Err(CollisionReplaySkip::AmbiguousBall);
            }
            has_ball = true;
            entries.push((record.catalog_index, CatalogBody::Ball));
            continue;
        }

        if record.role == CollisionBodyRole::Car {
            let slot = record.car_slot;
            if slot > MAX_CAR_SLOT {
                entries.push((record.catalog_index, CatalogBody::Other));
                continue;
            }
            if car_slots[usize::from(slot)] {
                return Err(CollisionReplaySkip::DuplicateCarSlot { car_slot: slot });
            }
            car_slots[usize::from(slot)] = true;
            entries.push((record.catalog_index, CatalogBody::Car { slot }));
            continue;
        }

        entries.push((record.catalog_index, CatalogBody::Other));
    }

    Ok(entries)
}

fn lookup(
    entries: &[(i32, CatalogBody)],
    catalog_index: i32,
) -> Result<CatalogBody, CollisionReplaySkip> {
    if catalog_index < 0 {
        return Ok(CatalogBody::Other);
    }
    entries
        .iter()
        .find(|&&(index, _)| index == catalog_index)
        .map(|&(_, body)| body)
        .ok_or(CollisionReplaySkip::UnknownCatalogIndex { catalog_index })
}

/// Resolve the dynamic body and the static body of one non-dynamic manifold.
///
/// The snapshot indices validate the catalog index of both body records. The
/// returned flag is true when the dynamic body is captured body A.
fn world_pair<'a>(
    record: &CollisionManifold,
    bodies: &'a [CollisionBody],
    mapped: (MapResult, MapResult),
) -> Option<(ReplayBodyRef, &'a CollisionBody, bool)> {
    let a = bodies.get(usize::try_from(record.body0_snapshot_index).ok()?)?;
    let b = bodies.get(usize::try_from(record.body1_snapshot_index).ok()?)?;
    if a.catalog_index != record.body0_catalog_index
        || b.catalog_index != record.body1_catalog_index
    {
        return None;
    }
    match mapped {
        (MapResult::Mapped(dynamic), MapResult::Unmappable) => Some((dynamic, b, true)),
        (MapResult::Unmappable, MapResult::Mapped(dynamic)) => Some((dynamic, a, false)),
        _ => None,
    }
}

/// Read bounds that identify one Soccar static body in the capture.
fn unique_captured_world_bounds(
    world: &CollisionBody,
    bodies: &[CollisionBody],
) -> Option<(Vec3A, Vec3A, Option<SoccarPlane>)> {
    if world.role != CollisionBodyRole::WorldStatic {
        return None;
    }
    let min = Vec3A::from_array(world.stored_aabb_min);
    let max = Vec3A::from_array(world.stored_aabb_max);
    let plane = SoccarPlane::from_captured_bounds(min, max);
    if plane.is_none() && !is_soccar_world_mesh_aabb(min, max) {
        return None;
    }
    let duplicate = bodies.iter().any(|other| {
        other.role == CollisionBodyRole::WorldStatic
            && !std::ptr::eq(other, world)
            && match plane {
                Some(plane) => SoccarPlane::from_captured_bounds(
                    other.stored_aabb_min.into(),
                    other.stored_aabb_max.into(),
                )
                .is_some_and(|other| other.matches(plane)),
                None => {
                    other.stored_aabb_min == world.stored_aabb_min
                        && other.stored_aabb_max == world.stored_aabb_max
                }
            }
    });
    (!duplicate).then_some((min, max, plane))
}

/// Map a verified world pair with a unique mesh bound or plane face.
fn seed_world_pair(
    (dynamic, world, dynamic_is_body0): (ReplayBodyRef, &CollisionBody, bool),
    bodies: &[CollisionBody],
    record: &CollisionManifold,
    manifold_index: usize,
) -> Option<SeedWorldPair> {
    let (aabb_min, aabb_max, plane) = unique_captured_world_bounds(world, bodies)?;
    let points = static_points(record, manifold_index, dynamic_is_body0);
    Some(match plane {
        Some(plane) => SeedWorldPair::Plane {
            dynamic,
            plane,
            points,
        },
        None => SeedWorldPair::Mesh {
            dynamic,
            aabb_min,
            aabb_max,
            points,
        },
    })
}

/// Read captured static contact points in `(dynamic, static)` order.
///
/// Return an empty list when a point field is missing or not verified.
fn static_points(
    record: &CollisionManifold,
    manifold_index: usize,
    dynamic_is_body0: bool,
) -> Vec<CollisionReplayPoint> {
    let mask = record.point_field_mask;
    if mask & REQUIRED_POINT_FIELDS != REQUIRED_POINT_FIELDS || mask & !POINT_FIELD_CORE_MASK != 0 {
        return Vec::new();
    }

    let mut points = Vec::with_capacity(record.points.len());
    for (index, source) in record.points.iter().enumerate() {
        let Ok(point) = point(manifold_index, index, source) else {
            return Vec::new();
        };
        points.push(if dynamic_is_body0 {
            point
        } else {
            CollisionReplayPoint {
                local_point_a: point.local_point_b,
                local_point_b: point.local_point_a,
                position_world_on_a: point.position_world_on_b,
                position_world_on_b: point.position_world_on_a,
                normal_world_on_b: -point.normal_world_on_b,
                distance: point.distance,
            }
        });
    }
    points
}

/// Read one point.
///
/// The caller has already checked the point field mask.
fn point(
    manifold: usize,
    index: usize,
    source: &rocketsim_test::rlpr::CollisionManifoldPoint,
) -> Result<CollisionReplayPoint, CollisionReplaySkip> {
    let field_missing = CollisionReplaySkip::PointFieldMissing {
        manifold,
        point: index,
    };
    Ok(CollisionReplayPoint {
        local_point_a: source
            .local_point_a
            .map(glam::Vec3A::from_array)
            .ok_or(field_missing)?,
        local_point_b: source
            .local_point_b
            .map(glam::Vec3A::from_array)
            .ok_or(field_missing)?,
        position_world_on_a: source
            .position_world_on_a
            .map(glam::Vec3A::from_array)
            .ok_or(field_missing)?,
        position_world_on_b: source
            .position_world_on_b
            .map(glam::Vec3A::from_array)
            .ok_or(field_missing)?,
        normal_world_on_b: source
            .normal_world_on_b
            .map(glam::Vec3A::from_array)
            .ok_or(field_missing)?,
        distance: source.distance1.ok_or(field_missing)?,
    })
}

/// Select the covered manifolds of one capture.
///
/// `car_available` holds one flag per recorded car slot. A manifold that
/// names an unavailable slot is counted and skipped, because the arena has no
/// body to attach it to.
///
/// # Errors
///
/// Returns [`CollisionReplaySkip`] when the capture cannot be restored
/// without a guess. A skip covers the whole row. It never returns a partial
/// state for a partially readable snapshot.
pub fn extract(
    snapshot: Option<&CollisionSnapshot>,
    car_available: &[bool],
) -> Result<CollisionReplayExtract, CollisionReplaySkip> {
    let snapshot = snapshot.ok_or(CollisionReplaySkip::NoSnapshot)?;

    if snapshot.schema_version != SCHEMA_VERSION {
        return Err(CollisionReplaySkip::UnknownSchema {
            version: snapshot.schema_version,
        });
    }
    if !snapshot.build_identified {
        return Err(CollisionReplaySkip::UnidentifiedBuild);
    }
    if snapshot.layout_id != CollisionLayoutId::Current20261102 {
        return Err(CollisionReplaySkip::UnverifiedLayout {
            layout: snapshot.layout_id,
        });
    }
    if snapshot.limits_clamped {
        return Err(CollisionReplaySkip::LimitsClamped);
    }
    if snapshot.verified_sections & REQUIRED_SECTIONS != REQUIRED_SECTIONS {
        return Err(CollisionReplaySkip::SectionNotVerified {
            verified: snapshot.verified_sections,
        });
    }

    let bodies = snapshot
        .bodies
        .as_ref()
        .filter(|section| section_ok(&section.report))
        .ok_or(CollisionReplaySkip::BodiesIncomplete)?;

    let manifolds = snapshot
        .manifolds
        .as_ref()
        .filter(|section| section_ok(&section.report))
        .ok_or(CollisionReplaySkip::ManifoldsIncomplete)?;

    if manifolds.order != CollisionManifoldOrder::DispatcherStored {
        return Err(CollisionReplaySkip::NotDispatcherOrder {
            order: manifolds.order,
        });
    }

    let entries = catalog(&bodies.records)?;
    let mut summary = CollisionReplaySummary {
        native_manifolds: manifolds.records.len(),
        ..CollisionReplaySummary::default()
    };
    let mut state = CollisionReplayState::default();
    let mut pairs: Vec<(u8, u8)> = Vec::with_capacity(manifolds.records.len());
    let mut world_slots = Vec::<(ReplayBodyRef, &CollisionBody, Option<SeedWorldSlot>)>::new();

    for (manifold_index, record) in manifolds.records.iter().enumerate() {
        let mask = record.point_field_mask;
        if usize::from(record.point_count) != record.points.len() {
            return Err(CollisionReplaySkip::PointCountMismatch {
                manifold: manifold_index,
            });
        }

        summary.point_field_mask |= mask;
        summary.native_points += record.points.len();

        let mapped0 = map_body(lookup(&entries, record.body0_catalog_index)?, car_available);
        let mapped1 = map_body(lookup(&entries, record.body1_catalog_index)?, car_available);
        let (MapResult::Mapped(body0), MapResult::Mapped(body1)) = (mapped0, mapped1) else {
            if let Some(pair @ (dynamic, world, _)) =
                world_pair(record, &bodies.records, (mapped0, mapped1))
                && world.role == CollisionBodyRole::WorldStatic
            {
                if let Some((_, _, slot)) = world_slots
                    .iter_mut()
                    .find(|(body, other, _)| *body == dynamic && std::ptr::eq(*other, world))
                {
                    // No single slot represents a pair that appears twice.
                    *slot = None;
                } else if let Some(pair) =
                    seed_world_pair(pair, &bodies.records, record, manifold_index)
                {
                    world_slots.push((
                        dynamic,
                        world,
                        Some(SeedWorldSlot {
                            before: state.manifolds.len(),
                            pair,
                        }),
                    ));
                }
            }

            summary.skipped_manifolds += 1;
            if mapped0 == MapResult::Unavailable || mapped1 == MapResult::Unavailable {
                summary.skipped_unavailable_manifolds += 1;
            } else {
                summary.skipped_unmappable_manifolds += 1;
            }
            continue;
        };

        // The mask matters only for a manifold that this restore can build.
        // A skipped static manifold cannot refuse the row.
        if mask & REQUIRED_POINT_FIELDS != REQUIRED_POINT_FIELDS
            || mask & !POINT_FIELD_CORE_MASK != 0
        {
            return Err(CollisionReplaySkip::PointFieldsUnverified { mask });
        }

        let key = (
            pair_key(body0).min(pair_key(body1)),
            pair_key(body0).max(pair_key(body1)),
        );
        if pairs.contains(&key) {
            return Err(CollisionReplaySkip::DuplicatePair {
                manifold: manifold_index,
            });
        }
        pairs.push(key);

        let mut points = Vec::with_capacity(record.points.len());
        for (point_index, source) in record.points.iter().enumerate() {
            points.push(point(manifold_index, point_index, source)?);
        }

        summary.covered_manifolds += 1;
        summary.covered_points += points.len();
        state.manifolds.push(CollisionReplayManifold {
            body0,
            body1,
            contact_breaking_threshold: record.contact_breaking_threshold,
            contact_processing_threshold: record.contact_processing_threshold,
            points,
        });
    }

    let mut pair_order = Vec::new();
    if snapshot.verified_sections & SECTION_PAIRS != 0
        && let Some(pairs) = snapshot
            .pairs
            .as_ref()
            .filter(|section| section_ok(&section.report))
    {
        let client = |proxy, index| {
            captured_pair_body(&entries, car_available, &bodies.records, proxy, index)
        };
        for record in &pairs.records {
            if !record.algorithm_present {
                continue;
            }
            let (Some(a), Some(b)) = (
                client(record.proxy0_unique_id, record.client0_catalog_index),
                client(record.proxy1_unique_id, record.client1_catalog_index),
            ) else {
                continue;
            };
            if matches!(
                (a, b),
                (
                    CapturedPairBody::World { .. },
                    CapturedPairBody::World { .. }
                )
            ) {
                continue;
            }
            if a == b || pair_order.contains(&(a, b)) || pair_order.contains(&(b, a)) {
                // An invalid pair leaves no verified order to restore.
                pair_order.clear();
                break;
            }
            pair_order.push((a, b));
        }
    }

    Ok(CollisionReplayExtract {
        state,
        summary,
        world_slots: world_slots
            .into_iter()
            .filter_map(|(_, _, slot)| slot)
            .collect(),
        pair_order,
    })
}

/// Resolve a proxy ID only when it names one body and its catalog index agrees.
fn captured_pair_body(
    entries: &[(i32, CatalogBody)],
    car_available: &[bool],
    bodies: &[CollisionBody],
    proxy_id: i32,
    index: i32,
) -> Option<CapturedPairBody> {
    if proxy_id <= 0 {
        return None;
    }
    let mut matching = bodies
        .iter()
        .filter(|body| body.has_broadphase_handle && body.broadphase_unique_id == proxy_id);
    let body = matching.next()?;
    if body.catalog_index != index || matching.next().is_some() {
        return None;
    }
    match map_body(lookup(entries, index).ok()?, car_available) {
        MapResult::Mapped(dynamic) => Some(CapturedPairBody::Dynamic(dynamic)),
        MapResult::Unmappable => {
            let (min, max, _) = unique_captured_world_bounds(body, bodies)?;
            Some(CapturedPairBody::World { min, max })
        }
        MapResult::Unavailable => None,
    }
}

/// Read the car availability flags of one row.
fn car_available(tick: &TickRecord) -> Vec<bool> {
    tick.car_records
        .iter()
        .take(MAX_CAR_SLOTS)
        .map(|car| car.is_available())
        .collect()
}

/// True when a collision section is complete and readable.
fn section_ok(report: &CollisionSectionReport) -> bool {
    report.status == CollisionSectionStatus::Ok
        && !report.truncated
        && report.dropped_count == 0
        && report.skipped_count == 0
}

/// Select the covered manifolds of one row.
///
/// # Errors
///
/// Returns [`CollisionReplaySkip`] when the row has no usable capture.
pub fn extract_for_row(tick: &TickRecord) -> Result<CollisionReplayExtract, CollisionReplaySkip> {
    let snapshot = tick
        .replay_state
        .as_ref()
        .and_then(|ext| ext.collision_snapshot.as_ref());
    extract(snapshot, &car_available(tick))
}

/// Select the covered manifolds of one row with an explicit car availability
/// mask.
///
/// Pass the arena slot map when it can be more restrictive than the row, for
/// example a fixed partial roster. A manifold that names an unavailable slot
/// is then counted and skipped, so the row stays atomic.
///
/// # Errors
///
/// Returns the same values as [`extract`].
pub fn extract_for_row_with_availability(
    tick: &TickRecord,
    car_available: &[bool],
) -> Result<CollisionReplayExtract, CollisionReplaySkip> {
    let snapshot = tick
        .replay_state
        .as_ref()
        .and_then(|ext| ext.collision_snapshot.as_ref());
    extract(snapshot, car_available)
}

/// Select the manifold state that belongs to one recorded state row.
///
/// The collision group of row `N` is the state at the start of the step from
/// row `N` to row `N + 1`. Use row `N`, not row `N + 1`. The function is a
/// bounds-checked alias of `extract_for_row(&ticks[state_index])`.
///
/// # Errors
///
/// Returns [`CollisionReplaySkip::MissingRow`] when `state_index` is outside
/// the recording, and the other [`CollisionReplaySkip`] values from
/// [`extract_for_row`].
pub fn extract_for_state(
    ticks: &[TickRecord],
    state_index: usize,
) -> Result<CollisionReplayExtract, CollisionReplaySkip> {
    let tick = ticks
        .get(state_index)
        .ok_or(CollisionReplaySkip::MissingRow)?;
    extract_for_row(tick)
}

/// Residual below which two body poses cannot be separated, in Bullet units.
///
/// Two percent of the ball radius. A body that moves less than this between
/// rows gives no phase evidence.
const WITNESS_TIE_BT: f32 = 1.0e-2;

/// Relative margin below which two witness fits are indistinguishable.
///
/// A rotating body can make the current pose fit a stale witness slightly
/// better than the previous pose. Measured on the 2026-11-03 corpus, the
/// largest one-step turning case differs by one percent. Ten percent keeps
/// that case as ambiguous and still separates a real phase flip, which differs
/// by one order of magnitude.
const WITNESS_PHASE_RELATIVE_MARGIN: f32 = 0.1;

/// Which body pose a captured contact witness describes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WitnessPhase {
    /// The witness fits the previous row pose. This is the expected phase.
    ///
    /// The recorder samples before the game step, and a witness is only
    /// recomputed during a collision dispatch. The next dispatch refreshes the
    /// witness from the local anchor.
    PreviousStep,
    /// The witness fits the current row pose materially better than the
    /// previous row.
    ///
    /// This is a recorder-change signal: a capture after the step dispatch
    /// would look like this. It is a diagnostic, not a gate.
    CurrentStep,
    /// Both poses fit within [`WITNESS_TIE_BT`].
    Ambiguous,
    /// No point had both body poses.
    Unmeasurable,
}

impl Display for WitnessPhase {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::PreviousStep => "previous step",
            Self::CurrentStep => "current step",
            Self::Ambiguous => "ambiguous",
            Self::Unmeasurable => "unmeasurable",
        })
    }
}

/// Phase measurement over a set of rows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WitnessPhaseReport {
    /// Rows with at least one measurable point.
    pub rows_checked: usize,
    /// Rows whose witness fits the previous row pose.
    pub previous_step: usize,
    /// Rows whose witness fits the current row pose better.
    pub current_step: usize,
    /// Rows that both poses fit.
    pub ambiguous: usize,
    /// Rows with no measurable point.
    pub unmeasurable: usize,
    /// Largest previous-row residual, in Bullet units.
    pub max_previous_residual_bt: f32,
    /// Largest current-row residual, in Bullet units.
    pub max_current_residual_bt: f32,
}

impl WitnessPhaseReport {
    /// True when no checked row fits the current pose materially better than
    /// the previous pose.
    ///
    /// Use it to report the recorder phase. Do not use it to reject a row.
    #[must_use]
    pub fn is_pre_transition(&self) -> bool {
        self.current_step == 0 && self.previous_step > 0
    }
}

impl Display for WitnessPhaseReport {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "phase previous {} current {} ambiguous {} unmeasurable {} of {}, residual previous {} current {}",
            self.previous_step,
            self.current_step,
            self.ambiguous,
            self.unmeasurable,
            self.rows_checked,
            self.max_previous_residual_bt,
            self.max_current_residual_bt
        )
    }
}

/// Body transform of one row, in Bullet units.
fn record_transform(tick: &TickRecord, body: ReplayBodyRef) -> Option<glam::Affine3A> {
    let phys: rocketsim::PhysState = match body {
        ReplayBodyRef::Ball => {
            if !tick.ball_available() {
                return None;
            }
            tick.ball_record.into()
        }
        ReplayBodyRef::Car { slot } => {
            let car = tick.car_records.get(usize::from(slot))?;
            if !car.is_available() {
                return None;
            }
            car.phys.into()
        }
    };
    Some(glam::Affine3A {
        matrix3: phys.rot_mat,
        translation: phys.pos * rocketsim::consts::UU_TO_BT,
    })
}

/// Mean witness residual of one state against two body pose rows.
///
/// Both values use the same point set: a point counts only when both pose rows
/// have a transform for both bodies.
fn witness_residuals(
    previous: &TickRecord,
    current: &TickRecord,
    state: &CollisionReplayState,
) -> Option<(f32, f32)> {
    let mut previous_sum = 0.0f32;
    let mut current_sum = 0.0f32;
    let mut count = 0usize;
    for manifold in &state.manifolds {
        let (Some(previous0), Some(previous1)) = (
            record_transform(previous, manifold.body0),
            record_transform(previous, manifold.body1),
        ) else {
            continue;
        };
        let (Some(current0), Some(current1)) = (
            record_transform(current, manifold.body0),
            record_transform(current, manifold.body1),
        ) else {
            continue;
        };
        for point in &manifold.points {
            previous_sum += previous0
                .transform_point3a(point.local_point_a)
                .distance(point.position_world_on_a)
                .max(
                    previous1
                        .transform_point3a(point.local_point_b)
                        .distance(point.position_world_on_b),
                );
            current_sum += current0
                .transform_point3a(point.local_point_a)
                .distance(point.position_world_on_a)
                .max(
                    current1
                        .transform_point3a(point.local_point_b)
                        .distance(point.position_world_on_b),
                );
            count += 1;
        }
    }
    (count > 0).then(|| (previous_sum / count as f32, current_sum / count as f32))
}

/// Measure which body pose the captured contact witnesses describe.
///
/// Run this once for a recording before you restore any row of it. The
/// recorder phase is a property of the recorder build, not of one row.
///
/// `max_rows` bounds the scan. Pass `usize::MAX` to check every row.
#[must_use]
pub fn classify_witness_phase(ticks: &[TickRecord], max_rows: usize) -> WitnessPhaseReport {
    let mut report = WitnessPhaseReport::default();
    for index in 1..ticks.len().min(max_rows) {
        let has_snapshot = ticks[index]
            .replay_state
            .as_ref()
            .and_then(|ext| ext.collision_snapshot.as_ref())
            .is_some();
        if !has_snapshot {
            continue;
        }
        let Ok(extracted) = extract_for_row(&ticks[index]) else {
            continue;
        };
        if extracted.summary.covered_points == 0 {
            continue;
        }

        let residuals = witness_residuals(&ticks[index - 1], &ticks[index], &extracted.state);
        let Some((previous, current)) = residuals else {
            report.unmeasurable += 1;
            report.rows_checked += 1;
            continue;
        };

        report.rows_checked += 1;
        report.max_previous_residual_bt = report.max_previous_residual_bt.max(previous);
        report.max_current_residual_bt = report.max_current_residual_bt.max(current);

        match classify_witness(previous, current) {
            WitnessPhase::PreviousStep => report.previous_step += 1,
            WitnessPhase::CurrentStep => report.current_step += 1,
            WitnessPhase::Ambiguous => report.ambiguous += 1,
            WitnessPhase::Unmeasurable => report.unmeasurable += 1,
        }
    }
    report
}

/// Classify one row from its two pose residuals.
fn classify_witness(previous: f32, current: f32) -> WitnessPhase {
    let small = previous <= WITNESS_TIE_BT && current <= WITNESS_TIE_BT;
    let indistinguishable =
        (previous - current).abs() <= previous.max(current) * WITNESS_PHASE_RELATIVE_MARGIN;
    if small || indistinguishable {
        WitnessPhase::Ambiguous
    } else if previous < current {
        WitnessPhase::PreviousStep
    } else {
        WitnessPhase::CurrentStep
    }
}

#[cfg(test)]
mod tests {
    use rocketsim_test::{
        replay::collision::HalfSpaceFace,
        rlpr::{
            CollisionManifold, CollisionManifoldPoint, CollisionManifoldsSection,
            CollisionResolverTrace, CollisionSourcePath,
            collision_snapshot::{CollisionBodiesSection, CollisionSectionReport},
        },
    };

    use super::*;

    /// Extract with every car slot available. Specific tests pass their own
    /// availability flags to [`extract`].
    fn extract(
        snapshot: Option<&CollisionSnapshot>,
    ) -> Result<CollisionReplayExtract, CollisionReplaySkip> {
        super::extract(snapshot, &[true; MAX_CAR_SLOTS])
    }

    fn body(catalog_index: i32, role: CollisionBodyRole, car_slot: u8) -> CollisionBody {
        CollisionBody {
            catalog_index,
            role,
            car_slot,
            ..CollisionBody::default()
        }
    }

    fn point(offset: f32) -> CollisionManifoldPoint {
        CollisionManifoldPoint {
            local_point_a: Some([offset, 0.0, 0.0]),
            local_point_b: Some([offset, 0.0, 0.0]),
            position_world_on_a: Some([offset, 0.0, 1.0]),
            position_world_on_b: Some([offset, 0.0, 0.9]),
            normal_world_on_b: Some([0.0, 0.0, 1.0]),
            distance1: Some(-0.1),
            lifetime: Some(3),
            ..CollisionManifoldPoint::default()
        }
    }

    fn manifold(body0: i32, body1: i32, points: Vec<CollisionManifoldPoint>) -> CollisionManifold {
        CollisionManifold {
            body0_catalog_index: body0,
            body1_catalog_index: body1,
            contact_breaking_threshold: 0.02,
            contact_processing_threshold: 1.0e30,
            point_count: points.len() as u8,
            non_positive_distance_point_count: points.len() as u8,
            point_field_mask: POINT_FIELD_CORE_MASK,
            points,
            ..CollisionManifold::default()
        }
    }

    fn snapshot(
        bodies: Vec<CollisionBody>,
        manifolds: Vec<CollisionManifold>,
        order: CollisionManifoldOrder,
    ) -> CollisionSnapshot {
        CollisionSnapshot {
            schema_version: SCHEMA_VERSION,
            requested_sections: REQUIRED_SECTIONS,
            verified_sections: REQUIRED_SECTIONS,
            build_identified: true,
            layout_id: CollisionLayoutId::Current20261102,
            source_path: CollisionSourcePath::EngineSceneChain,
            section_count: 2,
            resolver: CollisionResolverTrace::default(),
            bodies: Some(CollisionBodiesSection {
                report: CollisionSectionReport {
                    status: CollisionSectionStatus::Ok,
                    ..CollisionSectionReport::default()
                },
                records: bodies,
            }),
            manifolds: Some(CollisionManifoldsSection {
                report: CollisionSectionReport {
                    status: CollisionSectionStatus::Ok,
                    ..CollisionSectionReport::default()
                },
                order,
                records: manifolds,
                ..CollisionManifoldsSection::default()
            }),
            ..CollisionSnapshot::default()
        }
    }

    fn roster() -> Vec<CollisionBody> {
        vec![
            body(0, CollisionBodyRole::Ball, 0xFF),
            body(1, CollisionBodyRole::Car, 0),
            body(2, CollisionBodyRole::Car, 1),
            body(3, CollisionBodyRole::WorldStatic, 0xFF),
        ]
    }

    const MAIN_FLOOR_MIN: [f32; 3] = [-87.0, -124.0, -1.0e18];
    const MAIN_FLOOR_MAX: [f32; 3] = [87.0, 124.0, 0.0];
    const GOAL_FLOOR_MIN: [f32; 3] = [-18.0, -121.0, -1.0e18];
    const GOAL_FLOOR_MAX: [f32; 3] = [18.0, -102.0, 0.0];

    fn static_body(min: [f32; 3], max: [f32; 3]) -> CollisionBody {
        CollisionBody {
            catalog_index: -1,
            role: CollisionBodyRole::WorldStatic,
            activation_state: 5,
            stored_aabb_min: min,
            stored_aabb_max: max,
            ..CollisionBody::default()
        }
    }

    fn manifold_at(
        body0: i32,
        body1: i32,
        snapshot0: i32,
        snapshot1: i32,
        points: Vec<CollisionManifoldPoint>,
    ) -> CollisionManifold {
        CollisionManifold {
            body0_snapshot_index: snapshot0,
            body1_snapshot_index: snapshot1,
            ..manifold(body0, body1, points)
        }
    }

    #[test]
    fn covered_manifolds_keep_stored_order() {
        let capture = snapshot(
            roster(),
            vec![
                manifold(1, 0, vec![point(0.0), point(0.5)]),
                manifold(2, 1, vec![point(0.0)]),
            ],
            CollisionManifoldOrder::DispatcherStored,
        );

        let extract = extract(Some(&capture)).unwrap();

        assert_eq!(extract.state.manifolds.len(), 2);
        assert_eq!(
            extract.state.manifolds[0].body0,
            ReplayBodyRef::Car { slot: 0 }
        );
        assert_eq!(extract.state.manifolds[0].body1, ReplayBodyRef::Ball);
        assert_eq!(extract.state.manifolds[0].points.len(), 2);
        assert_eq!(
            extract.state.manifolds[1].body0,
            ReplayBodyRef::Car { slot: 1 }
        );
        assert_eq!(
            extract.state.manifolds[1].body1,
            ReplayBodyRef::Car { slot: 0 }
        );
        assert_eq!(extract.summary.native_manifolds, 2);
        assert_eq!(extract.summary.covered_manifolds, 2);
        assert_eq!(extract.summary.native_points, 3);
        assert_eq!(extract.summary.covered_points, 3);
        assert!(extract.summary.is_complete_manifold_set());
    }

    #[test]
    fn static_manifolds_are_counted_not_rebuilt() {
        let capture = snapshot(
            roster(),
            vec![
                manifold(1, 3, vec![point(0.0)]),
                manifold(0, 3, vec![]),
                manifold(1, 0, vec![point(0.0)]),
            ],
            CollisionManifoldOrder::DispatcherStored,
        );

        let extract = extract(Some(&capture)).unwrap();

        assert_eq!(extract.state.manifolds.len(), 1);
        assert_eq!(extract.summary.native_manifolds, 3);
        assert_eq!(extract.summary.covered_manifolds, 1);
        assert_eq!(extract.summary.skipped_manifolds, 2);
        assert!(!extract.summary.is_complete_manifold_set());
    }

    #[test]
    fn ball_floor_slots_use_snapshot_index_and_stored_order() {
        // The goal floor and main floor share catalog index -1.
        let capture = snapshot(
            vec![
                body(1, CollisionBodyRole::Car, 0),
                static_body(GOAL_FLOOR_MIN, GOAL_FLOOR_MAX),
                static_body(MAIN_FLOOR_MIN, MAIN_FLOOR_MAX),
                body(0, CollisionBodyRole::Ball, 0xFF),
                body(2, CollisionBodyRole::Car, 1),
            ],
            vec![
                manifold_at(0, -1, 3, 1, vec![]),
                manifold_at(1, 2, 0, 4, vec![point(0.0)]),
                manifold_at(-1, 0, 2, 3, vec![point(0.0)]),
                manifold_at(2, 0, 4, 3, vec![point(0.0)]),
            ],
            CollisionManifoldOrder::DispatcherStored,
        );
        let extract = extract(Some(&capture)).unwrap();
        assert_eq!(extract.state.manifolds.len(), 2);
        assert_eq!(
            extract.world_slots,
            [
                SeedWorldSlot {
                    before: 0,
                    pair: SeedWorldPair::Plane {
                        dynamic: ReplayBodyRef::Ball,
                        plane: SoccarPlane {
                            axis: 2,
                            face: HalfSpaceFace::Max,
                            coordinate: 0.0,
                            bounded_center: Some([0.0, -111.5]),
                        },
                        points: Vec::new(),
                    },
                },
                SeedWorldSlot {
                    before: 1,
                    pair: SeedWorldPair::Plane {
                        dynamic: ReplayBodyRef::Ball,
                        plane: SoccarPlane {
                            axis: 2,
                            face: HalfSpaceFace::Max,
                            coordinate: 0.0,
                            bounded_center: None,
                        },
                        points: vec![CollisionReplayPoint {
                            local_point_a: Vec3A::ZERO,
                            local_point_b: Vec3A::ZERO,
                            position_world_on_a: Vec3A::new(0.0, 0.0, 0.9),
                            position_world_on_b: Vec3A::new(0.0, 0.0, 1.0),
                            normal_world_on_b: Vec3A::new(-0.0, -0.0, -1.0),
                            distance: -0.1,
                        }],
                    },
                },
            ]
        );
    }

    #[test]
    fn seed_plane_uses_the_exact_face_and_skips_ambiguity() {
        const WALL_MIN: [f32; 3] = [81.91999, -124.518394, -1.7881393e11];
        const WALL_MAX: [f32; 3] = [9.999999e17, 124.518394, 44.743675];

        let capture = snapshot(
            vec![
                body(0, CollisionBodyRole::Car, 0),
                static_body(WALL_MIN, WALL_MAX),
            ],
            vec![manifold_at(0, -1, 0, 1, vec![])],
            CollisionManifoldOrder::DispatcherStored,
        );
        assert_eq!(
            extract(Some(&capture)).unwrap().world_slots,
            [SeedWorldSlot {
                before: 0,
                pair: SeedWorldPair::Plane {
                    dynamic: ReplayBodyRef::Car { slot: 0 },
                    plane: SoccarPlane {
                        axis: 0,
                        face: HalfSpaceFace::Min,
                        coordinate: 81.91999,
                        bounded_center: None,
                    },
                    points: Vec::new(),
                },
            }]
        );

        // A second world static with the same signature is ambiguous.
        for (min, max) in [(WALL_MIN, WALL_MAX), (GOAL_FLOOR_MIN, GOAL_FLOOR_MAX)] {
            let duplicate = snapshot(
                vec![
                    body(0, CollisionBodyRole::Car, 0),
                    static_body(min, max),
                    static_body(min, max),
                ],
                vec![manifold_at(0, -1, 0, 1, vec![])],
                CollisionManifoldOrder::DispatcherStored,
            );
            assert!(extract(Some(&duplicate)).unwrap().world_slots.is_empty());
        }
    }

    #[test]
    fn seed_slots_keep_world_mesh_order() {
        const MESH_A_MIN: [f32; 3] = [48.0, 66.0, -0.2];
        const MESH_A_MAX: [f32; 3] = [82.0, 102.0, 41.0];
        const MESH_B_MIN: [f32; 3] = [-0.001, 86.0, -0.1];
        const MESH_B_MAX: [f32; 3] = [53.0, 120.0, 41.0];
        let capture = snapshot(
            vec![
                body(0, CollisionBodyRole::Car, 0),
                body(1, CollisionBodyRole::Ball, 0xFF),
                static_body(MESH_A_MIN, MESH_A_MAX),
                static_body(MESH_B_MIN, MESH_B_MAX),
            ],
            vec![
                manifold_at(0, -1, 0, 2, vec![]),
                manifold_at(1, -1, 1, 3, vec![]),
            ],
            CollisionManifoldOrder::DispatcherStored,
        );
        let extract = extract(Some(&capture)).unwrap();
        assert!(extract.state.manifolds.is_empty());
        assert_eq!(
            extract.world_slots,
            [
                SeedWorldSlot {
                    before: 0,
                    pair: SeedWorldPair::Mesh {
                        dynamic: ReplayBodyRef::Car { slot: 0 },
                        aabb_min: Vec3A::from(MESH_A_MIN),
                        aabb_max: Vec3A::from(MESH_A_MAX),
                        points: Vec::new(),
                    },
                },
                SeedWorldSlot {
                    before: 0,
                    pair: SeedWorldPair::Mesh {
                        dynamic: ReplayBodyRef::Ball,
                        aabb_min: Vec3A::from(MESH_B_MIN),
                        aabb_max: Vec3A::from(MESH_B_MAX),
                        points: Vec::new(),
                    },
                },
            ]
        );
    }

    #[test]
    fn seed_mesh_points_follow_the_dynamic_first_order() {
        const MESH_MIN: [f32; 3] = [48.0, 66.0, -0.2];
        const MESH_MAX: [f32; 3] = [82.0, 102.0, 41.0];
        let source = CollisionManifoldPoint {
            local_point_a: Some([1.0, 0.0, 0.0]),
            local_point_b: Some([2.0, 0.0, 0.0]),
            position_world_on_a: Some([3.0, 0.0, 0.0]),
            position_world_on_b: Some([4.0, 0.0, 0.0]),
            normal_world_on_b: Some([0.0, 0.0, 1.0]),
            distance1: Some(-0.1),
            lifetime: Some(3),
            ..CollisionManifoldPoint::default()
        };
        let capture = snapshot(
            vec![
                static_body(MESH_MIN, MESH_MAX),
                body(1, CollisionBodyRole::Car, 0),
            ],
            vec![manifold_at(-1, 1, 0, 1, vec![source.clone()])],
            CollisionManifoldOrder::DispatcherStored,
        );
        let first_extract = extract(Some(&capture)).unwrap();
        let [slot] = first_extract.world_slots.as_slice() else {
            panic!("one mesh slot");
        };
        let SeedWorldPair::Mesh {
            dynamic, points, ..
        } = &slot.pair
        else {
            panic!("mesh slot");
        };
        assert_eq!(*dynamic, ReplayBodyRef::Car { slot: 0 });
        assert_eq!(points.len(), 1);
        // Captured body A is the mesh, so the car is body B. The restore
        // swaps the anchors and negates the normal on body B.
        assert_eq!(points[0].local_point_a, Vec3A::new(2.0, 0.0, 0.0));
        assert_eq!(points[0].local_point_b, Vec3A::new(1.0, 0.0, 0.0));
        assert_eq!(points[0].position_world_on_a, Vec3A::new(4.0, 0.0, 0.0));
        assert_eq!(points[0].position_world_on_b, Vec3A::new(3.0, 0.0, 0.0));
        assert_eq!(points[0].normal_world_on_b, Vec3A::new(0.0, 0.0, -1.0));

        // A static manifold without the verified local B field keeps the slot
        // but does not import a point.
        let mut unverified = manifold_at(-1, 1, 0, 1, vec![source]);
        unverified.point_field_mask = POINT_FIELD_CORE_MASK & !POINT_FIELD_LOCAL_B;
        let capture = snapshot(
            vec![
                static_body(MESH_MIN, MESH_MAX),
                body(1, CollisionBodyRole::Car, 0),
            ],
            vec![unverified],
            CollisionManifoldOrder::DispatcherStored,
        );
        let unverified_extract = extract(Some(&capture)).unwrap();
        let [slot] = unverified_extract.world_slots.as_slice() else {
            panic!("one mesh slot");
        };
        let SeedWorldPair::Mesh { points, .. } = &slot.pair else {
            panic!("mesh slot");
        };
        assert!(points.is_empty());
    }

    #[test]
    fn seed_slots_skip_duplicate_world_mesh_aabbs() {
        const MESH_MIN: [f32; 3] = [48.0, 66.0, -0.2];
        const MESH_MAX: [f32; 3] = [82.0, 102.0, 41.0];
        let capture = snapshot(
            vec![
                body(0, CollisionBodyRole::Car, 0),
                static_body(MESH_MIN, MESH_MAX),
                static_body(MESH_MIN, MESH_MAX),
            ],
            vec![manifold_at(0, -1, 0, 1, vec![])],
            CollisionManifoldOrder::DispatcherStored,
        );
        let extract = extract(Some(&capture)).unwrap();
        assert!(extract.world_slots.is_empty());
    }

    #[test]
    fn ball_floor_slot_needs_an_unambiguous_pair() {
        let ball = body(0, CollisionBodyRole::Ball, 0xFF);
        let floor = static_body(MAIN_FLOOR_MIN, MAIN_FLOOR_MAX);
        let pair = manifold_at(0, -1, 0, 1, vec![]);
        let with_floor = || vec![ball.clone(), floor.clone()];
        let mut two_floors = with_floor();
        two_floors.push(floor.clone());
        for (label, bodies, manifolds) in [
            ("two main floors", two_floors, vec![pair.clone()]),
            ("no manifold", with_floor(), vec![]),
            (
                "duplicate pair",
                with_floor(),
                vec![pair, manifold_at(-1, 0, 1, 0, vec![])],
            ),
            (
                "out-of-range index",
                with_floor(),
                vec![manifold_at(0, -1, 99, 1, vec![])],
            ),
            (
                "wrong catalog index",
                with_floor(),
                vec![manifold_at(0, -2, 0, 1, vec![])],
            ),
        ] {
            let capture = snapshot(bodies, manifolds, CollisionManifoldOrder::DispatcherStored);
            assert!(
                extract(Some(&capture)).unwrap().world_slots.is_empty(),
                "{label}"
            );
        }
    }

    #[test]
    fn incomplete_or_ambiguous_captures_are_refused() {
        let good = snapshot(
            roster(),
            vec![manifold(1, 0, vec![point(0.0)])],
            CollisionManifoldOrder::DispatcherStored,
        );
        assert!(extract(Some(&good)).is_ok());
        assert_eq!(extract(None), Err(CollisionReplaySkip::NoSnapshot));

        let mut unknown_schema = good.clone();
        unknown_schema.schema_version = 2;
        assert_eq!(
            extract(Some(&unknown_schema)),
            Err(CollisionReplaySkip::UnknownSchema { version: 2 })
        );

        let mut other_layout = good.clone();
        other_layout.layout_id = CollisionLayoutId::Ecbc20261019;
        assert_eq!(
            extract(Some(&other_layout)),
            Err(CollisionReplaySkip::UnverifiedLayout {
                layout: CollisionLayoutId::Ecbc20261019
            })
        );

        let mut unresolved = good.clone();
        unresolved.build_identified = false;
        assert_eq!(
            extract(Some(&unresolved)),
            Err(CollisionReplaySkip::UnidentifiedBuild)
        );

        let mut partial = good.clone();
        if let Some(section) = partial.manifolds.as_mut() {
            section.report.status = CollisionSectionStatus::Partial;
        }
        assert_eq!(
            extract(Some(&partial)),
            Err(CollisionReplaySkip::ManifoldsIncomplete)
        );

        let mut solve_order = good.clone();
        if let Some(section) = solve_order.manifolds.as_mut() {
            section.order = CollisionManifoldOrder::SolveInput;
        }
        assert_eq!(
            extract(Some(&solve_order)),
            Err(CollisionReplaySkip::NotDispatcherOrder {
                order: CollisionManifoldOrder::SolveInput
            })
        );

        let mut missing_field = good.clone();
        if let Some(section) = missing_field.manifolds.as_mut() {
            section.records[0].point_field_mask = POINT_FIELD_LOCAL_A;
        }
        assert_eq!(
            extract(Some(&missing_field)),
            Err(CollisionReplaySkip::PointFieldsUnverified {
                mask: POINT_FIELD_LOCAL_A
            })
        );

        let mut unverified_field = good.clone();
        if let Some(section) = unverified_field.manifolds.as_mut() {
            section.records[0].point_field_mask = POINT_FIELD_CORE_MASK | (1 << 9);
        }
        assert_eq!(
            extract(Some(&unverified_field)),
            Err(CollisionReplaySkip::PointFieldsUnverified {
                mask: POINT_FIELD_CORE_MASK | (1 << 9)
            })
        );

        let mut duplicate_pair = good.clone();
        if let Some(section) = duplicate_pair.manifolds.as_mut() {
            section.records.push(manifold(0, 1, vec![]));
        }
        assert_eq!(
            extract(Some(&duplicate_pair)),
            Err(CollisionReplaySkip::DuplicatePair { manifold: 1 })
        );

        let mut two_balls = good.clone();
        if let Some(section) = two_balls.bodies.as_mut() {
            section.records.push(body(4, CollisionBodyRole::Ball, 0xFF));
        }
        assert_eq!(
            extract(Some(&two_balls)),
            Err(CollisionReplaySkip::AmbiguousBall)
        );

        let mut unknown_body = good.clone();
        if let Some(section) = unknown_body.manifolds.as_mut() {
            section.records[0].body1_catalog_index = 9;
        }
        assert_eq!(
            extract(Some(&unknown_body)),
            Err(CollisionReplaySkip::UnknownCatalogIndex { catalog_index: 9 })
        );

        let mut clamped = good.clone();
        clamped.limits_clamped = true;
        assert_eq!(
            extract(Some(&clamped)),
            Err(CollisionReplaySkip::LimitsClamped)
        );

        let mut unverified_section = good.clone();
        unverified_section.verified_sections = SECTION_BODIES;
        assert_eq!(
            extract(Some(&unverified_section)),
            Err(CollisionReplaySkip::SectionNotVerified {
                verified: SECTION_BODIES
            })
        );
    }

    #[test]
    fn unavailable_car_slot_is_counted_not_refused() {
        let capture = snapshot(
            roster(),
            vec![manifold(1, 0, vec![point(0.0)]), manifold(2, 1, vec![])],
            CollisionManifoldOrder::DispatcherStored,
        );
        let mut available = vec![true; MAX_CAR_SLOTS];
        available[1] = false;
        let extract = super::extract(Some(&capture), &available).unwrap();
        assert_eq!(extract.state.manifolds.len(), 1);
        assert_eq!(extract.state.manifolds[0].body1, ReplayBodyRef::Ball);
        assert_eq!(extract.summary.skipped_manifolds, 1);
        assert_eq!(extract.summary.skipped_unavailable_manifolds, 1);
        assert_eq!(extract.summary.skipped_unmappable_manifolds, 0);
    }

    #[test]
    fn shared_uncatalogued_bodies_are_not_duplicates() {
        // Soccar world statics share catalog index -1. A car-world manifold
        // must be skipped, not refused.
        let mut bodies = roster();
        bodies.push(body(-1, CollisionBodyRole::WorldStatic, 0xFF));
        bodies.push(body(-1, CollisionBodyRole::WorldStatic, 0xFF));
        let capture = snapshot(
            bodies,
            vec![manifold(1, -1, vec![]), manifold(2, -1, vec![])],
            CollisionManifoldOrder::DispatcherStored,
        );
        let recovered = extract(Some(&capture)).unwrap();
        assert!(recovered.state.manifolds.is_empty());
        assert_eq!(recovered.summary.skipped_manifolds, 2);

        // A repeated catalogued index is still refused.
        let mut duplicate = roster();
        duplicate.push(body(1, CollisionBodyRole::Car, 2));
        let capture = snapshot(duplicate, vec![], CollisionManifoldOrder::DispatcherStored);
        assert_eq!(
            extract(Some(&capture)),
            Err(CollisionReplaySkip::DuplicateCatalogIndex { catalog_index: 1 })
        );
    }

    #[test]
    fn point_count_and_field_checks_are_per_manifold() {
        let mut capture = snapshot(
            roster(),
            vec![manifold(1, 0, vec![point(0.0)])],
            CollisionManifoldOrder::DispatcherStored,
        );
        if let Some(section) = capture.manifolds.as_mut() {
            section.records[0].point_count = 2;
        }
        assert_eq!(
            extract(Some(&capture)),
            Err(CollisionReplaySkip::PointCountMismatch { manifold: 0 })
        );

        let mut capture = snapshot(
            roster(),
            vec![manifold(1, 0, vec![point(0.0)])],
            CollisionManifoldOrder::DispatcherStored,
        );
        if let Some(section) = capture.manifolds.as_mut() {
            section.records[0].points[0].distance1 = None;
        }
        assert_eq!(
            extract(Some(&capture)),
            Err(CollisionReplaySkip::PointFieldMissing {
                manifold: 0,
                point: 0
            })
        );
    }

    #[test]
    fn witness_phase_classification_follows_the_recorder_order() {
        // The recorder samples before the game step. A captured witness still
        // describes the previous row pose.
        assert_eq!(classify_witness(1.0e-4, 0.3), WitnessPhase::PreviousStep);
        // A capture after the step dispatch would fit the current pose better.
        assert_eq!(classify_witness(0.3, 1.0e-4), WitnessPhase::CurrentStep);
        // A body that does not move gives no evidence either way.
        assert_eq!(classify_witness(1.0e-5, 2.0e-5), WitnessPhase::Ambiguous);
        assert_eq!(classify_witness(0.12, 0.7), WitnessPhase::PreviousStep);
        // A turning body can make the current pose fit a stale witness by a
        // hair. That is not a phase flip.
        assert_eq!(classify_witness(0.3531, 0.3492), WitnessPhase::Ambiguous);
        // A real flip differs by an order of magnitude.
        assert_eq!(classify_witness(0.45, 1.0e-3), WitnessPhase::CurrentStep);
    }

    #[test]
    fn only_the_previous_step_phase_is_pre_transition() {
        let previous = WitnessPhaseReport {
            rows_checked: 10,
            previous_step: 10,
            ..WitnessPhaseReport::default()
        };
        assert!(previous.is_pre_transition());

        let mixed = WitnessPhaseReport {
            rows_checked: 10,
            previous_step: 9,
            current_step: 1,
            ..WitnessPhaseReport::default()
        };
        assert!(!mixed.is_pre_transition());

        let ambiguous = WitnessPhaseReport {
            rows_checked: 10,
            ambiguous: 10,
            ..WitnessPhaseReport::default()
        };
        assert!(!ambiguous.is_pre_transition());

        assert!(previous.to_string().contains("phase previous 10"));
    }

    #[test]
    fn unverified_mask_on_a_skipped_manifold_does_not_refuse_the_row() {
        // A static manifold with an unproven mask cannot refuse the row,
        // because the restore never builds it.
        let mut capture = snapshot(
            roster(),
            vec![
                manifold(1, 3, vec![point(0.0)]),
                manifold(1, 0, vec![point(0.0)]),
            ],
            CollisionManifoldOrder::DispatcherStored,
        );
        if let Some(section) = capture.manifolds.as_mut() {
            section.records[0].point_field_mask = 1 << 9;
        }
        let extracted = extract(Some(&capture)).unwrap();
        assert_eq!(extracted.state.manifolds.len(), 1);
        assert_eq!(extracted.summary.skipped_unmappable_manifolds, 1);

        // The same mask on a covered manifold still refuses the row.
        let mut capture = snapshot(
            roster(),
            vec![manifold(1, 0, vec![point(0.0)])],
            CollisionManifoldOrder::DispatcherStored,
        );
        if let Some(section) = capture.manifolds.as_mut() {
            section.records[0].point_field_mask = 1 << 9;
        }
        assert_eq!(
            extract(Some(&capture)),
            Err(CollisionReplaySkip::PointFieldsUnverified { mask: 1 << 9 })
        );
    }

    #[test]
    fn state_row_must_exist() {
        assert_eq!(
            extract_for_state(&[], 0),
            Err(CollisionReplaySkip::MissingRow)
        );
    }

    #[test]
    fn skip_messages_name_the_reason() {
        assert!(
            CollisionReplaySkip::NotDispatcherOrder {
                order: CollisionManifoldOrder::SolveInput
            }
            .to_string()
            .contains("stored order")
        );
        assert_eq!(
            CollisionReplaySkip::LimitsClamped.to_string(),
            "a collision limit clamped a native count"
        );
        assert_eq!(
            CollisionReplaySkip::UnknownCatalogIndex { catalog_index: 7 }.to_string(),
            "catalog index 7 has no body"
        );
    }
}
