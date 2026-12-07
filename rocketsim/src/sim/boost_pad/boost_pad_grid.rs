use std::{cmp::Ordering, mem::take, sync::Arc};

use glam::Vec3A;

use super::{BoostPad, BoostPadGeometry};
use crate::{
    BoostPadConfig, BoostPadState, Car, CarState, GameMode, MutatorConfig,
    bullet::linear_math::cross_unfused,
    consts::{BT_TO_UU, TICK_RATE, TICK_TIME, UU_TO_BT, boost_pads},
    shared::{Aabb, bvh},
    sim::quantize::position_uu,
};

/// Stored pickup tick for a pad that never gave boost.
const NO_PICKUP_TICK: i64 = i64::MIN;
/// Cached winner for a pad that has no winner.
const NO_WINNER: usize = usize::MAX;

struct MembershipProcessor<'a> {
    pads: &'a [BoostPad],
    touching_car_idxs: &'a mut [Vec<usize>],
    touching_pad_by_car: &'a mut [Option<usize>],
    car_idx: usize,
    from_bt: Vec3A,
    to_bt: Vec3A,
}

impl bvh::ProcessNode for MembershipProcessor<'_> {
    fn process_node(&mut self, pad_idx: usize) {
        if self.touching_pad_by_car[self.car_idx].is_some() {
            return;
        }

        if sweep_hits_cylinder(&self.pads[pad_idx], self.from_bt, self.to_bt) {
            let members = &mut self.touching_car_idxs[pad_idx];
            if !members.contains(&self.car_idx) {
                members.push(self.car_idx);
            }
            self.touching_pad_by_car[self.car_idx] = Some(pad_idx);
        }
    }
}

/// Test the swept car path against a pad pickup cylinder in Bullet units.
///
/// A pad uses a render-frame sample. A car with no horizontal path cannot
/// enter a cylinder by sweeping, so a still car does not acquire a pad.
fn sweep_hits_cylinder(pad: &BoostPad, from_bt: Vec3A, to_bt: Vec3A) -> bool {
    let center = pad.sweep_center_bt();
    let radius_bt = pad.cyl_radius_bt();
    let half_z_bt = boost_pads::SWEEP_HALF_HEIGHT_BT;

    let mut s0 = 0.0f32;
    let mut s1 = 1.0f32;
    let z0 = from_bt.z - center.z;
    let dz = to_bt.z - from_bt.z;
    if dz.abs() < 1e-7 {
        if z0.abs() >= half_z_bt {
            return false;
        }
    } else {
        let ta = (-half_z_bt - z0) / dz;
        let tb = (half_z_bt - z0) / dz;
        s0 = s0.max(ta.min(tb));
        s1 = s1.min(ta.max(tb));
    }

    let ax = from_bt.x - center.x;
    let ay = from_bt.y - center.y;
    let dx = to_bt.x - from_bt.x;
    let dy = to_bt.y - from_bt.y;
    let a = dx * dx + dy * dy;
    let b = ax * dx + ay * dy;
    let c = ax * ax + ay * ay - radius_bt * radius_bt;
    if a < 1e-12 {
        return false;
    }
    let disc = b * b - a * c;
    if disc <= 0.0 {
        return false;
    }
    let root = disc.sqrt();
    let enter = s0.max((-b - root) / a);
    enter < s1.min((-b + root) / a)
}

fn overlaps_values(pad: &BoostPad, pos: Vec3A) -> bool {
    let pad_pos = pad.config().pos;
    let dist_sq_2d = pad_pos.truncate().distance_squared(pos.truncate());
    dist_sq_2d < pad.cyl_radius_sq() && (pos.z - pad_pos.z).abs() <= boost_pads::CYL_HEIGHT
}

fn can_receive_boost(car: &Car, max_boost: f32) -> bool {
    !car.state.is_demoed
        && matches!(
            car.state.boost.partial_cmp(&max_boost),
            Some(Ordering::Less) | None
        )
}

fn hitbox_overlaps_pad_box(pad: &BoostPad, car_center: Vec3A, car: &Car) -> bool {
    let rot = car.state.phys.rot_mat;
    let config = car.info.config;
    let center = car_center + rot * config.hitbox_pos_offset();
    let car_axes = [rot.x_axis, rot.y_axis, rot.z_axis];
    let car_half = config.hitbox_size() * 0.5;
    let pad_half = pad.pad_half();
    let delta = center - pad.config().pos;
    let world_axes = [Vec3A::X, Vec3A::Y, Vec3A::Z];

    for axis in world_axes
        .into_iter()
        .chain(car_axes)
        .chain(car_axes.into_iter().flat_map(|car_axis| {
            world_axes
                .into_iter()
                .map(move |world_axis| cross_unfused(car_axis, world_axis))
        }))
    {
        if axis.length_squared() <= f32::EPSILON {
            continue;
        }

        let pad_radius = pad_half.dot(Vec3A::new(
            world_axes[0].dot(axis).abs(),
            world_axes[1].dot(axis).abs(),
            world_axes[2].dot(axis).abs(),
        ));
        let car_radius = car_half.dot(Vec3A::new(
            car_axes[0].dot(axis).abs(),
            car_axes[1].dot(axis).abs(),
            car_axes[2].dot(axis).abs(),
        ));
        if delta.dot(axis).abs() > pad_radius + car_radius {
            return false;
        }
    }

    true
}

/// Retained pad sampling state for one car.
#[derive(Debug, Clone, Copy)]
struct CarPadSample {
    /// Previous frame sample position, in Bullet units.
    frame_bt: Vec3A,
    /// True when `frame_bt` holds a sample.
    frame_valid: bool,
    /// Last processed end position, in Unreal units.
    last_end_uu: Vec3A,
    /// True when `last_end_uu` holds an end position.
    last_end_valid: bool,
    /// Quantized end position. Reused as the next tick start.
    last_end_quantized: Vec3A,
}

impl CarPadSample {
    const UNSET: Self = Self {
        frame_bt: Vec3A::ZERO,
        frame_valid: false,
        last_end_uu: Vec3A::ZERO,
        last_end_valid: false,
        last_end_quantized: Vec3A::ZERO,
    };
}

/// Frame sample and sweep start for one car in one membership update.
#[derive(Debug, Clone, Copy)]
struct CarSweep {
    /// Frame sample position, in Unreal units.
    frame_uu: Vec3A,
    /// Sweep start position, in Bullet units.
    from_bt: Vec3A,
}

/// Per-arena boost-pad state.
///
/// The immutable layout and BVH are shared through [`BoostPadGeometry`].
/// This type stores only mutable state: pickup ticks, ordered membership,
/// cached winners, and cooldowns and amounts for both pad classes.
#[derive(Debug, Clone)]
pub(crate) struct BoostPadGrid {
    geometry: Arc<BoostPadGeometry>,
    gave_boost_tick_counts: Box<[i64]>,
    touching_car_idxs: Box<[Vec<usize>]>,
    winners: Box<[usize]>,
    touching_pad_by_car: Vec<Option<usize>>,
    /// Retained sampling state for each car.
    car_samples: Vec<CarPadSample>,
    /// Frame samples for the current update. Reused every tick.
    sweep_scratch: Vec<CarSweep>,
    /// `[small, big]` cooldown in seconds.
    max_cooldown: [f32; 2],
    /// `[small, big]` boost amount.
    boost_amount: [f32; 2],
}

impl BoostPadGrid {
    /// Build a grid from a custom pad layout.
    ///
    /// # Panics
    ///
    /// Panics if `pad_configs` is empty.
    pub fn new(pad_configs: &[BoostPadConfig], mutator_config: &MutatorConfig) -> Self {
        Self::with_geometry(
            Arc::new(BoostPadGeometry::from_configs(pad_configs)),
            mutator_config,
        )
    }

    /// Build a grid on the shared default layout for `game_mode`.
    pub fn new_default(game_mode: GameMode, mutator_config: &MutatorConfig) -> Self {
        Self::with_geometry(BoostPadGeometry::default_for(game_mode), mutator_config)
    }

    fn with_geometry(geometry: Arc<BoostPadGeometry>, mutator_config: &MutatorConfig) -> Self {
        let pad_count = geometry.num_pads();

        Self {
            geometry,
            gave_boost_tick_counts: vec![NO_PICKUP_TICK; pad_count].into_boxed_slice(),
            touching_car_idxs: (0..pad_count).map(|_| Vec::new()).collect(),
            winners: vec![NO_WINNER; pad_count].into_boxed_slice(),
            touching_pad_by_car: Vec::new(),
            car_samples: Vec::new(),
            sweep_scratch: Vec::new(),
            max_cooldown: [
                mutator_config.boost_pad_cooldown_small,
                mutator_config.boost_pad_cooldown_big,
            ],
            boost_amount: [
                mutator_config.boost_pad_amount_small,
                mutator_config.boost_pad_amount_big,
            ],
        }
    }

    pub fn pads(&self) -> &[BoostPad] {
        self.geometry.pads()
    }

    pub fn num_pads(&self) -> usize {
        self.geometry.num_pads()
    }

    /// Last tick that gave boost, or `None` when the pad never gave boost.
    pub fn gave_boost_tick_count(&self, pad_idx: usize) -> Option<i64> {
        let tick = self.gave_boost_tick_counts[pad_idx];
        (tick != NO_PICKUP_TICK).then_some(tick)
    }

    pub fn touching_car_idxs(&self, pad_idx: usize) -> &[usize] {
        &self.touching_car_idxs[pad_idx]
    }

    pub fn max_cooldown(&self, pad_idx: usize) -> f32 {
        self.max_cooldown[self.geometry.pads()[pad_idx].class_index()]
    }

    /// Apply runtime cooldown and amount mutators to this arena only.
    pub fn set_mutators(&mut self, mutators: &MutatorConfig) {
        self.max_cooldown = [
            mutators.boost_pad_cooldown_small,
            mutators.boost_pad_cooldown_big,
        ];
        self.boost_amount = [
            mutators.boost_pad_amount_small,
            mutators.boost_pad_amount_big,
        ];
    }

    pub fn reset(&mut self) {
        self.gave_boost_tick_counts.fill(NO_PICKUP_TICK);
        for members in &mut self.touching_car_idxs {
            members.clear();
        }
        self.winners.fill(NO_WINNER);
        self.touching_pad_by_car.fill(None);
        self.car_samples.clear();
    }

    pub(crate) fn remove_car(&mut self, car_idx: usize, cars: &[Car], max_boost: f32) {
        for members in &mut self.touching_car_idxs {
            members.retain_mut(|idx| {
                if *idx == car_idx {
                    return false;
                }
                if *idx > car_idx {
                    *idx -= 1;
                }
                true
            });
        }
        // Cars added since the last membership update have no cache entry yet.
        if car_idx < self.touching_pad_by_car.len() {
            self.touching_pad_by_car.remove(car_idx);
        }
        if car_idx < self.car_samples.len() {
            self.car_samples.remove(car_idx);
        }
        self.refresh_winners(cars, max_boost);
    }

    pub(crate) fn remove_cars(&mut self) {
        for members in &mut self.touching_car_idxs {
            members.clear();
        }
        self.winners.fill(NO_WINNER);
        self.touching_pad_by_car.clear();
        self.car_samples.clear();
    }

    /// Reuse the pad sample's position snap when the raw position matches.
    pub(crate) fn snapped_end_position(&self, car_idx: usize, pos: Vec3A) -> Option<Vec3A> {
        let sample = self.car_samples.get(car_idx)?;
        (sample.last_end_valid && sample.last_end_uu == pos).then_some(sample.last_end_quantized)
    }

    /// Update pad membership for the current cars.
    ///
    /// Returns `true` when at least one car touches a pad. When the result is
    /// `false`, no car can collect boost this tick, so the caller can skip the
    /// per-car award check.
    pub fn update_membership(&mut self, cars: &[Car], max_boost: f32) -> bool {
        self.touching_pad_by_car.resize(cars.len(), None);
        self.touching_pad_by_car.fill(None);
        self.car_samples.resize(cars.len(), CarPadSample::UNSET);

        // Sample each car once per tick at the frame midpoint between the
        // quantized tick-start and current positions. Sweep from the previous
        // sample, or from the tick start when no sample is retained.
        let mut sweeps = take(&mut self.sweep_scratch);
        sweeps.clear();
        for (car_idx, car) in cars.iter().enumerate() {
            let sample = &mut self.car_samples[car_idx];
            let tick_start = car.state.cache.tick_start_pos;
            let continued = sample.last_end_valid && sample.last_end_uu == tick_start;
            let start = if continued {
                sample.last_end_quantized
            } else {
                position_uu(tick_start)
            };
            let end = position_uu(car.state.pos);
            sample.last_end_uu = car.state.pos;
            sample.last_end_valid = true;
            sample.last_end_quantized = end;

            let delta = end - start;
            let frame_uu = start + delta * 0.5;
            let frame_bt = frame_uu * UU_TO_BT;
            let from_bt = if sample.frame_valid && continued {
                let previous = sample.frame_bt;
                let moved = frame_bt - previous;

                if moved.length_squared() <= boost_pads::MAX_SWEEP_TRAVEL_SQ_BT {
                    previous
                } else {
                    frame_bt - delta * UU_TO_BT
                }
            } else {
                frame_bt - delta * UU_TO_BT
            };
            sample.frame_bt = frame_bt;
            sample.frame_valid = !car.state.is_demoed;
            sweeps.push(CarSweep { frame_uu, from_bt });
        }

        let pads = self.geometry.pads();
        let car_samples = &self.car_samples;
        let touching_car_idxs = &mut self.touching_car_idxs;
        let touching_pad_by_car = &mut self.touching_pad_by_car;
        let mut any_touching = false;

        // Pad order resolves duplicate restored membership deterministically.
        for (pad_idx, members) in touching_car_idxs.iter_mut().enumerate() {
            // A pad without retained members has no entry to validate.
            if members.is_empty() {
                continue;
            }

            let pad = &pads[pad_idx];
            members.retain(|&idx| {
                cars.get(idx).is_some_and(|car| {
                    if car.state.is_demoed || touching_pad_by_car[idx].is_some() {
                        return false;
                    }

                    let car_pos = sweeps[idx].frame_uu;
                    if overlaps_values(pad, car_pos) || hitbox_overlaps_pad_box(pad, car_pos, car) {
                        touching_pad_by_car[idx] = Some(pad_idx);
                        any_touching = true;
                        true
                    } else {
                        false
                    }
                })
            });
        }

        let max_pad_z = self.geometry.max_pad_z();
        for (car_idx, car) in cars.iter().enumerate() {
            if car.state.is_demoed || car.state.pos.z > max_pad_z {
                continue;
            }

            // One car can touch one pad. Retention makes discovery unnecessary.
            if touching_pad_by_car[car_idx].is_some() {
                continue;
            }

            let sweep = sweeps[car_idx];
            let from_uu = sweep.from_bt * BT_TO_UU;
            let car_aabb = Aabb::new(from_uu.min(sweep.frame_uu), from_uu.max(sweep.frame_uu));
            let mut processor = MembershipProcessor {
                pads,
                touching_car_idxs: &mut *touching_car_idxs,
                touching_pad_by_car: &mut *touching_pad_by_car,
                car_idx,
                from_bt: sweep.from_bt,
                to_bt: car_samples[car_idx].frame_bt,
            };

            self.geometry
                .bvh_tree()
                .report_aabb_overlapping_node(&mut processor, &car_aabb);

            if touching_pad_by_car[car_idx].is_some() {
                any_touching = true;
            }
        }

        self.sweep_scratch = sweeps;

        if any_touching {
            self.refresh_winners(cars, max_boost);
        } else {
            self.winners.fill(NO_WINNER);
        }

        any_touching
    }

    pub fn refresh_winners(&mut self, cars: &[Car], max_boost: f32) {
        for pad_idx in 0..self.touching_car_idxs.len() {
            let members = &self.touching_car_idxs[pad_idx];
            if members.is_empty() {
                // An empty pad has no winner. Clear a stale cached entry so
                // it cannot award boost.
                if self.winners[pad_idx] != NO_WINNER {
                    self.winners[pad_idx] = NO_WINNER;
                }
                continue;
            }

            self.winners[pad_idx] = members
                .iter()
                .copied()
                .find(|&idx| {
                    cars.get(idx)
                        .is_some_and(|car| can_receive_boost(car, max_boost))
                })
                .unwrap_or(NO_WINNER);
        }
    }

    pub fn refresh_winner(&mut self, pad_idx: usize, cars: &[Car], max_boost: f32) {
        self.winners[pad_idx] = self.touching_car_idxs[pad_idx]
            .iter()
            .copied()
            .find(|&idx| {
                cars.get(idx)
                    .is_some_and(|car| can_receive_boost(car, max_boost))
            })
            .unwrap_or(NO_WINNER);
    }

    /// Restore pad cooldown and ordered membership from a snapshot.
    ///
    /// Membership uses the same de-duplication and order rules as
    /// [`crate::Arena::set_boost_pad_state`].
    pub(crate) fn set_pad_state(
        &mut self,
        pad_idx: usize,
        state: &BoostPadState,
        car_count: usize,
        tick_count: u64,
    ) {
        let class = self.geometry.pads()[pad_idx].class_index();
        let members = &mut self.touching_car_idxs[pad_idx];
        members.clear();

        for car_idx in state.touching_car_idxs.iter().copied() {
            if car_idx < car_count && !members.contains(&car_idx) {
                members.push(car_idx);
            }
        }

        if state.cooldown > 0.0 {
            let max_cooldown = self.max_cooldown[class];
            let time_since_pickup = (max_cooldown - state.cooldown).max(0.0);
            let ticks_since_pickup = (time_since_pickup * TICK_RATE).round() as i64;
            self.gave_boost_tick_counts[pad_idx] = tick_count as i64 - ticks_since_pickup;
        } else {
            self.gave_boost_tick_counts[pad_idx] = NO_PICKUP_TICK;
        }
    }

    /// Award due pads to their retained owners before the car force update.
    /// New contacts still use the post-physics sweep.
    pub(crate) fn give_due_respawn_boosts(
        &mut self,
        cars: &mut [Car],
        mutator_config: &MutatorConfig,
        tick_count: u64,
        mut on_pickup: impl FnMut(usize, usize),
    ) {
        for (car_idx, car) in cars.iter_mut().enumerate() {
            let Some(pad_idx) = self.touching_pad_by_car.get(car_idx).copied().flatten() else {
                continue;
            };
            if self.winners[pad_idx] != car_idx
                || !can_receive_boost(car, mutator_config.car_max_boost_amount)
                || !self
                    .gave_boost_tick_count(pad_idx)
                    .is_some_and(|last| self.cooldown_has_expired(pad_idx, last, tick_count))
            {
                continue;
            }
            let pad = &self.geometry.pads()[pad_idx];
            let pos = position_uu(car.state.pos);
            if overlaps_values(pad, pos) || hitbox_overlaps_pad_box(pad, pos, car) {
                self.give_boost(pad_idx, &mut car.state, mutator_config, tick_count);
                on_pickup(car_idx, pad_idx);
            }
        }
    }

    fn cooldown_has_expired(&self, pad_idx: usize, last_pickup: i64, tick_count: u64) -> bool {
        // The pad sampler reads one phase point per tick. A pad that reaches
        // its cooldown at that point stays retired until the next tick.
        let elapsed = (tick_count as i64 - last_pickup) as f32 * TICK_TIME;
        elapsed > self.max_cooldown(pad_idx) + 0.5 * TICK_TIME
    }

    /// If boost was collected, returns the pad index
    pub(crate) fn maybe_give_car_boost(
        &mut self,
        car_state: &mut CarState,
        mutator_config: &MutatorConfig,
        tick_count: u64,
        car_idx: usize,
    ) -> Option<usize> {
        if car_state.is_demoed {
            return None; // The stored position remains after demolition.
        }
        if car_state.boost >= mutator_config.car_max_boost_amount {
            return None; // Already full on boost
        }

        let pad_idx = self.touching_pad_by_car.get(car_idx).copied().flatten()?;
        if self.winners[pad_idx] != car_idx {
            return None;
        }

        if self
            .gave_boost_tick_count(pad_idx)
            .is_some_and(|last| !self.cooldown_has_expired(pad_idx, last, tick_count))
        {
            return None;
        }
        self.give_boost(pad_idx, car_state, mutator_config, tick_count);
        Some(pad_idx)
    }

    fn give_boost(
        &mut self,
        pad_idx: usize,
        car_state: &mut CarState,
        mutator_config: &MutatorConfig,
        tick_count: u64,
    ) {
        let class = self.geometry.pads()[pad_idx].class_index();
        // Pad boost uses a `0..1` amount and the tank clamps in the same
        // units. Convert the configured percent amount once.
        let pad_amount = self.boost_amount[class] / 100.0;
        let amount = (car_state.car_boost_amount() + pad_amount)
            .min(mutator_config.car_max_boost_amount / 100.0);
        car_state.set_car_boost_amount(amount);

        // Keep the documented tank cap when `max / 100` rounds upward.
        if car_state.boost > mutator_config.car_max_boost_amount {
            car_state.boost = mutator_config.car_max_boost_amount;
        }

        self.gave_boost_tick_counts[pad_idx] = tick_count as i64;
    }
}
