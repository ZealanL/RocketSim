use std::sync::Arc;

use glam::{IVec3, USizeVec3, Vec3A};

use super::{
    axis_sweep::AxisSweep3,
    broadphase_proxy::{BroadphaseAabbCallback, BroadphaseProxy},
    packed_static::PackedStatic,
};
use crate::{
    bullet::{
        collision::{
            broadphase::CollisionFilterGroups, dispatch::collision_dispatcher::CollisionDispatcher,
            narrowphase::persistent_manifold::ContactAddedCallback,
            shapes::collision_shape::CollisionShapes,
        },
        dynamics::rigid_body::RigidBody,
    },
    shared::{Aabb, QuadRayInfo},
};

#[derive(Clone)]
struct GridCell {
    dyn_handles: Vec<usize>,
    static_handles: Vec<usize>,
}

impl GridCell {
    fn new(initial_size: usize) -> Self {
        Self {
            dyn_handles: Vec::with_capacity(initial_size),
            static_handles: Vec::new(),
        }
    }
}

impl GridCell {
    fn ray_dynamics(&self, include_dynamics: bool) -> &[usize] {
        if include_dynamics {
            &self.dyn_handles
        } else {
            &[]
        }
    }

    fn remove_dyn(&mut self, proxy_idx: usize) {
        if let Some(pos) = self
            .dyn_handles
            .iter()
            .copied()
            .position(|x| x == proxy_idx)
        {
            self.dyn_handles.remove(pos);
        }
    }
}

#[derive(Clone)]
struct CellGrid {
    max_pos: Vec3A,
    min_pos: Vec3A,
    cell_size: f32,
    cell_size_sq: f32,
    num_cells: USizeVec3,
    cells: Box<[GridCell]>,
}

impl CellGrid {
    fn get_cell_indices(&self, pos: Vec3A) -> USizeVec3 {
        let cell_idx_f = (pos - self.min_pos) / self.cell_size;
        unsafe {
            IVec3 {
                x: cell_idx_f.x.to_int_unchecked::<i32>(),
                y: cell_idx_f.y.to_int_unchecked::<i32>(),
                z: cell_idx_f.z.to_int_unchecked::<i32>(),
            }
        }
        .max(IVec3::ZERO)
        .as_usizevec3()
        .min(self.num_cells - USizeVec3::ONE)
    }

    fn get_cell_idx(&self, pos: Vec3A) -> usize {
        self.cell_indices_to_idx(self.get_cell_indices(pos))
    }

    const fn cell_indices_to_idx(&self, indices: USizeVec3) -> usize {
        indices.x * self.num_cells.y * self.num_cells.z + indices.y * self.num_cells.z + indices.z
    }

    fn get_cell_min_pos(&self, indices: USizeVec3) -> Vec3A {
        self.min_pos + indices.as_vec3a() * self.cell_size
    }

    fn get_cell(&mut self, indices: USizeVec3) -> &mut GridCell {
        let idx = self.cell_indices_to_idx(indices);
        &mut self.cells[idx]
    }

    fn update_cells_static(
        &mut self,
        proxy: &BroadphaseProxy,
        col_obj: &RigidBody,
        proxy_idx: usize,
    ) {
        let min = self.get_cell_indices(proxy.aabb.min.max(self.min_pos));
        let max = self.get_cell_indices(proxy.aabb.max.min(self.max_pos));

        // Goal components carry a body translation
        let tri_mesh_shape = match col_obj.get_collision_shape() {
            CollisionShapes::TriangleMesh(mesh) => {
                Some((mesh.as_ref(), col_obj.get_world_trans().translation))
            }
            _ => None,
        };

        for i in min.x..=max.x {
            for j in min.y..=max.y {
                for k in min.z..=max.z {
                    if let Some((mesh_interface, pos)) = tri_mesh_shape {
                        let cell_min = self.get_cell_min_pos(USizeVec3::new(i, j, k));
                        let cell_aabb =
                            Aabb::new(cell_min, cell_min + Vec3A::splat(self.cell_size));

                        let local_cell = cell_aabb - pos;
                        if !mesh_interface.check_overlap_with(&local_cell) {
                            continue;
                        }
                    }

                    for i1 in 0..=2 {
                        for j1 in 0..=2 {
                            for k1 in 0..=2 {
                                let mut cell = USizeVec3::new(i + i1, j + j1, k + k1);
                                if cell.cmpeq(USizeVec3::ZERO).any() {
                                    continue;
                                }

                                cell -= USizeVec3::ONE;

                                if cell.cmpge(self.num_cells).any() {
                                    continue;
                                }

                                let i = self.cell_indices_to_idx(cell);
                                if self.cells[i].static_handles.contains(&proxy_idx) {
                                    continue;
                                }

                                self.cells[i].static_handles.push(proxy_idx);
                            }
                        }
                    }
                }
            }
        }
    }

    fn update_cells_dynamic<const ADD: bool>(&mut self, proxy_idx: usize, indices: USizeVec3) {
        let min = USizeVec3::ONE.max(indices) - USizeVec3::ONE;
        let max = (self.num_cells - USizeVec3::ONE).min(indices + USizeVec3::ONE);

        for i in min.x..=max.x {
            for j in min.y..=max.y {
                for k in min.z..=max.z {
                    let cell = self.get_cell(USizeVec3::new(i, j, k));

                    if ADD {
                        cell.dyn_handles.push(proxy_idx);
                    } else {
                        cell.remove_dyn(proxy_idx);
                    }
                }
            }
        }
    }
}

/// Grid broadphase for ray queries plus the axis-sweep pair cache.
///
/// The grid keeps the cell data used by `ray_test`.
/// Collision pairs come from `AxisSweep3`, which owns the handles and the retained pair array.
#[derive(Clone)]
pub struct GridBroadphase {
    cell_grid: CellGrid,
    axis_sweep: AxisSweep3,
    island_dynamic_pairs: Vec<(usize, usize)>,
    /// A dynamic shape has needed the grid path for wheel rays. Keep the
    /// flag set after removal so it cannot hide another unsupported shape.
    wheel_rays_need_dynamics: bool,
    /// Frozen packed static bounds for the single-cell `Light` layout.
    packed_static: Option<Arc<PackedStatic>>,
    /// Collision updates started. Reject later dynamic pair-order restores.
    order_restore_closed: bool,
}

impl GridBroadphase {
    pub fn new(
        min_pos: Vec3A,
        max_pos: Vec3A,
        cell_size: f32,
        initial_handles_size: usize,
    ) -> Self {
        debug_assert!(min_pos.cmple(max_pos).all(), "Invalid min/max pos");

        let range = max_pos - min_pos;
        let num_cells = (range / cell_size)
            .ceil()
            .as_usizevec3()
            .max(USizeVec3::ONE);
        let total_cells = num_cells.element_product();
        let cells = (0..total_cells)
            .map(|_| GridCell::new(initial_handles_size))
            .collect();

        Self {
            cell_grid: CellGrid {
                max_pos,
                min_pos,
                cell_size,
                cell_size_sq: cell_size * cell_size,
                num_cells,
                cells,
            },
            axis_sweep: AxisSweep3::new(),
            island_dynamic_pairs: Vec::with_capacity(16),
            wheel_rays_need_dynamics: false,
            packed_static: None,
            order_restore_closed: false,
        }
    }

    /// Build the shared packed static table for the single-cell `Light` layout.
    ///
    /// Call this after all static proxies exist and before the first dynamic
    /// proxy. A later static add, update, or removal clears the table. The
    /// table only covers a grid with one cell. A larger grid keeps the original
    /// query path.
    pub(crate) fn freeze_static_packed(&mut self) {
        if self.cell_grid.cells.len() != 1 {
            self.packed_static = None;
            return;
        }

        let handles = self.axis_sweep.handles();
        let cell = &self.cell_grid.cells[0];
        let packed = PackedStatic::build_shared(&cell.static_handles, handles);
        self.packed_static = Some(packed);
    }

    /// Update the ray-query cells and the native axis-sweep edges.
    ///
    /// Pair add and remove happen inside the sweep update.
    /// A removed pair releases its manifold before this method returns.
    pub fn set_aabb(
        &mut self,
        col_obj: &RigidBody,
        proxy_idx: usize,
        aabb: Aabb,
        dispatcher: &mut CollisionDispatcher,
    ) {
        self.order_restore_closed = true;
        let Self {
            cell_grid,
            axis_sweep,
            packed_static,
            ..
        } = self;

        // Cache the bounds and update the edges first
        axis_sweep.set_aabb(proxy_idx, aabb, dispatcher);

        let is_static = (axis_sweep.proxy(proxy_idx).collision_filter_group
            & CollisionFilterGroups::Static as u8)
            != 0;

        if is_static {
            // A changed static AABB makes the packed table stale.
            *packed_static = None;
            let proxy = *axis_sweep.proxy(proxy_idx);
            cell_grid.update_cells_static(&proxy, col_obj, proxy_idx);
        } else {
            let new_indices = cell_grid.get_cell_indices(aabb.min);
            let new_idx = cell_grid.cell_indices_to_idx(new_indices);
            let proxy = axis_sweep.proxy_mut(proxy_idx);

            if new_idx != proxy.cell_idx as usize {
                let indices = proxy.indices;
                cell_grid.update_cells_dynamic::<false>(
                    proxy_idx,
                    USizeVec3::new(
                        indices[0] as usize,
                        indices[1] as usize,
                        indices[2] as usize,
                    ),
                );
                proxy.cell_idx = u32::try_from(new_idx).unwrap();
                proxy.indices = new_indices.as_uvec3().to_array();
                cell_grid.update_cells_dynamic::<true>(proxy_idx, new_indices);
            }
        }
    }

    /// Add a handle to the ray grid and to the axis sweep.
    pub fn create_proxy(
        &mut self,
        aabb: Aabb,
        co: &RigidBody,
        collision_filter_group: u8,
        collision_filter_mask: u8,
        dispatcher: &mut CollisionDispatcher,
    ) -> usize {
        debug_assert!(aabb.min.cmple(aabb.max).all());

        let is_static = (collision_filter_group & CollisionFilterGroups::Static) != 0;
        let indices = self.cell_grid.get_cell_indices(aabb.min);
        let cell_idx = self.cell_grid.cell_indices_to_idx(indices);

        let proxy = BroadphaseProxy {
            client_obj_idx: u32::try_from(co.world_array_idx).unwrap(),
            collision_filter_group,
            collision_filter_mask,
            unique_id: 0,
            pair_order: 0,
            aabb,
            cell_idx: u32::try_from(cell_idx).unwrap(),
            indices: indices.as_uvec3().to_array(),
        };
        let new_handle_idx = self.axis_sweep.add_handle(proxy, dispatcher);

        if is_static {
            if let CollisionShapes::StaticPlane(plane) = co.get_collision_shape() {
                self.axis_sweep
                    .cache_exact_plane_bounds(new_handle_idx, plane.exact_aabb_cache);
            }

            // A new static proxy makes the packed table stale.
            self.packed_static = None;
            let proxy = *self.axis_sweep.proxy(new_handle_idx);
            self.cell_grid
                .update_cells_static(&proxy, co, new_handle_idx);
        } else {
            self.note_dynamic_wheel_shape(co);

            debug_assert!(
                aabb.min.distance_squared(aabb.max) <= self.cell_grid.cell_size_sq,
                "Dynamic objects must fit within a single cell - ({} > {})",
                aabb.min.distance_squared(aabb.max),
                self.cell_grid.cell_size_sq
            );

            self.cell_grid
                .update_cells_dynamic::<true>(new_handle_idx, indices);
        }

        new_handle_idx
    }

    pub(crate) fn note_dynamic_wheel_shape(&mut self, body: &RigidBody) {
        self.wheel_rays_need_dynamics |= !matches!(
            body.get_collision_shape(),
            CollisionShapes::Compound(_) | CollisionShapes::Sphere(_)
        );
    }

    /// Restore relative pair order for the live dynamic proxies.
    ///
    /// `order` holds every live dynamic handle index in the wanted order.
    /// The call permutes the existing dynamic ID set as relative keys. It does
    /// not change `unique_id`, so the pair table and handle reuse stay valid.
    ///
    /// Call this once after the arena is built and before the first dispatch.
    /// A rejected call changes nothing.
    pub(crate) fn restore_dynamic_proxy_order(&mut self, order: &[usize]) -> bool {
        if self.order_restore_closed {
            return false;
        }
        self.axis_sweep.restore_dynamic_proxy_order(order)
    }

    /// Put the listed retained pairs in the given relative order.
    ///
    /// Returns `false` without a change when a pair is missing or named twice.
    pub(crate) fn restore_retained_pair_order(&mut self, order: &[(usize, usize)]) -> bool {
        self.axis_sweep.restore_retained_pair_order(order)
    }

    pub(crate) fn proxy_pair_order(&self, handle: usize) -> u32 {
        let proxy = self.axis_sweep.proxy(handle);
        if proxy.is_static() {
            proxy.unique_id
        } else {
            proxy.dynamic_pair_order()
        }
    }

    pub(crate) fn remove_proxy(&mut self, proxy_idx: usize) {
        if self.axis_sweep.proxy(proxy_idx).is_static() {
            // A removed static proxy makes the packed table stale.
            self.packed_static = None;
        }
        for cell in &mut self.cell_grid.cells {
            cell.remove_dyn(proxy_idx);
            cell.static_handles.retain(|&handle| handle != proxy_idx);
        }
        self.axis_sweep.remove_handle(proxy_idx);
        self.island_dynamic_pairs.clear();
    }

    pub(crate) fn remove_proxies(&mut self, bodies: &[RigidBody]) {
        // Only a static removal makes the packed table stale. Dynamic removals
        // keep the table valid.
        if bodies.iter().any(|body| {
            self.axis_sweep
                .proxy(body.get_broadphase_handle())
                .is_static()
        }) {
            self.packed_static = None;
        }

        self.axis_sweep.remove_handles(bodies);
        let handles = self.axis_sweep.handles();
        for cell in &mut self.cell_grid.cells {
            cell.dyn_handles
                .retain(|&handle| handles[handle].unique_id != 0);
            cell.static_handles
                .retain(|&handle| handles[handle].unique_id != 0);
        }
        self.island_dynamic_pairs.clear();
    }

    pub(crate) fn remap_client_indices(&mut self, removed_body: usize) {
        self.axis_sweep.remap_client_indices(removed_body);
    }

    pub fn overlapping_dynamic_body_pairs(&mut self) -> &[(usize, usize)] {
        self.island_dynamic_pairs.clear();

        let handles = self.axis_sweep.handles();
        for pair in self.axis_sweep.retained_pairs() {
            let proxy0 = &handles[pair.proxy0];
            let proxy1 = &handles[pair.proxy1];
            if proxy0.collision_filter_group & CollisionFilterGroups::Static as u8 == 0
                && proxy1.collision_filter_group & CollisionFilterGroups::Static as u8 == 0
            {
                self.island_dynamic_pairs.push((
                    proxy0.client_obj_idx as usize,
                    proxy1.client_obj_idx as usize,
                ));
            }
        }

        &self.island_dynamic_pairs
    }

    pub fn process_all_overlapping_pairs<T: ContactAddedCallback>(
        &mut self,
        collision_objs: &[RigidBody],
        dispatcher: &mut CollisionDispatcher,
        ball_only_ball_idx: Option<usize>,
        contact_added_callback: &mut T,
    ) {
        self.order_restore_closed = true;
        self.axis_sweep.process_all_overlapping_pairs(
            collision_objs,
            dispatcher,
            ball_only_ball_idx,
            contact_added_callback,
        );
    }

    /// Dispatch the static pairs that the first pass skipped for a sleeping body.
    pub(crate) fn dispatch_static_pairs_for_body<T: ContactAddedCallback>(
        &self,
        collision_objs: &[RigidBody],
        dispatcher: &mut CollisionDispatcher,
        body_idx: usize,
        contact_added_callback: &mut T,
    ) {
        let body_handle = collision_objs[body_idx].get_broadphase_handle();
        let handles = self.axis_sweep.handles();
        for pair in self.axis_sweep.retained_pairs() {
            let other = if pair.proxy0 == body_handle {
                pair.proxy1
            } else if pair.proxy1 == body_handle {
                pair.proxy0
            } else {
                continue;
            };
            if collision_objs[handles[other].client_obj_idx as usize].is_static_obj() {
                dispatcher.near_callback_with_cached_bounds(
                    collision_objs,
                    &handles[pair.proxy0],
                    &handles[pair.proxy1],
                    contact_added_callback,
                );
            }
        }
    }

    /// Refresh dynamic-plane pairs using exact plane bounds.
    pub(crate) fn reconcile_plane_pairs(
        &mut self,
        dynamics: impl Iterator<Item = usize>,
        dispatcher: &mut CollisionDispatcher,
    ) {
        self.order_restore_closed = true;
        self.axis_sweep.reconcile_plane_pairs(dynamics, dispatcher);
    }

    pub fn ray_test<T: BroadphaseAabbCallback>(
        &self,
        rays: &QuadRayInfo<'_>,
        ray_callback: &mut T,
        skip_wheel_shapes: bool,
    ) {
        debug_assert!(
            rays.ray_sources
                .iter()
                .zip(rays.ray_targets)
                .all(|(from, to)| { from.distance_squared(*to) < self.cell_grid.cell_size_sq })
        );

        let ray_aabb = &rays.aabb;
        let handles = self.axis_sweep.handles();
        let include_dynamics = !skip_wheel_shapes || self.wheel_rays_need_dynamics;

        // Equal cells for the union corners prove that all four sources share
        // one cell. Clamp to the grid before converting the corners because a
        // target can lie outside it.
        let min = self.cell_grid.min_pos;
        let max = self.cell_grid.max_pos;
        let min_cell = self.cell_grid.get_cell_idx(ray_aabb.min.clamp(min, max));
        let max_cell = self.cell_grid.get_cell_idx(ray_aabb.max.clamp(min, max));

        // Collect one source cell per ray.
        let mut cell_idxs = [usize::MAX; 4];
        let mut num_cells = 0;
        if min_cell == max_cell {
            cell_idxs[0] = min_cell;
            num_cells = 1;
        } else {
            for from in rays.ray_sources {
                let idx = self.cell_grid.get_cell_idx(*from);
                if !cell_idxs[..num_cells].contains(&idx) {
                    cell_idxs[num_cells] = idx;
                    num_cells += 1;
                }
            }
        }

        // Most wheel packets stay within one grid cell.
        // Avoid entering the cross-cell de-duplication loop in that common case.
        if num_cells == 1 {
            let cell = &self.cell_grid.cells[cell_idxs[0]];

            // A frozen table covers every static handle in this cell. The
            // table keeps the insertion order and the inclusive AABB test.
            // Dynamic candidates keep their mutable AABBs and the original
            // order after the static candidates.
            if let Some(packed) = self.packed_static.as_deref() {
                packed.for_each_hit(ray_aabb, |other_proxy_idx| {
                    ray_callback.process(&handles[other_proxy_idx as usize]);
                });

                for &other_proxy_idx in cell.ray_dynamics(include_dynamics) {
                    let other_proxy = &handles[other_proxy_idx];
                    if ray_aabb.intersects(&other_proxy.aabb) {
                        ray_callback.process(other_proxy);
                    }
                }

                return;
            }

            for &other_proxy_idx in cell
                .static_handles
                .iter()
                .chain(cell.ray_dynamics(include_dynamics))
            {
                let other_proxy = &handles[other_proxy_idx];
                if ray_aabb.intersects(&other_proxy.aabb) {
                    ray_callback.process(other_proxy);
                }
            }

            return;
        }

        // Skip proxies seen in earlier cells. The grid keeps unique entries
        // per cell, so a small bitset handles the usual arena-sized case.
        const SEEN_WORDS: usize = 4;
        let mut seen = [0u64; SEEN_WORDS];
        let use_seen_bitset = handles.len() <= SEEN_WORDS * u64::BITS as usize;
        for (i, &cell_idx) in cell_idxs[..num_cells].iter().enumerate() {
            let cell = &self.cell_grid.cells[cell_idx];
            'cells: for &other_proxy_idx in cell
                .static_handles
                .iter()
                .chain(cell.ray_dynamics(include_dynamics))
            {
                if use_seen_bitset {
                    let word = other_proxy_idx / u64::BITS as usize;
                    let bit = 1u64 << (other_proxy_idx % u64::BITS as usize);
                    if seen[word] & bit != 0 {
                        continue 'cells;
                    }
                    seen[word] |= bit;
                } else {
                    for &prev_idx in &cell_idxs[..i] {
                        let prev = &self.cell_grid.cells[prev_idx];
                        if prev.static_handles.contains(&other_proxy_idx)
                            || prev
                                .ray_dynamics(include_dynamics)
                                .contains(&other_proxy_idx)
                        {
                            continue 'cells;
                        }
                    }
                }

                let other_proxy = &handles[other_proxy_idx];
                if ray_aabb.intersects(&other_proxy.aabb) {
                    ray_callback.process(other_proxy);
                }
            }
        }
    }
}
