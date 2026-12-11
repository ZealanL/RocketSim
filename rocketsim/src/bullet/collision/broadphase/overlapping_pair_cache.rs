use super::{BroadphasePair, BroadphaseProxy};
use crate::bullet::{
    collision::{
        dispatch::collision_dispatcher::CollisionDispatcher,
        narrowphase::persistent_manifold::ContactAddedCallback,
    },
    dynamics::rigid_body::RigidBody,
};

/// Dense retained pair cache keyed by ordered proxy unique IDs.
///
/// `pair_indices` maps a triangular proxy-ID key to the pair-array index plus one.
/// Zero means that no pair is retained.
#[derive(Clone)]
pub struct OverlappingPairCache {
    overlapping_pair_array: Vec<BroadphasePair>,
    pair_indices: Vec<u32>,
    dispatch_order: Vec<usize>,
}

impl Default for OverlappingPairCache {
    fn default() -> Self {
        Self {
            overlapping_pair_array: Vec::with_capacity(32),
            pair_indices: Vec::new(),
            dispatch_order: Vec::with_capacity(32),
        }
    }
}

/// True when `proxy0` should keep the first pair slot.
///
/// Dynamic-dynamic pairs use the relative order key. Any pair with a static
/// proxy keeps the original `unique_id` placement, so static order does not
/// change. `unique_id` breaks ties.
fn pair_first(proxy0: &BroadphaseProxy, proxy1: &BroadphaseProxy) -> bool {
    if proxy0.is_static() || proxy1.is_static() {
        return proxy0.unique_id <= proxy1.unique_id;
    }
    proxy0.dynamic_pair_order() <= proxy1.dynamic_pair_order()
}

impl OverlappingPairCache {
    /// Filter, deduplicate, append at the end.
    ///
    /// Returns true when a new pair was appended.
    pub fn add_overlapping_pair(
        &mut self,
        proxy0: &BroadphaseProxy,
        proxy0_idx: usize,
        proxy1: &BroadphaseProxy,
        proxy1_idx: usize,
    ) -> bool {
        // Two static bodies never move relative to each other. Do not
        // retain the pair. Static groups with a custom bit pass the
        // filter test against each other, so check this first.
        if proxy0.is_static() && proxy1.is_static() {
            return false;
        }

        if !Self::needs_broadphase_collision(proxy0, proxy1) {
            return false;
        }

        let (proxy0_id, proxy0_idx, proxy1_id, proxy1_idx) = if pair_first(proxy0, proxy1) {
            (proxy0.unique_id, proxy0_idx, proxy1.unique_id, proxy1_idx)
        } else {
            (proxy1.unique_id, proxy1_idx, proxy0.unique_id, proxy0_idx)
        };

        let table_idx = Self::table_index(proxy0_id, proxy1_id);
        if table_idx >= self.pair_indices.len() {
            self.pair_indices.resize(table_idx + 1, 0);
        }
        if self.pair_indices[table_idx] != 0 {
            return false;
        }

        self.overlapping_pair_array.push(BroadphasePair {
            proxy0: proxy0_idx,
            proxy1: proxy1_idx,
        });
        self.pair_indices[table_idx] =
            u32::try_from(self.overlapping_pair_array.len()).expect("pair index overflow");
        true
    }

    /// Swap-with-last and fix the moved entry.
    ///
    /// Returns the removed pair. The caller must release its manifold at
    /// this removal site, before any later edge event or dispatch.
    pub fn remove_overlapping_pair(
        &mut self,
        handles: &[BroadphaseProxy],
        proxy0_id: u32,
        proxy1_id: u32,
    ) -> Option<BroadphasePair> {
        let table_idx = Self::table_index(proxy0_id, proxy1_id);
        if table_idx >= self.pair_indices.len() {
            return None;
        }

        let entry = self.pair_indices[table_idx];
        if entry == 0 {
            return None;
        }

        let index = entry as usize - 1;
        let last_index = self.overlapping_pair_array.len() - 1;
        let removed = self.overlapping_pair_array[index];

        self.pair_indices[table_idx] = 0;
        if index != last_index {
            self.overlapping_pair_array.swap(index, last_index);
            let moved = self.overlapping_pair_array[index];
            let moved_key = Self::table_index(
                handles[moved.proxy0].unique_id,
                handles[moved.proxy1].unique_id,
            );
            self.pair_indices[moved_key] = u32::try_from(index + 1).expect("pair index overflow");
        }
        self.overlapping_pair_array.pop();

        Some(removed)
    }

    /// Remove a pair with no manifold without changing the order of other pairs.
    /// The caller must first verify that `table_idx` names a retained pair.
    pub(super) fn remove_provisional_pair(
        &mut self,
        handles: &[BroadphaseProxy],
        table_idx: usize,
    ) {
        let entry = std::mem::take(&mut self.pair_indices[table_idx]);
        let index = entry as usize - 1;
        self.overlapping_pair_array.remove(index);
        for (offset, pair) in self.overlapping_pair_array[index..].iter().enumerate() {
            let key = Self::table_index(
                handles[pair.proxy0].unique_id,
                handles[pair.proxy1].unique_id,
            );
            self.pair_indices[key] =
                u32::try_from(index + offset + 1).expect("pair index overflow");
        }
    }

    /// True when the pair-array index holds a retained pair.
    #[inline]
    pub(super) fn pair_index_is_set(&self, index: usize) -> bool {
        index < self.pair_indices.len() && self.pair_indices[index] != 0
    }

    #[inline]
    pub(super) fn retained_pairs(&self) -> &[BroadphasePair] {
        &self.overlapping_pair_array
    }

    #[inline]
    pub const fn needs_broadphase_collision(
        proxy0: &BroadphaseProxy,
        proxy1: &BroadphaseProxy,
    ) -> bool {
        (proxy0.collision_filter_group & proxy1.collision_filter_mask) != 0
            && (proxy1.collision_filter_group & proxy0.collision_filter_mask) != 0
    }

    #[inline]
    pub(super) fn table_row_base(proxy_id: usize) -> usize {
        proxy_id * (proxy_id + 1) / 2
    }

    fn table_index(proxy0_id: u32, proxy1_id: u32) -> usize {
        let lo = proxy0_id.min(proxy1_id) as usize;
        let hi = proxy0_id.max(proxy1_id) as usize;
        Self::table_row_base(hi) + lo
    }

    pub(super) fn remove_handle(&mut self, handles: &[BroadphaseProxy], handle: usize) {
        self.overlapping_pair_array
            .retain(|pair| pair.proxy0 != handle && pair.proxy1 != handle);
        self.rebuild_pair_indices(handles);
    }

    pub(super) fn retain_live_handles(&mut self, handles: &[BroadphaseProxy]) {
        self.overlapping_pair_array.retain(|pair| {
            handles[pair.proxy0].unique_id != 0 && handles[pair.proxy1].unique_id != 0
        });
        self.rebuild_pair_indices(handles);
    }

    fn rebuild_pair_indices(&mut self, handles: &[BroadphaseProxy]) {
        self.pair_indices.fill(0);
        for (index, pair) in self.overlapping_pair_array.iter().enumerate() {
            let key = Self::table_index(
                handles[pair.proxy0].unique_id,
                handles[pair.proxy1].unique_id,
            );
            self.pair_indices[key] = u32::try_from(index + 1).expect("pair index overflow");
        }
    }

    /// Orient retained pairs to match the restored dynamic order.
    ///
    /// `unique_id` does not change, so the dense pair keys stay valid. Call
    /// this only before the first dispatch, when no manifold orientation is
    /// retained yet.
    pub(super) fn reorder_pairs(&mut self, handles: &[BroadphaseProxy]) {
        for pair in &mut self.overlapping_pair_array {
            if !pair_first(&handles[pair.proxy0], &handles[pair.proxy1]) {
                std::mem::swap(&mut pair.proxy0, &mut pair.proxy1);
            }
        }
    }

    /// Put the listed pairs in the given relative order.
    ///
    /// `order` holds pairs of handle indices. Only the listed pairs move.
    /// Returns `false` without a change when a pair is missing or named twice.
    pub(super) fn reorder_retained_pairs(
        &mut self,
        handles: &[BroadphaseProxy],
        order: &[(usize, usize)],
    ) -> bool {
        let mut slots = Vec::with_capacity(order.len());
        let mut placed = Vec::with_capacity(order.len());
        for &(a, b) in order {
            let (Some(a), Some(b)) = (handles.get(a), handles.get(b)) else {
                return false;
            };
            let key = Self::table_index(a.unique_id, b.unique_id);
            let Some(index) = self
                .pair_indices
                .get(key)
                .and_then(|entry| entry.checked_sub(1))
            else {
                return false;
            };
            let index = index as usize;
            slots.push(index);
            placed.push((key, self.overlapping_pair_array[index]));
        }

        slots.sort_unstable();
        if slots.windows(2).any(|pair| pair[0] == pair[1]) {
            return false;
        }
        for (slot, (key, pair)) in slots.into_iter().zip(placed) {
            self.overlapping_pair_array[slot] = pair;
            self.pair_indices[key] = u32::try_from(slot + 1).expect("pair index overflow");
        }
        true
    }

    /// Dispatch the retained pairs.
    ///
    /// `ball_only_ball_idx` is the client body index of the only dynamic body,
    /// and that body is the ball. Then the static contacts use static body
    /// order. `None` keeps the retained array order.
    ///
    /// The dispatch path starts the raw AABB generation before this call.
    /// Pair add and removal already happened during `setAabb`.
    pub fn process_all_overlapping_pairs<T: ContactAddedCallback>(
        &mut self,
        collision_objs: &[RigidBody],
        dispatcher: &mut CollisionDispatcher,
        handles: &[BroadphaseProxy],
        ball_only_ball_idx: Option<usize>,
        contact_added_callback: &mut T,
    ) {
        // Dispatch static contacts in component order when only the ball can
        // move. The sweep can retain these pairs in a different order as its
        // edges move. Dispatch order affects the split impulses.
        //
        // A mixed arena keeps the retained array order. Its manifold order also
        // depends on the tick that first adds each pair, which a sort here
        // cannot reproduce.
        let Some(ball_idx) = ball_only_ball_idx else {
            self.dispatch_retained_order(
                collision_objs,
                dispatcher,
                handles,
                contact_added_callback,
            );
            return;
        };
        let pairs = &self.overlapping_pair_array;
        self.dispatch_order.clear();
        // Only the ball moves. Pairs without the ball cannot make a
        // contact that affects the ball. Skip them. This also keeps the
        // sort small when many static bodies overlap each other.
        for (index, pair) in pairs.iter().enumerate() {
            let a = handles[pair.proxy0].client_obj_idx as usize;
            let b = handles[pair.proxy1].client_obj_idx as usize;
            if a == ball_idx || b == ball_idx {
                self.dispatch_order.push(index);
            }
        }
        if self.dispatch_order.len() > 1 {
            self.dispatch_order.sort_by_key(|&i| {
                let pair = &pairs[i];
                let a = handles[pair.proxy0].client_obj_idx as usize;
                let b = handles[pair.proxy1].client_obj_idx as usize;
                if a == ball_idx { b } else { a }
            });
        }
        for &i in &self.dispatch_order {
            let pair = &pairs[i];
            dispatcher.near_callback_with_cached_bounds(
                collision_objs,
                &handles[pair.proxy0],
                &handles[pair.proxy1],
                contact_added_callback,
            );
        }
    }

    fn dispatch_retained_order<T: ContactAddedCallback>(
        &mut self,
        collision_objs: &[RigidBody],
        dispatcher: &mut CollisionDispatcher,
        handles: &[BroadphaseProxy],
        contact_added_callback: &mut T,
    ) {
        for pair in &self.overlapping_pair_array {
            dispatcher.near_callback_with_cached_bounds(
                collision_objs,
                &handles[pair.proxy0],
                &handles[pair.proxy1],
                contact_added_callback,
            );
        }
    }
}
