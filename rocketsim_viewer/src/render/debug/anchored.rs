//! Cross-group batching for retained anchored line segments.
//!
//! Anchored endpoints resolve against the displayed simulation frame, so the
//! renderer re-uploads these segments on each frame. Every visible group
//! resolves into the same world space. Segments in one depth pass are
//! compatible, so they share one instanced draw per pass.
//!
//! Each segment has a draw priority: depth pass first, then scene group order,
//! then item order inside the group. Collection preserves that priority. The
//! merge does not sort segments. Overlapping translucent segments therefore
//! keep their canonical blend order across group boundaries.

use std::collections::BTreeMap;

use rocketsim::ArenaState;
use rocketsim_vis::debug::{DebugItem, DebugScene};

use super::{
    DebugGl, LineBatch, PackedLine, SegmentBatch, depth_key, depth_mode, pack_segment,
    transform::resolve_line_endpoints,
};

/// Collect anchored segments in draw-priority order, grouped by depth pass.
///
/// The depth key keeps separate passes apart. A hidden group or a segment with
/// no resolvable endpoint is skipped.
pub(super) fn collect_anchored_segments(
    scene: &DebugScene,
    state: Option<&ArenaState>,
) -> BTreeMap<u8, Vec<PackedLine>> {
    let mut segments: BTreeMap<u8, Vec<PackedLine>> = BTreeMap::new();
    for group in scene.groups.values().filter(|group| group.visible) {
        for item in group.items.iter() {
            let DebugItem::Line(line) = item else {
                continue;
            };
            if line.start_anchor.is_none() && line.end_anchor.is_none() {
                continue;
            }
            let Some((start, end)) = resolve_line_endpoints(line, group, state) else {
                continue;
            };
            segments
                .entry(depth_key(line.depth))
                .or_default()
                .push(pack_segment(
                    start,
                    end,
                    line.color.to_array(),
                    line.width,
                    false,
                ));
        }
    }
    segments
}

impl DebugGl {
    /// Replace the merged anchored batches.
    ///
    /// Keep one buffer per depth pass. A pass that loses all segments returns
    /// its buffer to the reusable pool. Existing buffers update in place.
    pub(super) fn update_anchored_line_batches(
        &mut self,
        gl: &glow::Context,
        segments: BTreeMap<u8, Vec<PackedLine>>,
    ) {
        let stale: Vec<u8> = self
            .anchored_line_batches
            .keys()
            .copied()
            .filter(|depth| !segments.contains_key(depth))
            .collect();
        for depth in stale {
            if let Some(batch) = self.anchored_line_batches.remove(&depth) {
                self.reusable_line_batches.push(batch.gpu);
            }
        }
        for (key, data) in segments {
            let points = data.iter().filter(|line| line.point).count() as u64;
            let depth = depth_mode(key);
            let (mut batch, upload_bytes) =
                if let Some(mut batch) = self.anchored_line_batches.remove(&key) {
                    let upload_bytes = batch.gpu.update(gl, &data);
                    (batch, upload_bytes)
                } else if let Some(mut gpu) = self.reusable_line_batches.pop() {
                    let upload_bytes = gpu.update(gl, &data);
                    (SegmentBatch { gpu, depth, points }, upload_bytes)
                } else {
                    let gpu = LineBatch::new(gl, &data);
                    let upload_bytes = gpu.upload_bytes;
                    (SegmentBatch { gpu, depth, points }, upload_bytes)
                };
            batch.depth = depth;
            batch.points = points;
            self.stats.line_uploads += 1;
            self.stats.upload_bytes += upload_bytes as u64;
            self.anchored_line_batches.insert(key, batch);
        }
    }
}
