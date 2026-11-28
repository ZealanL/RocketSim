//! Produce, apply, and assemble retained-scene updates.
//!
//! This module contains no socket code. Publishers send a full scene after a
//! connection, then reliable deltas. Receivers assemble chunks before they
//! apply a transfer. Physics frames can use the same stream between chunks.

use std::{collections::BTreeMap, fmt, sync::Arc};

use crate::{
    debug::{DebugGroup, DebugScene},
    proto::{
        DebugChunk, DebugDelta, DebugFull, DebugGroupPatch, DebugSyncMsg, MAX_DEBUG_SYNC_BYTES,
        ProtocolError, decode_debug_sync,
    },
};

/// Errors from retained-scene assembly or application.
#[derive(Debug)]
pub enum SyncError {
    /// A chunk has invalid transfer framing or exceeds the transfer limit.
    InvalidChunk(&'static str),
    /// A delta refers to a group that does not exist.
    MissingGroup(String),
    /// The resulting scene does not pass validation.
    InvalidScene,
    /// The scene lock was poisoned.
    Poisoned,
    /// A completed transfer has invalid protocol data.
    Protocol(ProtocolError),
}

impl fmt::Display for SyncError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidChunk(reason) => write!(f, "invalid retained-scene chunks: {reason}"),
            Self::MissingGroup(name) => {
                write!(f, "retained-scene patch refers to missing group {name}")
            }
            Self::InvalidScene => f.write_str("retained-scene data failed validation"),
            Self::Poisoned => f.write_str("retained-scene lock was poisoned"),
            Self::Protocol(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for SyncError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Protocol(error) => Some(error),
            _ => None,
        }
    }
}

impl From<ProtocolError> for SyncError {
    fn from(error: ProtocolError) -> Self {
        Self::Protocol(error)
    }
}

/// Per-connection revisions used to produce retained-scene updates.
///
/// Reset this value on reconnect. The first non-empty publication is a full
/// scene. Later publications contain only changes and removals.
#[derive(Debug, Default)]
pub(crate) struct SentDebug {
    groups: BTreeMap<String, (u64, u64)>,
    meshes: BTreeMap<String, u64>,
    textures: BTreeMap<String, u64>,
    pub(crate) full_sent: bool,
    pub(crate) transfer_id: u64,
    last_scanned: Option<u64>,
}

impl SentDebug {
    /// Record every scan, including scans that produce no delta. This does not
    /// mark the scene as sent.
    pub(crate) fn should_scan(&mut self, pending: &DebugScene) -> bool {
        self.last_scanned.replace(pending.revision) != Some(pending.revision)
    }
}

/// Build the next retained-scene publication for the pending tables.
pub(crate) fn next_debug_sync(pending: &DebugScene, sent: &SentDebug) -> Option<DebugSyncMsg> {
    if !sent.full_sent {
        if pending.groups.is_empty() && pending.meshes.is_empty() && pending.textures.is_empty() {
            return None;
        }
        return Some(DebugSyncMsg::Full(DebugFull {
            groups: pending
                .groups
                .values()
                .map(|group| (**group).clone())
                .collect(),
            meshes: pending
                .meshes
                .values()
                .map(|value| (**value).clone())
                .collect(),
            textures: pending
                .textures
                .values()
                .map(|value| (**value).clone())
                .collect(),
            rev: pending.revision,
        }));
    }

    let mut delta = DebugDelta::default();
    for (name, entry) in &pending.groups {
        match sent.groups.get(name) {
            None => delta.upsert_groups.push((**entry).clone()),
            Some((_, geometry_revision)) if *geometry_revision != entry.geometry_revision => {
                delta.upsert_groups.push((**entry).clone());
            }
            Some((revision, _)) if *revision != entry.revision => {
                delta.group_patches.push(DebugGroupPatch {
                    name: name.clone(),
                    visible: entry.visible,
                    anchor: entry.anchor.clone(),
                    transform: entry.transform.clone(),
                    lifetime: entry.lifetime,
                    expires_tick: entry.expires_tick,
                    expires_at_ms: entry.expires_at_ms,
                    revision: entry.revision,
                });
            }
            _ => {}
        }
    }
    for name in sent.groups.keys() {
        if !pending.groups.contains_key(name) {
            delta.removed_groups.push(name.clone());
        }
    }
    for (id, resource) in &pending.meshes {
        if sent.meshes.get(id) != Some(&resource.revision) {
            delta.upsert_meshes.push((**resource).clone());
        }
    }
    for id in sent.meshes.keys() {
        if !pending.meshes.contains_key(id) {
            delta.removed_meshes.push(id.clone());
        }
    }
    for (id, resource) in &pending.textures {
        if sent.textures.get(id) != Some(&resource.revision) {
            delta.upsert_textures.push((**resource).clone());
        }
    }
    for id in sent.textures.keys() {
        if !pending.textures.contains_key(id) {
            delta.removed_textures.push(id.clone());
        }
    }
    if delta.is_empty() {
        None
    } else {
        delta.rev = pending.revision;
        Some(DebugSyncMsg::Delta(delta))
    }
}

/// Record pending tables after their publication is queued.
pub(crate) fn mark_debug_sent(sent: &mut SentDebug, pending: &DebugScene) {
    sent.groups.clear();
    sent.meshes.clear();
    sent.textures.clear();
    for (name, entry) in &pending.groups {
        sent.groups
            .insert(name.clone(), (entry.revision, entry.geometry_revision));
    }
    for (id, resource) in &pending.meshes {
        sent.meshes.insert(id.clone(), resource.revision);
    }
    for (id, resource) in &pending.textures {
        sent.textures.insert(id.clone(), resource.revision);
    }
    sent.full_sent = true;
    sent.transfer_id = sent.transfer_id.wrapping_add(1).max(1);
}

/// A decoded message whose upserts and wire limits have been checked.
pub(crate) struct ValidatedDebugSync(DebugSyncMsg);

impl ValidatedDebugSync {
    pub(crate) fn decode(bytes: &[u8]) -> Result<Self, SyncError> {
        Ok(Self(decode_debug_sync(bytes)?))
    }
}

/// Assemble one retained-scene transfer from multiplexed socket chunks.
#[derive(Default)]
pub(crate) struct ChunkAssembler {
    current: Option<Transfer>,
}

struct Transfer {
    transfer_id: u64,
    total: usize,
    parts: Vec<Option<Vec<u8>>>,
    received: usize,
    byte_len: usize,
}

impl ChunkAssembler {
    /// Add one chunk. Return a complete, validated transfer when all parts exist.
    pub(crate) fn push(
        &mut self,
        chunk: DebugChunk,
    ) -> Result<Option<ValidatedDebugSync>, SyncError> {
        chunk.validate_framing()?;
        let total = chunk.total as usize;
        let index = chunk.index as usize;
        let new_transfer = self
            .current
            .as_ref()
            .is_none_or(|transfer| transfer.transfer_id != chunk.transfer_id);
        if new_transfer {
            self.current = Some(Transfer {
                transfer_id: chunk.transfer_id,
                total,
                parts: (0..total).map(|_| None).collect(),
                received: 0,
                byte_len: 0,
            });
        }
        let transfer = self.current.as_mut().expect("transfer was initialized");
        if transfer.total != total || index >= transfer.total {
            return Err(SyncError::InvalidChunk("chunk count or index changed"));
        }
        if let Some(existing) = &transfer.parts[index] {
            if existing != &chunk.bytes {
                return Err(SyncError::InvalidChunk(
                    "duplicate chunk has different bytes",
                ));
            }
        } else {
            transfer.byte_len = transfer.byte_len.saturating_add(chunk.bytes.len());
            if transfer.byte_len > MAX_DEBUG_SYNC_BYTES {
                return Err(SyncError::InvalidChunk("transfer exceeds byte limit"));
            }
            transfer.parts[index] = Some(chunk.bytes);
            transfer.received += 1;
        }
        if transfer.received != transfer.total {
            return Ok(None);
        }
        let transfer = self.current.take().expect("completed transfer exists");
        let mut bytes = Vec::with_capacity(transfer.byte_len);
        for part in transfer.parts {
            bytes.extend_from_slice(&part.expect("all transfer parts exist"));
        }
        ValidatedDebugSync::decode(&bytes).map(Some)
    }
}

/// Apply a transfer to a previously accepted canonical scene.
pub(crate) fn apply_sync(
    current: &DebugScene,
    message: ValidatedDebugSync,
) -> Result<DebugScene, SyncError> {
    match message.0 {
        DebugSyncMsg::Full(full) => apply_full(full),
        DebugSyncMsg::Delta(delta) => apply_delta(current, delta),
    }
}

fn apply_full(full: DebugFull) -> Result<DebugScene, SyncError> {
    let scene = DebugScene {
        groups: full
            .groups
            .into_iter()
            .map(|group| (group.name.clone(), Arc::new(group)))
            .collect(),
        meshes: full
            .meshes
            .into_iter()
            .map(|mesh| (mesh.id.clone(), Arc::new(mesh)))
            .collect(),
        textures: full
            .textures
            .into_iter()
            .map(|texture| (texture.id.clone(), Arc::new(texture)))
            .collect(),
        revision: full.rev.max(1),
    };
    scene
        .validate_limits()
        .map_err(|_| SyncError::InvalidScene)?;
    Ok(scene)
}

fn apply_delta(current: &DebugScene, delta: DebugDelta) -> Result<DebugScene, SyncError> {
    // Group metadata does not change the item count or the retained byte estimate.
    let changes_contents = !delta.upsert_groups.is_empty()
        || !delta.removed_groups.is_empty()
        || !delta.upsert_meshes.is_empty()
        || !delta.removed_meshes.is_empty()
        || !delta.upsert_textures.is_empty()
        || !delta.removed_textures.is_empty();
    let mut next = current.clone();
    for group in delta.upsert_groups {
        next.groups.insert(group.name.clone(), Arc::new(group));
    }
    for patch in delta.group_patches {
        let Some(existing) = next.groups.get(&patch.name) else {
            return Err(SyncError::MissingGroup(patch.name));
        };
        let mut group: DebugGroup = (**existing).clone();
        apply_group_patch(&mut group, patch)?;
        next.groups.insert(group.name.clone(), Arc::new(group));
    }
    for name in delta.removed_groups {
        next.groups.remove(&name);
    }
    for mesh in delta.upsert_meshes {
        next.meshes.insert(mesh.id.clone(), Arc::new(mesh));
    }
    for id in delta.removed_meshes {
        next.meshes.remove(&id);
    }
    for texture in delta.upsert_textures {
        next.textures.insert(texture.id.clone(), Arc::new(texture));
    }
    for id in delta.removed_textures {
        next.textures.remove(&id);
    }
    next.revision = delta.rev.max(1);
    if changes_contents {
        next.validate_limits()
            .map_err(|_| SyncError::InvalidScene)?;
    }
    Ok(next)
}

fn apply_group_patch(group: &mut DebugGroup, patch: DebugGroupPatch) -> Result<(), SyncError> {
    if patch.anchor.validate().is_err()
        || patch.transform.validate().is_err()
        || patch.lifetime.validate().is_err()
    {
        return Err(SyncError::InvalidScene);
    }
    group.visible = patch.visible;
    group.anchor = patch.anchor;
    group.transform = patch.transform;
    group.lifetime = patch.lifetime;
    group.expires_tick = patch.expires_tick;
    group.expires_at_ms = patch.expires_at_ms;
    group.revision = patch.revision;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        debug::{
            Anchor, Color, DebugGroup, DebugItem, DebugRenderer, DepthMode, DrawList, GroupOptions,
            GroupTransform, Lifetime, MAX_GROUPS, MAX_MESH_VERTICES, MeshResource, TextureResource,
            Width,
        },
        proto::SimMsg,
    };

    fn received(message: &DebugSyncMsg) -> ValidatedDebugSync {
        ValidatedDebugSync::decode(&crate::proto::encode_debug_sync(message).unwrap()).unwrap()
    }

    fn group(name: &str) -> DebugGroup {
        let mut list = DrawList::new();
        list.line(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            Color::WHITE,
            Width::pixels(1.0),
            DepthMode::Test,
        );
        DebugGroup::new(name, list, GroupOptions::default()).unwrap()
    }

    #[test]
    fn full_and_delta_apply_atomically_with_removals() {
        let texture = |id| TextureResource::new(id, 1024, 1024, vec![0; 1024 * 1024 * 4]).unwrap();
        let mut groups: Vec<_> = (0..MAX_GROUPS - 2)
            .map(|index| group(&format!("group{index}")))
            .collect();
        groups.extend([group("keep"), group("remove")]);
        let full = DebugSyncMsg::Full(DebugFull {
            groups,
            textures: vec![texture("old")],
            rev: 1,
            ..Default::default()
        });
        let first = apply_sync(&DebugScene::empty(), received(&full)).unwrap();
        for over_limit in [
            DebugDelta {
                upsert_groups: vec![group("new")],
                ..Default::default()
            },
            DebugDelta {
                upsert_textures: vec![texture("new")],
                ..Default::default()
            },
        ] {
            assert!(matches!(
                apply_sync(&first, received(&DebugSyncMsg::Delta(over_limit))),
                Err(SyncError::InvalidScene)
            ));
        }

        let delta = DebugSyncMsg::Delta(DebugDelta {
            upsert_groups: vec![group("new")],
            removed_groups: vec!["remove".into()],
            upsert_textures: vec![texture("new")],
            removed_textures: vec!["old".into()],
            rev: 2,
            ..Default::default()
        });
        let next = apply_sync(&first, received(&delta)).unwrap();
        assert!(next.groups.contains_key("keep"));
        assert!(next.groups.contains_key("new"));
        assert!(!next.groups.contains_key("remove"));
        assert!(next.textures.contains_key("new"));
        assert!(!next.textures.contains_key("old"));
        assert!(first.groups.contains_key("remove"));
        assert!(first.textures.contains_key("old"));
    }

    #[test]
    fn transform_patch_validates_metadata_and_shares_geometry() {
        let mut list = DrawList::new();
        list.instance(
            "mesh",
            [0.0; 3],
            GroupTransform::identity().rotation,
            [1.0; 3],
            Color::WHITE,
            None,
            DepthMode::Test,
        );
        let full = DebugSyncMsg::Full(DebugFull {
            groups: vec![DebugGroup::new("moving", list, GroupOptions::default()).unwrap()],
            meshes: vec![
                MeshResource::new(
                    "mesh",
                    vec![[0.0; 3]; MAX_MESH_VERTICES],
                    vec![Color::WHITE; MAX_MESH_VERTICES],
                    None,
                    None,
                    vec![0, 1, 2],
                )
                .unwrap(),
            ],
            rev: 1,
            ..Default::default()
        });
        let first = apply_sync(&DebugScene::empty(), received(&full)).unwrap();
        let patch = |position| {
            DebugSyncMsg::Delta(DebugDelta {
                group_patches: vec![DebugGroupPatch {
                    name: "moving".into(),
                    visible: true,
                    anchor: Anchor::World,
                    transform: GroupTransform::from_position(position),
                    lifetime: Lifetime::Persistent,
                    expires_tick: None,
                    expires_at_ms: None,
                    revision: 2,
                }],
                rev: 2,
                ..Default::default()
            })
        };
        assert!(matches!(
            apply_sync(&first, received(&patch([f32::NAN, 0.0, 0.0]))),
            Err(SyncError::InvalidScene)
        ));
        let position = [100.0, 0.0, 0.0];
        let next = apply_sync(&first, received(&patch(position))).unwrap();
        assert_eq!(first.groups["moving"].transform.position, [0.0; 3]);
        assert_eq!(next.groups["moving"].transform.position, position);
        assert!(Arc::ptr_eq(&first.meshes["mesh"], &next.meshes["mesh"]));
        assert!(Arc::ptr_eq(
            &first.groups["moving"].items,
            &next.groups["moving"].items,
        ));
    }

    #[test]
    fn anchored_line_endpoints_survive_full_sync() {
        let mut list = DrawList::new();
        list.anchored_line(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            (Anchor::car(3), Anchor::car(9)),
            Color::WHITE,
            Width::pixels(1.0),
            DepthMode::Test,
        );
        let message = DebugSyncMsg::Full(DebugFull {
            groups: vec![DebugGroup::new("link", list, GroupOptions::default()).unwrap()],
            rev: 1,
            ..Default::default()
        });
        let scene = apply_sync(&DebugScene::empty(), received(&message)).unwrap();
        let DebugItem::Line(line) = &scene.groups["link"].items[0] else {
            panic!("expected a line item");
        };
        assert_eq!(line.start_anchor, Some(Anchor::car(3)));
        assert_eq!(line.end_anchor, Some(Anchor::car(9)));
    }

    #[test]
    fn chunk_assembly_is_bounded_and_decodes_only_after_completion() {
        let message = DebugSyncMsg::Full(DebugFull {
            groups: vec![group("chunked")],
            rev: 3,
            ..Default::default()
        });
        let encoded = crate::proto::encode_debug_sync(&message).unwrap();
        let sim_chunks = crate::proto::split_debug_sync(&encoded, 9);
        let mut assembler = ChunkAssembler::default();
        let mut result = None;
        for sim_chunk in sim_chunks {
            let SimMsg::DebugChunk(chunk) = sim_chunk else {
                unreachable!()
            };
            result = assembler.push(chunk).unwrap().or(result);
        }
        assert!(matches!(
            result,
            Some(ValidatedDebugSync(DebugSyncMsg::Full(_)))
        ));
    }

    #[test]
    fn scan_memo_skips_idle_scan_and_records_coalesced_no_diff() {
        let retained = DebugRenderer::new_detached();
        let mut sent = SentDebug::default();

        // An empty first publication needs one scan, then idle iterations stop.
        let empty = retained.snapshot();
        assert!(sent.should_scan(&empty));
        assert!(next_debug_sync(&empty, &sent).is_none());
        assert!(!sent.should_scan(&retained.snapshot()));

        let mut draw = DrawList::new();
        draw.point([0.0; 3], Color::RED, Width::pixels(2.0), DepthMode::Test);
        retained
            .replace_group("idle", draw, GroupOptions::default())
            .unwrap();
        let changed = retained.snapshot();
        assert!(sent.should_scan(&changed));
        assert!(matches!(
            next_debug_sync(&changed, &sent),
            Some(DebugSyncMsg::Full(_))
        ));
        mark_debug_sent(&mut sent, &changed);
        assert!(!sent.should_scan(&retained.snapshot()));

        // Two updates coalesce into one delta. Idle scans stop after it.
        for x in [3.0, 4.0] {
            retained
                .set_group_transform("idle", GroupTransform::from_position([x, 0.0, 0.0]))
                .unwrap();
        }
        let coalesced = retained.snapshot();
        assert!(sent.should_scan(&coalesced));
        assert!(matches!(
            next_debug_sync(&coalesced, &sent),
            Some(DebugSyncMsg::Delta(_))
        ));
        mark_debug_sent(&mut sent, &coalesced);
        assert!(!sent.should_scan(&retained.snapshot()));

        retained
            .replace_group("temporary", DrawList::new(), GroupOptions::default())
            .unwrap();
        retained.clear_group("temporary").unwrap();
        let no_diff = retained.snapshot();
        assert!(sent.should_scan(&no_diff));
        assert!(next_debug_sync(&no_diff, &sent).is_none());
        assert!(!sent.should_scan(&no_diff));
    }

    #[test]
    fn delta_patch_to_missing_group_is_rejected() {
        let delta = DebugSyncMsg::Delta(DebugDelta {
            group_patches: vec![DebugGroupPatch {
                name: "missing".into(),
                visible: true,
                anchor: crate::debug::Anchor::World,
                transform: crate::debug::GroupTransform::identity(),
                lifetime: Lifetime::Persistent,
                expires_tick: None,
                expires_at_ms: None,
                revision: 2,
            }],
            rev: 2,
            ..Default::default()
        });
        assert!(matches!(
            apply_sync(&DebugScene::empty(), received(&delta)),
            Err(SyncError::MissingGroup(_))
        ));
    }
}
