use std::{
    io::{Cursor, Error as IoError, ErrorKind, Result as IoResult},
    num::Wrapping,
    sync::Arc,
};

use byteorder::{LittleEndian, ReadBytesExt};
use glam::Vec3A;
use log::info;

use crate::bullet::collision::shapes::triangle_mesh::TriangleMesh;

mod goal_frames;

/// Default folder searched by [`crate::init_from_default`] (`./collision_meshes/`).
pub const COLLISION_MESH_BASE_PATH: &str = "./collision_meshes/";
/// Mesh file extension (`.cmf`) scanned by [`crate::init`].
pub const COLLISION_MESH_FILE_EXTENSION: &str = "cmf";

/// Fallback goal translation in Bullet units, equal to 5120 uu.
/// Known goal meshes use their exact local frames instead.
pub const GOAL_COMPONENT_TRANSLATION_BT: f32 = 102.4;

/// Exact component-local mesh data supplied to
/// [`crate::init_from_mem_with_local_frames`].
///
/// `vertices` must be in the same order as the mesh vertices. `translation`
/// must be used with these vertices. World vertices and the mesh hash do not
/// change.
#[derive(Debug, Clone)]
pub struct CollisionMeshLocalFrame {
    /// Rigid-body translation that must be used with these vertices.
    pub translation: Vec3A,
    /// Component-local vertices in mesh vertex order.
    pub vertices: Vec<Vec3A>,
}

trait FromCursor {
    fn from_cursor(bytes: &mut Cursor<&[u8]>) -> IoResult<Self>
    where
        Self: Sized;
}

impl FromCursor for Vec3A {
    fn from_cursor(bytes: &mut Cursor<&[u8]>) -> IoResult<Self> {
        Ok(Self::new(
            bytes.read_f32::<LittleEndian>()?,
            bytes.read_f32::<LittleEndian>()?,
            bytes.read_f32::<LittleEndian>()?,
        ))
    }
}

/// One parsed `.cmf` arena component (triangles + vertices in Bullet units).
///
/// Obtain via [`crate::get_arena_collision_mesh_files`] after [`crate::init`].
/// The world vertices and triangle indices stay as stored in the file.
/// Physics can use a component-local frame instead.
#[derive(Debug, Clone)]
pub struct CollisionMeshFile {
    indices: Vec<usize>,
    vertices: Vec<Vec3A>,
    hash: u32,
    local_frame: Option<Arc<CollisionMeshLocalFrame>>,
}

impl CollisionMeshFile {
    /// Hash identifying which known arena component this is.
    ///
    /// [`crate::init`] matches it against the expected per-mode hashes.
    /// It skips unknown components and rejects duplicate or missing components.
    #[inline]
    pub const fn get_hash(&self) -> u32 {
        self.hash
    }

    /// From: <https://stackoverflow.com/questions/20511347/a-good-hash-function-for-a-vector/72073933#72073933>
    #[allow(clippy::cast_sign_loss)]
    #[allow(clippy::cast_possible_truncation)]
    fn calculate_hash(indices: &Vec<usize>, vertices: &[Vec3A]) -> u32 {
        const HASH_VAL_MUELLER: Wrapping<u32> = Wrapping(0x45D_9F3B);
        const HASH_VAL_SHIFT: Wrapping<u32> = Wrapping(0x9E37_79B9);

        let mut hash = Wrapping((vertices.len() + (indices.len() / 3 * vertices.len())) as u32);

        for &vert_idx in indices {
            for pos in vertices[vert_idx].to_array() {
                let mut cur_val = Wrapping(pos as i32 as u32);
                cur_val = ((cur_val >> 16) ^ cur_val) * HASH_VAL_MUELLER;
                cur_val = ((cur_val >> 16) ^ cur_val) * HASH_VAL_MUELLER;
                cur_val = (cur_val >> 16) ^ cur_val;
                hash ^= cur_val + HASH_VAL_SHIFT + (hash << 6) + (hash >> 2);
            }
        }

        hash.0
    }

    /// Parses the `.cmf` binary format (`u32 tri_count, u32 vert_count`,
    /// then packed triangles and `f32 xyz` vertices, little-endian).
    ///
    /// # Errors
    ///
    /// Returns an I/O error on truncated data.
    /// Panics on empty or oversized (>1M) counts.
    /// Panics on out-of-range indices.
    pub fn read_from_bytes(source: &[u8]) -> IoResult<Self> {
        const MAX_VERT_OR_TRI_COUNT: usize = 1_000_000;

        let mut bytes = Cursor::new(source);
        let num_tris = bytes.read_u32::<LittleEndian>()? as usize;
        let num_indices = num_tris * 3;
        let num_vertices = bytes.read_u32::<LittleEndian>()? as usize;

        assert!(
            num_tris.min(num_vertices) != 0 && num_tris.max(num_vertices) <= MAX_VERT_OR_TRI_COUNT,
            "Invalid collision mesh file (bad triangle/vertex count: [{num_tris}/{num_vertices}])"
        );

        let mut indices = Vec::with_capacity(num_indices);
        for _ in 0..num_indices {
            indices.push(bytes.read_u32::<LittleEndian>()? as usize);
        }

        let mut vertices = Vec::with_capacity(num_vertices);
        for _ in 0..num_vertices {
            vertices.push(Vec3A::from_cursor(&mut bytes)?);
        }

        #[cfg(debug_assertions)]
        {
            // Verify that the triangle data is correct
            for &vert_idx in &indices {
                assert!(
                    vert_idx < num_vertices,
                    "Invalid collision mesh file (bad triangle vertex index)"
                );
            }
        }

        let hash = Self::calculate_hash(&indices, &vertices);
        let local_frame = goal_frames::from_cmf(hash, source, &vertices).map(Arc::new);

        info!("\tLoaded {num_vertices} verts and {num_tris} tris, hash: {hash:#x}");

        Ok(Self {
            indices,
            vertices,
            hash,
            local_frame,
        })
    }

    /// Attach an exact component-local frame. World vertices stay unchanged.
    ///
    /// # Errors
    ///
    /// Returns `InvalidData` when the vertex count does not match or a value
    /// is not finite.
    pub(crate) fn set_local_frame(&mut self, frame: CollisionMeshLocalFrame) -> IoResult<()> {
        if frame.vertices.len() != self.vertices.len() {
            return Err(IoError::new(
                ErrorKind::InvalidData,
                "local frame vertex count does not match the mesh",
            ));
        }
        if !frame.translation.is_finite() || frame.vertices.iter().any(|v| !v.is_finite()) {
            return Err(IoError::new(
                ErrorKind::InvalidData,
                "local frame has a non-finite value",
            ));
        }
        self.local_frame = Some(Arc::new(frame));
        Ok(())
    }

    /// Borrow the exact local frame for this component, if available.
    ///
    /// Returns the supplied frame or the built-in frame for a known mesh.
    /// Returns `None` when local vertices are calculated from world vertices.
    pub fn local_frame(&self) -> Option<&CollisionMeshLocalFrame> {
        self.local_frame.as_deref()
    }

    /// Triangle mesh in stored (world) coordinates.
    pub fn make_bullet_mesh(&self) -> TriangleMesh {
        TriangleMesh::new(&self.vertices, &self.indices)
    }

    /// Rigid-body translation for the local collision mesh, in Bullet units.
    ///
    /// Use the exact translation if a frame is available. Otherwise use the
    /// goal translation for components centered beyond either back wall on Y.
    /// Other components use zero translation.
    pub fn component_translation(&self) -> Vec3A {
        if let Some(frame) = &self.local_frame {
            return frame.translation;
        }
        let mut min = Vec3A::splat(f32::MAX);
        let mut max = Vec3A::splat(f32::MIN);
        for v in &self.vertices {
            min = min.min(*v);
            max = max.max(*v);
        }
        let center_y = (min.y + max.y) * 0.5;
        if center_y > GOAL_COMPONENT_TRANSLATION_BT {
            Vec3A::new(0.0, GOAL_COMPONENT_TRANSLATION_BT, 0.0)
        } else if center_y < -GOAL_COMPONENT_TRANSLATION_BT {
            Vec3A::new(0.0, -GOAL_COMPONENT_TRANSLATION_BT, 0.0)
        } else {
            Vec3A::ZERO
        }
    }

    /// Build the triangle mesh in component-local coordinates.
    ///
    /// Use the exact local vertices if a frame is available. Otherwise
    /// subtract the component translation from the stored world vertices.
    /// Place the result at [`Self::component_translation`].
    pub fn make_bullet_mesh_local(&self) -> TriangleMesh {
        if let Some(frame) = &self.local_frame {
            return TriangleMesh::new(&frame.vertices, &self.indices);
        }
        let translation = self.component_translation();
        if translation == Vec3A::ZERO {
            return self.make_bullet_mesh();
        }
        let local: Vec<Vec3A> = self.vertices.iter().map(|v| *v - translation).collect();
        TriangleMesh::new(&local, &self.indices)
    }

    /// World-space vertices in Bullet units (see `BT_TO_UU` = 50 for uu).
    pub fn get_vertices(&self) -> &[Vec3A] {
        &self.vertices
    }

    /// Triangle indices into [`CollisionMeshFile::get_vertices`] (3 per tri).
    pub fn get_indices(&self) -> &[usize] {
        &self.indices
    }
}
