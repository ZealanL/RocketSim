use std::{
    collections::HashMap,
    error::Error,
    fs,
    mem::swap,
    path::{Path, PathBuf},
    str::SplitAsciiWhitespace,
};

use rocketsim::{CollisionMeshFile, CollisionMeshLocalFrame, GameMode, Vec3A};

struct ComponentFrame {
    triangles: usize,
    frame: CollisionMeshLocalFrame,
}

fn parse_vector(tokens: &mut SplitAsciiWhitespace<'_>) -> Result<Vec3A, Box<dyn Error>> {
    let mut lanes = [0.0; 3];
    for lane in &mut lanes {
        *lane = f32::from_bits(
            tokens
                .next()
                .ok_or("missing local-frame coordinate")?
                .parse()?,
        );
    }
    let vector = Vec3A::from_array(lanes);
    if !vector.is_finite() {
        return Err("non-finite local-frame coordinate".into());
    }
    Ok(vector)
}

fn parse(text: &str) -> Result<HashMap<&str, ComponentFrame>, Box<dyn Error>> {
    let mut tokens = text.split_ascii_whitespace();
    if tokens.next() != Some("RSLOCAL") || tokens.next() != Some("1") {
        return Err("unsupported local-frame header".into());
    }

    let mut frames = HashMap::new();
    loop {
        match tokens.next() {
            Some("component") => (),
            Some("end") if !frames.is_empty() && tokens.next().is_none() => return Ok(frames),
            _ => return Err("expected a local-frame component or end of file".into()),
        }

        let name = tokens.next().ok_or("missing mesh filename")?;
        let path = Path::new(name);
        if path.file_name().and_then(|value| value.to_str()) != Some(name)
            || path.extension().and_then(|value| value.to_str()) != Some("cmf")
        {
            return Err(format!("invalid local-frame mesh filename: {name}").into());
        }

        let triangles = tokens.next().ok_or("missing triangle count")?.parse()?;
        let count: usize = tokens.next().ok_or("missing vertex count")?.parse()?;
        if triangles == 0 || count == 0 {
            return Err(format!("empty mesh component: {name}").into());
        }

        let translation = parse_vector(&mut tokens)?;
        let mut vertices = Vec::new();
        for _ in 0..count {
            vertices.push(parse_vector(&mut tokens)?);
        }

        let frame = CollisionMeshLocalFrame {
            translation,
            vertices,
        };
        if frames
            .insert(name, ComponentFrame { triangles, frame })
            .is_some()
        {
            return Err(format!("duplicate local frame for {name}").into());
        }
    }
}

fn soccar_paths(mesh_root: &Path) -> Result<Vec<PathBuf>, std::io::Error> {
    let mut paths = Vec::new();
    for entry in fs::read_dir(mesh_root.join(GameMode::Soccar.name()))? {
        let path = entry?.path();
        if path.extension().is_some_and(|ext| ext == "cmf") && path.is_file() {
            paths.push(path);
        }
    }
    paths.sort_unstable();
    Ok(paths)
}

pub(super) fn init(mesh_root: &Path, frame_path: &Path) -> Result<(), Box<dyn Error>> {
    let text = fs::read_to_string(frame_path)?;
    let mut frames = parse(&text)?;
    let mut meshes = Vec::new();
    let mut local_frames = Vec::new();

    for path in soccar_paths(mesh_root)? {
        let bytes = fs::read(&path)?;
        if let Some(frame) = path
            .file_name()
            .and_then(|name| name.to_str())
            .and_then(|name| frames.remove(name))
        {
            let mesh = CollisionMeshFile::read_from_bytes(&bytes)?;
            if mesh.get_indices().len() / 3 != frame.triangles
                || mesh.get_vertices().len() != frame.frame.vertices.len()
            {
                return Err(format!("local-frame counts do not match {}", path.display()).into());
            }
            local_frames.push(((GameMode::Soccar, mesh.get_hash()), frame.frame));
        }
        meshes.push(bytes);
    }

    if let Some(name) = frames.keys().min() {
        return Err(format!("local-frame mesh file is missing: {name}").into());
    }
    rocketsim::init_from_mem_with_local_frames([(GameMode::Soccar, meshes)], local_frames, true)?;
    Ok(())
}

pub(super) fn init_reference_goal_order(mesh_root: &Path) -> Result<(), Box<dyn Error>> {
    let mut meshes = Vec::new();
    let mut goals = HashMap::new();
    for path in soccar_paths(mesh_root)? {
        let bytes = fs::read(path)?;
        let mesh = CollisionMeshFile::read_from_bytes(&bytes)?;
        if let Some(frame) = mesh.local_frame() {
            goals.insert(mesh.get_hash(), frame.clone());
        }
        meshes.push(bytes);
    }

    let mut local_frames = Vec::new();
    // The two goal halves share a Y table. The pinned loader gives each half
    // the Y order of the other half. X, Z, and the translation stay unchanged.
    for (a, b) in [(0x94fb_0d5c, 0xdea0_7102), (0xbd4f_bea8, 0x39a4_7f63)] {
        let mut left = goals
            .remove(&a)
            .ok_or_else(|| format!("missing exact frame for {a:#010x}"))?;
        let mut right = goals
            .remove(&b)
            .ok_or_else(|| format!("missing exact frame for {b:#010x}"))?;
        if left.translation != right.translation || left.vertices.len() != right.vertices.len() {
            return Err("goal halves do not share a local frame layout".into());
        }

        for (left, right) in left.vertices.iter_mut().zip(&mut right.vertices) {
            swap(&mut left.y, &mut right.y);
        }
        local_frames.extend([
            ((GameMode::Soccar, a), left),
            ((GameMode::Soccar, b), right),
        ]);
    }

    rocketsim::init_from_mem_with_local_frames([(GameMode::Soccar, meshes)], local_frames, true)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_frame_keeps_signed_zero_and_rejects_malformed_files() {
        let component = "component mesh_0.cmf 1 1 0 0 0\n2147483648 0 0\n";
        let text = format!("RSLOCAL 1\n{component}end\n");
        let frames = parse(&text).unwrap();
        assert_eq!(
            frames["mesh_0.cmf"].frame.vertices[0].x.to_bits(),
            0x8000_0000
        );

        let bad = [
            format!("RSLOCAL 2\n{component}end"),
            format!("RSLOCAL 1\n{component}{component}end"),
            format!("RSLOCAL 1\n{component}garbage end"),
            format!("RSLOCAL 1\n{component}end garbage"),
            text.replace("mesh_0.cmf", "../mesh_0.cmf"),
            text.replace("2147483648", "2139095040"),
            text.replace("1 1 0", "1 2 0"),
        ];
        for text in bad {
            assert!(parse(&text).is_err(), "accepted {text:?}");
        }
    }
}
