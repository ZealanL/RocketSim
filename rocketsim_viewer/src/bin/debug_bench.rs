#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("debug-render-bench requires Linux and a surfaceless EGL driver");
    std::process::exit(1);
}

#[cfg(target_os = "linux")]
fn main() {
    native::main();
}

#[cfg(target_os = "linux")]
#[path = "../test_support/egl.rs"]
mod egl;

#[cfg(target_os = "linux")]
mod native {
    use std::{
        fs::File,
        io::BufWriter,
        path::{Path, PathBuf},
        sync::Arc,
    };

    use clap::Parser;
    use glam::{Mat3A, Mat4, Vec3, Vec3A};
    use glow::HasContext;
    use rocketsim_viewer::{
        geometry::lines::{Color as LineColor, Segment},
        render::{debug::DebugGl, lines::LinesGl, view::view_proj},
    };
    use rocketsim_vis::debug::{
        BuiltinMesh, BuiltinTexture, Color, DebugItem, DebugRenderer, DebugScene, DepthMode,
        DrawList, GroupOptions, MeshInstanceItem, MeshResource, PointItem, PolylineItem, Width,
    };

    use super::egl::Egl;

    const W: u32 = 1280;
    const H: u32 = 720;

    #[derive(Parser)]
    #[command(about = "Headless EGL benchmark for the retained DebugGl renderer")]
    struct Args {
        #[arg(long, default_value_t = 50_000)]
        lines: usize,
        #[arg(long, default_value_t = 10_000)]
        points: usize,
        #[arg(long, default_value_t = 5_000)]
        instances: usize,
        #[arg(long, default_value_t = 180)]
        frames: usize,
        #[arg(long, default_value_t = 30)]
        warmup: usize,
        /// Save a PNG for the regular benchmark or ordering checks.
        #[arg(long)]
        output: Option<PathBuf>,
        /// Save a JSON report.
        #[arg(long)]
        json: Option<PathBuf>,
        #[arg(
            long,
            help = "Run small GPU regression fixtures (ordering, depth, grid, line coverage)"
        )]
        check_ordering: bool,
        #[arg(
            long,
            help = "Check overlapping anchored lines keep cross-group blend order"
        )]
        check_anchored_overlap: bool,
        #[arg(
            long,
            help = "Rebuild group geometry buffers every frame for a same-scene baseline"
        )]
        rebuild: bool,
        #[arg(
            long,
            help = "Compare a few groups with many groups on the same fixed workload"
        )]
        many_groups: bool,
        #[arg(long, default_value_t = 2)]
        groups_few: usize,
        #[arg(long, default_value_t = 64)]
        groups_many: usize,
        #[arg(long, default_value_t = 1024)]
        group_instances: usize,
        #[arg(long, default_value_t = 1024)]
        group_lines: usize,
        /// Save the group comparison report and PNGs to this directory.
        #[arg(long, requires = "many_groups")]
        group_dir: Option<PathBuf>,
        #[arg(
            long,
            default_value_t = 1,
            help = "Verify every Nth measured pose; 0 disables verification"
        )]
        verify_stride: usize,
    }
    fn ensure(cond: bool, msg: &str) -> Result<(), String> {
        if cond { Ok(()) } else { Err(msg.into()) }
    }
    pub fn main() {
        if let Err(e) = run() {
            eprintln!("debug-render-bench: {e}");
            std::process::exit(1);
        }
    }
    fn run() -> Result<(), String> {
        let a = Args::parse();

        ensure(
            (1..=10_000).contains(&a.frames) && (1..=10_000).contains(&a.warmup),
            "frames and warmup must each be 1..10000",
        )?;
        if a.many_groups {
            validate_many_groups(&a)?;
        } else {
            ensure(
                a.lines <= 1_000_000 && a.points <= 60_000 && a.instances <= 60_000,
                "lines must be <=1000000; points and instances must be <=60000",
            )?;
            let line_groups = a.lines.div_ceil(4095);
            ensure(
                line_groups
                    .saturating_add(a.points)
                    .saturating_add(a.instances)
                    <= 65_536,
                "group item count exceeds DebugScene limit 65536",
            )?;
            let est = a
                .lines
                .saturating_mul(60)
                .saturating_add(a.points.saturating_mul(48))
                .saturating_add(a.instances.saturating_mul(112));
            ensure(
                est <= 8 * 1024 * 1024,
                "estimated workload exceeds DebugScene 8 MiB limit",
            )?;
        }
        let egl = Egl::new(W, H)?;
        let gl = egl.load_gl();
        let version = unsafe { gl.get_parameter_string(glow::VERSION) };
        let vendor = unsafe { gl.get_parameter_string(glow::RENDERER) };
        eprintln!("OpenGL renderer: {vendor}; version: {version}");
        if a.check_ordering {
            return check_opaque_occlusion(&gl, a.output.as_deref());
        }
        if a.check_anchored_overlap {
            return check_anchored_overlap(&gl, &a, &vendor, &version);
        }
        if a.many_groups {
            return run_many_groups(&gl, &a, &vendor, &version);
        }
        let (renderer, scene) = make_scene(&a)?;
        let mut gpu = DebugGl::new(&gl);
        gpu.set_profiling(true);
        let eye = Vec3::new(-5000.0, -6000.0, 4500.0);
        let target = Vec3::new(0.0, 0.0, 500.0);
        let forward = (target - eye).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let view = Mat4::from_cols(
            glam::Vec4::new(right.x, up.x, -forward.x, 0.0),
            glam::Vec4::new(right.y, up.y, -forward.y, 0.0),
            glam::Vec4::new(right.z, up.z, -forward.z, 0.0),
            glam::Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
        );
        let f = 1.0 / (60_f32.to_radians() * 0.5).tan();
        let aspect = W as f32 / H as f32;
        let near = 10.0;
        let far = 30_000.0;
        let proj = Mat4::from_cols(
            glam::Vec4::new(f / aspect, 0.0, 0.0, 0.0),
            glam::Vec4::new(0.0, f, 0.0, 0.0),
            glam::Vec4::new(0.0, 0.0, far / (near - far), -1.0),
            glam::Vec4::new(0.0, 0.0, near * far / (near - far), 0.0),
        );
        let mut cpu = Vec::new();
        let mut gpu_ms = Vec::new();
        let mut warmup_uploads = None;
        let mut wall_ms = Vec::new();
        for frame in 0..a.warmup + a.frames {
            unsafe {
                gl.viewport(0, 0, W as i32, H as i32);
                gl.clear_color(0.025, 0.035, 0.055, 1.0);
                gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            }
            let frame_scene = if a.rebuild {
                with_geometry_revision(&scene, frame as u64 + 1)
            } else {
                Arc::clone(&scene)
            };
            let wall_started = std::time::Instant::now();
            gpu.sync(&gl, &frame_scene);
            gpu.draw(&gl, &frame_scene, None, &view, &proj, [W as f32, H as f32]);
            unsafe {
                gl.finish();
            }
            let s = gpu.stats();
            if a.warmup > 0 && frame + 1 == a.warmup {
                warmup_uploads = Some((s.mesh_uploads, s.line_uploads, s.upload_bytes));
            }
            if frame >= a.warmup {
                wall_ms.push(wall_started.elapsed().as_secs_f64() * 1000.0);
                cpu.push(s.cpu_ms);
                if let Some(v) = s.gpu_ms {
                    gpu_ms.push(v);
                }
            }
            let err = unsafe { gl.get_error() };
            ensure(
                err == glow::NO_ERROR,
                &format!("OpenGL error 0x{err:04x} on frame {frame}"),
            )?;
        }
        let mut rgba = vec![0_u8; (W * H * 4) as usize];
        unsafe {
            gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
            gl.read_pixels(
                0,
                0,
                W as i32,
                H as i32,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelPackData::Slice(Some(&mut rgba[..])),
            );
        }
        ensure(
            rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 255),
            "readback has non-opaque alpha pixels",
        )?;
        let background = [rgba[0], rgba[1], rgba[2]];
        let nonbg = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|p| p[0..3] != background)
            .count();
        ensure(nonbg > 0, "render readback is entirely background")?;
        if let Some(path) = &a.output {
            save_rgba_png(path, &rgba)?;
        }
        let s = gpu.stats();
        let (warm_mesh, warm_lines, warm_bytes) = warmup_uploads.ok_or_else(|| {
            "warmup must be at least one frame to measure upload deltas".to_string()
        })?;
        let mesh_uploads_delta = s.mesh_uploads - warm_mesh;
        let line_uploads_delta = s.line_uploads - warm_lines;
        let upload_bytes_delta = s.upload_bytes - warm_bytes;
        if !a.rebuild {
            ensure(
                mesh_uploads_delta == 0 && line_uploads_delta == 0 && upload_bytes_delta == 0,
                "cached workload uploaded resources after warmup",
            )?;
        }
        println!(
            "mode={} frames={} warmup={} line_segments={} points={} instances={} draw_calls={} uploads={} upload_bytes={} mesh_uploads_delta={} line_uploads_delta={} upload_bytes_delta={} cpu_ms_mean={:.3} cpu_ms_p50={:.3} cpu_ms_p95={:.3} gpu_ms_mean={} wall_total_ms_mean={:.3} non_background_pixels={} image={}",
            if a.rebuild { "rebuild" } else { "cached" },
            a.frames,
            a.warmup,
            a.lines,
            a.points,
            a.instances,
            s.draw_calls,
            s.mesh_uploads + s.line_uploads,
            s.upload_bytes,
            mesh_uploads_delta,
            line_uploads_delta,
            upload_bytes_delta,
            mean(&cpu),
            percentile(&mut cpu.clone(), 0.50),
            percentile(&mut cpu.clone(), 0.95),
            if gpu_ms.is_empty() {
                "n/a".to_string()
            } else {
                format!("{:.3}", mean(&gpu_ms))
            },
            mean(&wall_ms),
            nonbg,
            display_path(a.output.as_deref())
        );
        if let Some(path) = a.json {
            let data = format!(
                "{{\"renderer\":\"{}\",\"version\":\"{}\",\"mode\":\"{}\",\"frames\":{},\"warmup\":{},\"lines\":{},\"points\":{},\"instances\":{},\"draw_calls\":{},\"mesh_uploads\":{},\"line_uploads\":{},\"upload_bytes\":{},\"mesh_uploads_delta\":{},\"line_uploads_delta\":{},\"upload_bytes_delta\":{},\"wall_total_ms_mean\":{:.6},\"cpu_ms_mean\":{:.6},\"cpu_ms_p50\":{:.6},\"cpu_ms_p95\":{:.6},\"gpu_ms_mean\":{},\"non_background_pixels\":{},\"image\":{}}}",
                escape(&vendor),
                escape(&version),
                if a.rebuild { "rebuild" } else { "cached" },
                a.frames,
                a.warmup,
                a.lines,
                a.points,
                a.instances,
                s.draw_calls,
                s.mesh_uploads,
                s.line_uploads,
                s.upload_bytes,
                mesh_uploads_delta,
                line_uploads_delta,
                upload_bytes_delta,
                mean(&wall_ms),
                mean(&cpu),
                percentile(&mut cpu.clone(), 0.50),
                percentile(&mut cpu.clone(), 0.95),
                if gpu_ms.is_empty() {
                    "null".to_string()
                } else {
                    format!("{:.6}", mean(&gpu_ms))
                },
                nonbg,
                json_path(a.output.as_deref())
            );
            std::fs::write(path, data).map_err(|e| e.to_string())?;
        }
        gpu.destroy(&gl);
        drop(egl);
        let _ = renderer;
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Few versus many independent debug groups
    //
    // Both variants draw the same mesh instances and the same anchored line
    // segments. Only the number of groups changes. The item positions come
    // from their global index, so moving an item to another group does not
    // change its world position. The camera and the ball anchor move with a
    // fixed frame index. A separate pass renders both variants again and
    // compares every readback byte.
    // -----------------------------------------------------------------------

    const GROUP_MESH_ID: &str = "many-groups-quad";
    const GROUP_INSTANCE_SPACING: f32 = 360.0;
    const GROUP_LINE_SPACING: f32 = 320.0;
    const GROUP_LINE_HALF: f32 = 60.0;
    const GROUP_LINE_Z: f32 = -1200.0;
    /// Coincident translucent segments for the cross-group blend-order check.
    const OVERLAP_SEGMENTS: usize = 64;

    struct GroupScene {
        _renderer: DebugRenderer,
        scene: Arc<DebugScene>,
        groups: usize,
        expected_instances: u64,
        expected_segments: u64,
    }

    #[derive(Default)]
    struct VariantStats {
        groups: usize,
        draw_calls: u64,
        instances: u64,
        segments: u64,
        points: u64,
        gpu_samples: u64,
        sync_ms: Vec<f64>,
        prepare_ms: Vec<f64>,
        draw_ms: Vec<f64>,
        wall_ms: Vec<f64>,
        gpu_ms: Vec<f64>,
        upload_bytes: Vec<u64>,
        mesh_uploads_after_warmup: u64,
        line_uploads_after_warmup: u64,
    }

    #[derive(Default)]
    struct VerifyStats {
        poses: usize,
        pixels: u64,
        mismatched_pixels: u64,
        mismatched_channels: u64,
        max_channel_delta: u8,
        first_mismatch: Option<(usize, usize, usize, usize)>,
    }

    struct Pose {
        view: Mat4,
        proj: Mat4,
        ball_pos: Vec3A,
        ball_rot: Mat3A,
    }

    fn validate_many_groups(a: &Args) -> Result<(), String> {
        use rocketsim_vis::debug::{
            MAX_DEBUG_BYTES, MAX_GROUPS, MAX_ITEMS_PER_GROUP, MAX_TOTAL_ITEMS,
        };
        ensure(a.groups_few >= 1, "groups-few must be at least 1")?;
        ensure(
            a.groups_many >= a.groups_few,
            "groups-many must be at least groups-few",
        )?;
        ensure(
            a.groups_many <= MAX_GROUPS,
            &format!("groups-many must be <= {MAX_GROUPS}"),
        )?;
        ensure(a.group_instances >= 1, "group-instances must be at least 1")?;
        ensure(a.group_lines >= 1, "group-lines must be at least 1")?;
        let total = a.group_instances.saturating_add(a.group_lines);
        ensure(
            total <= MAX_TOTAL_ITEMS,
            &format!("instances plus lines must be <= {MAX_TOTAL_ITEMS}; got {total}"),
        )?;
        let per_group = a
            .group_instances
            .div_ceil(a.groups_few)
            .saturating_add(a.group_lines.div_ceil(a.groups_few));
        ensure(
            per_group <= MAX_ITEMS_PER_GROUP,
            &format!("items per group must be <= {MAX_ITEMS_PER_GROUP}; got {per_group}"),
        )?;
        let est = a
            .group_instances
            .saturating_mul(112)
            .saturating_add(a.group_lines.saturating_mul(60))
            .saturating_add(a.groups_many.saturating_mul(160));
        ensure(
            est <= MAX_DEBUG_BYTES,
            &format!("estimated group bytes exceed the {MAX_DEBUG_BYTES} byte scene limit"),
        )?;
        Ok(())
    }

    fn run_many_groups(
        gl: &glow::Context,
        a: &Args,
        vendor: &str,
        version: &str,
    ) -> Result<(), String> {
        use rocketsim::{ArenaState, GameMode};

        let few = make_group_scene(a, a.groups_few)?;
        let many = make_group_scene(a, a.groups_many)?;
        let mut state = ArenaState::new_empty(GameMode::TheVoid);
        let mut few_gl = DebugGl::new(gl);
        few_gl.set_profiling(false);
        let mut many_gl = DebugGl::new(gl);
        many_gl.set_profiling(false);

        let few_stats = measure_group_variant(gl, &mut few_gl, &few, &mut state, a)?;
        let many_stats = measure_group_variant(gl, &mut many_gl, &many, &mut state, a)?;

        eprintln!("many-groups renderer: {vendor}; version: {version}");
        print_group_variant("few", &few_stats, a);
        print_group_variant("many", &many_stats, a);

        let verify =
            verify_group_variants(gl, &mut few_gl, &few, &mut many_gl, &many, &mut state, a)?;
        let verification_result = verification_result(&verify);
        println!(
            "many-groups verify poses={} pixels={} mismatched_pixels={} mismatched_channels={} result={verification_result}",
            verify.poses, verify.pixels, verify.mismatched_pixels, verify.mismatched_channels
        );
        write_group_report(a, vendor, version, &few_stats, &many_stats, &verify)?;
        println!(
            "PASS many-groups: groups_few={} groups_many={} instances={} segments={} verified_poses={} artifacts={}",
            a.groups_few,
            a.groups_many,
            a.group_instances,
            a.group_lines,
            verify.poses,
            display_path(a.group_dir.as_deref())
        );

        few_gl.destroy(gl);
        many_gl.destroy(gl);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Overlapping anchored lines across independent groups
    //
    // Every segment is coincident and translucent, so blend order controls the
    // result. Group count changes, but the canonical sequence does not. The
    // check proves that the merged anchored batch keeps scene order: a few
    // groups and many groups must render identical bytes. A reversed color
    // order must differ, which proves the comparison can detect order changes.
    // -----------------------------------------------------------------------

    struct OverlapScene {
        _renderer: DebugRenderer,
        scene: Arc<DebugScene>,
        groups: usize,
    }

    fn make_overlap_scene(groups: usize, reversed: bool) -> Result<OverlapScene, String> {
        use rocketsim_vis::debug::{Anchor, LineItem};
        let groups = groups.clamp(1, OVERLAP_SEGMENTS);
        let renderer = DebugRenderer::new_detached();
        let anchor = Anchor::World;
        for group in 0..groups {
            let start = OVERLAP_SEGMENTS * group / groups;
            let end = OVERLAP_SEGMENTS * (group + 1) / groups;
            let mut items = Vec::with_capacity(end - start);
            for index in start..end {
                let shade = if reversed {
                    OVERLAP_SEGMENTS - 1 - index
                } else {
                    index
                };
                let color = if shade % 2 == 0 {
                    Color::rgba(0.9, 0.1, 0.1, 0.5)
                } else {
                    Color::rgba(0.1, 0.9, 0.1, 0.5)
                };
                items.push(DebugItem::Line(LineItem {
                    start: [-300.0, 0.0, 0.0],
                    end: [300.0, 0.0, 0.0],
                    color,
                    width: Width::Pixels(48.0),
                    depth: DepthMode::Test,
                    start_anchor: Some(anchor.clone()),
                    end_anchor: Some(anchor.clone()),
                }));
            }
            renderer
                .replace_group(
                    &format!("overlap-group-{group:04}"),
                    DrawList { items },
                    GroupOptions {
                        anchor: anchor.clone(),
                        ..Default::default()
                    },
                )
                .map_err(|e| e.to_string())?;
        }
        Ok(OverlapScene {
            scene: renderer.snapshot(),
            _renderer: renderer,
            groups,
        })
    }

    fn render_overlap(
        gl: &glow::Context,
        gpu: &mut DebugGl,
        scene: &OverlapScene,
        view: &Mat4,
        proj: &Mat4,
    ) -> Result<(Vec<u8>, u64, u64), String> {
        gpu.sync(gl, &scene.scene);
        clear_group_frame(gl);
        gpu.draw(gl, &scene.scene, None, view, proj, [W as f32, H as f32]);
        let rgba = read_rgba(gl, "anchored overlap")?;
        let stats = gpu.stats();
        Ok((rgba, stats.draw_calls, stats.segments))
    }

    fn check_anchored_overlap(
        gl: &glow::Context,
        a: &Args,
        vendor: &str,
        version: &str,
    ) -> Result<(), String> {
        ensure(a.groups_few >= 1, "groups-few must be at least 1")?;
        ensure(
            a.groups_many >= a.groups_few,
            "groups-many must be at least groups-few",
        )?;
        let few = make_overlap_scene(a.groups_few, false)?;
        let many = make_overlap_scene(a.groups_many, false)?;
        let reversed = make_overlap_scene(a.groups_many, true)?;
        let aspect = W as f32 / H as f32;
        let (view, proj) = view_proj(
            Vec3::new(0.0, -1500.0, 500.0),
            Vec3::new(0.0, 0.0, 0.0),
            60.0,
            aspect,
        );
        let mut few_gl = DebugGl::new(gl);
        let mut many_gl = DebugGl::new(gl);
        let mut reversed_gl = DebugGl::new(gl);
        let (few_rgba, few_draws, few_segments) =
            render_overlap(gl, &mut few_gl, &few, &view, &proj)?;
        let (many_rgba, many_draws, many_segments) =
            render_overlap(gl, &mut many_gl, &many, &view, &proj)?;
        let (reversed_rgba, reversed_draws, _) =
            render_overlap(gl, &mut reversed_gl, &reversed, &view, &proj)?;

        let expected = OVERLAP_SEGMENTS as u64;
        ensure(
            few_segments == expected && many_segments == expected,
            &format!(
                "anchored overlap segments few={few_segments} many={many_segments}, expected {expected}"
            ),
        )?;
        // Compatible segments merge across groups. One depth pass must use one
        // draw call for every group count.
        ensure(
            few_draws == 1 && many_draws == 1 && reversed_draws == 1,
            &format!(
                "anchored line draw calls few={few_draws} many={many_draws} reversed={reversed_draws}, expected 1; cross-group merge did not produce one draw per depth pass"
            ),
        )?;

        let background = [few_rgba[0], few_rgba[1], few_rgba[2]];
        let non_background = few_rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|pixel| pixel[0..3] != background)
            .count();
        ensure(
            non_background > 0,
            "anchored overlap scene rendered only the clear color",
        )?;

        let merged = diff_rgba(&few_rgba, &many_rgba, 0);
        if merged.mismatched_pixels > 0 {
            save_fixture(a.output.as_deref(), "overlap-few", &few_rgba)?;
            save_fixture(a.output.as_deref(), "overlap-many", &many_rgba)?;
            let (_, x, y, channel) = merged.first_mismatch.expect("mismatch has a first pixel");
            return Err(format!(
                "few and many groups differ at {} pixels, {} channels, max delta {}; first at pixel ({x}, {y}), channel {channel}",
                merged.mismatched_pixels, merged.mismatched_channels, merged.max_channel_delta
            ));
        }

        let sensitivity = diff_rgba(&many_rgba, &reversed_rgba, 0);
        ensure(
            sensitivity.mismatched_pixels > 0,
            "reversed anchored-line order rendered identically; the overlap check cannot detect blend-order changes",
        )?;

        if let Some(path) = &a.output {
            save_rgba_png(path, &many_rgba)?;
        }
        if let Some(path) = &a.json {
            let data = format!(
                "{{\"renderer\":\"{}\",\"version\":\"{}\",\"scope\":\"surfaceless EGL 1280x720, coincident translucent anchored lines\",\"segments\":{},\"groups_few\":{},\"groups_many\":{},\"few\":{{\"draw_calls\":{},\"segments\":{}}},\"many\":{{\"draw_calls\":{},\"segments\":{}}},\"verification\":{{\"result\":\"identical\",\"mismatched_pixels\":0,\"mismatched_channels\":0}},\"order_sensitivity\":{{\"mismatched_pixels\":{},\"mismatched_channels\":{}}},\"non_background_pixels\":{},\"artifacts\":{}}}",
                escape(vendor),
                escape(version),
                OVERLAP_SEGMENTS,
                few.groups,
                many.groups,
                few_draws,
                few_segments,
                many_draws,
                many_segments,
                sensitivity.mismatched_pixels,
                sensitivity.mismatched_channels,
                non_background,
                json_path(a.output.as_deref())
            );
            std::fs::write(path, data).map_err(|e| e.to_string())?;
        }
        println!(
            "PASS anchored-overlap: groups_few={} groups_many={} segments={} draw_calls_few={} draw_calls_many={} mismatched_pixels=0 order_sensitivity_pixels={} non_background_pixels={} artifacts={}",
            few.groups,
            many.groups,
            OVERLAP_SEGMENTS,
            few_draws,
            many_draws,
            sensitivity.mismatched_pixels,
            non_background,
            display_path(a.output.as_deref())
        );

        few_gl.destroy(gl);
        many_gl.destroy(gl);
        reversed_gl.destroy(gl);
        Ok(())
    }

    fn make_group_scene(a: &Args, groups: usize) -> Result<GroupScene, String> {
        use rocketsim_vis::debug::{Anchor, LineItem};

        let r = DebugRenderer::new_detached();
        let mut positions = Vec::new();
        let mut colors = Vec::new();
        let mut normals = Vec::new();
        // A flat quad has one surface. A closed mesh has front and back faces
        // at its silhouette, and a depth tie there can change the winner.
        for p in [
            [-100.0, -100.0, 0.0],
            [100.0, -100.0, 0.0],
            [100.0, 100.0, 0.0],
            [-100.0, 100.0, 0.0],
        ] {
            positions.push(p);
            normals.push([0.0, 0.0, 1.0]);
            colors.push(Color::WHITE);
        }
        let mesh = MeshResource::new(
            GROUP_MESH_ID,
            positions,
            colors,
            Some(normals),
            None,
            vec![0, 1, 2, 0, 2, 3],
        )
        .map_err(|e| e.to_string())?;
        r.insert_mesh(mesh).map_err(|e| e.to_string())?;

        let (instance_cols, instance_rows) = grid_cells(a.group_instances);
        let (line_cols, line_rows) = grid_cells(a.group_lines);
        let anchor = Anchor::Ball { offset: [0.0; 3] };
        for group in 0..groups {
            let instance_start = a.group_instances * group / groups;
            let instance_end = a.group_instances * (group + 1) / groups;
            let line_start = a.group_lines * group / groups;
            let line_end = a.group_lines * (group + 1) / groups;
            let mut items =
                Vec::with_capacity((instance_end - instance_start) + (line_end - line_start));
            for index in instance_start..instance_end {
                let (x, y) =
                    grid_position(index, instance_cols, instance_rows, GROUP_INSTANCE_SPACING);
                items.push(DebugItem::Instance(MeshInstanceItem {
                    mesh: GROUP_MESH_ID.into(),
                    position: [x, y, 0.0],
                    rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    scale: [1.0; 3],
                    tint: Color::rgb(0.9, 0.6, 0.25),
                    texture: None,
                    depth: DepthMode::Test,
                }));
            }
            for index in line_start..line_end {
                let (x, y) = grid_position(index, line_cols, line_rows, GROUP_LINE_SPACING);
                items.push(DebugItem::Line(LineItem {
                    start: [x - GROUP_LINE_HALF, y, GROUP_LINE_Z],
                    end: [x + GROUP_LINE_HALF, y, GROUP_LINE_Z],
                    color: Color::CYAN,
                    width: Width::World(8.0),
                    depth: DepthMode::Test,
                    // Explicit anchors keep these segments in the per-frame pass.
                    start_anchor: Some(anchor.clone()),
                    end_anchor: Some(anchor.clone()),
                }));
            }

            r.replace_group(
                &format!("many-group-{group:04}"),
                DrawList { items },
                GroupOptions {
                    anchor: anchor.clone(),
                    ..Default::default()
                },
            )
            .map_err(|e| e.to_string())?;
        }
        Ok(GroupScene {
            scene: r.snapshot(),
            _renderer: r,
            groups,
            expected_instances: a.group_instances as u64,
            expected_segments: a.group_lines as u64,
        })
    }

    fn grid_cells(total: usize) -> (usize, usize) {
        let cols = ((total as f64).sqrt().ceil() as usize).max(1);
        (cols, total.div_ceil(cols))
    }

    fn grid_position(index: usize, cols: usize, rows: usize, spacing: f32) -> (f32, f32) {
        let col = index % cols;
        let row = index / cols;
        let x = (col as f32 - (cols.saturating_sub(1)) as f32 * 0.5) * spacing;
        let y = (row as f32 - (rows.saturating_sub(1)) as f32 * 0.5) * spacing;
        (x, y)
    }

    fn group_pose(index: usize) -> Pose {
        let aspect = W as f32 / H as f32;
        let a = 0.011 * index as f32;
        let ball_pos = Vec3A::new(
            2400.0 * (0.7 * a).cos(),
            2400.0 * (0.7 * a).sin(),
            900.0 + 350.0 * (0.9 * a).sin(),
        );
        let ball_rot =
            Mat3A::from_rotation_z(0.55 * a) * Mat3A::from_rotation_x(0.12 * (0.8 * a).sin());
        let eye = Vec3::from(ball_pos)
            + Vec3::new(
                15_000.0 * a.cos(),
                15_000.0 * a.sin(),
                5_500.0 + 900.0 * (0.6 * a).sin(),
            );
        let target = Vec3::from(ball_pos) + Vec3::new(0.0, 0.0, 200.0);
        let (view, proj) = view_proj(eye, target, 80.0, aspect);
        Pose {
            view,
            proj,
            ball_pos,
            ball_rot,
        }
    }

    fn apply_group_pose(state: &mut rocketsim::ArenaState, pose: &Pose) {
        state.ball.phys.pos = pose.ball_pos;
        state.ball.phys.rot_mat = pose.ball_rot;
    }

    fn clear_group_frame(gl: &glow::Context) {
        unsafe {
            gl.viewport(0, 0, W as i32, H as i32);
            gl.clear_color(0.025, 0.035, 0.055, 1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
        }
    }

    fn elapsed_ms(started: std::time::Instant) -> f64 {
        started.elapsed().as_secs_f64() * 1000.0
    }

    fn measure_group_variant(
        gl: &glow::Context,
        gpu: &mut DebugGl,
        scene: &GroupScene,
        state: &mut rocketsim::ArenaState,
        a: &Args,
    ) -> Result<VariantStats, String> {
        let query = unsafe {
            gl.create_query()
                .map_err(|e| format!("create GPU timer query: {e}"))?
        };
        let mut out = VariantStats {
            groups: scene.groups,

            ..Default::default()
        };
        let mut previous_uploads = 0_u64;
        let mut warm_mesh_uploads = 0_u64;
        let mut warm_line_uploads = 0_u64;
        let total = a.warmup + a.frames;
        for frame in 0..total {
            let pose = group_pose(frame);
            apply_group_pose(state, &pose);
            clear_group_frame(gl);
            let wall_started = std::time::Instant::now();
            let sync_started = std::time::Instant::now();
            gpu.sync(gl, &scene.scene);
            let sync_ms = elapsed_ms(sync_started);
            let prepare_started = std::time::Instant::now();
            gpu.begin_frame(
                gl,
                &scene.scene,
                Some(state),
                &pose.view,
                &pose.proj,
                [W as f32, H as f32],
            );
            let prepare_ms = elapsed_ms(prepare_started);
            unsafe {
                gl.begin_query(glow::TIME_ELAPSED, query);
            }
            let draw_started = std::time::Instant::now();
            gpu.draw_opaque(gl);
            gpu.draw_transparent(gl);
            gpu.draw_overlay(gl);
            gpu.end_frame(gl);
            let draw_ms = elapsed_ms(draw_started);
            unsafe {
                gl.end_query(glow::TIME_ELAPSED);
                gl.finish();
            }
            let wall_ms = elapsed_ms(wall_started);
            let err = unsafe { gl.get_error() };
            ensure(
                err == glow::NO_ERROR,
                &format!("OpenGL error 0x{err:04x} on many-groups frame {frame}"),
            )?;
            let s = gpu.stats();
            if frame + 1 == a.warmup {
                warm_mesh_uploads = s.mesh_uploads;
                warm_line_uploads = s.line_uploads;
                previous_uploads = s.upload_bytes;
            }
            if frame >= a.warmup {
                let available =
                    unsafe { gl.get_query_parameter_u32(query, glow::QUERY_RESULT_AVAILABLE) };
                ensure(
                    available != 0,
                    "GPU timer result is not available after finish",
                )?;
                let ns = unsafe { gl.get_query_parameter_u32(query, glow::QUERY_RESULT) } as f64;
                out.gpu_ms.push(ns / 1_000_000.0);
                out.gpu_samples += 1;
                let delta = s.upload_bytes.saturating_sub(previous_uploads);
                out.upload_bytes.push(delta);
                previous_uploads = s.upload_bytes;
                out.sync_ms.push(sync_ms);
                out.prepare_ms.push(prepare_ms);
                out.draw_ms.push(draw_ms);
                out.wall_ms.push(wall_ms);
                out.draw_calls = s.draw_calls;
                out.instances = s.instances;
                out.segments = s.segments;
                out.points = s.points;

                ensure(
                    s.instances == scene.expected_instances,
                    &format!(
                        "instances {} do not match expected {} on frame {frame}",
                        s.instances, scene.expected_instances
                    ),
                )?;
                ensure(
                    s.segments == scene.expected_segments,
                    &format!(
                        "segments {} do not match expected {} on frame {frame}",
                        s.segments, scene.expected_segments
                    ),
                )?;
            }
        }
        unsafe {
            gl.delete_query(query);
        }
        ensure(
            out.gpu_samples == a.frames as u64,
            &format!(
                "GPU sample count {} does not match measured frames {}",
                out.gpu_samples, a.frames
            ),
        )?;
        let s = gpu.stats();
        out.mesh_uploads_after_warmup = s.mesh_uploads - warm_mesh_uploads;
        out.line_uploads_after_warmup = s.line_uploads - warm_line_uploads;
        Ok(out)
    }

    /// Count pixel and channel differences. `frame` labels the first mismatch.
    fn diff_rgba(left: &[u8], right: &[u8], frame: usize) -> VerifyStats {
        let mut out = VerifyStats::default();
        for (pixel, (left, right)) in left
            .as_chunks::<4>()
            .0
            .iter()
            .zip(right.as_chunks::<4>().0.iter())
            .enumerate()
        {
            let mut pixel_differs = false;
            for (channel, (a, b)) in left.iter().zip(right.iter()).enumerate() {
                if a != b {
                    out.mismatched_channels += 1;
                    out.max_channel_delta = out.max_channel_delta.max(a.abs_diff(*b));
                    pixel_differs = true;
                    if out.first_mismatch.is_none() {
                        out.first_mismatch =
                            Some((frame, pixel % W as usize, pixel / W as usize, channel));
                    }
                }
            }
            if pixel_differs {
                out.mismatched_pixels += 1;
            }
        }
        out.pixels = u64::from(W) * u64::from(H);
        out
    }

    fn verify_group_variants(
        gl: &glow::Context,
        few_gl: &mut DebugGl,
        few: &GroupScene,
        many_gl: &mut DebugGl,
        many: &GroupScene,
        state: &mut rocketsim::ArenaState,
        a: &Args,
    ) -> Result<VerifyStats, String> {
        let mut out = VerifyStats::default();
        if a.verify_stride == 0 {
            return Ok(out);
        }
        let mut indices: Vec<usize> = (0..a.frames).step_by(a.verify_stride).collect();
        if indices.last().copied() != Some(a.frames - 1) {
            indices.push(a.frames - 1);
        }
        let dir = a.group_dir.as_deref();
        for &index in &indices {
            let pose = group_pose(a.warmup + index);
            apply_group_pose(state, &pose);
            clear_group_frame(gl);
            few_gl.draw(
                gl,
                &few.scene,
                Some(state),
                &pose.view,
                &pose.proj,
                [W as f32, H as f32],
            );
            let few_rgba = read_rgba(gl, "many-groups few")?;
            clear_group_frame(gl);
            many_gl.draw(
                gl,
                &many.scene,
                Some(state),
                &pose.view,
                &pose.proj,
                [W as f32, H as f32],
            );
            let many_rgba = read_rgba(gl, "many-groups many")?;

            let frame_diff = diff_rgba(&few_rgba, &many_rgba, index);
            out.mismatched_pixels += frame_diff.mismatched_pixels;
            out.mismatched_channels += frame_diff.mismatched_channels;
            out.max_channel_delta = out.max_channel_delta.max(frame_diff.max_channel_delta);
            if out.first_mismatch.is_none() {
                out.first_mismatch = frame_diff.first_mismatch;
            }
            out.poses += 1;
            out.pixels += frame_diff.pixels;
            if out.mismatched_pixels > 0 {
                if let Some(dir) = dir {
                    save_rgba_png(&dir.join("few-mismatch.png"), &few_rgba)?;
                    save_rgba_png(&dir.join("many-mismatch.png"), &many_rgba)?;
                }
                let (frame, x, y, channel) =
                    out.first_mismatch.expect("mismatch has a first pixel");
                let offset = (y * W as usize + x) * 4 + channel;
                return Err(format!(
                    "few and many output differ at measured frame {index}: {} pixels, {} channels, max delta {}; first at frame {frame}, pixel ({x}, {y}), channel {channel}, few {} many {}",
                    out.mismatched_pixels,
                    out.mismatched_channels,
                    out.max_channel_delta,
                    few_rgba[offset],
                    many_rgba[offset]
                ));
            }
            if let Some(dir) = dir {
                if out.poses == 1 {
                    save_rgba_png(&dir.join("few-first.png"), &few_rgba)?;
                    save_rgba_png(&dir.join("many-first.png"), &many_rgba)?;
                }
                if index == a.frames - 1 {
                    save_rgba_png(&dir.join("few-last.png"), &few_rgba)?;
                    save_rgba_png(&dir.join("many-last.png"), &many_rgba)?;
                }
            }
        }
        Ok(out)
    }

    fn verification_result(verify: &VerifyStats) -> &'static str {
        if verify.poses == 0 {
            "skipped"
        } else if verify.mismatched_pixels == 0 {
            "identical"
        } else {
            "different"
        }
    }

    fn print_group_variant(label: &str, s: &VariantStats, a: &Args) {
        println!(
            "many-groups variant={label} groups={} frames={} warmup={} instances={} segments={} points={} draw_calls={} gpu_samples={} cpu_sync_ms_mean={:.4} cpu_prepare_ms_mean={:.4} cpu_draw_ms_mean={:.4} wall_ms_mean={:.4} gpu_ms_mean={:.4} upload_bytes_per_frame_mean={:.1} upload_bytes_after_warmup={} mesh_uploads_after_warmup={} line_uploads_after_warmup={}",
            s.groups,
            a.frames,
            a.warmup,
            s.instances,
            s.segments,
            s.points,
            s.draw_calls,
            s.gpu_samples,
            mean(&s.sync_ms),
            mean(&s.prepare_ms),
            mean(&s.draw_ms),
            mean(&s.wall_ms),
            mean(&s.gpu_ms),
            mean_u64(&s.upload_bytes),
            s.upload_bytes.iter().sum::<u64>(),
            s.mesh_uploads_after_warmup,
            s.line_uploads_after_warmup
        );
    }

    fn mean_u64(v: &[u64]) -> f64 {
        v.iter().map(|value| *value as f64).sum::<f64>() / v.len() as f64
    }

    fn write_group_report(
        a: &Args,
        vendor: &str,
        version: &str,
        few: &VariantStats,
        many: &VariantStats,
        verify: &VerifyStats,
    ) -> Result<(), String> {
        use rocketsim_vis::debug::{
            MAX_DEBUG_BYTES, MAX_GROUPS, MAX_ITEMS_PER_GROUP, MAX_TOTAL_ITEMS,
        };
        let verification_result = verification_result(verify);
        let first_mismatch = match verify.first_mismatch {
            Some((frame, x, y, channel)) => {
                format!("{{\"frame\":{frame},\"x\":{x},\"y\":{y},\"channel\":{channel}}}")
            }
            None => "null".to_string(),
        };
        let variant = |s: &VariantStats| {
            format!(
                "{{\"groups\":{},\"draw_calls\":{},\"instances\":{},\"segments\":{},\"points\":{},\"gpu_samples\":{},\"cpu_sync_ms_mean\":{:.6},\"cpu_prepare_ms_mean\":{:.6},\"cpu_draw_ms_mean\":{:.6},\"wall_ms_mean\":{:.6},\"gpu_ms_mean\":{:.6},\"upload_bytes_per_frame_mean\":{:.3},\"upload_bytes_after_warmup\":{},\"mesh_uploads_after_warmup\":{},\"line_uploads_after_warmup\":{}}}",
                s.groups,
                s.draw_calls,
                s.instances,
                s.segments,
                s.points,
                s.gpu_samples,
                mean(&s.sync_ms),
                mean(&s.prepare_ms),
                mean(&s.draw_ms),
                mean(&s.wall_ms),
                mean(&s.gpu_ms),
                mean_u64(&s.upload_bytes),
                s.upload_bytes.iter().sum::<u64>(),
                s.mesh_uploads_after_warmup,
                s.line_uploads_after_warmup
            )
        };
        let data = format!(
            "{{\"renderer\":\"{}\",\"version\":\"{}\",\"scope\":\"surfaceless EGL 1280x720, fixed frame poses, opaque mesh instances and explicitly anchored lines\",\"workload\":{{\"groups_few\":{},\"groups_many\":{},\"instances\":{},\"segments\":{},\"frames\":{},\"warmup\":{},\"verify_stride\":{}}},\"few\":{},\"many\":{},\"verification\":{{\"result\":\"{}\",\"poses\":{},\"pixels\":{},\"mismatched_pixels\":{},\"mismatched_channels\":{},\"first_mismatch\":{}}},\"limits\":{{\"max_groups\":{},\"max_total_items\":{},\"max_items_per_group\":{},\"max_debug_bytes\":{}}},\"artifacts\":{}}}",
            escape(vendor),
            escape(version),
            a.groups_few,
            a.groups_many,
            a.group_instances,
            a.group_lines,
            a.frames,
            a.warmup,
            a.verify_stride,
            variant(few),
            variant(many),
            verification_result,
            verify.poses,
            verify.pixels,
            verify.mismatched_pixels,
            verify.mismatched_channels,
            first_mismatch,
            MAX_GROUPS,
            MAX_TOTAL_ITEMS,
            MAX_ITEMS_PER_GROUP,
            MAX_DEBUG_BYTES,
            json_path(a.group_dir.as_deref())
        );
        if let Some(dir) = &a.group_dir {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
            std::fs::write(dir.join("many-groups.json"), &data).map_err(|e| e.to_string())?;
        }
        if let Some(path) = &a.json {
            std::fs::write(path, &data).map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    fn check_opaque_occlusion(gl: &glow::Context, output: Option<&Path>) -> Result<(), String> {
        use rocketsim_vis::debug::{Anchor, Lifetime};
        let mesh = MeshResource::new(
            "ordering-quad",
            vec![
                [-100.0, 0.0, 200.0],
                [100.0, 0.0, 200.0],
                [100.0, 0.0, 400.0],
                [-100.0, 0.0, 400.0],
            ],
            vec![Color::WHITE; 4],
            Some(vec![[0.0, -1.0, 0.0]; 4]),
            None,
            vec![0, 2, 1, 0, 3, 2],
        )
        .map_err(|e| e.to_string())?;
        let renderer = DebugRenderer::new_detached();
        renderer.insert_mesh(mesh).map_err(|e| e.to_string())?;
        let instance = |position, tint| {
            DebugItem::Instance(MeshInstanceItem {
                mesh: "ordering-quad".into(),
                position,
                rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                scale: [1.0; 3],
                tint,
                texture: None,
                depth: DepthMode::Test,
            })
        };
        let eye = Vec3::new(0.0, -1000.0, 300.0);
        let forward = Vec3::Y;
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let view = Mat4::from_cols(
            glam::Vec4::new(right.x, up.x, -forward.x, 0.0),
            glam::Vec4::new(right.y, up.y, -forward.y, 0.0),
            glam::Vec4::new(right.z, up.z, -forward.z, 0.0),
            glam::Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
        );
        let f = 1.0 / (60_f32.to_radians() * 0.5).tan();
        let near = 1.0;
        let far = 5000.0;
        let proj = Mat4::from_cols(
            glam::Vec4::new(f / (W as f32 / H as f32), 0.0, 0.0, 0.0),
            glam::Vec4::new(0.0, f, 0.0, 0.0),
            glam::Vec4::new(0.0, 0.0, far / (near - far), -1.0),
            glam::Vec4::new(0.0, 0.0, near * far / (near - far), 0.0),
        );
        let opaque = instance([0.0, 0.0, 0.0], Color::rgb(1.0, 0.0, 0.0));
        let transparent = instance([0.0, 100.0, 0.0], Color::rgba(0.0, 0.0, 1.0, 0.5));
        let render = |items: Vec<DebugItem>| -> Result<(Vec<u8>, [u8; 4]), String> {
            renderer
                .replace_group(
                    "ordering",
                    DrawList { items },
                    GroupOptions {
                        anchor: Anchor::World,
                        lifetime: Lifetime::Persistent,
                        ..Default::default()
                    },
                )
                .map_err(|e| e.to_string())?;
            let scene = renderer.snapshot();
            let mut gpu = DebugGl::new(gl);
            gpu.sync(gl, &scene);
            unsafe {
                gl.viewport(0, 0, W as i32, H as i32);
                gl.depth_mask(true);
                gl.clear_color(0.025, 0.035, 0.055, 1.0);
                gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            }
            gpu.draw(gl, &scene, None, &view, &proj, [W as f32, H as f32]);
            unsafe {
                gl.finish();
            }
            let mut rgba = vec![0_u8; (W * H * 4) as usize];
            unsafe {
                gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
                gl.read_pixels(
                    0,
                    0,
                    W as i32,
                    H as i32,
                    glow::RGBA,
                    glow::UNSIGNED_BYTE,
                    glow::PixelPackData::Slice(Some(&mut rgba)),
                );
            }
            let err = unsafe { gl.get_error() };
            ensure(
                err == glow::NO_ERROR,
                &format!("OpenGL error 0x{err:04x} in opaque occlusion fixture"),
            )?;
            ensure(
                rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 255),
                "opaque occlusion readback contains non-opaque alpha",
            )?;
            let offset = ((H as usize / 2) * W as usize + W as usize / 2) * 4;
            let center = rgba[offset..offset + 4].try_into().unwrap();
            gpu.destroy(gl);
            Ok((rgba, center))
        };
        let (_, expected) = render(vec![opaque.clone()])?;
        for (name, items) in [
            ("opaque-first", vec![opaque.clone(), transparent.clone()]),
            ("transparent-first", vec![transparent, opaque.clone()]),
        ] {
            let (rgba, actual) = render(items)?;
            ensure(
                actual == expected,
                &format!(
                    "{name}: center pixel {actual:?} differs from opaque-only reference {expected:?}"
                ),
            )?;
            println!("PASS {name}: center RGBA {actual:?} matches opaque-only reference");
            if name == "transparent-first"
                && let Some(path) = output
            {
                save_rgba_png(path, &rgba)?;
            }
        }
        check_line_depth(gl, &renderer, &opaque, expected)?;
        check_ribbon_rendering(gl, &renderer, &opaque, expected)?;
        check_arena_grid(gl, output)?;
        check_arena_cutaway(gl)?;
        check_capsule_coverage(gl, output)?;
        check_transparent_ordering(gl, output)?;
        check_builtin_assets(gl)?;
        check_debug_visibility(gl)?;
        Ok(())
    }
    fn check_line_depth(
        gl: &glow::Context,
        renderer: &DebugRenderer,
        opaque: &DebugItem,
        reference: [u8; 4],
    ) -> Result<(), String> {
        use rocketsim_vis::debug::{Anchor, Lifetime};
        let eye = Vec3::new(0.0, -1000.0, 300.0);
        let forward = Vec3::Y;
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let view = Mat4::from_cols(
            glam::Vec4::new(right.x, up.x, -forward.x, 0.0),
            glam::Vec4::new(right.y, up.y, -forward.y, 0.0),
            glam::Vec4::new(right.z, up.z, -forward.z, 0.0),
            glam::Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
        );
        let f = 1.0 / (60_f32.to_radians() * 0.5).tan();
        let (near, far) = (1.0, 5000.0);
        let proj = Mat4::from_cols(
            glam::Vec4::new(f / (W as f32 / H as f32), 0.0, 0.0, 0.0),
            glam::Vec4::new(0.0, f, 0.0, 0.0),
            glam::Vec4::new(0.0, 0.0, far / (near - far), -1.0),
            glam::Vec4::new(0.0, 0.0, near * far / (near - far), 0.0),
        );
        let mut gpu = DebugGl::new(gl);
        for (mode, name) in [(DepthMode::Test, "Test"), (DepthMode::Always, "Always")] {
            for line_first in [false, true] {
                let line = DebugItem::Polyline(PolylineItem {
                    points: vec![[-100.0, 100.0, 300.0], [100.0, 100.0, 300.0]],
                    color: Color::rgb(0.0, 1.0, 0.0),
                    width: Width::Pixels(16.0),
                    depth: mode,
                    closed: false,
                });
                let items = if line_first {
                    vec![line, opaque.clone()]
                } else {
                    vec![opaque.clone(), line]
                };
                renderer
                    .replace_group(
                        "ordering",
                        DrawList { items },
                        GroupOptions {
                            anchor: Anchor::World,
                            lifetime: Lifetime::Persistent,
                            ..Default::default()
                        },
                    )
                    .map_err(|e| e.to_string())?;
                let scene = renderer.snapshot();
                gpu.sync(gl, &scene);
                unsafe {
                    gl.viewport(0, 0, W as i32, H as i32);
                    gl.depth_mask(true);
                    gl.clear_color(0.025, 0.035, 0.055, 1.0);
                    gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
                }
                gpu.draw(gl, &scene, None, &view, &proj, [W as f32, H as f32]);
                unsafe {
                    gl.finish();
                }
                let mut rgba = vec![0_u8; (W * H * 4) as usize];
                unsafe {
                    gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
                    gl.read_pixels(
                        0,
                        0,
                        W as i32,
                        H as i32,
                        glow::RGBA,
                        glow::UNSIGNED_BYTE,
                        glow::PixelPackData::Slice(Some(&mut rgba)),
                    );
                }
                let err = unsafe { gl.get_error() };
                ensure(
                    err == glow::NO_ERROR,
                    &format!("OpenGL error 0x{err:04x} in line depth fixture"),
                )?;
                ensure(
                    rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 255),
                    "line depth readback contains non-opaque alpha",
                )?;
                let offset = ((H as usize / 2) * W as usize + W as usize / 2) * 4;
                let center: [u8; 4] = rgba[offset..offset + 4].try_into().unwrap();
                if mode == DepthMode::Test {
                    ensure(
                        center == reference,
                        &format!(
                            "DepthMode::Test line should be hidden: center {center:?}, opaque-only reference {reference:?}"
                        ),
                    )?;
                } else {
                    ensure(
                        center[1] > 128 && center[0] < 32,
                        &format!("DepthMode::Always line should be visible: center {center:?}"),
                    )?;
                }
                println!("PASS line-depth-{name}-line_first={line_first}: center RGBA {center:?}");
            }
        }
        gpu.destroy(gl);
        Ok(())
    }

    fn render_ribbon_frame(
        gl: &glow::Context,
        lines: &LinesGl,
        debug: Option<(&mut DebugGl, &DebugScene)>,
        view: &Mat4,
        proj: &Mat4,
    ) -> Result<Vec<u8>, String> {
        unsafe {
            gl.viewport(0, 0, W as i32, H as i32);
            gl.depth_mask(true);
            gl.clear_color(0.025, 0.035, 0.055, 1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
        }
        if let Some((debug, scene)) = debug {
            debug.draw(gl, scene, None, view, proj, [W as f32, H as f32]);
        }
        lines.draw(gl, view, proj);
        read_rgba(gl, "effect lines")
    }

    fn check_ribbon_rendering(
        gl: &glow::Context,
        renderer: &DebugRenderer,
        opaque: &DebugItem,
        opaque_reference: [u8; 4],
    ) -> Result<(), String> {
        let eye = Vec3::new(0.0, -1000.0, 300.0);
        let (view, proj) = view_proj(eye, Vec3::new(0.0, 0.0, 300.0), 90.0, W as f32 / H as f32);
        let xy = |point: Vec3| {
            let clip = proj * view * point.extend(1.0);
            let ndc = clip.truncate() / clip.w;
            (
                (((ndc.x * 0.5 + 0.5) * W as f32).floor() as i32).clamp(0, W as i32 - 1) as usize,
                (((ndc.y * 0.5 + 0.5) * H as f32).floor() as i32).clamp(0, H as i32 - 1) as usize,
            )
        };
        let pixel = |rgba: &[u8], point: Vec3| {
            let (x, y) = xy(point);
            rgba.as_chunks::<4>().0[y * W as usize + x]
        };
        let upload = |lines: &mut LinesGl, segments: &[Segment]| {
            lines.upload(
                gl,
                segments,
                Vec3A::from(eye),
                &view,
                proj.y_axis.y,
                H as f32,
            );
        };
        let color = LineColor::new(1.0, 1.0, 1.0, 0.5);
        let width = 60.0;
        let segment = |a: Vec3, b: Vec3| Segment {
            a: Vec3A::from(a),
            b: Vec3A::from(b),
            color_a: color,
            color_b: color,
            width_a: width,
            width_b: width,
            ribbon: true,
        };
        let segments = |points: &[Vec3]| {
            points
                .windows(2)
                .map(|pair| segment(pair[0], pair[1]))
                .collect::<Vec<_>>()
        };
        let straight_points = (0..=6)
            .map(|index| Vec3::new(-300.0 + index as f32 * 100.0, 100.0, 300.0))
            .collect::<Vec<_>>();
        let bent_points = [
            Vec3::new(-300.0, 100.0, 300.0),
            Vec3::new(-100.0, 100.0, 300.0),
            Vec3::new(100.0, 100.0, 380.0),
            Vec3::new(300.0, 100.0, 380.0),
        ];

        let mut lines = LinesGl::new(gl);
        let mut straight_reference = [0_u8; 4];
        for (name, points) in [
            ("straight", straight_points.as_slice()),
            ("bent", bent_points.as_slice()),
        ] {
            let ribbon = segments(points);
            upload(&mut lines, &ribbon);
            let rgba = render_ribbon_frame(gl, &lines, None, &view, &proj)?;
            let bg = [rgba[0], rgba[1], rgba[2]];
            let reference = pixel(&rgba, points[0].lerp(points[1], 0.5));
            ensure(
                reference[0..3] != bg,
                &format!("{name} ribbon did not render"),
            )?;
            if name == "straight" {
                straight_reference = reference;
            }
            let joins = points.len() - 2;
            for &point in &points[1..points.len() - 1] {
                let (x, y) = xy(point);
                for dy in -2_i32..=2 {
                    for dx in -2_i32..=2 {
                        let px = (x as i32 + dx).clamp(0, W as i32 - 1) as usize;
                        let py = (y as i32 + dy).clamp(0, H as i32 - 1) as usize;
                        let actual = rgba.as_chunks::<4>().0[py * W as usize + px];
                        ensure(
                            actual[3] == reference[3]
                                && actual[0..3]
                                    .iter()
                                    .zip(&reference[0..3])
                                    .all(|(a, b)| a.abs_diff(*b) <= 2),
                            &format!(
                                "{name} join at {point:?} has a seam at pixel ({px},{py}): {actual:?}, interior {reference:?}"
                            ),
                        )?;
                    }
                }
            }
            println!("PASS ribbon-{name}: {joins} joins match interior pixel {reference:?}");
        }

        let capped = Segment::flat(
            Vec3A::new(-100.0, 100.0, 300.0),
            Vec3A::new(100.0, 100.0, 300.0),
            color,
            width,
        );
        upload(&mut lines, &[capped]);
        let capped_rgba = render_ribbon_frame(gl, &lines, None, &view, &proj)?;
        let capped_bg = [capped_rgba[0], capped_rgba[1], capped_rgba[2]];
        let cap_inside = pixel(&capped_rgba, Vec3::new(115.0, 100.0, 315.0));
        let cap_outside = pixel(&capped_rgba, Vec3::new(128.0, 100.0, 328.0));
        ensure(
            cap_inside[0..3] != capped_bg,
            "round cap point did not render",
        )?;
        ensure(
            cap_outside[0..3] == capped_bg,
            "round cap discard did not trim the padded quad",
        )?;
        println!("PASS line-round-cap: inside {cap_inside:?}, outside {cap_outside:?}");

        renderer
            .replace_group(
                "ordering",
                DrawList {
                    items: vec![opaque.clone()],
                },
                GroupOptions::default(),
            )
            .map_err(|error| error.to_string())?;
        let scene = renderer.snapshot();
        let mut debug = DebugGl::new(gl);
        debug.sync(gl, &scene);
        upload(&mut lines, &segments(&straight_points));
        let occluded = render_ribbon_frame(gl, &lines, Some((&mut debug, &scene)), &view, &proj)?;
        let center_with_ribbon = pixel(&occluded, Vec3::new(0.0, 100.0, 300.0));
        ensure(
            center_with_ribbon[3] == opaque_reference[3]
                && center_with_ribbon[0..3]
                    .iter()
                    .zip(&opaque_reference[0..3])
                    .all(|(a, b)| a.abs_diff(*b) <= 2),
            &format!(
                "translucent ribbon changed the opaque occluder: {center_with_ribbon:?} vs {opaque_reference:?}"
            ),
        )?;
        let exposed = pixel(&occluded, Vec3::new(-250.0, 100.0, 300.0));
        ensure(
            exposed == straight_reference,
            &format!(
                "exposed ribbon pixel {exposed:?} differs from ribbon-only reference {straight_reference:?}"
            ),
        )?;
        println!("PASS ribbon-depth: occluded center {center_with_ribbon:?}, exposed {exposed:?}");

        debug.destroy(gl);
        lines.destroy(gl);
        Ok(())
    }

    fn check_transparent_ordering(gl: &glow::Context, output: Option<&Path>) -> Result<(), String> {
        use rocketsim_vis::debug::{Anchor, Lifetime};
        let renderer = DebugRenderer::new_detached();
        let verts = vec![
            [-100.0, 0.0, 200.0],
            [100.0, 0.0, 200.0],
            [100.0, 0.0, 400.0],
            [-100.0, 0.0, 400.0],
        ];
        for id in ["order-a", "order-b"] {
            renderer
                .insert_mesh(
                    MeshResource::new(
                        id,
                        verts.clone(),
                        vec![Color::WHITE; 4],
                        Some(vec![[0.0, -1.0, 0.0]; 4]),
                        None,
                        vec![0, 2, 1, 0, 3, 2],
                    )
                    .map_err(|e| e.to_string())?,
                )
                .map_err(|e| e.to_string())?;
        }
        let make = |mesh: &str, y: f32, tint: Color| {
            DebugItem::Instance(MeshInstanceItem {
                mesh: mesh.into(),
                position: [0.0, y, 0.0],
                rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                scale: [1.0; 3],
                tint,
                texture: None,
                depth: DepthMode::Test,
            })
        };
        let items = [
            make("order-a", 200.0, Color::rgba(1.0, 0.0, 0.0, 0.5)),
            make("order-b", 100.0, Color::rgba(0.0, 1.0, 0.0, 0.5)),
            make("order-a", 0.0, Color::rgba(0.0, 0.0, 1.0, 0.5)),
        ];
        let permutations = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let mut gpu = DebugGl::new(gl);
        let projection = |aspect| {
            let f = 1.0 / (60_f32.to_radians() * 0.5).tan();
            let (near, far) = (1.0, 5000.0);
            Mat4::from_cols(
                glam::Vec4::new(f / aspect, 0.0, 0.0, 0.0),
                glam::Vec4::new(0.0, f, 0.0, 0.0),
                glam::Vec4::new(0.0, 0.0, far / (near - far), -1.0),
                glam::Vec4::new(0.0, 0.0, near * far / (near - far), 0.0),
            )
        };
        let render = |items: Vec<DebugItem>,
                      camera_y: f32,
                      gpu: &mut DebugGl,
                      clear: bool|
         -> Result<(Vec<u8>, [u8; 4]), String> {
            renderer
                .replace_group(
                    "order-scene",
                    DrawList { items },
                    GroupOptions {
                        anchor: Anchor::World,
                        lifetime: Lifetime::Persistent,
                        ..Default::default()
                    },
                )
                .map_err(|e| e.to_string())?;
            let scene = renderer.snapshot();
            let eye = Vec3::new(0.0, camera_y, 300.0);
            let forward = Vec3::new(0.0, -camera_y.signum(), 0.0);
            let right = forward.cross(Vec3::Z).normalize();
            let up = right.cross(forward);
            let view = Mat4::from_cols(
                glam::Vec4::new(right.x, up.x, -forward.x, 0.0),
                glam::Vec4::new(right.y, up.y, -forward.y, 0.0),
                glam::Vec4::new(right.z, up.z, -forward.z, 0.0),
                glam::Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
            );
            gpu.sync(gl, &scene);
            unsafe {
                gl.viewport(0, 0, W as i32, H as i32);
                if clear {
                    gl.depth_mask(true);
                    gl.clear_color(0.025, 0.035, 0.055, 1.0);
                    gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
                }
            }
            gpu.draw(
                gl,
                &scene,
                None,
                &view,
                &projection(W as f32 / H as f32),
                [W as f32, H as f32],
            );
            unsafe {
                gl.finish();
            }
            let mut rgba = vec![0_u8; (W * H * 4) as usize];
            unsafe {
                gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
                gl.read_pixels(
                    0,
                    0,
                    W as i32,
                    H as i32,
                    glow::RGBA,
                    glow::UNSIGNED_BYTE,
                    glow::PixelPackData::Slice(Some(&mut rgba)),
                );
            }
            let err = unsafe { gl.get_error() };
            ensure(
                err == glow::NO_ERROR,
                &format!("OpenGL error 0x{err:04x} in transparent ordering fixture"),
            )?;
            ensure(
                rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 255),
                "transparent ordering readback contains non-opaque alpha",
            )?;
            let offset = ((H as usize / 2) * W as usize + W as usize / 2) * 4;
            Ok((rgba.clone(), rgba[offset..offset + 4].try_into().unwrap()))
        };
        for camera_y in [-1000.0, 1000.0] {
            let order = if camera_y < 0.0 { [0, 1, 2] } else { [2, 1, 0] };
            let mut reference = Vec::new();
            for idx in order {
                let (_, pixel) = render(
                    vec![items[idx].clone()],
                    camera_y,
                    &mut gpu,
                    reference.is_empty(),
                )?;
                reference.push(pixel);
            }
            let expected = reference[2];
            for (n, permutation) in permutations.iter().enumerate() {
                let list = permutation.iter().map(|&i| items[i].clone()).collect();
                let (rgba, actual) = render(list, camera_y, &mut gpu, true)?;
                ensure(
                    actual == expected,
                    &format!(
                        "transparent permutation {n} from camera y={camera_y}: center {actual:?}, expected far-to-near {expected:?}"
                    ),
                )?;
                if n == permutations.len() - 1
                    && let Some(path) = output
                {
                    save_rgba_png(path, &rgba)?;
                }
            }
            println!(
                "PASS transparent-order camera_y={camera_y}: 6 permutations match far-to-near reference {expected:?}"
            );
        }
        gpu.destroy(gl);
        Ok(())
    }
    fn check_builtin_assets(gl: &glow::Context) -> Result<(), String> {
        let make_items = |textured: bool| {
            let mut items = DrawList::new();
            let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            for (mesh, position, texture) in [
                (
                    BuiltinMesh::Ball,
                    [-180.0, 0.0, 300.0],
                    BuiltinTexture::Ball,
                ),
                (
                    BuiltinMesh::CarOctane,
                    [180.0, 0.0, 300.0],
                    BuiltinTexture::CarBlue,
                ),
            ] {
                items.instance(
                    mesh.id(),
                    position,
                    identity,
                    [1.0; 3],
                    Color::WHITE,
                    textured.then(|| texture.id().to_owned()),
                    DepthMode::Test,
                );
            }
            items
        };

        let renderer = DebugRenderer::new_detached();
        renderer
            .replace_group("builtin-assets", make_items(true), GroupOptions::default())
            .map_err(|error| error.to_string())?;
        let scene = renderer.snapshot();
        ensure(
            scene.meshes.is_empty() && scene.textures.is_empty(),
            "built-in assets must not need uploaded resource definitions",
        )?;

        let mut gpu = DebugGl::new(gl);
        gpu.sync(gl, &scene);
        let uploaded = gpu.stats();
        ensure(
            uploaded.mesh_uploads == 2 && uploaded.texture_uploads == 2,
            &format!(
                "expected two lazy mesh and texture uploads, got {} meshes and {} textures",
                uploaded.mesh_uploads, uploaded.texture_uploads
            ),
        )?;

        let eye = Vec3::new(0.0, -1200.0, 300.0);
        let forward = Vec3::Y;
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let view = Mat4::from_cols(
            glam::Vec4::new(right.x, up.x, -forward.x, 0.0),
            glam::Vec4::new(right.y, up.y, -forward.y, 0.0),
            glam::Vec4::new(right.z, up.z, -forward.z, 0.0),
            glam::Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
        );
        let f = 1.0 / (60_f32.to_radians() * 0.5).tan();
        let near = 1.0;
        let far = 5000.0;
        let proj = Mat4::from_cols(
            glam::Vec4::new(f / (W as f32 / H as f32), 0.0, 0.0, 0.0),
            glam::Vec4::new(0.0, f, 0.0, 0.0),
            glam::Vec4::new(0.0, 0.0, far / (near - far), -1.0),
            glam::Vec4::new(0.0, 0.0, near * far / (near - far), 0.0),
        );
        let render = |gpu: &mut DebugGl, scene: &Arc<DebugScene>| -> Result<Vec<u8>, String> {
            unsafe {
                gl.viewport(0, 0, W as i32, H as i32);
                gl.depth_mask(true);
                gl.clear_color(0.025, 0.035, 0.055, 1.0);
                gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            }
            gpu.draw(gl, scene, None, &view, &proj, [W as f32, H as f32]);
            unsafe {
                gl.finish();
            }
            let mut rgba = vec![0_u8; (W * H * 4) as usize];
            unsafe {
                gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
                gl.read_pixels(
                    0,
                    0,
                    W as i32,
                    H as i32,
                    glow::RGBA,
                    glow::UNSIGNED_BYTE,
                    glow::PixelPackData::Slice(Some(&mut rgba)),
                );
            }
            let error = unsafe { gl.get_error() };
            ensure(
                error == glow::NO_ERROR,
                &format!("OpenGL error 0x{error:04x} in built-in asset fixture"),
            )?;
            ensure(
                rgba.as_chunks::<4>().0.iter().all(|pixel| pixel[3] == 255),
                "built-in asset readback contains non-opaque alpha",
            )?;
            Ok(rgba)
        };

        let textured = render(&mut gpu, &scene)?;
        let background = [textured[0], textured[1], textured[2]];
        let mut visible_halves = [0_usize; 2];
        for (index, pixel) in textured.as_chunks::<4>().0.iter().enumerate() {
            if pixel[0..3] != background {
                let half = usize::from(index % W as usize >= W as usize / 2);
                visible_halves[half] += 1;
            }
        }
        ensure(
            visible_halves.iter().all(|&count| count > 100),
            &format!("both built-in models must render visible pixels: {visible_halves:?}"),
        )?;

        gpu.sync(gl, &scene);
        let reused = gpu.stats();
        ensure(
            reused.mesh_uploads == uploaded.mesh_uploads
                && reused.texture_uploads == uploaded.texture_uploads,
            "reusing one scene uploaded built-in assets again",
        )?;
        ensure(
            render(&mut gpu, &scene)? == textured,
            "built-in rendering changed when the same scene cache was reused",
        )?;

        renderer
            .replace_group("builtin-assets", make_items(false), GroupOptions::default())
            .map_err(|error| error.to_string())?;
        let untextured_scene = renderer.snapshot();
        gpu.sync(gl, &untextured_scene);
        let untextured_stats = gpu.stats();
        ensure(
            untextured_stats.mesh_uploads == uploaded.mesh_uploads
                && untextured_stats.texture_uploads == uploaded.texture_uploads,
            "changing only built-in texture references uploaded resources again",
        )?;
        let untextured = render(&mut gpu, &untextured_scene)?;
        let mut texture_differences = [0_usize; 2];
        for (index, (with_texture, without_texture)) in textured
            .as_chunks::<4>()
            .0
            .iter()
            .zip(untextured.as_chunks::<4>().0)
            .enumerate()
        {
            if with_texture[0..3] != without_texture[0..3] {
                let half = usize::from(index % W as usize >= W as usize / 2);
                texture_differences[half] += 1;
            }
        }
        ensure(
            texture_differences.iter().all(|&count| count > 0),
            &format!("both built-in textures must affect visible pixels: {texture_differences:?}"),
        )?;
        println!(
            "PASS builtin-assets meshes={} textures={} visible_pixels={visible_halves:?} texture_pixels={texture_differences:?} cache_reused=true",
            uploaded.mesh_uploads, uploaded.texture_uploads
        );
        gpu.destroy(gl);
        Ok(())
    }

    fn check_debug_visibility(gl: &glow::Context) -> Result<(), String> {
        use rocketsim_vis::debug::{GroupTransform, TextureResource};

        let make_scene = |rgba: [u8; 4]| -> Result<DebugRenderer, String> {
            let scene = DebugRenderer::new_detached();
            scene
                .insert_mesh(
                    MeshResource::new(
                        "panel",
                        vec![
                            [-600.0, 0.0, -500.0],
                            [600.0, 0.0, -500.0],
                            [0.0, 0.0, 650.0],
                        ],
                        vec![Color::WHITE; 3],
                        Some(vec![[0.0, -1.0, 0.0]; 3]),
                        Some(vec![[0.5; 2]; 3]),
                        vec![0, 1, 2],
                    )
                    .map_err(|error| error.to_string())?,
                )
                .map_err(|error| error.to_string())?;
            scene
                .insert_texture(
                    TextureResource::new("tint", 1, 1, rgba.to_vec())
                        .map_err(|error| error.to_string())?,
                )
                .map_err(|error| error.to_string())?;
            let mut drawing = DrawList::new();
            drawing.instance(
                "panel",
                [0.0; 3],
                GroupTransform::identity().rotation,
                [1.0; 3],
                Color::WHITE,
                Some("tint".into()),
                DepthMode::Test,
            );
            scene
                .replace_group("panel", drawing, GroupOptions::default())
                .map_err(|error| error.to_string())?;
            Ok(scene)
        };
        let (view, proj) = view_proj(
            Vec3::new(0.0, -2000.0, 0.0),
            Vec3::ZERO,
            80.0,
            W as f32 / H as f32,
        );
        let mut gpu = DebugGl::new(gl);
        let draw = |gpu: &mut DebugGl,
                    scene: &DebugRenderer,
                    generation,
                    visible|
         -> Result<[u8; 4], String> {
            clear_group_frame(gl);
            gpu.set_generation(gl, generation);
            gpu.set_visible(visible);
            let scene = scene.snapshot();
            gpu.sync(gl, &scene);
            gpu.draw(gl, &scene, None, &view, &proj, [W as f32, H as f32]);
            let rgba = read_rgba(gl, "debug visibility")?;
            Ok(rgba.as_chunks::<4>().0[(H / 2 * W + W / 2) as usize])
        };
        let red = make_scene([255, 0, 0, 255])?;
        let blue = make_scene([0, 0, 255, 255])?;
        let first = draw(&mut gpu, &red, 1, true)?;
        let initial = gpu.stats();
        ensure(
            first[0] > first[1] && first[0] > first[2],
            "debug fixture must start red",
        )?;
        ensure(
            initial.mesh_uploads == 1 && initial.texture_uploads == 1,
            "fixture assets not uploaded",
        )?;
        let hidden = draw(&mut gpu, &red, 1, false)?;
        ensure(
            hidden != first && gpu.stats().draw_calls == 0,
            "hidden scene still drew",
        )?;
        ensure(
            draw(&mut gpu, &red, 1, true)? == first,
            "static resume changed pixels",
        )?;
        ensure(
            gpu.stats().upload_bytes == initial.upload_bytes,
            "static resume uploaded cached assets",
        )?;

        draw(&mut gpu, &blue, 2, false)?;
        ensure(
            gpu.stats().upload_bytes == 0,
            "a hidden reconnect loaded assets",
        )?;
        let reconnected = draw(&mut gpu, &blue, 2, true)?;
        ensure(
            reconnected[2] > reconnected[0] && reconnected[2] > reconnected[1],
            "reconnect reused an old texture revision",
        )?;
        let uploads = gpu.stats().texture_uploads;
        blue.insert_texture(
            TextureResource::new("tint", 1, 1, vec![0, 255, 0, 255])
                .map_err(|error| error.to_string())?,
        )
        .map_err(|error| error.to_string())?;
        draw(&mut gpu, &blue, 2, false)?;
        ensure(
            gpu.stats().texture_uploads == uploads,
            "hidden update uploaded assets",
        )?;
        let changed = draw(&mut gpu, &blue, 2, true)?;
        ensure(
            changed[1] > changed[0] && changed[1] > changed[2],
            "resume did not draw the updated texture",
        )?;
        ensure(
            gpu.stats().texture_uploads == uploads + 1,
            "resume did not upload the new texture once",
        )?;
        blue.clear_all();
        draw(&mut gpu, &blue, 2, false)?;
        ensure(
            draw(&mut gpu, &blue, 2, true)? == hidden && gpu.stats().draw_calls == 0,
            "resume drew a removed group",
        )?;
        gpu.destroy(gl);
        println!(
            "PASS debug-visibility: static resume uploaded 0 bytes; hidden update, removal, and reconnect draw the current scene"
        );
        Ok(())
    }

    fn save_fixture(output: Option<&Path>, suffix: &str, rgba: &[u8]) -> Result<(), String> {
        if let Some(path) = output {
            let mut stem = path.file_stem().unwrap_or_default().to_os_string();
            stem.push(format!("-{suffix}.png"));
            save_rgba_png(&path.with_file_name(stem), rgba)?;
        }
        Ok(())
    }

    fn display_path(path: Option<&Path>) -> String {
        path.map_or_else(|| "none".to_owned(), |path| path.display().to_string())
    }

    fn json_path(path: Option<&Path>) -> String {
        path.map_or_else(
            || "null".to_owned(),
            |path| format!("\"{}\"", escape(&path.to_string_lossy())),
        )
    }

    /// Read back the current pbuffer and check every alpha value is opaque.
    fn read_rgba(gl: &glow::Context, fixture: &str) -> Result<Vec<u8>, String> {
        unsafe {
            gl.finish();
        }
        let error = unsafe { gl.get_error() };
        ensure(
            error == glow::NO_ERROR,
            &format!("OpenGL error 0x{error:04x} in {fixture} fixture"),
        )?;
        let mut rgba = vec![0_u8; (W * H * 4) as usize];
        unsafe {
            gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
            gl.read_pixels(
                0,
                0,
                W as i32,
                H as i32,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelPackData::Slice(Some(&mut rgba)),
            );
        }
        ensure(
            rgba.as_chunks::<4>().0.iter().all(|pixel| pixel[3] == 255),
            &format!("{fixture} readback contains non-opaque alpha"),
        )?;
        Ok(rgba)
    }

    /// Floor grid from `arena_frag.glsl`: main, half, and quarter grid lines
    /// must stay brighter than the surface between them.
    fn check_arena_grid(gl: &glow::Context, output: Option<&Path>) -> Result<(), String> {
        use rocketsim::GameMode;
        use rocketsim_viewer::{
            geometry::mesh::{ArenaMesh, ArenaPart},
            render::arena::ArenaGl,
        };

        let empty = || ArenaPart {
            verts: Vec::new(),
            uvs: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
        };
        let mesh = ArenaMesh {
            mode: GameMode::Soccar,
            shell: empty(),
            lid: empty(),
            net: empty(),
            field: ArenaPart {
                verts: vec![
                    Vec3::new(-2000.0, -2000.0, 0.0),
                    Vec3::new(2000.0, -2000.0, 0.0),
                    Vec3::new(2000.0, 2000.0, 0.0),
                    Vec3::new(-2000.0, 2000.0, 0.0),
                ],
                uvs: vec![glam::Vec2::splat(0.5); 4],
                normals: vec![Vec3::Z; 4],
                indices: vec![0, 1, 2, 0, 2, 3],
            },
            planes_low: empty(),
            planes_end: empty(),
            planes_high: empty(),
            soup_verts: 4,
        };
        let eye = Vec3::new(0.0, -3000.0, 2500.0);
        let (view, proj) = view_proj(eye, Vec3::new(0.0, 300.0, 0.0), 90.0, W as f32 / H as f32);
        let arena = ArenaGl::new(gl, &mesh);
        arena.draw(
            gl,
            (0, 0, W as i32, H as i32),
            &Mat4::IDENTITY,
            &view,
            &proj,
            false,
        );
        let rgba = read_rgba(gl, "arena grid")?;
        arena.destroy(gl);

        let to_pixel = |point: Vec3| {
            let clip = proj * view * point.extend(1.0);
            let ndc = clip.truncate() / clip.w;
            (
                ((ndc.x * 0.5 + 0.5) * W as f32) as i32,
                ((ndc.y * 0.5 + 0.5) * H as f32) as i32,
            )
        };
        // Peak luminance in a small window tolerates subpixel line placement.
        let peak_luminance = |point: Vec3| {
            let (x, y) = to_pixel(point);
            let mut peak = 0_u32;
            for dy in -2_i32..=2 {
                for dx in -2_i32..=2 {
                    let px = (x + dx).clamp(0, W as i32 - 1) as usize;
                    let py = (y + dy).clamp(0, H as i32 - 1) as usize;
                    let pixel = rgba.as_chunks::<4>().0[py * W as usize + px];
                    peak = peak.max(pixel[0..3].iter().map(|v| *v as u32).sum::<u32>() / 3);
                }
            }
            peak
        };
        let y = 300.0;
        let main_line = peak_luminance(Vec3::new(0.0, y, 0.0));
        let half_line = peak_luminance(Vec3::new(400.0, y, 0.0));
        let quarter_line = peak_luminance(Vec3::new(200.0, y, 0.0));
        let interior = peak_luminance(Vec3::new(100.0, y, 0.0));
        ensure(
            main_line > half_line + 8
                && half_line > quarter_line + 2
                && quarter_line > interior + 2,
            &format!(
                "arena grid ramps are not ordered: main {main_line}, half {half_line}, quarter {quarter_line}, interior {interior}"
            ),
        )?;
        save_fixture(output, "arena-grid", &rgba)?;
        println!(
            "PASS arena-grid: main {main_line}, half {half_line}, quarter {quarter_line}, interior {interior}"
        );
        Ok(())
    }

    fn check_arena_cutaway(gl: &glow::Context) -> Result<(), String> {
        use rocketsim::GameMode;
        use rocketsim_viewer::{
            geometry::mesh::{ArenaMesh, ArenaPart},
            render::arena::ArenaGl,
        };

        let quad = |verts: [Vec3; 4], normal: Vec3| ArenaPart {
            verts: verts.to_vec(),
            uvs: vec![glam::Vec2::splat(0.5); 4],
            normals: vec![normal; 4],
            indices: vec![0, 1, 2, 0, 2, 3],
        };
        let mut mesh = ArenaMesh::placeholder(GameMode::Soccar);
        mesh.shell = quad(
            [
                [-500.0, 0.0, 0.0],
                [500.0, 0.0, 0.0],
                [500.0, 0.0, 1000.0],
                [-500.0, 0.0, 1000.0],
            ]
            .map(Vec3::from_array),
            Vec3::NEG_Y,
        );
        mesh.lid = quad(
            [
                [-500.0, -1000.0, 1000.0],
                [-500.0, 0.0, 1000.0],
                [500.0, 0.0, 1000.0],
                [500.0, -1000.0, 1000.0],
            ]
            .map(Vec3::from_array),
            Vec3::NEG_Z,
        );
        let arena = ArenaGl::new(gl, &mesh);
        for (label, eye, target, visible) in [
            ("wall inside", [0.0, -600.0, 500.0], [0.0, 0.0, 500.0], true),
            (
                "wall outside",
                [0.0, 600.0, 500.0],
                [0.0, 0.0, 500.0],
                false,
            ),
            (
                "roof inside",
                [0.0, -650.0, 400.0],
                [0.0, -500.0, 1000.0],
                true,
            ),
            (
                "roof outside",
                [0.0, -650.0, 1600.0],
                [0.0, -500.0, 1000.0],
                false,
            ),
        ] {
            let (view, proj) = view_proj(eye.into(), target.into(), 70.0, W as f32 / H as f32);
            arena.draw(
                gl,
                (0, 0, W as i32, H as i32),
                &Mat4::IDENTITY,
                &view,
                &proj,
                true,
            );
            let rgba = read_rgba(gl, label)?;
            let center = rgba.as_chunks::<4>().0[(H / 2 * W + W / 2) as usize];
            ensure(
                visible == (center[0..3] != [0; 3]),
                &format!("{label}: unexpected center pixel {center:?}"),
            )?;
        }
        arena.destroy(gl);
        println!("PASS arena-cutaway: wall and roof are visible only from inside");
        Ok(())
    }

    // A thin line keeps the pixel floor. A wider line keeps its world width.
    fn check_capsule_coverage(gl: &glow::Context, output: Option<&Path>) -> Result<(), String> {
        let eye = Vec3::new(0.0, -1000.0, 300.0);
        let (view, proj) = view_proj(eye, Vec3::new(0.0, 0.0, 300.0), 90.0, W as f32 / H as f32);
        let pixel_y = |world_z: f32, depth: f32| {
            (world_z - 300.0) * proj.y_axis.y / depth * H as f32 * 0.5 + H as f32 * 0.5
        };
        let mut lines = LinesGl::new(gl);
        let white = LineColor::new(1.0, 1.0, 1.0, 1.0);
        let draw = |lines: &mut LinesGl, seg: &Segment| -> Result<Vec<u8>, String> {
            lines.upload(
                gl,
                std::slice::from_ref(seg),
                Vec3A::from(eye),
                &view,
                proj.y_axis.y,
                H as f32,
            );
            render_ribbon_frame(gl, lines, None, &view, &proj)
        };

        // Far segment: 1 uu authored width at a 7000 uu depth. The axis sits 0.3
        // pixels off the nearest fragment center, so a width narrower than the
        // pixel floor leaves no covered fragment at all.
        let depth = 7000.0_f32;
        let far_z = 300.0 + 0.3 * 2.0 * depth / (proj.y_axis.y * H as f32);
        let far = Segment::flat(
            Vec3A::new(-400.0, 6000.0, far_z),
            Vec3A::new(400.0, 6000.0, far_z),
            white,
            1.0,
        );
        let rgba = draw(&mut lines, &far)?;
        let background = [rgba[0], rgba[1], rgba[2]];
        let lit = |pixel: &[u8; 4]| pixel[0..3] != background;
        let center_x = (W / 2) as usize;
        let axis_y = pixel_y(far_z, depth).floor() as usize;
        let covered_rows = (axis_y.saturating_sub(3)..=(axis_y + 3).min(H as usize - 1))
            .filter(|row| lit(&rgba.as_chunks::<4>().0[row * W as usize + center_x]))
            .count();
        let lit_pixels = rgba.as_chunks::<4>().0.iter().filter(|p| lit(p)).count();
        ensure(
            (1..=2).contains(&covered_rows),
            &format!(
                "distant capsule must cover the 1-pixel floor: {covered_rows} rows at x={center_x}, y={axis_y}"
            ),
        )?;
        ensure(
            lit_pixels >= 40,
            &format!("distant capsule spans too few pixels: {lit_pixels}"),
        )?;
        save_fixture(output, "capsule-coverage", &rgba)?;
        println!(
            "PASS capsule-min-width: distant 1 uu line covers {covered_rows} row(s), {lit_pixels} pixels"
        );

        // Near segment: a 100 uu authored width stays in world space.
        let near_depth = 1900.0_f32;
        let near = Segment::flat(
            Vec3A::new(-400.0, 900.0, 300.0),
            Vec3A::new(400.0, 900.0, 300.0),
            white,
            100.0,
        );
        let rgba = draw(&mut lines, &near)?;
        let background = [rgba[0], rgba[1], rgba[2]];
        let column = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .skip(center_x)
            .step_by(W as usize)
            .filter(|pixel| pixel[0..3] != background)
            .count();
        let expected = 100.0 * proj.y_axis.y * H as f32 * 0.5 / near_depth;
        ensure(
            (column as f32 - expected).abs() <= 2.0,
            &format!("near capsule lost its authored width: {column} rows, expected {expected:.1}"),
        )?;
        println!(
            "PASS capsule-auth width: near 100 uu line covers {column} rows, expected {expected:.1}"
        );
        lines.destroy(gl);
        Ok(())
    }

    fn save_rgba_png(output: &Path, rgba: &[u8]) -> Result<(), String> {
        if let Some(parent) = output.parent() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
        let file = BufWriter::new(File::create(output).map_err(|e| e.to_string())?);
        let mut enc = png::Encoder::new(file, W, H);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().map_err(|e| e.to_string())?;
        let mut flipped = Vec::with_capacity(rgba.len());
        for row in (0..H as usize).rev() {
            flipped.extend_from_slice(&rgba[row * W as usize * 4..(row + 1) * W as usize * 4]);
        }
        writer.write_image_data(&flipped).map_err(|e| e.to_string())
    }
    fn with_geometry_revision(
        scene: &Arc<rocketsim_vis::debug::DebugScene>,
        revision: u64,
    ) -> Arc<rocketsim_vis::debug::DebugScene> {
        let groups = scene
            .groups
            .iter()
            .map(|(name, group)| {
                let mut group = (**group).clone();
                group.geometry_revision = group.geometry_revision.wrapping_add(revision);
                (name.clone(), Arc::new(group))
            })
            .collect();
        Arc::new(rocketsim_vis::debug::DebugScene {
            groups,
            meshes: scene.meshes.clone(),
            textures: scene.textures.clone(),
            revision: scene.revision,
        })
    }

    fn mean(v: &[f64]) -> f64 {
        v.iter().sum::<f64>() / v.len() as f64
    }
    fn percentile(v: &mut [f64], p: f64) -> f64 {
        v.sort_by(f64::total_cmp);
        v[((v.len() - 1) as f64 * p).round() as usize]
    }
    fn escape(s: &str) -> String {
        s.replace('\\', "\\\\").replace('"', "\\\"")
    }
    fn make_scene(
        a: &Args,
    ) -> Result<(DebugRenderer, Arc<rocketsim_vis::debug::DebugScene>), String> {
        use rocketsim_vis::debug::{Anchor, Lifetime};
        let r = DebugRenderer::new_detached();
        let mut items = Vec::new();
        let mut rem = a.lines;
        let mut group = 0;
        while rem > 0 {
            let seg = rem.min(4095);
            let points = (0..=seg)
                .map(|i| {
                    let t = i as f32 / seg.max(1) as f32;
                    let angle = t * std::f32::consts::TAU * 12.0;
                    [
                        angle.cos() * 2200.0,
                        angle.sin() * 2200.0,
                        100.0 + group as f32 * 7.0,
                    ]
                })
                .collect();
            let name = format!("lines{group}");
            r.replace_group(
                &name,
                DrawList {
                    items: vec![DebugItem::Polyline(PolylineItem {
                        points,
                        color: Color::CYAN,
                        width: Width::World(12.0),
                        depth: DepthMode::Test,
                        closed: false,
                    })],
                },
                GroupOptions {
                    anchor: Anchor::World,
                    lifetime: Lifetime::Persistent,
                    ..Default::default()
                },
            )
            .map_err(|e| e.to_string())?;
            rem -= seg;
            group += 1;
        }
        for i in 0..a.points {
            let f = i as f32;
            items.push(DebugItem::Point(PointItem {
                pos: [
                    ((f * 17.0).sin()) * 2600.0,
                    ((f * 29.0).cos()) * 2600.0,
                    200.0 + (f % 13.0) * 80.0,
                ],
                color: Color::YELLOW,
                size: Width::World(45.0),
                depth: DepthMode::Test,
            }));
        }
        let mut tris = vec![];
        let mut normals = vec![];
        let mut colors = vec![];
        for p in [
            [0.0, 120.0, 0.0],
            [-100.0, -80.0, 0.0],
            [100.0, -80.0, 0.0],
            [0.0, 0.0, 150.0],
        ] {
            tris.push(p);
            normals.push([0.0, 0.0, 1.0]);
            colors.push(Color::rgb(0.2, 0.8, 0.9));
        }
        let mesh = MeshResource::new(
            "bench-tetra",
            tris,
            colors,
            Some(normals),
            None,
            vec![0, 1, 2, 0, 3, 1, 1, 3, 2, 2, 3, 0],
        )
        .map_err(|e| e.to_string())?;
        r.insert_mesh(mesh).map_err(|e| e.to_string())?;
        for i in 0..a.instances {
            let f = i as f32;
            items.push(DebugItem::Instance(MeshInstanceItem {
                mesh: "bench-tetra".into(),
                position: [
                    (f % 100.0 - 50.0) * 42.0,
                    (f / 100.0 % 50.0 - 25.0) * 75.0,
                    1000.0,
                ],
                rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                scale: [1.0, 1.0, 1.0],
                tint: Color::rgb(0.9, 0.6, 0.25),
                texture: None,
                depth: DepthMode::Test,
            }));
        }
        for chunk in items.chunks(4096).enumerate() {
            let (idx, slice) = chunk;
            r.replace_group(
                &format!("items{idx}"),
                DrawList {
                    items: slice.to_vec(),
                },
                GroupOptions::default(),
            )
            .map_err(|e| e.to_string())?;
        }
        Ok((r.clone(), r.snapshot()))
    }
}
