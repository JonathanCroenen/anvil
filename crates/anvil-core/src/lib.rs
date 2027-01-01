pub mod build_steps;
pub mod export;
pub mod ipc;
pub mod mesh;
pub mod overhang;
pub mod types;

pub use build_steps::{BuildStepFrame, INSTALLED_STEP_OPACITY, choreographed_pose};
pub use overhang::{MeshOverhangAnalysis, analyze_mesh_overhangs};

pub use export::{
    DEFAULT_PRINT_SPACING_MM, ExportFormat, ExportLayout, compute_flat_pack_poses,
    compute_print_layout_poses, export_assembly, export_assembly_with_layout,
    export_assembly_with_poses, export_stl_bytes, export_stl_bytes_with_layout,
    export_stl_bytes_with_poses, export_threemf_bytes, export_threemf_bytes_with_layout,
    export_threemf_bytes_with_poses, posed_bounds, rotation_aligning_up,
};
pub use ipc::{
    BED_CONTACT_TOLERANCE_MM, BridgeCommand, BridgeResponse, DEFAULT_BRIDGE_PORT,
    OVERHANG_ANGLE_TOLERANCE_DEG, design_fingerprint, script_fingerprint,
};
pub use mesh::{Aabb3, MeshData};
pub use types::*;

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat4, Vec3};

    fn unit_cube() -> MeshData {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ];
        MeshData::new(positions, indices)
    }

    #[test]
    fn pose_from_pos_euler_deg_is_extrinsic_xyz() {
        let pose = Pose::from_pos_euler_deg([0.0; 3], [90.0, 0.0, 90.0]);
        let mapped = pose.to_mat4().transform_point3(Vec3::X);
        assert!((mapped - Vec3::Y).length() < 1e-5, "got {mapped:?}");
    }

    #[test]
    fn pose_to_mat4_handles_zero_and_nan_quaternions() {
        let zero = Pose {
            position: [1.0, 2.0, 3.0],
            rotation: [0.0; 4],
        };
        assert_eq!(zero.to_mat4().transform_point3(Vec3::X), Vec3::new(2.0, 2.0, 3.0));
        let nan = Pose {
            position: [0.0; 3],
            rotation: [f32::NAN; 4],
        };
        assert!(nan.to_mat4().transform_point3(Vec3::X).is_finite());
    }

    #[test]
    fn transformed_reflection_preserves_outward_winding() {
        let reflected = unit_cube().transformed(Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        assert!(reflected.is_watertight_manifold());
        let (vol, _) = reflected.volume_and_com();
        assert!((vol - 1.0).abs() < 1e-5);
        // Check a normal on the x = -1 face points along -X (outward).
        let avg_x: f32 = reflected
            .positions
            .iter()
            .zip(&reflected.normals)
            .filter(|(p, _)| p[0] < -0.5)
            .map(|(_, n)| n[0])
            .sum();
        assert!(avg_x < 0.0, "reflection normals should face outward, got {avg_x}");
    }

    #[test]
    fn volume_and_com_stay_accurate_far_from_origin() {
        let shifted = unit_cube().transformed(Mat4::from_translation(Vec3::new(1e5, -2e5, 3e5)));
        let (vol, com) = shifted.volume_and_com();
        assert!((vol - 1.0).abs() < 1e-3, "vol={vol}");
        assert!((com[0] - 100_000.5).abs() < 1e-2, "com={com:?}");
        assert!((com[1] + 199_999.5).abs() < 1e-2, "com={com:?}");
        assert!((com[2] - 300_000.5).abs() < 1e-2, "com={com:?}");
    }

    #[test]
    fn manifold_check_rejects_degenerate_and_pinch_vertex_meshes() {
        let degen = MeshData::new(vec![[0.0; 3]], vec![[0, 0, 0]]);
        assert!(!degen.is_watertight_manifold());

        // Two tetrahedra sharing only vertex 0 (pinch / bowtie vertex).
        let pinch = MeshData::new(
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
                [0.0, 0.0, -1.0],
            ],
            vec![
                [0, 2, 1],
                [0, 1, 3],
                [0, 3, 2],
                [1, 2, 3],
                [0, 5, 4],
                [0, 4, 6],
                [0, 6, 5],
                [4, 5, 6],
            ],
        );
        assert!(!pinch.is_watertight_manifold());
    }

    #[test]
    fn threemf_handles_empty_assembly_and_strips_control_chars() {
        let asm = Assembly {
            name: "bad\x00name\x07".into(),
            ..Default::default()
        };
        let bytes = export_threemf_bytes(&asm, false).unwrap();
        let mut archive = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
        let mut xml = String::new();
        std::io::Read::read_to_string(&mut archive.by_name("3D/3dmodel.model").unwrap(), &mut xml)
            .unwrap();
        assert!(!xml.contains("<basematerials"));
        assert!(!xml.contains('\x00'));
        assert!(!xml.contains('\x07'));
        assert!(xml.contains("badname"));
    }

    #[test]
    fn sim_test_def_rejects_unknown_json_fields() {
        let err = serde_json::from_str::<SimTestDef>(r#"{"name":"t","duration":1.0}"#);
        assert!(err.is_err());
    }

    #[test]
    fn print_layout_drops_parts_to_z0_without_overlap() {
        let make_part = |name: &str, sx: f32, sy: f32, sz: f32, z: f32| {
            let mesh = unit_cube().transformed(Mat4::from_scale(Vec3::new(sx, sy, sz)));
            let mut part = Part {
                name: name.into(),
                mesh,
                color: [0.5, 0.5, 0.5, 1.0],
                material: Material::default(),
                infill: 0.2,
                mass_override_g: None,
                is_payload: false,
                fixed: false,
                initial_pose: Pose::from_pos_euler_deg([0.0, 0.0, z], [0.0; 3]),
                collider_hint: ColliderHint::AutoVhacd,
                explode_dir: None,
                print_up: None,
                stats: PartStats::default(),
            };
            part.recompute_stats();
            part
        };
        let asm = Assembly {
            name: "stack".into(),
            parts: vec![
                make_part("base", 40.0, 20.0, 5.0, 0.0),
                make_part("upper", 20.0, 20.0, 10.0, 12.0),
                make_part("cap", 15.0, 15.0, 4.0, 25.0),
            ],
            ..Default::default()
        };
        let poses = compute_print_layout_poses(&asm, false, 6.0);
        assert_eq!(poses.len(), 3);
        let bounds: Vec<Aabb3> = asm
            .parts
            .iter()
            .map(|p| p.mesh.transformed(poses[&p.name].to_mat4()).bounds())
            .collect();
        for b in &bounds {
            assert!(b.min[2].abs() < 1e-4, "part not on Z=0: {b:?}");
        }
        for i in 0..bounds.len() {
            for j in (i + 1)..bounds.len() {
                let a = &bounds[i];
                let b = &bounds[j];
                let sep_x = (a.min[0] - b.max[0]).max(b.min[0] - a.max[0]);
                let sep_y = (a.min[1] - b.max[1]).max(b.min[1] - a.max[1]);
                assert!(sep_x >= 5.9 || sep_y >= 5.9, "parts overlap: {a:?} vs {b:?}");
            }
        }
    }

    #[test]
    fn build_guide_auto_steps_and_markdown() {
        let mut base = Part {
            name: "base".into(),
            mesh: unit_cube(),
            color: [0.4, 0.4, 0.4, 1.0],
            material: Material::preset("PLA"),
            infill: 0.2,
            mass_override_g: None,
            is_payload: false,
            fixed: true,
            initial_pose: Pose::default(),
            collider_hint: ColliderHint::AutoVhacd,
            explode_dir: None,
            print_up: None,
            stats: PartStats::default(),
        };
        base.recompute_stats();
        let mut gear = Part {
            name: "gear".into(),
            fixed: false,
            initial_pose: Pose::from_pos_euler_deg([0.0, 0.0, 5.0], [0.0; 3]),
            ..base.clone()
        };
        gear.recompute_stats();
        let asm = Assembly {
            name: "demo".into(),
            parts: vec![gear, base],
            bom: vec![BomItem {
                name: "M3x12 SHCS".into(),
                qty: 4,
                spec: Some("ISO 4762".into()),
                notes: None,
            }],
            ..Default::default()
        };
        let steps = asm.effective_build_steps();
        assert_eq!(steps.len(), 2);
        assert_eq!(steps[0].parts, vec!["base"]);
        assert_eq!(steps[1].parts, vec!["gear"]);
        let md = asm.build_guide_markdown();
        assert!(md.contains("Hardware Bill of Materials"));
        assert!(md.contains("M3x12 SHCS"));
        assert!(md.contains("Place base `base`"));
    }

    #[test]
    fn material_fdm_layer_yield_is_weaker_than_xy() {
        let pla = Material::preset("PLA");
        assert!(pla.layer_yield_strength_mpa() < pla.yield_strength_mpa());
        let steel = Material::preset("steel");
        assert_eq!(steel.layer_yield_strength_mpa(), steel.yield_strength_mpa());
    }

    #[test]
    fn build_step_frame_interpolates_part_motion_and_guides() {
        let mut base = Part {
            name: "base".into(),
            mesh: unit_cube(),
            color: [0.4, 0.4, 0.4, 1.0],
            material: Material::preset("PLA"),
            infill: 0.2,
            mass_override_g: None,
            is_payload: false,
            fixed: true,
            initial_pose: Pose::default(),
            collider_hint: ColliderHint::AutoVhacd,
            explode_dir: None,
            print_up: None,
            stats: PartStats::default(),
        };
        base.recompute_stats();
        let mut pin = Part {
            name: "pin".into(),
            is_payload: true,
            fixed: false,
            ..base.clone()
        };
        pin.recompute_stats();
        let mut motion = std::collections::BTreeMap::new();
        motion.insert(
            "pin".into(),
            StepPartMotion {
                from_offset_mm: Some([20.0, 0.0, 0.0]),
                to_offset_mm: Some([0.0, 0.0, 0.0]),
                ..Default::default()
            },
        );
        let asm = Assembly {
            name: "pin_demo".into(),
            parts: vec![base, pin],
            build_steps: vec![
                AssemblyStep {
                    title: "Place base".into(),
                    instruction: "Put base down".into(),
                    parts: vec!["base".into()],
                    hardware: Vec::new(),
                    slide_dir: None,
                    slide_mm: None,
                    rot_start_deg: None,
                    view: None,
                    part_motion: Default::default(),
                },
                AssemblyStep {
                    title: "Insert pin".into(),
                    instruction: "Slide pin in".into(),
                    parts: vec!["pin".into()],
                    hardware: Vec::new(),
                    slide_dir: None,
                    slide_mm: None,
                    rot_start_deg: None,
                    view: None,
                    part_motion: motion,
                },
            ],
            ..Default::default()
        };
        let steps = asm.effective_build_steps();
        let mid = asm.build_step_frame(&steps, 1, 0.5);
        assert!(mid.show_payloads);
        assert_eq!(mid.highlight_part.as_deref(), Some("pin"));
        assert!((mid.opacities["base"] - INSTALLED_STEP_OPACITY).abs() < 1e-6);
        assert!((mid.opacities["pin"] - 1.0).abs() < 1e-6);
        assert!((mid.poses["pin"].position[0] - 10.0).abs() < 1e-4);
        assert_eq!(mid.guides.len(), 1);

        let end = asm.build_step_frame(&steps, 1, 1.0);
        assert!(end.poses["pin"].position[0].abs() < 1e-4);
        assert!(end.guides.is_empty());
    }

    #[test]
    fn params_match_checks_clamped_subset() {
        let asm = Assembly {
            params: vec![
                ParamDef {
                    name: "pose".into(),
                    default: 0.0,
                    value: 1.0,
                    min: Some(0.0),
                    max: Some(2.0),
                    step: Some(1.0),
                    unit: None,
                    description: None,
                },
                ParamDef {
                    name: "angle".into(),
                    default: 0.0,
                    value: 48.0,
                    min: Some(0.0),
                    max: Some(60.0),
                    step: None,
                    unit: None,
                    description: None,
                },
            ],
            ..Default::default()
        };
        let matching = ParamOverrides::from([("pose".into(), 1.0)]);
        assert!(asm.params_match(&matching));
        let differing = ParamOverrides::from([("pose".into(), 2.0)]);
        assert!(!asm.params_match(&differing));
        let unknown = ParamOverrides::from([("missing".into(), 1.0)]);
        assert!(!asm.params_match(&unknown));
    }

    #[test]
    fn pose_extrinsic_xyz_round_trips_multi_axis_euler() {
        let euler = [20.0_f32, 30.0, 40.0];
        let pose = Pose::from_pos_euler_deg([0.0; 3], euler);
        let q = glam::Quat::from_array(pose.rotation);
        let (rx, ry, rz) = q.to_euler(glam::EulerRot::XYZEx);
        let decoded = [rx.to_degrees(), ry.to_degrees(), rz.to_degrees()];
        for i in 0..3 {
            assert!(
                (decoded[i] - euler[i]).abs() < 1e-4,
                "axis {i}: expected {}, got {}",
                euler[i],
                decoded[i]
            );
        }
    }

    #[test]
    fn sim_result_and_check_types_round_trip_serde() {
        let test_def = SimTestDef {
            name: "check_test".into(),
            check: Some("(res) => res.parts.stand.max_tilt_deg < 20".into()),
            ..Default::default()
        };
        let decoded_def: SimTestDef =
            serde_json::from_str(&serde_json::to_string(&test_def).unwrap()).unwrap();
        assert_eq!(decoded_def.check, test_def.check);

        let summary = PartMotionSummary {
            name: "stand".into(),
            start_pose: Pose::default(),
            final_pose: Pose::from_pos_euler_deg([1.0, 2.0, 3.0], [5.0, 10.0, 15.0]),
            start_com_mm: [0.0, 0.0, 10.0],
            final_com_mm: [1.0, 2.0, 13.0],
            delta_position_world_mm: [1.0, 2.0, 3.0],
            delta_position_local_mm: [1.0, 2.0, 3.0],
            max_displacement_mm: 3.74,
            delta_rotation_world_deg: [5.0, 10.0, 15.0],
            delta_rotation_local_deg: [5.0, 10.0, 15.0],
            net_rotation_axis_world: [0.27, 0.53, 0.80],
            net_rotation_axis_local: [0.27, 0.53, 0.80],
            net_rotation_deg: 18.5,
            total_rotation_deg: 21.0,
            max_tilt_deg: 11.2,
            min_com_z_mm: 9.8,
            max_com_z_mm: 13.1,
            final_linvel_mm_s: [0.0, 0.0, 0.0],
            final_angvel_deg_s: [0.0, 0.0, 0.0],
        };
        let result = SimResult {
            test_name: "check_test".into(),
            duration_s: 2.0,
            contact_mode: ContactMode::Hybrid,
            status: SimStatus::Completed,
            diverged: false,
            summary: "DONE".into(),
            part_summaries: vec![summary.clone()],
            force_sweep: vec![ForceSweepEntry {
                force_n: 2.0,
                status: SimStatus::Failed,
                diverged: false,
                max_tilt_deg: 45.0,
                max_displacement_mm: 12.0,
                failures: vec!["stand max_tilt_deg 45.0 > 20.0".into()],
            }],
            interference_events: Vec::new(),
            min_observed_clearance_mm: Some(0.5),
            pair_clearances: vec![PairClearanceSummary {
                part_a: "a".into(),
                part_b: "b".into(),
                start_distance_mm: 0.5,
                min_distance_mm: 0.25,
                max_overlap_growth_mm: 0.0,
                min_time_s: 1.0,
                contact_enabled: true,
            }],
            clearance_snapshots: 42,
            resolved: SimResolvedInfo {
                colliders: std::collections::BTreeMap::from([("stand".into(), "convex_hull".into())]),
                ignored_contact_pairs: Vec::new(),
                default_motor_limits: Vec::new(),
                sweep_push: None,
                ground_z_mm: Some(0.0),
                gravity_mps2: [0.0, 0.0, -9.81],
            },
            warnings: Vec::new(),
            failures: Vec::new(),
            keyframes: Vec::new(),
        };
        assert!(!result.is_failed());
        assert!(!result.is_passed());
        assert_eq!(result.status.label(), "DONE");
        assert_eq!(SimStatus::Passed.label(), "PASS");
        assert_eq!(SimStatus::Failed.label(), "FAIL");

        let json = serde_json::to_string(&result).unwrap();
        let round_tripped: SimResult = serde_json::from_str(&json).unwrap();
        assert_eq!(round_tripped.status, SimStatus::Completed);
        assert_eq!(round_tripped.force_sweep.len(), 1);
        assert_eq!(round_tripped.force_sweep[0].status, SimStatus::Failed);
        assert_eq!(round_tripped.force_sweep[0].failures.len(), 1);
        assert_eq!(round_tripped.clearance_snapshots, 42);
        assert_eq!(round_tripped.pair_clearances.len(), 1);
        assert_eq!(round_tripped.resolved.ground_z_mm, Some(0.0));

        let check_input = SimCheckInput {
            test_name: "check_test".into(),
            duration_s: 2.0,
            contact_mode: ContactMode::Hybrid,
            sweep_force_n: Some(2.0),
            parts: std::collections::BTreeMap::from([("stand".into(), summary)]),
            interference_events: Vec::new(),
            min_observed_clearance_mm: Some(0.5),
            pair_clearances: Vec::new(),
            clearance_snapshots: 42,
            resolved: SimResolvedInfo::default(),
            warnings: Vec::new(),
            params: ParamOverrides::from([("angle".into(), 45.0)]),
        };
        let check_json = serde_json::to_value(&check_input).unwrap();
        assert!(check_json.get("params").is_none());
        assert_eq!(check_json["sweep_force_n"], 2.0);
        // Empty arrays and None options stay present so strict JS proxies never throw on access.
        assert!(check_json["pair_clearances"].is_array());
        assert_eq!(check_json["clearance_snapshots"], 42);
        assert!(check_json["resolved"]["ignored_contact_pairs"].is_array());
        assert!(check_json["resolved"]["default_motor_limits"].is_array());
        assert!(check_json["resolved"]["sweep_push"].is_null());
        assert!(check_json["resolved"]["ground_z_mm"].is_null());

        let joint: JointDef = serde_json::from_value(serde_json::json!({
            "name": "h",
            "kind": "revolute",
            "parent": "a",
            "child": "b",
            "anchor": [0.0, 0.0, 0.0],
            "axis": [0.0, 0.0, 1.0],
            "contacts": true,
        }))
        .unwrap();
        assert!(joint.contacts);
        let default_joint: JointDef = serde_json::from_value(serde_json::json!({
            "name": "h2",
            "kind": "revolute",
            "parent": "a",
            "child": "b",
            "anchor": [0.0, 0.0, 0.0],
            "axis": [0.0, 0.0, 1.0],
        }))
        .unwrap();
        assert!(!default_joint.contacts);

        let allowance = OverlapAllowance {
            a: "a".into(),
            b: "b".into(),
            max_mm: 0.15,
        };
        let rt_allowance: OverlapAllowance =
            serde_json::from_str(&serde_json::to_string(&allowance).unwrap()).unwrap();
        assert_eq!(rt_allowance, allowance);

        let print_report = PrintabilityReport {
            nozzle_mm: 0.4,
            overhang_angle_deg: 45.0,
            bed_size_mm: [220.0; 3],
            print_mode: PrintMode::InPlace,
            fits_bed: false,
            layout_fits_bed: false,
            total_filament_g: 5.0,
            parts: vec![PartPrintReport {
                name: "p".into(),
                watertight: true,
                size_mm: [10.0; 3],
                mass_g: 5.0,
                overhang_area_mm2: 0.0,
                overhang_percent: 0.0,
                severe_overhang_percent: 0.0,
                bridge_area_mm2: 0.0,
                min_wall_estimate_mm: Some(2.0),
                min_wall_point_mm: Some([5.0, 5.0, 5.0]),
                min_floor_estimate_mm: Some(0.6),
                bed_contact_area_mm2: 100.0,
                floating_parts: false,
                warnings: Vec::new(),
            }],
            clearances: vec![ClearancePair {
                part_a: "p".into(),
                part_b: "q".into(),
                signed_distance_mm: 0.3,
                status: "ok".into(),
                relation: Some("jointed".into()),
                closest_point_a_mm: None,
                closest_point_b_mm: None,
            }],
            warnings: Vec::new(),
        };
        let rt_print: PrintabilityReport =
            serde_json::from_str(&serde_json::to_string(&print_report).unwrap()).unwrap();
        assert_eq!(rt_print.print_mode, PrintMode::InPlace);
        assert!(!rt_print.layout_fits_bed);
        assert_eq!(rt_print.parts[0].min_floor_estimate_mm, Some(0.6));
        assert_eq!(rt_print.clearances[0].relation.as_deref(), Some("jointed"));

        let stress_report = StressReport {
            part: "arm".into(),
            material: "PLA".into(),
            infill: 0.25,
            force_n: [0.0, 0.0, -10.0],
            load_point_mm: [100.0, 0.0, 5.0],
            support_point_mm: [0.0, 0.0, 5.0],
            layer_normal: [0.0, 0.0, 1.0],
            method: STRESS_METHOD.into(),
            confidence: StressConfidence::Low,
            assumptions: vec!["cantilever beam theory".into()],
            support_source: "fixed_joint:mount".into(),
            load_source: "opposite_face".into(),
            max_stress_mpa: 6.0,
            max_layer_peel_mpa: 0.0,
            max_layer_shear_mpa: 1.5,
            effective_yield_mpa: 25.0,
            effective_layer_yield_mpa: 11.25,
            safety_factor: 4.16,
            layer_safety_factor: 4.33,
            max_deflection_mm: Some(1.2),
            buckling_load_n: None,
            buckling_safety_factor: None,
            min_safety_factor: Some(2.5),
            critical_point_mm: [0.0, 0.0, 5.0],
            warnings: Vec::new(),
            summary: "ok".into(),
        };
        let stress_json = serde_json::to_string(&stress_report).unwrap();
        assert!(!stress_json.contains("null"), "{stress_json}");
        let rt_stress: StressReport = serde_json::from_str(&stress_json).unwrap();
        assert_eq!(rt_stress.method, STRESS_METHOD);
        assert_eq!(rt_stress.confidence, StressConfidence::Low);
        assert_eq!(rt_stress.support_source, "fixed_joint:mount");
        assert_eq!(rt_stress.min_safety_factor, Some(2.5));
        assert_eq!(rt_stress.buckling_load_n, None);

        // LoadCase min_safety_factor round-trips and omits null when None.
        let load_with = LoadCase {
            part: "arm".into(),
            force_n: [0.0, 0.0, -5.0],
            min_safety_factor: Some(2.5),
            ..LoadCase::default()
        };
        let load_json = serde_json::to_string(&load_with).unwrap();
        let rt_load: LoadCase = serde_json::from_str(&load_json).unwrap();
        assert_eq!(rt_load.min_safety_factor, Some(2.5));
        let default_load_json = serde_json::to_string(&LoadCase::default()).unwrap();
        assert!(!default_load_json.contains("min_safety_factor"));
        let rt_default_load: LoadCase = serde_json::from_str(&default_load_json).unwrap();
        assert_eq!(rt_default_load.min_safety_factor, None);

        // Custom Material overrides round-trip and override yield/layer ratios cleanly.
        let mut custom_mat = Material::preset("PLA");
        custom_mat.name = "Nylon-CF".into();
        custom_mat.yield_strength_mpa = Some(85.0);
        custom_mat.layer_yield_ratio = Some(0.4);
        let mat_json = serde_json::to_string(&custom_mat).unwrap();
        let rt_mat: Material = serde_json::from_str(&mat_json).unwrap();
        assert!((rt_mat.yield_strength_mpa() - 85.0).abs() < 1e-4);
        assert!((rt_mat.layer_yield_strength_mpa() - 34.0).abs() < 1e-4);

        // JointDef spring/damping/rest_pos/friction round-trip.
        let joint = JointDef {
            name: "spring_hinge".into(),
            kind: JointKind::Revolute,
            parent: "ground".into(),
            child: "arm".into(),
            anchor: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
            limits: Some([-1.0, 1.0]),
            motor_velocity: None,
            motor_max_force: None,
            gear_ratio: None,
            contacts: false,
            stiffness: Some(0.5),
            damping: Some(0.05),
            rest_pos: Some(0.25),
            friction: Some(0.1),
        };
        let rt_joint: JointDef =
            serde_json::from_str(&serde_json::to_string(&joint).unwrap()).unwrap();
        assert_eq!(rt_joint.stiffness, Some(0.5));
        assert_eq!(rt_joint.damping, Some(0.05));
        assert_eq!(rt_joint.rest_pos, Some(0.25));
        assert_eq!(rt_joint.friction, Some(0.1));

        // PhysicsSceneDef & SimTestDef gravity_mps2 serde round-trip and to_sim_test forwarding.
        let scene = PhysicsSceneDef {
            name: "wall".into(),
            gravity: true,
            gravity_mps2: Some([0.0, -9.81, 0.0]),
            ..PhysicsSceneDef::default()
        };
        let rt_scene: PhysicsSceneDef =
            serde_json::from_str(&serde_json::to_string(&scene).unwrap()).unwrap();
        assert_eq!(rt_scene.gravity_mps2, Some([0.0, -9.81, 0.0]));
        let test = rt_scene.to_sim_test();
        let rt_test: SimTestDef =
            serde_json::from_str(&serde_json::to_string(&test).unwrap()).unwrap();
        assert_eq!(rt_test.gravity_mps2, Some([0.0, -9.81, 0.0]));
        assert!(rt_test.has_gravity());
        let zero_vec_test = SimTestDef {
            gravity: true,
            gravity_mps2: Some([0.0, 0.0, 0.0]),
            ..SimTestDef::default()
        };
        assert!(!zero_vec_test.has_gravity());

        // Assembly.console skips when empty and round-trips when populated.
        let empty_asm_json = serde_json::to_string(&Assembly::default()).unwrap();
        assert!(!empty_asm_json.contains("\"console\""));
        let logged_asm = Assembly {
            console: vec!["hello".into()],
            ..Assembly::default()
        };
        let rt_asm: Assembly =
            serde_json::from_str(&serde_json::to_string(&logged_asm).unwrap()).unwrap();
        assert_eq!(rt_asm.console, vec!["hello"]);

        // BridgeViewSync.highlight_part distinguishes omitted (None), null (Some(None)), and named.
        let omitted: ipc::BridgeViewSync =
            serde_json::from_str(&serde_json::to_string(&ipc::BridgeViewSync::default()).unwrap())
                .unwrap();
        assert_eq!(omitted.highlight_part, None);
        let cleared_view = ipc::BridgeViewSync {
            highlight_part: Some(None),
            ..Default::default()
        };
        let cleared_rt: ipc::BridgeViewSync =
            serde_json::from_str(&serde_json::to_string(&cleared_view).unwrap()).unwrap();
        assert_eq!(cleared_rt.highlight_part, Some(None));
        let named_view = ipc::BridgeViewSync {
            highlight_part: Some(Some("gear".into())),
            ..Default::default()
        };
        let named_rt: ipc::BridgeViewSync =
            serde_json::from_str(&serde_json::to_string(&named_view).unwrap()).unwrap();
        assert_eq!(named_rt.highlight_part, Some(Some("gear".into())));
    }

    #[test]
    fn rotation_aligning_up_handles_axes_antiparallel_and_invalid() {
        for (dir, expected_z) in [
            ([0.0, 0.0, 1.0], Vec3::Z),
            ([1.0, 0.0, 0.0], Vec3::Z),
            ([-1.0, 0.0, 0.0], Vec3::Z),
            ([0.0, 1.0, 0.0], Vec3::Z),
            ([0.0, 0.0, -1.0], Vec3::Z),
            ([1.0, 1.0, 1.0], Vec3::Z),
        ] {
            let q = rotation_aligning_up(dir);
            let mapped = q * Vec3::from(dir).normalize();
            assert!((mapped - expected_z).length() < 1e-5, "{dir:?} -> {mapped:?}");
        }
        assert_eq!(rotation_aligning_up([0.0, 0.0, 0.0]), glam::Quat::IDENTITY);
        assert_eq!(rotation_aligning_up([f32::NAN, 0.0, 1.0]), glam::Quat::IDENTITY);
    }

    #[test]
    fn print_layout_honours_local_print_up_even_on_rotated_initial_pose() {
        // Thin bar 60 mm tall along Z, 10 mm thick along X, staged with a 90° Z rotation and
        // local `print_up: [1, 0, 0]` so laying it flat gives a 10 mm Z height.
        let mesh = unit_cube().transformed(Mat4::from_scale(Vec3::new(10.0, 20.0, 60.0)));
        let mut part = Part {
            name: "tall_bar".into(),
            mesh,
            color: [0.5, 0.5, 0.5, 1.0],
            material: Material::default(),
            infill: 0.2,
            mass_override_g: None,
            is_payload: false,
            fixed: false,
            initial_pose: Pose::from_pos_euler_deg([5.0, -3.0, 12.0], [0.0, 0.0, 90.0]),
            collider_hint: ColliderHint::AutoVhacd,
            explode_dir: None,
            print_up: Some([1.0, 0.0, 0.0]),
            stats: PartStats::default(),
        };
        part.recompute_stats();
        let asm = Assembly {
            name: "bar".into(),
            parts: vec![part],
            ..Default::default()
        };

        let oriented = compute_print_layout_poses(&asm, false, 6.0);
        let oriented_bounds = posed_bounds(&asm, &oriented, false);
        assert!(oriented_bounds.min[2].abs() < 1e-4, "{oriented_bounds:?}");
        assert!(
            (oriented_bounds.size()[2] - 10.0).abs() < 1e-3,
            "expected flat 10 mm height, got {:?}",
            oriented_bounds.size()
        );

        // Flat pack preserves modeled rotation (60 mm tall).
        let flat = compute_flat_pack_poses(&asm, false, 6.0);
        let flat_bounds = posed_bounds(&asm, &flat, false);
        assert!(
            (flat_bounds.size()[2] - 60.0).abs() < 1e-3,
            "expected 60 mm modeled height, got {:?}",
            flat_bounds.size()
        );
    }
}
