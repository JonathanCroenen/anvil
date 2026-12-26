pub mod export;
pub mod ipc;
pub mod mesh;
pub mod types;

pub use export::{ExportFormat, export_assembly, export_stl_bytes, export_threemf_bytes};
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
}
