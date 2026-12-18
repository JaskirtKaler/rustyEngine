use super::*;
use gltf::binary::Glb;
use serde_json::{Value, json};

const TOML: &str = include_str!("../../assets/robots/rover_mk1/robot.toml");
const MODEL: &[u8] = include_bytes!("../../assets/robots/rover_mk1/rover.glb");

/// Mutate a copy of the exported binary fixture so errors exercise the
/// actual converter and file paths. Do not overwrite the checked-in rig.
struct Fixture(PathBuf);

impl Fixture {
    fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("rusty-r02-{}-{name}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let result = Self(dir.join("robot.toml"));
        fs::write(&result.0, TOML).unwrap();
        fs::write(result.glb(), MODEL).unwrap();
        result
    }
    fn glb(&self) -> PathBuf {
        self.0.with_file_name("rover.glb")
    }
    fn edit(&self, f: impl FnOnce(&mut Vec<Value>)) {
        self.edit_document(|raw| f(raw["nodes"].as_array_mut().unwrap()));
    }
    fn edit_document(&self, f: impl FnOnce(&mut Value)) {
        let mut model = Glb::from_slice(MODEL).unwrap();
        let mut raw: Value = serde_json::from_slice(&model.json).unwrap();
        f(&mut raw);
        model.json = serde_json::to_vec(&raw).unwrap().into();
        fs::write(self.glb(), model.to_vec().unwrap()).unwrap();
    }
    fn compile(&self) -> Result<PathBuf, String> {
        Robot::compile(&self.0, MaterialRegistry::reference())
    }
    fn load(&self) -> Result<Robot, String> {
        Robot::load(&self.0, MaterialRegistry::reference())
    }
    fn reject(&self, field: &str) {
        let error = self.compile().unwrap_err();
        assert!(
            error.contains("robot.toml") && error.contains(field),
            "{error}"
        );
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(self.0.parent().unwrap());
    }
}

fn node<'a>(nodes: &'a mut [Value], name: &str) -> &'a mut Value {
    nodes.iter_mut().find(|n| n["name"] == name).unwrap()
}

#[test]
fn source_fingerprints_reject_a_stale_model_or_engineering_file() {
    let f = Fixture::new("sources");
    let baked = f.compile().unwrap();
    let reference = Robot::load(MK1, MaterialRegistry::reference()).unwrap();
    assert_eq!(reference.source_hashes(), f.load().unwrap().source_hashes());
    assert_eq!(
        fs::read(&baked).unwrap(),
        fs::read(Path::new(MK1).with_extension("resolved.json")).unwrap()
    );
    fs::write(&f.0, TOML.replace("95.0", "55.0")).unwrap();
    assert!(f.load().unwrap_err().contains("definition SHA-256 changed"));
    f.compile().unwrap();
    assert_eq!(f.load().unwrap().torque, 55.);
    f.edit(|nodes| node(nodes, "Sensor_LiDAR")["translation"] = json!([0., 0.58, 0.]));
    assert!(f.load().unwrap_err().contains("GLB SHA-256 changed"));
    f.compile().unwrap();
    assert_eq!(f.load().unwrap().lidar.translation.y, 0.58);
}

#[test]
fn malformed_exports_reject_bad_axes_duplicate_missing_and_conflicting_nodes() {
    let f = Fixture::new("axes");
    f.edit(|n| node(n, "Wheel_FL")["scale"] = json!([-1, 1, 1]));
    f.reject("Wheel_FL mirrored");
    f.edit(|n| node(n, "Wheel_RR")["rotation"] = json!([0, 1, 0, 0]));
    f.reject("Wheel_RR has a mirrored");
    f.edit(|n| node(n, "Axis_Forward")["translation"] = json!([0, 1.1, 0]));
    f.reject("Axis_Forward expected");
    f.edit(|n| node(n, "Sensor_Camera")["name"] = json!("Sensor_LiDAR"));
    f.reject("duplicate or cyclic GLB node Sensor_LiDAR");
    f.edit(|n| node(n, "Sensor_IMU")["name"] = json!("Unknown"));
    f.reject("missing node Sensor_IMU");
    f.edit(|n| node(n, "Frame_Left")["extras"] = json!({"material_id":"steel_a36"}));
    f.reject("Frame_Left.extras.material_id");
    f.edit(|n| node(n, "Frame_Right")["extras"] = json!({"part_id":"frame_left"}));
    f.reject("Frame_Right.extras.part_id");
    f.edit(|n| node(n, "Sensor_IMU")["translation"] = json!([0.1, 0, 0]));
    f.reject("mounts.imu");
}

#[test]
fn mount_parent_transform_is_applied_once_and_survives_round_trip() {
    let f = Fixture::new("parents");
    f.edit(|nodes| {
        let camera=nodes.iter().position(|n|n["name"]=="Sensor_Camera").unwrap();
        let parent=nodes.len();
        let children=node(nodes,"Chassis")["children"].as_array_mut().unwrap();
        children.retain(|v|*v!=camera);
        children.push(json!(parent));
        nodes.push(json!({"name":"Camera_Arm","translation":[0,0.1,-0.2],"rotation":[0,1,0,0],"children":[camera]}));
    });
    f.compile().unwrap();
    let camera = f.load().unwrap().camera;
    assert!(
        camera
            .translation
            .abs_diff_eq(Vec3::new(0., 0.54, 0.45), 1e-5)
    );
    assert!(camera.forward().z > 0.98 && camera.forward().y < 0.);
}

#[test]
fn invalid_engineering_fields_fail_even_with_a_mass_override() {
    let f = Fixture::new("parts");
    for (from, to, field) in [
        ("wall_m = 0.003", "wall_m = 0.020", "parts[0].wall_m"),
        ("mass_kg = 6.0", "mass_kg = 0.0", "wheel.mass_kg"),
        (
            "mass_override_kg = 88.0",
            "mass_override_kg = -1.0",
            "hull.mass_override_kg",
        ),
        ("84.64336", "-2.0", "parts[2].mass_kg"),
        ("Sensor_IMU", "Sensor_Camera", "duplicate body or mount"),
        ("0.32, 1.56", "inf, 1.56", "hull.size_m"),
        ("frame_right", "frame_left", "parts[1]"),
        ("95.0", "nan", "motor.torque_nm"),
        ("schema_version = 1", "schema_version = 2", "schema_version"),
    ] {
        fs::write(&f.0, TOML.replace(from, to)).unwrap();
        f.reject(field);
    }
}

#[test]
fn fixed_parts_replace_the_override_without_double_counting() {
    let f = Fixture::new("mass");
    fs::write(&f.0, TOML.replace("mass_override_kg = 88.0", "")).unwrap();
    f.compile().unwrap();
    let model = f.load().unwrap();
    let inertia = model.hull_inertia.unwrap();
    assert!((model.mass() - 112.).abs() < 1e-4);
    assert!((inertia.local_center_of_mass.y - 0.1 * 84.64336 / 88.).abs() < 1e-5);
    assert!(inertia.principal_inertia.min_element() > 0.);
}

#[test]
fn mk1_frame_trials_replace_both_rails_and_the_box_override_once() {
    use MaterialId::{Aluminum6061T6, Steel};
    let registry = MaterialRegistry::reference();
    let base = Robot::load(MK1, registry).unwrap();
    assert_eq!(
        base.frame_centers(),
        Some([-0.43 * Vec3::X, 0.43 * Vec3::X])
    );
    // Independent tube and equipment integrals in chassis axes. Shift the
    // rails at ±0.43 m and the equipment at Y = 0.1 m to their combined COM.
    let trials = [
        (Aluminum6061T6, 3, 112., [7.736494, 11.879871, 4.412636]),
        (Aluminum6061T6, 5, 113.93536, [8.070454, 12.55416, 4.788667]),
        (Steel, 3, 118.40248, [8.838919, 14.110899, 5.654612]),
        (Steel, 5, 124.02936, [9.801632, 16.07133, 6.739641]),
    ];
    let mut model = base.clone();
    for (material, wall, mass, diagonal) in trials {
        model = model.with_frame(material, wall, registry).unwrap();
        assert_eq!(model.source_hashes(), base.source_hashes());
        assert_eq!(model.anchors, base.anchors);
        assert_eq!(model.wheel_mass, 6.);
        assert!((model.mass() - mass).abs() < 2e-5);
        let hull = model.hull_inertia.unwrap();
        assert_eq!(hull.mass, model.hull_mass);
        let center = Vec3::Y * (0.1 * 84.64336 / (mass - 24.));
        assert!(hull.local_center_of_mass.abs_diff_eq(center, 1e-6));
        let tensor = hull.into_rapier().reconstruct_inertia_matrix();
        assert!(
            tensor.abs_diff_eq(Mat3::from_diagonal(diagonal.into()), 2e-5),
            "{tensor:?}"
        );
    }
    assert!(base.hull_inertia.is_none());
    assert_eq!(base.mass(), 112.);
}

#[test]
fn mk1_frame_trials_reject_other_rigs_and_unsupported_sections() {
    let registry = MaterialRegistry::reference();
    let mk1 = Robot::load(MK1, registry).unwrap();
    assert!(mk1.with_frame(MaterialId::Granite, 3, registry).is_err());
    assert!(mk1.with_frame(MaterialId::Steel, 4, registry).is_err());
    let other = Fixture::new("mk1-frame");
    fs::write(&other.0, TOML.replace("95.0", "60.0")).unwrap();
    other.compile().unwrap();
    let copy = other.load().unwrap();
    assert_eq!(copy.id(), mk1.id());
    for robot in [copy, Robot::default()] {
        assert!(robot.frame_centers().is_none());
        assert!(robot.with_frame(MaterialId::Steel, 3, registry).is_err());
    }
}

#[test]
fn shipped_robot_packages_reproduce() {
    use std::collections::BTreeMap;
    let materials = MaterialRegistry::reference();
    let mut hashes = BTreeMap::new();
    hashes.insert(
        crate::materials::REFERENCE_FILE.to_owned(),
        materials.sha256().to_owned(),
    );
    for dir in fs::read_dir("assets/robots").unwrap() {
        let dir = dir.unwrap();
        let ty = dir.file_type().unwrap();
        assert!(!ty.is_symlink());
        if !ty.is_dir() {
            continue;
        }
        let path = dir.path().join("robot.toml");
        let inputs = Inputs::read(&path).unwrap();
        let bytes = inputs.bake(materials).unwrap();
        assert_eq!(files::read(&inputs.path, RIG_BYTES).unwrap(), bytes);
        for (file, hash) in [
            (path.clone(), inputs.definition_sha256),
            (
                path.with_file_name(&inputs.definition.model),
                inputs.model_sha256,
            ),
            (path.with_extension("resolved.json"), sha256(&bytes)),
        ] {
            hashes.insert(file.to_str().unwrap().replace('\\', "/"), hash);
        }
        let loaded = Robot::load(path, materials).unwrap();
        assert_eq!(loaded.rig_sha256().unwrap(), sha256(&bytes));
    }
    let expected = hashes
        .into_iter()
        .map(|(name, hash)| format!("{hash}  {name}\n"))
        .collect::<String>();
    assert_eq!(REFERENCE.replace("\r\n", "\n"), expected);
}

#[test]
fn changing_only_a_cached_sensor_offset_cannot_change_physics() {
    let f = Fixture::new("rig");
    let path = f.compile().unwrap();
    let mut rig: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    rig["nodes"]["Sensor_LiDAR"]["position_m"][1] = json!(0.68);
    fs::write(&path, serde_json::to_vec(&rig).unwrap()).unwrap();
    assert!(f.load().unwrap_err().contains("rig differs from source"));
    f.compile().unwrap();
    assert_eq!(f.load().unwrap().lidar.translation.y, 0.48);
}

#[test]
fn file_budgets_are_checked_before_parsing_or_replacing_the_rig() {
    let f = Fixture::new("budgets");
    let rig = f.compile().unwrap();
    let previous = fs::read(&rig).unwrap();
    fs::File::create(f.glb())
        .unwrap()
        .set_len(GLB_BYTES as u64 + 1)
        .unwrap();
    f.reject("rover.glb: exceeds");
    assert_eq!(fs::read(&rig).unwrap(), previous);
    fs::write(f.glb(), MODEL).unwrap();
    fs::File::create(&rig)
        .unwrap()
        .set_len(RIG_BYTES as u64 + 1)
        .unwrap();
    assert!(
        f.load()
            .unwrap_err()
            .contains("robot.resolved.json: exceeds")
    );
    fs::write(&f.0, TOML.replace("rover.glb", "../rover.glb")).unwrap();
    f.reject("sibling");
    fs::File::create(&f.0)
        .unwrap()
        .set_len(256 * 1024 + 1)
        .unwrap();
    f.reject("byte limit");
}

#[cfg(unix)]
#[test]
fn package_symlinks_neither_read_nor_replace_a_different_file() {
    use std::os::unix::fs::symlink;
    let f = Fixture::new("links");
    let other = Fixture::new("outside");
    let rig = f.compile().unwrap();
    fs::remove_file(&rig).unwrap();
    symlink(&other.0, &rig).unwrap();
    f.reject("regular file");
    assert!(f.load().unwrap_err().contains("regular file"));
    assert_eq!(fs::read_to_string(&other.0).unwrap(), TOML);
    fs::remove_file(&rig).unwrap();
    fs::remove_file(f.glb()).unwrap();
    symlink(other.glb(), f.glb()).unwrap();
    f.reject("regular file");
    fs::remove_file(&f.0).unwrap();
    symlink(&other.0, &f.0).unwrap();
    f.reject("regular file");
}

#[test]
fn invalid_layout_and_expansion_are_rejected_before_geometry_is_collected() {
    let f = Fixture::new("layout");
    let mut bad_header = MODEL.to_vec();
    bad_header[8..12].copy_from_slice(&0u32.to_le_bytes());
    fs::write(f.glb(), bad_header).unwrap();
    f.reject("header length");
    f.edit_document(|g| g["meshes"][0]["primitives"][0]["attributes"]["POSITION"] = json!(9999));
    f.reject("accessor index");
    f.edit_document(|g| g["accessors"][0]["count"] = json!(0));
    f.reject("dense range");
    f.edit_document(|g| g["bufferViews"][0]["byteOffset"] = json!(u64::MAX));
    f.reject("dense range");
    f.edit_document(|g| {
        let p = g["meshes"]
            .as_array()
            .unwrap()
            .iter()
            .flat_map(|m| m["primitives"].as_array().unwrap())
            .max_by_key(|p| {
                g["accessors"][p["attributes"]["POSITION"].as_u64().unwrap() as usize]["count"]
                    .as_u64()
            })
            .unwrap()
            .clone();
        g["meshes"][0]["primitives"] = json!(vec![p; 400]);
    });
    f.reject("decoded");
    f.edit(|nodes| nodes[0]["name"] = json!("x".repeat(129)));
    f.reject("invalid name");
    f.edit(|nodes| nodes.resize(513, json!({"name": "extra"})));
    f.reject("nodes or child links");
    f.edit(|nodes| nodes.resize(400, json!({"name":"extra","mesh":0})));
    f.reject("primitive instances");
    f.edit(|nodes| {
        let first = nodes.len();
        node(nodes, "Chassis")["children"]
            .as_array_mut()
            .unwrap()
            .push(json!(first));
        for i in first..first + 32 {
            nodes.push(json!({"name":format!("new{i}"),"children":[i+1]}));
        }
        nodes.push(json!({"name":"leaf"}));
    });
    f.reject("32 levels");
}
