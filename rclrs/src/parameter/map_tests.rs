//! Tests for a map in a [`ParameterSet`], whose entries are named by the parameter file.

use std::collections::{BTreeMap, HashMap};

use crate::{parameter::test_support::node_with_parameter_file, *};

/// Settings for one sensor.
#[derive(ParameterSet, Debug, PartialEq)]
struct SensorConfig {
    /// Measurements per second.
    #[param(default = 30, range = 1..=100)]
    rate: i64,

    /// The frame that the measurements are in.
    #[param(default = "base_link")]
    frame_id: String,
}

/// A node with any number of sensors.
#[derive(ParameterSet, Debug, PartialEq)]
struct SensorHub {
    sensors: BTreeMap<String, SensorConfig>,
}

fn sensor(rate: i64, frame_id: &str) -> SensorConfig {
    SensorConfig {
        rate,
        frame_id: frame_id.to_string(),
    }
}

fn test_node(name: &str) -> Node {
    Context::default()
        .create_basic_executor()
        .create_node(name)
        .unwrap()
}

/// Only the groups below `sensors` are entries. `count` is a single parameter, and `sensors_extra`
/// only starts with the same letters.
#[test]
fn test_the_parameter_file_names_the_entries() {
    let node = node_with_parameter_file(
        "sensor_hub",
        r#"
/sensor_hub:
  ros__parameters:
    sensors:
      count: 2
      front:
        rate: 40
      rear:
        rate: 10
        frame_id: rear_mount
    sensors_extra:
      other:
        rate: 1
"#,
    );

    let params = node.declare_parameters::<SensorHub>().unwrap();
    assert_eq!(
        params.snapshot().sensors,
        BTreeMap::from([
            ("front".to_string(), sensor(40, "base_link")),
            ("rear".to_string(), sensor(10, "rear_mount")),
        ])
    );

    // The parameters of an entry are like any other
    let rate = &params.sensors["front"].rate;
    rate.set(50).unwrap();
    assert!(rate.set(500).is_err());

    assert_eq!(
        node.use_undeclared_parameters().get("sensors.front.rate"),
        Some(50)
    );
}

#[test]
fn test_a_map_without_entries_is_empty() {
    let node = test_node("sensor_hub_empty");

    let config: SensorHub = node.load_parameters().unwrap();
    assert!(config.sensors.is_empty());
}

/// The same with a `HashMap`, and with entries in the default value.
#[derive(ParameterSet)]
struct DefaultedHub {
    #[param(default = [("builtin".to_string(), sensor(5, "builtin_frame"))].into())]
    sensors: HashMap<String, SensorConfig>,
}

#[test]
fn test_a_parameter_file_adds_to_the_default_entries() {
    let node = node_with_parameter_file(
        "defaulted_hub",
        r#"
/defaulted_hub:
  ros__parameters:
    sensors:
      builtin:
        rate: 50
      extra:
        rate: 20
"#,
    );

    // An entry of the default keeps the values that are not in the file
    let config: DefaultedHub = node.load_parameters().unwrap();
    assert_eq!(
        config.sensors,
        HashMap::from([
            ("builtin".to_string(), sensor(50, "builtin_frame")),
            ("extra".to_string(), sensor(20, "base_link")),
        ])
    );
}

/// The names of the parameters have dots between their parts, so a key cannot have one.
#[test]
fn test_a_default_key_has_to_be_a_single_name() {
    for key in ["front.left", ""] {
        let node = test_node("invalid_key");
        let default = SensorHub {
            sensors: BTreeMap::from([
                ("a_valid_key".to_string(), sensor(1, "a")),
                (key.to_string(), sensor(2, "b")),
            ]),
        };

        let result = <SensorHub as ParameterSet>::declare(&node, "", Some(default));
        let error = result.err().unwrap();
        assert_eq!(error.name, "sensors");
        assert_eq!(error.source, DeclarationError::InvalidMapKey(key.into()));
    }
}

/// A sensor whose rate has to be in the parameter file.
#[derive(ParameterSet)]
#[allow(dead_code)]
struct RequiredSensor {
    rate: i64,
}

#[derive(ParameterSet)]
#[allow(dead_code)]
struct RequiredHub {
    sensors: BTreeMap<String, RequiredSensor>,
}

#[test]
fn test_an_error_names_the_entry() {
    let node = node_with_parameter_file(
        "required_hub",
        r#"
/required_hub:
  ros__parameters:
    sensors:
      front:
        frame_id: x
"#,
    );

    let error = node.declare_parameters::<RequiredHub>().err().unwrap();
    assert_eq!(error.name, "sensors.front.rate");
    assert_eq!(error.source, DeclarationError::NoValueAvailable);
}

/// One device, which can be of several kinds.
#[derive(ParameterSet, Debug, PartialEq)]
#[parameters(rename_all = "snake_case")]
enum DeviceConfig {
    Lidar {
        #[param(default = 30)]
        rate: i64,
    },
    Camera {
        #[param(default = 1920)]
        width: u32,
    },
}

#[derive(ParameterSet, Debug, PartialEq)]
struct DeviceHub {
    devices: BTreeMap<String, DeviceConfig>,
}

#[test]
fn test_the_entries_can_be_of_different_kinds() {
    let node = node_with_parameter_file(
        "device_hub",
        r#"
/device_hub:
  ros__parameters:
    devices:
      front:
        type: lidar
        rate: 40
      rear:
        type: camera
"#,
    );

    let config: DeviceHub = node.load_parameters().unwrap();
    assert_eq!(
        config.devices,
        BTreeMap::from([
            ("front".to_string(), DeviceConfig::Lidar { rate: 40 }),
            ("rear".to_string(), DeviceConfig::Camera { width: 1920 }),
        ])
    );
}
