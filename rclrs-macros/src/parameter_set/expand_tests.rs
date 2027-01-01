//! Tests for what the derive macro accepts and, more importantly, what it says about what it
//! rejects.
//!
//! These call `expand` directly rather than compiling generated code, so the messages asserted
//! here are exactly the ones the macro produces, independently of how any particular rustc
//! version chooses to render a failed trait bound. The generated code itself is exercised by the
//! tests in `rclrs`.

use super::expand;
use syn::DeriveInput;

/// The messages the macro reports for `input`, in the order it reports them.
fn errors(input: &str) -> Vec<String> {
    let parsed: DeriveInput = syn::parse_str(input).expect("test input should parse");
    match expand(&parsed) {
        Ok(_) => Vec::new(),
        Err(error) => error.into_iter().map(|e| e.to_string()).collect(),
    }
}

/// Asserts that `input` is rejected with a single message containing each of `expected`.
#[track_caller]
fn rejected_with(input: &str, expected: &[&str]) {
    let errors = errors(input);
    assert_eq!(
        errors.len(),
        1,
        "expected exactly one error, got {errors:#?}"
    );
    for fragment in expected {
        assert!(
            errors[0].contains(fragment),
            "message should mention {fragment:?}, but was: {}",
            errors[0]
        );
    }
}

/// Asserts that `input` is accepted, and returns the code generated from it.
#[track_caller]
fn accepted(input: &str) -> String {
    let parsed: DeriveInput = syn::parse_str(input).expect("test input should parse");
    match expand(&parsed) {
        Ok(tokens) => tokens.to_string(),
        Err(error) => panic!(
            "should have been accepted: {:#?}",
            error.into_iter().map(|e| e.to_string()).collect::<Vec<_>>()
        ),
    }
}

#[test]
fn test_accepts_a_well_formed_set() {
    accepted(
        r#"
        struct DriveConfig {
            /// Maximum speed.
            #[param(default = 1.5, range = 0.0..=10.0)]
            max_speed: f64,
            #[param(default = ["a", "b"])]
            wheels: Vec<String>,
            #[param(convert = seconds())]
            watchdog: Option<Duration>,
            #[param(read_only)]
            device: PathBuf,
            limits: Limits,
            #[param(flatten)]
            extra: Extra,
            #[param(skip)]
            cache: Cache,
        }
        "#,
    );
}

#[test]
fn test_generated_code_names_the_handles_struct() {
    let parsed: DeriveInput = syn::parse_str("struct DriveConfig { speed: f64 }").unwrap();
    let generated = expand(&parsed).unwrap().to_string();
    assert!(
        generated.contains("struct DriveConfigParams"),
        "{generated}"
    );

    let parsed: DeriveInput =
        syn::parse_str("#[parameters(handles = DriveHandles)] struct DriveConfig { speed: f64 }")
            .unwrap();
    let generated = expand(&parsed).unwrap().to_string();
    assert!(generated.contains("struct DriveHandles"), "{generated}");
}

#[test]
fn test_rejects_integers_wider_than_a_parameter() {
    rejected_with(
        "struct C { count: u64 }",
        &["`u64` cannot be a ROS 2 parameter", "Use `i64`"],
    );
    rejected_with("struct C { count: usize }", &["`usize`", "`u32`"]);
    rejected_with(
        "struct C { count: isize }",
        &["depends on the platform", "`i64`"],
    );
    rejected_with("struct C { count: i128 }", &["`i128`"]);
    rejected_with("struct C { letter: char }", &["`char`", "`String`"]);
}

#[test]
fn test_rejects_duration_because_the_unit_would_be_implicit() {
    rejected_with("struct C { timeout: Duration }", &["unit", "convert"]);
    rejected_with("struct C { timeout: std::time::Duration }", &["convert"]);
}

#[test]
fn test_rejects_references() {
    rejected_with(
        "struct C { name: &'static str }",
        &["reference", "`String`"],
    );
    rejected_with("struct C { path: &'static Path }", &["`PathBuf`"]);
    rejected_with("struct C { name: Option<&'static str> }", &["`String`"]);
}

#[test]
fn test_rejects_sequences_of_things_ros_has_no_array_type_for() {
    rejected_with(
        "struct C { sensors: Vec<SensorConfig> }",
        &["Vec<SensorConfig>", "no ROS 2 representation"],
    );
    rejected_with(
        "struct C { sensors: Option<Vec<SensorConfig>> }",
        &["Vec<SensorConfig>", "no ROS 2 representation"],
    );
}

#[test]
fn test_rejects_a_map_of_plain_values() {
    rejected_with(
        "struct C { extra: HashMap<String, String> }",
        &["no map parameter type", "#[derive(ParameterSet)]"],
    );
    rejected_with(
        "struct C { extra: Option<HashMap<String, String>> }",
        &["no map parameter type"],
    );
    rejected_with(
        "struct C { extra: BTreeMap<String, Vec<SensorConfig>> }",
        &["no map parameter type"],
    );
    rejected_with(
        "struct C { extra: BTreeMap<String, Option<SensorConfig>> }",
        &["no map parameter type"],
    );
}

#[test]
fn test_rejects_a_map_of_sets_in_the_wrong_place() {
    rejected_with(
        "struct C { sensors: HashMap<i64, SensorConfig> }",
        &["have to be `String`"],
    );
    rejected_with(
        "struct C { sensors: Option<HashMap<String, SensorConfig>> }",
        &["Remove the `Option`"],
    );
    rejected_with(
        "enum C { Sensors(HashMap<String, SensorConfig>), Disabled }",
        &["variant with a named field"],
    );
}

/// The macro only knows the text of a type, so it has to accept what may be an alias.
#[test]
fn test_accepts_a_map_of_sets() {
    accepted("struct C { sensors: BTreeMap<String, SensorConfig> }");
    accepted("struct C { sensors: std::collections::HashMap<Name, SensorConfig, Hasher> }");
}

#[test]
fn test_rejects_nested_option() {
    rejected_with(
        "struct C { speed: Option<Option<f64>> }",
        &["nested `Option`"],
    );
}

/// A type the macro does not recognise is passed through: it may be a nested set, a user-defined
/// parameter type, or a type alias, and only trait resolution can tell.
#[test]
fn test_accepts_types_it_does_not_recognise() {
    accepted("struct C { limits: Limits }");
    accepted("struct C { mode: ControlMode }");
    accepted("struct C { mode: Option<ControlMode> }");
    accepted("struct C { speed: Speed }");
    accepted("struct C { limits: my_crate::config::Limits }");
    // These only have the same name as a type from `std`
    accepted("struct C { path: planner::Path }");
    accepted("struct C { timeout: chrono::Duration }");
    accepted("struct C { name: Arc<str> }");
}

#[test]
fn test_rejects_read_only_optional() {
    rejected_with(
        "struct C { #[param(read_only)] speed: Option<f64> }",
        &["`read_only` cannot be combined with `Option`"],
    );
    rejected_with(
        "struct C { #[param(read_only, convert = seconds())] timeout: Option<Duration> }",
        &["`read_only` cannot be combined with `Option`"],
    );
}

#[test]
fn test_rejects_an_option_that_is_given_twice() {
    rejected_with(
        "struct C { #[param(default = 1.0)] #[param(default = 2.0)] speed: f64 }",
        &["`default` is given more than once"],
    );
    rejected_with(
        r#"#[parameters(namespace = "a", namespace = "b")] struct C { speed: f64 }"#,
        &["`namespace` is given more than once"],
    );
}

#[test]
fn test_rejects_on_change_on_a_read_only_parameter() {
    rejected_with(
        "struct C { #[param(read_only, on_change = f)] speed: f64 }",
        &["`on_change`", "read_only", "never changes"],
    );
}

// A read-only parameter is declared once and never set again, but its one value can still come
// from a parameter file or the command line, so it is worth checking.
#[test]
fn test_accepts_validate_on_a_read_only_parameter() {
    accepted("struct C { #[param(read_only, validate = f)] speed: f64 }");
}

/// Whether an unrecognised type accepts a range is decided by its `ParameterVariant::Range` and
/// not here, so the macro passes it through. A newtype over a number is the case that matters.
#[test]
fn test_accepts_a_range_on_an_unrecognised_type() {
    accepted("struct C { #[param(range = 0.0..=10.0)] depth: Meters }");
}

#[test]
fn test_rejects_a_range_on_a_non_numeric_parameter() {
    rejected_with(
        r#"struct C { #[param(range = 0..=1)] name: String }"#,
        &["range applies only to numeric parameters"],
    );
}

/// A `convert`ed field's range is in the units the conversion stores, which the field's type says
/// nothing about, so the macro has no grounds to judge it.
#[test]
fn test_accepts_a_range_on_a_converted_field_of_any_type() {
    accepted(r#"struct C { #[param(convert = c(), range = 0..=10)] name: String }"#);
    accepted("struct C { #[param(convert = c(), range = 0..=10)] raw: Vec<u8> }");
}

/// Every sequence gets the message about a range constraining one value, not the one about the
/// type not being numeric. `Vec<i64>` and `Vec<u16>` are recognised by different routes and used
/// to disagree.
#[test]
fn test_rejects_a_range_on_an_array() {
    for item in ["u16", "i64", "f64", "bool", "String", "u8"] {
        rejected_with(
            &format!("struct C {{ #[param(range = 0..=100)] v: Vec<{item}> }}"),
            &["constrains a single value", "cannot be given for an array"],
        );
    }
    rejected_with(
        "struct C { #[param(range = 0..=100)] ports: Option<Vec<u16>> }",
        &["cannot be given for an array"],
    );
    rejected_with(
        "struct C { #[param(range = 0..=100)] ports: Arc<[i64]> }",
        &["cannot be given for an array"],
    );
}

/// Every scalar parameter type has a `Vec` form.
#[test]
fn test_accepts_arrays_of_every_scalar_type() {
    for item in [
        "bool", "i64", "f64", "f32", "i8", "i16", "i32", "u8", "u16", "u32", "String", "PathBuf",
    ] {
        accepted(&format!("struct C {{ field: Vec<{item}> }}"));
        accepted(&format!("struct C {{ field: Option<Vec<{item}>> }}"));
    }
}

/// The parameter builder decides which ranges it accepts, so the macro lets all of them through.
#[test]
fn test_a_range_is_passed_through() {
    accepted("struct C { #[param(range = 0..10)] count: i64 }");
    accepted("struct C { #[param(range = 0..10, step = 2)] count: i64 }");
    accepted("struct C { #[param(range = ..)] speed: f64 }");
    accepted("struct C { #[param(convert = millis(), range = 0..10)] timeout: Duration }");
}

#[test]
fn test_rejects_a_step_without_a_range() {
    rejected_with(
        "struct C { #[param(step = 5)] speed: i64 }",
        &["`step` describes the values within a range, so it needs a `range`"],
    );
}

/// `flatten` on a single parameter is left to `DeclareFlattened`, whose `on_unimplemented` names
/// the field, labels it "not a parameter set" and explains what `flatten` is for.
#[test]
fn test_accepts_flatten_on_a_single_parameter() {
    accepted("struct C { #[param(flatten)] speed: f64 }");
}

#[test]
fn test_rejects_renaming_a_flattened_set() {
    rejected_with(
        r#"struct C { #[param(flatten, rename = "x")] limits: Limits }"#,
        &["no name of its own"],
    );
}

#[test]
fn test_rejects_options_on_a_skipped_field() {
    rejected_with(
        "struct C { #[param(skip, default = 1.0)] cache: Cache }",
        &["no effect on a `skip`ped field"],
    );
}

#[test]
fn test_rejects_two_fields_declaring_the_same_parameter() {
    rejected_with(
        r#"
        struct C {
            #[param(rename = "speed")]
            max_speed: f64,
            speed: f64,
        }
        "#,
        &["already declares a parameter called `speed`"],
    );
}

/// The attributes people could intuitively reach for. Reporting an error that explains what to do
/// instead is friendlier than reporting them as unknown.
#[test]
fn test_rejects_intuitive_attributes() {
    rejected_with(
        "struct C { #[param(mandatory)] speed: f64 }",
        &["not needed", "`Option`"],
    );
    rejected_with(
        "struct C { #[param(nested)] limits: Limits }",
        &["not needed", "declared as one automatically"],
    );
}

#[test]
fn test_reports_unknown_options() {
    rejected_with(
        "struct C { #[param(colour = \"red\")] speed: f64 }",
        &["unknown `param` option `colour`"],
    );
    rejected_with(
        "#[parameters(prefix = \"x\")] struct C { speed: f64 }",
        &["unknown `parameters` option `prefix`"],
    );
}

#[test]
fn test_rejects_shapes_that_cannot_describe_parameters() {
    rejected_with("struct C(f64);", &["requires named fields"]);
    rejected_with("struct C;", &["at least one field"]);
    rejected_with(
        r#"struct C { #[param(rename = "")] a: f64 }"#,
        &["cannot be empty"],
    );
    rejected_with("union C { a: f64 }", &["cannot be derived for a union"]);
    rejected_with(
        "struct C<T> { speed: T }",
        &["generic", "known when the type is defined"],
    );
}

/// Several mistakes are reported together, rather than one compile at a time.
#[test]
fn test_reports_every_problem_at_once() {
    let errors = errors(
        r#"
        struct C {
            count: u64,
            timeout: Duration,
            #[param(read_only)]
            speed: Option<f64>,
        }
        "#,
    );
    assert_eq!(errors.len(), 3, "{errors:#?}");
}

#[test]
fn test_accepts_an_enum_of_variants_carrying_parameters() {
    let generated = accepted(
        r#"
        #[parameters(rename_all = "snake_case")]
        enum SensorConfig {
            Lidar {
                #[param(default = 30, range = 1..=100)]
                rate: i64,
            },
            Camera(CameraConfig),
            Disabled,
        }
        "#,
    );
    // A struct with the tag, and an enum for the handles of the variants
    assert!(
        generated.contains("struct SensorConfigParams"),
        "{generated}"
    );
    assert!(
        generated.contains("enum SensorConfigVariantParams"),
        "{generated}"
    );
    assert!(
        generated.contains(r#""lidar" , "camera" , "disabled""#),
        "{generated}"
    );
    assert!(generated.contains("\"type\""), "{generated}");
}

#[test]
fn test_the_tag_parameter_can_be_named() {
    let generated = accepted(
        r#"
        #[parameters(tag = "kind")]
        enum SensorConfig { Lidar { rate: i64 }, Disabled }
        "#,
    );
    assert!(generated.contains("\"kind\""), "{generated}");
}

#[test]
fn test_a_variant_can_set_its_own_tag_value() {
    let generated = accepted(
        r#"
        enum SensorConfig {
            #[param(rename = "2d_lidar")]
            Lidar { rate: i64 },
            Disabled,
        }
        "#,
    );
    assert!(generated.contains("2d_lidar"), "{generated}");
}

/// An enum whose variants carry nothing is a single value, and there is a derive for that.
#[test]
fn test_redirects_a_plain_enum_to_parameter_variant() {
    rejected_with(
        "enum ControlMode { Velocity, Position }",
        &["single value", "Derive `ParameterVariant`"],
    );
}

#[test]
fn test_rejects_a_variant_holding_a_single_value() {
    rejected_with(
        "enum SensorConfig { Timeout(f64), Disabled }",
        &["no name for its parameter", "variant with named fields"],
    );
}

#[test]
fn test_rejects_a_variant_holding_several_values() {
    rejected_with(
        "enum SensorConfig { Lidar(f64, f64), Disabled }",
        &["named fields", "a single other parameter set"],
    );
}

#[test]
fn test_rejects_a_field_colliding_with_the_tag() {
    rejected_with(
        "enum SensorConfig { Lidar { r#type: i64 }, Disabled }",
        &["already the parameter that says which variant is used"],
    );
}

#[test]
fn test_rejects_two_variants_with_the_same_tag_value() {
    rejected_with(
        r#"
        enum SensorConfig {
            Lidar { rate: i64 },
            #[param(rename = "Lidar")]
            Laser { rate: i64 },
        }
        "#,
        &["`Lidar` is already stored as `Lidar`"],
    );
}

#[test]
fn test_rejects_parameter_options_on_a_variant() {
    rejected_with(
        "enum SensorConfig { #[param(default = 1.0)] Lidar { rate: i64 }, Disabled }",
        &["`default` is not an option for a variant"],
    );
    rejected_with(
        "enum SensorConfig { Camera(#[param(default = 1)] CameraConfig), Disabled }",
        &["cannot have options"],
    );
}

#[test]
fn test_rejects_enum_only_options_on_a_struct() {
    rejected_with(
        r#"#[parameters(tag = "type")] struct C { speed: f64 }"#,
        &["`tag`", "no meaning for a struct"],
    );
    rejected_with(
        r#"#[parameters(rename_all = "snake_case")] struct C { speed: f64 }"#,
        &["`rename_all`", "no meaning for a struct"],
    );
}
