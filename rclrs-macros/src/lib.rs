//! Procedural macros for [rclrs](https://docs.rs/rclrs), the ROS 2 client library for Rust.
//!
//! Rust requires derive macros to be in a crate of their own. `rclrs` re-exports everything in
//! here, so depend on that crate rather than on this one.

use proc_macro::TokenStream;

mod errors;
mod options;
mod parameter_set;
mod parameter_variant;
mod variant_names;

/// Declares the fields of a struct as a group of ROS 2 parameters. On an enum, it declares the
/// fields of one of the variants.
///
/// This implements the trait `rclrs::ParameterSet`, which describes what a parameter set is. Use
/// `declare_parameters`, `retain_parameters` or `load_parameters` on a node to declare one.
///
/// # Attributes for the whole type
///
/// * `#[parameters(namespace = "drive")]`: declare the parameters under `drive`, as in
///   `drive.max_speed`. Without it they have no namespace, so that the type has the same shape as
///   the parameter file. It only applies to the set that is declared on the node. A nested set is
///   named after its field.
/// * `#[parameters(default = expr)]`: take the default value of each field from `expr`, which is a
///   value of the type itself, such as `Self::default()`. A field that has a
///   `#[param(default = ...)]` of its own keeps that one.
/// * `#[parameters(handles = MyHandles)]`: the name of the generated struct with the parameter
///   handles. By default this is the name of the type followed by `Params`. Its fields are as
///   visible as the ones of the struct.
///
/// # Enums
///
/// A read-only string parameter says which variant is used, and only the parameters of that variant
/// are declared. A variant can have named fields, a single other parameter set as in
/// `Camera(CameraConfig)`, or nothing.
///
/// * `#[parameters(tag = "kind")]` on the enum: the name of that string parameter. By default this
///   is `type`. No other parameter of the set can have the same name. That includes the parameters
///   of a set inside a variant, for which the declaration fails when the node runs.
/// * `#[parameters(rename_all = "snake_case")]` on the enum: how to write the names of the
///   variants. The choices are `snake_case`, `kebab-case`, `lowercase`, `UPPERCASE` and
///   `SCREAMING_SNAKE_CASE`. Without it the names are the ones in Rust.
/// * `#[param(rename = "name")]` on a variant: the exact name of that variant.
///
/// Names like `on`, `off`, `yes` and `no` need quotes in a parameter file, as in `type: "off"`.
/// Without them they are booleans in YAML.
///
/// The doc comment of the enum is the description of the string parameter. The struct with the
/// handles has a field `tag` for that parameter, and a field `variant` that is an enum with the
/// handles of each variant. That enum is called `SensorConfigVariantParams` for an enum
/// `SensorConfig`, or `MyHandlesVariant` with `handles = MyHandles`.
///
/// # Maps
///
/// A `BTreeMap<String, T>` or `HashMap<String, T>`, where `T` is another parameter set, declares
/// that set once for each name that the parameter file has under the field. The documentation of
/// `rclrs::ParameterSet` has an example.
///
/// The only options for such a field are `default`, `rename` and `skip`. An entry in the default
/// value is declared even if the parameter file does not have it.
///
/// # Field attributes
///
/// These describe the parameter:
///
/// * `#[param(default = expr)]`: the default value, in the type of the field. String and array
///   literals are converted, so `["a", "b"]` works for a `Vec<String>`.
/// * `#[param(range = 0.0..=10.0, step = 0.5)]`: the values that are valid, as a Rust range. The
///   step is optional. A range in ROS 2 includes both of its ends, so `0..10` is stored as `0..=9`
///   and `0.0..10.0` does not compile.
/// * `#[param(read_only)]`: the parameter keeps its initial value.
/// * `#[param(description = "...")]`: the description that `ros2 param describe` shows. By default
///   this is the doc comment of the field.
/// * `#[param(constraints = "...")]`: describes in words which values are valid. It is only shown,
///   not enforced. By default this is the text that belongs to the type of the field.
/// * `#[param(rename = "name")]`: the name of the parameter in ROS 2, if it is not the name of the
///   field.
/// * `#[param(convert = expr)]`: a `ParameterConversion`, which says how the value is stored in
///   ROS 2. This is for a type that cannot implement `ParameterVariant`, such as one from another
///   crate. A `range` is then in the units that are stored.
///
/// These are functions that rclrs calls:
///
/// * `#[param(validate = expr)]`: `fn(&T) -> Result<(), String>`, which can refuse a value before
///   it is set.
/// * `#[param(on_change = expr)]`: `fn(&T)`, or `fn(Option<&T>)` for an `Option` field, which runs
///   after a value was set. Calling `on_change` on the handle replaces it.
/// * `#[param(discriminate = expr)]`: chooses the initial value from the ones that are available.
///
/// These decide which values the declaration takes into account:
///
/// * `#[param(ignore_override)]`: ignore a value from the command line or a parameter file.
/// * `#[param(discard_mismatching_prior_value)]`: ignore a value that was set before the
///   declaration if the parameter cannot have it, instead of failing.
///
/// These are for fields that are not a single parameter:
///
/// * `#[param(flatten)]`: declare the parameters of a nested set without the name of the field in
///   front.
/// * `#[param(skip)]`: the field is not a parameter. It gets its `Default` value.
#[proc_macro_derive(ParameterSet, attributes(parameters, param))]
pub fn derive_parameter_set(input: TokenStream) -> TokenStream {
    let input = syn::parse_macro_input!(input as syn::DeriveInput);

    match parameter_set::expand(&input) {
        Ok(tokens) => tokens.into(),
        Err(err) => err.to_compile_error().into(),
    }
}

/// Stores a type of your own as the value of a single ROS 2 parameter.
///
/// ROS 2 has nine types for a parameter: a boolean, an integer, a double, a string, an array of
/// each of those, and an array of bytes. This implements the trait `rclrs::ParameterVariant`, which
/// says as which of them the type is stored, and converts in both directions. The type can then be
/// declared on a node, and it can be a field of a `rclrs::ParameterSet`. It also has to implement
/// [`Clone`].
///
/// A derive only works for a type of your own. For one from another crate, use a
/// `rclrs::ParameterConversion`.
///
/// There are three ways to store a type.
///
/// # An enum without data
///
/// It is stored as a string, with the name of the variant. In a parameter file that looks like
/// `mode: velocity`. ROS 2 refuses any other string, and `ros2 param describe` lists the names.
///
/// * `#[parameter(rename_all = "snake_case")]` on the enum: how to write the names. The choices are
///   `snake_case`, `kebab-case`, `lowercase`, `UPPERCASE` and `SCREAMING_SNAKE_CASE`. Without it
///   the names are the ones in Rust.
/// * `#[parameter(rename = "name")]` on a variant: the exact name of that variant.
///
/// Names like `on`, `off`, `yes` and `no` need quotes in a parameter file, as in `mode: "off"`.
/// Without them they are booleans in YAML.
///
/// # A struct around a single value
///
/// With `#[parameter(transparent)]` it is stored in the same way as the value inside. This is
/// useful for units, such as `struct Meters(f64)`. A range is in the type of the value inside, so
/// it is written as `0.0..=10.0` and not as `Meters(0.0)..=Meters(10.0)`.
///
/// # A type with a text form
///
/// With `#[parameter(from_str)]` it is stored as a string. The type has to implement
/// [`Display`](std::fmt::Display) to write the string and [`FromStr`](std::str::FromStr) to read
/// it. If `FromStr` fails, its error is what a user sees as the reason that their value was
/// refused.
#[proc_macro_derive(ParameterVariant, attributes(parameter))]
pub fn derive_parameter_variant(input: TokenStream) -> TokenStream {
    let input = syn::parse_macro_input!(input as syn::DeriveInput);

    match parameter_variant::expand(&input) {
        Ok(tokens) => tokens.into(),
        Err(err) => err.to_compile_error().into(),
    }
}
