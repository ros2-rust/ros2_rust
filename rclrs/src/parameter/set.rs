//! Declaring a group of parameters from a Rust struct or enum.
//!
//! A [`ParameterSet`] is a type whose fields are parameters. This module has the traits behind it.
//! `#[derive(ParameterSet)]`, from the crate `rclrs-macros`, implements them for a type of the
//! user.
//!
//! There are always two types. The user writes the one with plain values, and the derive adds one
//! with the parameter handles, which implements [`ParameterSetHandles`].
//!
//! A macro only sees the text of a type, so it cannot know whether a field is a single parameter or
//! a nested set. [`DeclareField`] solves that. The derive writes the same code for each field, and
//! the compiler picks the implementation that belongs to the type.
//!
//! The derive writes its code in the crate of the user, so everything it uses has to be public.
//! What is not meant to be used by hand is hidden from the documentation.

use std::{
    collections::{BTreeMap, HashMap},
    hash::BuildHasher,
    path::PathBuf,
    sync::Arc,
};

use crate::{
    AvailableValues, DeclarationError, NodeState, OptionalParameter, ParameterBuilder,
    ParameterValue, ParameterVariant, ReadOnlyParameter,
};

/// A Rust type that describes a group of ROS 2 parameters.
///
/// Implement it with `#[derive(ParameterSet)]`, usually on a struct. The fields hold plain values,
/// and the names of the fields are the names of the parameters. A field can also be another
/// parameter set. In ROS 2 the names of its parameters then start with the name of the field and a
/// dot. That gives the struct the same shape as the YAML file that configures the node.
///
/// An enum is for a choice between several groups, see [below](#a-choice-between-groups). A map is
/// for groups whose names are chosen in the parameter file, see [below](#a-group-for-each-name).
///
/// There are three ways to declare a set:
///
/// * [`load_parameters`] returns the values. This is for a node that reads its configuration once.
/// * [`retain_parameters`] returns handles, and the node keeps the parameters declared. This is for
///   a node that also reacts to changes.
/// * [`declare_parameters`] returns handles that own the parameters. They are undeclared when the
///   handles are dropped.
///
/// The derive macro documents the attributes that configure a field.
///
/// [`load_parameters`]: NodeState::load_parameters
/// [`retain_parameters`]: NodeState::retain_parameters
/// [`declare_parameters`]: NodeState::declare_parameters
///
/// # Example
///
/// ```
/// use rclrs::*;
///
/// /// Configuration of a robot that drives on two wheels.
/// #[derive(ParameterSet, Debug)]
/// struct DriveConfig {
///     /// Maximum forward speed in m/s.
///     #[param(default = 1.5, range = 0.0..=10.0)]
///     max_speed: f64,
///
///     /// Names of the wheel joints.
///     #[param(default = ["left_wheel", "right_wheel"])]
///     wheels: Vec<String>,
///
///     /// Name of the camera, if there is one.
///     camera: Option<String>,
///
///     /// Safety limits.
///     limits: Limits,
/// }
///
/// #[derive(ParameterSet, Debug)]
/// struct Limits {
///     /// Maximum motor force in N.
///     #[param(default = 100.0)]
///     max_force: f64,
/// }
///
/// let executor = Context::default().create_basic_executor();
/// let node = executor.create_node("drive_controller")?;
///
/// // Declares max_speed, wheels, camera and limits.max_force
/// let config: DriveConfig = node.load_parameters()?;
/// assert_eq!(config.limits.max_force, 100.0);
/// # Ok::<(), RclrsError>(())
/// ```
///
/// This parameter file sets two of them. The others get their default value:
///
/// ```yaml
/// drive_controller:
///   ros__parameters:
///     max_speed: 2.0
///     limits:
///       max_force: 80.0
/// ```
///
/// # A choice between groups
///
/// Some configurations are one of several things, and each needs other parameters. That is an enum:
///
/// ```
/// use rclrs::*;
///
/// #[derive(ParameterSet, Debug, PartialEq)]
/// #[parameters(default = Self::Disabled, rename_all = "snake_case")]
/// enum SensorConfig {
///     Lidar {
///         /// Scans per second.
///         #[param(default = 30)]
///         rate: i64,
///     },
///     Camera(CameraConfig),
///     Disabled,
/// }
///
/// #[derive(ParameterSet, Debug, PartialEq)]
/// struct CameraConfig {
///     topic: String,
/// }
///
/// let executor = Context::default().create_basic_executor();
/// let node = executor.create_node("sensor")?;
///
/// let config: SensorConfig = node.load_parameters()?;
/// assert_eq!(config, SensorConfig::Disabled);
/// # Ok::<(), RclrsError>(())
/// ```
///
/// A string parameter called `type` says which variant is used. Only the parameters of that variant
/// are declared, right next to it:
///
/// ```yaml
/// sensor:
///   ros__parameters:
///     type: lidar
///     rate: 20
/// ```
///
/// The type is read-only, since it decides which parameters there are. Choosing another variant
/// means restarting the node. If the parameter file sets parameters of another variant, they are
/// ignored.
///
/// # A group for each name
///
/// Some nodes manage several of the same thing, such as the sensors of a robot. How many there are
/// and what they are called is up to the person who configures the node. That is a map from a name
/// to another parameter set:
///
/// ```
/// use rclrs::*;
/// use std::collections::BTreeMap;
///
/// #[derive(ParameterSet, Debug)]
/// struct SensorHub {
///     /// The sensors, by name.
///     sensors: BTreeMap<String, SensorConfig>,
/// }
///
/// #[derive(ParameterSet, Debug)]
/// struct SensorConfig {
///     /// Measurements per second.
///     #[param(default = 30)]
///     rate: i64,
/// }
///
/// let executor = Context::default().create_basic_executor();
///
/// // The same as a parameter file with a value for sensors.front.rate
/// let arguments = ["--ros-args", "-p", "sensors.front.rate:=20"];
/// let node = executor.create_node("sensor_hub".arguments(arguments))?;
///
/// let config: SensorHub = node.load_parameters()?;
/// assert_eq!(config.sensors["front"].rate, 20);
/// # Ok::<(), RclrsError>(())
/// ```
///
/// This parameter file gives the map two entries, `front` and `rear`:
///
/// ```yaml
/// sensor_hub:
///   ros__parameters:
///     sensors:
///       front:
///         rate: 20
///       rear:
///         rate: 10
/// ```
///
/// The type can be a [`BTreeMap`] or a [`HashMap`], with a [`String`] as the key. The entries are
/// found when the set is declared. After that, none are added or removed:
///
/// * An entry exists if the parameter file or the command line has a value for at least one
///   parameter below its name. A value that was set by name before the declaration does not count.
///   Do not write an empty `front: {}`. The YAML parser of ROS 2 does not support an empty group,
///   so creating the node can fail, or the parameters after it can get wrong names.
/// * The entries of the default value also exist. The parameter file can change their values and
///   add other entries, but it cannot remove them. The default can come from any of the places in
///   [`declare`](Self::declare), and the first one that exists supplies all of these entries.
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not a parameter set",
    label = "not a parameter set",
    note = "a parameter set is a group of parameters. Add `#[derive(ParameterSet)]` to a struct or \
            an enum to make it one",
    note = "the values of a map have to be parameter sets too, because each entry is a group of \
            parameters"
)]
pub trait ParameterSet: Sized {
    /// The type with the parameter handles. For a struct it has the same fields. For an enum it has
    /// a field `variant`, which is an enum with the same variants.
    type Handles: ParameterSetHandles<Values = Self>;

    /// The namespace of the parameters when this set is declared on a node.
    ///
    /// It is empty unless the type has `#[parameters(namespace = "...")]`. A nested set does not
    /// use it, since its parameters are named after the field.
    const NAMESPACE: &'static str;

    /// Declares all parameters of this set, with `prefix` as their namespace. The methods of the
    /// node call this.
    ///
    /// The default value of a field comes from the first of these that exists:
    ///
    /// 1. The `default` that is given here.
    /// 2. The `#[param(default = ...)]` of the field.
    /// 3. The `#[parameters(default = ...)]` of the type.
    ///
    /// The variant of an enum also comes from the first of these that exists, except that there is
    /// no field for it.
    ///
    /// If one of the declarations fails, the parameters that were already declared are undeclared
    /// again.
    fn declare(
        node: &NodeState,
        prefix: &str,
        default: Option<Self>,
    ) -> Result<Self::Handles, ParameterSetError>;
}

/// The parameter handles of a [`ParameterSet`], in a type that the derive macro generates.
pub trait ParameterSetHandles {
    /// The type with the plain values.
    type Values;

    /// Reads the current value of every parameter.
    ///
    /// The parameters are read one after another. If some of them are changed at the same time, the
    /// result can have a mix of old and new values.
    fn snapshot(&self) -> Self::Values;
}

/// Says which parameter of a [`ParameterSet`] could not be declared, and why.
#[derive(Debug, PartialEq, Eq)]
pub struct ParameterSetError {
    /// The full name of the parameter in ROS 2, such as `limits.max_force`.
    pub name: String,

    /// Why the declaration failed.
    pub source: DeclarationError,
}

impl ParameterSetError {
    /// Adds the full name of the parameter to the reason that its declaration failed.
    pub fn new(name: impl Into<String>, source: DeclarationError) -> Self {
        Self {
            name: name.into(),
            source,
        }
    }
}

impl std::fmt::Display for ParameterSetError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "failed to declare parameter '{}': {}",
            self.name, self.source
        )
    }
}

impl std::error::Error for ParameterSetError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.source)
    }
}

/// A type that can be a field of a [`ParameterSet`].
///
/// The implementation decides what the field becomes in ROS 2:
///
/// * A type with [`ParameterVariant`], such as `f64`, is a parameter that always has a value.
/// * An `Option` of such a type is a parameter that can be without a value.
/// * Another parameter set is a group of parameters. The derive macro implements this trait for it.
/// * A map from a `String` to a parameter set is a group of parameters for each entry.
///
/// `M` is [`Writable`], or [`ReadOnly`] for a field with `#[param(read_only)]`. Only single
/// parameters implement it for `ReadOnly`.
#[doc(hidden)]
#[diagnostic::on_unimplemented(
    message = "`{Self}` cannot be used as a field of a parameter set",
    label = "not a parameter type",
    note = "a parameter can be a `bool`, `i8`, `i16`, `i32`, `i64`, `u8`, `u16`, `u32`, `f32`, \
            `f64`, `String` or `PathBuf`, or a `Vec` or an `Option` of one of these",
    note = "`u64`, `usize`, `i128` and `u128` are missing because ROS 2 stores an integer as an \
            `i64`, which cannot hold their largest values",
    note = "if `{Self}` is a group of parameters, add `#[derive(ParameterSet)]` to it. A group \
            cannot be `read_only`, but its fields can",
    note = "a map can only be a `BTreeMap` or a `HashMap` from a `String` to a type with \
            `#[derive(ParameterSet)]`",
    note = "if `{Self}` is a single value, add `#[derive(ParameterVariant)]` to it. If the type is \
            from another crate, give the field a `#[param(convert = ...)]`"
)]
pub trait DeclareField<M = Writable>: Sized {
    /// The type of the value of the parameter, which is `T` for both `T` and `Option<T>`.
    type Value;

    /// The handle, or the struct with handles for a nested set.
    type Handle;

    /// The type of `#[param(range = ...)]`. This is `()` for a field that cannot have a range.
    type Range: Default;

    /// Declares the field under its full name in ROS 2, such as `limits.max_force`. For a nested
    /// set that is the namespace of its parameters.
    fn declare(
        node: &NodeState,
        name: &str,
        spec: FieldSpec<Self::Value, Self::Range>,
    ) -> Result<Self::Handle, ParameterSetError>;

    /// Reads the current value from the handle.
    fn snapshot(handle: &Self::Handle) -> Self;

    /// Turns a value of the field into the default for its declaration. An `Option` that is `None`
    /// means that there is no default.
    fn into_default(self) -> Option<Self::Value>;
}

/// Marks a field that is declared as a parameter that can be changed.
#[doc(hidden)]
pub struct Writable;

/// Marks a field with `#[param(read_only)]`, which keeps its initial value.
#[doc(hidden)]
pub struct ReadOnly;

/// A nested set that can have `#[param(flatten)]`. Its parameters are then declared without the
/// name of the field in front. A set in a variant of an enum, such as `Camera(CameraConfig)`, is
/// declared in the same way.
///
/// ```
/// # use rclrs::*;
/// #[derive(ParameterSet)]
/// struct CameraConfig {
///     topic: String,
/// }
///
/// #[derive(ParameterSet)]
/// enum SensorConfig {
///     Camera(CameraConfig),
///     Disabled,
/// }
/// ```
///
/// This is not implemented for a single parameter, which would be left without a name:
///
/// ```compile_fail,E0277
/// # use rclrs::*;
/// #[derive(ParameterVariant, Clone)]
/// enum Mode {
///     Color,
///     Gray,
/// }
///
/// #[derive(ParameterSet)]
/// enum SensorConfig {
///     Camera(Mode),
///     Disabled,
/// }
/// ```
#[doc(hidden)]
#[diagnostic::on_unimplemented(
    message = "`{Self}` cannot be flattened into the parameter set that contains it",
    label = "not a parameter set",
    note = "`#[param(flatten)]` declares the parameters of a nested set without the name of the \
            field in front, so it only works for a type with `#[derive(ParameterSet)]`",
    note = "the same is true for the type in a variant such as `Camera(CameraConfig)`. For a \
            single value, use a variant with named fields instead"
)]
pub trait DeclareFlattened<M = Writable>: DeclareField<M> {
    /// Declares the parameters of the nested set in the namespace of its parent.
    fn declare_flattened(
        node: &NodeState,
        prefix: &str,
        spec: FieldSpec<Self::Value, Self::Range>,
    ) -> Result<Self::Handle, ParameterSetError> {
        Self::declare(node, prefix, spec)
    }
}

/// A field that is exactly one parameter, so not a nested set.
///
/// Options such as `#[param(validate = ...)]` only work for these. A nested set would ignore them,
/// so [`assert_single_parameter`] turns that into a compile error.
#[doc(hidden)]
#[diagnostic::on_unimplemented(
    message = "this option only works for a single parameter, and `{Self}` is not one",
    label = "not a single parameter",
    note = "put the option on a field inside `{Self}` instead"
)]
pub trait DeclareSingle<M = Writable>: DeclareField<M> {}

/// Compiles only if `T` is a single parameter. The derive macro calls this for a field that has an
/// option for single parameters.
///
/// `validate` works on a field that is a parameter:
///
/// ```
/// # use rclrs::*;
/// # fn check(_: &f64) -> Result<(), String> { Ok(()) }
/// #[derive(ParameterSet)]
/// struct Limits {
///     #[param(default = 1.0, validate = check)]
///     max_force: f64,
/// }
/// ```
///
/// It does not work on a field that is a nested set:
///
/// ```compile_fail,E0277
/// # use rclrs::*;
/// # fn check(_: &Limits) -> Result<(), String> { Ok(()) }
/// # #[derive(ParameterSet)]
/// # struct Limits {
/// #     #[param(default = 1.0)]
/// #     max_force: f64,
/// # }
/// #[derive(ParameterSet)]
/// struct DriveConfig {
///     #[param(validate = check)]
///     limits: Limits,
/// }
/// ```
#[doc(hidden)]
pub fn assert_single_parameter<T: DeclareSingle<M>, M>() {}

/// The options of one field, from its `#[param(...)]` attributes.
///
/// `V` is the type of the value and `R` the type of the range.
#[doc(hidden)]
pub struct FieldSpec<V, R> {
    /// The value for when there is no override and no value from before the declaration.
    pub default: Option<V>,

    /// The description in the descriptor of the parameter, which `ros2 param describe` shows.
    pub description: &'static str,

    /// Describes in words which values are valid. If this is empty, the text that belongs to the
    /// type is used.
    pub constraints: &'static str,

    /// The values that are valid.
    pub range: R,

    /// Ignores an override, which is a value from the command line or a parameter file.
    pub ignore_override: bool,

    /// Ignores a value from before the declaration if the parameter cannot have it, instead of
    /// failing.
    pub discard_mismatching_prior_value: bool,

    /// Can refuse a value before it is set.
    pub validate: Option<ValidateFn<V>>,

    /// Chooses the initial value from the ones that are available.
    pub discriminate: Option<DiscriminateFn<V>>,
}

/// The type of [`FieldSpec::validate`].
#[doc(hidden)]
pub type ValidateFn<V> = Box<dyn Fn(&V) -> Result<(), String> + Send + Sync>;

/// The type of [`FieldSpec::discriminate`].
#[doc(hidden)]
pub type DiscriminateFn<V> = Box<dyn for<'a> FnOnce(AvailableValues<'a, V>) -> Option<V>>;

impl<V, R: Default> Default for FieldSpec<V, R> {
    fn default() -> Self {
        Self {
            default: None,
            description: "",
            constraints: "",
            range: R::default(),
            ignore_override: false,
            discard_mismatching_prior_value: false,
            validate: None,
            discriminate: None,
        }
    }
}

/// Passes the options of a field on to the parameter builder.
#[doc(hidden)]
pub fn apply_spec<T: ParameterVariant>(
    builder: ParameterBuilder<'_, T>,
    mut spec: FieldSpec<T, T::Range>,
) -> ParameterBuilder<'_, T> {
    // Without a range in the attributes, this is the default range of the type
    let range = std::mem::take(&mut spec.range);

    apply_options(builder.range(range), spec)
}

/// Passes all options on to the parameter builder except the range.
///
/// The derive macro calls this for a field with a `#[param(convert = ...)]`. The type of its range
/// depends on the conversion, so the macro gives the range to the builder itself.
#[doc(hidden)]
pub fn apply_options<T: Clone + Send + Sync + 'static, W, R>(
    mut builder: ParameterBuilder<'_, T, W>,
    spec: FieldSpec<T, R>,
) -> ParameterBuilder<'_, T, W> {
    if let Some(default) = spec.default {
        builder = builder.default(default);
    }

    if !spec.description.is_empty() {
        builder = builder.description(spec.description);
    }

    if !spec.constraints.is_empty() {
        builder = builder.constraints(spec.constraints);
    }

    if spec.ignore_override {
        builder = builder.ignore_override();
    }

    if spec.discard_mismatching_prior_value {
        builder = builder.discard_mismatching_prior_value();
    }

    if let Some(validate) = spec.validate {
        builder = builder.validate(validate);
    }

    if let Some(discriminate) = spec.discriminate {
        builder = builder.discriminate(discriminate);
    }

    builder
}

/// Puts a namespace in front of the name of a parameter. ROS 2 separates them with a dot. Either of
/// them can be empty.
///
/// ```
/// # use rclrs::join_parameter_name;
/// assert_eq!(join_parameter_name("limits", "max_force"), "limits.max_force");
/// assert_eq!(join_parameter_name("", "max_force"), "max_force");
/// assert_eq!(join_parameter_name("arm", ""), "arm");
/// ```
#[doc(hidden)]
pub fn join_parameter_name(prefix: &str, name: &str) -> String {
    match (prefix.is_empty(), name.is_empty()) {
        (true, _) => name.to_string(),
        (false, true) => prefix.to_string(),
        (false, false) => format!("{prefix}.{name}"),
    }
}

/// Declares the parameter that says which variant of an enum is used, such as `sensor.type`.
///
/// It is read-only and only accepts one of `names`. `default` is the name for when there is no
/// override and no value from before the declaration.
#[doc(hidden)]
pub fn declare_variant_tag(
    node: &NodeState,
    name: &str,
    description: &str,
    names: &'static [&'static str],
    default: Option<&'static str>,
) -> Result<ReadOnlyParameter<Arc<str>>, ParameterSetError> {
    let valid_names = names.join(", ");

    let mut builder = node
        .declare_parameter::<Arc<str>>(name)
        .description(description)
        .constraints(format!("one of: {valid_names}"))
        .validate(move |value: &Arc<str>| {
            if names.contains(&&**value) {
                Ok(())
            } else {
                Err(format!(
                    "unknown variant '{value}', expected one of: {valid_names}"
                ))
            }
        });

    if let Some(default) = default {
        builder = builder.default(default.into());
    }

    builder
        .read_only()
        .map_err(|error| ParameterSetError::new(name, error))
}

// An optional parameter. This is implemented for all types at once and not by the macro below.
// Another crate can use that macro for its own type, but Rust would not let it implement a trait of
// rclrs for an `Option`.
//
// An `Option` of a nested set is not a field. ROS 2 only knows the single parameters, so there is
// nothing that says whether the group as a whole is there.
impl<T: ParameterVariant> DeclareField<Writable> for Option<T> {
    type Value = T;
    type Handle = OptionalParameter<T>;
    type Range = T::Range;

    fn declare(
        node: &NodeState,
        name: &str,
        spec: FieldSpec<Self::Value, Self::Range>,
    ) -> Result<Self::Handle, ParameterSetError> {
        apply_spec(node.declare_parameter::<T>(name), spec)
            .optional()
            .map_err(|error| ParameterSetError::new(name, error))
    }

    fn snapshot(handle: &Self::Handle) -> Self {
        handle.get()
    }

    fn into_default(self) -> Option<Self::Value> {
        self
    }
}

impl<T: ParameterVariant> DeclareSingle<Writable> for Option<T> {}

// A map declares its values as nested sets, with the keys as their names.
//
// It does not implement `DeclareFlattened`. Without the name of the field in front, every group of
// parameters of the node would look like an entry.
impl<S: ParameterSet> DeclareField<Writable> for BTreeMap<String, S> {
    type Value = Self;
    type Handle = BTreeMap<String, S::Handles>;
    type Range = ();

    fn declare(
        node: &NodeState,
        name: &str,
        spec: FieldSpec<Self::Value, Self::Range>,
    ) -> Result<Self::Handle, ParameterSetError> {
        declare_entries(node, name, spec.default.unwrap_or_default())
    }

    fn snapshot(handle: &Self::Handle) -> Self {
        handle
            .iter()
            .map(|(key, handles)| (key.clone(), handles.snapshot()))
            .collect()
    }

    fn into_default(self) -> Option<Self::Value> {
        Some(self)
    }
}

// The same for a `HashMap`, with any hasher that can be created without arguments
impl<S: ParameterSet, H: BuildHasher + Default> DeclareField<Writable> for HashMap<String, S, H> {
    type Value = Self;
    type Handle = HashMap<String, S::Handles, H>;
    type Range = ();

    fn declare(
        node: &NodeState,
        name: &str,
        spec: FieldSpec<Self::Value, Self::Range>,
    ) -> Result<Self::Handle, ParameterSetError> {
        let defaults = spec.default.into_iter().flatten().collect();
        let handles = declare_entries(node, name, defaults)?;

        Ok(handles.into_iter().collect())
    }

    fn snapshot(handle: &Self::Handle) -> Self {
        handle
            .iter()
            .map(|(key, handles)| (key.clone(), handles.snapshot()))
            .collect()
    }

    fn into_default(self) -> Option<Self::Value> {
        Some(self)
    }
}

/// Declares a parameter set for each entry of the map `name`, such as `sensors.front` and
/// `sensors.rear` for a map called `sensors`.
///
/// The entries are the ones in `defaults` and the ones that the command line and the parameter
/// files have values for. They are declared in the order of their names, so that the same mistake
/// always gives the same error.
fn declare_entries<S: ParameterSet>(
    node: &NodeState,
    name: &str,
    mut defaults: BTreeMap<String, S>,
) -> Result<BTreeMap<String, S::Handles>, ParameterSetError> {
    // With a key such as `a.b`, a value for one of its parameters would look like an entry `a`
    if let Some(key) = defaults
        .keys()
        .find(|key| key.is_empty() || key.contains('.'))
    {
        let error = DeclarationError::InvalidMapKey(key.clone());
        return Err(ParameterSetError::new(name, error));
    }

    let mut keys = node.parameter_interface().override_names_below(name);
    keys.extend(defaults.keys().cloned());

    keys.into_iter()
        .map(|key| {
            let default = defaults.remove(&key);
            let handles = S::declare(node, &join_parameter_name(name, &key), default)?;

            Ok((key, handles))
        })
        .collect()
}

/// Allows a type that implements [`ParameterVariant`] to be a field of a [`ParameterSet`].
///
/// The types that rclrs supports itself already have this, and so does a type with
/// `#[derive(ParameterVariant)]`. Call it for a type of your own that implements
/// [`ParameterVariant`] by hand. An `Option` of the type can then be a field too, and so can a
/// field with `#[param(read_only)]`.
///
/// ```
/// use rclrs::*;
/// use std::sync::Arc;
///
/// /// The name of a computer, which cannot be empty.
/// #[derive(Clone)]
/// struct Hostname(Arc<str>);
///
/// impl From<Hostname> for ParameterValue {
///     fn from(value: Hostname) -> Self {
///         ParameterValue::String(value.0)
///     }
/// }
///
/// impl TryFrom<ParameterValue> for Hostname {
///     type Error = ParameterValueError;
///
///     fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
///         match value {
///             ParameterValue::String(name) if !name.is_empty() => Ok(Hostname(name)),
///             ParameterValue::String(_) => {
///                 Err(ParameterValueError::Invalid("a hostname cannot be empty".into()))
///             }
///             _ => Err(ParameterValueError::TypeMismatch),
///         }
///     }
/// }
///
/// impl ParameterVariant for Hostname {
///     type Range = ();
///
///     fn kind() -> ParameterKind {
///         ParameterKind::String
///     }
/// }
///
/// declare_parameter_field!(Hostname);
///
/// #[derive(ParameterSet)]
/// struct Config {
///     #[param(default = Hostname("localhost".into()))]
///     host: Hostname,
///
///     fallback: Option<Hostname>,
/// }
/// ```
#[macro_export]
macro_rules! declare_parameter_field {
    // Used by the other rule, once for each mode. `$handle` is the type of the handle, and
    // `$finish` the method of the parameter builder that returns it.
    //
    // The signatures name the types instead of using `Self::Value`. For an enum with a variant that
    // is called `Value`, that would be ambiguous.
    (@mode $t:ty, $mode:ident, $handle:ident, $finish:ident) => {
        impl $crate::DeclareField<$crate::$mode> for $t {
            type Value = $t;
            type Handle = $crate::$handle<$t>;
            type Range = <$t as $crate::ParameterVariant>::Range;

            fn declare(
                node: &$crate::NodeState,
                name: &str,
                spec: $crate::FieldSpec<$t, <$t as $crate::ParameterVariant>::Range>,
            ) -> ::core::result::Result<$crate::$handle<$t>, $crate::ParameterSetError> {
                $crate::apply_spec(node.declare_parameter::<$t>(name), spec)
                    .$finish()
                    .map_err(|error| $crate::ParameterSetError::new(name, error))
            }

            fn snapshot(handle: &$crate::$handle<$t>) -> Self {
                handle.get()
            }

            fn into_default(self) -> ::core::option::Option<$t> {
                ::core::option::Option::Some(self)
            }
        }

        impl $crate::DeclareSingle<$crate::$mode> for $t {}
    };

    // The types to implement it for
    ($($t:ty),* $(,)?) => { $(
        $crate::declare_parameter_field!(@mode $t, Writable, MandatoryParameter, mandatory);
        $crate::declare_parameter_field!(@mode $t, ReadOnly, ReadOnlyParameter, read_only);
    )* };
}

// The Rust types that are closest to the ROS 2 types, from the `value` module
declare_parameter_field!(
    bool,
    i64,
    f64,
    Arc<str>,
    Arc<[u8]>,
    Arc<[bool]>,
    Arc<[i64]>,
    Arc<[f64]>,
    Arc<[Arc<str>]>,
);

// A parameter whose ROS 2 type can change
declare_parameter_field!(ParameterValue);

// The other Rust types, from the `std_types` module
declare_parameter_field!(i8, i16, i32, u8, u16, u32, f32, String, PathBuf);

declare_parameter_field!(
    Vec<bool>,
    Vec<i8>,
    Vec<i16>,
    Vec<i32>,
    Vec<i64>,
    Vec<u8>,
    Vec<u16>,
    Vec<u32>,
    Vec<f32>,
    Vec<f64>,
    Vec<String>,
    Vec<PathBuf>,
);

#[cfg(test)]
#[path = "set_tests.rs"]
mod tests;

#[cfg(test)]
#[path = "enum_set_tests.rs"]
mod enum_tests;

#[cfg(test)]
#[path = "map_tests.rs"]
mod map_tests;
