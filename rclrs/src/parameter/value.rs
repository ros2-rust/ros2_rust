use std::{ffi::CStr, sync::Arc};

use crate::{
    parameter::{ParameterRange, ParameterRanges},
    rcl_bindings::*,
    ParameterValueError,
};

use ros_env::rcl_interfaces::msg::rmw::{ParameterType, ParameterValue as RmwParameterValue};

/// A parameter value.
///
/// Such a value can be specified in YAML format on the command line, or in a parameter file.
/// For instance `--param foo:='[1, 2, 3]'` specfies an `IntegerArray` value for the `foo` parameter.
#[derive(Clone, Debug, PartialEq)]
pub enum ParameterValue {
    /// A boolean value.
    ///
    /// YAML examples: `true`, `True`, `yes`, `y`.
    Bool(bool),
    /// An i64 value.
    ///
    /// YAML examples: `1`, `-30`, `0x7C`.
    Integer(i64),
    /// An f64 value.
    ///
    /// YAML examples: `2.0`, `8e-3`.
    Double(f64),
    /// A string.
    ///
    /// YAML examples: `""`, `"björk"`, `"42"`.
    ///
    /// Unquoted strings are also possible, but not recommended,
    /// because they may be interpreted as another data type.
    String(Arc<str>),
    /// An array of u8.
    ///
    /// YAML example: Not possible to specify as YAML.
    ByteArray(Arc<[u8]>),
    /// An array of booleans.
    ///
    /// YAML example: `[true, false, false]`.
    BoolArray(Arc<[bool]>),
    /// An array of i64.
    ///
    /// YAML example: `[3, 4]`.
    IntegerArray(Arc<[i64]>),
    /// An array of f64.
    ///
    /// YAML example: `[5.0, 6e2]`.
    DoubleArray(Arc<[f64]>),
    /// An array of strings.
    ///
    /// YAML example: `["abc", ""]`.
    StringArray(Arc<[Arc<str>]>),
}

/// Describes the parameter's type. Similar to `ParameterValue` but also includes a `Dynamic`
/// variant for dynamic parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterKind {
    /// A boolean parameter.
    Bool,
    /// An i64 value.
    Integer,
    /// An f64 value.
    Double,
    /// A string.
    String,
    /// An array of u8.
    ByteArray,
    /// An array of booleans.
    BoolArray,
    /// An array of i64.
    IntegerArray,
    /// An array of f64.
    DoubleArray,
    /// An array of strings.
    StringArray,
    /// A dynamic parameter that can change its type at runtime.
    Dynamic,
}

impl From<bool> for ParameterValue {
    fn from(value: bool) -> ParameterValue {
        ParameterValue::Bool(value)
    }
}

impl From<i64> for ParameterValue {
    fn from(value: i64) -> ParameterValue {
        ParameterValue::Integer(value)
    }
}

impl From<f64> for ParameterValue {
    fn from(value: f64) -> ParameterValue {
        ParameterValue::Double(value)
    }
}

impl From<Arc<str>> for ParameterValue {
    fn from(value: Arc<str>) -> ParameterValue {
        ParameterValue::String(value)
    }
}

impl From<Arc<[u8]>> for ParameterValue {
    fn from(value: Arc<[u8]>) -> ParameterValue {
        ParameterValue::ByteArray(value)
    }
}

impl From<Arc<[bool]>> for ParameterValue {
    fn from(value: Arc<[bool]>) -> ParameterValue {
        ParameterValue::BoolArray(value)
    }
}

impl From<Arc<[i64]>> for ParameterValue {
    fn from(value: Arc<[i64]>) -> ParameterValue {
        ParameterValue::IntegerArray(value)
    }
}

impl From<Arc<[f64]>> for ParameterValue {
    fn from(value: Arc<[f64]>) -> ParameterValue {
        ParameterValue::DoubleArray(value)
    }
}

impl From<Arc<[Arc<str>]>> for ParameterValue {
    fn from(value: Arc<[Arc<str>]>) -> ParameterValue {
        ParameterValue::StringArray(value)
    }
}

/// A Rust type that can be the value of a ROS 2 parameter.
///
/// ROS 2 only has a few types for parameters, such as a double and a string. [`ParameterValue`]
/// holds a value of one of those. A type with this trait says which one it is stored as, and
/// converts to it and back. The conversion back can refuse a value. That is what stops another
/// node, or somebody who uses `ros2 param set`, from giving the parameter a value that the Rust
/// type cannot have.
///
/// For a type of your own there is a derive macro with the same name:
///
/// ```
/// use rclrs::*;
///
/// // Stored as a string: `velocity`, `position` or `torque`
/// #[derive(ParameterVariant, Clone, Copy, Debug, PartialEq)]
/// #[parameter(rename_all = "snake_case")]
/// enum ControlMode {
///     Velocity,
///     Position,
///     #[parameter(rename = "torque")]
///     Effort,
/// }
///
/// // Stored as a double
/// #[derive(ParameterVariant, Clone, Copy, Debug, PartialEq)]
/// #[parameter(transparent)]
/// struct Meters(f64);
///
/// let node = Context::default().create_basic_executor().create_node("controller")?;
///
/// let mode = node
///     .declare_parameter("mode")
///     .default(ControlMode::Velocity)
///     .mandatory()?;
/// assert_eq!(mode.get(), ControlMode::Velocity);
///
/// let distance = node
///     .declare_parameter("stopping_distance")
///     .default(Meters(1.5))
///     .range(0.0..=10.0)
///     .mandatory()?;
/// assert_eq!(distance.get(), Meters(1.5));
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// A type from another crate cannot implement this. Use a [`ParameterConversion`] for that.
///
/// [`ParameterConversion`]: crate::ParameterConversion
#[diagnostic::on_unimplemented(
    message = "`{Self}` cannot be used as a ROS 2 parameter",
    label = "not a parameter type",
    note = "a parameter can be a `bool`, `i8`, `i16`, `i32`, `i64`, `u8`, `u16`, `u32`, `f32`, \
            `f64`, `String` or `PathBuf`, or a `Vec` of one of these",
    note = "`u64`, `usize`, `i128` and `u128` are missing because ROS 2 stores an integer as an \
            `i64`, which cannot hold their largest values",
    note = "for a type of your own, add `#[derive(ParameterVariant)]`. For one from another crate, \
            use `declare_parameter_with` with a `ParameterConversion`"
)]
pub trait ParameterVariant:
    Into<ParameterValue>
    + TryFrom<ParameterValue, Error: std::fmt::Display>
    + Clone
    + Send
    + Sync
    + 'static
{
    /// The type used to describe the range of this parameter.
    type Range: Into<ParameterRanges> + Default + Clone;

    /// Returns the `ParameterKind` of the implemented type.
    fn kind() -> ParameterKind;

    /// Describes in words which values this type accepts, such as `one of: velocity, position`.
    ///
    /// Every parameter in ROS 2 has a descriptor, which is what `ros2 param describe` shows. This
    /// text goes into its `additional_constraints`, the field for rules that a range cannot
    /// express. A declaration can replace it with [`ParameterBuilder::constraints`].
    ///
    /// The text is only shown. The conversion from [`ParameterValue`] is what has to refuse an
    /// invalid value.
    ///
    /// [`ParameterBuilder::constraints`]: crate::ParameterBuilder::constraints
    fn type_constraints() -> Option<Arc<str>> {
        None
    }
}

impl TryFrom<ParameterValue> for bool {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::Bool(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for bool {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::Bool
    }
}

impl TryFrom<ParameterValue> for i64 {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::Integer(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for i64 {
    type Range = ParameterRange<i64>;

    fn kind() -> ParameterKind {
        ParameterKind::Integer
    }
}

impl TryFrom<ParameterValue> for f64 {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::Double(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for f64 {
    type Range = ParameterRange<f64>;

    fn kind() -> ParameterKind {
        ParameterKind::Double
    }
}

impl TryFrom<ParameterValue> for Arc<str> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::String(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<str> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::String
    }
}

impl TryFrom<ParameterValue> for Arc<[u8]> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::ByteArray(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<[u8]> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::ByteArray
    }
}

impl TryFrom<ParameterValue> for Arc<[bool]> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::BoolArray(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<[bool]> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::BoolArray
    }
}

impl TryFrom<ParameterValue> for Arc<[i64]> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::IntegerArray(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<[i64]> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::IntegerArray
    }
}

impl TryFrom<ParameterValue> for Arc<[f64]> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::DoubleArray(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<[f64]> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::DoubleArray
    }
}

impl TryFrom<ParameterValue> for Arc<[Arc<str>]> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::StringArray(v) => Ok(v),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Arc<[Arc<str>]> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::StringArray
    }
}

impl ParameterVariant for ParameterValue {
    type Range = ParameterRanges;

    fn kind() -> ParameterKind {
        ParameterKind::Dynamic
    }
}

impl From<ParameterValue> for RmwParameterValue {
    fn from(value: ParameterValue) -> Self {
        match value {
            ParameterValue::Bool(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_BOOL,
                bool_value: v,
                ..Default::default()
            },
            ParameterValue::Integer(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_INTEGER,
                integer_value: v,
                ..Default::default()
            },
            ParameterValue::Double(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_DOUBLE,
                double_value: v,
                ..Default::default()
            },
            ParameterValue::String(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_STRING,
                string_value: v.into(),
                ..Default::default()
            },
            ParameterValue::ByteArray(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_BYTE_ARRAY,
                byte_array_value: (*v).into(),
                ..Default::default()
            },
            ParameterValue::BoolArray(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_BOOL_ARRAY,
                bool_array_value: (*v).into(),
                ..Default::default()
            },
            ParameterValue::IntegerArray(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_INTEGER_ARRAY,
                integer_array_value: (*v).into(),
                ..Default::default()
            },
            ParameterValue::DoubleArray(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_DOUBLE_ARRAY,
                double_array_value: (*v).into(),
                ..Default::default()
            },
            ParameterValue::StringArray(v) => RmwParameterValue {
                type_: ParameterType::PARAMETER_STRING_ARRAY,
                string_array_value: v.iter().map(|v| v.clone().into()).collect(),
                ..Default::default()
            },
        }
    }
}

/// An error that occured when trying to convert a parameter from an
/// `rcl_interfaces::msg::ParameterValue`
#[derive(Debug)]
pub enum RmwParameterConversionError {
    /// The parameter type was not valid.
    InvalidParameterType,
}

impl std::fmt::Display for RmwParameterConversionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RmwParameterConversionError::InvalidParameterType => {
                write!(f, "the parameter type was not valid")
            }
        }
    }
}

impl std::error::Error for RmwParameterConversionError {}

impl TryFrom<RmwParameterValue> for ParameterValue {
    type Error = RmwParameterConversionError;

    fn try_from(param: RmwParameterValue) -> Result<Self, Self::Error> {
        // TODO(luca) how to deal with PARAMETER_NOT_SET? Should we allow service calls to unset
        // parameters?
        match param.type_ {
            ParameterType::PARAMETER_BOOL => Ok(ParameterValue::Bool(param.bool_value)),
            ParameterType::PARAMETER_INTEGER => Ok(ParameterValue::Integer(param.integer_value)),
            ParameterType::PARAMETER_DOUBLE => Ok(ParameterValue::Double(param.double_value)),
            ParameterType::PARAMETER_STRING => Ok(ParameterValue::String(
                param.string_value.to_string().into(),
            )),
            ParameterType::PARAMETER_BYTE_ARRAY => {
                Ok(ParameterValue::ByteArray((*param.byte_array_value).into()))
            }
            ParameterType::PARAMETER_BOOL_ARRAY => {
                Ok(ParameterValue::BoolArray((*param.bool_array_value).into()))
            }
            ParameterType::PARAMETER_INTEGER_ARRAY => Ok(ParameterValue::IntegerArray(
                (*param.integer_array_value).into(),
            )),
            ParameterType::PARAMETER_DOUBLE_ARRAY => Ok(ParameterValue::DoubleArray(
                (*param.double_array_value).into(),
            )),
            ParameterType::PARAMETER_STRING_ARRAY => Ok(ParameterValue::StringArray(
                param
                    .string_array_value
                    .iter()
                    .map(|s| s.to_string().into())
                    .collect::<Vec<_>>()
                    .into(),
            )),
            _ => Err(RmwParameterConversionError::InvalidParameterType),
        }
    }
}

impl ParameterValue {
    // Returns `None` if the `rcl_variant_t` does not have exactly one field set, e.g. for `[]`.
    //
    // This function is unsafe because it is possible to pass in an rcl_variant_t
    // containing dangling pointers, or incorrect array sizes.
    pub(crate) unsafe fn from_rcl_variant(var: &rcl_variant_t) -> Option<Self> {
        let num_active: u8 = [
            !var.bool_value.is_null(),
            !var.integer_value.is_null(),
            !var.double_value.is_null(),
            !var.string_value.is_null(),
            !var.byte_array_value.is_null(),
            !var.bool_array_value.is_null(),
            !var.integer_array_value.is_null(),
            !var.double_array_value.is_null(),
            !var.string_array_value.is_null(),
        ]
        .into_iter()
        .map(u8::from)
        .sum();
        if num_active != 1 {
            return None;
        }
        // Note: Unsafe blocks below are necessary to dereference raw pointers
        // and call unsafe functions like CStr::from_ptr.
        // In general, the following operations are as safe as they can be, because
        // only non-null pointers are dereferenced, and strings and arrays are copied immediately,
        // so there are no concerns about choosing the correct lifetime.
        //
        // Of course, a pointer being not null is not a guarantee that it points to a valid value.
        // However, it cannot be checked that it points to a valid value. Similarly for array sizes.
        // This is why this function must be unsafe itself.
        Some(if !var.bool_value.is_null() {
            unsafe { ParameterValue::Bool(*var.bool_value) }
        } else if !var.integer_value.is_null() {
            unsafe { ParameterValue::Integer(*var.integer_value) }
        } else if !var.double_value.is_null() {
            unsafe { ParameterValue::Double(*var.double_value) }
        } else if !var.string_value.is_null() {
            unsafe {
                let cstr = CStr::from_ptr(var.string_value);
                let s = cstr.to_string_lossy().into_owned();
                ParameterValue::String(s.into())
            }
        } else if !var.byte_array_value.is_null() {
            unsafe {
                let rcl_byte_array = &*var.byte_array_value;
                let slice = rcl_from_raw_parts(rcl_byte_array.values, rcl_byte_array.size);
                ParameterValue::ByteArray(slice.into())
            }
        } else if !var.bool_array_value.is_null() {
            unsafe {
                let rcl_bool_array = &*var.bool_array_value;
                let slice = rcl_from_raw_parts(rcl_bool_array.values, rcl_bool_array.size);
                ParameterValue::BoolArray(slice.into())
            }
        } else if !var.integer_array_value.is_null() {
            unsafe {
                let rcl_integer_array = &*var.integer_array_value;
                let slice = rcl_from_raw_parts(rcl_integer_array.values, rcl_integer_array.size);
                ParameterValue::IntegerArray(slice.into())
            }
        } else if !var.double_array_value.is_null() {
            unsafe {
                let rcl_double_array = &*var.double_array_value;
                let slice = rcl_from_raw_parts(rcl_double_array.values, rcl_double_array.size);
                ParameterValue::DoubleArray(slice.into())
            }
        } else if !var.string_array_value.is_null() {
            unsafe {
                let rcutils_string_array = &*var.string_array_value;
                let slice =
                    rcl_from_raw_parts(rcutils_string_array.data, rcutils_string_array.size);
                let strings = slice
                    .iter()
                    .map(|&ptr| {
                        debug_assert!(!ptr.is_null());
                        let cstr = CStr::from_ptr(ptr);
                        Arc::from(cstr.to_string_lossy())
                    })
                    .collect::<Vec<_>>();
                ParameterValue::StringArray(strings.into())
            }
        } else {
            unreachable!()
        })
    }

    pub(crate) fn rcl_parameter_type(&self) -> u8 {
        match self {
            ParameterValue::Bool(_) => ParameterType::PARAMETER_BOOL,
            ParameterValue::Integer(_) => ParameterType::PARAMETER_INTEGER,
            ParameterValue::Double(_) => ParameterType::PARAMETER_DOUBLE,
            ParameterValue::String(_) => ParameterType::PARAMETER_STRING,
            ParameterValue::ByteArray(_) => ParameterType::PARAMETER_BYTE_ARRAY,
            ParameterValue::BoolArray(_) => ParameterType::PARAMETER_BOOL_ARRAY,
            ParameterValue::IntegerArray(_) => ParameterType::PARAMETER_INTEGER_ARRAY,
            ParameterValue::DoubleArray(_) => ParameterType::PARAMETER_DOUBLE_ARRAY,
            ParameterValue::StringArray(_) => ParameterType::PARAMETER_STRING_ARRAY,
        }
    }

    /// Returns the `ParameterKind` for the parameter.
    pub(crate) fn kind(&self) -> ParameterKind {
        match self {
            ParameterValue::Bool(_) => ParameterKind::Bool,
            ParameterValue::Integer(_) => ParameterKind::Integer,
            ParameterValue::Double(_) => ParameterKind::Double,
            ParameterValue::String(_) => ParameterKind::String,
            ParameterValue::ByteArray(_) => ParameterKind::ByteArray,
            ParameterValue::BoolArray(_) => ParameterKind::BoolArray,
            ParameterValue::IntegerArray(_) => ParameterKind::IntegerArray,
            ParameterValue::DoubleArray(_) => ParameterKind::DoubleArray,
            ParameterValue::StringArray(_) => ParameterKind::StringArray,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Context, InitOptions, RclrsError, ToResult};

    // TODO(luca) tests for all from / to ParameterVariant functions

    #[test]
    fn test_parameter_value() -> Result<(), RclrsError> {
        // This test is not a test of the YAML parser or argument parser, only a test that the
        // correct ParameterValue variant is obtained from rcl_variants found in the wild.
        let input_output_pairs = [
            ("true", ParameterValue::Bool(true)),
            ("1", ParameterValue::Integer(1)),
            ("1.0", ParameterValue::Double(1.0)),
            ("'1.0'", ParameterValue::String(Arc::from("1.0"))),
            (
                "[yes, no]",
                ParameterValue::BoolArray(Arc::from([true, false])),
            ),
            ("[-3, 2]", ParameterValue::IntegerArray(Arc::from([-3, 2]))),
            (
                "[-3.0, 2.0]",
                ParameterValue::DoubleArray(Arc::from([-3.0, 2.0])),
            ),
            (
                "['yes']",
                ParameterValue::StringArray(Arc::from([Arc::from("yes")])),
            ),
        ];
        for pair in input_output_pairs {
            let ctx = Context::new(
                [
                    String::from("--ros-args"),
                    String::from("-p"),
                    format!("foo:={}", pair.0),
                ],
                InitOptions::default(),
            )?;
            let mut rcl_params = std::ptr::null_mut();
            unsafe {
                rcl_arguments_get_param_overrides(
                    &ctx.handle.rcl_context.lock().unwrap().global_arguments,
                    &mut rcl_params,
                )
                .ok()?;
            }
            assert!(!rcl_params.is_null());
            assert_eq!(unsafe { (*rcl_params).num_nodes }, 1);
            let rcl_node_params = unsafe { &(*(*rcl_params).params) };
            assert_eq!(rcl_node_params.num_params, 1);
            let rcl_variant = unsafe { &(*rcl_node_params.parameter_values) };
            let param_value = unsafe { ParameterValue::from_rcl_variant(rcl_variant) }
                .expect("valid YAML parameter variant should be convertible to a ParameterValue");
            assert_eq!(param_value, pair.1);
            unsafe { rcl_yaml_node_struct_fini(rcl_params) };
        }
        Ok(())
    }

    // Regression test for https://github.com/ros2-rust/ros2_rust/issues/636.
    #[test]
    fn from_rcl_variant_returns_none_for_ambiguous_empty_variant() {
        // An all-null variant is what the rcl YAML parser produces for `[]`.
        let var: rcl_variant_t = unsafe { std::mem::zeroed() };
        let result = unsafe { ParameterValue::from_rcl_variant(&var) };
        assert!(
            result.is_none(),
            "from_rcl_variant should return None when no type-specific pointer is set"
        );
    }
}

#[cfg(test)]
#[path = "variant_tests.rs"]
mod variant_tests;
