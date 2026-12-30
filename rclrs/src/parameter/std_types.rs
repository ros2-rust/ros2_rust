//! Parameters of common Rust types that ROS 2 does not have itself.
//!
//! ROS 2 has nine parameter types, and the [`value`](super::value) module implements
//! [`ParameterVariant`] for the Rust type that is closest to each of them, such as `i64` and
//! `Arc<str>`. This module adds the types that people would rather use, such as `u16` and `String`.
//! Each of them is stored as one of the nine.
//!
//! The conversion from a stored value can fail, since not every `i64` fits a `u16`. A parameter
//! refuses such a value when it is set, with a reason that says what does fit.
//!
//! Each of these types also has a `Vec` form, and so do `bool`, `i64` and `f64`.
//!
//! `u64`, `usize`, `i128` and `u128` are left out on purpose. ROS 2 stores an integer as an `i64`,
//! so their largest values do not fit, and the conversion to a [`ParameterValue`] cannot fail. It
//! would have to change the value or panic.

use std::{path::PathBuf, sync::Arc};

use super::{
    ParameterKind, ParameterRange, ParameterRanges, ParameterValue, ParameterValueError,
    ParameterVariant,
};

// -----------------------------------------------------------------------------
// Small integers
// -----------------------------------------------------------------------------
//
// Stored as an integer, which is an `i64` in ROS 2. A value that does not fit the smaller type is
// refused, and the limits of the type are part of the range of the parameter.

/// Implements [`ParameterVariant`] for integer types that are smaller than the `i64` that ROS 2
/// stores.
macro_rules! small_integer_parameter {
    ($($t:ty),*) => { $(
        impl From<$t> for ParameterValue {
            fn from(value: $t) -> Self {
                ParameterValue::Integer(value.into())
            }
        }

        impl TryFrom<ParameterValue> for $t {
            type Error = ParameterValueError;

            fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
                let ParameterValue::Integer(value) = value else {
                    return Err(ParameterValueError::TypeMismatch);
                };

                <$t>::try_from(value).map_err(|_| {
                    ParameterValueError::Invalid(format!(
                        "{value} is out of range for {}, which accepts {}..={}",
                        stringify!($t),
                        <$t>::MIN,
                        <$t>::MAX,
                    ))
                })
            }
        }

        impl ParameterVariant for $t {
            type Range = ParameterRange<$t>;

            fn kind() -> ParameterKind {
                ParameterKind::Integer
            }
        }

        /// The type itself limits the values too, so its limits take the place of a bound that is
        /// left open. That way they are part of the parameter's descriptor, where tools such as
        /// `ros2 param describe` can find them.
        impl From<ParameterRange<$t>> for ParameterRanges {
            fn from(range: ParameterRange<$t>) -> Self {
                let lower = match (range.lower, range.step) {
                    // The declaration refuses a step without a lower bound, so that has to stay
                    // visible
                    (None, Some(_)) => None,
                    (lower, _) => Some(lower.unwrap_or(<$t>::MIN)),
                };

                let upper = range.upper.unwrap_or(<$t>::MAX);

                ParameterRange::<i64> {
                    lower: lower.map(i64::from),
                    upper: Some(i64::from(upper)),
                    step: range.step.map(i64::from),
                }
                .into()
            }
        }
    )* };
}

small_integer_parameter!(i8, i16, i32, u8, u16, u32);

// -----------------------------------------------------------------------------
// f32
// -----------------------------------------------------------------------------
//
// Stored as a double, which is an `f64` in ROS 2 and more precise. A plain cast would turn 0.1 into
// 0.10000000149011612, so `widen` does the conversion and keeps it 0.1.

impl From<f32> for ParameterValue {
    fn from(value: f32) -> Self {
        ParameterValue::Double(widen(value))
    }
}

impl TryFrom<ParameterValue> for f32 {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        let ParameterValue::Double(value) = value else {
            return Err(ParameterValueError::TypeMismatch);
        };

        // This rounds to the closest `f32`, and to infinity if the value is too large
        let narrowed = value as f32;

        if narrowed.is_infinite() && value.is_finite() {
            return Err(ParameterValueError::Invalid(format!(
                "{value} is out of range for f32"
            )));
        }

        Ok(narrowed)
    }
}

impl ParameterVariant for f32 {
    type Range = ParameterRange<f32>;

    fn kind() -> ParameterKind {
        ParameterKind::Double
    }
}

impl From<ParameterRange<f32>> for ParameterRanges {
    fn from(range: ParameterRange<f32>) -> Self {
        ParameterRange::<f64> {
            lower: range.lower.map(widen),
            upper: range.upper.map(widen),
            step: range.step.map(widen),
        }
        .into()
    }
}

/// Converts an `f32` to the `f64` that a person would write for it.
///
/// ROS 2 stores a double, and the 0.1 in a parameter file is the double closest to 0.1. A plain
/// cast of `0.1f32` gives 0.10000000149011612, because an `f32` is less precise. The two would not
/// be equal, and a range that starts at `0.1f32` would refuse the 0.1 from the file.
///
/// What was written is a decimal number, so this has to find that number first. It is the shortest
/// one that gives the same `f32`, which is what printing an `f32` produces. Rust has no other way to
/// get it. Rounding to a number of digits by hand is not exact, because powers of ten are not. This
/// only runs when a value or a range is set, not when a parameter is read.
fn widen(value: f32) -> f64 {
    let text = value.to_string();
    text.parse().expect("the text of an f32 is a valid f64")
}

// -----------------------------------------------------------------------------
// String
// -----------------------------------------------------------------------------
//
// Stored as a string. Every string is valid, so there is nothing to check.

impl From<String> for ParameterValue {
    fn from(value: String) -> Self {
        ParameterValue::String(value.into())
    }
}

impl TryFrom<ParameterValue> for String {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::String(value) => Ok(value.to_string()),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for String {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::String
    }
}

// -----------------------------------------------------------------------------
// PathBuf
// -----------------------------------------------------------------------------
//
// Stored as a string, since ROS 2 has no type for paths.

/// A string in ROS 2 is UTF-8, but a path does not have to be. The parts of a path that are not
/// valid UTF-8 are replaced by `U+FFFD`, the replacement character.
impl From<PathBuf> for ParameterValue {
    fn from(value: PathBuf) -> Self {
        ParameterValue::String(value.to_string_lossy().into())
    }
}

impl TryFrom<ParameterValue> for PathBuf {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        String::try_from(value).map(PathBuf::from)
    }
}

impl ParameterVariant for PathBuf {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::String
    }
}

// -----------------------------------------------------------------------------
// Lists
// -----------------------------------------------------------------------------
//
// Stored as the ROS 2 array that belongs to the type of the elements. A `Vec<u16>` is an array of
// integers, for example, and each of its elements has to fit a `u16`.

/// Implements [`ParameterVariant`] for a `Vec` of a type that can be a parameter itself.
///
/// - `$item` is the type of an element, such as `u16`.
/// - `$array` is the ROS 2 type of the whole list, such as `IntegerArray`.
/// - `$scalar` is the ROS 2 type of a single element, such as `Integer`.
/// - `$to_stored` converts an element to what the array holds, such as an `i64`.
macro_rules! vec_parameter {
    ($($item:ty => $array:ident of $scalar:ident, $to_stored:expr;)*) => { $(
        impl From<Vec<$item>> for ParameterValue {
            fn from(items: Vec<$item>) -> Self {
                ParameterValue::$array(items.into_iter().map($to_stored).collect())
            }
        }

        impl TryFrom<ParameterValue> for Vec<$item> {
            type Error = ParameterValueError;

            fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
                let ParameterValue::$array(items) = value else {
                    return Err(ParameterValueError::TypeMismatch);
                };

                // Each element goes through the conversion of a single value, so both accept
                // the same values
                let convert = |(index, item): (usize, &_)| {
                    <$item>::try_from(ParameterValue::$scalar(Clone::clone(item)))
                        .map_err(|error| element_error(index, error))
                };

                items.iter().enumerate().map(convert).collect()
            }
        }

        impl ParameterVariant for Vec<$item> {
            type Range = ();

            fn kind() -> ParameterKind {
                ParameterKind::$array
            }

            fn type_constraints() -> Option<Arc<str>> {
                element_limits::<$item>()
            }
        }
    )* };
}

vec_parameter! {
    bool => BoolArray of Bool, bool::from;
    i8 => IntegerArray of Integer, i64::from;
    i16 => IntegerArray of Integer, i64::from;
    i32 => IntegerArray of Integer, i64::from;
    i64 => IntegerArray of Integer, i64::from;
    u16 => IntegerArray of Integer, i64::from;
    u32 => IntegerArray of Integer, i64::from;
    f32 => DoubleArray of Double, widen;
    f64 => DoubleArray of Double, f64::from;
    String => StringArray of String, Arc::from;
    PathBuf => StringArray of String, |path: PathBuf| path.to_string_lossy().into();
}

/// Says which element of a list was refused, since a list can be long.
fn element_error(index: usize, error: ParameterValueError) -> ParameterValueError {
    let reason = match error {
        ParameterValueError::Invalid(reason) => reason,
        other => other.to_string(),
    };

    ParameterValueError::Invalid(format!("element {index}: {reason}"))
}

/// Describes the limits of the elements of a list, if their type has any.
///
/// A single value has its limits in the range of its descriptor. ROS 2 has no ranges for arrays,
/// so for a list they are only shown as text.
fn element_limits<T: ParameterVariant>() -> Option<Arc<str>> {
    let ranges: ParameterRanges = T::Range::default().into();
    let (integer_range, _) = ranges.to_descriptor_ranges();

    let limits = integer_range.first()?;
    let text = format!("every element {}..={}", limits.from_value, limits.to_value);

    Some(text.into())
}

// -----------------------------------------------------------------------------
// Lists of bytes
// -----------------------------------------------------------------------------
//
// The exception among the lists. ROS 2 has a type for bytes, so a `Vec<u8>` is stored as a byte
// array and not as an array of integers. Every byte fits, so there is nothing to check.

impl From<Vec<u8>> for ParameterValue {
    fn from(bytes: Vec<u8>) -> Self {
        ParameterValue::ByteArray(bytes.into())
    }
}

impl TryFrom<ParameterValue> for Vec<u8> {
    type Error = ParameterValueError;

    fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
        match value {
            ParameterValue::ByteArray(bytes) => Ok(bytes.to_vec()),
            _ => Err(ParameterValueError::TypeMismatch),
        }
    }
}

impl ParameterVariant for Vec<u8> {
    type Range = ();

    fn kind() -> ParameterKind {
        ParameterKind::ByteArray
    }
}

// -----------------------------------------------------------------------------
// Tests
// -----------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Context, CreateBasicExecutor, DeclarationError, Node};

    fn node(name: &str) -> Node {
        Context::default()
            .create_basic_executor()
            .create_node(name)
            .unwrap()
    }

    /// Converts a value to its ROS 2 form and back.
    fn round_trip<T: ParameterVariant>(value: T) -> T {
        T::try_from(value.into()).ok().unwrap()
    }

    #[test]
    fn test_values_survive_the_conversion() {
        assert_eq!(round_trip(i8::MIN), i8::MIN);
        assert_eq!(round_trip(u32::MAX), u32::MAX);
        assert_eq!(round_trip(String::from("robot")), "robot");
        assert_eq!(
            round_trip(PathBuf::from("/dev/tty")),
            PathBuf::from("/dev/tty")
        );

        for value in [0.1, -2.5e-30, f32::MIN_POSITIVE, f32::MAX, f32::INFINITY] {
            assert_eq!(round_trip(value), value);
        }

        assert!(round_trip(f32::NAN).is_nan());
        assert!(f32::try_from(ParameterValue::Double(1e300)).is_err());
    }

    #[test]
    fn test_a_small_integer_is_limited_by_its_type_and_its_range() {
        let node = node("small_integer");

        let port = node.declare_parameter::<u16>("port").default(8080);
        let port = port.range(1024..).mandatory().unwrap();

        // Another node can send any `i64`
        let all = node.use_undeclared_parameters();
        assert!(all.set("port", 9000i64).is_ok());
        assert!(all.set("port", 80i64).is_err());

        assert_eq!(
            all.set("port", 70000i64).unwrap_err().to_string(),
            ParameterValueError::Invalid(
                "70000 is out of range for u16, which accepts 0..=65535".into()
            )
            .to_string()
        );

        assert_eq!(port.get(), 9000);
    }

    #[test]
    fn test_the_limits_of_a_small_integer_are_in_the_descriptor() {
        fn limits<T>(range: impl Into<ParameterRange<T>>) -> (i64, i64)
        where
            T: ParameterVariant + PartialOrd,
            ParameterRanges: From<ParameterRange<T>>,
        {
            let ranges = ParameterRanges::from(range.into());
            let (integer_range, _) = ranges.to_descriptor_ranges();
            (integer_range[0].from_value, integer_range[0].to_value)
        }

        assert_eq!(limits::<i8>(..), (-128, 127));
        assert_eq!(limits::<u16>(1024..), (1024, 65535));
        assert_eq!(limits::<u16>(1024..49152), (1024, 49151));
    }

    #[test]
    fn test_a_small_integer_refuses_an_invalid_range() {
        let node = node("small_integer_ranges");

        let invalid = [
            ParameterRange::from(..0),
            ParameterRange::from(..=100).with_step(10),
        ];

        for range in invalid {
            let count = node.declare_parameter::<u16>("count").default(0);

            assert!(matches!(
                count.range(range).mandatory().err(),
                Some(DeclarationError::InvalidRange)
            ));
        }
    }

    /// The value from a parameter file or another node is an `f64`, which is not equal to the `f32`
    /// that is written in the same way.
    #[test]
    fn test_an_f32_range_accepts_the_values_it_names() {
        let node = node("f32_range");

        let gain = node.declare_parameter::<f32>("gain").default(0.3);
        let range = ParameterRange::from(0.1..=0.9).with_step(0.1);
        let gain = gain.range(range).mandatory().unwrap();

        let all = node.use_undeclared_parameters();
        assert!(all.set("gain", 0.1f64).is_ok());
        assert!(all.set("gain", 0.9f64).is_ok());
        assert!(all.set("gain", 0.85f64).is_err());

        assert_eq!(gain.get(), 0.9);
    }

    #[test]
    fn test_lists_survive_the_conversion() {
        assert_eq!(round_trip(vec![true, false]), [true, false]);
        assert_eq!(round_trip(vec![0u16, 65535]), [0, 65535]);
        assert_eq!(round_trip(vec![0.1f32, -2.5]), [0.1, -2.5]);
        assert_eq!(round_trip(vec![String::from("left")]), ["left"]);
        assert_eq!(
            round_trip(vec![PathBuf::from("/dev")]),
            [PathBuf::from("/dev")]
        );

        assert_eq!(round_trip(vec![0u8, 255]), [0, 255]);
        assert_eq!(Vec::<u8>::kind(), ParameterKind::ByteArray);
    }

    #[test]
    fn test_a_list_says_which_element_does_not_fit() {
        let stored = ParameterValue::IntegerArray([1, 2, 70000].into());

        let Err(ParameterValueError::Invalid(reason)) = Vec::<u16>::try_from(stored) else {
            panic!("70000 is not a u16");
        };

        assert_eq!(
            reason,
            "element 2: 70000 is out of range for u16, which accepts 0..=65535"
        );
    }

    #[test]
    fn test_a_list_describes_the_limits_of_its_elements() {
        let limits = Vec::<u16>::type_constraints();
        assert_eq!(limits.as_deref(), Some("every element 0..=65535"));

        // Every `i64` that ROS 2 can store is valid here
        assert_eq!(Vec::<i64>::type_constraints(), None);
    }
}
