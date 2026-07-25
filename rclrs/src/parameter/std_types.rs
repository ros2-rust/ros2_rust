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
//! `u64`, `usize`, `i128` and `u128` are left out on purpose. ROS 2 stores an integer as an `i64`,
//! so their largest values do not fit, and the conversion to a [`ParameterValue`] cannot fail. It
//! would have to change the value or panic.

use std::path::PathBuf;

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
}
