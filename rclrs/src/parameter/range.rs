use crate::{DeclarationError, ParameterValue, ParameterVariant};
use ros_env::rcl_interfaces::msg::rmw::{FloatingPointRange, IntegerRange};
use rosidl_runtime_rs::{seq, BoundedSequence};
use std::ops::{Range, RangeFrom, RangeFull, RangeInclusive, RangeTo, RangeToInclusive};

impl From<ParameterRange<f64>> for ParameterRanges {
    fn from(params: ParameterRange<f64>) -> Self {
        Self {
            float: Some(params),
            ..Default::default()
        }
    }
}

impl From<ParameterRange<i64>> for ParameterRanges {
    fn from(params: ParameterRange<i64>) -> Self {
        Self {
            integer: Some(params),
            ..Default::default()
        }
    }
}

impl From<()> for ParameterRanges {
    fn from(_empty: ()) -> Self {
        Self::default()
    }
}

/// Contains all the possible type of ranges that can be applied to a value.
/// Usually only one of these ranges will be applied, but all have to be stored since:
///
/// * A dynamic parameter can change its type at runtime, in which case a different range could be
///   applied.
/// * Introspection through service calls requires all the ranges to be reported to the user.
#[derive(Clone, Debug, Default)]
pub struct ParameterRanges {
    float: Option<ParameterRange<f64>>,
    integer: Option<ParameterRange<i64>>,
}

impl ParameterRanges {
    pub(crate) fn to_descriptor_ranges(
        &self,
    ) -> (
        BoundedSequence<IntegerRange, 1>,
        BoundedSequence<FloatingPointRange, 1>,
    ) {
        let int_range = self
            .integer
            .as_ref()
            .map(|range| {
                // Converting step to a positive value is safe because declaring a parameter with a
                // negative step is not allowed.
                // TODO(luca) explore changing step into a positive value in the generic definition to
                // make negative steps a compile error.
                if range.is_default() {
                    Default::default()
                } else {
                    seq![1 # IntegerRange {
                        from_value: range.lower.unwrap_or(i64::MIN),
                        to_value: range.upper.unwrap_or(i64::MAX),
                        step: range.step.unwrap_or(0).try_into().unwrap(),
                    }]
                }
            })
            .unwrap_or_default();
        let float_range = self
            .float
            .as_ref()
            .map(|range| {
                if range.is_default() {
                    Default::default()
                } else {
                    seq![1 # FloatingPointRange {
                        from_value: range.lower.unwrap_or(f64::NEG_INFINITY),
                        to_value: range.upper.unwrap_or(f64::INFINITY),
                        step: range.step.unwrap_or(0.0),
                    }]
                }
            })
            .unwrap_or_default();
        (int_range, float_range)
    }

    pub(crate) fn validate(&self) -> Result<(), DeclarationError> {
        if let Some(integer) = &self.integer {
            integer.validate()?;
        }
        if let Some(float) = &self.float {
            float.validate()?;
        }
        Ok(())
    }

    pub(crate) fn in_range(&self, value: &ParameterValue) -> bool {
        match value {
            ParameterValue::Integer(v) => {
                if let Some(range) = &self.integer {
                    if !range.in_range(*v) {
                        return false;
                    }
                }
            }
            ParameterValue::Double(v) => {
                if let Some(range) = &self.float {
                    if !range.in_range(*v) {
                        return false;
                    }
                }
            }
            _ => {}
        }
        true
    }
}

/// Describes the range for paramter type T.
///
/// A Rust range such as `0.0..=1.0` converts into one of these. Both bounds are part of the range,
/// as in ROS 2, so a range that excludes its end only converts for integers.
#[derive(Clone, Debug, Default)]
pub struct ParameterRange<T: ParameterVariant + PartialOrd> {
    /// Lower limit, if set the parameter must be >= l.
    pub lower: Option<T>,
    /// Upper limit, if set the parameter must be <= u.
    pub upper: Option<T>,
    /// Step size, if set the parameter must be within an integer number of steps of size `step`
    /// from `lower`, or equal to the upper limit if set.
    ///
    /// A step needs a lower limit, because that is where ROS 2 starts counting. Declaring a
    /// parameter with a step and no lower limit fails with [`DeclarationError::InvalidRange`].
    ///
    /// Example:
    /// If lower is `Some(0)`, upper is `Some(10)` and step is `Some(3)`, acceptable values are:
    /// `[0, 3, 6, 9, 10]`.
    pub step: Option<T>,
}

impl<T: ParameterVariant + PartialOrd> ParameterRange<T> {
    /// Sets the step, which is the distance between the valid values. See [`Self::step`].
    ///
    /// A Rust range has no step, so this adds one to a range that was converted from it:
    ///
    /// ```
    /// # use rclrs::ParameterRange;
    /// // Allows 0, 5 and 10
    /// let range = ParameterRange::from(0..=10).with_step(5);
    /// ```
    pub fn with_step(mut self, step: T) -> Self {
        self.step = Some(step);
        self
    }
}

impl<T: ParameterVariant + PartialOrd + Default> ParameterRange<T> {
    fn is_default(&self) -> bool {
        self.lower.is_none() && self.upper.is_none() && self.step.is_none()
    }

    /// Whether the value lies between the bounds, or on one of them.
    ///
    /// Every comparison with `NaN` is false, so this asks whether the value is inside and not
    /// whether it is outside. That way, `NaN` is refused as soon as there is a bound.
    fn inside_boundary(&self, value: &T) -> bool {
        let above_lower = self.lower.as_ref().is_none_or(|l| value >= l);
        let below_upper = self.upper.as_ref().is_none_or(|u| value <= u);

        above_lower && below_upper
    }

    /// Checks the range itself when a parameter is declared, before any value is compared with it.
    fn validate(&self) -> Result<(), DeclarationError> {
        // Each bound has to lie within the range. This fails if the lower bound is above the upper
        // one, and also if a bound is `NaN`.
        let mut bounds = self.lower.iter().chain(&self.upper);
        let bounds_are_valid = bounds.all(|bound| self.inside_boundary(bound));

        // The steps start at the lower bound, so there has to be one
        let step_is_valid = match &self.step {
            Some(step) => self.lower.is_some() && step > &T::default(),
            None => true,
        };

        if bounds_are_valid && step_is_valid {
            Ok(())
        } else {
            Err(DeclarationError::InvalidRange)
        }
    }
}

impl ParameterRange<i64> {
    fn in_range(&self, value: i64) -> bool {
        if !self.inside_boundary(&value) {
            return false;
        }
        if self.upper.is_some_and(|u| u == value) {
            return true;
        }
        if let (Some(l), Some(s)) = (self.lower, self.step) {
            // The distance to the lower bound may not fit an `i64`, for example if the bound is
            // negative and another node sends a very large value
            let distance = i128::from(value) - i128::from(l);

            if distance % i128::from(s) != 0 {
                return false;
            }
        }
        true
    }
}

impl ParameterRange<f64> {
    /// Whether two values are equal except for a small rounding error, which is allowed at the
    /// bounds and steps of a range.
    ///
    /// This is the same comparison as in rclcpp, the C++ client library, except for infinity. The
    /// allowed error grows with the values, so there infinity is close to every other number.
    fn are_close(v1: f64, v2: f64) -> bool {
        const ULP_TOL: f64 = 100.0;

        if v1.is_infinite() || v2.is_infinite() {
            return v1 == v2;
        }

        (v1 - v2).abs() <= (f64::EPSILON * (v1 + v2).abs() * ULP_TOL)
    }

    fn in_range(&self, value: f64) -> bool {
        if self.upper.is_some_and(|u| Self::are_close(u, value))
            || self.lower.is_some_and(|l| Self::are_close(l, value))
        {
            return true;
        }
        if !self.inside_boundary(&value) {
            return false;
        }
        if let (Some(l), Some(s)) = (self.lower, self.step) {
            if !Self::are_close(((value - l) / s).round() * s + l, value) {
                return false;
            }
        }
        true
    }
}

// Conversions from the Rust ranges, so that a range can be written as `0.0..=1.0`. A ROS 2 range
// includes both of its ends, so these four mean exactly the same in ROS 2.

impl<T: ParameterVariant + PartialOrd> From<RangeInclusive<T>> for ParameterRange<T> {
    fn from(range: RangeInclusive<T>) -> Self {
        let (lower, upper) = range.into_inner();

        Self {
            lower: Some(lower),
            upper: Some(upper),
            step: None,
        }
    }
}

impl<T: ParameterVariant + PartialOrd> From<RangeFrom<T>> for ParameterRange<T> {
    fn from(range: RangeFrom<T>) -> Self {
        Self {
            lower: Some(range.start),
            upper: None,
            step: None,
        }
    }
}

impl<T: ParameterVariant + PartialOrd> From<RangeToInclusive<T>> for ParameterRange<T> {
    fn from(range: RangeToInclusive<T>) -> Self {
        Self {
            lower: None,
            upper: Some(range.end),
            step: None,
        }
    }
}

impl<T: ParameterVariant + PartialOrd> From<RangeFull> for ParameterRange<T> {
    fn from(_: RangeFull) -> Self {
        Self {
            lower: None,
            upper: None,
            step: None,
        }
    }
}

// A range that excludes its end only converts for integers, where `0..10` is the same as `0..=9`.
// There are deliberately no such conversions for floats. The closest float below the end would not
// keep the end out, because values that are close to a bound are accepted. Any bound further down
// would refuse valid values and look odd in the descriptor.

/// Implements the conversion from ranges that exclude their end, for integer types.
macro_rules! integer_ranges_without_end {
    ($($t:ty),*) => { $(
        impl From<Range<$t>> for ParameterRange<$t> {
            fn from(range: Range<$t>) -> Self {
                Self::excluding_end(Some(range.start), range.end)
            }
        }

        impl From<RangeTo<$t>> for ParameterRange<$t> {
            fn from(range: RangeTo<$t>) -> Self {
                Self::excluding_end(None, range.end)
            }
        }

        impl ParameterRange<$t> {
            /// The range up to the last integer before `end`.
            fn excluding_end(lower: Option<$t>, end: $t) -> Self {
                match end.checked_sub(1) {
                    Some(upper) => Self {
                        lower,
                        upper: Some(upper),
                        step: None,
                    },
                    // There is no integer below `end`, so the range is empty. A conversion cannot
                    // fail, so this returns bounds in the wrong order, which the declaration
                    // refuses.
                    None => Self {
                        lower: Some(<$t>::MAX),
                        upper: Some(<$t>::MIN),
                        step: None,
                    },
                }
            }
        }
    )* };
}

integer_ranges_without_end!(i64, i8, i16, i32, u8, u16, u32);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Context, CreateBasicExecutor, ParameterValueError};

    /// The distance between a negative lower bound and a large value does not fit an `i64`.
    #[test]
    fn test_a_step_is_checked_far_from_the_lower_bound() {
        let range = ParameterRange::from(-10..).with_step(5);

        assert!(range.in_range(i64::MAX - 2));
        assert!(!range.in_range(i64::MAX));
    }

    #[test]
    fn test_a_step_needs_a_lower_bound() {
        let without_lower = ParameterRange::from(..=100).with_step(10);
        assert_eq!(
            without_lower.validate(),
            Err(DeclarationError::InvalidRange)
        );

        let with_lower = ParameterRange::from(0..=100).with_step(10);
        assert_eq!(with_lower.validate(), Ok(()));
    }

    #[test]
    fn test_rust_ranges_convert_to_parameter_ranges() {
        fn bounds<T: ParameterVariant + PartialOrd>(
            range: impl Into<ParameterRange<T>>,
        ) -> (Option<T>, Option<T>) {
            let range = range.into();
            (range.lower, range.upper)
        }

        assert_eq!(bounds(0.0..=1.0), (Some(0.0), Some(1.0)));
        assert_eq!(bounds(1024..), (Some(1024), None));
        assert_eq!(bounds(..=0.0), (None, Some(0.0)));
        assert_eq!(bounds::<i64>(..), (None, None));

        // These exclude their end, so they stop one integer earlier
        assert_eq!(bounds(0..10), (Some(0), Some(9)));
        assert_eq!(bounds(..10), (None, Some(9)));
    }

    #[test]
    fn test_an_empty_rust_range_fails_the_declaration() {
        let node = Context::default()
            .create_basic_executor()
            .create_node("empty_ranges")
            .unwrap();

        let empty = [
            ParameterRange::from(5..5),
            ParameterRange::from(..i64::MIN),
            ParameterRange::from(i64::MIN..i64::MIN),
        ];

        for range in empty {
            let declared = node
                .declare_parameter("empty")
                .default(i64::MIN)
                .range(range)
                .mandatory();

            assert!(matches!(
                declared.err(),
                Some(DeclarationError::InvalidRange)
            ));
        }
    }

    #[test]
    fn test_a_range_refuses_nan_and_infinity() {
        let node = Context::default()
            .create_basic_executor()
            .create_node("range_nan_infinity")
            .unwrap();

        let range = |lower, upper| ParameterRange {
            lower: Some(lower),
            upper: Some(upper),
            step: None,
        };

        let speed = node
            .declare_parameter::<f64>("speed")
            .default(0.5)
            .range(range(0.0, 1.0))
            .mandatory()
            .unwrap();

        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(matches!(
                speed.set(value),
                Err(ParameterValueError::OutOfRange)
            ));
        }

        // An infinite bound allows infinity, but does not disable the other bound
        let distance = node
            .declare_parameter::<f64>("distance")
            .default(0.5)
            .range(range(0.0, f64::INFINITY))
            .mandatory()
            .unwrap();

        assert!(distance.set(f64::INFINITY).is_ok());
        assert!(distance.set(-5.0).is_err());

        // Nothing can be compared with a bound that is NaN
        let invalid = node
            .declare_parameter::<f64>("invalid")
            .default(0.5)
            .range(range(0.0, f64::NAN))
            .mandatory();

        assert!(matches!(
            invalid.err(),
            Some(DeclarationError::InvalidRange)
        ));
    }
}
