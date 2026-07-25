//! How a Rust type is represented as a ROS 2 parameter value.

use std::{fmt::Display, marker::PhantomData, sync::Arc};

use super::{
    ParameterKind, ParameterRange, ParameterRanges, ParameterValue, ParameterValueError,
    ParameterVariant,
};

/// How a Rust type is represented as a ROS 2 parameter value.
///
/// A ROS 2 parameter always has one of nine types. These are a boolean, an integer, a double, a
/// string, a byte array, and an array of each of the first four. A parameter file, `ros2 param`
/// and nodes in other languages only know those, so any other Rust type has to be stored as one
/// of them. A conversion names that type and translates in both directions.
///
/// A parameter's conversion is fixed when it is declared and carried with it from then on. It is
/// a value rather than a trait implementation, and the orphan rules do not apply to values, so a
/// crate can declare a parameter of a type it does not own. `std::time::Duration` and the types
/// of any other dependency are all reachable this way.
///
/// Every [`ParameterVariant`] describes one, assembled by [`Self::of_variant`], so this is needed
/// only to use a type that has no implementation, or to choose a representation other than the one
/// a type declares for itself.
///
/// The conversion back from a [`ParameterValue`] is fallible, because a parameter value arrives
/// from a parameter file or from a remote `SetParameters` call and cannot be trusted to be
/// representable. A conversion that genuinely cannot fail can return `Ok` unconditionally.
///
/// # Example
///
/// This stores a [`Duration`](std::time::Duration) as a number of seconds. The standard library
/// already has a function for each direction, so the conversion only has to name them.
///
/// ```
/// # use rclrs::*;
/// # use std::time::Duration;
/// let seconds = ParameterConversion::double(Duration::as_secs_f64, Duration::try_from_secs_f64);
///
/// let executor = Context::default().create_basic_executor();
/// let node = executor.create_node("drive_controller")?;
/// let timeout = node
///     .declare_parameter_with("timeout", seconds)
///     .default(Duration::from_millis(500))
///     .mandatory()?;
///
/// assert_eq!(timeout.get(), Duration::from_millis(500));
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # The stored type
///
/// `W` is the type the value is stored as. It rarely needs to be written, except in the signature
/// of a function that returns a conversion:
///
/// ```
/// # use rclrs::*;
/// # use std::time::Duration;
/// fn seconds() -> ParameterConversion<Duration, f64> {
///     ParameterConversion::double(Duration::as_secs_f64, Duration::try_from_secs_f64)
/// }
/// ```
///
/// Having it in the type is what lets [`ParameterBuilder::stored_range`] take a range of that
/// type and refuse any other. It is [`FromVariant`] for a conversion that comes from a
/// [`ParameterVariant`], which has a range of its own instead.
///
/// [`ParameterBuilder::stored_range`]: super::ParameterBuilder::stored_range
pub struct ParameterConversion<T, W = FromVariant> {
    /// The ROS 2 type that a value is stored as.
    kind: ParameterKind,

    /// Turns a value of the Rust type `T` into the ROS 2 value that is stored, which always works.
    to_value: Arc<dyn Fn(&T) -> ParameterValue + Send + Sync>,

    /// Turns a stored ROS 2 value back into the Rust type `T`, or says why it cannot. The value may
    /// come from outside, such as from a parameter file or another node.
    from_value: Arc<dyn Fn(ParameterValue) -> Result<T, String> + Send + Sync>,

    /// The range that applies unless the declaration gives another.
    ranges: ParameterRanges,

    /// Says in words which values are valid, unless the declaration has a text of its own. It is
    /// only shown to the user and not enforced.
    constraints: Option<Arc<str>>,

    /// Only names the stored type for the compiler, there is no such value in here.
    stored: PhantomData<fn() -> W>,
}

// Written out rather than derived, because deriving would ask for `T: Clone` and a conversion is
// clonable whatever it converts.
impl<T, W> Clone for ParameterConversion<T, W> {
    fn clone(&self) -> Self {
        Self {
            kind: self.kind,
            to_value: Arc::clone(&self.to_value),
            from_value: Arc::clone(&self.from_value),
            ranges: self.ranges.clone(),
            constraints: self.constraints.clone(),
            stored: PhantomData,
        }
    }
}

impl<T, W> std::fmt::Debug for ParameterConversion<T, W> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ParameterConversion")
            .field("kind", &self.kind)
            .finish_non_exhaustive()
    }
}

/// Adds the constructor for conversions to one of the nine ROS 2 types.
///
/// - `$name` is the name of the constructor, such as `double`.
/// - `$stored` is the Rust type that holds a value of that ROS 2 type, such as `f64`.
/// - `$described` names the ROS 2 type in the documentation and in error messages.
///
/// `T` is the Rust type of the parameter, which is what the node works with. The constructor takes
/// one function for each direction between `T` and `$stored`.
macro_rules! conversion_constructor {
    ($name:ident, $stored:ty, $described:literal) => {
        impl<T: 'static> ParameterConversion<T, $stored> {
            #[doc = concat!("Stores the Rust type `T` as ", $described, " in ROS 2.")]
            ///
            /// `to` turns the Rust value into the value that ROS 2 stores, and `from` turns the
            /// stored value back into the Rust value. `from` may fail, and its error is reported
            /// as the reason the value was refused.
            pub fn $name<E: Display>(
                to: impl Fn(&T) -> $stored + Send + Sync + 'static,
                from: impl Fn($stored) -> Result<T, E> + Send + Sync + 'static,
            ) -> Self {
                Self::stored_as($described, to, from)
            }
        }
    };
}

conversion_constructor!(boolean, bool, "a boolean");
conversion_constructor!(integer, i64, "an integer");
conversion_constructor!(double, f64, "a double");
conversion_constructor!(string, Arc<str>, "a string");
conversion_constructor!(byte_array, Arc<[u8]>, "a byte array");
conversion_constructor!(boolean_array, Arc<[bool]>, "an array of booleans");
conversion_constructor!(integer_array, Arc<[i64]>, "an array of integers");
conversion_constructor!(double_array, Arc<[f64]>, "an array of doubles");
conversion_constructor!(string_array, Arc<[Arc<str>]>, "an array of strings");

impl<T: 'static, W: StoredType> ParameterConversion<T, W> {
    /// The body of every constructor. `T` is the Rust type of the parameter and `W` holds the
    /// ROS 2 type it is stored as.
    ///
    /// A stored value of another ROS 2 type is refused before it reaches `from`, so a conversion
    /// never sees a value it was not written for.
    fn stored_as<E: Display>(
        described: &'static str,
        to: impl Fn(&T) -> W + Send + Sync + 'static,
        from: impl Fn(W) -> Result<T, E> + Send + Sync + 'static,
    ) -> Self {
        Self {
            kind: W::KIND,
            to_value: Arc::new(move |value| to(value).into_value()),
            from_value: Arc::new(move |value| {
                let kind = value.kind();
                let Some(stored) = W::from_value(value) else {
                    return Err(format!("expected {described}, got {kind:?}"));
                };

                from(stored).map_err(|err| err.to_string())
            }),
            ranges: Default::default(),
            constraints: None,
            stored: PhantomData,
        }
    }
}

impl<T: 'static, W> ParameterConversion<T, W> {
    /// Describes in words which values are valid, for rules that a range cannot express.
    ///
    /// The text becomes the `additional_constraints` in the descriptor of every parameter that is
    /// declared with this conversion, which `ros2 param describe` shows. A declaration can replace
    /// it with [`ParameterBuilder::constraints`].
    ///
    /// The text is only shown, so the conversion itself has to refuse an invalid value:
    ///
    /// ```
    /// # use rclrs::*;
    /// # use std::{net::Ipv4Addr, sync::Arc};
    /// let address = ParameterConversion::string(
    ///     |address: &Ipv4Addr| address.to_string().into(),
    ///     |stored: Arc<str>| stored.parse::<Ipv4Addr>(),
    /// )
    /// .with_constraints("an IPv4 address, such as 192.168.0.1");
    /// ```
    ///
    /// [`ParameterBuilder::constraints`]: super::ParameterBuilder::constraints
    pub fn with_constraints(mut self, constraints: impl Into<Arc<str>>) -> Self {
        self.constraints = Some(constraints.into());
        self
    }

    /// The text that describes which values are valid, if there is one.
    pub fn constraints(&self) -> Option<&str> {
        self.constraints.as_deref()
    }

    /// The ROS 2 type that the Rust type `T` is stored as.
    pub fn kind(&self) -> ParameterKind {
        self.kind
    }

    /// Converts a value of the Rust type `T` into the ROS 2 value that is stored.
    pub fn to_value(&self, value: &T) -> ParameterValue {
        (self.to_value)(value)
    }

    /// Converts a stored ROS 2 value back into the Rust type `T`.
    ///
    /// This fails with the reason if the value has another ROS 2 type, or if `T` cannot represent
    /// it.
    pub fn from_value(&self, value: ParameterValue) -> Result<T, String> {
        (self.from_value)(value)
    }

    /// Converts a ROS 2 value that is meant for a parameter with this conversion into the Rust
    /// type `T`. Unlike [`Self::from_value`], it reports a value of another ROS 2 type as an error
    /// of its own, [`ParameterValueError::TypeMismatch`].
    ///
    /// A value from a parameter file or from another node arrives as one of the nine ROS 2 types.
    /// That does not identify a Rust type. An integer may not fit a [`u16`] and a string may not
    /// name an enum variant, so the conversion itself decides.
    pub(super) fn convert(&self, value: ParameterValue) -> Result<T, ParameterValueError> {
        if self.kind != ParameterKind::Dynamic && self.kind != value.kind() {
            return Err(ParameterValueError::TypeMismatch);
        }

        self.from_value(value).map_err(ParameterValueError::Invalid)
    }

    /// The range that the Rust type `T` itself asks for, in terms of the stored ROS 2 value.
    pub(super) fn ranges(&self) -> &ParameterRanges {
        &self.ranges
    }

    /// The same conversion without its stored type, which matters only while a range is chosen.
    pub(super) fn erase(self) -> ParameterConversion<T> {
        ParameterConversion {
            kind: self.kind,
            to_value: self.to_value,
            from_value: self.from_value,
            ranges: self.ranges,
            constraints: self.constraints,
            stored: PhantomData,
        }
    }
}

impl<T: ParameterVariant> ParameterConversion<T> {
    /// The conversion a [`ParameterVariant`] describes for itself.
    ///
    /// Assembled from the type's kind, its default range, its constraints and its own `Into` and
    /// `TryFrom`, so the trait states those once and there is no second way to say the same thing.
    /// Every parameter declared by naming its type alone uses this.
    pub fn of_variant() -> Self {
        Self {
            kind: T::kind(),
            to_value: Arc::new(|value: &T| value.clone().into()),
            from_value: Arc::new(|value| T::try_from(value).map_err(|err| err.to_string())),
            ranges: T::Range::default().into(),
            constraints: T::type_constraints(),
            stored: PhantomData,
        }
    }
}

/// Stands in for the stored type of a conversion that comes from a [`ParameterVariant`].
///
/// It is not a [`StoredType`], because such a type describes its own range.
pub struct FromVariant(());

/// A Rust type that ROS 2 stores directly, and that a [`ParameterConversion`] can convert to.
///
/// Implemented for each of the ROS 2 parameter types and not meant to be implemented elsewhere.
pub trait StoredType: sealed::Sealed + Sized + 'static {
    /// How the values can be limited. This is `()` for a type that ROS 2 has no ranges for.
    type Range: Into<ParameterRanges> + Default + Clone;

    /// The ROS 2 type itself.
    #[doc(hidden)]
    const KIND: ParameterKind;

    /// Wraps this Rust value in the variant of [`ParameterValue`] for its ROS 2 type.
    #[doc(hidden)]
    fn into_value(self) -> ParameterValue;

    /// Takes the Rust value out of a [`ParameterValue`], or returns `None` if that holds another
    /// ROS 2 type.
    #[doc(hidden)]
    fn from_value(value: ParameterValue) -> Option<Self>;
}

/// Implements [`StoredType`] for the Rust type that holds one of the nine ROS 2 types.
///
/// - `$stored` is that Rust type, such as `f64`.
/// - `$variant` is the ROS 2 type, by the name that [`ParameterKind`] and [`ParameterValue`] both
///   use for it, such as `Double`.
/// - `$range` is how its values can be limited. ROS 2 only has ranges for integers and doubles, so
///   it is `()` for all other types.
///
/// It also implements `Sealed`, a private trait that [`StoredType`] requires. No other crate can
/// implement that one, so the ROS 2 types listed below are the only stored types.
macro_rules! stored_type {
    ($stored:ty, $variant:ident, $range:ty) => {
        impl sealed::Sealed for $stored {}

        impl StoredType for $stored {
            type Range = $range;

            const KIND: ParameterKind = ParameterKind::$variant;

            fn into_value(self) -> ParameterValue {
                ParameterValue::$variant(self)
            }

            fn from_value(value: ParameterValue) -> Option<Self> {
                match value {
                    ParameterValue::$variant(value) => Some(value),
                    _ => None,
                }
            }
        }
    };
}

stored_type!(bool, Bool, ());
stored_type!(i64, Integer, ParameterRange<i64>);
stored_type!(f64, Double, ParameterRange<f64>);
stored_type!(Arc<str>, String, ());
stored_type!(Arc<[u8]>, ByteArray, ());
stored_type!(Arc<[bool]>, BoolArray, ());
stored_type!(Arc<[i64]>, IntegerArray, ());
stored_type!(Arc<[f64]>, DoubleArray, ());
stored_type!(Arc<[Arc<str>]>, StringArray, ());

mod sealed {
    pub trait Sealed {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Context, CreateBasicExecutor, DeclarationError, ParameterRange, ParameterValueError,
    };
    use std::time::Duration;

    /// Conversion for `std::time::Duration` stored as a number of seconds
    fn seconds() -> ParameterConversion<Duration, f64> {
        ParameterConversion::double(Duration::as_secs_f64, Duration::try_from_secs_f64)
    }

    fn node(name: &str) -> crate::Node {
        Context::default()
            .create_basic_executor()
            .create_node(name)
            .unwrap()
    }

    /// `Duration` belongs to `std` and so can never implement `ParameterVariant`. Saying how it
    /// is represented is enough to declare it, to read and write it as itself through a handle,
    /// and to reach it through the undeclared API, which has no type to dispatch on either.
    #[test]
    fn test_a_foreign_type_can_be_a_parameter() {
        let node = node("foreign_type");

        let timeout = node
            .declare_parameter_with("timeout", seconds())
            .default(Duration::from_millis(500))
            .mandatory()
            .unwrap();

        assert_eq!(timeout.get(), Duration::from_millis(500));
        timeout.set(Duration::from_secs(2)).unwrap();
        assert_eq!(timeout.get(), Duration::from_secs(2));

        let undeclared = node.use_undeclared_parameters();

        // What is stored is the representation, which is what a parameter file would contain and
        // what `ros2 param get` reports.
        assert_eq!(undeclared.get::<f64>("timeout"), Some(2.0));

        // Given the conversion, the undeclared API reads and writes it as a `Duration` too.
        assert_eq!(
            undeclared.get_with("timeout", &seconds()),
            Some(Duration::from_secs(2))
        );

        undeclared
            .set_with("timeout", Duration::from_secs(3), &seconds())
            .unwrap();

        assert_eq!(timeout.get(), Duration::from_secs(3));
    }

    /// The conversion decides the range's units too, since the range constrains the stored value.
    #[test]
    fn test_a_range_applies_to_the_stored_value() {
        let node = node("foreign_range");

        let timeout = node
            .declare_parameter_with("timeout", seconds())
            .default(Duration::from_secs(1))
            // `Duration` has no `ParameterVariant` impl and so no `Range` of its own to name.
            // The bounds are written in what the conversion stores, which here is seconds.
            .stored_range(ParameterRange {
                lower: Some(0.0),
                upper: Some(5.0),
                step: None,
            })
            .mandatory()
            .unwrap();

        assert!(timeout.set(Duration::from_secs(4)).is_ok());

        assert!(matches!(
            timeout.set(Duration::from_secs(6)),
            Err(ParameterValueError::OutOfRange)
        ));
    }

    /// A value already set before the declaration has to pass through the conversion too. One
    /// that cannot fails the declaration rather than waiting to panic on the first read, which is
    /// what a negative number of seconds would otherwise do.
    #[test]
    fn test_a_prior_value_the_conversion_refuses() {
        let node = node("foreign_refused");

        node.use_undeclared_parameters()
            .set("timeout", -1.0)
            .unwrap();

        let err = node
            .declare_parameter_with("timeout", seconds())
            .default(Duration::from_secs(1))
            .mandatory()
            .err()
            .unwrap();

        assert!(matches!(err, DeclarationError::InvalidPriorValue(_)));
    }

    /// A type that does implement `ParameterVariant` keeps working through the conversion it
    /// describes for itself, which is what `declare_parameter` uses.
    #[test]
    fn test_a_variant_supplies_its_own_conversion() {
        let conversion = ParameterConversion::<f64>::of_variant();
        assert_eq!(conversion.kind(), ParameterKind::Double);
        assert_eq!(conversion.to_value(&1.5), ParameterValue::Double(1.5));
        assert_eq!(conversion.from_value(ParameterValue::Double(1.5)), Ok(1.5));
        assert!(conversion.from_value(ParameterValue::Bool(true)).is_err());
    }

    /// Whatever `set` accepts has to be readable afterwards. `Duration::MAX` rounds up to a
    /// number of seconds that no longer converts back.
    #[test]
    fn test_set_refuses_a_value_that_would_not_read_back() {
        let node = node("round_trip_set");

        let timeout = node
            .declare_parameter_with("timeout", seconds())
            .default(Duration::from_secs(1))
            .mandatory()
            .unwrap();

        assert!(matches!(
            timeout.set(Duration::MAX),
            Err(ParameterValueError::Invalid(_))
        ));

        assert_eq!(timeout.get(), Duration::from_secs(1));

        let optional = node
            .declare_parameter_with("optional", seconds())
            .optional()
            .unwrap();

        assert!(optional.set(Duration::MAX).is_err());
        assert_eq!(optional.get(), None);
    }

    #[test]
    fn test_a_default_that_would_not_read_back_fails_the_declaration() {
        let node = node("round_trip_default");

        let result = node
            .declare_parameter_with("timeout", seconds())
            .default(Duration::MAX)
            .mandatory();

        assert!(matches!(
            result.err(),
            Some(DeclarationError::InitialValueRejected(_))
        ));
    }

    /// The literals in the range take the stored type, so nothing falls back to `i32`, and a
    /// conversion may be a closure that captures what it needs.
    #[test]
    fn test_a_range_is_in_the_stored_type() {
        let node = node("stored_range");
        let per_second = 1000;

        let milliseconds = ParameterConversion::integer(
            move |value: &Duration| value.as_secs() as i64 * per_second,
            move |stored| u64::try_from(stored / per_second).map(Duration::from_secs),
        );

        let timeout = node
            .declare_parameter_with("timeout", milliseconds)
            .default(Duration::from_secs(1))
            .stored_range(ParameterRange {
                lower: Some(0),
                upper: Some(5_000_000_000),
                step: None,
            })
            .mandatory()
            .unwrap();

        // Both are above `i32::MAX` once stored.
        assert!(timeout.set(Duration::from_secs(3_000_000)).is_ok());

        assert!(matches!(
            timeout.set(Duration::from_secs(6_000_000)),
            Err(ParameterValueError::OutOfRange)
        ));
    }
}
