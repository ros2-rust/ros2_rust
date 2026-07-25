mod cell;
mod conversion;
mod override_map;
mod range;
mod service;
mod set;
mod std_types;
mod value;

use cell::*;
pub use conversion::*;
pub(crate) use override_map::*;
pub use range::*;
use service::*;
pub use set::*;
pub use value::*;

use ros_env::rcl_interfaces::msg::rmw::ParameterType;

use crate::{
    call_string_getter_with_rcl_node, rcl_bindings::*, Node, RclrsError, ENTITY_LIFECYCLE_MUTEX,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Debug,
    marker::PhantomData,
    sync::{Arc, Mutex, Weak},
};
use tokio::sync::watch;

// This module implements the core logic of parameters in rclrs.
// The implementation is fairly different from the existing ROS 2 client libraries. A detailed
// explanation of the core differences and why they have been implemented is available at:
// https://github.com/ros2-rust/ros2_rust/pull/332
// Among the most relevant ones:
//
// * Parameter declaration returns an object which will be the main accessor to the parameter,
//   providing getters and, except for read only parameters, setters. Object destruction will
//   undeclare the parameter.
// * Declaration uses a builder pattern to specify ranges, description, human readable constraints
//   instead of an ParameterDescriptor argument.
// * Parameters properties of read only and dynamic are embedded in their type rather than being a
//   boolean parameter.
// * There are no runtime exceptions for common cases such as undeclared parameter, already
//   declared, or uninitialized.
// * There is no "parameter not set" type, users can instead decide to have a `Mandatory` parameter
//   that must always have a value or `Optional` parameter that can be unset.
// * Explicit API for access to undeclared parameters by having a
//   `node.use_undeclared_parameters()` API that allows access to all parameters.

/// Options that can be attached to a parameter, such as description, ranges.
/// Some of this data will be used to populate the ParameterDescriptor, the ROS 2 message that
/// describes a parameter to other nodes and to tools such as `ros2 param describe`.
///
/// The range is held in the erased [`ParameterRanges`] form that the descriptor and every range
/// check use, because a range constrains the stored value rather than the Rust type it is read
/// back as.
#[derive(Clone, Debug, Default)]
pub(crate) struct ParameterOptions {
    /// What the parameter is for, in words.
    description: Arc<str>,

    /// Rules for the value that a range cannot express, in words. ROS 2 shows this text to the
    /// user but does not enforce it.
    constraints: Arc<str>,

    /// The range that every value has to be in. It has no limits if the parameter has no range.
    ranges: ParameterRanges,
}

/// Builder used to declare a parameter. Obtain this by calling
/// [`crate::NodeState::declare_parameter`].
///
/// `W` is the type the value is stored as, see [`ParameterConversion`].
#[must_use]
pub struct ParameterBuilder<'a, T, W = FromVariant> {
    /// The name within the node, which is also what parameter files and `ros2 param` use. Dots
    /// group related parameters, as in `wheel.radius`.
    name: Arc<str>,

    /// The value from the code, for when nobody gave another one.
    default_value: Option<T>,

    /// How the value is represented as a parameter value. Chosen at declaration and carried by
    /// every handle the declaration hands out.
    conversion: ParameterConversion<T>,

    /// Whether to disregard a value from the command line or a parameter file.
    ignore_override: bool,

    /// Whether a value that was set before the declaration may be dropped if it cannot be used.
    /// Otherwise the declaration fails.
    discard_mismatching_prior_value: bool,

    /// Chooses the initial value from the default, the override and the prior value.
    discriminator: DiscriminatorFunction<'a, T>,

    /// The description, constraints and ranges, which other nodes can ask for.
    options: ParameterOptions,

    /// The parameters and overrides of the node that the parameter is declared on.
    interface: &'a ParameterInterface,

    /// The user's own check. It runs on the initial value and on every value that is set later.
    validate: Option<ValidateCallback<T>>,

    /// Keeps the stored type, so that [`Self::stored_range`] only takes a range of that type.
    stored: PhantomData<fn() -> W>,
}

impl<'a, T: Clone + Send + Sync + 'static, W> ParameterBuilder<'a, T, W> {
    /// Sets the default value for the parameter. The parameter value will be
    /// initialized to this if no command line override was given for this
    /// parameter and if the parameter also had no value prior to being
    /// declared.
    ///
    /// To customize how the initial value of the parameter is chosen, you can
    /// provide a custom function with the method [`Self::discriminate()`]. By
    /// default, the initial value will be chosen as
    /// `default_value < override_value < prior_value` in order of increasing
    /// preference.
    pub fn default(mut self, value: T) -> Self {
        self.default_value = Some(value);
        self
    }

    /// Ignore any override that was given for this parameter.
    ///
    /// If you also use [`Self::discriminate()`], the
    /// [`AvailableValues::override_value`] field given to the discriminator
    /// will be [`None`] even if the user had provided an override.
    pub fn ignore_override(mut self) -> Self {
        self.ignore_override = true;
        self
    }

    /// If the parameter was set to a value before being declared and that value
    /// cannot be used for this declaration, discard it instead of emitting a
    /// [`DeclarationError::PriorValueTypeMismatch`] or a
    /// [`DeclarationError::InvalidPriorValue`].
    ///
    /// A prior value that can be used will still be provided to the
    /// discriminator.
    pub fn discard_mismatching_prior_value(mut self) -> Self {
        self.discard_mismatching_prior_value = true;
        self
    }

    /// Decide what the initial value for the parameter will be based on the
    /// available `default_value`, `override_value`, or `prior_value`.
    ///
    /// The default discriminator is [`default_initial_value_discriminator()`].
    pub fn discriminate<F>(mut self, f: F) -> Self
    where
        F: FnOnce(AvailableValues<T>) -> Option<T> + 'a,
    {
        self.discriminator = Box::new(f);
        self
    }

    /// Sets the parameter's human readable description.
    pub fn description(mut self, description: impl Into<Arc<str>>) -> Self {
        self.options.description = description.into();
        self
    }

    /// Sets the parameter's human readable constraints.
    /// These are not enforced by the library but are displayed on parameter description requests
    /// and can be used by integrators to understand complex constraints.
    ///
    /// This replaces the text that comes with the parameter's type, from
    /// [`ParameterVariant::type_constraints`] or [`ParameterConversion::with_constraints`].
    pub fn constraints(mut self, constraints: impl Into<Arc<str>>) -> Self {
        self.options.constraints = constraints.into();
        self
    }

    /// Registers a validation callback that can reject parameter changes.
    /// Called during declaration (for the initial value) and on every subsequent
    /// set operation (both programmatic and via service calls).
    /// For optional parameters, this is not called on `unset()`, use
    /// `MandatoryParameter` to prevent clearing.
    /// Must have no side effects — use [`MandatoryParameter::on_change`] or
    /// [`OptionalParameter::on_change`] for reactions.
    pub fn validate(
        mut self,
        callback: impl Fn(&T) -> Result<(), String> + Send + Sync + 'static,
    ) -> Self {
        self.validate = Some(Arc::new(callback));
        self
    }

    /// Declares the parameter as a Mandatory parameter, that must always have a value.
    ///
    /// ## See also
    /// * [`Self::optional()`]
    /// * [`Self::read_only()`]
    pub fn mandatory(self) -> Result<MandatoryParameter<T>, DeclarationError> {
        self.try_into()
    }

    /// Declares the parameter as a ReadOnly parameter, that cannot be edited.
    ///
    /// # See also
    /// * [`Self::optional()`]
    /// * [`Self::mandatory()`]
    pub fn read_only(self) -> Result<ReadOnlyParameter<T>, DeclarationError> {
        self.try_into()
    }

    /// Declares the parameter as an Optional parameter, that can be unset.
    ///
    /// This will never return the [`DeclarationError::NoValueAvailable`] variant.
    ///
    /// ## See also
    /// * [`Self::mandatory()`]
    /// * [`Self::read_only()`]
    pub fn optional(self) -> Result<OptionalParameter<T>, DeclarationError> {
        self.try_into()
    }
}

impl<T: ParameterVariant> ParameterBuilder<'_, T> {
    /// Sets the range for the parameter, in the terms of its own type.
    ///
    /// Values outside the range are refused. The range is also part of the parameter's descriptor,
    /// which is how other nodes and `ros2 param describe` can see it.
    ///
    /// The range can be written as a Rust range:
    ///
    /// ```
    /// # use rclrs::*;
    /// # let node = Context::default().create_basic_executor().create_node("range")?;
    /// let gain = node.declare_parameter("gain").default(0.5).range(0.0..=1.0).mandatory()?;
    /// let port = node.declare_parameter::<u16>("port").default(8080).range(1024..).mandatory()?;
    ///
    /// // A Rust range has no step, so that is added to the converted range
    /// let angle = node
    ///     .declare_parameter("angle")
    ///     .default(90)
    ///     .range(ParameterRange::from(0..=360).with_step(45))
    ///     .mandatory()?;
    /// # Ok::<(), RclrsError>(())
    /// ```
    ///
    /// A range in ROS 2 always includes both of its ends. For integers, `0..10` is therefore
    /// stored as `0..=9`. For floats there is no such value to stop at, so `0.0..10.0` does not
    /// compile. Use `0.0..=10.0`, and [`Self::validate`] if the end itself has to be refused.
    ///
    /// Only available where the type describes a range of its own, which is what keeps the bounds
    /// in the units the parameter is read back in and makes a literal that does not fit a compile
    /// error. A parameter declared with a [`ParameterConversion`] has no `Range` to name and uses
    /// [`Self::stored_range`] instead.
    pub fn range(mut self, range: impl Into<T::Range>) -> Self {
        let range: T::Range = range.into();
        self.options.ranges = range.into();
        self
    }
}

impl<T, W: StoredType> ParameterBuilder<'_, T, W> {
    /// Sets the range for the parameter, in the terms its conversion stores it in.
    ///
    /// This is for a parameter declared with a [`ParameterConversion`]. [`Self::range`] is the
    /// one for a type that describes a range of its own. Both accept Rust ranges.
    ///
    /// ```
    /// # use rclrs::*;
    /// # use std::time::Duration;
    /// # let node = Context::default().create_basic_executor().create_node("stored_range")?;
    /// let seconds = ParameterConversion::double(Duration::as_secs_f64, Duration::try_from_secs_f64);
    /// let timeout = node
    ///     .declare_parameter_with("timeout", seconds)
    ///     .default(Duration::from_secs(1))
    ///     .stored_range(0.0..=5.0)
    ///     .mandatory()?;
    /// # Ok::<(), RclrsError>(())
    /// ```
    ///
    /// A range of any other type does not compile. The value here is stored as a double, so its
    /// bounds cannot be integers:
    ///
    /// ```compile_fail
    /// # use rclrs::*;
    /// # use std::time::Duration;
    /// # let node = Context::default().create_basic_executor().create_node("stored_range")?;
    /// let seconds = ParameterConversion::double(Duration::as_secs_f64, Duration::try_from_secs_f64);
    /// let timeout = node
    ///     .declare_parameter_with("timeout", seconds)
    ///     .default(Duration::from_secs(1))
    ///     .stored_range(0..=5)
    ///     .mandatory()?;
    /// # Ok::<(), RclrsError>(())
    /// ```
    pub fn stored_range(mut self, range: impl Into<W::Range>) -> Self {
        let range: W::Range = range.into();
        self.options.ranges = range.into();
        self
    }
}

impl<T> ParameterBuilder<'_, Arc<[T]>>
where
    Arc<[T]>: ParameterVariant,
{
    /// Sets the default for an array-like parameter from an iterable.
    pub fn default_from_iter(mut self, default_value: impl IntoIterator<Item = T>) -> Self {
        self.default_value = Some(default_value.into_iter().collect());
        self
    }
}

impl ParameterBuilder<'_, Arc<[Arc<str>]>> {
    /// Sets the default for the parameter from a string-like array.
    pub fn default_string_array<U>(mut self, default_value: U) -> Self
    where
        U: IntoIterator,
        U::Item: Into<Arc<str>>,
    {
        self.default_value = Some(default_value.into_iter().map(|v| v.into()).collect());
        self
    }
}

/// This struct is given to the discriminator function of the
/// [`ParameterBuilder`] so it knows what values are available to choose from.
pub struct AvailableValues<'a, T> {
    /// The value given to the parameter builder as the default value.
    pub default_value: Option<T>,
    /// The value given as an override value, usually as a command line argument.
    pub override_value: Option<T>,
    /// A prior value that the parameter was set to before it was declared.
    pub prior_value: Option<T>,
    /// The valid ranges for the parameter value.
    pub ranges: &'a ParameterRanges,
}

/// The default discriminator that chooses the initial value for a parameter.
/// The implementation here uses a simple preference of
/// ```notrust
/// default_value < override_value < prior_value
/// ```
/// in ascending order of preference.
///
/// The `prior_value` will automatically be discarded if it is outside the
/// designated range. The override value will not be discarded if it is out of
/// range because that is more likely to be an error that needs to be escalated.
/// You can replace all of this with custom behavior by providing your own
/// discriminator function to [`ParameterBuilder::discriminate()`].
pub fn default_initial_value_discriminator<T: ParameterVariant>(
    available: AvailableValues<T>,
) -> Option<T> {
    discriminate_by_preference(available, &ParameterConversion::<T>::of_variant())
}

/// The body of [`default_initial_value_discriminator`], for a parameter whose conversion is not
/// the one its type describes for itself and so cannot be reached through [`ParameterVariant`].
fn discriminate_by_preference<T: 'static>(
    available: AvailableValues<T>,
    conversion: &ParameterConversion<T>,
) -> Option<T> {
    if let Some(prior) = available.prior_value {
        if available.ranges.in_range(&conversion.to_value(&prior)) {
            return Some(prior);
        }
    }
    if available.override_value.is_some() {
        return available.override_value;
    }
    available.default_value
}

type DiscriminatorFunction<'a, T> = Box<dyn FnOnce(AvailableValues<T>) -> Option<T> + 'a>;

impl<T: Clone + Send + Sync + 'static, W> ParameterBuilder<'_, T, W> {
    /// Chooses the initial value, checks it, and makes the parameter available under its name.
    ///
    /// Every kind of handle is declared through here. The kind is an argument because it is only
    /// known once the user finishes the builder with the method for that handle.
    fn declare(self, handle: HandleKind) -> Result<Declaration<T>, DeclarationError> {
        self.options.ranges.validate()?;

        // Choose the initial value. Unless the user gave a discriminator of their own, a prior
        // value is preferred over an override, and an override over the default.
        let (override_value, prior_value) = self.available_values()?;
        let initial_value = (self.discriminator)(AvailableValues {
            default_value: self.default_value,
            override_value,
            prior_value,
            ranges: &self.options.ranges,
        });

        // If the parameter is mandatory or read-only, it must have a value
        if initial_value.is_none() && !handle.is_optional() {
            return Err(DeclarationError::NoValueAvailable);
        }

        // This checks the initial value in the same way as every later one
        let cell = Arc::new(ParameterCell::new(
            self.conversion,
            self.options,
            handle.is_read_only(),
            self.validate,
            initial_value,
        )?);

        // From here on the parameter can be found by name, also by other nodes
        self.interface
            .store_parameter(Arc::clone(&self.name), Arc::clone(&cell) as _)?;

        Ok(Declaration {
            name: self.name,
            map: Arc::downgrade(&self.interface.parameter_map),
            cell,
        })
    }

    /// Finds the values that the parameter was given before this declaration, converted to its
    /// type. These are the override and the prior value, in that order.
    ///
    /// The override comes from whoever started the node. ROS 2 accepts parameter values on the
    /// command line, as `--ros-args -p name:=value`, and in a YAML file that is passed with
    /// `--params-file`. Launch files use the same arguments. rcl parses them, and
    /// [`resolve_parameter_overrides`] collects the ones that are meant for this node when the
    /// node is created. They have no effect until the parameter is declared, which happens here.
    ///
    /// The prior value was set while the node was already running, but before the parameter was
    /// declared. That is possible with [`Parameters::set`] and, if the node allows undeclared
    /// parameters, from another node through the `set_parameters` service, for example with
    /// `ros2 param set`.
    ///
    /// Either one is `None` if it was never given or if the builder was told to ignore it. The
    /// discriminator then chooses between these two and the default value.
    fn available_values(&self) -> Result<(Option<T>, Option<T>), DeclarationError> {
        // The value from the command line or a parameter file
        let override_value = if self.ignore_override {
            None
        } else {
            self.interface.override_map.get(&*self.name).cloned()
        };

        let override_value = self.convert_available(
            override_value,
            DeclarationError::OverrideValueTypeMismatch,
            DeclarationError::InvalidOverrideValue,
        )?;

        // The value that was set before this declaration
        let prior_value = self.interface.undeclared_value(&self.name)?;

        let prior_value = self.convert_available(
            prior_value,
            DeclarationError::PriorValueTypeMismatch,
            DeclarationError::InvalidPriorValue,
        );

        let prior_value = match prior_value {
            Err(_) if self.discard_mismatching_prior_value => None,
            converted => converted?,
        };

        Ok((override_value, prior_value))
    }

    /// Converts an override or a prior value to the type of the parameter, if there is one.
    ///
    /// It fails with `wrong_type` if the value has another ROS 2 type. If the ROS 2 type is right
    /// but the type of the parameter refuses the value, it fails with `invalid` and the reason.
    fn convert_available(
        &self,
        value: Option<ParameterValue>,
        wrong_type: DeclarationError,
        invalid: fn(String) -> DeclarationError,
    ) -> Result<Option<T>, DeclarationError> {
        let Some(value) = value else {
            return Ok(None);
        };

        match self.conversion.convert(value) {
            Ok(value) => Ok(Some(value)),
            Err(ParameterValueError::Invalid(reason)) => Err(invalid(reason)),
            // The only other way to fail is that the value has another ROS 2 type
            Err(_) => Err(wrong_type),
        }
    }
}

/// The kind of handle that a declaration is for.
///
/// ROS 2 only knows whether a parameter is read-only. That a parameter can be without a value is
/// specific to rclrs, and the parameter services report such a value as `PARAMETER_NOT_SET`.
#[derive(Clone, Copy, PartialEq)]
enum HandleKind {
    /// Always has a value.
    Mandatory,
    /// May be without a value.
    Optional,
    /// Always has a value, which cannot be written to.
    ReadOnly,
}

impl HandleKind {
    /// Returns `true` if the handle is read-only
    fn is_read_only(&self) -> bool {
        *self == HandleKind::ReadOnly
    }

    /// Returns `true` if the handle is optional
    fn is_optional(&self) -> bool {
        *self == HandleKind::Optional
    }
}

/// A parameter's entry in the parameter map, which is removed when this is dropped. From then on
/// the parameter no longer exists for other nodes either.
struct Declaration<T> {
    name: Arc<str>,

    /// The parameters of the node. Weak, because a handle may outlive the node it came from.
    map: Weak<Mutex<ParameterMap>>,

    /// The parameter itself, shared with the map.
    cell: Arc<ParameterCell<T>>,
}

impl<T: Clone + Send + Sync + 'static> Declaration<T> {
    /// A copy of the value of a parameter that cannot be unset.
    fn value(&self) -> T {
        self.cell
            .get()
            .expect("a mandatory or read-only parameter is declared with a value and never unset")
    }
}

impl<T> Drop for Declaration<T> {
    fn drop(&mut self) {
        // The cell owns the user's callbacks. It is dropped after this, once the map is unlocked,
        // so that they may own anything, including other parameters of the same node.
        if let Some(map) = self.map.upgrade() {
            map.lock().unwrap().storage.remove(&self.name);
        }
    }
}

impl<T: Clone + Send + Sync + 'static, W> TryFrom<ParameterBuilder<'_, T, W>>
    for OptionalParameter<T>
{
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T, W>) -> Result<Self, Self::Error> {
        Ok(Self {
            declaration: builder.declare(HandleKind::Optional)?,
        })
    }
}

/// A parameter that must have a value
/// This struct has ownership of the declared parameter. Additional parameter declaration will fail
/// while this struct exists and the parameter will be undeclared when it is dropped.
pub struct MandatoryParameter<T> {
    declaration: Declaration<T>,
}

impl<T: Clone + Debug + Send + Sync + 'static> Debug for MandatoryParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MandatoryParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.value())
            .field("range", &self.declaration.cell.options().ranges)
            .finish()
    }
}

impl<T: Clone + Send + Sync + 'static, W> TryFrom<ParameterBuilder<'_, T, W>>
    for MandatoryParameter<T>
{
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T, W>) -> Result<Self, Self::Error> {
        Ok(Self {
            declaration: builder.declare(HandleKind::Mandatory)?,
        })
    }
}

/// A parameter that might not have a value, represented by `Option<T>`.
/// This struct has ownership of the declared parameter. Additional parameter declaration will fail
/// while this struct exists and the parameter will be undeclared when it is dropped.
pub struct OptionalParameter<T> {
    declaration: Declaration<T>,
}

impl<T: Clone + Debug + Send + Sync + 'static> Debug for OptionalParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OptionalParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.cell.get())
            .field("range", &self.declaration.cell.options().ranges)
            .finish()
    }
}

/// A parameter that must have a value and cannot be written to
/// This struct has ownership of the declared parameter. Additional parameter declaration will fail
/// while this struct exists and the parameter will be undeclared when it is dropped.
pub struct ReadOnlyParameter<T> {
    declaration: Declaration<T>,
}

impl<T: Clone + Debug + Send + Sync + 'static> Debug for ReadOnlyParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ReadOnlyParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.value())
            .finish()
    }
}

impl<T: Clone + Send + Sync + 'static, W> TryFrom<ParameterBuilder<'_, T, W>>
    for ReadOnlyParameter<T>
{
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T, W>) -> Result<Self, Self::Error> {
        Ok(Self {
            declaration: builder.declare(HandleKind::ReadOnly)?,
        })
    }
}

#[derive(Debug)]
enum ParameterStorage {
    Declared(Arc<dyn DeclaredParameter>),
    Undeclared(ParameterValue),
}

impl ParameterStorage {
    /// The ROS 2 type of the parameter, as one of the constants in the `ParameterType` message.
    ///
    /// The `describe_parameters` and `get_parameter_types` services report this to other nodes. A
    /// declared parameter has the type that it was declared with, even while it is unset. Only a
    /// dynamic parameter has the type of its current value, or `PARAMETER_NOT_SET` without one.
    pub(crate) fn to_parameter_type(&self) -> u8 {
        match self {
            ParameterStorage::Declared(s) => match s.kind() {
                ParameterKind::Bool => ParameterType::PARAMETER_BOOL,
                ParameterKind::Integer => ParameterType::PARAMETER_INTEGER,
                ParameterKind::Double => ParameterType::PARAMETER_DOUBLE,
                ParameterKind::String => ParameterType::PARAMETER_STRING,
                ParameterKind::ByteArray => ParameterType::PARAMETER_BYTE_ARRAY,
                ParameterKind::BoolArray => ParameterType::PARAMETER_BOOL_ARRAY,
                ParameterKind::IntegerArray => ParameterType::PARAMETER_INTEGER_ARRAY,
                ParameterKind::DoubleArray => ParameterType::PARAMETER_DOUBLE_ARRAY,
                ParameterKind::StringArray => ParameterType::PARAMETER_STRING_ARRAY,
                ParameterKind::Dynamic => s
                    .stored_value()
                    .map(|v| v.rcl_parameter_type())
                    .unwrap_or(ParameterType::PARAMETER_NOT_SET),
            },
            ParameterStorage::Undeclared(value) => value.rcl_parameter_type(),
        }
    }

    /// The current value, or `None` for an optional parameter that is unset.
    fn value(&self) -> Option<ParameterValue> {
        match self {
            ParameterStorage::Declared(parameter) => parameter.stored_value(),
            ParameterStorage::Undeclared(value) => Some(value.clone()),
        }
    }
}

/// All parameters of a node by name.
///
/// A handle knows its own parameter. The map is for everything that starts from a name, which is
/// [`Parameters`] and the parameter services. Those are ROS 2 services that a node offers under
/// its own name, such as `/my_node/set_parameters`, so that other nodes and `ros2 param` can read
/// and change its parameters.
#[derive(Debug, Default)]
pub(crate) struct ParameterMap {
    storage: BTreeMap<Arc<str>, ParameterStorage>,

    /// Whether a write may create a parameter that nobody declared.
    ///
    /// By default a ROS 2 node only accepts values for parameters that it declared, so that a
    /// mistake in a name is noticed. In rclrs this becomes `true` when the node calls
    /// [`NodeState::use_undeclared_parameters`](crate::NodeState::use_undeclared_parameters).
    allow_undeclared: bool,
}

impl ParameterMap {
    /// Writes one parameter and returns the notification to run afterwards.
    ///
    /// The map is unlocked while a declared parameter checks the value, since that runs user code.
    /// Another thread may drop the parameter during the check. The value is then stored in a
    /// parameter that nobody can find by name any more, which is harmless. The result is the same
    /// as if the write had finished just before the drop.
    fn write(
        map: &Mutex<Self>,
        name: Arc<str>,
        value: ParameterValue,
    ) -> Result<Notify, WriteError> {
        // Find the parameter. An undeclared one has no rules to check, so it is stored right away.
        let parameter = {
            let mut map = map.lock().unwrap();
            let Some(parameter) = map.target(&name)? else {
                map.store_undeclared(name, value);
                return Ok(Box::new(|| ()));
            };

            parameter
        };

        // The lock was released at the end of the block above, so the user's own check can use other
        // parameters of the node here
        let commit = parameter.check(value)?;

        Ok(commit())
    }

    /// Writes either all of the parameters or none of them, and returns the notifications to run
    /// afterwards.
    ///
    /// This is what the `set_parameters_atomically` service promises. It is meant for parameters
    /// that only make sense together, such as the gains of a controller. The `set_parameters`
    /// service can also carry several parameters, but sets each of them on its own.
    ///
    /// The map is unlocked while the values are checked, as in [`Self::write`]. If one of the
    /// parameters is declared or dropped during the checks, nothing is written and this fails with
    /// [`WriteError::ParametersChanged`].
    fn write_all(
        map: &Mutex<Self>,
        values: Vec<(Arc<str>, ParameterValue)>,
    ) -> Result<Vec<Notify>, WriteError> {
        // Find the parameters, which fails if one of them may not be set at all
        let targets = {
            let map = map.lock().unwrap();
            values
                .iter()
                .map(|(name, _)| map.target(name))
                .collect::<Result<Vec<_>, _>>()?
        };

        // Check every value, without storing any of them yet. The lock was released at the end of
        // the block above, so the user's own checks can use other parameters of the node here.
        let commits = targets
            .iter()
            .zip(&values)
            .map(|(target, (_, value))| {
                let target = target.clone();
                target.map(|it| it.check(value.clone())).transpose()
            })
            .collect::<Result<Vec<_>, _>>()?;

        // Lock the map again, now until every value is stored
        let mut map = map.lock().unwrap();

        // One of the parameters may have been declared or dropped while the map was unlocked.
        // Storing the values now could set only some of them, or overwrite a new declaration.
        let unchanged = targets
            .iter()
            .zip(&values)
            .all(|(target, (name, _))| map.is_still(name, target));

        if !unchanged {
            return Err(WriteError::ParametersChanged);
        }

        // Every value was accepted, so none of these writes can fail
        let mut notifications = Vec::new();
        for (commit, (name, value)) in commits.into_iter().zip(values) {
            match commit {
                Some(commit) => notifications.push(commit()),
                None => map.store_undeclared(name, value),
            }
        }

        Ok(notifications)
    }

    /// Finds the declared parameter that a write to `name` would go to, or `None` if it would set
    /// an undeclared one. Fails if the name is not declared and the node does not allow that.
    fn target(&self, name: &str) -> Result<Option<Arc<dyn DeclaredParameter>>, WriteError> {
        match self.storage.get(name) {
            Some(ParameterStorage::Declared(parameter)) => Ok(Some(Arc::clone(parameter))),
            None if !self.allow_undeclared => Err(WriteError::NotDeclared),
            Some(ParameterStorage::Undeclared(_)) | None => Ok(None),
        }
    }

    /// Whether a write to `name` would still go to `target`, as returned by [`Self::target`].
    ///
    /// This compares the parameters themselves. One that was dropped and declared again has the same
    /// name, but it is another parameter with a value of its own.
    fn is_still(&self, name: &str, target: &Option<Arc<dyn DeclaredParameter>>) -> bool {
        let current = match self.storage.get(name) {
            Some(ParameterStorage::Declared(parameter)) => Some(parameter),
            Some(ParameterStorage::Undeclared(_)) | None => None,
        };

        match (current, target) {
            (Some(current), Some(target)) => Arc::ptr_eq(current, target),
            // Still undeclared
            (None, None) => true,
            // Declared or dropped in the meantime
            (Some(_), None) | (None, Some(_)) => false,
        }
    }

    /// Stores a value for a name that nobody declared. There is nothing to check it against, and a
    /// later declaration of that name finds it as its prior value.
    fn store_undeclared(&mut self, name: Arc<str>, value: ParameterValue) {
        self.storage
            .insert(name, ParameterStorage::Undeclared(value));
    }
}

/// Why a write by name was refused.
#[derive(Debug)]
enum WriteError {
    /// The name was never declared, and the node does not allow undeclared parameters.
    NotDeclared,
    /// The parameter does not accept the value.
    Value(ParameterValueError),
    /// A parameter was declared or dropped while the values of an atomic write were checked. None
    /// of them was stored, so the caller can try again.
    ParametersChanged,
}

impl From<ParameterValueError> for WriteError {
    fn from(err: ParameterValueError) -> Self {
        WriteError::Value(err)
    }
}

impl<T: Clone + Send + Sync + 'static> MandatoryParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> T {
        self.declaration.value()
    }

    /// Sets the parameter value.
    /// Returns [`ParameterValueError::Invalid`] if the value would not convert back once stored.
    /// Returns [`ParameterValueError::OutOfRange`] if the value is out of the parameter's range.
    /// Returns [`ParameterValueError::ValidationFailed`] if the validate callback rejects the value.
    pub fn set<U: Into<T>>(&self, value: U) -> Result<(), ParameterValueError> {
        self.declaration.cell.set(value.into())
    }

    /// Registers a callback invoked after a parameter value is successfully changed.
    /// This is the correct place for side effects (reconfiguring algorithms, logging, etc.).
    /// Replaces any previously registered on_change callback.
    /// Called for changes from both `param.set()` and service calls.
    pub fn on_change(&self, callback: impl Fn(&T) + Send + Sync + 'static) {
        self.declaration.cell.set_on_change(Arc::new(move |value| {
            // A mandatory parameter is never unset.
            if let Some(value) = value {
                callback(value);
            }
        }));
    }

    /// Returns an async subscription that yields the new value each time
    /// the parameter changes. Returns `None` from [`ParameterSubscription::changed()`]
    /// when the parameter is dropped.
    ///
    /// Rapid updates may be coalesced, subscribers always see the latest
    /// value but may not observe every intermediate one.
    ///
    /// Multiple subscriptions can be created from the same parameter.
    pub fn subscribe(&self) -> ParameterSubscription<T> {
        let value = self.declaration.cell.shared_value();
        ParameterSubscription {
            rx: self.declaration.cell.subscribe(),
            get_value: Arc::new(move || {
                read(&value).expect("a mandatory parameter always has a value")
            }),
        }
    }
}

impl<T: Clone + Send + Sync + 'static> ReadOnlyParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> T {
        self.declaration.value()
    }
}

impl<T: Clone + Send + Sync + 'static> OptionalParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> Option<T> {
        self.declaration.cell.get()
    }

    /// Assigns a value to the optional parameter, setting it to `Some(value)`.
    /// Returns [`ParameterValueError::Invalid`] if the value would not convert back once stored.
    /// Returns [`ParameterValueError::OutOfRange`] if the value is out of the parameter's range.
    /// Returns [`ParameterValueError::ValidationFailed`] if the validate callback rejects the value.
    pub fn set<U: Into<T>>(&self, value: U) -> Result<(), ParameterValueError> {
        self.declaration.cell.set(value.into())
    }

    /// Unsets the optional parameter value to `None`.
    pub fn unset(&self) {
        self.declaration.cell.unset();
    }

    /// Registers a callback invoked after a parameter value is successfully changed.
    /// Receives `Some(&value)` when set, `None` when unset.
    /// Replaces any previously registered on_change callback.
    /// Called for changes from both `param.set()` / `param.unset()` and service calls.
    pub fn on_change(&self, callback: impl Fn(Option<&T>) + Send + Sync + 'static) {
        self.declaration.cell.set_on_change(Arc::new(callback));
    }

    /// Returns an async subscription that yields the new value each time
    /// the parameter changes. Returns `None` from [`ParameterSubscription::changed()`]
    /// when the parameter is dropped.
    ///
    /// Rapid updates may be coalesced, subscribers always see the latest
    /// value but may not observe every intermediate one.
    ///
    /// Multiple subscriptions can be created from the same parameter.
    pub fn subscribe(&self) -> ParameterSubscription<Option<T>> {
        let value = self.declaration.cell.shared_value();
        ParameterSubscription {
            rx: self.declaration.cell.subscribe(),
            get_value: Arc::new(move || read(&value)),
        }
    }
}

/// An async subscription to parameter changes.
///
/// Obtain by calling [`MandatoryParameter::subscribe()`] or
/// [`OptionalParameter::subscribe()`]. Multiple subscriptions can be created
/// from the same parameter.
///
/// Uses a `tokio::sync::watch` channel as a lightweight notification mechanism.
/// The actual value is read from the parameter's existing `Arc<RwLock<_>>`,
/// avoiding unnecessary clones into the channel.
pub struct ParameterSubscription<T> {
    rx: watch::Receiver<()>,
    get_value: Arc<dyn Fn() -> T + Send + Sync>,
}

impl<T: Clone> ParameterSubscription<T> {
    /// Wait for the parameter to change. Returns `Some(new_value)` on each
    /// change, or `None` when the parameter handle is dropped.
    pub async fn changed(&mut self) -> Option<T> {
        self.rx.changed().await.ok()?;
        Some((self.get_value)())
    }

    /// Get the current value without waiting.
    pub fn get(&self) -> T {
        (self.get_value)()
    }

    /// Wait until the value satisfies the predicate. Returns `Some(value)`
    /// when the condition is met, or `None` if the parameter is dropped first.
    pub async fn wait_for(&mut self, predicate: impl Fn(&T) -> bool) -> Option<T> {
        // Check the current value first
        let current = (self.get_value)();
        if predicate(&current) {
            return Some(current);
        }
        // Wait for changes
        loop {
            self.rx.changed().await.ok()?;
            let value = (self.get_value)();
            if predicate(&value) {
                return Some(value);
            }
        }
    }
}

/// Allows access to all parameters via get / set functions, using their name as a key.
pub struct Parameters<'a> {
    pub(crate) interface: &'a ParameterInterface,
}

/// Describes errors that can be generated when trying to set a parameter's value.
#[derive(Debug, PartialEq, Eq)]
pub enum ParameterValueError {
    /// Parameter value was out of the parameter's range.
    OutOfRange,
    /// Parameter was stored in a static type and an operation on a different type was attempted.
    TypeMismatch,
    /// The value had the right [`ParameterKind`] for this parameter but was not valid for the
    /// Rust type it was declared with, e.g. an integer that does not fit the declared integer
    /// type or a string that is not a known enum variant. ROS 2 has a single integer type and a
    /// single string type, so it cannot refuse such a value itself.
    Invalid(String),
    /// A write on a read-only parameter was attempted.
    ReadOnly,
    /// A custom validation callback rejected the value.
    ValidationFailed(String),
}

impl std::fmt::Display for ParameterValueError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ParameterValueError::OutOfRange => write!(f, "parameter value was out of the parameter's range"),
            ParameterValueError::TypeMismatch => write!(f, "parameter was stored in a static type and an operation on a different type was attempted"),
            // The reason is a whole sentence written by the type's own conversion, which reports
            // this variant as its error. Callers that go on to add their own context, such as the
            // parameter service, would repeat a prefix added here.
            ParameterValueError::Invalid(reason) => write!(f, "{reason}"),
            ParameterValueError::ReadOnly => write!(f, "a write on a read-only parameter was attempted"),
            ParameterValueError::ValidationFailed(reason) => write!(f, "custom validation rejected the value: {reason}"),
        }
    }
}

impl std::error::Error for ParameterValueError {}

/// Error that can be generated when doing operations on parameters.
#[derive(Debug, PartialEq, Eq)]
pub enum DeclarationError {
    /// Parameter was already declared and a new declaration was attempted.
    AlreadyDeclared,
    /// Parameter was declared as non optional but no value was available, either through a user
    /// specified default, a command-line override, or a previously set value.
    NoValueAvailable,
    /// The override value that was provided has the wrong type. This error is bypassed
    /// when using [`ParameterBuilder::ignore_override()`].
    OverrideValueTypeMismatch,
    /// The value that the parameter was already set to has the wrong type. This error
    /// is bypassed when using [`ParameterBuilder::discard_mismatching_prior_value`].
    PriorValueTypeMismatch,
    /// The override value, from the command line or a parameter file, has the right type for
    /// ROS 2, but the type of the parameter refused it. Holds the reason. This error is bypassed
    /// when using [`ParameterBuilder::ignore_override()`].
    InvalidOverrideValue(String),
    /// The value that the parameter was already set to has the right type for ROS 2, but the type
    /// of the parameter refused it. Holds the reason. This error is bypassed when using
    /// [`ParameterBuilder::discard_mismatching_prior_value`].
    InvalidPriorValue(String),
    /// The initial value that was selected is out of range.
    InitialValueOutOfRange,
    /// The range that was given to the declaration contains no value, because its lower bound is
    /// above its upper bound, or it has a bound that is `NaN`, a step that is not positive or a
    /// step without a lower bound to start from.
    InvalidRange,
    /// The initial value was rejected, either by the custom validation callback or because it
    /// would not convert back once stored.
    InitialValueRejected(String),
    /// The default value of a map in a [`ParameterSet`] has an entry with this
    /// key, which is empty or has a dot in it. The key is a part of the names of the parameters,
    /// and ROS 2 separates those parts with dots.
    InvalidMapKey(String),
}

impl std::fmt::Display for DeclarationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DeclarationError::AlreadyDeclared => write!(f, "parameter was already declared, but a new declaration was attempted"),
            DeclarationError::NoValueAvailable => {
                write!(f, "parameter was declared as non-optional but no value was available, either through a user specified default, a command-line override, or a previously set value")
            },
            DeclarationError::OverrideValueTypeMismatch => {
                write!(f, "the override value that was provided has the wrong type")
            },
            DeclarationError::PriorValueTypeMismatch => {
                write!(f, "the value that the parameter was already set to has the wrong type")
            },
            DeclarationError::InvalidOverrideValue(reason) => write!(f, "the override value that was provided is not valid for this parameter: {reason}"),
            DeclarationError::InvalidPriorValue(reason) => write!(f, "the value that the parameter was already set to is not valid for this parameter: {reason}"),
            DeclarationError::InitialValueOutOfRange => write!(f, "the initial value that was selected is out of range"),
            DeclarationError::InvalidRange => write!(f, "an invalid range was provided to a parameter declaration (i.e. lower bound > higher bound, a bound that is NaN, or a step that is not positive or has no lower bound to start from)"),
            DeclarationError::InitialValueRejected(reason) => write!(f, "the initial value was rejected: {reason}"),
            DeclarationError::InvalidMapKey(key) => write!(f, "the default value has an entry with the key '{key}', but a key cannot be empty or contain a dot"),
        }
    }
}

impl std::error::Error for DeclarationError {}

impl Parameters<'_> {
    /// Tries to read a parameter of the requested type.
    ///
    /// Returns `Some(T)` if a parameter of the requested type exists, `None` otherwise.
    pub fn get<T: ParameterVariant>(&self, name: &str) -> Option<T> {
        self.get_with(name, &ParameterConversion::<T>::of_variant())
    }

    /// Tries to read a parameter, converting it with `conversion` rather than through the type.
    ///
    /// A parameter declared with a conversion of its own is reachable only this way, since its
    /// type need not implement [`ParameterVariant`] at all. The conversion given here does not
    /// have to be the one the parameter was declared with: this reads whatever is stored and
    /// interprets it, which is the same freedom [`Self::get`] has over a type.
    pub fn get_with<T: 'static, W>(
        &self,
        name: &str,
        conversion: &ParameterConversion<T, W>,
    ) -> Option<T> {
        let value = {
            let map = self.interface.parameter_map.lock().unwrap();
            map.storage.get(name)?.value()?
        };

        conversion.from_value(value).ok()
    }

    /// Tries to set a parameter with the requested value.
    ///
    /// Returns:
    /// * `Ok(())` if setting was successful.
    /// * `Err(`[`ParameterValueError::TypeMismatch`]`)` if the type of the requested value is different
    ///   from the parameter's type.
    /// * `Err(`[`ParameterValueError::Invalid`]`)` if the requested value shares its
    ///   [`ParameterKind`] with the parameter's type but cannot be represented in it, e.g. a
    ///   string that does not name a variant of the enum the parameter was declared as.
    /// * `Err(`[`ParameterValueError::OutOfRange`]`)` if the requested value is out of the parameter's
    ///   range.
    /// * `Err(`[`ParameterValueError::ReadOnly`]`)` if the parameter is read only.
    /// * `Err(`[`ParameterValueError::ValidationFailed`]`)` if the validate callback rejects the value.
    pub fn set<T: ParameterVariant>(
        &self,
        name: impl Into<Arc<str>>,
        value: T,
    ) -> Result<(), ParameterValueError> {
        self.set_with(name, value, &ParameterConversion::<T>::of_variant())
    }

    /// Tries to set a parameter, converting the value with `conversion` rather than through the
    /// type.
    ///
    /// The counterpart of [`Self::get_with`], and the only way to write a parameter whose type
    /// does not implement [`ParameterVariant`].
    pub fn set_with<T: 'static, W>(
        &self,
        name: impl Into<Arc<str>>,
        value: T,
        conversion: &ParameterConversion<T, W>,
    ) -> Result<(), ParameterValueError> {
        let value = conversion.to_value(&value);
        let written = ParameterMap::write(&self.interface.parameter_map, name.into(), value);

        match written {
            Ok(notify) => {
                notify();
                Ok(())
            }
            Err(WriteError::Value(err)) => Err(err),
            Err(WriteError::NotDeclared) => {
                unreachable!("a node that hands out `Parameters` allows undeclared parameters")
            }
            Err(WriteError::ParametersChanged) => {
                unreachable!("only an atomic write reports this")
            }
        }
    }
}

pub(crate) struct ParameterInterface {
    parameter_map: Arc<Mutex<ParameterMap>>,
    override_map: ParameterOverrideMap,
    services: Mutex<Option<ParameterService>>,
}

impl ParameterInterface {
    pub(crate) fn new(
        rcl_node: &rcl_node_t,
        node_arguments: &rcl_arguments_t,
        global_arguments: &rcl_arguments_t,
    ) -> Result<Self, RclrsError> {
        let override_map = unsafe {
            let _lifecycle_lock = ENTITY_LIFECYCLE_MUTEX.lock().unwrap();
            let fqn = call_string_getter_with_rcl_node(rcl_node, rcl_node_get_fully_qualified_name);
            resolve_parameter_overrides(&fqn, node_arguments, global_arguments)?
        };

        Ok(ParameterInterface {
            parameter_map: Default::default(),
            override_map,
            services: Mutex::new(None),
        })
    }

    /// Finds the names that come right after `prefix` in the names of the overrides, which are the
    /// values from the command line and the parameter files.
    ///
    /// With values for `sensors.front.rate` and `sensors.rear.rate`, the names below `sensors` are
    /// `front` and `rear`. A map in a parameter set uses this to find its entries. ROS 2 itself has
    /// no groups of parameters, only names with dots in them.
    pub(crate) fn override_names_below(&self, prefix: &str) -> BTreeSet<String> {
        let prefix = format!("{prefix}.");

        // The names are sorted, so the ones that start with the prefix are next to each other
        self.override_map
            .range(prefix.clone()..)
            .map_while(|(name, _)| name.strip_prefix(&prefix))
            .filter_map(|rest| {
                // Without another dot this is a parameter, and not a group of them
                let (name, _) = rest.split_once('.')?;
                Some(name.to_string())
            })
            .filter(|name| !name.is_empty())
            .collect()
    }

    /// Starts the declaration of a parameter. The builder starts with the range that the type itself
    /// asks for, which has no limits for most types.
    pub(crate) fn declare<'a, T: ParameterVariant + 'a>(
        &'a self,
        name: Arc<str>,
    ) -> ParameterBuilder<'a, T> {
        self.declare_with(name, ParameterConversion::<T>::of_variant())
    }

    /// Starts the declaration of a parameter whose type is described by `conversion`. The range and
    /// the constraints are the ones that the conversion comes with, until the builder is given
    /// others.
    pub(crate) fn declare_with<T: Clone + Send + Sync + 'static, W>(
        &self,
        name: Arc<str>,
        conversion: ParameterConversion<T, W>,
    ) -> ParameterBuilder<'_, T, W> {
        let conversion = conversion.erase();

        // The default discriminator range-checks the prior value, which it can only do through
        // the conversion, so it captures one rather than reaching for the type's own.
        let for_discriminator = conversion.clone();

        ParameterBuilder {
            name,
            default_value: None,
            ignore_override: false,
            discard_mismatching_prior_value: false,
            discriminator: Box::new(move |available| {
                discriminate_by_preference(available, &for_discriminator)
            }),
            options: ParameterOptions {
                ranges: conversion.ranges().clone(),
                constraints: conversion.constraints().unwrap_or_default().into(),
                ..Default::default()
            },
            conversion,
            interface: self,
            validate: None,
            stored: PhantomData,
        }
    }

    pub(crate) fn create_services(&self, node: &Node) -> Result<(), RclrsError> {
        *self.services.lock().unwrap() =
            Some(ParameterService::new(node, self.parameter_map.clone())?);
        Ok(())
    }

    /// The value a parameter was given before anyone declared it, see
    /// [`ParameterBuilder::available_values`]. A name can only be declared once per node, so this
    /// fails if it is already taken.
    fn undeclared_value(&self, name: &str) -> Result<Option<ParameterValue>, DeclarationError> {
        let map = self.parameter_map.lock().unwrap();
        match map.storage.get(name) {
            Some(ParameterStorage::Declared(_)) => Err(DeclarationError::AlreadyDeclared),
            Some(ParameterStorage::Undeclared(value)) => Ok(Some(value.clone())),
            None => Ok(None),
        }
    }

    /// Adds a declared parameter to the map, where the parameter services and [`Parameters`] find
    /// it by name. It replaces a value that was set before the declaration, but fails if the name
    /// was declared in the meantime.
    fn store_parameter(
        &self,
        name: Arc<str>,
        parameter: Arc<dyn DeclaredParameter>,
    ) -> Result<(), DeclarationError> {
        let mut map = self.parameter_map.lock().unwrap();

        // The declaration already checked that the name was free, but it has run user code since then
        // without locking the map. That code or another thread may have declared the name.
        if let Some(ParameterStorage::Declared(_)) = map.storage.get(&name) {
            return Err(DeclarationError::AlreadyDeclared);
        }

        map.storage
            .insert(name, ParameterStorage::Declared(parameter));

        Ok(())
    }

    pub(crate) fn allow_undeclared(&self) {
        self.parameter_map.lock().unwrap().allow_undeclared = true;
    }
}

/// Helpers for the tests of this module and the ones below it.
#[cfg(test)]
pub(crate) mod test_support {
    use super::*;
    use crate::{CreateBasicExecutor, IntoNodeOptions};
    use ros_env::rcl_interfaces::{
        msg::rmw::ParameterDescriptor, srv::rmw::DescribeParameters_Request,
    };
    use rosidl_runtime_rs::{seq, Sequence};

    /// Creates a node that is configured by a parameter file with the text `yaml`.
    ///
    /// The file is read when the node is created, so it does not have to be kept afterwards.
    pub(crate) fn node_with_parameter_file(name: &str, yaml: &str) -> Node {
        let file = tempfile::NamedTempFile::new().unwrap();
        std::fs::write(file.path(), yaml).unwrap();

        crate::Context::default()
            .create_basic_executor()
            .create_node(name.arguments([
                "--ros-args",
                "--params-file",
                &file.path().display().to_string(),
            ]))
            .unwrap()
    }

    /// The descriptor of a parameter, which is what `ros2 param describe` shows.
    pub(crate) fn parameter_descriptor(node: &Node, name: &str) -> ParameterDescriptor {
        let map = node.parameter_interface().parameter_map.lock().unwrap();
        let request = DescribeParameters_Request {
            names: seq![name.into()],
        };

        let response = service::describe_parameters(request, &map);
        response.descriptors[0].clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::*;
    use ros_env::rcl_interfaces::msg::rmw::ParameterValue as RmwParameterValue;

    fn test_node(name: &str) -> Node {
        Context::default()
            .create_basic_executor()
            .create_node(name)
            .unwrap()
    }

    fn validate_multiple_of_5(value: &i64) -> Result<(), String> {
        if *value % 5 != 0 {
            Err("Must be a multiple of 5".into())
        } else {
            Ok(())
        }
    }

    #[test]
    fn test_parameter_override_errors() {
        // Create a new node with a few parameter overrides
        let executor = Context::new(
            [
                String::from("--ros-args"),
                String::from("-p"),
                String::from("declared_int:=10"),
            ],
            InitOptions::default(),
        )
        .unwrap()
        .create_basic_executor();

        let node = executor
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();

        // Declaring a parameter with a different type than what was overridden should return an
        // error
        assert!(matches!(
            node.declare_parameter("declared_int")
                .default(1.0)
                .mandatory(),
            Err(DeclarationError::OverrideValueTypeMismatch)
        ));

        // The error should not happen if we ignore overrides
        assert!(node
            .declare_parameter("declared_int")
            .default(1.0)
            .ignore_override()
            .mandatory()
            .is_ok());

        // If the override does not respect the range, we should return an error
        let range = ParameterRange {
            upper: Some(5),
            ..Default::default()
        };
        assert!(matches!(
            node.declare_parameter("declared_int")
                .default(1)
                .range(range.clone())
                .mandatory(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));

        // The override being out of range should not matter if we use
        // ignore_override
        assert!(node
            .declare_parameter("declared_int")
            .default(1)
            .range(range)
            .ignore_override()
            .mandatory()
            .is_ok());
    }

    #[test]
    fn test_parameter_setting_declaring() {
        // Create a new node with a few parameter overrides
        let executor = Context::new(
            [
                String::from("--ros-args"),
                String::from("-p"),
                String::from("declared_int:=10"),
                String::from("-p"),
                String::from("double_array:=[1.0, 2.0]"),
                String::from("-p"),
                String::from("optional_bool:=true"),
                String::from("-p"),
                String::from("non_declared_string:='param'"),
            ],
            InitOptions::default(),
        )
        .unwrap()
        .create_basic_executor();

        let node = executor
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();

        let overridden_int = node
            .declare_parameter("declared_int")
            .default(123)
            .mandatory()
            .unwrap();
        assert_eq!(overridden_int.get(), 10);

        let new_param = node
            .declare_parameter("new_param")
            .default(2.0)
            .mandatory()
            .unwrap();
        assert_eq!(new_param.get(), 2.0);

        // Getting a parameter that was declared should work
        assert_eq!(
            node.use_undeclared_parameters().get::<f64>("new_param"),
            Some(2.0)
        );

        // Getting / Setting a parameter with the wrong type should not work
        assert!(node
            .use_undeclared_parameters()
            .get::<i64>("new_param")
            .is_none());
        assert!(matches!(
            node.use_undeclared_parameters().set("new_param", 42),
            Err(ParameterValueError::TypeMismatch)
        ));

        // Setting a parameter should update both existing parameter objects and be reflected in
        // new node.use_undeclared_parameters().get() calls
        assert!(node
            .use_undeclared_parameters()
            .set("new_param", 10.0)
            .is_ok());
        assert_eq!(
            node.use_undeclared_parameters().get("new_param"),
            Some(10.0)
        );
        assert_eq!(new_param.get(), 10.0);
        new_param.set(5.0).unwrap();
        assert_eq!(new_param.get(), 5.0);
        assert_eq!(node.use_undeclared_parameters().get("new_param"), Some(5.0));

        // Getting a parameter that was not declared should not work
        assert_eq!(
            node.use_undeclared_parameters()
                .get::<f64>("non_existing_param"),
            None
        );

        // Getting a parameter that was not declared should not work, even if a value was provided
        // as a parameter override
        assert_eq!(
            node.use_undeclared_parameters()
                .get::<Arc<str>>("non_declared_string"),
            None
        );

        // If a param is set when undeclared, the following declared value should have the
        // previously set value.
        {
            node.use_undeclared_parameters()
                .set("new_bool", true)
                .unwrap();
            let bool_param = node
                .declare_parameter("new_bool")
                .default(false)
                .mandatory()
                .unwrap();
            assert!(bool_param.get());
        }
        {
            node.use_undeclared_parameters()
                .set("new_bool", true)
                .unwrap();
            let bool_param = node
                .declare_parameter("new_bool")
                .default(false)
                .optional()
                .unwrap();
            assert_eq!(bool_param.get(), Some(true));
        }

        let optional_param = node
            .declare_parameter("non_existing_bool")
            .optional()
            .unwrap();
        assert_eq!(optional_param.get(), None);
        optional_param.set(true).unwrap();
        assert_eq!(optional_param.get(), Some(true));
        optional_param.unset();
        assert_eq!(optional_param.get(), None);

        let optional_param2 = node
            .declare_parameter("non_existing_bool2")
            .default(false)
            .optional()
            .unwrap();
        assert_eq!(optional_param2.get(), Some(false));

        // This was provided as a parameter override, hence should be set to true
        let optional_param3 = node
            .declare_parameter("optional_bool")
            .default(false)
            .optional()
            .unwrap();
        assert_eq!(optional_param3.get(), Some(true));

        // double_array was overriden to [1.0, 2.0] through command line overrides
        let array_param = node
            .declare_parameter("double_array")
            .default_from_iter(vec![10.0, 20.0])
            .mandatory()
            .unwrap();
        assert_eq!(array_param.get()[0], 1.0);
        assert_eq!(array_param.get()[1], 2.0);

        let array_param = node
            .declare_parameter("string_array")
            .default_string_array(vec!["Hello", "World"])
            .mandatory()
            .unwrap();
        assert_eq!(array_param.get()[0], "Hello".into());
        assert_eq!(array_param.get()[1], "World".into());

        // If a value is set when undeclared, the following declare_parameter should have the
        // previously set value.
        node.use_undeclared_parameters()
            .set("undeclared_int", 42)
            .unwrap();
        let undeclared_int = node
            .declare_parameter("undeclared_int")
            .default(10)
            .mandatory()
            .unwrap();
        assert_eq!(undeclared_int.get(), 42);
    }

    #[test]
    fn test_override_undeclared_set_priority() {
        let executor = Context::new(
            [
                String::from("--ros-args"),
                String::from("-p"),
                String::from("declared_int:=10"),
            ],
            InitOptions::default(),
        )
        .unwrap()
        .create_basic_executor();

        let node = executor
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        // If a parameter was set as an override and as an undeclared parameter, the undeclared
        // value should get priority
        node.use_undeclared_parameters()
            .set("declared_int", 20)
            .unwrap();
        let param = node
            .declare_parameter("declared_int")
            .default(30)
            .mandatory()
            .unwrap();
        assert_eq!(param.get(), 20);
    }

    #[test]
    fn test_parameter_scope_redeclaring() {
        let executor = Context::new(
            [
                String::from("--ros-args"),
                String::from("-p"),
                String::from("declared_int:=10"),
            ],
            InitOptions::default(),
        )
        .unwrap()
        .create_basic_executor();

        let node = executor
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        {
            // Setting a parameter with an override
            let param = node
                .declare_parameter("declared_int")
                .default(1)
                .mandatory()
                .unwrap();
            assert_eq!(param.get(), 10);
            param.set(2).unwrap();
            assert_eq!(param.get(), 2);
            // Redeclaring should fail
            assert!(matches!(
                node.declare_parameter("declared_int")
                    .default(1)
                    .mandatory(),
                Err(DeclarationError::AlreadyDeclared)
            ));
        }
        {
            // Parameter went out of scope, redeclaring should be OK and return command line
            // override
            let param = node
                .declare_parameter::<i64>("declared_int")
                .mandatory()
                .unwrap();
            assert_eq!(param.get(), 10);
        }
        // After a declared parameter went out of scope and was cleared, it should still be
        // possible to use it as an undeclared parameter, type can now be changed
        assert!(node
            .use_undeclared_parameters()
            .get::<i64>("declared_int")
            .is_none());
        node.use_undeclared_parameters()
            .set("declared_int", 1.0)
            .unwrap();
        assert_eq!(
            node.use_undeclared_parameters().get::<f64>("declared_int"),
            Some(1.0)
        );
    }

    #[test]
    fn test_parameter_ranges() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        // Setting invalid ranges should fail
        let range = ParameterRange {
            lower: Some(10),
            upper: Some(-10),
            step: Some(3),
        };
        assert!(matches!(
            node.declare_parameter("int_param")
                .default(5)
                .range(range)
                .mandatory(),
            Err(DeclarationError::InvalidRange)
        ));
        let range = ParameterRange {
            lower: Some(-10),
            upper: Some(10),
            step: Some(-1),
        };
        assert!(matches!(
            node.declare_parameter("int_param")
                .default(5)
                .range(range)
                .mandatory(),
            Err(DeclarationError::InvalidRange)
        ));
        // Setting parameters out of range should fail
        let range = ParameterRange {
            lower: Some(-10),
            upper: Some(10),
            step: Some(3),
        };
        assert!(matches!(
            node.declare_parameter("out_of_range_int")
                .default(100)
                .range(range.clone())
                .mandatory(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));
        assert!(matches!(
            node.declare_parameter("wrong_step_int")
                .default(-9)
                .range(range.clone())
                .mandatory(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));
        let param = node
            .declare_parameter("int_param")
            .default(-7)
            .range(range)
            .mandatory()
            .unwrap();
        // Out of step but equal to upper, this is OK
        assert!(param.set(10).is_ok());
        // Trying to set it as undeclared should have the same result
        assert!(matches!(
            node.use_undeclared_parameters().set("int_param", 100),
            Err(ParameterValueError::OutOfRange)
        ));
        assert!(matches!(
            node.use_undeclared_parameters().set("int_param", -9),
            Err(ParameterValueError::OutOfRange)
        ));
        assert!(node
            .use_undeclared_parameters()
            .set("int_param", -4)
            .is_ok());

        // Same for a double parameter
        let range = ParameterRange {
            lower: Some(-10.0),
            upper: Some(10.0),
            step: Some(3.0),
        };
        assert!(matches!(
            node.declare_parameter("out_of_range_double")
                .default(100.0)
                .range(range.clone())
                .optional(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));
        assert!(matches!(
            node.declare_parameter("wrong_step_double")
                .default(-9.0)
                .range(range.clone())
                .read_only(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));
        let param = node
            .declare_parameter("double_param")
            .default(-7.0)
            .range(range.clone())
            .mandatory()
            .unwrap();
        // Out of step but equal to upper, this is OK
        assert!(param.set(10.0).is_ok());
        // Quite close but out of tolerance, should fail
        assert!(matches!(
            param.set(-7.001),
            Err(ParameterValueError::OutOfRange)
        ));
        // Close to step within a few EPSILON, should be OK
        assert!(param.set(-7.0 - f64::EPSILON * 10.0).is_ok());
        assert!(param.set(-7.0 + f64::EPSILON * 10.0).is_ok());
        // Close to upper within a few EPSILON, should be OK
        assert!(param.set(10.0 - f64::EPSILON * 10.0).is_ok());
        assert!(param.set(10.0 + f64::EPSILON * 10.0).is_ok());
        // Close to lower within a few EPSILON, should be OK
        assert!(param.set(-10.0 - f64::EPSILON * 10.0).is_ok());
        assert!(param.set(-10.0 + f64::EPSILON * 10.0).is_ok());
        // Trying to set it as undeclared should have the same result
        assert!(matches!(
            node.use_undeclared_parameters().set("double_param", 100.0),
            Err(ParameterValueError::OutOfRange)
        ));
        assert!(matches!(
            node.use_undeclared_parameters().set("double_param", -9.0),
            Err(ParameterValueError::OutOfRange)
        ));
        assert!(node
            .use_undeclared_parameters()
            .set("double_param", -4.0)
            .is_ok());
    }

    #[test]
    fn test_readonly_parameters() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("int_param")
            .default(100)
            .read_only()
            .unwrap();
        // Multiple copies cannot be declared
        assert!(matches!(
            node.declare_parameter("int_param").default(100).read_only(),
            Err(DeclarationError::AlreadyDeclared)
        ));
        // A reading should work and return the correct value:w
        assert_eq!(param.get(), 100);
        assert_eq!(
            node.use_undeclared_parameters().get::<i64>("int_param"),
            Some(100)
        );
        // Setting should fail
        assert!(matches!(
            node.use_undeclared_parameters().set("int_param", 10),
            Err(ParameterValueError::ReadOnly)
        ));
    }

    #[test]
    fn test_preexisting_value_error() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        node.use_undeclared_parameters()
            .set("int_param", 100)
            .unwrap();

        assert!(matches!(
            node.declare_parameter("int_param").default(1.0).mandatory(),
            Err(DeclarationError::PriorValueTypeMismatch)
        ));

        let range = ParameterRange {
            lower: Some(-10),
            upper: Some(10),
            step: Some(3),
        };
        assert!(matches!(
            node.declare_parameter("int_param")
                .default(-1)
                .range(range.clone())
                .discriminate(|available| { available.prior_value })
                .mandatory(),
            Err(DeclarationError::InitialValueOutOfRange)
        ));

        {
            // We now ask to discard the mismatching prior value, so we no
            // longer get an error.
            let param = node
                .declare_parameter("int_param")
                .default(1.0)
                .discard_mismatching_prior_value()
                .mandatory()
                .unwrap();
            assert_eq!(param.get(), 1.0);
        }
        {
            // The out of range prior value will be discarded by default.
            node.use_undeclared_parameters()
                .set("int_param", 100)
                .unwrap();
            let param = node
                .declare_parameter("int_param")
                .default(5)
                .range(range)
                .mandatory()
                .unwrap();
            assert_eq!(param.get(), 5);
        }
    }

    #[test]
    fn test_optional_parameter_apis() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        node.declare_parameter::<i64>("int_param")
            .optional()
            .unwrap();
    }

    #[test]
    fn test_validate_rejects_set() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .validate(validate_multiple_of_5)
            .mandatory()
            .unwrap();
        assert_eq!(param.get(), 50);
        // Valid value should succeed
        assert!(param.set(25).is_ok());
        assert_eq!(param.get(), 25);
        // Invalid value should fail with ValidationFailed
        let err = param.set(13).unwrap_err();
        assert!(matches!(err, ParameterValueError::ValidationFailed(_)));
        // Value should not have changed
        assert_eq!(param.get(), 25);
    }

    #[test]
    fn test_validate_rejects_initial_value() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        // Validate rejects the default value during declaration
        let result = node
            .declare_parameter("speed")
            .default(13i64)
            .validate(validate_multiple_of_5)
            .mandatory();
        assert!(matches!(
            result,
            Err(DeclarationError::InitialValueRejected(_))
        ));
    }

    #[test]
    fn test_on_change_fires_after_set() {
        use std::sync::atomic::{AtomicI64, Ordering};

        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let observed = Arc::new(AtomicI64::new(0));
        let observed_clone = Arc::clone(&observed);
        param.on_change(move |value: &i64| {
            observed_clone.store(*value, Ordering::SeqCst);
        });

        param.set(75).unwrap();
        assert_eq!(observed.load(Ordering::SeqCst), 75);
    }

    #[test]
    fn test_on_change_optional_fires_with_none_on_unset() {
        use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};

        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .optional()
            .unwrap();

        let last_value = Arc::new(AtomicI64::new(0));
        let was_none = Arc::new(AtomicBool::new(false));
        let last_value_clone = Arc::clone(&last_value);
        let was_none_clone = Arc::clone(&was_none);
        param.on_change(move |value: Option<&i64>| match value {
            Some(v) => last_value_clone.store(*v, Ordering::SeqCst),
            None => was_none_clone.store(true, Ordering::SeqCst),
        });

        param.set(75).unwrap();
        assert_eq!(last_value.load(Ordering::SeqCst), 75);
        assert!(!was_none.load(Ordering::SeqCst));

        param.unset();
        assert!(was_none.load(Ordering::SeqCst));
    }

    #[test]
    fn test_on_change_not_fired_when_validate_rejects() {
        use std::sync::atomic::{AtomicBool, Ordering};

        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .validate(validate_multiple_of_5)
            .mandatory()
            .unwrap();

        let on_change_called = Arc::new(AtomicBool::new(false));
        let on_change_called_clone = Arc::clone(&on_change_called);
        param.on_change(move |_: &i64| {
            on_change_called_clone.store(true, Ordering::SeqCst);
        });

        // This should fail validation and NOT trigger on_change
        assert!(param.set(13).is_err());
        assert!(!on_change_called.load(Ordering::SeqCst));

        // This should succeed and trigger on_change
        assert!(param.set(25).is_ok());
        assert!(on_change_called.load(Ordering::SeqCst));
    }

    #[test]
    fn test_on_change_replacement() {
        use std::sync::atomic::{AtomicI64, Ordering};

        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let first_called = Arc::new(AtomicI64::new(0));
        let first_called_clone = Arc::clone(&first_called);
        param.on_change(move |value: &i64| {
            first_called_clone.store(*value, Ordering::SeqCst);
        });

        param.set(75).unwrap();
        assert_eq!(first_called.load(Ordering::SeqCst), 75);

        // Replace callback
        let second_called = Arc::new(AtomicI64::new(0));
        let second_called_clone = Arc::clone(&second_called);
        param.on_change(move |value: &i64| {
            second_called_clone.store(*value, Ordering::SeqCst);
        });

        // Reset first to detect if it fires again
        first_called.store(0, Ordering::SeqCst);
        param.set(100).unwrap();

        // Only the second callback should have fired
        assert_eq!(first_called.load(Ordering::SeqCst), 0);
        assert_eq!(second_called.load(Ordering::SeqCst), 100);
    }

    #[test]
    fn test_validate_with_range() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let range = ParameterRange {
            lower: Some(0),
            upper: Some(100),
            step: None,
        };
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .range(range)
            .validate(validate_multiple_of_5)
            .mandatory()
            .unwrap();

        // Out of range (checked before validate)
        assert!(matches!(
            param.set(200),
            Err(ParameterValueError::OutOfRange)
        ));
        // In range but fails validate
        assert!(matches!(
            param.set(13),
            Err(ParameterValueError::ValidationFailed(_))
        ));
        // Both range and validate pass
        assert!(param.set(25).is_ok());
        assert_eq!(param.get(), 25);
    }

    #[test]
    fn test_validate_optional_parameter() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("mode")
            .default(10i64)
            .validate(|value: &i64| {
                if *value < 0 {
                    Err("Must be non-negative".into())
                } else {
                    Ok(())
                }
            })
            .optional()
            .unwrap();

        assert_eq!(param.get(), Some(10));
        // Valid set
        assert!(param.set(20).is_ok());
        assert_eq!(param.get(), Some(20));
        // Invalid set
        assert!(matches!(
            param.set(-5),
            Err(ParameterValueError::ValidationFailed(_))
        ));
        assert_eq!(param.get(), Some(20));
        // Unset is always valid
        param.unset();
        assert_eq!(param.get(), None);
    }

    #[test]
    fn test_validate_initial_value_optional_no_default() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        // Optional parameter with no default — validate not called (no initial value)
        let param = node
            .declare_parameter::<i64>("mode")
            .validate(|value: &i64| {
                if *value < 0 {
                    Err("Must be non-negative".into())
                } else {
                    Ok(())
                }
            })
            .optional()
            .unwrap();
        assert_eq!(param.get(), None);
        // But validate still runs on set
        assert!(matches!(
            param.set(-5),
            Err(ParameterValueError::ValidationFailed(_))
        ));
    }

    #[test]
    fn test_validate_via_undeclared_parameters_api() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let _param = node
            .declare_parameter("speed")
            .default(50i64)
            .validate(validate_multiple_of_5)
            .mandatory()
            .unwrap();

        // Setting via undeclared parameters API should also run validate
        assert!(matches!(
            node.use_undeclared_parameters().set("speed", 13i64),
            Err(ParameterValueError::ValidationFailed(_))
        ));
        assert!(node.use_undeclared_parameters().set("speed", 25i64).is_ok());
    }

    #[test]
    fn test_on_change_fires_via_undeclared_parameters_api() {
        use std::sync::atomic::{AtomicI64, Ordering};

        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let observed = Arc::new(AtomicI64::new(0));
        let observed_clone = Arc::clone(&observed);
        param.on_change(move |value: &i64| {
            observed_clone.store(*value, Ordering::SeqCst);
        });

        node.use_undeclared_parameters()
            .set("speed", 75i64)
            .unwrap();
        assert_eq!(observed.load(Ordering::SeqCst), 75);
    }

    #[tokio::test]
    async fn test_subscribe_mandatory_receives_changes() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let mut sub = param.subscribe();
        param.set(75).unwrap();
        let value = sub.changed().await;
        assert_eq!(value, Some(75));
    }

    #[tokio::test]
    async fn test_subscribe_optional_receives_set_and_unset() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("mode")
            .default(10i64)
            .optional()
            .unwrap();

        let mut sub = param.subscribe();

        // Set a value
        param.set(42).unwrap();
        let value = sub.changed().await;
        assert_eq!(value, Some(Some(42)));

        // Unset the value
        param.unset();
        let value = sub.changed().await;
        assert_eq!(value, Some(None));
    }

    #[tokio::test]
    async fn test_subscribe_multiple_subscribers() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let mut sub1 = param.subscribe();
        let mut sub2 = param.subscribe();

        param.set(99).unwrap();

        let v1 = sub1.changed().await;
        let v2 = sub2.changed().await;
        assert_eq!(v1, Some(99));
        assert_eq!(v2, Some(99));
    }

    #[tokio::test]
    async fn test_subscribe_returns_none_on_drop() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let mut sub = param.subscribe();
        // Drop the parameter handle — this drops the watch::Sender
        drop(param);

        let value = sub.changed().await;
        assert_eq!(value, None);
    }

    #[tokio::test]
    async fn test_subscribe_wait_for() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(10i64)
            .mandatory()
            .unwrap();

        let mut sub = param.subscribe();

        // This relies on #[tokio::test] using a single-threaded runtime,
        // so yield_now() gives deterministic interleaving.
        tokio::spawn(async move {
            tokio::task::yield_now().await;
            // Set to 20 (doesn't satisfy predicate >= 50)
            param.set(20).unwrap();
            tokio::task::yield_now().await;
            // Set to 50 (satisfies predicate)
            param.set(50).unwrap();
        });

        let value = sub.wait_for(|v| *v >= 50).await;
        assert_eq!(value, Some(50));
    }

    #[tokio::test]
    async fn test_subscribe_wait_for_already_satisfied() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(100i64)
            .mandatory()
            .unwrap();

        let mut sub = param.subscribe();

        // Current value already satisfies the predicate
        let value = sub.wait_for(|v| *v >= 50).await;
        assert_eq!(value, Some(100));
    }

    #[tokio::test]
    async fn test_subscribe_get_current_value() {
        let node = Context::default()
            .create_basic_executor()
            .create_node(&format!("param_test_node_{}", line!()))
            .unwrap();
        let param = node
            .declare_parameter("speed")
            .default(50i64)
            .mandatory()
            .unwrap();

        let sub = param.subscribe();
        assert_eq!(sub.get(), 50);

        param.set(75).unwrap();
        assert_eq!(sub.get(), 75);
    }

    /// A string-backed parameter type, of the kind a user can define today by implementing the
    /// public `ParameterVariant` trait. Its conversion from `ParameterValue` is *partial*: a
    /// value can be a `String`, and so pass any check based on `ParameterKind`, and still not
    /// be a valid `Switch`.
    #[derive(Clone, Debug, PartialEq)]
    enum Switch {
        On,
        Off,
    }

    impl From<Switch> for ParameterValue {
        fn from(value: Switch) -> Self {
            ParameterValue::String(
                match value {
                    Switch::On => "on",
                    Switch::Off => "off",
                }
                .into(),
            )
        }
    }

    impl TryFrom<ParameterValue> for Switch {
        type Error = ParameterValueError;

        fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
            match value {
                ParameterValue::String(s) => match s.as_ref() {
                    "on" => Ok(Switch::On),
                    "off" => Ok(Switch::Off),
                    other => Err(ParameterValueError::Invalid(format!(
                        "unknown Switch '{other}', expected one of: on, off"
                    ))),
                },
                _ => Err(ParameterValueError::TypeMismatch),
            }
        }
    }

    impl ParameterVariant for Switch {
        type Range = ();

        fn kind() -> ParameterKind {
            ParameterKind::String
        }

        fn type_constraints() -> Option<Arc<str>> {
            Some("one of: on, off".into())
        }
    }

    #[test]
    fn test_constraints_come_from_the_type_unless_the_declaration_has_its_own() {
        let node = test_node("test_constraints_come_from_the_type");

        // What `ros2 param describe` shows for a parameter
        let constraints = |name: &str| {
            let map = node.parameter_interface().parameter_map.lock().unwrap();
            match map.storage.get(name) {
                Some(ParameterStorage::Declared(it)) => it.options().constraints.to_string(),
                _ => panic!("{name} is not declared"),
            }
        };

        let of_type = node.declare_parameter("of_type").default(Switch::On);
        let _of_type = of_type.mandatory().unwrap();
        assert_eq!(constraints("of_type"), "one of: on, off");

        let even = ParameterConversion::integer(|value: &i64| *value, Ok::<_, String>)
            .with_constraints("an even number");

        let of_conversion = node.declare_parameter_with("of_conversion", even.clone());
        let _of_conversion = of_conversion.default(2).mandatory().unwrap();
        assert_eq!(constraints("of_conversion"), "an even number");

        let own = node.declare_parameter_with("own", even).default(2);
        let _own = own.constraints("2 or 4").mandatory().unwrap();
        assert_eq!(constraints("own"), "2 or 4");
    }

    fn rmw_string(value: &str) -> RmwParameterValue {
        RmwParameterValue {
            type_: ParameterType::PARAMETER_STRING,
            string_value: value.into(),
            ..Default::default()
        }
    }

    #[test]
    fn test_service_path_rejects_value_of_right_kind_but_wrong_type() {
        let node = test_node("test_service_path_rejects_value_of_right_kind_but_wrong_type");

        let param: MandatoryParameter<Switch> = node
            .declare_parameter("switch")
            .default(Switch::On)
            .mandatory()
            .unwrap();

        let set = |value| {
            let map = &node.parameter_interface().parameter_map;
            super::service::set_parameter(map, "switch".into(), value).map(|notify| notify())
        };

        // A valid value is accepted.
        assert!(set(rmw_string("off")).is_ok());
        assert_eq!(param.get(), Switch::Off);

        // "banana" is a perfectly good string, so the parameter kind matches. It is not a
        // Switch, though, and accepting it would make the next `get()` panic.
        //
        // Asserted in full because this string is what an operator sees come back from
        // `ros2 param set`, and because the reason travels through a `Display` that used to
        // prepend a duplicate of the context added here.
        let err = set(rmw_string("banana")).unwrap_err();

        assert_eq!(
            err,
            "Parameter value is not valid for this parameter's type: \
             unknown Switch 'banana', expected one of: on, off"
        );

        // A genuine kind mismatch still reports as one.
        let err = set(RmwParameterValue {
            type_: ParameterType::PARAMETER_INTEGER,
            integer_value: 42,
            ..Default::default()
        })
        .unwrap_err();

        assert!(err.contains("different type"), "unexpected reason: {err}");

        // Neither was applied, and reading the parameter still works.
        assert_eq!(param.get(), Switch::Off);
    }

    #[test]
    fn test_undeclared_set_rejects_value_of_right_kind_but_wrong_type() {
        let node = test_node("test_undeclared_set_rejects_value_of_right_kind_but_wrong_type");

        let param: MandatoryParameter<Switch> = node
            .declare_parameter("switch")
            .default(Switch::On)
            .mandatory()
            .unwrap();

        // `Parameters::set` only requires the value's kind to match the parameter's, so this
        // `Arc<str>` is accepted as far as the kind check goes even though the parameter was
        // declared as a `Switch`.
        let err = node
            .use_undeclared_parameters()
            .set::<Arc<str>>("switch", "banana".into())
            .unwrap_err();

        assert!(
            matches!(err, ParameterValueError::Invalid(_)),
            "expected Invalid, got {err:?}"
        );

        // The reason reaches the caller once, not wrapped in a restatement of itself.
        assert_eq!(
            err.to_string(),
            "unknown Switch 'banana', expected one of: on, off"
        );

        assert_eq!(param.get(), Switch::On);

        // A value that is valid for the declared type goes through.
        node.use_undeclared_parameters()
            .set::<Arc<str>>("switch", "off".into())
            .unwrap();

        assert_eq!(param.get(), Switch::Off);
    }

    /// A callback may use the node's parameters, so none may run with the map locked.
    #[test]
    fn test_validate_may_read_another_parameter() {
        let node = test_node("test_validate_may_read_another_parameter");

        let _limit = node
            .declare_parameter::<i64>("limit")
            .default(5)
            .mandatory()
            .unwrap();

        let inner = Arc::downgrade(&node);

        let _speed = node
            .declare_parameter::<i64>("speed")
            .default(1)
            .validate(move |v| {
                let limit = inner
                    .upgrade()
                    .and_then(|node| node.use_undeclared_parameters().get::<i64>("limit"))
                    .unwrap_or(0);

                if *v <= limit {
                    Ok(())
                } else {
                    Err(format!("above {limit}"))
                }
            })
            .mandatory()
            .unwrap();

        let all = node.use_undeclared_parameters();
        assert!(all.set("speed", 4i64).is_ok());
        assert!(all.set("speed", 9i64).is_err());
    }

    #[test]
    fn test_read_only_is_reported_before_the_range() {
        let node = test_node("test_read_only_is_reported_before_the_range");

        let _x = node
            .declare_parameter::<i64>("x")
            .default(1)
            .range(ParameterRange {
                lower: Some(0),
                upper: Some(5),
                step: None,
            })
            .read_only()
            .unwrap();

        assert!(matches!(
            node.use_undeclared_parameters().set("x", 9i64),
            Err(ParameterValueError::ReadOnly)
        ));
    }

    #[test]
    fn test_a_read_only_parameter_validates_once_and_drops_the_callback() {
        let node = test_node("test_a_read_only_parameter_validates_once_and_drops_the_callback");

        let declare = |default: i64| {
            let owned = Arc::new(());
            let still_owned = Arc::downgrade(&owned);

            let result = node
                .declare_parameter::<i64>("x")
                .default(default)
                .validate(move |value| {
                    let _ = &owned;
                    validate_multiple_of_5(value)
                })
                .read_only();

            (result, still_owned)
        };

        // The callback also checks the initial value
        let (result, _) = declare(3);

        assert!(matches!(
            result.err(),
            Some(DeclarationError::InitialValueRejected(_))
        ));

        // No later value can arrive, so what the callback owned is gone
        let (result, still_owned) = declare(5);
        assert_eq!(result.as_ref().unwrap().get(), 5);
        assert!(still_owned.upgrade().is_none());
    }

    /// A callback is told about the values stored after it was registered, and not about one that
    /// was already readable by then.
    #[test]
    fn test_a_new_callback_does_not_see_an_earlier_write() {
        let node = test_node("test_a_new_callback_does_not_see_an_earlier_write");

        let x = node
            .declare_parameter::<i64>("x")
            .default(1)
            .mandatory()
            .unwrap();

        let write = |value| {
            ParameterMap::write(
                &node.parameter_interface().parameter_map,
                "x".into(),
                ParameterValue::Integer(value),
            )
            .unwrap()
        };

        // The value is stored, but its notification has not run yet
        let notify = write(2);
        assert_eq!(x.get(), 2);

        let seen = Arc::new(Mutex::new(Vec::new()));
        let inner_seen = Arc::clone(&seen);
        x.on_change(move |value| inner_seen.lock().unwrap().push(*value));

        notify();
        assert!(seen.lock().unwrap().is_empty());

        write(3)();
        assert_eq!(*seen.lock().unwrap(), [3]);
    }

    #[test]
    fn test_a_dynamic_parameter_accepts_a_typed_value() {
        let node = test_node("test_a_dynamic_parameter_accepts_a_typed_value");

        let x = node
            .declare_parameter::<ParameterValue>("x")
            .default(ParameterValue::Integer(1))
            .mandatory()
            .unwrap();

        node.use_undeclared_parameters().set("x", 2.5f64).unwrap();
        assert_eq!(x.get(), ParameterValue::Double(2.5));
    }

    /// A subscription ends with its parameter, so it must not keep the parameter alive.
    #[test]
    fn test_a_subscription_does_not_keep_the_parameter_alive() {
        let node = test_node("test_a_subscription_does_not_keep_the_parameter_alive");

        let x = node
            .declare_parameter::<i64>("x")
            .default(1)
            .mandatory()
            .unwrap();

        let subscription = x.subscribe();
        drop(x);

        assert!(subscription.rx.has_changed().is_err());
        assert_eq!(subscription.get(), 1);
    }

    /// Checks run user code with the map unlocked, so a parameter can be declared anew between
    /// its check and the write. Its value would then go to the old one, and only `b` would be set.
    #[test]
    fn test_an_atomic_write_notices_a_new_declaration() {
        let node = test_node("test_an_atomic_write_notices_a_new_declaration");

        let a = node
            .declare_parameter::<i64>("a")
            .default(1)
            .mandatory()
            .unwrap();

        let a = Arc::new(Mutex::new(Some(a)));
        let (inner_node, inner_a) = (Arc::downgrade(&node), Arc::clone(&a));

        // Checking `b` replaces `a` by a new parameter
        let b = node
            .declare_parameter::<i64>("b")
            .default(0)
            .validate(move |value| {
                if *value != 0 {
                    let mut a = inner_a.lock().unwrap();
                    *a = None;
                    *a = inner_node.upgrade().map(|node| {
                        node.declare_parameter::<i64>("a")
                            .default(2)
                            .mandatory()
                            .unwrap()
                    });
                }

                Ok(())
            })
            .mandatory()
            .unwrap();

        let written = ParameterMap::write_all(
            &node.parameter_interface().parameter_map,
            vec![
                ("a".into(), ParameterValue::Integer(7)),
                ("b".into(), ParameterValue::Integer(1)),
            ],
        );

        assert!(matches!(written.err(), Some(WriteError::ParametersChanged)));

        assert_eq!(a.lock().unwrap().as_ref().unwrap().get(), 2);
        assert_eq!(b.get(), 0);
    }

    #[test]
    fn test_an_atomic_write_notices_a_dropped_parameter() {
        let node = test_node("test_an_atomic_write_notices_a_dropped_parameter");

        let a = node
            .declare_parameter::<i64>("a")
            .default(1)
            .mandatory()
            .unwrap();

        let a = Mutex::new(Some(a));

        // Checking `b` drops `a`
        let b = node
            .declare_parameter::<i64>("b")
            .default(0)
            .validate(move |value| {
                if *value != 0 {
                    *a.lock().unwrap() = None;
                }

                Ok(())
            })
            .mandatory()
            .unwrap();

        let written = ParameterMap::write_all(
            &node.parameter_interface().parameter_map,
            vec![
                ("a".into(), ParameterValue::Integer(2)),
                ("b".into(), ParameterValue::Integer(1)),
            ],
        );

        assert!(matches!(written.err(), Some(WriteError::ParametersChanged)));
        assert_eq!(b.get(), 0);
    }

    #[test]
    fn test_an_atomic_write_notices_a_declaration_of_an_undeclared_name() {
        let node = test_node("test_an_atomic_write_notices_a_declaration_of_an_undeclared_name");
        node.use_undeclared_parameters();

        let a = Arc::new(Mutex::new(None));
        let (inner_node, inner_a) = (Arc::downgrade(&node), Arc::clone(&a));

        // Checking `b` declares `a`, which was undeclared until then
        let b = node
            .declare_parameter::<i64>("b")
            .default(0)
            .validate(move |value| {
                if *value != 0 {
                    *inner_a.lock().unwrap() = inner_node.upgrade().map(|node| {
                        node.declare_parameter::<i64>("a")
                            .default(2)
                            .mandatory()
                            .unwrap()
                    });
                }

                Ok(())
            })
            .mandatory()
            .unwrap();

        let written = ParameterMap::write_all(
            &node.parameter_interface().parameter_map,
            vec![
                ("a".into(), ParameterValue::Integer(7)),
                ("b".into(), ParameterValue::Integer(1)),
            ],
        );

        assert!(matches!(written.err(), Some(WriteError::ParametersChanged)));

        assert_eq!(a.lock().unwrap().as_ref().unwrap().get(), 2);
        assert_eq!(b.get(), 0);
    }

    #[test]
    fn test_a_declaration_notices_one_made_by_its_discriminator() {
        let node = test_node("test_a_declaration_notices_one_made_by_its_discriminator");
        let mut first = None;

        let second = node
            .declare_parameter::<i64>("x")
            .discriminate(|_| {
                first = node
                    .declare_parameter::<i64>("x")
                    .default(1)
                    .mandatory()
                    .ok();

                Some(2)
            })
            .mandatory();

        assert_eq!(second.err(), Some(DeclarationError::AlreadyDeclared));

        // The first declaration is untouched and still reachable by name.
        let first = first.unwrap();
        node.use_undeclared_parameters().set("x", 3i64).unwrap();
        assert_eq!(first.get(), 3);
    }

    #[test]
    fn test_the_last_of_two_atomic_writes_to_one_parameter_wins() {
        let node = test_node("test_the_last_of_two_atomic_writes_to_one_parameter_wins");

        let x = node
            .declare_parameter::<i64>("x")
            .default(1)
            .mandatory()
            .unwrap();

        let written = ParameterMap::write_all(
            &node.parameter_interface().parameter_map,
            vec![
                ("x".into(), ParameterValue::Integer(2)),
                ("x".into(), ParameterValue::Integer(3)),
            ],
        );

        assert_eq!(written.unwrap().len(), 2);
        assert_eq!(x.get(), 3);
    }

    /// Dropping a parameter drops its callbacks, and with them whatever they own. That must not
    /// happen while the map is locked, since another parameter needs the same lock to go away.
    #[test]
    fn test_a_callback_may_own_another_parameter() {
        let node = test_node("test_a_callback_may_own_another_parameter");

        let owned = node
            .declare_parameter::<i64>("owned")
            .default(1)
            .mandatory()
            .unwrap();

        let owner = node
            .declare_parameter::<i64>("owner")
            .default(1)
            .mandatory()
            .unwrap();

        owner.on_change(move |value| owned.set(*value).unwrap());
        owner.set(4).unwrap();

        let all = node.use_undeclared_parameters();
        assert_eq!(all.get::<i64>("owned"), Some(4));

        // Dropping the owner drops the callback, and with it the other parameter
        drop(owner);
        assert_eq!(all.get::<i64>("owned"), None);
    }

    /// A type that is limited to a range wherever it is used.
    #[derive(Clone, Debug, PartialEq)]
    struct Percentage(i64);

    impl From<Percentage> for ParameterValue {
        fn from(value: Percentage) -> Self {
            ParameterValue::Integer(value.0)
        }
    }

    impl TryFrom<ParameterValue> for Percentage {
        type Error = ParameterValueError;

        fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
            i64::try_from(value).map(Percentage)
        }
    }

    #[derive(Clone, Default)]
    struct PercentageRange;

    impl From<PercentageRange> for ParameterRanges {
        fn from(_: PercentageRange) -> Self {
            ParameterRange {
                lower: Some(0),
                upper: Some(100),
                step: None,
            }
            .into()
        }
    }

    impl ParameterVariant for Percentage {
        type Range = PercentageRange;

        fn kind() -> ParameterKind {
            ParameterKind::Integer
        }
    }

    #[test]
    fn test_the_default_range_of_a_type_applies() {
        let node = test_node("test_the_default_range_of_a_type_applies");

        let result = node
            .declare_parameter("too_much")
            .default(Percentage(150))
            .mandatory();

        assert_eq!(result.err(), Some(DeclarationError::InitialValueOutOfRange));

        let share = node
            .declare_parameter("share")
            .default(Percentage(50))
            .mandatory()
            .unwrap();

        assert!(matches!(
            share.set(Percentage(150)),
            Err(ParameterValueError::OutOfRange)
        ));
    }

    /// A value of the right kind that the type refuses is reported with the reason, since "wrong
    /// type" says nothing about what to change in the parameter file.
    #[test]
    fn test_a_refused_override_or_prior_value_says_why() {
        let node = Context::new(
            ["--ros-args", "-p", "from_file:=banana", "-p", "number:=3"].map(String::from),
            InitOptions::default(),
        )
        .unwrap()
        .create_basic_executor()
        .create_node(&format!("param_test_node_{}", line!()))
        .unwrap();

        let declare = |name: &str| node.declare_parameter(name).default(Switch::On);

        // An override of the right ROS 2 type that is not a `Switch`
        let err = declare("from_file").mandatory().err();

        let Some(DeclarationError::InvalidOverrideValue(reason)) = err else {
            panic!("unexpected result: {err:?}");
        };

        assert!(reason.contains("banana"), "unexpected reason: {reason}");

        // An override of another ROS 2 type
        assert_eq!(
            declare("number").mandatory().err(),
            Some(DeclarationError::OverrideValueTypeMismatch)
        );

        let ignored = declare("from_file").ignore_override().mandatory().unwrap();
        assert_eq!(ignored.get(), Switch::On);

        // The same for a value that was set before the declaration
        node.use_undeclared_parameters()
            .set("prior", Arc::<str>::from("banana"))
            .unwrap();

        let err = declare("prior").mandatory().err();

        let Some(DeclarationError::InvalidPriorValue(reason)) = err else {
            panic!("unexpected result: {err:?}");
        };

        assert!(reason.contains("banana"), "unexpected reason: {reason}");

        let discarded = declare("prior")
            .discard_mismatching_prior_value()
            .mandatory()
            .unwrap();

        assert_eq!(discarded.get(), Switch::On);
    }

    /// A type with values that it can be created with but does not accept back.
    #[derive(Clone, Debug, PartialEq)]
    struct Port(i64);

    impl From<Port> for ParameterValue {
        fn from(value: Port) -> Self {
            ParameterValue::Integer(value.0)
        }
    }

    impl TryFrom<ParameterValue> for Port {
        type Error = ParameterValueError;

        fn try_from(value: ParameterValue) -> Result<Self, Self::Error> {
            let port = i64::try_from(value)?;
            u16::try_from(port)
                .map(|_| Port(port))
                .map_err(|_| ParameterValueError::Invalid(format!("{port} is not a port")))
        }
    }

    impl ParameterVariant for Port {
        type Range = ();

        fn kind() -> ParameterKind {
            ParameterKind::Integer
        }
    }

    /// Whatever is accepted has to be readable afterwards.
    #[test]
    fn test_a_value_that_would_not_read_back_is_refused() {
        let node = test_node("test_a_value_that_would_not_read_back_is_refused");

        let port = node
            .declare_parameter("port")
            .default(Port(80))
            .mandatory()
            .unwrap();

        assert!(matches!(
            port.set(Port(70000)),
            Err(ParameterValueError::Invalid(_))
        ));

        assert_eq!(port.get(), Port(80));

        let optional = node
            .declare_parameter::<Port>("optional")
            .optional()
            .unwrap();

        assert!(optional.set(Port(70000)).is_err());
        assert_eq!(optional.get(), None);

        let result = node
            .declare_parameter("default")
            .default(Port(70000))
            .mandatory();

        assert!(matches!(
            result.err(),
            Some(DeclarationError::InitialValueRejected(_))
        ));
    }
}
