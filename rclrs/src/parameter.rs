mod override_map;
mod range;
mod service;
mod value;

pub(crate) use override_map::*;
pub use range::*;
use service::*;
pub use value::*;

use ros_env::rcl_interfaces::msg::rmw::{ParameterType, ParameterValue as RmwParameterValue};

use crate::{
    call_string_getter_with_rcl_node, rcl_bindings::*, Node, RclrsError, ENTITY_LIFECYCLE_MUTEX,
};
use std::{
    collections::{btree_map::Entry, BTreeMap},
    fmt::Debug,
    marker::PhantomData,
    sync::{Arc, Mutex, RwLock, Weak},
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
#[must_use]
pub struct ParameterBuilder<'a, T: ParameterVariant> {
    /// The name within the node, which is also what parameter files and `ros2 param` use. Dots
    /// group related parameters, as in `wheel.radius`.
    name: Arc<str>,

    /// The value from the code, for when nobody gave another one.
    default_value: Option<T>,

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
    validate: Option<TypedValidateCallback<T>>,
}

impl<'a, T: ParameterVariant> ParameterBuilder<'a, T> {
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

    /// If the parameter was set to a value before being declared with a type
    /// that does not match this declaration, discard the prior value instead
    /// of emitting a [`DeclarationError::PriorValueTypeMismatch`].
    ///
    /// If the type of the prior value does match the declaration, it will
    /// still be provided to the discriminator.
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

    /// Sets the range for the parameter.
    pub fn range(mut self, range: T::Range) -> Self {
        self.options.ranges = range.into();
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
    if let Some(prior) = available.prior_value {
        if available.ranges.in_range(&prior.clone().into()) {
            return Some(prior);
        }
    }
    if available.override_value.is_some() {
        return available.override_value;
    }
    available.default_value
}

type DiscriminatorFunction<'a, T> = Box<dyn FnOnce(AvailableValues<T>) -> Option<T> + 'a>;
type TypedValidateCallback<T> = Arc<dyn Fn(&T) -> Result<(), String> + Send + Sync>;

/// Wraps a typed validate callback into a type-erased one that operates on `ParameterValue`.
///
/// The `expect` here is safe: this callback is only invoked from
/// `validate_parameter_setting` which checks the type discriminant first,
/// and from `Parameters::set()` which checks `T::kind() == param.kind`.
fn wrap_validate_callback<T: ParameterVariant>(
    callback: TypedValidateCallback<T>,
) -> ValidateCallback {
    Arc::new(move |pv: &ParameterValue| {
        let typed: T = pv.clone().try_into().ok().expect(
            "type mismatch in validate callback wrapper — parameter type is fixed at declaration",
        );
        callback(&typed)
    })
}

impl<T: ParameterVariant> ParameterBuilder<'_, T> {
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

        if let Some(value) = &initial_value {
            if !self.options.ranges.in_range(&value.clone().into()) {
                return Err(DeclarationError::InitialValueOutOfRange);
            }
        }

        // If the parameter is mandatory or read-only, it must have a value
        if initial_value.is_none() && !handle.is_optional() {
            return Err(DeclarationError::NoValueAvailable);
        }

        if let (Some(validate), Some(value)) = (&self.validate, &initial_value) {
            validate(value).map_err(DeclarationError::InitialValueRejected)?;
        }

        // The value of a read-only parameter never changes, so nothing is left to validate
        let validate = self.validate.filter(|_| !handle.is_read_only());

        let stored = Arc::new(RwLock::new(initial_value.map(|value| value.into())));
        let (change_tx, _) = watch::channel(());
        let ranges = self.options.ranges.clone();

        // From here on the parameter can be found by name, also by other nodes
        self.interface.store_parameter(
            Arc::clone(&self.name),
            DeclaredStorage {
                value: Arc::clone(&stored),
                kind: T::kind(),
                read_only: handle.is_read_only(),
                options: self.options,
                validate: validate.clone().map(wrap_validate_callback),
                on_change: None,
                change_tx: change_tx.clone(),
            },
        );

        Ok(Declaration {
            name: self.name,
            map: Arc::downgrade(&self.interface.parameter_map),
            stored,
            ranges,
            validate,
            change_tx,
            _marker: PhantomData,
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

        let override_value =
            Self::convert_available(override_value, DeclarationError::OverrideValueTypeMismatch)?;

        // The value that was set before this declaration
        let prior_value = self.interface.undeclared_value(&self.name)?;

        let prior_value =
            Self::convert_available(prior_value, DeclarationError::PriorValueTypeMismatch);

        let prior_value = match prior_value {
            Err(_) if self.discard_mismatching_prior_value => None,
            converted => converted?,
        };

        Ok((override_value, prior_value))
    }

    /// Converts an override or a prior value to the type of the parameter, if there is one.
    ///
    /// It fails with `wrong_type` if the parameter cannot hold the value.
    fn convert_available(
        value: Option<ParameterValue>,
        wrong_type: DeclarationError,
    ) -> Result<Option<T>, DeclarationError> {
        let Some(value) = value else {
            return Ok(None);
        };

        match T::try_from(value) {
            Ok(value) => Ok(Some(value)),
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
///
/// The three kinds of handle are all built on this. They differ only in what they let the user do.
struct Declaration<T> {
    name: Arc<str>,

    /// The parameters of the node. Weak, because a handle may outlive the node it came from.
    map: Weak<Mutex<ParameterMap>>,

    /// The value, shared with the map. It is `None` for an optional parameter that is unset.
    stored: Arc<RwLock<Option<ParameterValue>>>,

    /// The range that every value has to be in. The map has another copy of it for writes by name.
    ranges: ParameterRanges,

    /// The user's own check. The map has another copy of it for writes by name.
    validate: Option<TypedValidateCallback<T>>,

    /// Wakes the subscriptions. They read the new value themselves.
    change_tx: watch::Sender<()>,

    _marker: PhantomData<T>,
}

impl<T: ParameterVariant> Declaration<T> {
    /// The current value, or `None` for an optional parameter that is unset.
    fn get(&self) -> Option<T> {
        read(&self.stored)
    }

    /// The value of a parameter that cannot be unset.
    fn value(&self) -> T {
        self.get()
            .expect("a mandatory or read-only parameter is declared with a value and never unset")
    }

    /// Checks a value from the user and stores it. This is `set` for the handles that can be
    /// written to.
    ///
    /// A write by name or through the parameter services does not come through here. The map has
    /// its own checks for those.
    fn set(&self, typed: T) -> Result<(), ParameterValueError> {
        let value: ParameterValue = typed.clone().into();
        if !self.ranges.in_range(&value) {
            return Err(ParameterValueError::OutOfRange);
        }

        if let Some(validate) = &self.validate {
            validate(&typed).map_err(ParameterValueError::ValidationFailed)?;
        }

        self.store(Some(value));

        Ok(())
    }

    /// Stores a value that has passed every check, or `None` to unset the parameter, and tells
    /// everyone interested.
    fn store(&self, value: Option<ParameterValue>) {
        // Store the value and look up the callback while the map is locked, so that no other callback
        // can be registered in between. The lock is only held inside this block.
        let on_change = if let Some(map) = self.map.upgrade() {
            let map = map.lock().unwrap();
            *self.stored.write().unwrap() = value.clone();
            map.get_on_change_callback(&self.name)
        } else {
            *self.stored.write().unwrap() = value.clone();
            None
        };

        // The callback is user code and may use other parameters of the node, which needs the same
        // lock. That is why it is called here, after the block above has released it.
        if let Some(on_change) = on_change {
            on_change(value.as_ref());
        }

        let _ = self.change_tx.send(());
    }

    /// Registers the user's callback in the map, which does not know `T` and so passes it a
    /// [`ParameterValue`].
    fn set_on_change(&self, callback: impl Fn(Option<&T>) + Send + Sync + 'static) {
        let Some(map) = self.map.upgrade() else {
            return;
        };

        let type_erased: OnChangeCallback = Arc::new(move |value: Option<&ParameterValue>| {
            let typed = value.map(|value| {
                T::try_from(value.clone())
                    .ok()
                    .expect("the type of a parameter is fixed when it is declared")
            });

            callback(typed.as_ref());
        });

        map.lock()
            .unwrap()
            .set_on_change_callback(&self.name, type_erased);
    }
}

impl<T> Drop for Declaration<T> {
    fn drop(&mut self) {
        if let Some(map) = self.map.upgrade() {
            map.lock().unwrap().storage.remove(&self.name);
        }
    }
}

/// Reads a shared value as the type that the parameter was declared with.
fn read<T: ParameterVariant>(stored: &RwLock<Option<ParameterValue>>) -> Option<T> {
    let value = stored.read().unwrap().clone();

    value.map(|value| value.try_into().ok().unwrap())
}

impl<T: ParameterVariant> TryFrom<ParameterBuilder<'_, T>> for OptionalParameter<T> {
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T>) -> Result<Self, Self::Error> {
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

impl<T: ParameterVariant + Debug> Debug for MandatoryParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MandatoryParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.value())
            .field("range", &self.declaration.ranges)
            .finish()
    }
}

impl<T: ParameterVariant> TryFrom<ParameterBuilder<'_, T>> for MandatoryParameter<T> {
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T>) -> Result<Self, Self::Error> {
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

impl<T: ParameterVariant + Debug> Debug for OptionalParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OptionalParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.get())
            .field("range", &self.declaration.ranges)
            .finish()
    }
}

/// A parameter that must have a value and cannot be written to
/// This struct has ownership of the declared parameter. Additional parameter declaration will fail
/// while this struct exists and the parameter will be undeclared when it is dropped.
pub struct ReadOnlyParameter<T> {
    declaration: Declaration<T>,
}

impl<T: ParameterVariant + Debug> Debug for ReadOnlyParameter<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ReadOnlyParameter")
            .field("name", &self.declaration.name)
            .field("value", &self.declaration.value())
            .finish()
    }
}

impl<T: ParameterVariant> TryFrom<ParameterBuilder<'_, T>> for ReadOnlyParameter<T> {
    type Error = DeclarationError;

    fn try_from(builder: ParameterBuilder<T>) -> Result<Self, Self::Error> {
        Ok(Self {
            declaration: builder.declare(HandleKind::ReadOnly)?,
        })
    }
}

type ValidateCallback = Arc<dyn Fn(&ParameterValue) -> Result<(), String> + Send + Sync>;
type OnChangeCallback = Arc<dyn Fn(Option<&ParameterValue>) + Send + Sync>;

/// What the parameter map keeps for a declared parameter.
struct DeclaredStorage {
    /// Shared with the handle. It is `None` for an optional parameter that is unset.
    value: Arc<RwLock<Option<ParameterValue>>>,

    /// The ROS 2 type that every value must have, or [`ParameterKind::Dynamic`] if the parameter
    /// may change its type.
    kind: ParameterKind,

    /// Whether every write is refused. ROS 2 has this as a flag in the parameter's descriptor.
    read_only: bool,

    /// The description, constraints and ranges, which the `describe_parameters` service reports.
    options: ParameterOptions,

    /// The user's own check, for writes by name and through the parameter services. A read-only
    /// parameter has none, since its value never changes.
    validate: Option<ValidateCallback>,

    /// The user's callback for changes, of which there is at most one. It is called for every
    /// write, also for those through the handle.
    on_change: Option<OnChangeCallback>,

    /// Wakes the subscriptions after a write by name. The handle has another copy.
    change_tx: watch::Sender<()>,
}

impl Debug for DeclaredStorage {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DeclaredStorage")
            .field("value", &self.value)
            .field("kind", &self.kind)
            .field("read_only", &self.read_only)
            .field("options", &self.options)
            .field("validate", &self.validate.as_ref().map(|_| ".."))
            .field("on_change", &self.on_change.as_ref().map(|_| ".."))
            .field("change_tx", &"..")
            .finish()
    }
}

#[derive(Debug)]
enum ParameterStorage {
    Declared(DeclaredStorage),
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
            ParameterStorage::Declared(s) => match s.kind {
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
                    .value
                    .read()
                    .unwrap()
                    .as_ref()
                    .map(|v| v.rcl_parameter_type())
                    .unwrap_or(ParameterType::PARAMETER_NOT_SET),
            },
            ParameterStorage::Undeclared(value) => value.rcl_parameter_type(),
        }
    }

    /// The current value, or `None` for an optional parameter that is unset.
    fn value(&self) -> Option<ParameterValue> {
        match self {
            ParameterStorage::Declared(parameter) => parameter.value.read().unwrap().clone(),
            ParameterStorage::Undeclared(value) => Some(value.clone()),
        }
    }
}

#[derive(Debug, Default)]
pub(crate) struct ParameterMap {
    storage: BTreeMap<Arc<str>, ParameterStorage>,
    allow_undeclared: bool,
}

impl ParameterMap {
    /// Validates the requested parameter setting and returns an error if the requested value is
    /// not valid. Runs built-in checks (type, range, read-only) and then the custom validate
    /// callback if one is registered.
    fn validate_parameter_setting(
        &self,
        name: &str,
        value: RmwParameterValue,
    ) -> Result<ParameterValue, String> {
        let Ok(value): Result<ParameterValue, _> = value.try_into() else {
            return Err("Invalid parameter type".into());
        };
        match self.storage.get(name) {
            Some(entry) => {
                if let ParameterStorage::Declared(storage) = entry {
                    if std::mem::discriminant(&storage.kind)
                        == std::mem::discriminant(&value.kind())
                        || matches!(storage.kind, ParameterKind::Dynamic)
                    {
                        if !storage.options.ranges.in_range(&value) {
                            return Err("Parameter value is out of range".into());
                        }
                        if storage.read_only {
                            return Err("Parameter is read only".into());
                        }
                        if let Some(validate) = &storage.validate {
                            validate(&value)?;
                        }
                    } else {
                        return Err(
                            "Parameter set to different type and dynamic typing is disabled".into(),
                        );
                    }
                }
            }
            None => {
                if !self.allow_undeclared {
                    return Err(
                        "Parameter was not declared and undeclared parameters are not allowed"
                            .into(),
                    );
                }
            }
        }
        Ok(value)
    }

    /// Stores the requested parameter in the map and returns the on_change callback (if any).
    /// The callback is returned rather than invoked here so that callers can invoke it
    /// after releasing the map lock, avoiding deadlocks if the callback accesses the map.
    fn store_parameter(
        &mut self,
        name: Arc<str>,
        value: ParameterValue,
    ) -> Option<OnChangeCallback> {
        match self.storage.entry(name) {
            Entry::Occupied(mut entry) => match entry.get_mut() {
                ParameterStorage::Declared(storage) => {
                    let on_change = storage.on_change.clone();
                    *storage.value.write().unwrap() = Some(value);
                    // Notify async subscribers
                    let _ = storage.change_tx.send(());
                    on_change
                }
                ParameterStorage::Undeclared(param) => {
                    *param = value;
                    None
                }
            },
            Entry::Vacant(entry) => {
                entry.insert(ParameterStorage::Undeclared(value));
                None
            }
        }
    }

    /// Clones the on_change callback Arc for the named parameter.
    fn get_on_change_callback(&self, name: &str) -> Option<OnChangeCallback> {
        if let Some(ParameterStorage::Declared(storage)) = self.storage.get(name) {
            return storage.on_change.clone();
        }
        None
    }

    /// Registers an on_change callback for the named parameter.
    fn set_on_change_callback(&mut self, name: &str, cb: OnChangeCallback) {
        if let Some(ParameterStorage::Declared(storage)) = self.storage.get_mut(name) {
            storage.on_change = Some(cb);
        }
    }
}

impl<T: ParameterVariant> MandatoryParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> T {
        self.declaration.value()
    }

    /// Sets the parameter value.
    /// Returns [`ParameterValueError::OutOfRange`] if the value is out of the parameter's range.
    /// Returns [`ParameterValueError::ValidationFailed`] if the validate callback rejects the value.
    pub fn set<U: Into<T>>(&self, value: U) -> Result<(), ParameterValueError> {
        self.declaration.set(value.into())
    }

    /// Registers a callback invoked after a parameter value is successfully changed.
    /// This is the correct place for side effects (reconfiguring algorithms, logging, etc.).
    /// Replaces any previously registered on_change callback.
    /// Called for changes from both `param.set()` and service calls.
    pub fn on_change(&self, callback: impl Fn(&T) + Send + Sync + 'static) {
        self.declaration.set_on_change(move |value| {
            // A mandatory parameter is never unset.
            if let Some(value) = value {
                callback(value);
            }
        });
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
        let value = Arc::clone(&self.declaration.stored);
        ParameterSubscription {
            rx: self.declaration.change_tx.subscribe(),
            get_value: Arc::new(move || {
                read(&value).expect("a mandatory parameter always has a value")
            }),
        }
    }
}

impl<T: ParameterVariant> ReadOnlyParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> T {
        self.declaration.value()
    }
}

impl<T: ParameterVariant> OptionalParameter<T> {
    /// Returns a clone of the most recent value of the parameter.
    pub fn get(&self) -> Option<T> {
        self.declaration.get()
    }

    /// Assigns a value to the optional parameter, setting it to `Some(value)`.
    /// Returns [`ParameterValueError::OutOfRange`] if the value is out of the parameter's range.
    /// Returns [`ParameterValueError::ValidationFailed`] if the validate callback rejects the value.
    pub fn set<U: Into<T>>(&self, value: U) -> Result<(), ParameterValueError> {
        self.declaration.set(value.into())
    }

    /// Unsets the optional parameter value to `None`.
    pub fn unset(&self) {
        self.declaration.store(None);
    }

    /// Registers a callback invoked after a parameter value is successfully changed.
    /// Receives `Some(&value)` when set, `None` when unset.
    /// Replaces any previously registered on_change callback.
    /// Called for changes from both `param.set()` / `param.unset()` and service calls.
    pub fn on_change(&self, callback: impl Fn(Option<&T>) + Send + Sync + 'static) {
        self.declaration.set_on_change(callback);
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
        let value = Arc::clone(&self.declaration.stored);
        ParameterSubscription {
            rx: self.declaration.change_tx.subscribe(),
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
#[derive(Debug)]
pub enum ParameterValueError {
    /// Parameter value was out of the parameter's range.
    OutOfRange,
    /// Parameter was stored in a static type and an operation on a different type was attempted.
    TypeMismatch,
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
    /// The initial value that was selected is out of range.
    InitialValueOutOfRange,
    /// An invalid range was provided to a parameter declaration (i.e. lower bound > higher bound).
    InvalidRange,
    /// The custom validation callback rejected the initial value during declaration.
    InitialValueRejected(String),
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
            DeclarationError::InitialValueOutOfRange => write!(f, "the initial value that was selected is out of range"),
            DeclarationError::InvalidRange => write!(f, "an invalid range was provided to a parameter declaration (i.e. lower bound > higher bound)"),
            DeclarationError::InitialValueRejected(reason) => write!(f, "the custom validation callback rejected the initial value: {reason}"),
        }
    }
}

impl std::error::Error for DeclarationError {}

impl Parameters<'_> {
    /// Tries to read a parameter of the requested type.
    ///
    /// Returns `Some(T)` if a parameter of the requested type exists, `None` otherwise.
    pub fn get<T: ParameterVariant>(&self, name: &str) -> Option<T> {
        let value = {
            let map = self.interface.parameter_map.lock().unwrap();
            map.storage.get(name)?.value()?
        };

        value.try_into().ok()
    }

    /// Tries to set a parameter with the requested value.
    ///
    /// Returns:
    /// * `Ok(())` if setting was successful.
    /// * `Err(`[`ParameterValueError::TypeMismatch`]`)` if the type of the requested value is different
    ///   from the parameter's type.
    /// * `Err(`[`ParameterValueError::OutOfRange`]`)` if the requested value is out of the parameter's
    ///   range.
    /// * `Err(`[`ParameterValueError::ReadOnly`]`)` if the parameter is read only.
    /// * `Err(`[`ParameterValueError::ValidationFailed`]`)` if the validate callback rejects the value.
    pub fn set<T: ParameterVariant>(
        &self,
        name: impl Into<Arc<str>>,
        value: T,
    ) -> Result<(), ParameterValueError> {
        let mut map = self.interface.parameter_map.lock().unwrap();
        let name: Arc<str> = name.into();
        let mut on_change_info: Option<(OnChangeCallback, ParameterValue)> = None;
        match map.storage.entry(name) {
            Entry::Occupied(mut entry) => {
                // If it's declared, we can only set if it's the same variant.
                // Undeclared parameters are dynamic by default
                match entry.get_mut() {
                    ParameterStorage::Declared(param) => {
                        if T::kind() == param.kind {
                            let value = value.into();
                            if !param.options.ranges.in_range(&value) {
                                return Err(ParameterValueError::OutOfRange);
                            }
                            if let Some(validate) = &param.validate {
                                validate(&value).map_err(ParameterValueError::ValidationFailed)?;
                            }
                            if param.read_only {
                                return Err(ParameterValueError::ReadOnly);
                            }
                            *param.value.write().unwrap() = Some(value.clone());
                            // Notify async subscribers
                            let _ = param.change_tx.send(());
                            on_change_info = param.on_change.clone().map(|cb| (cb, value));
                        } else {
                            return Err(ParameterValueError::TypeMismatch);
                        }
                    }
                    ParameterStorage::Undeclared(param) => {
                        *param = value.into();
                    }
                }
            }
            Entry::Vacant(entry) => {
                entry.insert(ParameterStorage::Undeclared(value.into()));
            }
        }
        // Release the map lock before invoking on_change
        drop(map);
        if let Some((cb, value)) = on_change_info {
            cb(Some(&value));
        }
        Ok(())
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

    /// Starts the declaration of a parameter. The builder starts with the range that the type itself
    /// asks for, which has no limits for most types.
    pub(crate) fn declare<'a, T: ParameterVariant + 'a>(
        &'a self,
        name: Arc<str>,
    ) -> ParameterBuilder<'a, T> {
        ParameterBuilder {
            name,
            default_value: None,
            ignore_override: false,
            discard_mismatching_prior_value: false,
            discriminator: Box::new(default_initial_value_discriminator::<T>),
            options: ParameterOptions {
                ranges: T::Range::default().into(),
                ..Default::default()
            },
            interface: self,
            validate: None,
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
    /// it by name. It replaces a value that was set before the declaration.
    fn store_parameter(&self, name: Arc<str>, parameter: DeclaredStorage) {
        self.parameter_map
            .lock()
            .unwrap()
            .storage
            .insert(name, ParameterStorage::Declared(parameter));
    }

    pub(crate) fn allow_undeclared(&self) {
        self.parameter_map.lock().unwrap().allow_undeclared = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::*;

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
}
