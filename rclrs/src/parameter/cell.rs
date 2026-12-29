//! The one place where the value of a declared parameter is checked and stored.

use std::{
    fmt::Debug,
    sync::{Arc, Mutex, RwLock},
};
use tokio::sync::watch;

use super::{
    DeclarationError, ParameterKind, ParameterOptions, ParameterValue, ParameterValueError,
    ParameterVariant,
};

/// The user's own check. It returns the reason if it refuses the value.
pub(super) type ValidateCallback<T> = Arc<dyn Fn(&T) -> Result<(), String> + Send + Sync>;

/// The user's callback for changes. It gets `None` when an optional parameter is unset.
type OnChangeCallback<T> = Arc<dyn Fn(Option<&T>) + Send + Sync>;

/// Stores a value that has passed every check. Runs no user code, so it may be called while the
/// parameter map is locked.
pub(super) type Commit = Box<dyn FnOnce() -> Notify + Send>;

/// Tells everyone interested that a value was stored. Runs user code, so it must be called with
/// no lock held.
pub(super) type Notify = Box<dyn FnOnce() + Send>;

/// A declared parameter, shared between the handle its declaration returned and the parameter
/// map.
///
/// Both write through [`ParameterCell::accept`], so a value is held to the same rules whether
/// it comes from the handle, from [`Parameters::set`](super::Parameters::set) or from a service.
pub(super) struct ParameterCell<T> {
    /// The description, constraints and ranges. Only the ranges are enforced.
    options: ParameterOptions,

    /// Whether every write is refused. Only the map needs this, since the handle of a read-only
    /// parameter has no way to write.
    read_only: bool,

    /// The user's own check. A read-only parameter drops it once it is declared.
    validate: Option<ValidateCallback<T>>,

    /// Shared on its own with subscriptions. Those end when the parameter is dropped, which they
    /// could not do if they kept `change_tx` alive.
    value: SharedValue<T>,

    /// The user's callback for changes, of which there is at most one.
    on_change: Mutex<Option<OnChangeCallback<T>>>,

    /// Wakes the subscriptions. They read the new value themselves.
    change_tx: watch::Sender<()>,
}

/// What the parameter map needs from a parameter whose Rust type it does not know.
pub(super) trait DeclaredParameter: Send + Sync {
    /// The ROS 2 type the parameter was declared with, or [`ParameterKind::Dynamic`] if it may
    /// change its type.
    fn kind(&self) -> ParameterKind;

    /// The description, constraints and ranges, which the `describe_parameters` service reports.
    fn options(&self) -> &ParameterOptions;

    /// Whether every write is refused. ROS 2 has this as a flag in the parameter's descriptor.
    fn is_read_only(&self) -> bool;

    /// The current value in the form that the parameter services send to other nodes, or `None`
    /// for an optional parameter that is unset.
    fn stored_value(&self) -> Option<ParameterValue>;

    /// Checks a new value and returns the write that stores it.
    ///
    /// This runs the parameter's conversion and its validate callback, both of which are user
    /// code, so it must be called with no lock held.
    fn check(self: Arc<Self>, value: ParameterValue) -> Result<Commit, ParameterValueError>;
}

impl Debug for dyn DeclaredParameter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DeclaredParameter")
            .field("kind", &self.kind())
            .field("options", self.options())
            .field("read_only", &self.is_read_only())
            .field("value", &self.stored_value())
            .finish_non_exhaustive()
    }
}

impl<T: ParameterVariant> DeclaredParameter for ParameterCell<T> {
    fn kind(&self) -> ParameterKind {
        T::kind()
    }

    fn options(&self) -> &ParameterOptions {
        &self.options
    }

    fn is_read_only(&self) -> bool {
        self.read_only
    }

    fn stored_value(&self) -> Option<ParameterValue> {
        self.value
            .read()
            .unwrap()
            .as_ref()
            .map(|value| value.stored.clone())
    }

    fn check(self: Arc<Self>, value: ParameterValue) -> Result<Commit, ParameterValueError> {
        if self.read_only {
            return Err(ParameterValueError::ReadOnly);
        }

        let value = self.accept(value)?;

        Ok(Box::new(move || Box::new(self.store(Some(value)))))
    }
}

impl<T: ParameterVariant> ParameterCell<T> {
    /// Creates the cell for a parameter that is being declared, holding its initial value to the
    /// same checks as every later one.
    pub(super) fn new(
        options: ParameterOptions,
        read_only: bool,
        validate: Option<ValidateCallback<T>>,
        initial_value: Option<T>,
    ) -> Result<Self, DeclarationError> {
        let (change_tx, _) = watch::channel(());

        let mut cell = Self {
            options,
            read_only,
            validate,
            value: Default::default(),
            on_change: Default::default(),
            change_tx,
        };

        if let Some(initial_value) = initial_value {
            let value = cell.accept(initial_value.into()).map_err(|err| match err {
                ParameterValueError::OutOfRange => DeclarationError::InitialValueOutOfRange,
                ParameterValueError::Invalid(reason)
                | ParameterValueError::ValidationFailed(reason) => {
                    DeclarationError::InitialValueRejected(reason)
                }
                other => DeclarationError::InitialValueRejected(other.to_string()),
            })?;
            *cell.value.write().unwrap() = Some(value);
        }

        if read_only {
            // It has checked its only value, so whatever the callback owns can go.
            cell.validate = None;
        }

        Ok(cell)
    }

    /// A copy of the current value, or `None` for an optional parameter that is unset.
    pub(super) fn get(&self) -> Option<T> {
        read(&self.value)
    }

    /// The value on its own, for a subscription. It stays readable after the parameter is gone.
    pub(super) fn shared_value(&self) -> SharedValue<T> {
        Arc::clone(&self.value)
    }

    /// Wakes up after every change. It carries no value, see [`Self::shared_value`] for that.
    pub(super) fn subscribe(&self) -> watch::Receiver<()> {
        self.change_tx.subscribe()
    }

    /// Checks a value from the handle, stores it and tells everyone interested.
    ///
    /// The value goes through its ROS 2 form and back, like one from another node would. A value
    /// that does not survive that is refused here, instead of causing a problem when it is read.
    pub(super) fn set(self: &Arc<Self>, value: T) -> Result<(), ParameterValueError> {
        let value = self.accept(value.into())?;

        let notify = Arc::clone(self).store(Some(value));
        notify();

        Ok(())
    }

    /// Leaves an optional parameter without a value. There is nothing to check, so this cannot
    /// fail.
    pub(super) fn unset(self: &Arc<Self>) {
        let notify = Arc::clone(self).store(None);
        notify();
    }

    /// Registers the user's callback for changes and drops the one before it.
    pub(super) fn set_on_change(&self, callback: OnChangeCallback<T>) {
        // Keep the old callback until the lock is released. Dropping it can run user code, because
        // it may own anything.
        let _replaced = self.on_change.lock().unwrap().replace(callback);
    }

    /// Runs every check that depends only on the value.
    ///
    /// The converted value is the one that is kept, so reading the parameter cannot fail.
    fn accept(&self, stored: ParameterValue) -> Result<CheckedValue<T>, ParameterValueError> {
        let typed = convert::<T>(stored.clone())?;

        if !self.options.ranges.in_range(&stored) {
            return Err(ParameterValueError::OutOfRange);
        }

        if let Some(validate) = &self.validate {
            validate(&typed).map_err(ParameterValueError::ValidationFailed)?;
        }

        Ok(CheckedValue {
            typed: Arc::new(typed),
            stored,
        })
    }

    /// Stores a value that has passed every check, or `None` to unset the parameter. Returns a
    /// closure that tells everyone interested, which the caller has to run.
    ///
    /// These are two steps because telling others runs user code, so no lock may be held then. A
    /// handle holds none and runs the closure right away. A write by name may have the parameter
    /// map locked, and runs it after unlocking. When several parameters are written at once, all
    /// of them are stored before the first callback runs.
    ///
    /// The steps follow the rules of [`Commit`] and [`Notify`]. The closure is not boxed, since a
    /// handle does not need that.
    fn store(self: Arc<Self>, value: Option<CheckedValue<T>>) -> impl FnOnce() + Send {
        let typed = value.as_ref().map(|value| Arc::clone(&value.typed));

        let (replaced, callback) = {
            // Locked during the write, so that a callback is told about exactly the values that
            // are stored after it was registered.
            let on_change = self.on_change.lock().unwrap();
            let replaced = std::mem::replace(&mut *self.value.write().unwrap(), value);

            (replaced, on_change.clone())
        };

        move || {
            // Dropping a `T` can run user code as well. Naming the old value here moves it into this
            // closure, otherwise it would be dropped while the caller may still hold a lock.
            drop(replaced);

            let _ = self.change_tx.send(());

            if let Some(callback) = callback {
                callback(typed.as_deref());
            }
        }
    }
}

/// Converts a value to the type of the parameter it is meant for.
///
/// ROS 2 has only nine parameter types, and a value from a parameter file or from another node
/// arrives as one of them. That does not identify a Rust type. An integer may not fit a [`u16`]
/// and a string may not name an enum variant, so the type's own conversion decides.
///
/// This is not a method of the cell, because a declaration converts the override and the prior
/// value before there is one.
pub(super) fn convert<T: ParameterVariant>(
    value: ParameterValue,
) -> Result<T, ParameterValueError> {
    let kind = T::kind();
    if kind != ParameterKind::Dynamic && kind != value.kind() {
        return Err(ParameterValueError::TypeMismatch);
    }

    T::try_from(value).map_err(|err| ParameterValueError::Invalid(err.to_string()))
}

/// The current value of a parameter, or `None` for an optional one that is unset. It is shared
/// between the parameter and its subscriptions.
pub(super) type SharedValue<T> = Arc<RwLock<Option<CheckedValue<T>>>>;

/// Returns a copy of a shared value, or `None` if the parameter is unset.
///
/// This is not a method of the cell, because subscriptions use it too and they only hold the
/// value.
pub(super) fn read<T: Clone>(value: &SharedValue<T>) -> Option<T> {
    // Only the `Arc` is cloned while the value is locked, because cloning a `T` is user code
    let typed = value
        .read()
        .unwrap()
        .as_ref()
        .map(|value| Arc::clone(&value.typed));

    typed.map(|typed| T::clone(&typed))
}

/// A value that passed every check, in both of its forms.
pub(super) struct CheckedValue<T> {
    /// What user code reads. It was converted from `stored`, so the two always agree.
    typed: Arc<T>,

    /// What the parameter services report to other nodes.
    stored: ParameterValue,
}
