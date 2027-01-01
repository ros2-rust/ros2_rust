use std::{
    ffi::CString,
    os::raw::c_char,
    string::String,
    sync::{Arc, Mutex},
    vec::Vec,
};

use crate::{rcl_bindings::*, Executor, ExecutorRuntime, LoggingLifecycle, RclrsError, ToResult};

/// This is locked whenever initializing or dropping any middleware entity
/// because we have found issues in RCL and some RMW implementations that
/// make it unsafe to simultaneously initialize and/or drop middleware
/// entities such as `rcl_context_t` and `rcl_node_t` as well middleware
/// primitives such as `rcl_publisher_t`, `rcl_subscription_t`, etc.
/// It seems these C and C++ based libraries will regularly use
/// unprotected global variables in their object initialization and cleanup.
///
/// Further discussion with the RCL team may help to improve the RCL
/// documentation to specifically call out where these risks are present. For
/// now we lock this mutex for any RCL function that carries reasonable suspicion
/// of a risk.
pub(crate) static ENTITY_LIFECYCLE_MUTEX: Mutex<()> = Mutex::new(());

impl Drop for rcl_context_t {
    fn drop(&mut self) {
        unsafe {
            // The context may be invalid when rcl_init failed, e.g. because of invalid command
            // line arguments.

            // SAFETY: No preconditions for rcl_context_is_valid.
            if rcl_context_is_valid(self) {
                let _lifecycle_lock = ENTITY_LIFECYCLE_MUTEX.lock().unwrap();
                // SAFETY: The entity lifecycle mutex is locked to protect against the risk of
                // global variables in the rmw implementation being unsafely modified during cleanup.
                rcl_shutdown(self);
                rcl_context_fini(self);
            }
        }
    }
}

// SAFETY: The functions accessing this type, including drop(), shouldn't care about the thread
// they are running in. Therefore, this type can be safely sent to another thread.
unsafe impl Send for rcl_context_t {}

/// Shared state between nodes and similar entities.
///
/// It is possible, but not usually necessary, to have several contexts in an application.
///
/// Ownership of the context is shared by the `Context` itself and all nodes created from it.
///
/// # Details
/// A context stores, among other things
/// - command line arguments (used for e.g. name remapping)
/// - middleware-specific data, e.g. the domain participant in DDS
/// - the allocator used (left as the default by `rclrs`)
///
/// The context also configures the rcl_logging_* layer to allow publication to /rosout
/// (as well as the terminal).  TODO: This behaviour should be configurable using an
/// "auto logging initialise" flag as per rclcpp and rclpy.
///
#[derive(Clone)]
pub struct Context {
    pub(crate) handle: Arc<ContextHandle>,
}

impl std::fmt::Debug for Context {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Context")
            .field("handle", &self.handle.rcl_context.lock())
            .finish()
    }
}

/// This struct manages the lifetime and access to the `rcl_context_t`. It will also
/// account for the lifetimes of any dependencies, if we need to add
/// dependencies in the future (currently there are none). It is not strictly
/// necessary to decompose `Context` and `ContextHandle` like this, but we are
/// doing it to be consistent with the lifecycle management of other rcl
/// bindings in this library.
pub(crate) struct ContextHandle {
    pub(crate) rcl_context: Mutex<rcl_context_t>,
    /// This ensures that logging does not get cleaned up until after this ContextHandle
    /// has dropped.
    #[allow(unused)]
    logging: LoggingLifecycle,
}

impl Default for Context {
    /// This will produce a [`Context`] without providing any command line
    /// arguments and using only the default [`InitOptions`]. This is always
    /// guaranteed to produce a valid [`Context`] instance.
    ///
    /// This is **not** the same as the "default context" defined for `rclcpp`
    /// which is a globally shared context instance. `rclrs` does not offer a
    /// globally shared context instance.
    fn default() -> Self {
        // SAFETY: It should always be valid to instantiate a context with no
        // arguments, no parameters, no options, etc.
        Self::new([], InitOptions::default()).expect("Failed to instantiate a default context")
    }
}

impl Context {
    /// Creates a new context.
    ///
    /// * `args` - A sequence of strings that resembles command line arguments
    ///   that users can pass into a ROS executable. See [the official tutorial][1]
    ///   to know what these arguments may look like. To simply pass in the arguments
    ///   that the user has provided from the command line, call [`Self::from_env`]
    ///   or [`Self::default_from_env`] instead.
    ///
    /// * `options` - Additional options that your application can use to override
    ///   settings that would otherwise be determined by the environment.
    ///
    /// Creating a context will fail if `args` contains invalid ROS arguments.
    ///
    /// # Example
    /// ```
    /// use rclrs::{Context, InitOptions};
    /// let context = Context::new(
    ///     std::env::args(),
    ///     InitOptions::new().with_domain_id(Some(5)),
    /// ).unwrap();
    /// assert_eq!(context.domain_id(), 5);
    /// ```
    ///
    /// [1]: https://docs.ros.org/en/rolling/How-To-Guides/Node-arguments.html
    pub fn new(
        args: impl IntoIterator<Item = String>,
        options: InitOptions,
    ) -> Result<Self, RclrsError> {
        let cstring_args: Vec<CString> = args
            .into_iter()
            .map(|arg| {
                CString::new(arg.as_str()).map_err(|err| RclrsError::StringContainsNul {
                    err,
                    s: arg.clone(),
                })
            })
            .collect::<Result<_, _>>()?;
        // Vector of pointers into cstring_args
        let c_args: Vec<*const c_char> = cstring_args.iter().map(|arg| arg.as_ptr()).collect();

        let (rcl_context, init_ret, fini_ret) = {
            // Hold `ENTITY_LIFECYCLE_MUTEX` for the entire sequence because:
            // * `rcl_init_options_init`, `rcl_init`, and `rcl_init_options_fini` are
            //   documented as not thread-safe and touch unsynchronized global state in
            //   `rmw_implementation` (lazy RMW library loading and `prefetch_symbols`)
            //   and RMW implementations.
            // * `rcl_get_zero_initialized_context` mutates a function-local `static`
            //   on ROS 2 Humble and Jazzy (fixed upstream in ros2/rcl#1188), and is
            //   also called by `rcl_context_fini` under `ENTITY_LIFECYCLE_MUTEX`.
            let _lifecycle_lock = ENTITY_LIFECYCLE_MUTEX.lock().unwrap();
            unsafe {
                // SAFETY: No preconditions for `rcutils_get_default_allocator`.
                let allocator = rcutils_get_default_allocator();
                // SAFETY: `ENTITY_LIFECYCLE_MUTEX` is held and `allocator` is valid.
                // Early `?` is safe here because `rcl_context` has not been created yet.
                let mut rcl_init_options = options.into_rcl(allocator)?;
                let mut rcl_context = rcl_get_zero_initialized_context();
                // SAFETY:
                // * This function does not store the ephemeral init_options and c_args pointers.
                // * Passing in a zero-initialized rcl_context is mandatory.
                let init_ret = rcl_init(
                    c_args.len() as i32,
                    if c_args.is_empty() {
                        std::ptr::null()
                    } else {
                        c_args.as_ptr()
                    },
                    &rcl_init_options,
                    &mut rcl_context,
                )
                .ok();
                // SAFETY: `rcl_init_options` was successfully initialized above.
                // Always finalize before checking `init_ret` so we don't leak on failure.
                let fini_ret = rcl_init_options_fini(&mut rcl_init_options).ok();
                // Return both results instead of using `?` while `_lifecycle_lock` is held:
                // if `rcl_init` succeeded and we returned early here, `rcl_context`'s `Drop`
                // impl would try to re-lock `ENTITY_LIFECYCLE_MUTEX` and self-deadlock.
                (rcl_context, init_ret, fini_ret)
            }
        };
        init_ret?;
        fini_ret?;

        // TODO: "Auto set-up logging" is forced but should be configurable as per rclcpp and rclpy
        // SAFETY: We created this context a moment ago and verified that it is valid.
        // `ENTITY_LIFECYCLE_MUTEX` must not be held here because `LoggingLifecycle::configure`
        // locks it internally.
        let logging = unsafe { LoggingLifecycle::configure(&rcl_context)? };

        Ok(Self {
            handle: Arc::new(ContextHandle {
                rcl_context: Mutex::new(rcl_context),
                logging,
            }),
        })
    }

    /// Same as [`Self::new`] but [`std::env::args`] is automatically passed in
    /// for `args`.
    pub fn from_env(options: InitOptions) -> Result<Self, RclrsError> {
        Self::new(std::env::args(), options)
    }

    /// Same as [`Self::from_env`] but the default [`InitOptions`] is passed in
    /// for `options`.
    pub fn default_from_env() -> Result<Self, RclrsError> {
        Self::new(std::env::args(), InitOptions::default())
    }

    /// Create an [`Executor`] for this context.
    pub fn create_executor<E>(&self, runtime: E) -> Executor
    where
        E: 'static + ExecutorRuntime + Send,
    {
        Executor::new(Arc::clone(&self.handle), runtime)
    }

    /// Returns the ROS domain ID that the context is using.
    ///
    /// The domain ID controls which nodes can send messages to each other, see the [ROS 2 concept article][1].
    /// It can be set through the `ROS_DOMAIN_ID` environment variable.
    ///
    /// [1]: https://docs.ros.org/en/rolling/Concepts/About-Domain-ID.html
    pub fn domain_id(&self) -> usize {
        let mut domain_id: usize = 0;
        let ret = unsafe {
            rcl_context_get_domain_id(
                &mut *self.handle.rcl_context.lock().unwrap(),
                &mut domain_id,
            )
        };

        debug_assert_eq!(ret, 0);
        domain_id
    }

    /// Checks if the context is still valid.
    ///
    /// This will return `false` when a signal has caused the context to shut down (currently
    /// unimplemented).
    pub fn ok(&self) -> bool {
        // This will currently always return true, but once we have a signal handler, the signal
        // handler could call `rcl_shutdown()`, hence making the context invalid.
        let rcl_context = &mut *self.handle.rcl_context.lock().unwrap();
        // SAFETY: No preconditions for this function.
        unsafe { rcl_context_is_valid(rcl_context) }
    }
}

/// Additional options for initializing the Context.
#[derive(Default, Clone)]
pub struct InitOptions {
    /// The domain ID that should be used by the Context. Set to None to ask for
    /// the default behavior, which is to set the domain ID according to the
    /// [ROS_DOMAIN_ID][1] environment variable.
    ///
    /// [1]: https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Domain-ID.html#the-ros-domain-id
    domain_id: Option<usize>,
}

impl InitOptions {
    /// Create a new InitOptions with all default values.
    pub fn new() -> InitOptions {
        Self::default()
    }

    /// Transform an InitOptions into a new one with a certain domain_id
    pub fn with_domain_id(mut self, domain_id: Option<usize>) -> InitOptions {
        self.domain_id = domain_id;
        self
    }

    /// Set the domain_id of an InitOptions, or reset it to the default behavior
    /// (determined by environment variables) by providing None.
    pub fn set_domain_id(&mut self, domain_id: Option<usize>) {
        self.domain_id = domain_id;
    }

    /// Get the domain_id that will be provided by these InitOptions.
    pub fn domain_id(&self) -> Option<usize> {
        self.domain_id
    }

    /// # Safety
    ///
    /// * The caller must hold [`ENTITY_LIFECYCLE_MUTEX`].
    /// * `allocator` must be a valid `rcutils_allocator_t`.
    unsafe fn into_rcl(
        self,
        allocator: rcutils_allocator_s,
    ) -> Result<rcl_init_options_t, RclrsError> {
        unsafe {
            // SAFETY: Getting a zero-initialized value is always safe.
            let mut rcl_init_options = rcl_get_zero_initialized_init_options();
            // SAFETY: Passing in a zero-initialized value is expected, and the caller
            // guarantees `ENTITY_LIFECYCLE_MUTEX` is held and `allocator` is valid.
            // In the case where this returns not ok, there's nothing to clean up.
            rcl_init_options_init(&mut rcl_init_options, allocator).ok()?;

            // We only need to set the domain_id if the user asked for something
            // other than None. When the user asks for None, that is equivalent
            // to the default value in rcl_init_options.
            if let Some(domain_id) = self.domain_id {
                rcl_init_options_set_domain_id(&mut rcl_init_options, domain_id);
            }
            Ok(rcl_init_options)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traits() {
        use crate::test_helpers::*;

        assert_send::<Context>();
        assert_sync::<Context>();
    }

    #[test]
    fn test_create_context() -> Result<(), RclrsError> {
        // If the context fails to be created, this will cause a panic
        let _ = Context::new(vec![], InitOptions::default())?;
        Ok(())
    }

    #[test]
    fn test_context_ok() -> Result<(), RclrsError> {
        // If the context fails to be created, this will cause a panic
        let created_context = Context::new(vec![], InitOptions::default()).unwrap();
        assert!(created_context.ok());

        Ok(())
    }
}

#[cfg(test)]
mod logging_lifetime_tests {
    use super::*;
    use crate::CreateBasicExecutor;
    use std::{
        fs::File,
        io::{Read, Seek},
        process::Command,
        time::{Duration, Instant},
    };

    // Logging is process-global. Reexecute only this test so other parallel
    // tests cannot keep a context alive and mask the last-reference transition.
    fn isolated(test_name: &str, deferred: bool) {
        const CHILD: &str = "RCLRS_LOGGING_LIFETIME_TEST_CHILD";
        if std::env::var(CHILD).as_deref() == Ok(test_name) {
            check_drop_order(deferred);
            return;
        }

        // Send the output to files instead of pipes. The child would block once a
        // pipe is full, because nothing reads it until the child has exited.
        let mut stdout = tempfile::tempfile().unwrap();
        let mut stderr = tempfile::tempfile().unwrap();
        let mut child = Command::new(std::env::current_exe().unwrap())
            .args(["--exact", test_name, "--nocapture"])
            .env(CHILD, test_name)
            .stdout(stdout.try_clone().unwrap())
            .stderr(stderr.try_clone().unwrap())
            .spawn()
            .expect("failed to start isolated logging test");
        let deadline = Instant::now() + Duration::from_secs(45);
        let mut timed_out = false;
        while child.try_wait().unwrap().is_none() {
            if Instant::now() >= deadline {
                timed_out = true;
                let _ = child.kill();
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        let status = child.wait().unwrap();

        let read = |file: &mut File| {
            let mut bytes = Vec::new();
            file.rewind().unwrap();
            file.read_to_end(&mut bytes).unwrap();
            String::from_utf8_lossy(&bytes).into_owned()
        };
        let stdout = read(&mut stdout);
        let stderr = read(&mut stderr);
        assert!(
            !timed_out && status.success(),
            "isolated logging test failed (timeout={timed_out}):\n{stdout}\n{stderr}"
        );
        assert!(
            stdout.contains("running 1 test") && stdout.contains("1 passed; 0 failed"),
            "the isolated process did not execute exactly one test: {stdout}"
        );
    }

    fn check_drop_order(deferred: bool) {
        let old = Context::default();
        let handle = Arc::try_unwrap(old.handle)
            .unwrap_or_else(|_| panic!("the isolated context must be uniquely owned"));
        // Detach the logging value without running its destructor yet. This models
        // a context that is still being dropped while the next one is created,
        // without depending on thread timing.
        let pending = handle.logging;
        drop(handle.rcl_context);

        let pending = if deferred {
            Some(pending)
        } else {
            drop(pending);
            None
        };
        let context = Context::default();
        drop(pending);

        let context_weak = Arc::downgrade(&context.handle);
        let executor = context.create_basic_executor();
        let node_name = format!("logging_lifetime_node_{}", std::process::id());
        let node = executor.create_node(node_name.as_str()).unwrap();
        drop(context);
        drop(executor);
        assert!(context_weak.upgrade().is_some());
        assert!(
            node.get_publisher_names_and_types_by_node(&node_name, "")
                .unwrap()
                .contains_key("/rosout"),
            "new context lost its /rosout publisher after old logging cleanup"
        );
        drop(node);
        assert!(context_weak.upgrade().is_none());

        // Once the last node has released its context, another context must
        // still be able to initialize logging and create a rosout publisher.
        let context = Context::default();
        let executor = context.create_basic_executor();
        let node_name = format!("logging_reinitialized_node_{}", std::process::id());
        let node = executor.create_node(node_name.as_str()).unwrap();
        assert!(node
            .get_publisher_names_and_types_by_node(&node_name, "")
            .unwrap()
            .contains_key("/rosout"));
    }

    #[test]
    fn test_logging_after_completed_drop() {
        isolated(
            "context::logging_lifetime_tests::test_logging_after_completed_drop",
            false,
        );
    }

    #[test]
    fn test_logging_with_pending_drop() {
        isolated(
            "context::logging_lifetime_tests::test_logging_with_pending_drop",
            true,
        );
    }
}
