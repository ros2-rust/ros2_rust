//! Functionality for working with messages whose type is not statically known.
//!
//! This is useful for writing generic tools such as introspection tools, bridges to
//! other communication systems, or nodes that manipulate messages à la `topic_tools`.
//!
//! The central type of this module is [`DynamicMessage`].

use std::{
    collections::HashMap,
    fmt::{self, Display},
    ops::Deref,
    path::PathBuf,
    str::FromStr,
    sync::{Arc, Mutex, OnceLock},
};

use rosidl_runtime_rs::RmwMessage;

use crate::rcl_bindings::{
    rosidl_typesupport_introspection_c__MessageMembers_s as rosidl_message_members_t, *,
};

mod dynamic_publisher;
mod dynamic_subscription;
mod error;
mod field_access;
mod message_structure;
pub use dynamic_publisher::*;
pub use dynamic_subscription::*;
pub use error::*;
pub use field_access::*;
pub use message_structure::*;

/// A struct to cache loaded shared libraries for dynamic messages, indexing them by name.
#[derive(Default)]
pub struct DynamicMessageLibraryCache(HashMap<String, Arc<libloading::Library>>);

impl DynamicMessageLibraryCache {
    /// Get a reference to the library for the specific `package_name`. Attempt to load and store
    /// it in the cache if it is not currently loaded.
    pub fn get_or_load(
        &mut self,
        package_name: &str,
    ) -> Result<Arc<libloading::Library>, DynamicMessageError> {
        use std::collections::hash_map::Entry;
        let lib = match self.0.entry(package_name.into()) {
            Entry::Occupied(entry) => entry.get().clone(),
            Entry::Vacant(entry) => entry
                .insert(get_type_support_library(
                    package_name,
                    INTROSPECTION_TYPE_SUPPORT_IDENTIFIER,
                )?)
                .clone(),
        };
        Ok(lib)
    }

    /// Remove a package_name from the cache. Return `true` if it was removed, `false` otherwise
    ///
    /// This function can be used to reduce memory footprint if the message library is not used
    /// anymore.
    /// Note that since shared libraries are wrapped by an `Arc` this does _not_ unload the library
    /// until all other structures that reference it ([`DynamicMessage`] or
    /// [`DynamicMessageMetadata`]) are also dropped.
    pub fn unload(&mut self, package_name: &str) -> bool {
        self.0.remove(package_name).is_some()
    }
}

/// A global cache for loaded message packages.
///
/// Since creating a new dynamic message requires loading a shared library from the file system, by
/// caching loaded libraries we can reduce the overhead for preloaded libraries to
/// just a [`Arc::clone`].
pub fn get_dynamic_message_package_cache() -> &'static Mutex<DynamicMessageLibraryCache> {
    static DYNAMIC_MESSAGE_PACKAGE_CACHE: OnceLock<Mutex<DynamicMessageLibraryCache>> =
        OnceLock::new();
    DYNAMIC_MESSAGE_PACKAGE_CACHE.get_or_init(Default::default)
}

/// A parsed/validated message type name of the form `<package_name>/msg/<type_name>`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MessageTypeName {
    /// The package name, which acts as a namespace.
    pub package_name: String,
    /// The name of the message type in the package.
    pub type_name: String,
}

/// A runtime representation of the message "class".
///
/// This is not an instance of a message itself, but it
/// can be used as a factory to create message instances.
#[derive(Clone)]
pub struct DynamicMessageMetadata {
    message_type: MessageTypeName,
    // The library needs to be kept loaded in order to keep the type_support_ptr valid.
    // This is the introspection type support library, not the regular one.
    #[allow(dead_code)]
    introspection_type_support_library: Arc<libloading::Library>,
    type_support_ptr: *const rosidl_message_type_support_t,
    structure: MessageStructure,
    fini_function: unsafe extern "C" fn(*mut std::os::raw::c_void),
}

/// A message whose type is not known at compile-time.
///
/// This type allows inspecting the structure of the message as well as the
/// values contained in it.
/// It also allows _modifying_ the values, but not the structure, because
/// even a dynamic message must always correspond to a specific message type.
// There is no clone function yet, we need to add that in rosidl.
pub struct DynamicMessage {
    metadata: DynamicMessageMetadata,
    // This is aligned to the maximum possible alignment of a message (8)
    // by the use of a special allocation function.
    storage: Box<[u8]>,
    // This type allows moving the message contents out into another message,
    // in which case the drop impl is not responsible for calling fini anymore
    needs_fini: bool,
}

/// This is an analogue of rclcpp::get_typesupport_library.
fn get_type_support_library(
    package_name: &str,
    type_support_identifier: &str,
) -> Result<Arc<libloading::Library>, DynamicMessageError> {
    use DynamicMessageError::RequiredPrefixNotSourced;
    // Creating this is pretty cheap, it just parses an env var
    let ament = ament_rs::Ament::new().map_err(|_| RequiredPrefixNotSourced {
        package: package_name.to_owned(),
    })?;
    let prefix = PathBuf::from(ament.find_package(package_name).ok_or(
        RequiredPrefixNotSourced {
            package: package_name.to_owned(),
        },
    )?);
    #[cfg(target_os = "windows")]
    let library_path = prefix.join("bin").join(format!(
        "{}__{}.dll",
        &package_name, type_support_identifier
    ));
    #[cfg(target_os = "macos")]
    let library_path = prefix.join("lib").join(format!(
        "lib{}__{}.dylib",
        &package_name, type_support_identifier
    ));
    #[cfg(all(not(target_os = "windows"), not(target_os = "macos")))]
    let library_path = prefix.join("lib").join(format!(
        "lib{}__{}.so",
        package_name, type_support_identifier
    ));
    Ok({
        // SAFETY: This function is unsafe because it may execute initialization/termination routines
        // contained in the library. A type support library should not cause problems there.
        let lib = unsafe { libloading::Library::new(library_path) };
        let lib = lib.map_err(DynamicMessageError::LibraryLoadingError)?;
        Arc::new(lib)
    })
}

/// This is an analogue of rclcpp::get_typesupport_handle.
///
/// It is unsafe because it would be theoretically possible to pass in a library that has
/// the expected symbol defined, but with an unexpected type.
unsafe fn get_type_support_handle(
    type_support_library: &libloading::Library,
    type_support_identifier: &str,
    message_type: &MessageTypeName,
) -> Result<*const rosidl_message_type_support_t, DynamicMessageError> {
    let symbol_name = format!(
        "{}__get_message_type_support_handle__{}__msg__{}",
        type_support_identifier, message_type.package_name, message_type.type_name
    );

    // SAFETY: We know that the symbol has this type, from the safety requirement of this function.
    let getter: libloading::Symbol<unsafe extern "C" fn() -> *const rosidl_message_type_support_t> = /* unsafe */ {
        type_support_library
            .get(symbol_name.as_bytes())
            .map_err(|_| DynamicMessageError::InvalidMessageType)?
    };

    // SAFETY: The caller is responsible for keeping the library loaded while
    // using this pointer.
    let type_support_ptr = /* unsafe */ { getter() };
    Ok(type_support_ptr)
}

const INTROSPECTION_TYPE_SUPPORT_IDENTIFIER: &str = "rosidl_typesupport_introspection_c";

// ========================= impl for MessageTypeName =========================

impl FromStr for MessageTypeName {
    type Err = DynamicMessageError;

    fn from_str(full_message_type: &str) -> Result<Self, Self::Err> {
        let mut parts = full_message_type.split('/');
        use DynamicMessageError::InvalidMessageTypeSyntax;
        let package_name = parts
            .next()
            .ok_or(InvalidMessageTypeSyntax {
                input: full_message_type.to_owned(),
            })?
            .to_owned();
        if Some("msg") != parts.next() {
            return Err(InvalidMessageTypeSyntax {
                input: full_message_type.to_owned(),
            });
        };
        let type_name = parts
            .next()
            .ok_or(InvalidMessageTypeSyntax {
                input: full_message_type.to_owned(),
            })?
            .to_owned();
        if parts.next().is_some() {
            return Err(InvalidMessageTypeSyntax {
                input: full_message_type.to_owned(),
            });
        }
        Ok(Self {
            package_name,
            type_name,
        })
    }
}

impl TryFrom<&str> for MessageTypeName {
    type Error = DynamicMessageError;

    fn try_from(full_message_type: &str) -> Result<Self, Self::Error> {
        full_message_type.parse()
    }
}

impl Display for MessageTypeName {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "{}/msg/{}", self.package_name, self.type_name)
    }
}

// ========================= impl for DynamicMessageMetadata =========================

impl Deref for DynamicMessageMetadata {
    type Target = MessageStructure;
    fn deref(&self) -> &Self::Target {
        &self.structure
    }
}

// SAFETY: The functions accessing this type, including drop(), shouldn't care about the thread
// they are running in. Therefore, this type can be safely sent to another thread.
unsafe impl Send for DynamicMessageMetadata {}

// SAFETY: The type_support_ptr member is the one that makes this type not implement Sync
// automatically, but it is not used for interior mutability.
unsafe impl Sync for DynamicMessageMetadata {}

impl DynamicMessageMetadata {
    /// Loads the metadata for the given message type.
    ///
    /// See [`DynamicMessage::new()`] for the expected format of the `full_message_type`.
    pub fn new(message_type: MessageTypeName) -> Result<Self, DynamicMessageError> {
        // SAFETY: The symbol type of the type support getter function can be trusted
        // assuming the install dir hasn't been tampered with.
        // The pointer returned by this function is kept valid by keeping the library loaded.
        let library = get_dynamic_message_package_cache()
            .lock()
            .unwrap()
            .get_or_load(&message_type.package_name)?;
        let type_support_ptr = unsafe {
            get_type_support_handle(
                &library,
                INTROSPECTION_TYPE_SUPPORT_IDENTIFIER,
                &message_type,
            )?
        };
        // SAFETY: The pointer returned by get_type_support_handle() is always valid.
        let type_support = unsafe { &*type_support_ptr };
        debug_assert!(!type_support.data.is_null());
        let message_members: &rosidl_message_members_t =
            // SAFETY: The data pointer is supposed to be always valid.
            unsafe { &*(type_support.data as *const rosidl_message_members_t) };
        // SAFETY: The message members coming from a type support library will always be valid.
        let structure = unsafe { MessageStructure::from_rosidl_message_members(message_members) };
        // The fini function will always exist.
        let fini_function = message_members.fini_function.unwrap();
        let metadata = DynamicMessageMetadata {
            message_type,
            introspection_type_support_library: library,
            type_support_ptr,
            structure,
            fini_function,
        };
        Ok(metadata)
    }

    /// Instantiates a new message.
    pub fn create(&self) -> Result<DynamicMessage, DynamicMessageError> {
        // Get an aligned boxed slice. This is inspired by the maligned crate.
        use std::alloc::Layout;
        // As mentioned in the struct definition, the maximum alignment required is 8.
        let layout = Layout::from_size_align(self.structure.size, 8).unwrap();
        let mut storage = unsafe {
            assert_ne!(self.structure.size, 0);
            // SAFETY: The layout has non-zero size.
            let ptr = std::alloc::alloc_zeroed(layout);
            // SAFETY: This is valid, memory in ptr has appropriate size and is initialized
            let slice = std::slice::from_raw_parts_mut(ptr, self.structure.size);
            // The mutable reference decays into a (fat) *mut [u8]
            Box::from_raw(slice)
        };
        // SAFETY: The pointer returned by get_type_support_handle() is always valid.
        let type_support = unsafe { &*self.type_support_ptr };
        let message_members: &rosidl_message_members_t =
            // SAFETY: The data pointer is supposed to be always valid.
            unsafe { &*(type_support.data as *const rosidl_message_members_t) };
        // SAFETY: The init function is passed zeroed memory of the correct alignment.
        unsafe {
            (message_members.init_function.unwrap())(
                storage.as_mut_ptr() as _,
                rosidl_runtime_c__message_initialization::ROSIDL_RUNTIME_C_MSG_INIT_ALL,
            );
        };
        let dyn_msg = DynamicMessage {
            metadata: self.clone(),
            storage,
            needs_fini: true,
        };
        Ok(dyn_msg)
    }

    /// Returns a description of the message structure.
    pub fn structure(&self) -> &MessageStructure {
        &self.structure
    }
}

// ========================= impl for DynamicMessage =========================

impl Deref for DynamicMessage {
    type Target = MessageStructure;
    fn deref(&self) -> &Self::Target {
        &self.metadata.structure
    }
}

impl Drop for DynamicMessage {
    fn drop(&mut self) {
        if self.needs_fini {
            // SAFETY: The fini_function expects to be passed a pointer to the message
            unsafe { (self.metadata.fini_function)(self.storage.as_mut_ptr() as _) }
        }
    }
}

impl PartialEq for DynamicMessage {
    fn eq(&self, other: &Self) -> bool {
        self.metadata.type_support_ptr == other.metadata.type_support_ptr
            && self.storage == other.storage
    }
}

impl Eq for DynamicMessage {}

impl DynamicMessage {
    /// Dynamically loads a type support library for the specified type and creates a message instance.
    ///
    /// The full message type is of the form `<package>/msg/<type_name>`, e.g.
    /// `std_msgs/msg/String`.
    ///
    /// The message instance will contain the default values of the message type.
    ///
    /// This method might not be the most efficient because of the library loading. If you need to
    /// instantiate multiple messages of the same type consider using
    /// [`crate::dynamic_message::DynamicMessageMetadata::create`]
    pub fn new(message_type: MessageTypeName) -> Result<Self, DynamicMessageError> {
        DynamicMessageMetadata::new(message_type)?.create()
    }

    /// See [`DynamicMessageView::get()`][1].
    ///
    /// [1]: crate::dynamic_message::DynamicMessageView::get
    pub fn get(&self, field_name: &str) -> Option<Value<'_>> {
        let field_info = self.metadata.structure.get_field_info(field_name)?;
        // For the unwrap_or, see DynamicMessageViewMut::get_mut
        let size = field_info.size().unwrap_or(1);
        let bytes = &self.storage[field_info.offset..field_info.offset + size];
        // SAFETY: The bytes contain a valid field of the type recorded in field_info.
        unsafe { Value::new(bytes, field_info) }
    }

    /// See [`DynamicMessageViewMut::get_mut()`][1].
    ///
    /// [1]: crate::dynamic_message::DynamicMessageViewMut::get_mut
    pub fn get_mut(&mut self, field_name: &str) -> Option<ValueMut<'_>> {
        let field_info = self.metadata.structure.get_field_info(field_name)?;
        // For the unwrap_or, see DynamicMessageViewMut::get_mut
        let size = field_info.size().unwrap_or(1);
        let bytes = &mut self.storage[field_info.offset..field_info.offset + size];
        // SAFETY: The bytes contain a valid field of the type recorded in field_info.
        Some(unsafe { ValueMut::new(bytes, field_info) })
    }

    /// Returns a description of the message structure.
    pub fn structure(&self) -> &MessageStructure {
        &self.metadata.structure
    }

    /// Iterate over all fields in declaration order.
    pub fn iter(&self) -> impl Iterator<Item = (&str, Value<'_>)> + '_ {
        self.metadata.structure.fields.iter().map(|field_info| {
            let value = self.get(&field_info.name).unwrap();
            (field_info.name.as_str(), value)
        })
    }

    /// Iterate over all fields in declaration order (mutable version).
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (&str, ValueMut<'_>)> + '_ {
        self.view_mut().iter_mut()
    }

    /// Returns a view object of this message.
    ///
    /// The purpose for this conversion is to allow uniform handling of this top-level message
    /// and nested messages contained in it through a [`DynamicMessageView`].
    pub fn view(&self) -> DynamicMessageView<'_> {
        DynamicMessageView {
            structure: &self.metadata.structure,
            storage: &self.storage,
        }
    }

    /// Returns a mutable view object of this message.
    ///
    /// The purpose for this conversion is to allow uniform handling of this top-level message
    /// and nested messages contained in it through a [`DynamicMessageViewMut`].
    pub fn view_mut(&mut self) -> DynamicMessageViewMut<'_> {
        DynamicMessageViewMut {
            structure: &self.metadata.structure,
            storage: &mut self.storage,
        }
    }

    /// Converts a statically typed RMW-native message into a `DynamicMessage`.
    pub fn convert_from_rmw_message<T>(mut msg: T) -> Result<Self, DynamicMessageError>
    where
        T: RmwMessage,
    {
        let message_type = MessageTypeName::try_from(<T as RmwMessage>::TYPE_NAME)?;
        let mut dyn_msg = Self::new(message_type)?;
        let align = std::mem::align_of::<T>();
        assert_eq!(dyn_msg.storage.as_ptr().align_offset(align), 0);
        {
            // SAFETY: This transmutes the slice of bytes into a &mut T. This is fine, since
            // under the hood it *is* a T.
            // However, the resulting value is not seen as borrowing from dyn_msg by the borrow checker,
            // so we are careful to not create a second mutable reference before dropping this one,
            // since that would be UB.
            let dyn_msg_transmuted = unsafe { &mut *(dyn_msg.storage.as_mut_ptr() as *mut T) };
            // We cannot simply overwrite one message with the other, or we will get a memory leak/double-free.
            // Swapping is the solution.
            std::mem::swap(&mut msg, dyn_msg_transmuted);
        }
        Ok(dyn_msg)
    }

    /// Converts a `DynamicMessage` into a statically typed RMW-native message.
    ///
    /// If the RMW-native message type does not match the underlying message type of this `DynamicMessage`,
    /// it is not converted but instead returned unchanged.
    // Returning `Self` lets callers recover the original dynamic message without allocation.
    #[allow(clippy::result_large_err)]
    pub fn convert_into_rmw_message<T>(mut self) -> Result<T, Self>
    where
        T: RmwMessage,
    {
        if <T as RmwMessage>::TYPE_NAME == self.metadata.message_type.to_string() {
            // SAFETY: Even though a zero-initialized message might not match RMW expectations for
            // what a message should look like, it is safe to temporarily have a zero-initialized
            // value, i.e. it is not undefined behavior to do this since it's a C struct, and an
            // all-zeroes bit pattern is always a valid instance of any C struct.
            let mut dest = unsafe { std::mem::zeroed::<T>() };
            let dest_ptr = &mut dest as *mut T as *mut u8;
            // This reinterprets the struct as a slice of bytes.
            // The bytes copied into the dest slice are a valid value of T, as ensured by comparison
            // of the type support pointers.
            let dest_slice =
                unsafe { std::slice::from_raw_parts_mut(dest_ptr, std::mem::size_of::<T>()) };
            // This creates a shallow copy, with ownership of the "deep" (or inner) parts moving
            // into the destination.
            dest_slice.copy_from_slice(&self.storage);
            // Don't run the fini function on the src data anymore, because the inner parts would be
            // double-freed by dst and src.
            self.needs_fini = false;
            Ok(dest)
        } else {
            Err(self)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traits() {
        use crate::test_helpers::*;

        assert_send::<DynamicMessageMetadata>();
        assert_sync::<DynamicMessageMetadata>();
        assert_send::<DynamicMessage>();
        assert_sync::<DynamicMessage>();
    }

    #[test]
    fn invalid_message_type_name() {
        assert!(matches!(
            MessageTypeName::try_from("x"),
            Err(DynamicMessageError::InvalidMessageTypeSyntax { .. })
        ));
        assert!(matches!(
            MessageTypeName::try_from("x/y"),
            Err(DynamicMessageError::InvalidMessageTypeSyntax { .. })
        ));
        assert!(matches!(
            MessageTypeName::try_from("x//y"),
            Err(DynamicMessageError::InvalidMessageTypeSyntax { .. })
        ));
        assert!(matches!(
            MessageTypeName::try_from("x/msg/y/z"),
            Err(DynamicMessageError::InvalidMessageTypeSyntax { .. })
        ));
        // This is valid, but not found in the prefix
        let message_type = MessageTypeName::try_from("x/msg/y").unwrap();
        assert!(matches!(
            DynamicMessage::new(message_type),
            Err(DynamicMessageError::RequiredPrefixNotSourced { .. })
        ));
    }

    #[test]
    fn message_getters_setters() {
        let message_type = MessageTypeName {
            package_name: "test_msgs".to_owned(),
            type_name: "BasicTypes".to_owned(),
        };
        let mut message = DynamicMessage::new(message_type).unwrap();

        {
            // Access non existing values
            assert!(message.get("invalid_value").is_none());
        }

        {
            // Get then set a sample value
            let value = message.get_mut("int32_value").unwrap();
            let ValueMut::Simple(value) = value else {
                panic!("Unexpected value type, expected Simple value");
            };
            let SimpleValueMut::Int32(value) = value else {
                panic!("Unexpected value type, expected Int32");
            };
            assert_eq!(*value, 0);
            *value = 42;
        }

        {
            // Read previously set value
            let value = message.get("int32_value").unwrap();
            let Value::Simple(value) = value else {
                panic!("Unexpected value type, expected Simple value");
            };
            let SimpleValue::Int32(value) = value else {
                panic!("Unexpected value type, expected Int32");
            };
            assert_eq!(*value, 42);
        }
    }

    #[test]
    fn message_package_cache() {
        let package_name = "test_msgs";

        // Create a weak reference to avoid increasing reference count
        let mut cache = DynamicMessageLibraryCache::default();
        let lib = Arc::downgrade(&cache.get_or_load(package_name).unwrap());
        {
            // Mock a user of the library (i.e. message)
            let _mock = lib.upgrade().unwrap();
            assert!(cache.unload(package_name));
            assert!(!cache.unload("non_existing_package"));
            // The library should _still_ be loaded since the message holds a reference
            assert!(lib.upgrade().is_some());
        }
        // Now the library should be unloaded and the reference should not be upgradeable
        assert!(lib.upgrade().is_none());
    }

    fn make_message(package_name: &str, type_name: &str) -> DynamicMessage {
        DynamicMessage::new(MessageTypeName {
            package_name: package_name.to_owned(),
            type_name: type_name.to_owned(),
        })
        .unwrap()
    }

    #[test]
    fn unbounded_sequences_of_primitives_and_strings_are_readable() {
        // From Lyrical on, primitive and string sequences are wider than message sequences.
        let message = make_message("test_msgs", "UnboundedSequences");

        let value = message.get("int32_values_default").unwrap();
        let Value::Sequence(SequenceValue::Int32Sequence(seq)) = value else {
            panic!("Expected Int32Sequence");
        };
        assert_eq!(seq.as_slice(), &[0, i32::MAX, i32::MIN]);

        let value = message.get("string_values_default").unwrap();
        let Value::Sequence(SequenceValue::StringSequence(seq)) = value else {
            panic!("Expected StringSequence");
        };
        let strings: Vec<_> = seq.iter().map(|s| s.to_string()).collect();
        assert_eq!(strings, ["", "max value", "min value"]);
    }

    #[test]
    fn unbounded_sequence_of_messages_resize_and_edit() {
        // For message sequences, DynamicSequenceMut exposes reset() to add elements.
        let mut message = make_message("test_msgs", "UnboundedSequences");

        // Sequence starts empty
        {
            let value = message.get("basic_types_values").unwrap();
            let Value::Sequence(SequenceValue::MessageSequence(seq)) = value else {
                panic!("Expected MessageSequence");
            };
            assert_eq!(seq.len(), 0);
        }

        // Resize to 2 elements (initialized to defaults) and edit int32_value in element [0]
        {
            let value = message.get_mut("basic_types_values").unwrap();
            let ValueMut::Sequence(SequenceValueMut::MessageSequence(mut seq)) = value else {
                panic!("Expected MessageSequence");
            };
            seq.reset(2);
            let elem = &mut seq.as_mut_slice()[0];
            let field = elem.get_mut("int32_value").unwrap();
            let ValueMut::Simple(SimpleValueMut::Int32(v)) = field else {
                panic!("Expected Int32");
            };
            *v = 77;
        }

        // Read back: element [0] was edited, element [1] is still the default (zero)
        {
            let value = message.get("basic_types_values").unwrap();
            let Value::Sequence(SequenceValue::MessageSequence(seq)) = value else {
                panic!("Expected MessageSequence");
            };
            assert_eq!(seq.len(), 2);
            let Value::Simple(SimpleValue::Int32(v0)) = seq[0].get("int32_value").unwrap() else {
                panic!("Expected Int32");
            };
            assert_eq!(*v0, 77);
            let Value::Simple(SimpleValue::Int32(v1)) = seq[1].get("int32_value").unwrap() else {
                panic!("Expected Int32");
            };
            assert_eq!(*v1, 0);
        }

        // Reset to 0 (clear) and verify empty
        {
            let value = message.get_mut("basic_types_values").unwrap();
            let ValueMut::Sequence(SequenceValueMut::MessageSequence(mut seq)) = value else {
                panic!("Expected MessageSequence");
            };
            seq.clear();
        }
        {
            let value = message.get("basic_types_values").unwrap();
            let Value::Sequence(SequenceValue::MessageSequence(seq)) = value else {
                panic!("Expected MessageSequence");
            };
            assert_eq!(seq.len(), 0);
        }
    }

    #[test]
    fn bounded_sequence_of_primitives_resize_and_edit() {
        // DynamicBoundedSequenceMut wraps the resize function for all types,
        // including primitives, so try_reset() is available here.
        let mut message = make_message("test_msgs", "BoundedSequences");

        // Check initial state: sequence is empty, upper bound is 3
        {
            let value = message.get("int32_values").unwrap();
            let Value::BoundedSequence(BoundedSequenceValue::Int32BoundedSequence(seq)) = value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            assert_eq!(seq.upper_bound(), 3);
            assert_eq!(seq.len(), 0);
        }

        // Resize to 2 elements and edit them
        {
            let value = message.get_mut("int32_values").unwrap();
            let ValueMut::BoundedSequence(BoundedSequenceValueMut::Int32BoundedSequence(mut seq)) =
                value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            match seq.try_reset(2) {
                Ok(()) => (),
                Err(err) => panic!("Failed to resize bounded sequence: {err}"),
            }
            seq.as_mut_slice()[0] = 100;
            seq.as_mut_slice()[1] = 200;
        }

        // Read back
        {
            let value = message.get("int32_values").unwrap();
            let Value::BoundedSequence(BoundedSequenceValue::Int32BoundedSequence(seq)) = value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            assert_eq!(&*seq, &[100, 200]);
        }

        // Trying to exceed the bound must fail and leave the sequence unchanged
        {
            let value = message.get_mut("int32_values").unwrap();
            let ValueMut::BoundedSequence(BoundedSequenceValueMut::Int32BoundedSequence(mut seq)) =
                value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            assert!(seq.try_reset(4).is_err());
            // still has 2 elements from before
            assert_eq!(seq.len(), 2);
        }

        // Clear and verify empty
        {
            let value = message.get_mut("int32_values").unwrap();
            let ValueMut::BoundedSequence(BoundedSequenceValueMut::Int32BoundedSequence(mut seq)) =
                value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            seq.clear();
        }
        {
            let value = message.get("int32_values").unwrap();
            let Value::BoundedSequence(BoundedSequenceValue::Int32BoundedSequence(seq)) = value
            else {
                panic!("Expected Int32BoundedSequence");
            };
            assert_eq!(seq.len(), 0);
        }
    }

    #[test]
    fn bounded_sequence_of_messages_resize_and_edit() {
        let mut message = make_message("test_msgs", "BoundedSequences");

        // Resize to 2 and edit uint8_value in element [1]
        {
            let value = message.get_mut("basic_types_values").unwrap();
            let ValueMut::BoundedSequence(BoundedSequenceValueMut::MessageBoundedSequence(mut seq)) =
                value
            else {
                panic!("Expected MessageBoundedSequence");
            };
            assert_eq!(seq.upper_bound(), 3);
            seq.try_reset(2).unwrap();
            let field = seq.as_mut_slice()[1].get_mut("uint8_value").unwrap();
            let ValueMut::Simple(SimpleValueMut::Uint8(v)) = field else {
                panic!("Expected Uint8");
            };
            *v = 42;
        }

        // Read back: element [0] is default (0), element [1] was set to 42
        {
            let value = message.get("basic_types_values").unwrap();
            let Value::BoundedSequence(BoundedSequenceValue::MessageBoundedSequence(seq)) = value
            else {
                panic!("Expected MessageBoundedSequence");
            };
            assert_eq!(seq.len(), 2);
            let Value::Simple(SimpleValue::Uint8(v0)) = seq[0].get("uint8_value").unwrap() else {
                panic!("Expected Uint8");
            };
            assert_eq!(*v0, 0);
            let Value::Simple(SimpleValue::Uint8(v1)) = seq[1].get("uint8_value").unwrap() else {
                panic!("Expected Uint8");
            };
            assert_eq!(*v1, 42);
        }

        // Exceeding the bound must fail
        {
            let value = message.get_mut("basic_types_values").unwrap();
            let ValueMut::BoundedSequence(BoundedSequenceValueMut::MessageBoundedSequence(mut seq)) =
                value
            else {
                panic!("Expected MessageBoundedSequence");
            };
            assert!(seq.try_reset(4).is_err());
            assert_eq!(seq.len(), 2);
        }
    }

    #[test]
    fn array_of_messages_edit_element() {
        let mut message = make_message("test_msgs", "Arrays");

        // Set int32_value in element [1] of the basic_types_values array
        {
            let value = message.get_mut("basic_types_values").unwrap();
            let ValueMut::Array(ArrayValueMut::MessageArray(mut views)) = value else {
                panic!("Expected MessageArray");
            };
            assert_eq!(views.len(), 3);
            let field = views[1].get_mut("int32_value").unwrap();
            let ValueMut::Simple(SimpleValueMut::Int32(v)) = field else {
                panic!("Expected Int32");
            };
            *v = 99;
        }

        // Read back: only element [1] is changed; [0] and [2] are still default (0)
        {
            let value = message.get("basic_types_values").unwrap();
            let Value::Array(ArrayValue::MessageArray(views)) = value else {
                panic!("Expected MessageArray");
            };
            for (idx, expected) in [(0, 0i32), (1, 99), (2, 0)] {
                let Value::Simple(SimpleValue::Int32(v)) = views[idx].get("int32_value").unwrap()
                else {
                    panic!("Expected Int32 at index {idx}");
                };
                assert_eq!(*v, expected, "mismatch at index {idx}");
            }
        }
    }
}
