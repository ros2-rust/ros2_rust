//! Recognising the types of fields, for better error messages.
//!
//! A macro only sees the text of a type. Which types can be parameters is decided by the compiler,
//! through the implementations of `DeclareField` in rclrs. A type that is not recognised here is
//! passed on to it. That is how nested sets, type aliases and the user's own types work.
//!
//! The compiler would report a mistake as a missing trait implementation. For the types that people
//! are likely to try, this module can say what to use instead.

use syn::{GenericArgument, PathArguments, PathSegment, Type};

/// The parameter types that can have a range.
const NUMBERS: &[&str] = &["i8", "i16", "i32", "i64", "u8", "u16", "u32", "f32", "f64"];

/// The other parameter types that hold a single value.
const OTHER_VALUES: &[&str] = &["bool", "String", "Arc<str>", "PathBuf", "ParameterValue"];

/// The types that can be in a `Vec`.
const VEC_ITEMS: &[&str] = &[
    "bool", "i8", "i16", "i32", "i64", "u8", "u16", "u32", "f32", "f64", "String", "PathBuf",
];

/// What the macro knows about the type of a field. For an `Option<T>` this is about the `T`.
pub(crate) enum TypeShape {
    /// A number, which can have a range.
    Number,

    /// Another single value, such as a string.
    OtherValue,

    /// A list of values. ROS 2 has no ranges for those.
    Array,

    /// Not recognised. It may be a nested set, a parameter type of the user, a type alias, or
    /// something that cannot be a parameter. The compiler finds out.
    Unrecognised,

    /// A type that cannot be a parameter, with a message that says what to use instead.
    Rejected(String),
}

impl TypeShape {
    /// Works out what can be said about the type of a field.
    pub fn of(ty: &Type) -> Self {
        let Some(inner) = option_inner(ty) else {
            return Self::of_value(ty);
        };

        if option_inner(inner).is_some() {
            return Self::Rejected(
                "a nested `Option` is not a parameter type: an optional parameter either has a \
                 value or not, so there is nothing for a second `Option` to mean"
                    .to_string(),
            );
        }

        Self::of_value(inner)
    }

    /// The same for a type that is not an `Option`.
    fn of_value(ty: &Type) -> Self {
        // A parameter owns its value
        if let Type::Reference(reference) = ty {
            let suggestion = type_key(&reference.elem)
                .and_then(|key| owned_alternative(&key))
                .map(|owned| format!(". Use `{owned}`"))
                .unwrap_or_default();

            return Self::Rejected(format!(
                "a parameter field owns its value, so it cannot be a reference{suggestion}"
            ));
        }

        let Some(key) = type_key(ty) else {
            return Self::Unrecognised;
        };

        if let Some(message) = rejection(&key) {
            return Self::Rejected(message);
        }

        if NUMBERS.contains(&key.as_str()) {
            Self::Number
        } else if OTHER_VALUES.contains(&key.as_str()) {
            Self::OtherValue
        } else if key.starts_with("Vec<") || key.starts_with("Arc<[") {
            Self::Array
        } else {
            Self::Unrecognised
        }
    }

    /// Says why a field of this type cannot have a range, or `None` if it can.
    ///
    /// A type that is not recognised gets the benefit of the doubt. If it has no range, the
    /// compiler reports that.
    pub fn range_rejection(&self) -> Option<&'static str> {
        match self {
            Self::OtherValue => {
                Some("a range applies only to numeric parameters, and this field's type is not one")
            }
            Self::Array => Some(
                "a ROS 2 range constrains a single value, so it cannot be given for an array. The \
                 elements are still checked against the limits of their own type",
            ),
            Self::Number | Self::Unrecognised | Self::Rejected(_) => None,
        }
    }
}

/// The `T` of an `Option<T>`.
///
/// Only the text of the type is known, so this does not see through a type alias.
pub(crate) fn option_inner(ty: &Type) -> Option<&Type> {
    let segment = std_segment(ty)?;
    if segment.ident != "Option" {
        return None;
    }

    let PathArguments::AngleBracketed(args) = &segment.arguments else {
        return None;
    };

    match args.args.first()? {
        GenericArgument::Type(inner) => Some(inner),
        _ => None,
    }
}

/// The last part of the path of a type, if this can be a type from the standard library.
///
/// That is a path that starts at `std`, such as `std::path::PathBuf`, or a bare name such as
/// `PathBuf`. A type like `planner::Path` belongs to someone else and only happens to have the same
/// name.
fn std_segment(ty: &Type) -> Option<&PathSegment> {
    let ty = match ty {
        Type::Path(ty) => ty,
        // A type that was passed through a macro of the user
        Type::Group(group) => return std_segment(&group.elem),
        _ => return None,
    };

    let segments = &ty.path.segments;
    let root = &segments.first()?.ident;

    let is_std = root == "std" || root == "core" || root == "alloc";
    if segments.len() > 1 && !is_std {
        return None;
    }

    segments.last()
}

/// Writes a type in a form that can be compared, such as `Vec<PathBuf>`. The path in front of each
/// name is left out.
///
/// Returns `None` for a type that this module knows nothing about, such as a tuple.
fn type_key(ty: &Type) -> Option<String> {
    // The `[T]` in an `Arc<[T]>`
    if let Type::Slice(slice) = ty {
        return Some(format!("[{}]", type_key(&slice.elem)?));
    }

    let segment = std_segment(ty)?;
    let ident = &segment.ident;

    match &segment.arguments {
        PathArguments::None => Some(ident.to_string()),
        PathArguments::AngleBracketed(args) => {
            let arguments = args
                .args
                .iter()
                .map(|arg| match arg {
                    GenericArgument::Type(ty) => type_key(ty),
                    _ => None,
                })
                .collect::<Option<Vec<_>>>()?;

            Some(format!("{ident}<{}>", arguments.join(",")))
        }
        // `Fn(A) -> B`, which is never a parameter
        PathArguments::Parenthesized(_) => None,
    }
}

/// The type to use instead of one that has no known size, whether it is behind a reference or not.
fn owned_alternative(key: &str) -> Option<&'static str> {
    match key {
        "str" => Some("String"),
        "Path" => Some("PathBuf"),
        _ => None,
    }
}

/// Says why a type cannot be a parameter and what to use instead, or `None` if there is nothing
/// wrong with it as far as the macro can tell.
fn rejection(key: &str) -> Option<String> {
    if let Some(owned) = owned_alternative(key) {
        return Some(format!(
            "`{key}` is unsized and cannot be a ROS 2 parameter. Use `{owned}`"
        ));
    }

    // Only a list of values has a type in ROS 2
    let item = key.strip_prefix("Vec<").and_then(|it| it.strip_suffix('>'));
    if item.is_some_and(|item| !VEC_ITEMS.contains(&item)) {
        return Some(format!(
            "`{key}` cannot be a ROS 2 parameter. A `Vec` can hold {}. A list of parameter sets \
             has no ROS 2 representation",
            VEC_ITEMS
                .iter()
                .map(|item| format!("`{item}`"))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }

    if key.starts_with("HashMap<") || key.starts_with("BTreeMap<") {
        return Some(format!(
            "`{key}` cannot be a ROS 2 parameter: ROS 2 has no map parameter type"
        ));
    }

    match key {
        "u64" | "usize" | "i128" | "u128" => Some(format!(
            "`{key}` cannot be a ROS 2 parameter: ROS 2 stores an integer as an `i64`, which \
             cannot hold its largest values. Use `i64`, or `u32` if the value must be unsigned"
        )),
        "isize" => Some(
            "`isize` cannot be a ROS 2 parameter because its size depends on the platform. Use \
             `i64`"
                .to_string(),
        ),
        "char" => Some("`char` cannot be a ROS 2 parameter. Use `String`".to_string()),
        "Duration" => Some(
            "`Duration` is not a ROS 2 parameter type, because nothing says in which unit it is \
             stored. Choose one with `#[param(convert = ...)]`"
                .to_string(),
        ),
        _ => None,
    }
}
