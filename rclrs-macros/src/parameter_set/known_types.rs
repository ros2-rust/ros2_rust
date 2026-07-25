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

    /// A map, which declares a nested set for each of its entries. ROS 2 has no such type.
    Map,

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

        match Self::of_value(inner) {
            Self::Map => Self::Rejected(
                "a map cannot be optional, because ROS 2 only knows the parameters of its \
                 entries. Remove the `Option`, since a map without entries is already empty"
                    .to_string(),
            ),
            shape => shape,
        }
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

        if let Some((key, value)) = map_arguments(ty) {
            return Self::of_map(key, value);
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

    /// The same for a map with these types.
    ///
    /// Only what is certainly wrong is rejected. A type that is not recognised can be an alias of
    /// `String`, or a parameter set.
    fn of_map(key: &Type, value: &Type) -> Self {
        let is_string = type_key(key).is_some_and(|key| key == "String");

        if !is_string && !matches!(Self::of(key), Self::Unrecognised) {
            return Self::Rejected(
                "the keys of a map have to be `String`, because they are the names of its entries \
                 in the parameter file"
                    .to_string(),
            );
        }

        // `Self::of` looks through an `Option`, which cannot be a value either
        if option_inner(value).is_some() || !matches!(Self::of(value), Self::Unrecognised) {
            return Self::Rejected(
                "ROS 2 has no map parameter type. A map declares a parameter set for each of its \
                 entries, so its values have to be a type with `#[derive(ParameterSet)]`"
                    .to_string(),
            );
        }

        Self::Map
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
            Self::Map => Some(
                "a map is not a single value, so it cannot have a range. Put the range on a field \
                 of the parameter set in the map",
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

/// The types of the keys and the values of a `HashMap` or a `BTreeMap`. The hasher of a `HashMap`
/// does not matter for a parameter, so it is left out.
pub(crate) fn map_arguments(ty: &Type) -> Option<(&Type, &Type)> {
    let segment = std_segment(ty)?;
    if segment.ident != "HashMap" && segment.ident != "BTreeMap" {
        return None;
    }

    let PathArguments::AngleBracketed(args) = &segment.arguments else {
        return None;
    };

    let mut types = args.args.iter().filter_map(|arg| match arg {
        GenericArgument::Type(ty) => Some(ty),
        _ => None,
    });

    Some((types.next()?, types.next()?))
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
