//! The names of the variants of an enum in ROS 2.
//!
//! Each derive macro can store which variant of an enum is used. That is a string with the name of
//! the variant, and the rules for those names are the same everywhere.

use std::collections::HashMap;

use syn::{ext::IdentExt, meta::ParseNestedMeta, DataEnum, Ident, LitStr};

use crate::{
    errors::Errors,
    options::{path_name, set, value},
};

/// The name that is stored for each variant, in the order of the enum.
///
/// `attribute` is the attribute that can have a `rename` for one variant, such as `parameter`. Two
/// variants with the same name could not be told apart, so that is an error.
pub(crate) fn variant_names(
    data: &DataEnum,
    attribute: &str,
    rename_all: Option<RenameAll>,
    errors: &mut Errors,
) -> Vec<String> {
    let mut seen: HashMap<String, &Ident> = HashMap::new();

    data.variants
        .iter()
        .map(|variant| {
            let name = variant_name(variant, attribute, rename_all, errors);

            if let Some(previous) = seen.insert(name.clone(), &variant.ident) {
                errors.push(syn::Error::new(
                    variant.ident.span(),
                    format!("the variant `{previous}` is already stored as `{name}`"),
                ));
            }

            name
        })
        .collect()
}

/// The name of one variant. A `rename` on the variant takes precedence over `rename_all`.
fn variant_name(
    variant: &syn::Variant,
    attribute: &str,
    rename_all: Option<RenameAll>,
    errors: &mut Errors,
) -> String {
    let mut rename: Option<LitStr> = None;

    for attr in variant
        .attrs
        .iter()
        .filter(|it| it.path().is_ident(attribute))
    {
        errors.handle(attr.parse_nested_meta(|meta| parse_rename(&mut rename, &meta)));
    }

    // A name such as `r#type` only has the `r#` in Rust
    let ident = variant.ident.unraw().to_string();

    match (rename, rename_all) {
        (Some(rename), _) => rename.value(),
        (None, Some(convention)) => convention.apply(&ident),
        (None, None) => ident,
    }
}

/// Reads one option of a variant. There is only `rename = "name"`.
fn parse_rename(rename: &mut Option<LitStr>, meta: &ParseNestedMeta) -> syn::Result<()> {
    let name = path_name(&meta.path);

    match name.as_str() {
        "rename" => set(rename, meta, value(meta)?),
        _ => Err(meta.error(format!(
            "`{name}` is not an option for a variant, which can only have a `rename`"
        ))),
    }
}

/// How to write the name of a variant when it is stored.
///
/// The names end up in the parameter files of users, so a change to these rules breaks those files.
#[derive(Clone, Copy)]
pub(crate) enum RenameAll {
    /// `effort_limited`
    Snake,

    /// `effort-limited`
    Kebab,

    /// `effortlimited`
    Lower,

    /// `EFFORTLIMITED`
    Upper,

    /// `EFFORT_LIMITED`
    ScreamingSnake,
}

impl RenameAll {
    /// Reads the value of `rename_all`.
    pub fn parse(value: &LitStr) -> syn::Result<Self> {
        match value.value().as_str() {
            "snake_case" => Ok(Self::Snake),
            "kebab-case" => Ok(Self::Kebab),
            "lowercase" => Ok(Self::Lower),
            "UPPERCASE" => Ok(Self::Upper),
            "SCREAMING_SNAKE_CASE" => Ok(Self::ScreamingSnake),
            other => Err(syn::Error::new(
                value.span(),
                format!(
                    "unknown naming convention `{other}`, expected one of `snake_case`, \
                     `kebab-case`, `lowercase`, `UPPERCASE`, `SCREAMING_SNAKE_CASE`"
                ),
            )),
        }
    }

    /// The string to store for a variant with this name in Rust.
    fn apply(self, name: &str) -> String {
        match self {
            Self::Snake => split_words(name).join("_"),
            Self::Kebab => split_words(name).join("-"),
            Self::Lower => name.to_lowercase(),
            Self::Upper => name.to_uppercase(),
            Self::ScreamingSnake => split_words(name).join("_").to_uppercase(),
        }
    }
}

/// Splits the name of a variant into words in lowercase.
///
/// A capital letter starts a word. Several in a row are an abbreviation, which is one word, so
/// `HTTPServer` is `http` and `server`. An underscore also separates words and is not part of them.
fn split_words(name: &str) -> Vec<String> {
    let mut words = Vec::new();

    for part in name.split('_') {
        let chars: Vec<char> = part.chars().collect();
        let mut word = String::new();

        for (index, &c) in chars.iter().enumerate() {
            let after_capital = index > 0 && chars[index - 1].is_uppercase();
            let before_lowercase = chars.get(index + 1).is_some_and(|next| next.is_lowercase());

            // Within an abbreviation, only the last capital starts a word: the `S` of `HTTPServer`
            let starts_word = c.is_uppercase() && (!after_capital || before_lowercase);

            if starts_word && !word.is_empty() {
                words.push(std::mem::take(&mut word));
            }
            word.extend(c.to_lowercase());
        }

        if !word.is_empty() {
            words.push(word);
        }
    }

    words
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_naming_conventions() {
        assert_eq!(RenameAll::Snake.apply("VelocityMode"), "velocity_mode");
        assert_eq!(RenameAll::Kebab.apply("VelocityMode"), "velocity-mode");
        assert_eq!(RenameAll::Lower.apply("VelocityMode"), "velocitymode");
        assert_eq!(RenameAll::Upper.apply("VelocityMode"), "VELOCITYMODE");
        assert_eq!(
            RenameAll::ScreamingSnake.apply("VelocityMode"),
            "VELOCITY_MODE"
        );
    }

    #[test]
    fn test_splitting_a_name_into_words() {
        assert_eq!(split_words("Velocity"), ["velocity"]);

        // A run of capitals is one word
        assert_eq!(split_words("PID"), ["pid"]);
        assert_eq!(split_words("HTTPServer"), ["http", "server"]);
        assert_eq!(split_words("UseTCPNoDelay"), ["use", "tcp", "no", "delay"]);

        // An underscore does not become a second one
        assert_eq!(split_words("Foo_Bar"), ["foo", "bar"]);
        assert_eq!(split_words("V1_0"), ["v1", "0"]);
    }
}
