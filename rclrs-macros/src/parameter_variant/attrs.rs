//! Parsing `#[parameter(...)]`.
//!
//! This only reads the attributes. Whether an option makes sense for a particular type is checked
//! afterwards, in [`choose_strategy`](super::choose_strategy).

use syn::{meta::ParseNestedMeta, Attribute, Ident, LitStr};

use crate::{
    errors::Errors,
    options::{flag, path_name, set, value},
};

/// The options of the whole type.
#[derive(Default)]
pub(crate) struct TypeAttrs {
    /// Stores the type in the same way as the single value inside it.
    pub transparent: Option<Ident>,

    /// Stores the type as a string, with `FromStr` and `Display`.
    pub from_str: Option<Ident>,

    /// How to write the names of the variants of an enum. `None` keeps the names in Rust.
    pub rename_all: Option<RenameAll>,
}

impl TypeAttrs {
    /// Reads all `#[parameter(...)]` attributes of the type.
    pub fn parse(attrs: &[Attribute], errors: &mut Errors) -> Self {
        let mut parsed = Self::default();

        for attr in attrs.iter().filter(|it| it.path().is_ident("parameter")) {
            errors.handle(attr.parse_nested_meta(|meta| parsed.parse_option(&meta)));
        }

        parsed
    }

    /// Reads one option, such as `transparent`.
    fn parse_option(&mut self, meta: &ParseNestedMeta) -> syn::Result<()> {
        let name = path_name(&meta.path);

        match name.as_str() {
            "transparent" => set(&mut self.transparent, meta, flag(meta)?),
            "from_str" => set(&mut self.from_str, meta, flag(meta)?),
            "rename_all" => set(&mut self.rename_all, meta, RenameAll::parse(&value(meta)?)?),
            _ => Err(meta.error(format!(
                "unknown `parameter` option `{name}`, expected one of `transparent`, `from_str`, \
                 `rename_all`"
            ))),
        }
    }
}

/// The options of one variant of an enum.
#[derive(Default)]
pub(crate) struct VariantAttrs {
    /// The exact string that the variant is stored as. This takes precedence over `rename_all`.
    pub rename: Option<LitStr>,
}

impl VariantAttrs {
    /// Reads all `#[parameter(...)]` attributes of a variant.
    pub fn parse(attrs: &[Attribute], errors: &mut Errors) -> Self {
        let mut parsed = Self::default();

        for attr in attrs.iter().filter(|it| it.path().is_ident("parameter")) {
            errors.handle(attr.parse_nested_meta(|meta| parsed.parse_option(&meta)));
        }

        parsed
    }

    /// Reads one option. There is only `rename = "name"`.
    fn parse_option(&mut self, meta: &ParseNestedMeta) -> syn::Result<()> {
        let name = path_name(&meta.path);

        match name.as_str() {
            "rename" => set(&mut self.rename, meta, value(meta)?),
            _ => Err(meta.error(format!(
                "unknown `parameter` option `{name}` for a variant, expected `rename`"
            ))),
        }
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
    fn parse(value: &LitStr) -> syn::Result<Self> {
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
    pub fn apply(self, name: &str) -> String {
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
