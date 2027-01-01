//! Parsing `#[parameter(...)]`.
//!
//! This only reads the attributes. Whether an option makes sense for a particular type is checked
//! afterwards, in [`choose_strategy`](super::choose_strategy).

use syn::{meta::ParseNestedMeta, Attribute, Ident};

use crate::{
    errors::Errors,
    options::{flag, path_name, set, value},
    variant_names::RenameAll,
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
