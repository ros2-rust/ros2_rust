//! Reading the options in an attribute, such as `#[param(default = 1.5, read_only)]`.
//!
//! These are the parts that are the same for each derive macro.

use syn::{meta::ParseNestedMeta, parse::Parse, Ident};

/// Stores the value of an option, or fails if the option was given before.
///
/// Without this the last one would win, and the first would have no effect.
pub(crate) fn set<T>(option: &mut Option<T>, meta: &ParseNestedMeta, value: T) -> syn::Result<()> {
    if option.replace(value).is_some() {
        let name = path_name(&meta.path);
        return Err(meta.error(format!("`{name}` is given more than once")));
    }

    Ok(())
}

/// Reads the value after the `=` of an option.
pub(crate) fn value<T: Parse>(meta: &ParseNestedMeta) -> syn::Result<T> {
    meta.value()?.parse()
}

/// The name of an option that has no value.
pub(crate) fn flag(meta: &ParseNestedMeta) -> syn::Result<Ident> {
    meta.path.require_ident().cloned()
}

/// The name of an option as it was written, for looking it up and for error messages.
pub(crate) fn path_name(path: &syn::Path) -> String {
    match path.get_ident() {
        Some(ident) => ident.to_string(),
        None => quote::quote!(#path).to_string(),
    }
}
