//! Implementation of `#[derive(ParameterVariant)]`.
//!
//! `#[derive(ParameterSet)]` is for a group of parameters. This one is for the value of a single
//! parameter. ROS 2 has nine types for those, and the macro writes the code that stores a type of
//! the user as one of them. There are three ways to do that, see [`Strategy`].
//!
//! The steps are:
//!
//! 1. [`attrs`] reads the attributes.
//! 2. [`choose_strategy`] decides how the type is stored, or reports why it cannot be.
//! 3. [`codegen`] writes the code.

mod attrs;
mod codegen;

use std::collections::HashMap;

use syn::{ext::IdentExt, Data, DataEnum, DeriveInput, Fields, Ident, Member};

use crate::{errors::Errors, parameter_set::known_types::TypeShape};
use attrs::{TypeAttrs, VariantAttrs};

/// How a Rust type is stored as a ROS 2 parameter.
pub(crate) enum Strategy<'a> {
    /// An enum without data, stored as a string with the name of the variant.
    Choice(Vec<Choice<'a>>),

    /// A struct around a single value, stored in the same way as that value.
    Transparent {
        /// The type of the value inside.
        inner: &'a syn::Type,

        /// The field with the value, which is `0` for a tuple struct.
        member: Member,
    },

    /// Any type with a text form, stored as a string. `FromStr` reads it and `Display` writes it.
    FromStr,
}

/// One variant of an enum that is stored as a string.
pub(crate) struct Choice<'a> {
    /// The name of the variant in Rust.
    pub ident: &'a Ident,

    /// The string that is stored in ROS 2, and that users write in a parameter file.
    pub name: String,
}

/// Writes the code for a type with `#[derive(ParameterVariant)]`, or reports what is wrong with it.
pub(crate) fn expand(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let mut errors = Errors::default();

    let attrs = TypeAttrs::parse(&input.attrs, &mut errors);

    if !input.generics.params.is_empty() {
        errors.at(
            &input.generics,
            "`ParameterVariant` cannot be derived for a generic type: how it is stored in ROS 2 \
             has to be known when the type is defined",
        );
    }

    check_field_attributes(input, &mut errors);

    let strategy = choose_strategy(input, &attrs, &mut errors);

    // Code that is based on a mistake would only add confusing errors of its own
    errors.into_result()?;
    let strategy = strategy.expect("an error is recorded when there is no strategy");

    Ok(codegen::generate(input, &strategy))
}

/// Reports `#[parameter(...)]` on a field, where it would have no effect.
fn check_field_attributes(input: &DeriveInput, errors: &mut Errors) {
    let fields: Vec<&syn::Field> = match &input.data {
        Data::Struct(data) => data.fields.iter().collect(),
        Data::Enum(data) => data.variants.iter().flat_map(|it| &it.fields).collect(),
        Data::Union(_) => Vec::new(),
    };

    for attr in fields.iter().flat_map(|field| &field.attrs) {
        if attr.path().is_ident("parameter") {
            errors.at(
                attr,
                "`parameter` has no options for a field, only for a type or for a variant of an \
                 enum",
            );
        }
    }
}

/// Decides how the type is stored. If that is not possible, this records an error and returns
/// `None`.
fn choose_strategy<'a>(
    input: &'a DeriveInput,
    attrs: &TypeAttrs,
    errors: &mut Errors,
) -> Option<Strategy<'a>> {
    if let Data::Union(data) = &input.data {
        errors.at(
            data.union_token,
            "`ParameterVariant` cannot be derived for a union",
        );
        return None;
    }

    if let (Some(_), Some(from_str)) = (&attrs.transparent, &attrs.from_str) {
        errors.at(
            from_str,
            "`transparent` and `from_str` are two different ways to store a value, use one or the \
             other",
        );
        return None;
    }

    if let (Some(_), Some(other)) = (
        &attrs.rename_all,
        attrs.transparent.as_ref().or(attrs.from_str.as_ref()),
    ) {
        errors.at(
            other,
            format!(
                "`rename_all` is for an enum that is stored as the name of its variant, so it has \
                 no meaning together with `{other}`"
            ),
        );
    }

    // This works for any shape, so it goes before looking at the shape
    if attrs.from_str.is_some() {
        check_no_variant_options(&input.data, errors);
        return Some(Strategy::FromStr);
    }

    match (&input.data, &attrs.transparent) {
        (Data::Struct(data), Some(_)) => transparent(&data.fields, errors),
        (Data::Enum(data), None) => choice(data, attrs, errors),

        (Data::Struct(_), None) => {
            errors.at(
                &input.ident,
                "a struct does not say how it is stored as a single parameter. Add \
                 `#[parameter(transparent)]` if it wraps a single value, or \
                 `#[parameter(from_str)]` if it implements `FromStr` and `Display`. If it is a \
                 group of parameters, derive `ParameterSet` instead",
            );
            None
        }
        (_, transparent) => {
            errors.at(
                transparent,
                "`transparent` applies to a struct that wraps a single value, not to an enum",
            );
            None
        }
    }
}

/// Reports `#[parameter(...)]` on the variants of an enum that is stored with `from_str`. The names
/// come from its `Display` implementation, so a `rename` would have no effect.
fn check_no_variant_options(data: &Data, errors: &mut Errors) {
    let Data::Enum(data) = data else {
        return;
    };

    for attr in data.variants.iter().flat_map(|variant| &variant.attrs) {
        if attr.path().is_ident("parameter") {
            errors.at(
                attr,
                "the options of a variant have no meaning together with `from_str`, which stores \
                 the text from `Display`",
            );
        }
    }
}

/// The strategy for a struct with `#[parameter(transparent)]`, which has to have a single field.
fn transparent<'a>(fields: &'a Fields, errors: &mut Errors) -> Option<Strategy<'a>> {
    let mut members = fields.members().zip(fields);

    let (Some((member, field)), None) = (members.next(), members.next()) else {
        errors.at(
            fields,
            "`transparent` needs exactly one field, because the struct is stored in the same way \
             as that field",
        );
        return None;
    };

    // The compiler refuses such a type too, but with an error for each place that uses it
    if let TypeShape::Rejected(message) = TypeShape::of(&field.ty) {
        errors.at(&field.ty, message);
    }

    Some(Strategy::Transparent {
        inner: &field.ty,
        member,
    })
}

/// The strategy for an enum that is stored as the name of its variant.
fn choice<'a>(data: &'a DataEnum, attrs: &TypeAttrs, errors: &mut Errors) -> Option<Strategy<'a>> {
    if data.variants.is_empty() {
        errors.at(
            data.enum_token,
            "an enum without variants has no value that could be stored",
        );
        return None;
    }

    let mut choices = Vec::new();

    // Two variants with the same name could not be told apart when the value is read back
    let mut seen: HashMap<String, &Ident> = HashMap::new();

    for variant in &data.variants {
        if !matches!(variant.fields, Fields::Unit) {
            errors.at(
                &variant.fields,
                "a variant with data cannot be stored as a single parameter, because only its \
                 name is stored",
            );
        }

        let options = VariantAttrs::parse(&variant.attrs, errors);

        // A name such as `r#type` only has the `r#` in Rust
        let ident = variant.ident.unraw().to_string();
        let name = match (&options.rename, attrs.rename_all) {
            (Some(rename), _) => rename.value(),
            (None, Some(convention)) => convention.apply(&ident),
            (None, None) => ident,
        };

        if let Some(previous) = seen.insert(name.clone(), &variant.ident) {
            errors.push(syn::Error::new(
                variant.ident.span(),
                format!("the variant `{previous}` is already stored as `{name}`"),
            ));
        }

        choices.push(Choice {
            ident: &variant.ident,
            name,
        });
    }

    Some(Strategy::Choice(choices))
}

#[cfg(test)]
mod expand_tests;
