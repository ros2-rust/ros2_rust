//! Implementation of `#[derive(ParameterSet)]`.
//!
//! The macro turns each field of the struct into a parameter declaration. For most fields it writes
//! the same code:
//!
//! ```ignore
//! field: <FieldType as DeclareField<Mode>>::declare(node, &name, spec)?
//! ```
//!
//! It does not need to know what the field is. The compiler picks the implementation of
//! `DeclareField` for the type, and that declares a single parameter, an optional one or a whole
//! nested set. A nested set therefore needs no annotation, and a type of the user works as well as
//! one from rclrs.
//!
//! A field with `#[param(convert = ...)]` is the exception. Its type may come from another crate,
//! and then nobody can implement `DeclareField` for it. The macro calls the parameter builder
//! directly instead.
//!
//! An enum is a choice between groups of parameters. Each of its variants is handled like a struct,
//! see [`enum_set`].
//!
//! The steps are:
//!
//! 1. [`attrs`] reads the attributes.
//! 2. [`check_field`] reports mistakes. [`known_types`] helps with those that are about a type.
//! 3. [`codegen`] writes the code.

mod attrs;
mod codegen;
mod enum_set;
pub(crate) mod known_types;

use quote::format_ident;
use syn::{ext::IdentExt, Data, DeriveInput, Fields, Ident, Member};

use crate::errors::Errors;
use attrs::{FieldAttrs, SetAttrs};
use enum_set::EnumSet;
use known_types::{option_inner, TypeShape};

/// Writes the code for a type with `#[derive(ParameterSet)]`, or reports what is wrong with it.
pub(crate) fn expand(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let mut errors = Errors::default();

    let attrs = SetAttrs::parse(&input.attrs, &mut errors);

    if !input.generics.params.is_empty() {
        errors.at(
            &input.generics,
            "`ParameterSet` cannot be derived for a generic type: the parameters to declare have \
             to be known when the type is defined",
        );
    }

    // Code that is based on a mistake would only add confusing errors of its own, so this stops
    // before writing any if there was an error
    match &input.data {
        Data::Struct(data) => {
            check_struct(input, &data.fields, &attrs, &mut errors);
            let fields = Field::collect(&data.fields, &mut errors);

            errors.into_result()?;
            Ok(codegen::generate_struct(input, &attrs, &fields))
        }
        Data::Enum(data) => {
            let set = EnumSet::new(data, &input.ident, &attrs, &mut errors);

            errors.into_result()?;
            Ok(codegen::generate_enum(input, &attrs, &set))
        }
        Data::Union(data) => Err(syn::Error::new(
            data.union_token.span,
            "`ParameterSet` cannot be derived for a union",
        )),
    }
}

/// One field of a set, with everything that is needed to declare it.
pub(crate) struct Field<'a> {
    /// The name of the field in Rust.
    pub member: Member,

    /// Who can use the field, such as `pub`.
    pub visibility: &'a syn::Visibility,

    /// The type of the field, such as `f64` or `Option<f64>`.
    pub ty: &'a syn::Type,

    /// The name of the parameter in ROS 2, without a namespace.
    pub name: String,

    /// The options from `#[param(...)]`.
    pub attrs: FieldAttrs,
}

impl<'a> Field<'a> {
    /// Reads and checks all fields of a struct, or of one variant of an enum.
    ///
    /// This looks at every field before giving up, so that all mistakes are reported at once.
    fn collect(fields: &'a Fields, errors: &mut Errors) -> Vec<Self> {
        let mut collected = Vec::new();

        for (member, field) in fields.members().zip(fields) {
            let attrs = FieldAttrs::parse(&field.attrs, errors);
            check_field(field, &attrs, errors);
            collected.push(Self::new(member, field, attrs));
        }

        // Declaring the same name twice would only fail once the node runs
        if let Some(duplicate) = duplicate_parameter_name(&collected) {
            errors.at(
                &duplicate.member,
                format!(
                    "another field already declares a parameter called `{}`",
                    duplicate.name
                ),
            );
        }

        collected
    }

    /// Combines a field with its options. The parameter has the name of the field unless there is a
    /// `rename`.
    fn new(member: Member, field: &'a syn::Field, attrs: FieldAttrs) -> Self {
        let name = match (&attrs.rename, &member) {
            (Some(rename), _) => rename.value(),
            // A name such as `type` is written `r#type` in Rust, but only there
            (None, Member::Named(ident)) => ident.unraw().to_string(),
            (None, Member::Unnamed(index)) => index.index.to_string(),
        };

        Self {
            member,
            visibility: &field.vis,
            ty: &field.ty,
            name,
            attrs,
        }
    }

    /// The name of a variable in the generated code that belongs to this field, such as
    /// `__handle_rate`.
    pub fn variable(&self, prefix: &str) -> Ident {
        match &self.member {
            // This leaves out the `r#` of a name such as `r#type`
            Member::Named(ident) => format_ident!("{}_{}", prefix, ident),
            Member::Unnamed(index) => format_ident!("{}_{}", prefix, index),
        }
    }

    /// Whether the field declares a parameter, or several if it is a nested set.
    pub fn is_declared(&self) -> bool {
        self.attrs.skip.is_none()
    }

    /// Whether the type of the field is an `Option`.
    pub fn is_optional(&self) -> bool {
        option_inner(self.ty).is_some()
    }

    /// The type of the value of the parameter. This is `T` for a field of type `T`, but also for an
    /// `Option<T>`, since an optional parameter holds a `T` when it has a value.
    pub fn value_ty(&self) -> &syn::Type {
        option_inner(self.ty).unwrap_or(self.ty)
    }
}

/// Reports a struct without named fields, and options that are only for an enum.
fn check_struct(input: &DeriveInput, fields: &Fields, attrs: &SetAttrs, errors: &mut Errors) {
    match fields {
        Fields::Named(_) => {}
        Fields::Unnamed(_) => errors.at(
            fields,
            "`ParameterSet` requires named fields, because each field's name is the name of the \
             parameter it declares",
        ),
        Fields::Unit => errors.at(
            &input.ident,
            "`ParameterSet` requires a struct with at least one field",
        ),
    }

    if let Some(tag) = &attrs.tag {
        errors.at(
            tag,
            "`tag` is the name of the parameter that says which variant of an enum is used, so it \
             has no meaning for a struct",
        );
    }

    if let Some((span, _)) = &attrs.rename_all {
        errors.push(syn::Error::new(
            *span,
            "`rename_all` is for the names of the variants of an enum, so it has no meaning for a \
             struct. Use `#[param(rename = \"...\")]` on a field to rename its parameter",
        ));
    }
}

/// Reports the mistakes that the macro can recognise in the options and the type of a field.
fn check_field(field: &syn::Field, attrs: &FieldAttrs, errors: &mut Errors) {
    // A field that is skipped can have any type, but no other options
    if attrs.skip.is_some() {
        if let Some(conflict) = attrs.conflict_with_skip() {
            errors.push(syn::Error::new(
                conflict,
                "this option has no effect on a `skip`ped field, which is not a parameter at all",
            ));
        }
        return;
    }

    if attrs.convert.is_none() {
        check_type(field, attrs, errors);
    }

    if let Some(read_only) = &attrs.read_only {
        if option_inner(&field.ty).is_some() {
            errors.at(
                read_only,
                "`read_only` cannot be combined with `Option`: a read-only parameter always has a \
                 value. Remove `read_only`, or drop the `Option`",
            );
        }

        if let Some(on_change) = &attrs.on_change {
            errors.at(
                on_change,
                "`on_change` cannot be used on a `read_only` parameter, which never changes",
            );
        }
    }

    if let (Some(step), None) = (&attrs.step, &attrs.range) {
        errors.at(
            step,
            "`step` describes the values within a range, so it needs a `range` to go with it",
        );
    }

    if attrs.flatten.is_some() {
        if let Some(convert) = &attrs.convert {
            errors.at(
                convert,
                "`convert` says how a single value is stored, so it cannot be combined with \
                 `flatten`, which is for a nested set",
            );
        }

        if let Some(rename) = &attrs.rename {
            errors.at(
                rename,
                "a `flatten`ed set has no name of its own, so it cannot be renamed",
            );
        }
    }
}

/// Reports a type that cannot be a parameter, or that cannot have the range it was given.
///
/// This is not for a field with a `convert`. The conversion decides what its type can be and in
/// which units its range is.
fn check_type(field: &syn::Field, attrs: &FieldAttrs, errors: &mut Errors) {
    let shape = TypeShape::of(&field.ty);

    if let TypeShape::Rejected(message) = &shape {
        errors.at(&field.ty, message);
    }

    if let (Some(range), Some(message)) = (&attrs.range, shape.range_rejection()) {
        errors.at(range, message);
    }
}

/// The first field that declares the same parameter as a field before it. That can happen with
/// `rename`.
fn duplicate_parameter_name<'a>(fields: &'a [Field<'a>]) -> Option<&'a Field<'a>> {
    let mut seen = std::collections::HashSet::new();

    fields
        .iter()
        .filter(|field| field.is_declared() && field.attrs.flatten.is_none())
        .find(|field| !seen.insert(&field.name))
}

#[cfg(test)]
mod expand_tests;
