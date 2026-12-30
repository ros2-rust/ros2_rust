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
//! The steps are:
//!
//! 1. [`attrs`] reads the attributes.
//! 2. [`check_field`] reports mistakes. [`known_types`] helps with those that are about a type.
//! 3. [`codegen`] writes the code.

mod attrs;
mod codegen;
pub(crate) mod known_types;

use quote::format_ident;
use syn::{ext::IdentExt, Data, DeriveInput, Fields, Ident, Member};

use crate::errors::Errors;
use attrs::{FieldAttrs, SetAttrs};
use known_types::{option_inner, TypeShape};

/// Writes the code for a struct with `#[derive(ParameterSet)]`, or reports what is wrong with it.
pub(crate) fn expand(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let mut errors = Errors::default();

    let set_attrs = SetAttrs::parse(&input.attrs, &mut errors);

    if !input.generics.params.is_empty() {
        errors.at(
            &input.generics,
            "`ParameterSet` cannot be derived for a generic struct: the parameters to declare \
             have to be known when the struct is defined",
        );
    }

    // Without fields there is nothing else to check
    let fields = match named_fields(input) {
        Ok(fields) => fields,
        Err(error) => {
            errors.push(error);
            errors.into_result()?;
            unreachable!("an error was recorded");
        }
    };

    let fields = Field::collect(fields, &mut errors);

    // Code that is based on a mistake would only add confusing errors of its own
    errors.into_result()?;

    Ok(codegen::generate_struct(input, &set_attrs, &fields))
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
    /// Reads and checks all fields of a struct.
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

/// The fields of the struct. Each of them needs a name, since that is also the name of its
/// parameter.
fn named_fields(input: &DeriveInput) -> syn::Result<&Fields> {
    let error = |span, message| Err(syn::Error::new(span, message));

    match &input.data {
        Data::Struct(data) => match &data.fields {
            Fields::Named(_) => Ok(&data.fields),
            Fields::Unnamed(fields) => error(
                fields.paren_token.span.join(),
                "`ParameterSet` requires named fields, because each field's name is the name of \
                 the parameter it declares",
            ),
            Fields::Unit => error(
                input.ident.span(),
                "`ParameterSet` requires a struct with at least one field",
            ),
        },
        Data::Enum(data) => error(
            data.enum_token.span,
            "`ParameterSet` cannot yet be derived for an enum",
        ),
        Data::Union(data) => error(
            data.union_token.span,
            "`ParameterSet` cannot be derived for a union",
        ),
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
