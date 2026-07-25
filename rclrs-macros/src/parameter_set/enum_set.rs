//! Parameter sets that are enums, for a configuration that is one of several things.
//!
//! Such a set is declared in two steps. The first is a read-only string parameter with the name of
//! the variant, which is called the tag. The second is the parameters of that variant. The
//! parameters of the other variants do not exist in ROS 2.
//!
//! The tag is read-only because it decides which parameters there are. If it could change while the
//! node runs, the handles that the user holds would belong to parameters that are gone.

use proc_macro2::Span;
use syn::{DataEnum, Fields, Ident};

use super::{
    attrs::{FieldAttrs, SetAttrs},
    known_types::TypeShape,
    Field,
};
use crate::{errors::Errors, variant_names::variant_names};

/// The name of the tag, unless the set has a `#[parameters(tag = "...")]`.
const DEFAULT_TAG: &str = "type";

/// An enum that is a parameter set.
pub(crate) struct EnumSet<'a> {
    /// The name of the parameter that says which variant is used, without a namespace.
    pub tag: String,

    /// The variants, in the order of the enum.
    pub variants: Vec<Variant<'a>>,
}

/// One variant of a parameter set.
pub(crate) struct Variant<'a> {
    /// The name of the variant in Rust.
    pub ident: &'a Ident,

    /// The value of the tag for this variant.
    pub name: String,

    /// The way that the variant is written, for the generated enum that has to look the same.
    pub style: &'a Fields,

    /// What the variant declares.
    ///
    /// These are its named fields, or nothing for a variant such as `Disabled`. In
    /// `Camera(CameraConfig)` it is a single field that is a flattened set.
    pub fields: Vec<Field<'a>>,
}

impl<'a> EnumSet<'a> {
    /// Reads and checks the variants of an enum.
    pub fn new(
        data: &'a DataEnum,
        ident: &Ident,
        attrs: &SetAttrs,
        errors: &mut Errors,
    ) -> EnumSet<'a> {
        if data.variants.iter().all(|it| it.fields.is_empty()) {
            errors.at(
                ident,
                "no variant of this enum has any parameters, so it is a single value and not a \
                 group of them. Derive `ParameterVariant` instead, which stores the name of the \
                 variant as one parameter",
            );
        }

        let tag = match &attrs.tag {
            Some(tag) => tag.value(),
            None => DEFAULT_TAG.to_string(),
        };

        let rename_all = attrs.rename_all.as_ref().map(|(_, convention)| *convention);
        let names = variant_names(data, "param", rename_all, errors);

        let variants = data
            .variants
            .iter()
            .zip(names)
            .map(|(variant, name)| Variant {
                ident: &variant.ident,
                name,
                style: &variant.fields,
                fields: variant_fields(&variant.fields, &tag, errors),
            })
            .collect();

        Self { tag, variants }
    }
}

/// Reads and checks what one variant declares.
fn variant_fields<'a>(fields: &'a Fields, tag: &str, errors: &mut Errors) -> Vec<Field<'a>> {
    if let Fields::Unnamed(unnamed) = fields {
        if unnamed.unnamed.len() != 1 {
            errors.at(
                fields,
                "a variant of a parameter set has either named fields, which are its parameters, \
                 or a single other parameter set",
            );
            return Vec::new();
        }

        return vec![nested_set(&unnamed.unnamed[0], errors)];
    }

    let fields = Field::collect(fields, errors);

    // The tag is declared next to the fields. A flattened set does not use the name of its field.
    for field in fields.iter().filter(|it| it.is_declared()) {
        if field.name == tag && field.attrs.flatten.is_none() {
            errors.at(
                &field.member,
                format!(
                    "`{tag}` is already the parameter that says which variant is used. Rename the \
                     field, or choose another name for that parameter with \
                     `#[parameters(tag = \"...\")]`"
                ),
            );
        }
    }

    fields
}

/// The field of a variant such as `Camera(CameraConfig)`.
///
/// Its parameters are declared next to the tag, just like those of a flattened field in a struct.
fn nested_set<'a>(field: &'a syn::Field, errors: &mut Errors) -> Field<'a> {
    if let Some(attr) = field.attrs.iter().find(|it| it.path().is_ident("param")) {
        errors.at(
            attr,
            "the parameter set in a variant cannot have options. Put them on the fields of that \
             set, or use a variant with named fields",
        );
    }

    match TypeShape::of(&field.ty) {
        TypeShape::Rejected(message) => errors.at(&field.ty, message),
        TypeShape::Number | TypeShape::OtherValue | TypeShape::Array => errors.at(
            &field.ty,
            "a single value in a variant has no name for its parameter. Use a variant with named \
             fields instead",
        ),
        TypeShape::Map => errors.at(
            &field.ty,
            "a map in a variant has no name to put in front of its entries. Use a variant with a \
             named field instead",
        ),
        // The compiler finds out whether this is a parameter set
        TypeShape::Unrecognised => {}
    }

    let attrs = FieldAttrs {
        flatten: Some(Ident::new("flatten", Span::call_site())),
        ..Default::default()
    };

    Field::new(syn::Index::from(0).into(), field, attrs)
}
