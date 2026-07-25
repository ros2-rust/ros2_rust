//! Parsing `#[parameters(...)]` and `#[param(...)]`.
//!
//! This only reads the attributes. Whether an option makes sense on a particular field is checked
//! afterwards, in [`check_field`](super::check_field).

use proc_macro2::Span;
use syn::{meta::ParseNestedMeta, spanned::Spanned, Attribute, Expr, ExprRange, Ident, LitStr};

use crate::{
    errors::Errors,
    options::{flag, path_name, set, value},
    variant_names::RenameAll,
};

/// The options of the whole set, from `#[parameters(...)]`.
#[derive(Default)]
pub(crate) struct SetAttrs {
    /// The namespace of the parameters when this set is declared on a node. `None` means that they
    /// have none.
    pub namespace: Option<LitStr>,

    /// A value of the type itself that supplies the default of each field. See
    /// [`default_value`](super::codegen::default_value) for which default wins.
    pub default: Option<Expr>,

    /// The name of the generated struct with the parameter handles.
    pub handles: Option<Ident>,

    /// The name of the parameter that says which variant is used. This is only for an enum.
    pub tag: Option<LitStr>,

    /// How to write the names of the variants, and the place of this option for an error message.
    /// This is only for an enum.
    pub rename_all: Option<(Span, RenameAll)>,
}

impl SetAttrs {
    /// Reads all `#[parameters(...)]` attributes of the type.
    pub fn parse(attrs: &[Attribute], errors: &mut Errors) -> Self {
        let mut parsed = Self::default();

        for attr in attrs.iter().filter(|it| it.path().is_ident("parameters")) {
            errors.handle(attr.parse_nested_meta(|meta| parsed.parse_option(&meta)));
        }

        parsed
    }

    /// Reads one option, such as `namespace = "drive"`.
    fn parse_option(&mut self, meta: &ParseNestedMeta) -> syn::Result<()> {
        let name = path_name(&meta.path);

        match name.as_str() {
            "namespace" => set(&mut self.namespace, meta, value(meta)?),
            "default" => set(&mut self.default, meta, value(meta)?),
            "handles" => set(&mut self.handles, meta, value(meta)?),
            "tag" => set(&mut self.tag, meta, parameter_name(meta)?),
            "rename_all" => {
                let convention = RenameAll::parse(&value(meta)?)?;
                set(&mut self.rename_all, meta, (meta.path.span(), convention))
            }
            _ => Err(meta.error(format!(
                "unknown `parameters` option `{name}`, expected one of `namespace`, `default`, \
                 `handles`, `tag`, `rename_all`"
            ))),
        }
    }
}

/// The options of one field, from `#[param(...)]`, and its doc comment.
///
/// An option without a value, such as `read_only`, is kept as the word itself. That way an error
/// about it can point at it.
#[derive(Default)]
pub(crate) struct FieldAttrs {
    /// The default value of the parameter.
    pub default: Option<Expr>,

    /// The description in the descriptor of the parameter, which takes precedence over `doc`.
    pub description: Option<LitStr>,

    /// Describes in words which values are valid. ROS 2 shows this text but does not enforce it.
    pub constraints: Option<LitStr>,

    /// The values that are valid. This is in the units of the field, or in the units that are
    /// stored in ROS 2 if there is a `convert`.
    pub range: Option<ExprRange>,

    /// The distance between two valid values. It is part of the range in ROS 2, but a Rust range
    /// has no place for it.
    pub step: Option<Expr>,

    /// Declares a parameter that keeps its initial value.
    pub read_only: Option<Ident>,

    /// Ignores an override, which is a value from the command line or a parameter file.
    pub ignore_override: Option<Ident>,

    /// Ignores a value that was set before the declaration if the parameter cannot have it. The
    /// declaration fails otherwise.
    pub discard_mismatching_prior_value: Option<Ident>,

    /// `fn(&T) -> Result<(), String>`, which can refuse a value. It runs on the initial value and
    /// on each value that is set later.
    pub validate: Option<Expr>,

    /// `fn(&T)`, or `fn(Option<&T>)` for an `Option` field, which runs after a value was set.
    pub on_change: Option<Expr>,

    /// Chooses the initial value from the default, the override and the value that was set before
    /// the declaration.
    pub discriminate: Option<Expr>,

    /// The name of the parameter in ROS 2, if it is not the name of the field.
    pub rename: Option<LitStr>,

    /// Declares the parameters of a nested set without the name of the field in front.
    pub flatten: Option<Ident>,

    /// The field is not a parameter.
    pub skip: Option<Ident>,

    /// A `ParameterConversion`, for a type that does not say itself how it is stored in ROS 2.
    pub convert: Option<Expr>,

    /// The doc comment of the field, which is the description if there is no explicit one.
    pub doc: Option<String>,
}

/// The location of the first of these options that is present.
macro_rules! first_span {
    ($attrs:ident: $($option:ident),* $(,)?) => {
        None$(.or_else(|| $attrs.$option.as_ref().map(|it| it.span())))*
    };
}

impl FieldAttrs {
    /// Reads all `#[param(...)]` attributes of a field, and its doc comment.
    pub fn parse(attrs: &[Attribute], errors: &mut Errors) -> Self {
        let mut parsed = Self {
            doc: doc_comment(attrs),
            ..Default::default()
        };

        for attr in attrs.iter().filter(|it| it.path().is_ident("param")) {
            errors.handle(attr.parse_nested_meta(|meta| parsed.parse_option(&meta)));
        }

        parsed
    }

    /// Reads one option, such as `default = 1.5` or `read_only`.
    fn parse_option(&mut self, meta: &ParseNestedMeta) -> syn::Result<()> {
        let name = path_name(&meta.path);

        match name.as_str() {
            // Options with a value
            "default" => set(&mut self.default, meta, value(meta)?),
            "description" => set(&mut self.description, meta, value(meta)?),
            "constraints" => set(&mut self.constraints, meta, value(meta)?),
            "range" => set(&mut self.range, meta, range(value(meta)?)?),
            "step" => set(&mut self.step, meta, value(meta)?),
            "validate" => set(&mut self.validate, meta, value(meta)?),
            "on_change" => set(&mut self.on_change, meta, value(meta)?),
            "discriminate" => set(&mut self.discriminate, meta, value(meta)?),
            "rename" => set(&mut self.rename, meta, parameter_name(meta)?),
            "convert" => set(&mut self.convert, meta, value(meta)?),

            // Options without a value
            "read_only" => set(&mut self.read_only, meta, flag(meta)?),
            "ignore_override" => set(&mut self.ignore_override, meta, flag(meta)?),
            "discard_mismatching_prior_value" => {
                set(&mut self.discard_mismatching_prior_value, meta, flag(meta)?)
            }
            "flatten" => set(&mut self.flatten, meta, flag(meta)?),
            "skip" => set(&mut self.skip, meta, flag(meta)?),

            // Options that people may expect, but that follow from the type of the field
            "mandatory" | "optional" => Err(meta.error(format!(
                "`{name}` is not needed: a field is an optional parameter when its type is an \
                 `Option`, and a mandatory one otherwise"
            ))),
            "nested" => Err(meta.error(
                "`nested` is not needed: a field whose type is a parameter set is declared as one \
                 automatically",
            )),

            _ => Err(meta.error(format!(
                "unknown `param` option `{name}`, expected one of `default`, `description`, \
                 `constraints`, `range`, `step`, `read_only`, `ignore_override`, \
                 `discard_mismatching_prior_value`, `validate`, `on_change`, `discriminate`, \
                 `rename`, `flatten`, `skip`, `convert`"
            ))),
        }
    }

    /// The description for the descriptor of the parameter, which is empty if there is none.
    pub fn description_text(&self) -> String {
        match &self.description {
            Some(explicit) => explicit.value(),
            None => self.doc.clone().unwrap_or_default(),
        }
    }

    /// The location of an option that means nothing on a field that is skipped.
    pub fn conflict_with_skip(&self) -> Option<Span> {
        first_span!(
            self: default,
            description,
            constraints,
            range,
            step,
            read_only,
            ignore_override,
            discard_mismatching_prior_value,
            validate,
            on_change,
            discriminate,
            rename,
            flatten,
            convert,
        )
    }

    /// Whether there is an option that only a single parameter can have, so not a nested set.
    ///
    /// A `default` is not one of them, because a value of the nested struct has a default for each
    /// of its fields. Neither is a doc comment, which is just as useful on a nested set.
    pub fn has_single_parameter_option(&self) -> bool {
        first_span!(
            self: description,
            constraints,
            range,
            ignore_override,
            discard_mismatching_prior_value,
            validate,
            on_change,
            discriminate,
        )
        .is_some()
    }
}

/// Reads the name of a parameter, which cannot be empty.
fn parameter_name(meta: &ParseNestedMeta) -> syn::Result<LitStr> {
    let name: LitStr = value(meta)?;

    if name.value().is_empty() {
        return Err(syn::Error::new(
            name.span(),
            "the name of a parameter cannot be empty",
        ));
    }

    Ok(name)
}

/// Checks that the value of `range` is written as a Rust range.
fn range(value: Expr) -> syn::Result<ExprRange> {
    match value {
        Expr::Range(range) => Ok(range),
        // Something that was passed through a macro of the user
        Expr::Group(group) => self::range(*group.expr),
        other => Err(syn::Error::new(
            other.span(),
            "`range` takes a Rust range, such as `0.0..=10.0`, `0..` or `..=100`",
        )),
    }
}

/// The text of a doc comment. The compiler passes each of its lines as a `#[doc = "..."]`
/// attribute, which includes the space after the slashes.
pub(super) fn doc_comment(attrs: &[Attribute]) -> Option<String> {
    let mut lines = Vec::new();

    for attr in attrs.iter().filter(|it| it.path().is_ident("doc")) {
        let syn::Meta::NameValue(name_value) = &attr.meta else {
            continue;
        };

        let Expr::Lit(syn::ExprLit {
            lit: syn::Lit::Str(text),
            ..
        }) = &name_value.value
        else {
            continue;
        };

        let line = text.value();
        lines.push(line.strip_prefix(' ').unwrap_or(&line).to_string());
    }

    if lines.is_empty() {
        return None;
    }

    // Blank lines at the end mean nothing in a description
    while lines.last().is_some_and(|line| line.trim().is_empty()) {
        lines.pop();
    }

    Some(lines.join("\n"))
}
