//! Writing the code that stores a type as a parameter.
//!
//! The signatures name the types instead of using `Self::Error`. For an enum with a variant that is
//! called `Error`, that would be ambiguous.

use proc_macro2::TokenStream;
use quote::quote;
use syn::{ext::IdentExt, Ident, Member, Type};

use super::{Choice, Strategy};

/// Writes the conversions to and from `ParameterValue`, and the trait implementations that let the
/// type be a parameter.
pub(crate) fn generate(input: &syn::DeriveInput, strategy: &Strategy) -> TokenStream {
    let ident = &input.ident;

    let implementation = match strategy {
        Strategy::Choice(choices) => choice(ident, choices),
        Strategy::Transparent { inner, member } => transparent(ident, inner, member),
        Strategy::FromStr => from_str(ident),
    };

    quote! {
        #implementation

        // This lets the type be a field of a `ParameterSet`
        ::rclrs::declare_parameter_field!(#ident);
    }
}

/// An enum that is stored as the name of its variant.
fn choice(ident: &Ident, choices: &[Choice]) -> TokenStream {
    let variants: Vec<&Ident> = choices.iter().map(|it| it.ident).collect();
    let names: Vec<&str> = choices.iter().map(|it| it.name.as_str()).collect();

    // Shown by `ros2 param describe`, and to somebody who tries to set another value
    let valid_names = names.join(", ");
    let constraints = format!("one of: {valid_names}");
    let type_name = ident.unraw().to_string();

    // The names are arguments of `format!` and not part of its text, since they can contain braces
    quote! {
        impl ::core::convert::From<#ident> for ::rclrs::ParameterValue {
            fn from(value: #ident) -> Self {
                let name = match value {
                    #(#ident::#variants => #names,)*
                };

                ::rclrs::ParameterValue::String(::core::convert::Into::into(name))
            }
        }

        impl ::core::convert::TryFrom<::rclrs::ParameterValue> for #ident {
            type Error = ::rclrs::ParameterValueError;

            fn try_from(
                value: ::rclrs::ParameterValue,
            ) -> ::core::result::Result<Self, ::rclrs::ParameterValueError> {
                let ::rclrs::ParameterValue::String(name) = value else {
                    return ::core::result::Result::Err(
                        ::rclrs::ParameterValueError::TypeMismatch,
                    );
                };

                match &*name {
                    #(#names => ::core::result::Result::Ok(#ident::#variants),)*
                    other => ::core::result::Result::Err(::rclrs::ParameterValueError::Invalid(
                        ::std::format!(
                            "unknown {} '{}', expected one of: {}",
                            #type_name,
                            other,
                            #valid_names,
                        ),
                    )),
                }
            }
        }

        impl ::rclrs::ParameterVariant for #ident {
            type Range = ();

            fn kind() -> ::rclrs::ParameterKind {
                ::rclrs::ParameterKind::String
            }

            fn type_constraints() -> ::core::option::Option<::std::sync::Arc<str>> {
                ::core::option::Option::Some(::core::convert::Into::into(#constraints))
            }
        }
    }
}

/// A struct that is stored in the same way as the value inside it. Everything about the parameter
/// comes from the type of that value, including its range and the reason for refusing a value.
fn transparent(ident: &Ident, inner: &Type, member: &Member) -> TokenStream {
    // `Meters { 0: value }` is valid for a tuple struct, so this is the same for both kinds
    quote! {
        impl ::core::convert::From<#ident> for ::rclrs::ParameterValue {
            fn from(value: #ident) -> Self {
                ::core::convert::Into::into(value.#member)
            }
        }

        impl ::core::convert::TryFrom<::rclrs::ParameterValue> for #ident {
            type Error = <#inner as ::core::convert::TryFrom<::rclrs::ParameterValue>>::Error;

            fn try_from(
                value: ::rclrs::ParameterValue,
            ) -> ::core::result::Result<Self, Self::Error> {
                let value = ::core::convert::TryFrom::try_from(value)?;
                ::core::result::Result::Ok(#ident { #member: value })
            }
        }

        impl ::rclrs::ParameterVariant for #ident {
            type Range = <#inner as ::rclrs::ParameterVariant>::Range;

            fn kind() -> ::rclrs::ParameterKind {
                <#inner as ::rclrs::ParameterVariant>::kind()
            }

            fn type_constraints() -> ::core::option::Option<::std::sync::Arc<str>> {
                <#inner as ::rclrs::ParameterVariant>::type_constraints()
            }
        }
    }
}

/// A type that is stored as text.
fn from_str(ident: &Ident) -> TokenStream {
    quote! {
        impl ::core::convert::From<#ident> for ::rclrs::ParameterValue {
            fn from(value: #ident) -> Self {
                let text = ::std::string::ToString::to_string(&value);
                ::rclrs::ParameterValue::String(::core::convert::Into::into(text))
            }
        }

        impl ::core::convert::TryFrom<::rclrs::ParameterValue> for #ident {
            type Error = ::rclrs::ParameterValueError;

            fn try_from(
                value: ::rclrs::ParameterValue,
            ) -> ::core::result::Result<Self, ::rclrs::ParameterValueError> {
                let ::rclrs::ParameterValue::String(text) = value else {
                    return ::core::result::Result::Err(
                        ::rclrs::ParameterValueError::TypeMismatch,
                    );
                };

                // The error of the type itself is the reason that the user sees
                <#ident as ::core::str::FromStr>::from_str(&text).map_err(|error| {
                    ::rclrs::ParameterValueError::Invalid(::std::string::ToString::to_string(
                        &error,
                    ))
                })
            }
        }

        impl ::rclrs::ParameterVariant for #ident {
            type Range = ();

            fn kind() -> ::rclrs::ParameterKind {
                ::rclrs::ParameterKind::String
            }
        }
    }
}
