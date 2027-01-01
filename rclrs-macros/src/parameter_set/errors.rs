//! Collecting more than one error per expansion.
//!
//! A struct with several mistakes in it should report all of them, so that the user does not have
//! to fix them one compile at a time.

/// Collects errors into a single [`syn::Error`], which becomes one compile error per mistake.
#[derive(Default)]
pub(crate) struct Errors(Option<syn::Error>);

impl Errors {
    /// Records an error at the source location of `spanned`.
    pub fn at(&mut self, spanned: impl syn::spanned::Spanned, message: impl std::fmt::Display) {
        self.push(syn::Error::new(spanned.span(), message));
    }

    /// Records an error that already has a location.
    pub fn push(&mut self, error: syn::Error) {
        match &mut self.0 {
            Some(existing) => existing.combine(error),
            none => *none = Some(error),
        }
    }

    /// Records the error of a step that failed. The other steps can then still run.
    pub fn handle(&mut self, result: syn::Result<()>) {
        if let Err(error) = result {
            self.push(error);
        }
    }

    /// Fails with everything that was recorded, if there was anything.
    pub fn into_result(self) -> syn::Result<()> {
        match self.0 {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }
}
