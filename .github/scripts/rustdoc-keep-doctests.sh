#!/bin/sh
# Wrapper for rustdoc that keeps the doctest executables, use it with RUSTDOC=<this file>.
#
# rustdoc deletes every doctest executable once it has run, and a core dump is of little use
# without the executable that produced it. The option to keep them is unstable, so
# RUSTC_BOOTSTRAP is needed on a stable toolchain. Setting it here instead of for the whole job
# keeps it away from the build scripts of our dependencies, some of which look for nightly.
for arg in "$@"; do
  if [ "$arg" = "--test" ]; then
    export RUSTC_BOOTSTRAP=1
    exec rustdoc -Z unstable-options \
      --persist-doctests "${DOCTEST_DIR:?DOCTEST_DIR must be set}" "$@"
  fi
done
exec rustdoc "$@"
