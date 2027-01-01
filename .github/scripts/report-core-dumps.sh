#!/bin/bash
# Prints a backtrace for every core dump of this job, and collects what is needed to open the
# core dumps on another machine.
#
# Usage: report-core-dumps.sh <core dump directory> <output directory>
#
# The kernel of a GitHub runner hands crashes to systemd-coredump on the host, also when the
# process ran in a container. The first argument is the directory of systemd-coredump, mounted
# into the container.
set -uo pipefail

core_dir=$1
out_dir=$2
sysroot=$out_dir/sysroot

# A crash in a stress test can leave many core dumps, a few are enough to find the cause.
max_cores=5

# systemd-coredump finishes after the process is gone. The name starts with ".#" until then.
for _ in $(seq 30); do
  sleep 1
  compgen -G "$core_dir/.#*" > /dev/null || break
done
if compgen -G "$core_dir/.#*" > /dev/null; then
  echo "::warning::systemd-coredump is still writing a core dump, it is missing from this report"
fi

shopt -s nullglob
cores=("$core_dir"/core.*.zst)
if [ ${#cores[@]} -eq 0 ]; then
  echo "No core dumps found in $core_dir."
  exit 0
fi
echo "Found ${#cores[@]} core dumps, reporting at most $max_cores."

# Copy the core dumps first, so that they are uploaded even when something below fails.
mkdir -p "$sysroot"
for compressed in "${cores[@]:0:max_cores}"; do
  name=$(basename "$compressed" .zst)
  mkdir -p "$out_dir/$name"
  cp "$compressed" "$out_dir/$name/core.zst"
done

export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
# gdb recommends libc6-dbg, which can upgrade libc. The matching version is installed below.
apt-get install -y -qq --no-install-recommends gdb zstd > /dev/null || exit 1

# systemd-coredump stores the path of the executable in an extended attribute.
executable_of() {
  python3 -c 'import os, sys; print(os.getxattr(sys.argv[1], "user.coredump.exe").decode())' "$1"
}

# Prints the shared libraries that were loaded in the crashed process.
libraries_of() {
  gdb -batch -nx -iex "set auto-solib-add off" -ex "info sharedlibrary" "$1" "$2" 2> /dev/null |
    grep -oE '/[^ "]+\.so[^ "]*$'
}

declare -A executables=()
for compressed in "${cores[@]:0:max_cores}"; do
  name=$(basename "$compressed" .zst)
  executable=$(executable_of "$compressed")
  if [ ! -f "$executable" ]; then
    echo "::warning::The executable of $name is gone (${executable:-unknown path}), only keeping the core dump"
    continue
  fi

  if ! zstd -dqf "$compressed" -o "$out_dir/$name/core"; then
    echo "::warning::Could not decompress $name, only keeping the core dump"
    rm -f "$out_dir/$name/core"
    continue
  fi

  executables[$name]=$executable
done

if [ ${#executables[@]} -eq 0 ]; then
  echo "None of the core dumps can be opened."
  exit 0
fi

mapfile -t libraries < <(
  for name in "${!executables[@]}"; do
    libraries_of "${executables[$name]}" "$out_dir/$name/core"
  done | sort -u
)

# Most ROS packages have a -dbgsym package in the same repository. The libraries generated for
# messages are left out, there are dozens of them and they rarely show up in a crash.
#
# Ask for the version of the installed package. A newer -dbgsym package would upgrade the library
# too, and then it no longer matches the core dump.
#
# apt installs nothing at all when a package does not exist, so apt-cache filters those out.
# shellcheck disable=SC2016 # dpkg-query expands the format, not the shell.
mapfile -t debug_packages < <(
  {
    printf '%s\n' "${libraries[@]}" | grep -v '__rosidl_' | xargs -r -d '\n' dpkg -S 2> /dev/null |
      cut -d: -f1 | grep '^ros-' | sort -u |
      xargs -r dpkg-query -W -f '${Package}-dbgsym=${Version}\n'
    dpkg-query -W -f '${Package}-dbg=${Version}\n' libc6
  } | xargs -r apt-cache show 2> /dev/null |
    awk '/^Package:/ { package = $2 } /^Version:/ { print package "=" $2 }'
)
if [ ${#debug_packages[@]} -gt 0 ]; then
  apt-get install -y -qq "${debug_packages[@]}" > /dev/null ||
    echo "::warning::Could not install the debug symbols, the backtraces are less detailed"
fi

# Loading the symbols takes gdb several seconds, so do all core dumps at the same time. The limit
# keeps a stack overflow from filling the log with thousands of frames.
for name in "${!executables[@]}"; do
  gdb -batch -nx -ex "set print frame-arguments scalars" -ex "set backtrace limit 100" \
    -ex "bt" -ex "echo \n=== All threads ===\n" -ex "thread apply all bt" \
    "${executables[$name]}" "$out_dir/$name/core" 2>&1 |
    grep -vE "^\[New LWP|^warning: Can't open file /dev/shm/" | cat -s \
    > "$out_dir/$name/backtrace.txt" &
done
wait

for name in "${!executables[@]}"; do
  executable=${executables[$name]}
  backtrace=$out_dir/$name/backtrace.txt
  echo "$executable" > "$out_dir/$name/executable.txt"
  rm "$out_dir/$name/core"

  echo "::group::Backtrace of $executable"
  cat "$backtrace"
  echo "::endgroup::"

  frame=$(grep -m1 '^#0' "$backtrace")
  echo "::error title=Crash in $executable::${frame:-No stack frame found, see the log}"
done

# The ROS repository only keeps the latest version of a package, so the exact libraries can be
# gone tomorrow. Keep them in a tree that works as a sysroot for gdb.
printf '%s\n' "${executables[@]}" "${libraries[@]}" | sort -u |
  xargs -r -d '\n' cp --parents -L -t "$sysroot/"
for package in "${debug_packages[@]}"; do
  dpkg -L "${package%%=*}" 2> /dev/null | grep '\.debug$' | xargs -r -d '\n' cp --parents -t "$sysroot/"
done

cat > "$out_dir/open.sh" <<'EOS'
#!/bin/bash
# Opens a core dump in gdb. Usage: bash open.sh <directory of the core dump> [gdb arguments]
set -euo pipefail

root=$(cd "$(dirname "$0")" && pwd)
dir=$(cd "${1:?Usage: bash open.sh <directory of the core dump> [gdb arguments]}" && pwd)
shift

if [ ! -f "$dir/executable.txt" ]; then
  echo "$dir has no executable.txt, CI could not find the executable or read the core dump." >&2
  exit 1
fi

zstd -dqkf "$dir/core.zst" -o "$dir/core"
executable=$(cat "$dir/executable.txt")

exec gdb -iex "set sysroot $root/sysroot" \
  -iex "set debug-file-directory $root/sysroot/usr/lib/debug" "$@" \
  "$root/sysroot$executable" "$dir/core"
EOS
