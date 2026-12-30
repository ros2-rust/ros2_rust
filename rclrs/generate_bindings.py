#!/usr/bin/env python3
import ament_index_python
import json
import os
import re
import subprocess
import sys


def find_static_vars(header_file, clang_args):
    """Return the names of the variables declared `static` by the headers.

    These have internal linkage, so no ROS 2 library exports them.
    """
    ast = subprocess.run(
        ['clang', '-x', 'c', '-fsyntax-only', '-Xclang', '-ast-dump=json', *clang_args, header_file],
        stdout=subprocess.PIPE,
        check=True,
    ).stdout
    return {
        node['name']
        for node in json.loads(ast).get('inner', [])
        if node.get('kind') == 'VarDecl' and node.get('storageClass') == 'static'
    }


def find_extern_statics(bindings_file):
    """Return the names of the variables that bindgen declared as extern statics."""
    with open(bindings_file) as f:
        return set(re.findall(r'pub static (?:mut )?(\w+)\s*:', f.read()))


def main():
    if len(sys.argv) != 4:
        print("Usage: generate_bindings.py <header_file> <ros_distribution> <output_directory>")
        sys.exit(1)

    header_file = sys.argv[1]
    ros_distribution = sys.argv[2]
    output_directory = sys.argv[3]
    output_file = f'{output_directory}/rcl_bindings_generated_{ros_distribution}.rs'
    bindgen_command = []
    bindgen_command.append('bindgen')
    bindgen_command.append(header_file)
    bindgen_command.append('-o')
    bindgen_command.append(output_file)
    bindgen_command.append('--rust-edition')
    bindgen_command.append('2021')
    bindgen_command.append('--rust-target')
    bindgen_command.append('1.85')
    bindgen_command.append('--no-derive-copy')
    bindgen_command.append('--allowlist-type')
    bindgen_command.append('rcl_.*')
    bindgen_command.append('--allowlist-type')
    bindgen_command.append('rmw_.*')
    bindgen_command.append('--allowlist-type')
    bindgen_command.append('rcutils_.*')
    bindgen_command.append('--allowlist-type')
    bindgen_command.append('rosidl_.*')
    bindgen_command.append('--allowlist-function')
    bindgen_command.append('rcl_.*')
    bindgen_command.append('--allowlist-function')
    bindgen_command.append('rmw_.*')
    bindgen_command.append('--allowlist-function')
    bindgen_command.append('rcutils_.*')
    bindgen_command.append('--allowlist-function')
    bindgen_command.append('rosidl_.*')
    bindgen_command.append('--allowlist-var')
    bindgen_command.append('rcl_.*')
    bindgen_command.append('--allowlist-var')
    bindgen_command.append('rmw_.*')
    bindgen_command.append('--allowlist-var')
    bindgen_command.append('rcutils_.*')
    bindgen_command.append('--allowlist-var')
    bindgen_command.append('rosidl_.*')
    # Blocklist typesupport functions that are already declared in vendored message crates
    # (rosidl_generator_rs generates these with *const c_void return type)
    bindgen_command.append('--blocklist-function')
    bindgen_command.append('rosidl_typesupport_.*__get_message_type_support_handle__.*')
    bindgen_command.append('--blocklist-function')
    bindgen_command.append('rosidl_typesupport_.*__get_service_type_support_handle__.*')
    bindgen_command.append('--blocklist-function')
    bindgen_command.append('rosidl_typesupport_.*__get_action_type_support_handle__.*')
    bindgen_command.append('--no-layout-tests')
    bindgen_command.append('--default-enum-style')
    bindgen_command.append('rust')
    clang_args = []
    for package, prefix in ament_index_python.get_packages_with_prefixes().items():
        package_include_dir = os.path.join(prefix, 'include', package)
        if os.path.isdir(package_include_dir):
            clang_args.append('-isystem')
            clang_args.append(package_include_dir)
    subprocess.run([*bindgen_command, '--', *clang_args], check=True)

    # bindgen turns a `static` variable whose value it cannot evaluate (e.g. a struct)
    # into an extern static, which can never link since the variable has internal
    # linkage. Blocklist those and generate again.
    # See https://github.com/rust-lang/rust-bindgen/issues/1888
    unlinkable = sorted(find_static_vars(header_file, clang_args) & find_extern_statics(output_file))
    if unlinkable:
        print('Blocklisting static variables that cannot link: ' + ', '.join(unlinkable))
        for name in unlinkable:
            bindgen_command.append('--blocklist-var')
            bindgen_command.append(name)
        subprocess.run([*bindgen_command, '--', *clang_args], check=True)

if __name__ == "__main__":
    main()
