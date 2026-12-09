#!/usr/bin/env python3

from __future__ import annotations
import base64
import contextlib
import hashlib
import json
import unicodedata
import jinja2
import pathlib
from absl import logging
import re
import os
import shlex
import stat
import subprocess
import apt_pkg
import sys
import functools
import tempfile

apt_pkg.init_system()


@contextlib.contextmanager
def scoped_loopback(image):
    """Mounts an image as a loop back device."""
    result = subprocess.run(["sudo", "losetup", "--show", "-f", image],
                            check=True,
                            stdout=subprocess.PIPE)
    device = result.stdout.decode('utf-8').strip()
    logging.info("Mounted", image, "to", repr(device), file=sys.stderr)
    try:
        yield device
    finally:
        subprocess.run(["sudo", "losetup", "-d", device], check=True)


@contextlib.contextmanager
def scoped_mount(image):
    """Mounts an image as a partition."""
    partition = f"{image}.partition"
    try:
        os.mkdir(partition)
    except FileExistsError:
        pass

    result = subprocess.run(["sudo", "mount", "-o", "loop", image, partition],
                            check=True)

    try:
        yield partition
    finally:
        subprocess.run(
            ["sudo", "rm", f"{partition}/usr/bin/qemu-aarch64-static"])
        subprocess.run(["sudo", "umount", partition], check=True)


def mount_and_bash(image):
    """Helper function to just mount and open a bash interface
    To run from the CLI, call
    python3 -c "from rootfs_utils import *; mount_and_bash('/home/austin/local/frc4646/tegra-demo-distro/')"
    """
    with scoped_tmpdir_tegraflash_rootfs(image) as rootfs:
        with scoped_mount(rootfs) as partition:
            subprocess.run([
                "sudo", "cp", "/usr/bin/qemu-aarch64-static",
                f"{partition}/usr/bin/"
            ],
                           check=True)

            target(partition, ["/bin/bash"])


@contextlib.contextmanager
def scoped_tmpdir_tegraflash_rootfs(image):
    """Extracts a tegraflash image and mounts the root filesystem out of it.

    For use with "with", and removes it when it is done.
    """
    with tempfile.TemporaryDirectory() as tempdir:
        extracted_tegraflash = os.path.join(tempdir, 'tegraflash')
        os.mkdir(extracted_tegraflash)

        logging.info(f'Extracting original image to {extracted_tegraflash}')
        subprocess.run([
            "tar",
            "xf",
            image,
            "-C",
            extracted_tegraflash,
        ],
                       check=True)

        # meta-tvs names the root filesystem after its type: .xfs when the
        # build creates the xfs image itself, .ext4 from to_xfs.py and earlier.
        for name in ('demo-image-base.xfs', 'demo-image-base.ext4'):
            rootfs = os.path.join(extracted_tegraflash, name)
            if os.path.exists(rootfs):
                break
        yield rootfs


@contextlib.contextmanager
def scoped_tmpdir_tarball(image):
    """Extracts a tegraflash image and mounts the root filesystem out of it.

    For use with "with", and removes it when it is done.
    """
    with tempfile.TemporaryDirectory() as tempdir:
        logging.info(f'Extracting original image to {tempdir}')
        subprocess.run(
            [
                "tar",
                "xf",
                image,
                "-C",
                tempdir,
                # Device nodes take root to make, and nothing reads them.
                "--exclude=./dev/*",
            ],
            check=True)

        yield tempdir


def check_case_collisions(tarball):
    """Fails if two paths in tarball differ only in case or normalization.

    macOS's filesystem is case-insensitive and normalizes Unicode, so it
    holds only one of them, and Bazel there gets a different sysroot (or, for
    a link to its other spelling, a link to itself).
    """
    listing = subprocess.run(
        ["tar", "-tf", tarball] +
        (["-I", "zstd -d --long=31"] if tarball.endswith(".zst") else []),
        check=True,
        stdout=subprocess.PIPE).stdout.decode("utf-8", "surrogateescape")
    spellings = {}
    for path in listing.splitlines():
        path = path.removeprefix("./").rstrip("/")
        key = unicodedata.normalize("NFD", path).casefold()
        spellings.setdefault(key, set()).add(path)
    collisions = sorted(
        sorted(paths) for paths in spellings.values() if len(paths) > 1)
    if collisions:
        print(
            f"ERROR: {tarball} has paths which differ only in case, which "
            "macOS can't hold both of; leave one of each out:",
            file=sys.stderr)
        for paths in collisions:
            print("  " + "  ".join(paths), file=sys.stderr)
        sys.exit(1)


def fix_sysroot_links(root, trees, allow_dangling, sudo=[]):
    """Makes a sysroot's trees safe for Bazel to take as directory inputs.

    Bazel follows the links inside a directory input, on the host, and
    refuses one which dangles or which reaches anything but files and
    directories.  So this rewrites absolute links, which would point into the
    host, as relative ones, and deletes the links in trees which dangle or
    lead to a special file, like units masked by linking them to /dev/null.
    It fails, before deleting anything, if one is outside of allow_dangling,
    or if a tree holds anything else Bazel refuses: a special file, a link
    out of the sysroot, or a loop.

    Reads root as this user, and changes it with sudo prepended, for a
    sysroot owned by root.
    """
    for dirpath, dirnames, filenames in os.walk(root):
        for name in dirnames + filenames:
            path = os.path.join(dirpath, name)
            if not os.path.islink(path):
                continue
            target = os.readlink(path)
            if not target.startswith("/"):
                continue
            relative = os.path.relpath(os.path.join(root, target.lstrip("/")),
                                       dirpath)
            print(f"{os.path.relpath(path, root)}: {target} -> {relative}",
                  file=sys.stderr)
            subprocess.run(sudo + ["ln", "-sfn", relative, path], check=True)

    real_root = os.path.realpath(root)
    # (path through a tree, the link itself), for each link which dangles or
    # leads to a special file.
    dangling = []
    errors = []

    def walk(relative, ancestors):
        full = os.path.join(root, relative)
        for name in sorted(os.listdir(full)):
            child = os.path.join(relative, name)
            path = os.path.join(root, child)
            real = os.path.realpath(path)
            if os.path.commonpath([real, real_root]) != real_root:
                errors.append(f"{child} points out of the sysroot, to {real}")
                continue
            # Delete the link itself, not the path through the tree to it,
            # which another link may lead to.
            link = os.path.join(os.path.realpath(full), name)
            try:
                mode = os.stat(path).st_mode
            except FileNotFoundError:
                dangling.append((child, link))
                continue
            except OSError as e:
                # A link which loops (ELOOP), or leads through a file
                # (ENOTDIR).
                errors.append(f"{child} doesn't resolve: {e.strerror}")
                continue
            if stat.S_ISDIR(mode):
                if real in ancestors:
                    errors.append(f"{child} loops back to {real}")
                else:
                    walk(child, ancestors | {real})
            elif stat.S_ISREG(mode):
                pass
            elif os.path.islink(path):
                dangling.append((child, link))
            else:
                errors.append(f"{child} is neither a file nor a directory")

    for tree in trees:
        walk(tree, {os.path.realpath(os.path.join(root, tree))})

    for path, _ in dangling:
        if not any(
                os.path.commonpath([path, allowed]) == allowed
                for allowed in allow_dangling):
            errors.append(f"{path} dangles or leads to a special file")
    if errors:
        print("ERROR: Bazel can't take these trees as directories:",
              file=sys.stderr)
        for error in errors:
            print("  " + error, file=sys.stderr)
        sys.exit(1)

    links = sorted(set(link for _, link in dangling))
    for path, link in sorted(set(dangling)):
        print(f"Deleting dangling {path} ({os.path.relpath(link, root)})",
              file=sys.stderr)
    if links:
        subprocess.run(sudo + ["rm", "-f", "--"] + links, check=True)


def check_buildifier():
    """Checks if buildifier is in the path"""
    result = subprocess.run(["which", "buildifier"], stdout=subprocess.PIPE)
    if result.stdout.decode('utf-8') == "":
        return False
    else:
        return True


def check_required_deps(deps):
    """Checks if the provided list of dependencies is installed."""
    missing_deps = []
    for dep in deps:
        result = subprocess.run(["dpkg-query", "-W", "-f='${Status}'", dep],
                                check=True,
                                stdout=subprocess.PIPE)

        if "install ok installed" not in result.stdout.decode('utf-8'):
            missing_deps.append(dep)

    if len(missing_deps) > 0:
        logging.error("Missing dependencies, please install:", file=sys.stderr)
        logging.error("sudo apt-get install",
                      " ".join(missing_deps),
                      file=sys.stderr)
        sys.exit(1)


def target_unescaped(partition, cmd):
    """Runs a command as root with bash -c cmd, ie without escaping."""
    subprocess.run([
        "sudo", "chroot", "--userspec=0:0", partition, "qemu-aarch64-static",
        "/bin/bash", "-c", cmd
    ],
                   check=True)


def target(partition, cmd):
    """Runs a command as root with escaping."""
    target_unescaped(partition, shlex.join([shlex.quote(c) for c in cmd]))


def is_elf_file(filename):
    """
    Checks if the given file is an ELF file by examining its magic number.

    Args:
        filename: The path to the file.

    Returns:
        True if the file is an ELF file, False otherwise.
    """
    with open(filename, 'rb') as f:
        magic_bytes = f.read(4)
        return magic_bytes == b'\x7f\x45\x4c\x46'


def detect_static_library(filepath):
    """
    Autodetects if a given file is a static library on Linux by reading its magic number.

    Args:
        filepath: The path to the file.

    Returns:
        True if the file is a static library, False otherwise.
        Returns None if the file does not exist or an error occurs.
    """
    if not os.path.exists(filepath):
        return None

    try:
        with open(filepath, 'rb') as f:
            # Read the first 8 bytes (the magic number for ar archives)
            magic_number = f.read(8)

            # Check if the magic number matches the ar archive signature
            if magic_number == b'!<arch>\n':  # b' indicates bytes literal
                return True
            else:
                return False

    except OSError:
        logging.error(f"Error reading file: {filepath}")
        return None


def parse_linker_script(script):
    """Parses a GNU linker script to determine the shared libraries included.

    Args:
      script: The linker script as a string.

    Returns:
      A list of shared library names.
    """

    shared_libs = []

    # Normalize the string to handle all kinds of whitespace characters
    script = unicodedata.normalize('NFKC', script)
    script = ' '.join(script.split())

    # Use a more general regex to capture anything within parentheses
    pattern = r'(?:INPUT|GROUP)\s*\(\s*(.+?)\s*\)'
    matches = re.findall(pattern, script)

    for match in matches:
        # Split the match into individual entries, handling AS_NEEDED clauses separately
        entries = re.findall(
            r'(?:AS_NEEDED\s*\(\s*(.+?)\s*\))|([\w\-\/\.]+\.(?:so|a)(?:\.[0-9]+)?|-l\w+)',
            match)
        for entry in entries:
            for lib in entry:
                if lib:
                    # If it's a -l flag, convert it to the corresponding library name
                    if lib.startswith('-l'):
                        # TODO(austin): This should really search for lib*.a, not just blindly match libgcc.
                        # That being said, this is the only use case, so it isn't worth being too generic yet.
                        if lib == '-lgcc':
                            continue
                        library_name = 'lib' + lib[2:] + '.so'
                    else:
                        library_name = lib

                    shared_libs.append(library_name.strip())

    return shared_libs


def read_linker_script(filename):
    """Reads a linker script from a file and returns its content as a string.

    Args:
      filename: The path to the linker script file.

    Returns:
      The content of the linker script as a string.
    """
    try:
        with open(filename, 'r') as f:
            script_content = f.read()
        return script_content
    except FileNotFoundError:
        logging.error(f"Error: Linker script file not found: {filename}")
        return None


class NameVersion:
    """Class representing a package name and optionally a version constraint. """

    def __init__(self, nameversion: str):
        # We are processing package names here like:
        #   python3:any
        #   python3-markdown (= 3.4.1-2)
        if '(' in nameversion:
            s = nameversion.split(' (')
            self.name = s[0].strip()

            v = s[1][:-1].split(' ')

            self.operator = v[0]
            self.version = v[1]
        else:
            self.name = nameversion.strip()
            self.operator = None
            self.version = None

        # Rip off :amd64 or :aarch64 from the name if it is here.
        if ':' in self.name:
            self.name = self.name.split(':')[0]

    def matches(self, other: NameVersion) -> bool:
        """If self meets the requirements defined by other."""
        if other.name != self.name:
            return False

        if other.operator is None:
            return True

        # libz1 is special and doesn't have a version...  Don't stress it for now until we learn why.
        if self.operator is None and self.name == 'libz1':
            return True

        vc = apt_pkg.version_compare(self.version, other.version)
        if vc < 0:
            return other.operator in ('<=', '<<')
        elif vc == 0:
            return other.operator in ('=', '>=', '<=')
        elif vc > 0:
            return other.operator in ('>=', '>>')

    def __repr__(self) -> str:
        if self.operator is not None:
            return f"NameVersion({self.name} ({self.operator} {self.version}))"
        else:
            return f"NameVersion({self.name})"


class Package:
    """Class representing a deian package."""

    def __init__(self, name: str, provides: str, version: str, depends: str,
                 files: list[str]):
        self.name = NameVersion(f"{name} (= {version})")

        self.provides = [self.name]

        if provides:
            for package_and_version in provides.split(","):
                self.provides.append(NameVersion(package_and_version))

        self.depends = []
        if depends:
            for package_and_version in depends.split(", "):
                if ' | ' in package_and_version:
                    oneof = []
                    for oneof_package_and_version in package_and_version.split(
                            ' | '):
                        oneof.append(NameVersion(oneof_package_and_version))
                    self.depends.append(oneof)
                else:
                    self.depends.append([NameVersion(package_and_version)])

        self.files = files

    def update_filetypes(self, directories: set[str], symlinks: dict[str,
                                                                     str]):
        if hasattr(self, 'directories') or hasattr(self, 'symlinks'):
            return

        self.directories = []
        self.symlinks = dict()
        files = []
        for f in self.files:
            if f in directories:
                if f not in self.directories:
                    self.directories.append(f)
            elif f in symlinks:
                self.symlinks[f] = symlinks[f]
            else:
                files.append(f)

        self.files = files

    def matches(self, other: NameVersion) -> bool:
        """If self meets the requirements defined by other."""
        return any(p.matches(other) for p in self.provides)

    def resolved_depends(self, packages: dict[Package]) -> list[Package]:
        result = set()

        # The dependencies are lists of lists of dependencies.  At least one
        # element from each inner list needs to match for it to be valid.  Most
        # of the dependencies are going to be a single element list.
        for p_or_list in self.depends:
            resolved_set = set()
            for oneof_package in p_or_list:
                if oneof_package.name not in packages:
                    continue

                resolved_oneof_package = packages[oneof_package.name]
                if resolved_oneof_package.matches(oneof_package):
                    resolved_set.add(resolved_oneof_package)

            if len(resolved_set) == 0:
                raise RuntimeError(
                    f"Failed to find dependencies for {p_or_list}: {repr(self)}"
                )

            result.update(resolved_set)

        return sorted(list(result), key=lambda x: x.name.name)

    def headers(self) -> list[str]:
        return [h for h in self.files if h.startswith('/usr/include')]

    def objects(self) -> list[str]:
        result = []
        for file in self.files:
            if not file.startswith('/usr'):
                continue

            # Gotta love GDB extensions ...libc.so....py.  Ignore them.
            if file.endswith('.py'):
                continue

            # We want to find things like libfoo.so.1.2.3.4.5.  The .so needs to be last.
            opath = file
            found_so = False
            while True:
                opath, ext = os.path.splitext(opath)
                if ext == '':
                    break
                elif ext == '.so':
                    found_so = True

            if found_so:
                result.append(file)

        return sorted(result)

    def __repr__(self) -> str:
        return f"{{ {repr(self.provides[0])}, \"provides\": {repr(self.provides[1:])}, \"depends\": {repr(self.depends)} }}"


class PkgConfig:
    """Represents a pkg-config file for a library."""

    def __init__(self, contents, package, filename):
        # The pkgconfig file format lets you specify variables and the expand
        # them into the various fields.  These are in the form
        #   asdf=15234
        self.variables = dict()

        self.package = package
        self.libs = []
        self.cflags = []
        self.requires = []
        for line in contents.split('\n'):
            line = line.strip()
            # Parse everything so we learn if a new field shows up we don't
            # know how to parse.
            if line == '':
                pass
            elif line[0] == '#':
                pass
            elif line.startswith('Name:'):
                self.name = self.expand(line.removeprefix('Name:').strip())
            elif line.startswith('Description:'):
                self.description = self.expand(
                    line.removeprefix('Description:').strip())
            elif line.startswith('Url:'):
                pass
            elif line.startswith('Version:'):
                self.version = self.expand(
                    line.removeprefix('Version:').strip())
            elif line.startswith('Libs:'):
                self.libs = self.expand(
                    line.removeprefix('Libs:').strip()).split()
            elif line.startswith('Cflags:'):
                self.cflags = self.expand(
                    line.removeprefix('Cflags:').strip()).split()
            elif line.startswith('URL:'):
                pass
            elif line.startswith('Cflags.private:'):
                pass
            elif line.startswith('Libs.Private:'):
                pass
            elif line.startswith('Requires:'):
                # Parse a Requires line of the form:
                # Requires: glib-2.0 >= 2.56.0, gobject-2.0
                self.requires += [
                    f.split()[0] for f in self.expand(
                        line.removeprefix('Requires:').strip()).split(',') if f
                ]
            elif line.startswith('Requires.private:'):
                # Parse a Requires.private line of the form:
                # Requires.private: gmodule-2.0
                self.requires += [
                    f.split()[0] for f in self.expand(
                        line.removeprefix('Requires.private:').strip()).split(
                            ',') if f
                ]
            elif line.startswith('Libs.private:'):
                pass
            elif line.startswith('Conflicts:'):
                pass
            elif line.startswith(('License:', 'Maintainer:', 'Copyright:')):
                pass
            elif re.match('^[-a-zA-Z_0-9]* *=.*$', line):
                split_line = re.split(' *= *', line)
                self.variables[split_line[0]] = self.expand(split_line[1])
            else:
                raise ValueError('Unknown line in pkgconfig file ' + filename +
                                 ": " + repr(line))

        if self.name is None:
            raise RuntimeError("Failed to find Name.")

    def expand(self, line: str) -> str:
        """ Expands a string with variable expansions in it like bash (${foo}). """
        for var in self.variables:
            line = line.replace('${' + var + '}', self.variables[var])
        return line


class Filesystem:
    """Represents a full root filesystem of packages, libraries, and pkgconf."""

    def __init__(self, partition, sudo_bash):
        self.partition = partition

        # Ask ld for the shared library search paths and use those.
        searchdir_output = subprocess.run(
            sudo_bash + ["-c", 'ld --verbose | grep SEARCH_DIR'],
            check=True,
            stdout=subprocess.PIPE)
        self.library_search_path = searchdir_output.stdout.decode(
            'utf-8').strip().replace('SEARCH_DIR("=', '').replace('");',
                                                                  '').split()
        logging.info(self.library_search_path)

        # Now, pull out the packages installed and their dependency tree.
        result = subprocess.run(sudo_bash + [
            "-c",
            "dpkg-query -W -f='Version: ${Version}\nPackage: ${Package}\nProvides: ${Provides}\nDepends: ${Depends}\n${db-fsys:Files}--\n'"
        ],
                                check=True,
                                stdout=subprocess.PIPE)

        # Mapping from all package names (str) to their corresponding Package
        # objects for that package.
        self.packages = dict()

        package_in_progress = {'files': []}
        files = set()
        for line in result.stdout.decode('utf-8').strip().split('\n'):
            if line == '--':
                # We found the end of line deliminator, save the package and
                # clear everything out.
                new_package = Package(package_in_progress['Package'],
                                      package_in_progress['Provides'],
                                      package_in_progress['Version'],
                                      package_in_progress['Depends'],
                                      package_in_progress['files'])

                for provides in new_package.provides:
                    self.packages[provides.name] = new_package

                # Wipe everything so we detect if any fields are missing.
                package_in_progress = {'files': []}
            elif line.startswith("Version: "):
                package_in_progress['Version'] = line.removeprefix("Version: ")
            elif line.startswith("Package: "):
                package_in_progress['Package'] = line.removeprefix("Package: ")
            elif line.startswith("Provides: "):
                package_in_progress['Provides'] = line.removeprefix(
                    "Provides: ")
            elif line.startswith("Depends: "):
                package_in_progress['Depends'] = line.removeprefix("Depends: ")
            else:
                assert (line.startswith(' '))
                f = line.removeprefix(' ')
                if f not in [
                        # NVIDIA seems to muck up the redirects for these libraries.  Ignore them.
                        '/usr/lib/x86_64-linux-gnu/libEGL.so.1.1.0',
                        '/usr/lib/x86_64-linux-gnu/libGL.so.1.7.0',
                        '/usr/lib/x86_64-linux-gnu/libGLESv1_CM.so.1.2.0',
                        '/usr/lib/x86_64-linux-gnu/libGLESv2.so.2.1.0',
                        # This doesn't render well into bazel.
                        # And it isn't useful enough to be worth fighting.
                        '/lib/systemd/system/system-systemd\\x2dcryptsetup.slice',
                ]:
                    package_in_progress['files'].append(f)
                    files.add(f)

        self.directories = set()
        self.symlinks = dict()

        for root, walked_dirs, walked_files in os.walk(self.partition):
            for entry in walked_files + walked_dirs:
                full_target = os.path.join(root, entry)
                if pathlib.Path(full_target).is_symlink():
                    target = full_target.removeprefix(self.partition)
                    self.symlinks[target] = os.readlink(full_target)

        for file in files:
            full_target = f"{self.partition}/{file}"
            try:
                if pathlib.Path(full_target).is_symlink():
                    self.symlinks[file] = os.readlink(full_target)

                if pathlib.Path(full_target).is_dir():
                    self.directories.add(file)
            except PermissionError:
                # Assume it is a file...
                logging.error("Failed to read", file, file=sys.stderr)
                pass

            # Directories are all the things before the last /
            for parent in pathlib.Path(file).parents:
                self.directories.add(str(parent))

        # Packaged files the image leaves out (the generators delete some,
        # such as usr/src) aren't there to find, and Bazel can't
        # name a file with a ':' in it (Perl's man pages, Dpkg::Arch.3perl.gz).
        for package in self.packages.values():
            package.files = [
                f for f in package.files
                if ':' not in f and os.path.lexists(f"{self.partition}/{f}")
            ]

        # Now, populate self.files with a mapping from each file to the owning
        # package so we can do file ownership lookups.
        visited = set()
        self.files = dict()
        for package in self.packages.values():
            if package in visited:
                continue
            visited.add(package)

            for f in package.files:
                if f in self.directories:
                    continue

                if f in self.files:
                    logging.warning("Duplicate file",
                                    repr(f),
                                    ' current',
                                    package,
                                    ' already',
                                    self.files[f],
                                    file=sys.stderr)
                    if not f.startswith('/usr/share'):
                        assert (f not in self.files)
                self.files[f] = package

        # For each package, update the file list to track dependencies and symlinks correctly.
        for p in self.packages.values():
            p.update_filetypes(self.directories, self.symlinks)

        # Print out all the libraries and where they live as known to ldconfig
        result = subprocess.run(
            [
                '/usr/sbin/ldconfig', '-C',
                f'{self.partition}/etc/ld.so.cache', '-p'
            ],
            check=True,
            stdout=subprocess.PIPE,
        )

        self.ldconfig_cache = dict()
        for line in result.stdout.decode('utf-8').split('\n'):
            if line.startswith('\t'):
                logging.vlog(1, line)
                split_line = re.split(' \\(libc6,(AArch64|x86-64)\\) => ',
                                      line.strip())
                self.ldconfig_cache[split_line[0]] = split_line[2]

        self.pkgcfg = dict()
        for pkgconfig in [
                '/usr/local/lib/aarch64-linux-gnu/pkgconfig',
                '/usr/lib/x86_64-linux-gnu/pkgconfig',
                '/usr/local/lib/pkgconfig',
                '/usr/local/share/pkgconfig',
                '/usr/lib/aarch64-linux-gnu/pkgconfig',
                '/usr/lib/pkgconfig',
                '/usr/share/pkgconfig',
        ]:
            candidate_folder = f"{self.partition}/{pkgconfig}"
            if not os.path.exists(candidate_folder):
                continue

            for f in os.listdir(candidate_folder):
                full_filename = f"{candidate_folder}/{f}"
                if pathlib.Path(full_filename).is_dir():
                    continue
                if not f.endswith('.pc'):
                    continue

                package_name = f.removesuffix('.pc')

                with open(f"{candidate_folder}/{f}", "r") as file:
                    self.pkgcfg[package_name] = PkgConfig(
                        file.read(), self.files[f'{pkgconfig}/{f}'],
                        f"{candidate_folder}/{f}")

    def drop_deleted_files(self):
        """Drops the packages' files deleted since the filesystem was read."""
        for package in set(self.packages.values()):
            package.files = [
                f for f in package.files
                if os.path.lexists(f"{self.partition}/{f}")
            ]
            package.symlinks = {
                f: target
                for f, target in package.symlinks.items()
                if os.path.lexists(f"{self.partition}/{f}")
            }

    def resolve_symlink(self, path: str) -> str:
        """ Implements symlink resolution using self.symlinks. """
        # Only need to support absolute links since we don't have a concept of cwd.

        # Implements the symlink algorithm in
        # https://android.googlesource.com/platform/bionic.git/+/android-4.0.1_r1/libc/bionic/realpath.c
        assert (path[0] == '/')

        left = path.split('/')[1:]
        logging.vlog(2, '  start: %s', left)

        if len(path) == 0:
            return path

        resolved = ['']

        while len(left) > 0:
            if left[0] == '.':
                left = left[1:]
                logging.vlog(2, '  .: %s %s', resolved, left)
            elif left[0] == '..':
                assert (len(resolved) >= 1)
                resolved = resolved[:-1]
                left = left[1:]
                logging.vlog(2, '  ..: %s %s', resolved, left)
            else:
                resolved.append(left[0])
                merged = '/'.join(resolved)
                if merged in self.symlinks:
                    symlink = self.symlinks[merged]
                    # Absolute symlink, blow away the previously accumulated path
                    if symlink[0] == '/':
                        resolved = ['']
                        left = symlink[1:].split('/') + left[1:]
                        logging.vlog(2, '  /: %s %s', resolved, left)
                    else:
                        # Relative symlink, replace the symlink name in the path with the newly found target.
                        resolved = resolved[:-1]
                        left = symlink.split('/') + left[1:]
                        logging.vlog(2, '  relative: %s %s', resolved, left)
                else:
                    left = left[1:]

        return '/'.join(resolved)

    def exists(self, path: str) -> bool:
        if path in self.files or path in self.symlinks or path in self.directories:
            return True
        return False

    def resolve_object(self,
                       obj: str,
                       requesting_obj: str | None = None,
                       runpaths: list[str] = []) -> str:
        if obj in self.ldconfig_cache:
            logging.debug(f'in cache {obj}, -> {self.ldconfig_cache[obj]}')
            return self.ldconfig_cache[obj]
        elif requesting_obj is not None:
            to_search = os.path.join(os.path.split(requesting_obj)[0], obj)
            if self.exists(to_search):
                return to_search

        for rpath in runpaths:
            to_search = os.path.join(rpath, obj)
            if self.exists(to_search):
                return to_search

        for lpath in self.library_search_path:
            to_search = os.path.join(lpath, obj)
            logging.vlog(1, 'Looking for %s', to_search)
            if self.exists(to_search):
                return to_search

        raise FileNotFoundError(obj)

    def filesystem_path(self, obj: str):
        return f'{self.partition}/{obj}'

    @functools.cache
    def object_dependencies(
            self, obj: str) -> tuple[list[str], str | None, list[str]]:
        # Step 1: is it a shared library?
        filename = self.filesystem_path(obj)
        soname = os.path.basename(obj)
        if not is_elf_file(filename):
            logging.vlog(1, 'Non elf file %s', filename)
            if detect_static_library(filename):
                return [], None, []

            result = parse_linker_script(
                read_linker_script(filename)), None, []
            logging.vlog(1, 'Parsed %s to contain %s', filename, result)
            return result

        result = subprocess.run(
            ['objdump', '-p', filename],
            check=True,
            stdout=subprocess.PIPE,
        )

        # Part of the example output.  We only want NEEDED from the dynamic section.
        #
        #    RELRO off    0x0000000000128af0 vaddr 0x0000000000128af0 paddr 0x0000000000128af0 align 2**0
        #          filesz 0x0000000000003510 memsz 0x0000000000003510 flags r--
        #
        # Dynamic Section:
        #   NEEDED               libtinfo.so.6
        #   NEEDED               libc.so.6
        #   RUNPATH              /usr/lib/x86_64-linux-gnu/systemd
        #   INIT                 0x000000000002f000
        #   FINI                 0x00000000000efb94

        deps = []
        runpaths = []
        for line in result.stdout.decode('utf-8').split('\n'):
            if 'NEEDED' in line:
                deps.append(line.strip().split()[1])
            elif 'SONAME' in line:
                soname = line.strip().split()[1]
            elif 'RUNPATH' in line:
                runpaths.append(line.strip().split()[1])

        return deps, soname, runpaths


def write_registry_overlay(module_dir, contents):
    """Writes a registry module's overlay and updates its hash in source.json."""
    module_dir = pathlib.Path(module_dir)
    overlay = module_dir / "overlay" / "BUILD.bazel"
    overlay.write_text(contents)
    subprocess.run(["buildifier", str(overlay)], check=True)

    digest = hashlib.sha256(overlay.read_bytes()).digest()
    source_json = module_dir / "source.json"
    source = json.loads(source_json.read_text())
    source["overlay"]["BUILD.bazel"] = "sha256-" + base64.b64encode(
        digest).decode()
    source_json.write_text(json.dumps(source, indent=4) + "\n")


def _dependency_loops(deps):
    """Returns the sets of packages in deps which depend on each other in a loop.

    deps maps each package name to the names it depends on.  This is Tarjan's
    strongly connected components algorithm, keeping only the components with
    more than one package.
    """
    index = {}
    lowlink = {}
    stack = []
    on_stack = set()
    loops = []

    def visit(name):
        index[name] = len(index)
        lowlink[name] = index[name]
        stack.append(name)
        on_stack.add(name)
        for d in deps.get(name, []):
            if d not in index:
                visit(d)
                lowlink[name] = min(lowlink[name], lowlink[d])
            elif d in on_stack:
                lowlink[name] = min(lowlink[name], index[d])
        if lowlink[name] == index[name]:
            component = set()
            while True:
                d = stack.pop()
                on_stack.remove(d)
                component.add(d)
                if d == name:
                    break
            if len(component) > 1:
                loops.append(component)

    for name in sorted(deps):
        if name not in index:
            visit(name)
    return loops


def generate_build_file(filesystem, packages_to_eval, template_filename):
    # Now, we want to figure out what the dependencies of each of the packages are.
    # Generate the dependency tree starting from an initial list of packages.
    # Then, figure out how to link the .so's in.

    # Recursively walk the tree using dijkstra's algorithm to generate targets
    # for each set of headers.
    print('Walking tree for', [p.name.name for p in packages_to_eval],
          file=sys.stderr)

    rules = []
    objs_to_eval = []

    # Headers, files and dependencies of each package, by name.
    package_hdrs = {}
    package_files = {}
    package_deps = {}

    # Set of packages already generated in case our graph hits a package
    # multiple times.
    packages_visited_set = set()
    while packages_to_eval:
        next_package = packages_to_eval.pop()
        if next_package in packages_visited_set:
            continue
        packages_visited_set.add(next_package)

        hdrs = next_package.headers()
        objects = next_package.objects()

        deps = []
        for p in next_package.resolved_depends(filesystem.packages):
            if p not in packages_visited_set:
                packages_to_eval.append(p)

            # These two form a circular dependency...
            # Don't add them since libc6 has no headers in it.
            if next_package.name.name == 'libgcc-s1' and p.name.name == 'libc6':
                continue
            # Another circular dependency.  Break any one of the links, it doesn't matter.
            if next_package.name.name == 'dmsetup' and p.name.name == 'libdevmapper1.02.1':
                continue

            deps.append(p.name.name)

        logging.vlog(1, 'For package %s, found objects %s', next_package.name,
                     objects)
        if objects:
            objs_to_eval += objects

        name = next_package.name.name
        package_hdrs[name] = hdrs
        package_files[name] = next_package.files + list(
            next_package.symlinks.keys())
        package_deps[name] = deps

    # Packages can depend on each other in a loop (libgbm1 and
    # libnvidia-egl-gbm1, for instance), which Bazel doesn't allow.  Give each
    # package in a loop the headers and files of the whole loop, and the
    # dependencies the loop has on packages outside it.
    for loop in _dependency_loops(package_deps):
        logging.warning('Merging packages which depend on each other: %s',
                        sorted(loop))
        hdrs = sorted(set(h for name in loop for h in package_hdrs[name]))
        files = sorted(set(f for name in loop for f in package_files[name]))
        deps = sorted(
            set(d for name in loop for d in package_deps[name]
                if d not in loop))
        for name in loop:
            package_hdrs[name] = hdrs
            package_files[name] = files
            package_deps[name] = deps

    for name in package_deps:
        hdrs = sorted(package_hdrs[name])
        deps = sorted(package_deps[name])
        hdrs = [f'        "{h[1:]}",\n' for h in hdrs]
        hdrs_files = ''.join(hdrs)
        deps_joined = ''.join([f'        ":{d}-headers",\n' for d in deps])

        filegroup_srcs = ''.join(
            [f'        "{f[1:]}",\n' for f in package_files[name]] +
            [f'        ":{d}-filegroup",\n' for d in deps])

        rules.append(
            f'filegroup(\n    name = "{name}-filegroup",\n    srcs = [\n{filegroup_srcs}    ],\n    visibility = ["//visibility:public"],\n)'
        )
        rules.append(
            f'cc_library(\n    name = "{name}-headers",\n    hdrs = [\n{hdrs_files}    ],\n    visibility = ["//visibility:public"],\n    deps = [\n{deps_joined}    ],\n)'
        )

    obj_set = set()
    while objs_to_eval:
        obj = objs_to_eval.pop()
        if obj in obj_set:
            continue
        obj_set.add(obj)

        deps, soname, runpaths = filesystem.object_dependencies(obj)
        resolved_deps = []
        for d in deps:
            resolved_obj = filesystem.resolve_symlink(
                filesystem.resolve_object(d,
                                          requesting_obj=obj,
                                          runpaths=runpaths))
            resolved_deps.append(resolved_obj)
            if resolved_obj not in obj_set:
                objs_to_eval.append(resolved_obj)
            logging.vlog(2, '%s -> soname %s %s', obj, soname, resolved_obj)

        resolved_deps.sort()

        # Name it after the fully resolved name of the object.  This is unambiguous.
        rule_name = obj[1:].replace('/', '_')

        rule_deps = ''.join([
            '        ":{}-lib",\n'.format(d[1:].replace('/', '_'))
            # libc6 is a bit aggressive to link against...  And breaks aos's malloc hooks.
            for d in resolved_deps
            if not d.endswith('/libc.so.6') and not d.endswith('/libm.so.6')
            # Shared libraries should not be linked to the dynamic linker.
            and not os.path.basename(d).startswith('ld-linux')
        ])

        # We want to include the canonical name for a library.  This is what
        # other shared libraries and the linker will refer to it by.
        try:
            # We got a None soname when a static library comes through.  The
            # only one I've seen so far is libc_nonshared.a, which we want to ignore.
            if soname is not None:
                canonical_obj = filesystem.resolve_object(
                    soname, requesting_obj=obj, runpaths=runpaths)[1:]
                srcs = f"\n    srcs = [\"{canonical_obj}\"],"
            else:
                logging.warning('No soname for %s', obj)
                srcs = ""

            rules.append(
                f'cc_library(\n    name = "{rule_name}-lib",{srcs}\n    deps = [\n{rule_deps}    ],\n)'
            )
        except FileNotFoundError as e:
            # soname is busted.
            logging.warning('SONAME of %s for %s is not resolvable, ignoring',
                            soname, obj)
            rules.append(
                f'# SONAME of {soname} for {obj} is not resolvable, ignoring')

    standard_includes = set()
    standard_includes.add('/usr/include')
    standard_includes.add('/usr/include/aarch64-linux-gnu')
    standard_includes.add('/usr/include/x86-64-linux-gnu')
    for pkg in filesystem.pkgcfg:
        try:
            contents = filesystem.pkgcfg[pkg]
            resolved_libraries = [
                filesystem.resolve_symlink(
                    filesystem.resolve_object('lib' + f.removeprefix('-l') +
                                              '.so')) for f in contents.libs
                if f.startswith('-l')
            ]

            includes = []
            for flag in contents.cflags:
                if flag.startswith('-I/') and flag.removeprefix(
                        '-I') not in standard_includes:
                    includes.append(flag.removeprefix('-I/'))

            rule_deps = ''.join(
                sorted([
                    '        ":' + l[1:].replace('/', '_') + '-lib",\n'
                    for l in resolved_libraries
                ] + [f'        ":{contents.package.name.name}-headers",\n'] +
                       [f'        ":{dep}",\n' for dep in contents.requires]))
            includes.sort()
            if len(includes) > 0:
                includes_string = '    includes = ["' + '", "'.join(
                    includes) + '"],\n'
            else:
                includes_string = ''
            rules.append(
                f'# pkgconf -> {pkg}\ncc_library(\n    name = "{pkg}",\n{includes_string}    visibility = ["//visibility:public"],\n    deps = [\n{rule_deps}    ],\n)'
            )
            # Look up which package this is from to include the headers
            # Depend on all the libraries
            # Parse -I -> includes
        except FileNotFoundError as e:
            logging.warning('Failed to instantiate package %s %s', repr(pkg),
                            e)
            pass

    with open(template_filename, "r") as file:
        template = jinja2.Template(file.read())

    # Each string in the list is a fully contained rule.  Sort them so we get determinism when
    # re-generating to minimize git diffs.
    rules.sort()
    substitutions = {
        "RULES": '\n\n'.join(rules),
    }

    return template.render(substitutions)
