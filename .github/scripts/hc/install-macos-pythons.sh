#!/bin/bash
# .github/scripts/hc/install-macos-pythons.sh
#
# The CPythons cibuildwheel builds macOS wheels against, for a self-hosted
# Mac runner. On a CI runner cibuildwheel installs any it is missing itself,
# with sudo and python.org's default choices, and those link python3, pip3
# and the rest into /usr/local/bin, over Homebrew's on an Intel Mac. Install
# them once with this instead, which leaves /usr/local/bin and the shell
# profiles alone; cibuildwheel then finds each installed and installs
# nothing.
#
#   install-macos-pythons.sh           install the missing ones (sudo)
#   install-macos-pythons.sh --check   only report; non-zero if any is missing
#
# The versions and installers are the ones cibuildwheel 3.4.0 pins
# (cibuildwheel/resources/build-platforms.toml). cibuildwheel looks for the
# package org.python.Python.PythonFramework-<major.minor>, so a newer point
# release of the same minor version also satisfies it; when the workflow
# moves to a cibuildwheel that adds a minor version, add it here.
#
# Bash 3.2 (macOS's own): no associative arrays.

set -euo pipefail

PYTHONS="
3.8  https://www.python.org/ftp/python/3.8.10/python-3.8.10-macosx10.9.pkg
3.9  https://www.python.org/ftp/python/3.9.13/python-3.9.13-macos11.pkg
3.10 https://www.python.org/ftp/python/3.10.11/python-3.10.11-macos11.pkg
3.11 https://www.python.org/ftp/python/3.11.9/python-3.11.9-macos11.pkg
3.12 https://www.python.org/ftp/python/3.12.10/python-3.12.10-macos11.pkg
3.13 https://www.python.org/ftp/python/3.13.12/python-3.13.12-macos11.pkg
3.14 https://www.python.org/ftp/python/3.14.3/python-3.14.3-macos11.pkg
"

check_only=false
case "${1:-}" in
    --check) check_only=true ;;
    "") ;;
    *) echo "usage: $0 [--check]" >&2; exit 2 ;;
esac

[ "$(uname -s)" = Darwin ] || { echo "macOS only" >&2; exit 2; }

installed() { pkgutil --pkgs | grep -qx "org.python.Python.PythonFramework-$1"; }

missing=""
while read -r ver url; do
    [ -n "$ver" ] || continue
    if installed "$ver"; then
        echo "  ok       CPython $ver"
    else
        echo "  missing  CPython $ver"
        missing="$missing $ver"
    fi
done <<EOF
$PYTHONS
EOF

if [ -z "$missing" ]; then
    echo "every CPython cibuildwheel needs is installed"
    exit 0
fi
if $check_only; then
    echo "::error::CPython$missing not installed on this Mac; run .github/scripts/hc/install-macos-pythons.sh on it once (cibuildwheel would otherwise install them over Homebrew's /usr/local/bin links)"
    exit 1
fi

before=$(readlink /usr/local/bin/python3 2>/dev/null || echo "(none)")
cache="${XDG_CACHE_HOME:-$HOME/Library/Caches}/hc-cpython-installers"
mkdir -p "$cache"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

while read -r ver url; do
    [ -n "$ver" ] || continue
    case " $missing " in *" $ver "*) ;; *) continue ;; esac
    pkg="$cache/${url##*/}"
    if [ ! -s "$pkg" ]; then
        echo "== downloading ${url##*/}"
        curl --fail --location --retry 3 ${HC_LIMIT_RATE:+--limit-rate "$HC_LIMIT_RATE"} -o "$pkg.part" "$url"
        # A download that is an HTML page is an error page, not a package.
        if head -c 64 "$pkg.part" | grep -qi '<html\|<!doctype'; then
            echo "$url returned a web page, not a package" >&2; exit 1
        fi
        mv "$pkg.part" "$pkg"
    fi
    # Every choice as the package ships it, then the links into
    # /usr/local/bin and the shell-profile edits switched off. Refuse to go
    # on if either choice is not there under the expected name.
    choices="$work/choices-$ver.plist"
    installer -showChoiceChangesXML -pkg "$pkg" > "$choices"
    for c in UnixTools ProfileChanges; do
        grep -q "org.python.Python.Python$c-$ver<" "$choices" || {
            echo "no choice org.python.Python.Python$c-$ver in ${pkg##*/}; not installing" >&2; exit 1; }
    done
    off="$work/off-$ver.plist"
    cat > "$off" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<array>
  <dict>
    <key>attributeSetting</key><integer>0</integer>
    <key>choiceAttribute</key><string>selected</string>
    <key>choiceIdentifier</key><string>org.python.Python.PythonUnixTools-$ver</string>
  </dict>
  <dict>
    <key>attributeSetting</key><integer>0</integer>
    <key>choiceAttribute</key><string>selected</string>
    <key>choiceIdentifier</key><string>org.python.Python.PythonProfileChanges-$ver</string>
  </dict>
</array>
</plist>
PLIST
    echo "== installing CPython $ver (no /usr/local/bin links, no profile changes)"
    sudo installer -pkg "$pkg" -applyChoiceChangesXML "$off" -target /
    py="/Library/Frameworks/Python.framework/Versions/$ver/bin/python$ver"
    "$py" -m ensurepip --upgrade >/dev/null
    # python.org's Pythons carry no CA certificates; this is what the
    # installer's "Install Certificates.command" and cibuildwheel both do.
    cmd="/Applications/Python $ver/Install Certificates.command"
    if [ -x "$cmd" ]; then "$cmd" >/dev/null; fi
    installed "$ver" || { echo "CPython $ver did not register as installed" >&2; exit 1; }
done <<EOF
$PYTHONS
EOF

after=$(readlink /usr/local/bin/python3 2>/dev/null || echo "(none)")
echo "/usr/local/bin/python3: before $before, after $after"
[ "$before" = "$after" ] || { echo "/usr/local/bin/python3 changed" >&2; exit 1; }
echo "done"
