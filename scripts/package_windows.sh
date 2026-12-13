#!/usr/bin/env bash
# Build the Windows x64 distribution on x86_64 Linux using the Windows packager.
set -euo pipefail

if [[ $(uname -sm) != "Linux x86_64" ]]; then
    echo "Run this script on x86_64 Linux." >&2
    exit 1
fi

repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
manifest="$repo/scripts/windows-linux.sha256"
cache="$repo/build/windows-linux"
mkdir -p "$cache" "$repo/dist"
exec 8>"$cache/package.lock"
flock 8

# A separate cache per manifest keeps binaries, Wine state and CMake in sync.
key=$(sha256sum <"$manifest")
tools="$cache/${key%% *}"
if [[ ! -d "$tools" ]]; then
    stage=$(mktemp -d "$cache/setup.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    mkdir "$stage/downloads"
    echo "Downloading the Windows toolchain and verifying SHA-256 checksums..."
    xargs -n 2 -P 5 bash -ec '
        url=$3
        file="$1/downloads/${url##*/}"
        if ! curl -fsSL --retry 2 "$url" -o "$file"; then
            [[ $url == https://geo.mirror.pkgbuild.com/*/wine-* ]] || exit 1
            curl -fsSL --retry 2 "https://archive.archlinux.org/packages/w/wine/${url##*/}" -o "$file"
        fi
        printf "%s  %s\n" "$2" "$file" | sha256sum --check --quiet -
    ' fetch "$stage" <"$manifest"

    mkdir "$stage/pwsh"
    bsdtar -xf "$stage"/downloads/wine-*.pkg.tar.zst -C "$stage" usr
    bsdtar -xOf "$stage"/downloads/powershell_*.deb 'data.tar.*' | bsdtar -xf - -C "$stage/pwsh"
    for package in "$stage"/downloads/mingw-*.pkg.tar.zst; do
        bsdtar -xf "$package" -C "$stage" --exclude '.*'
    done
    rm -rf -- "$stage/downloads"
    mv -- "$stage" "$tools"
    trap - EXIT
fi

# The Windows packager runs Linux PowerShell and invokes Windows CMake via Wine.
mkdir -p "$tools"/{home,bin,build,wineprefix}
cat >"$tools/bin/cmake" <<'EOF'
#!/bin/bash
exec wine 'Z:\tools\ucrt64\bin\cmake.exe' "$@"
EOF
chmod +x "$tools/bin/cmake"

# Wine processes outside the private PID namespace are invisible to Get-Process.
if pgrep -ix 'pathrefine[.]exe' >/dev/null; then
    echo "Close the Windows PathRefine application before packaging." >&2
    exit 1
fi
for data in config.json profiles gcodes; do
    if [[ -e "$repo/dist/PathRefine/$data" ]]; then
        echo "Move user data out of dist/PathRefine before packaging: $data" >&2
        exit 1
    fi
done

bwrap --die-with-parent --unshare-net --unshare-pid --clearenv \
    --ro-bind /usr /usr --ro-bind /etc /etc --symlink usr/bin /bin --symlink usr/bin /sbin \
    --symlink usr/lib /lib --symlink usr/lib /lib64 \
    --dev /dev --proc /proc --ro-bind /sys /sys --tmpfs /tmp --tmpfs /run \
    --ro-bind "$repo" /work --bind "$tools" /tools --bind "$tools/build" /work/build \
    --bind "$repo/dist" /work/dist --chdir /work \
    --setenv PATH /tools/bin:/tools/pwsh/opt/microsoft/powershell/7:/tools/usr/bin:/usr/bin \
    --setenv HOME /tools/home --setenv WINEPREFIX /tools/wineprefix --setenv WINEDEBUG -all \
    --setenv WINEPATH 'Z:\tools\ucrt64\bin' --setenv WINEDLLOVERRIDES 'mscoree,mshtml=' \
    --setenv XDG_RUNTIME_DIR /run --setenv LANG C.UTF-8 \
    --setenv POWERSHELL_TELEMETRY_OPTOUT 1 --setenv POWERSHELL_UPDATECHECK Off \
    bash -ec '
        wineserver -p300
        trap "wineserver -k || true" EXIT
        pwsh -NoLogo -NoProfile -NonInteractive -File scripts/package_windows.ps1
    '

version=$(tr -d '\r\n' <"$tools/build/release/pathrefine-version.txt")
echo "Windows ZIP available in $repo/dist/PathRefine-$version-Windows-x64.zip"
