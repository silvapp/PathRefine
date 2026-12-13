#!/usr/bin/env bash
# Run in the Debian builder after linuxdeploy has copied the Qt plugins.
set -euo pipefail

repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
usr=$1/usr
lib=/usr/lib/x86_64-linux-gnu
notices=$usr/share/licenses/PathRefine
index=$notices/THIRD_PARTY.md

# Debian copyright files reference the unabridged texts by these paths.
cp -RL /usr/share/common-licenses "$usr/share/"
mkdir -p "$notices/qt-sbom" "$notices/appimage"
cp "$lib"/qt6/sbom/{qtbase,qtsvg}-*.spdx "$notices/qt-sbom/"
cp "$repo"/resources/licenses/appimage/{runtime-LICENSE,musl-COPYRIGHT,libfuse-LICENSE,squashfuse-LICENSE,zlib-LICENSE,zstd-LICENSE,mimalloc-LICENSE} "$notices/appimage/"
cp /usr/share/common-licenses/LGPL-2.1 "$notices/appimage/LGPL2.txt"
cp "$repo/resources/THIRD_PARTY.md" "$index"
cat >> "$index" <<'NOTICES'

## Linux x86_64

Paths below are relative to the extracted AppImage. Each Debian package has
a notice in `usr/share/doc/<package>/copyright`. Referenced license texts are
in `usr/share/common-licenses/`. The Qt SPDX files are in `qt-sbom/` beside
this document. This software is based in part on the work of the Independent JPEG Group.

The [AppImage runtime](https://github.com/AppImage/type2-runtime/tree/dd6cebedcbddde9c82f89b011e8e1d40b6e43868)
includes musl, libfuse, squashfuse, zstd, zlib and mimalloc. Their notices
are in `appimage/` beside this document. The runtime source tree contains
the build scripts and the patch applied to libfuse.

| Library or plugin | Debian package | Version | Source |
| --- | --- | --- | --- |
NOTICES

for file in "$usr"/lib/*.so* "$usr"/plugins/*/*.so*; do
    relative=${file#"$usr/"}
    case "$relative" in
        lib/*) source_file="$lib/${relative#lib/}" ;;
        plugins/*) source_file="$lib/qt6/$relative" ;;
    esac
    owner=$(dpkg-query -S "$source_file")
    package=${owner%%:*}
    read -r version source_name source_version < <(
        dpkg-query -W -f='${Version} ${source:Package} ${source:Version}\n' "$package"
    )
    doc="$usr/share/doc/$package"
    mkdir -p "$doc"
    cp -L "/usr/share/doc/$package/copyright" "$doc/copyright"
    [[ -s "$doc/copyright" ]]
    printf '| %s | %s | %s | [%s](https://snapshot.debian.org/package/%s/%s/) |\n' \
        "$relative" "$package" "$version" "$source_name" "$source_name" "$source_version" >> "$index"
done
