#!/usr/bin/env bash
set -euo pipefail

if [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
    echo "Build the x86_64 AppImage on x86_64 Linux." >&2
    exit 1
fi

repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
# Use the same system-library baseline when packaging on a rolling distribution.
if [[ ${1:-} != --inside-builder ]]; then
    cache="$repo/build/appimage-debian13"
    mkdir -p "$cache/build" "$repo/dist"
    exec 8>"$cache/environment.lock"
    flock 8
    sandbox=(--unshare-user --uid 0 --gid 0 --unshare-pid --die-with-parent
        --clearenv --setenv PATH /usr/sbin:/usr/bin:/sbin:/bin
        --dev /dev --proc /proc --ro-bind /sys /sys
        --ro-bind /etc/resolv.conf /etc/resolv.conf)
    if [[ ! -d "$cache/rootfs" ]]; then
        setup=$(mktemp -d "$cache/setup.XXXXXXXX")
        trap 'rm -rf -- "$setup"' EXIT
        revision=865e49bb5782df1fa4b4c4d8d474e3583b67bfda
        base="https://raw.githubusercontent.com/debuerreotype/docker-debian-artifacts"
        curl -fL --retry 3 "$base/$revision/trixie/slim/oci/blobs/rootfs.tar.gz" -o "$setup/rootfs.tar.gz"
        echo "40748add9f4f6f944f334cbfc286590d6e93f60fb06f6ee7ffa1b894080ad861  $setup/rootfs.tar.gz" | sha256sum -c -
        mkdir "$setup/rootfs"
        tar --no-same-owner -xzf "$setup/rootfs.tar.gz" -C "$setup/rootfs"
        bwrap --bind "$setup/rootfs" / "${sandbox[@]}" --setenv DEBIAN_FRONTEND noninteractive bash -ec '
            apt-get -o APT::Sandbox::User=root update
            apt-get -o APT::Sandbox::User=root install -y --no-install-recommends \
                ca-certificates curl file make g++ cmake qt6-base-dev libqt6opengl6-dev \
                qt6-svg-dev qt6-svg-plugins libxcb-cursor0
        '
        mv -- "$setup/rootfs" "$cache/rootfs"
        rm -rf -- "$setup"
        trap - EXIT
    fi
    bwrap --bind "$cache/rootfs" / "${sandbox[@]}" \
        --ro-bind "$repo" /work --bind "$cache/build" /work/build \
        --bind "$repo/dist" /work/dist --chdir /work /work/scripts/package_appimage.sh --inside-builder
    echo "AppImage available in $repo/dist"
    exit 0
fi

build="$repo/build/appimage-release"
tools="$repo/build/appimage-tools"
mkdir -p "$tools" "$repo/dist"
exec 9>"$tools/package.lock"
flock 9

stage=$(mktemp -d "$repo/build/appimage-stage.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
fetch_tool() {
    local name=$1 url=$2 checksum=$3
    if [[ ! -f "$tools/$name" ]]; then
        curl -fL --retry 3 "$url" -o "$stage/$name"
        echo "$checksum  $stage/$name" | sha256sum -c -
        mv -- "$stage/$name" "$tools/$name"
    else
        echo "$checksum  $tools/$name" | sha256sum -c -
    fi
    chmod +x "$tools/$name"
}

fetch_tool linuxdeploy-x86_64.AppImage \
    https://github.com/linuxdeploy/linuxdeploy/releases/download/1-alpha-20251107-1/linuxdeploy-x86_64.AppImage \
    c20cd71e3a4e3b80c3483cef793cda3f4e990aca14014d23c544ca3ce1270b4d
fetch_tool linuxdeploy-plugin-qt-x86_64.AppImage \
    https://github.com/linuxdeploy/linuxdeploy-plugin-qt/releases/download/1-alpha-20250213-1/linuxdeploy-plugin-qt-x86_64.AppImage \
    15106be885c1c48a021198e7e1e9a48ce9d02a86dd0a1848f00bdbf3c1c92724
fetch_tool runtime-x86_64 \
    https://github.com/AppImage/type2-runtime/releases/download/20251108/runtime-x86_64 \
    2fca8b443c92510f1483a883f60061ad09b46b978b2631c807cd873a47ec260d

cmake -S "$repo" -B "$build" -DCMAKE_BUILD_TYPE=Release -DPATHREFINE_APPIMAGE=ON
cmake --build "$build" --target pathrefine --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
cmake --install "$build" --prefix "$stage/AppDir/usr"
version=$(<"$build/pathrefine-version.txt")
name="PathRefine-$version-x86_64.AppImage"

cd "$stage"
export PATH="$tools:$PATH"
export APPIMAGE_EXTRACT_AND_RUN=1
export QMAKE="${QMAKE:-$(command -v qmake6)}"
export EXTRA_QT_MODULES=svg EXTRA_PLATFORM_PLUGINS=libqoffscreen.so
export LDAI_RUNTIME_FILE="$tools/runtime-x86_64" OUTPUT="$stage/$name"
linuxdeploy-x86_64.AppImage --appdir AppDir --plugin qt
bash "$repo/scripts/appimage_licenses.sh" AppDir
linuxdeploy-x86_64.AppImage --appdir AppDir --output appimage

# Check the published layout, including any dependencies added during packaging.
env -u APPIMAGE_EXTRACT_AND_RUN "./$name" --appimage-extract >/dev/null
for directory in licenses common-licenses doc; do
    diff -qr "AppDir/usr/share/$directory" "squashfs-root/usr/share/$directory"
done
for library in squashfs-root/usr/lib/*.so* squashfs-root/usr/plugins/*/*.so*; do
    if ! grep -Fq "| ${library#squashfs-root/usr/} |" squashfs-root/usr/share/licenses/PathRefine/THIRD_PARTY.md; then
        echo "Missing license entry for $library" >&2
        exit 1
    fi
done

reported=$(QT_QPA_PLATFORM=offscreen "./$name" --version)
[[ "$reported" == "PathRefine $version" ]]
publish=$(mktemp -d "$repo/dist/.appimage.XXXXXXXX")
trap 'rm -rf -- "$stage" "$publish"' EXIT
install -m 755 "$name" "$publish/$name"
mv -f -- "$publish/$name" "$repo/dist/$name"
echo "$repo/dist/$name"
