# The native packager uses MSYS2. The Linux packager extracts the pinned UCRT64
# packages to /tools without a pacman database.
param([Parameter(Mandatory)][string]$Bundle)
$ErrorActionPreference = 'Stop'
$repository = Split-Path -Parent $PSScriptRoot
$versions = @{}
if ($env:OS -eq 'Windows_NT') {
    $prefix = 'C:\msys64\ucrt64'
    $packages = & C:\msys64\usr\bin\pacman.exe -Q
    if ($LASTEXITCODE -ne 0) { throw 'Cannot read installed MSYS2 package versions.' }
    foreach ($line in $packages) {
        if ($line -match '^mingw-w64-ucrt-x86_64-(\S+) (\S+)$') { $versions[$Matches[1]] = $Matches[2] }
    }
} else {
    $prefix = '/tools/ucrt64'
    foreach ($line in Get-Content -LiteralPath "$PSScriptRoot/windows-linux.sha256") {
        if ($line -match '/mingw-w64-ucrt-x86_64-(.+)-([^-]+-\d+)-any\.pkg\.tar\.zst$') {
            $versions[$Matches[1]] = $Matches[2]
        }
    }
}

# The Linux manifest pins separate packages. Native MSYS2 may group both DLLs in gcc-libs.
function Get-GccRuntimePackage([string]$name, [string]$splitPackage) {
    if ($env:OS -ne 'Windows_NT') { return $splitPackage }
    $owner = & C:\msys64\usr\bin\pacman.exe -Qqo "/ucrt64/bin/$name.dll"
    if ($LASTEXITCODE -ne 0 -or $owner -notmatch '^mingw-w64-ucrt-x86_64-(\S+)$') {
        throw "Cannot identify GCC runtime package for $name.dll"
    }
    if ($Matches[1] -notin @('gcc-libs', $splitPackage)) { throw "Unexpected owner of $name.dll: $owner" }
    return $Matches[1]
}

# Identify each DLL in the staged bundle, including plugins.
function Get-RuntimePackage([string]$name) {
    switch -Regex ($name) {
        '^(Qt6Svg|qsvg|qsvgicon)$' { return 'qt6-svg' }
        '^(Qt6(Core|Concurrent|Gui|OpenGL|OpenGLWidgets|Widgets)|qico|qwindows|qmodernwindowsstyle)$' { return 'qt6-base' }
        '^libb2-'                 { return 'libb2' }
        '^libbrotli'              { return 'brotli' }
        '^libbz2-'                { return 'bzip2' }
        '^libdouble-conversion$'  { return 'double-conversion' }
        '^libfreetype-'           { return 'freetype' }
        '^libgcc_s_'              { return Get-GccRuntimePackage $name 'libgcc' }
        '^libglib-2\.0-'          { return 'glib2' }
        '^libgraphite2$'          { return 'graphite2' }
        '^libharfbuzz-'           { return 'harfbuzz' }
        '^libiconv-'              { return 'libiconv' }
        '^libicu(dt|in|uc)\d+$'   { return 'icu' }
        '^libintl-'               { return 'gettext-runtime' }
        '^libmd4c$'               { return 'md4c' }
        '^libpcre2-'              { return 'pcre2' }
        '^libpng\d+-'             { return 'libpng' }
        '^libstdc\+\+-'           { return Get-GccRuntimePackage $name 'libstdc++' }
        '^libwinpthread-'         { return 'libwinpthread' }
        '^(libz-1|zlib1)$'        { return 'zlib' }
        '^libzstd$'               { return 'zstd' }
        default { throw "No license mapping for $name.dll" }
    }
}

$licenses = New-Item -ItemType Directory -Path "$Bundle/licenses"
$index = "$Bundle/THIRD_PARTY.md"
$notes = Get-Content -Raw -Encoding UTF8 -LiteralPath "$repository/resources/THIRD_PARTY.md"
$notes += @"

## Windows x64

The table links to MSYS2 UCRT64 package records, including build recipes and sources.
Each directory under licenses/ is named after its package. The Qt SPDX files
in licenses/qt-sbom/ include notices for embedded components.

This software is based in part on the work of the FreeType Team (https://freetype.org/).
The GCC runtime libraries include the GCC Runtime Library Exception in COPYING.RUNTIME.

| Package | Version | Bundled files or use |
| --- | --- | --- |
"@
$files = @{ 'crt' = @('MinGW-w64 runtime'); 'headers' = @('MinGW-w64 headers') }
foreach ($dll in Get-ChildItem -LiteralPath $Bundle -Filter '*.dll' -File -Recurse) {
    $package = Get-RuntimePackage $dll.BaseName
    $files[$package] += @($dll.Name)
}
foreach ($package in $files.Keys | Sort-Object) {
    $version = $versions[$package]
    if (!$version) { throw "Missing version for $package" }
    $origin = "$prefix/share/licenses/$package"
    $target = Join-Path $licenses.FullName $package
    if ($package -eq 'icu') {
        $icuVersion = $version.Split('-')[0]
        New-Item -ItemType Directory -Path $target | Out-Null
        Copy-Item -LiteralPath "$prefix/share/icu/$icuVersion/LICENSE" -Destination $target
    } else {
        Copy-Item -LiteralPath $origin -Destination $target -Recurse
    }
    if (!(Get-ChildItem -LiteralPath $target -File -Recurse | Where-Object Length -gt 0)) {
        throw "Missing license text for $package"
    }
    $names = ($files[$package] | Sort-Object) -join ', '
    $notes += [Environment]::NewLine + "| [$package](https://packages.msys2.org/package/mingw-w64-ucrt-x86_64-$package) | $version | $names |"
}
$sbom = New-Item -ItemType Directory -Path "$Bundle/licenses/qt-sbom"
foreach ($component in 'qtbase','qtsvg') {
    $version = $versions[$component.Replace('qt','qt6-')].Split('-')[0]
    Copy-Item -LiteralPath "$prefix/share/qt6/sbom/$component-$version.spdx" -Destination $sbom.FullName
}
$notices = @('qt6-base/LGPL-3.0-only.txt','qt6-svg/LGPL-3.0-only.txt','icu/LICENSE')
foreach ($package in 'gcc-libs','libgcc','libstdc++') {
    if ($files.ContainsKey($package)) { $notices += "$package/COPYING.RUNTIME" }
}
foreach ($notice in $notices) {
    if (!(Get-Item -LiteralPath "$Bundle/licenses/$notice").Length) { throw "Missing notice: $notice" }
}
Set-Content -LiteralPath $index -Value $notes -Encoding UTF8
