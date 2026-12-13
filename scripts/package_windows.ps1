function Assert-BundleArchive([string]$bundlePath, [string]$archivePath) {
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $parent = Split-Path -Parent $bundlePath
    $files = @{}
    foreach ($file in Get-ChildItem -LiteralPath $bundlePath -Recurse -File -Force) {
        $name = $file.FullName.Substring($parent.Length + 1).Replace('\', '/')
        $files.Add($name, $file.FullName)
    }
    $zip = [IO.Compression.ZipFile]::OpenRead($archivePath)
    try {
        foreach ($entry in $zip.Entries) {
            $name = $entry.FullName.Replace('\', '/')
            if ($name.EndsWith('/')) { continue }
            if (-not $files.ContainsKey($name)) { throw "Unexpected ZIP entry: $name" }
            $stream = $entry.Open()
            try { $packed = (Get-FileHash -InputStream $stream).Hash } finally { $stream.Dispose() }
            if ($packed -ne (Get-FileHash -LiteralPath $files[$name]).Hash) { throw "ZIP content differs: $name" }
            $files.Remove($name)
        }
        if ($files.Count) { throw "Missing files in ZIP: $($files.Keys -join ', ')" }
    } finally { $zip.Dispose() }
}

$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
if ($env:OS -eq 'Windows_NT') { $env:PATH = "C:\msys64\ucrt64\bin;$env:PATH" }
Push-Location -LiteralPath $repository
$packageLock = $null
try {
    $buildDir = [IO.Directory]::CreateDirectory((Join-Path $repository 'build')).FullName
    # A single publisher owns the staging directory and the replacement of dist.
    $packageLock = [IO.FileStream]::new((Join-Path $buildDir 'windows-package.lock'),
        [IO.FileMode]::OpenOrCreate, [IO.FileAccess]::ReadWrite, [IO.FileShare]::None,
        4096, [IO.FileOptions]::DeleteOnClose)
    & cmake --preset release
    if ($LASTEXITCODE -ne 0) { throw 'CMake configuration failed.' }
    & cmake --build --preset release --target pathrefine --parallel 4
    if ($LASTEXITCODE -ne 0) { throw 'Build failed.' }

    $version = (Get-Content -LiteralPath 'build/release/pathrefine-version.txt' -Raw).Trim()
    if ($version -notmatch '^\d+\.\d+$') { throw 'Invalid CMake project version.' }
    $bundle = [IO.Path]::GetFullPath((Join-Path $repository 'dist\PathRefine'))
    $expected = [IO.Path]::GetFullPath((Join-Path $repository 'dist')) + [IO.Path]::DirectorySeparatorChar
    if (-not $bundle.StartsWith($expected, [StringComparison]::OrdinalIgnoreCase)) {
        throw 'The package directory must be inside this repository/dist.'
    }
    $staging = [IO.Path]::GetFullPath((Join-Path $repository 'build\windows-package'))
    $expectedBuild = [IO.Path]::GetFullPath((Join-Path $repository 'build')) + [IO.Path]::DirectorySeparatorChar
    if (-not $staging.StartsWith($expectedBuild, [StringComparison]::OrdinalIgnoreCase)) {
        throw 'The staging directory must be inside this repository/build.'
    }
    $previous = Join-Path $staging 'previous'
    if (Test-Path -LiteralPath $previous) {
        throw "A previous package was left in $previous. Recover it before packaging again."
    }
    if (Test-Path -LiteralPath $staging) { Remove-Item -LiteralPath $staging -Recurse -Force }
    $stagedBundle = Join-Path $staging 'PathRefine'
    & cmake --install build/release --prefix $stagedBundle
    if ($LASTEXITCODE -ne 0) { throw 'Runtime deployment failed.' }
    & "$PSScriptRoot/windows_licenses.ps1" -Bundle $stagedBundle

    $archiveName = "PathRefine-$version-Windows-x64.zip"
    $stagedArchive = Join-Path $staging $archiveName
    Compress-Archive -LiteralPath $stagedBundle -DestinationPath $stagedArchive
    Assert-BundleArchive $stagedBundle $stagedArchive
    $running = Get-Process pathrefine -ErrorAction SilentlyContinue | Where-Object {
        $_.Path -eq (Join-Path $bundle 'pathrefine.exe')
    }
    if ($running) { throw 'Close the packaged PathRefine before updating dist. The current package is unchanged.' }

    New-Item -ItemType Directory -Path (Join-Path $repository 'dist') -Force | Out-Null
    if (Test-Path -LiteralPath $bundle) { Move-Item -LiteralPath $bundle -Destination $previous }
    $archive = Join-Path $repository "dist\$archiveName"
    $published = $false
    try {
        Move-Item -LiteralPath $stagedBundle -Destination $bundle
        $published = $true
        Move-Item -LiteralPath $stagedArchive -Destination $archive -Force
    } catch {
        if ($published) { Move-Item -LiteralPath $bundle -Destination $stagedBundle }
        if (Test-Path -LiteralPath $previous) { Move-Item -LiteralPath $previous -Destination $bundle }
        throw
    }
    if (Test-Path -LiteralPath $previous) { Remove-Item -LiteralPath $previous -Recurse -Force }
    Remove-Item -LiteralPath $staging -Recurse -Force
    # Keep the rollback packages until the verified new bundle and ZIP are both published.
    foreach ($oldZip in Get-ChildItem -LiteralPath (Split-Path -Parent $archive) -File -Filter 'PathRefine-*-Windows-x64.zip') {
        if ($oldZip.Name -match '^PathRefine-(\d+\.\d+)-Windows-x64\.zip$') {
            $oldVersion = $null
            if ([version]::TryParse($Matches[1], [ref]$oldVersion) -and $oldVersion -lt [version]$version) {
                Remove-Item -LiteralPath $oldZip.FullName
            }
        }
    }
    Write-Output "Application: $bundle\pathrefine.exe"
    Write-Output "Archive: $archive"
} finally {
    if ($packageLock) { $packageLock.Dispose() }
    Pop-Location
}
