<#
.SYNOPSIS
Build the PJ4 drone plugins (PowerShell counterpart of build.sh).

.DESCRIPTION
  ./build.ps1                         Release build, all plugins  -> build/all/
  ./build.ps1 <plugin> [<plugin>...]  Only the named plugins (dirs under plugins/)
                                      -> build/<plugin>[+<plugin>...]/
  ./build.ps1 -Debug [...]            Debug build                 -> <the above>/debug/
  ./build.ps1 -Package [...]          After building, zip the built plugins into dist/ (Debug: dist/debug/)
  ./build.ps1 -SdkPath DIR [...]      Build against the unreleased plotjuggler_sdk checked out at DIR
                                      (conan create as plotjuggler_sdk/<DIR/VERSION>@local/dev)
  ./build.ps1 -Clean [build|dist|all] Delete build/ (default), dist/, or both (every scope and config), then exit;
                                      builds nothing
Plugins land in <build dir>/bin/.
#>
$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$Usage = 'Usage: ./build.ps1 [-Debug] [-Package] [-SdkPath DIR] [plugin ...] | ./build.ps1 -Clean [build|dist|all]'

if ($args.Count -gt 0 -and $args[0] -eq '-Clean') {
    $target = if ($args.Count -ge 2) { $args[1] } else { 'build' }
    if ($args.Count -gt 2 -or $target -notin 'build', 'dist', 'all') { throw $Usage }
    $dirs = switch ($target) { 'build' { @('build') } 'dist' { @('dist') } 'all' { @('build', 'dist') } }
    foreach ($dir in $dirs) { Remove-Item (Join-Path $Root $dir) -Recurse -Force -ErrorAction SilentlyContinue }
    Write-Host "build.ps1: cleaned $target"
    exit 0
}

# Arguments are parsed by hand (like build.sh): a param() block would bind the first plugin name positionally,
# and a [Parameter] attribute would add PowerShell's own -Debug common parameter.
$Debug = $false
$Package = $false
$SdkPath = ''
$Plugin = @()
for ($i = 0; $i -lt $args.Count; $i++) {
    switch -Regex ($args[$i]) {
        '^-Debug$' { $Debug = $true; break }
        '^-Package$' { $Package = $true; break }
        '^-SdkPath$' {
            if ($i + 1 -ge $args.Count) { throw $Usage }
            $i++
            $SdkPath = $args[$i]
            break
        }
        '^-' { throw $Usage }
        default { $Plugin += $args[$i] }
    }
}

function Invoke-Native {
    # Run a native command and stop on a non-zero exit code (PowerShell does not do this by itself).
    param([string]$Exe, [string[]]$Arguments)
    # Windows PowerShell 5.1 turns anything a native tool writes to stderr into an error under 'Stop'.
    $previous = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try { & $Exe @Arguments } finally { $ErrorActionPreference = $previous }
    if ($LASTEXITCODE -ne 0) { throw "$Exe failed with exit code $LASTEXITCODE" }
}

$BuildType = if ($Debug) { 'Debug' } else { 'Release' }

foreach ($p in $Plugin) {
    if (-not (Test-Path (Join-Path $Root "plugins/$p/CMakeLists.txt"))) { throw "Unknown plugin: $p" }
}

if ($SdkPath) {
    if (-not ((Test-Path (Join-Path $SdkPath 'conanfile.py')) -and (Test-Path (Join-Path $SdkPath 'VERSION')))) {
        throw "Not a plotjuggler_sdk checkout (conanfile.py/VERSION missing): $SdkPath"
    }
    $SdkPath = (Resolve-Path $SdkPath).Path
}

$PjPlugins = ''
$Scope = 'all'
if ($Plugin.Count -gt 0) {
    $PjPlugins = $Plugin -join ';'
    $Scope = $Plugin -join '+'
}
$BuildDir = Join-Path $Root "build/$Scope"
if ($Debug) { $BuildDir = Join-Path $BuildDir 'debug' }

# Read by conanfile.py (fetch only the selected plugins' deps) and passed to CMake below.
$env:BUILD_TYPE = $BuildType
$env:PJ_PLUGINS = $PjPlugins
Remove-Item Env:PJ_SDK_REF -ErrorAction SilentlyContinue

if ($SdkPath) {
    # Local SDK: build it into the cache under @local/dev so it never shadows a released package.
    $SdkVer = (Get-Content (Join-Path $SdkPath 'VERSION') -Raw).Trim()
    $env:PJ_SDK_REF = "plotjuggler_sdk/$SdkVer@local/dev"
    Write-Host "build.ps1: building $($env:PJ_SDK_REF) from $SdkPath"
    Invoke-Native conan @('create', $SdkPath, '--user=local', '--channel=dev',
        '-s', "build_type=$BuildType", '-s', 'compiler.cppstd=20',
        '--build=plotjuggler_sdk/*', '--build=missing')
}

# Otherwise plotjuggler_sdk/<SDK_VERSION> is resolved from the plotjuggler-conan remote by `conan install`.
Invoke-Native conan @('install', $Root, "--output-folder=$BuildDir", '--build=missing',
    '-s', "build_type=$BuildType", '-s', 'compiler.cppstd=20')

$CmakeArgs = @('-S', $Root, '-B', $BuildDir,
    "-DCMAKE_TOOLCHAIN_FILE=$(Join-Path $BuildDir 'conan_toolchain.cmake')",
    "-DCMAKE_BUILD_TYPE=$BuildType", "-DPJ_PLUGINS=$PjPlugins")

if (Get-Command ccache -ErrorAction SilentlyContinue) {
    $CmakeArgs += @('-DCMAKE_C_COMPILER_LAUNCHER=ccache', '-DCMAKE_CXX_COMPILER_LAUNCHER=ccache')
}
# Conan's toolchain targets the Visual Studio generator on Windows; Ninja elsewhere (pwsh on Linux/macOS).
$OnWindows = ($PSVersionTable.PSVersion.Major -lt 6) -or $IsWindows
if (-not $OnWindows -and (Get-Command ninja -ErrorAction SilentlyContinue)) {
    $CmakeArgs = @('-G', 'Ninja') + $CmakeArgs
}

Invoke-Native cmake $CmakeArgs
Invoke-Native cmake @('--build', $BuildDir, '--config', $BuildType, '-j', [Environment]::ProcessorCount)

# Package exactly what was just built ($BuildDir/bin), so no build dir is ever guessed.
# dist/<id>-<version>-<os>-<arch>.zip (Debug: dist/debug/) with a single top-level <id>/ entry (PJ requirement);
# files in plugins/<p>/resources/ are copied into <id>/ too.
if ($Package) {
    if ($OnWindows) {
        $OsLabel = 'windows'
        $Machine = switch ($env:PROCESSOR_ARCHITECTURE) { 'AMD64' { 'x86_64' } 'ARM64' { 'aarch64' } default { $env:PROCESSOR_ARCHITECTURE } }
    } else {
        $OsLabel = if ($IsMacOS) { 'macos' } else { 'linux' }
        $Machine = (& uname -m).Trim()
    }
    $Arch = if ($env:ARCH) { $env:ARCH } else { $Machine }

    # Skip the Microsoft Store "python3" stub in WindowsApps: it is not a real interpreter.
    $Py = foreach ($name in 'python3', 'python') {
        $cmd = Get-Command $name -CommandType Application -ErrorAction SilentlyContinue |
            Where-Object { $_.Source -notmatch 'WindowsApps' } | Select-Object -First 1
        if ($cmd) { $cmd.Source; break }
    }
    if (-not $Py) { throw 'python3/python not found on PATH' }

    $PkgPlugins = @($Plugin)
    if ($PkgPlugins.Count -eq 0) {
        $PkgPlugins = @(Get-ChildItem (Join-Path $Root 'plugins') -Directory |
                Where-Object { Test-Path (Join-Path $_.FullName 'manifest.json') } | ForEach-Object Name)
    }
    $Tools = Join-Path $Root 'scripts/release_tools.py'
    $Dist = Join-Path $Root 'dist'
    if ($Debug) { $Dist = Join-Path $Dist 'debug' }

    $ZipScript = @'
import sys, zipfile
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
dst.unlink(missing_ok=True)
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zf:
    top = src.name
    zf.writestr(top + "/", "")
    for f in sorted(src.rglob("*")):
        arc = f"{top}/{f.relative_to(src).as_posix()}"
        if f.is_dir():
            zf.writestr(arc + "/", "")
        else:
            zf.write(f, arc)
print(f"Created {dst}")
'@

    foreach ($p in $PkgPlugins) {
        $manifest = Join-Path $Root "plugins/$p/manifest.json"
        Invoke-Native $Py @($Tools, 'validate-manifest', $manifest) | Write-Host
        $info = Get-Content $manifest -Raw | ConvertFrom-Json
        $id = $info.id
        $version = $info.version
        $stage = Join-Path $Dist $id
        if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }  # drop leftovers from earlier runs

        $binDir = Join-Path $BuildDir 'bin'
        Invoke-Native $Py @($Tools, 'verify-version-consistency', $p, '--build-dir', $binDir,
            '--expected-version', $version) | Write-Host

        # release_tools stages dist/<id>/ (binary, manifest.json, resources/) and prints the zip name on stdout;
        # it never writes the zip itself.
        $zipName = @(Invoke-Native $Py @($Tools, 'create-distribution-package', $p,
                '--build-dir', $binDir, '--output-dir', $Dist,
                '--os-label', $OsLabel, '--arch', $Arch))[-1]
        $zipPath = Join-Path $Dist $zipName

        $ZipScript | & $Py - $stage $zipPath
        if ($LASTEXITCODE -ne 0) { throw "zip creation failed for $p" }

        Invoke-Native $Py @($Tools, 'validate-distribution-package', $zipPath) | Write-Host
    }
}
