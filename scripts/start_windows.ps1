$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $projectRoot

function Test-SimulatorPython([string] $Executable, [string[]] $Prefix = @()) {
    try {
        & $Executable @Prefix -I -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)' 2>$null | Out-Null
        return $LASTEXITCODE -eq 0
    } catch {
        return $false
    }
}

try {
    if (-not (Test-Path -LiteralPath (Join-Path $projectRoot 'anti_drone\web\static\index.html'))) {
        throw 'Extract the whole project ZIP before opening Start-Anti-Drone.cmd.'
    }

    # Keep a project-local runtime available after the first download.
    $version = '3.13.17'
    $architecture = $env:PROCESSOR_ARCHITEW6432
    if (-not $architecture) { $architecture = $env:PROCESSOR_ARCHITECTURE }
    $packages = @{
        AMD64 = @('amd64', '9e35319bffedab8b36ad44d8f377cb4f1733bcec257a0b6d04d94f01486ddb38')
        x86 = @('win32', '4afd37bc88ed1391209a4c58deb902cd0741a476692412b23d340aff6e9285e7')
        ARM64 = @('arm64', '7b58787a047b400edbfcb539aa3cdb4e2ed77bf0f22cae42b7c01cedd7dd6614')
    }
    $package = $packages[$architecture]
    if (-not $package) { throw "Unsupported Windows architecture: $architecture" }
    $runtimeRoot = Join-Path $projectRoot '.runtime'
    $runtimeDir = Join-Path $runtimeRoot "python-$version-$($package[0])"
    $python = Join-Path $runtimeDir 'python.exe'
    $prefix = @()
    $available = (Test-Path -LiteralPath $python) -and (Test-SimulatorPython $python)

    if (-not $available) {
        foreach ($name in @('py.exe', 'python.exe')) {
            $command = Get-Command $name -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
            if (-not $command) { continue }
            # Skip Windows Store shortcuts that open a store page instead of Python.
            if ($command.Source -like '*\Microsoft\WindowsApps\*') { continue }
            $candidatePrefix = @()
            if ($name -eq 'py.exe') { $candidatePrefix = @('-3') }
            if (Test-SimulatorPython $command.Source $candidatePrefix) {
                $python = $command.Source
                $prefix = $candidatePrefix
                $available = $true
                break
            }
        }
    }

    if (-not $available) {
        Write-Host "Python 3.10+ was not found. Preparing portable Python $version..."
        New-Item -ItemType Directory -Path $runtimeRoot -Force | Out-Null
        $staging = Join-Path $runtimeRoot ('download-' + [guid]::NewGuid().ToString('N'))
        New-Item -ItemType Directory -Path $staging | Out-Null
        try {
            $archive = Join-Path $staging 'python.zip'
            $packageName = "python-$version-embed-$($package[0]).zip"
            $bundledArchive = Join-Path (Join-Path $projectRoot 'runtime-packages') $packageName
            if (Test-Path -LiteralPath $bundledArchive) {
                Write-Host 'Using the bundled official Python package. No download is needed.'
                Copy-Item -LiteralPath $bundledArchive -Destination $archive
            } else {
                Write-Host 'The bundled package is missing. Downloading it from python.org...'
                $url = "https://www.python.org/ftp/python/$version/$packageName"
                [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
                Invoke-WebRequest -Uri $url -OutFile $archive -UseBasicParsing -TimeoutSec 120
            }
            $archiveStream = [IO.File]::OpenRead($archive)
            $sha256 = [Security.Cryptography.SHA256]::Create()
            try {
                $actualHash = [BitConverter]::ToString($sha256.ComputeHash($archiveStream)).Replace('-', '')
            } finally {
                $archiveStream.Dispose()
                $sha256.Dispose()
            }
            if ($actualHash -ne $package[1]) {
                throw 'The Python package checksum did not match. Download a fresh complete project ZIP from GitHub.'
            }
            $extracted = Join-Path $staging 'runtime'
            Add-Type -AssemblyName System.IO.Compression.FileSystem
            [IO.Compression.ZipFile]::ExtractToDirectory($archive, $extracted)
            # The embedded distribution isolates imports. Add the repository root.
            Add-Content -LiteralPath (Join-Path $extracted 'python313._pth') -Value '..\..' -Encoding ascii
            $python = Join-Path $extracted 'python.exe'
            if (-not (Test-SimulatorPython $python)) { throw 'The downloaded Python runtime could not start.' }
            if (Test-Path -LiteralPath $runtimeDir) {
                throw "An incomplete runtime exists at $runtimeDir. Rename that folder and run this launcher again."
            }
            Move-Item -LiteralPath $extracted -Destination $runtimeDir
            $python = Join-Path $runtimeDir 'python.exe'
        } finally {
            # This directory is created above with a unique name under this project.
            $resolvedStaging = (Resolve-Path -LiteralPath $staging).Path
            $resolvedRoot = (Resolve-Path -LiteralPath $runtimeRoot).Path + [IO.Path]::DirectorySeparatorChar
            if (-not $resolvedStaging.StartsWith($resolvedRoot, [StringComparison]::OrdinalIgnoreCase)) {
                throw 'Temporary directory is outside the runtime folder.'
            }
            Remove-Item -LiteralPath $resolvedStaging -Recurse -Force
        }
    }

    Write-Host "Python: $python"
    Write-Host 'Leave this window open while using the simulator. Press Ctrl+C to stop.'
    # Port 0 asks Windows for an available local port, avoiding stale servers.
    & $python @prefix -B -u (Join-Path $projectRoot 'run_gui.py') --host 127.0.0.1 --port 0 @args
    exit $LASTEXITCODE
} catch {
    Write-Host "Startup error: $($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
