param([string]$Source = '', [string]$Python = '')
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$env:PYTHONNOUSERSITE = '1'
$env:MUJOCO_GL = 'glfw'
$venv = Join-Path $root '.venv'
$pythonExe = Join-Path $venv 'Scripts\python.exe'
if (!(Test-Path $pythonExe)) {
    $found = $null
    if ($Python) { $found = $Python }
    if (!$found -and (Get-Command py -ErrorAction SilentlyContinue)) {
        foreach ($version in @('3.12', '3.11', '3.10')) {
            try { $candidate = & py "-$version" -c 'import sys; print(sys.executable)' 2>$null }
            catch { continue }
            if ($LASTEXITCODE -eq 0) { $found = [string]$candidate; break }
        }
    }
    if (!$found) {
        foreach ($candidate in @('python.exe', "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe", "$env:LOCALAPPDATA\Programs\Python\Python311\python.exe")) {
            if (!(Get-Command $candidate -ErrorAction SilentlyContinue) -and !(Test-Path $candidate)) { continue }
            try { $probe = & $candidate -c "import sys; print(sys.executable if (3,10) <= sys.version_info[:2] <= (3,12) else '')" 2>$null }
            catch { continue }
            if ($LASTEXITCODE -eq 0 -and $probe) { $found = [string]$probe; break }
        }
    }
    if (!$found) {
        Write-Host 'Install Windows Python 3.12 for your user, then run this script again:'
        Write-Host 'winget install --exact --id Python.Python.3.12 --scope user'
        throw 'No Windows Python 3.10-3.12 found. WSL Python is not the Windows viewer runtime.'
    }
    & $found -c "import sys, os, struct; assert os.name == 'nt' and struct.calcsize('P') == 8 and (3,10) <= sys.version_info[:2] <= (3,12), 'Windows 64-bit Python 3.10-3.12 required'"
    if ($LASTEXITCODE -ne 0) { throw 'Unsupported Windows Python runtime' }
    & $found -m venv $venv
    if ($LASTEXITCODE -ne 0) { throw 'Could not create independent .venv' }
}
& $pythonExe -m pip install --disable-pip-version-check --only-binary=:all: 'mujoco==3.2.3' 'numpy==1.26.4' 'glfw==2.8.0' 'PyOpenGL==3.1.7' 'Pillow==10.4.0'
if ($LASTEXITCODE -ne 0) { throw 'Viewer dependency installation failed' }
& $pythonExe (Join-Path $root 'windows_viewer.py') --check-only
if ($LASTEXITCODE -ne 0) { throw 'Model/state integrity check failed' }
if (!$Source -and (Test-Path (Join-Path $root 'display_source.json'))) {
    $Source = (Get-Content (Join-Path $root 'display_source.json') -Raw | ConvertFrom-Json).source
}
if ($Source) {
    & $pythonExe (Join-Path $root 'windows_viewer.py') --source $Source
} else {
    & $pythonExe (Join-Path $root 'windows_viewer.py')
}
if ($LASTEXITCODE -ne 0) { throw 'Viewer exited with an error; retain the output above' }
