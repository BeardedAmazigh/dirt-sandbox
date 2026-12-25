# Builds the native game on this PC, runs its tests on the graphics card, and makes the installer and the zip.
# (GitHub does the same on a clean PC without a graphics card, in hours: .github/workflows/native.yml.)
#   powershell -ExecutionPolicy Bypass -File native\tools\build_on_pc.ps1 -Setup    first time: installs the missing build tools
#   powershell -ExecutionPolicy Bypass -File native\tools\build_on_pc.ps1           build, every test, installer and zip
#   powershell -ExecutionPolicy Bypass -File native\tools\build_on_pc.ps1 -Quick    build and one short run only: NOT TESTED
# Everything it makes is in native\out\ (the build itself in %LOCALAPPDATA%\dirt-build when the project is in OneDrive or a deep folder). With tests failing there is no installer: send native\out\pc_build_report.txt.
# The installer is not tried out here, as GitHub does: that would remove the game installed on this PC.
param([switch] $Setup, [switch] $Quick, [int] $GameRuns = 3)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$build = Join-Path $root 'native\build_pc'
# Several GB that OneDrive would send away and lock, and names too long for the compiler in a deep folder: built elsewhere then.
if ($env:LOCALAPPDATA -and ($root -match 'OneDrive|\s' -or $root.Length -gt 60)) { $build = Join-Path $env:LOCALAPPDATA 'dirt-build' }
$out = Join-Path $root 'native\out'
$report = Join-Path $out 'pc_build_report.txt'
$onWindows = $env:OS -eq 'Windows_NT'

function Refresh-Path {
    # Tools installed a moment ago are on the PATH of new windows only: read it again.
    if (-not $onWindows) { return }
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'Machine') + ';' + [Environment]::GetEnvironmentVariable('Path', 'User') +
                ";$env:USERPROFILE\.cargo\bin;${env:ProgramFiles(x86)}\NSIS;$env:ProgramFiles\NSIS;$env:ProgramFiles\CMake\bin"
}
function Has([string] $tool) { return $null -ne (Get-Command $tool -ErrorAction SilentlyContinue) }
function Has-Compiler {
    $vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
    if (-not (Test-Path $vswhere)) { return $false }
    return [bool] (& $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -version '[17.10,' -property installationPath)
}
function Has-CMake {
    if (-not (Has 'cmake')) { return $false }
    if ((& cmake --version | Select-Object -First 1) -match '(\d+)\.(\d+)') { return ([int] $Matches[1] * 100 + [int] $Matches[2]) -ge 402 }
    return $false
}
function Say([string] $text) { Write-Host $text; Add-Content -Path $report -Value $text }
function Stage([string] $name, [scriptblock] $work) {
    Write-Host ''
    Write-Host "==== $name" -ForegroundColor Cyan
    $t = [Diagnostics.Stopwatch]::StartNew()
    & $work
    Say ('{0,-52} {1,6:0.0} min' -f $name, $t.Elapsed.TotalMinutes)
}
function Must([string] $what) { if ($LASTEXITCODE -ne 0) { Say "FAILED: $what (code $LASTEXITCODE)"; exit 1 } }

# ---- The tools
Refresh-Path
$tools = @(
    @{ name = 'C++ compiler and Windows SDK'; ok = { Has-Compiler }; id = 'Microsoft.VisualStudio.BuildTools'
       more = @('--override', '--wait --passive --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended') },
    @{ name = 'CMake 4.2 or newer'; ok = { Has-CMake }; id = 'Kitware.CMake'; more = @() },
    @{ name = 'Rust'; ok = { Has 'cargo' }; id = 'Rustlang.Rustup'; more = @() },
    @{ name = 'Node.js'; ok = { Has 'npm' }; id = 'OpenJS.NodeJS.LTS'; more = @() },
    @{ name = 'NSIS (makes the installer)'; ok = { Has 'makensis' }; id = 'NSIS.NSIS'; more = @() })
$missing = @($tools | Where-Object { -not (& $_.ok) })
if ($missing.Count -and $Setup) {
    foreach ($t in $missing) {
        Write-Host "==== installing: $($t.name)" -ForegroundColor Cyan
        & winget install --id $t.id --exact --source winget --accept-package-agreements --accept-source-agreements @($t.more)
    }
    Refresh-Path
    if ((Has 'rustup') -and -not (Has 'cargo')) { & rustup default stable }
    $missing = @($tools | Where-Object { -not (& $_.ok) })
}
if ($missing.Count) {
    Write-Host ''
    Write-Host 'Still missing:' -ForegroundColor Yellow
    foreach ($t in $missing) { Write-Host "  $($t.name)" }
    if ($Setup) { Write-Host 'Restart the PC, then run the same command again.' } else { Write-Host 'Run this script with -Setup to install them.' }
    exit 1
}

# ---- The build
New-Item -ItemType Directory -Force $out | Out-Null
foreach ($f in 'DirtSandboxNative-Setup.exe', 'dirt-native-windows.zip', 'pc_build_report.txt') {  # never an older build's by mistake
    if (Test-Path (Join-Path $out $f)) { Remove-Item (Join-Path $out $f) }
}
$all = [Diagnostics.Stopwatch]::StartNew()
Set-Location $root
$sha = (& git rev-parse --short HEAD)
$cores = [Environment]::ProcessorCount
if ($onWindows) { $cores = [int] (Get-CimInstance Win32_Processor | Measure-Object NumberOfCores -Sum).Sum }
Say "Dirt Sandbox native, built on this PC from $sha, $(Get-Date -Format 'yyyy-MM-dd HH:mm'), $cores cores"
if (& git status --porcelain --untracked-files=no) { Say 'with changes that are not committed' }

Stage 'Configure' {
    & cmake -S native -B $build -A x64 -DDIRT_BUILD_APP=ON -DDIRT_TEST_HARDWARE=ON
    Must 'configure'
}
Stage 'Build' {
    if ($Quick) { & cmake --build $build --config Release --parallel $cores --target dirt_native dirt_slump_bench dirt_water_bench dirt_gpu_tests dirt_gpu_slump_tests dirt_gpu_water_tests dirt_gpu_grains_tests dirt_gpu_world_tests }
    else { & cmake --build $build --config Release --parallel $cores }
    Must 'build'
}
$rel = Join-Path $build 'Release'
$info = Join-Path $out 'gpu_info.json'
Start-Process (Join-Path $rel 'dirt_native.exe') -ArgumentList '--gpu-info', "`"$info`"" -Wait
if (Test-Path $info) { Add-Content $report (Get-Content $info) }

# ---- The tests
$failed = @()
function Run-Tests([string] $name, [string[]] $pick) {
    # The tests that $pick chooses; those that fail run once more, alone, to tell a real fault from a busy PC.
    $log = Join-Path $out ("tests_" + ($name -replace '\W+', '_') + '.txt')
    Stage $name { & ctest --test-dir $build -C Release --output-on-failure --timeout 900 --output-log $log @pick }
    if ($LASTEXITCODE -eq 0) { return }
    $bad = @(Select-String -Path $log -Pattern '^\s*\d+ - (\S+) \((?!Skipped)' | ForEach-Object { $_.Matches[0].Groups[1].Value } | Select-Object -Unique)
    if (-not $bad.Count) { Say "FAILED: $name (no test named: see $log)"; $script:failed += $name; return }
    foreach ($t in $bad) {
        $again = Join-Path $out "again_$t.txt"
        & ctest --test-dir $build -C Release --output-on-failure --timeout 900 --output-log $again -R "^$t`$"
        if ($LASTEXITCODE -eq 0) { Say "  $t failed among the others, passed alone (unsteady)" }
        else { Say "  $t FAILED twice"; Add-Content $report (Get-Content $again -Tail 80); $script:failed += $t }
    }
}
if ($Quick) {
    Run-Tests 'One short run of the game' @('-R', '^app_smoke_garage$')
} else {
    Stage 'Relay packages' {
        Push-Location relay
        & npm.cmd ci --omit=dev --no-audit --no-fund
        $code = $LASTEXITCODE
        Pop-Location
        if ($code -ne 0) { Say "FAILED: relay packages (code $code)"; exit 1 }
    }
    Write-Host ''
    Write-Host 'Game windows will open and close by themselves: please leave the keyboard, the mouse and these windows alone.' -ForegroundColor Yellow
    Run-Tests 'Physics, digging and multiplayer tests' @('-LE', '^(app|gpu|bench)$', '-j', "$cores")
    Run-Tests 'Graphics card tests and benchmarks' @('-L', '^(gpu|bench)$', '-j', '1')
    Run-Tests 'Runs of the whole game' @('-L', '^app$', '-LE', '^(gpu|bench)$', '-j', "$GameRuns")
}
if ($failed.Count) {
    Say ''
    Say "$($failed.Count) FAILED: $($failed -join ', '). No installer. ($([int] $all.Elapsed.TotalMinutes) min)"
    Write-Host "Please send this file: $report" -ForegroundColor Yellow
    exit 1
}

# ---- The folder players get, as the 'Preview release' step of native.yml packs it
Stage 'Zip and installer' {
    $pack = Join-Path $build 'preview'
    if (Test-Path $pack) { Remove-Item -Recurse -Force $pack }
    New-Item -ItemType Directory -Force (Join-Path $pack 'checks\data') | Out-Null
    foreach ($f in 'dirt_native.exe', 'dirt_slump_bench.exe', 'dirt_water_bench.exe') { Copy-Item (Join-Path $rel $f) $pack }
    foreach ($d in 'models', 'sounds', 'splash') { Copy-Item -Recurse (Join-Path $rel $d) $pack }
    foreach ($t in 'gpu', 'gpu_slump', 'gpu_water', 'gpu_grains', 'gpu_world') { Copy-Item (Join-Path $rel "dirt_${t}_tests.exe") (Join-Path $pack 'checks') }
    foreach ($f in 'water_ref.f32', 'grains_stream.f32', 'grains_gpu_ref.f32', 'world_ref.f64') { Copy-Item (Join-Path $root "native\tests\data\$f") (Join-Path $pack 'checks\data') }
    Copy-Item (Join-Path $root 'native\tools\check_this_pc.bat') (Join-Path $pack 'checks')
    Copy-Item (Join-Path $root 'native\tools\bench_compare.html') $pack
    # The README is written in native.yml: the same text here.
    $yml = [IO.File]::ReadAllText((Join-Path $root '.github\workflows\native.yml'))
    if ($yml -notmatch "(?s)cat > preview/README\.txt <<'TXT'\r?\n(.*?)\r?\n +TXT\r?\n") { Say 'FAILED: no README text in native.yml'; exit 1 }
    [IO.File]::WriteAllText((Join-Path $pack 'README.txt'), (($Matches[1] -replace '(?m)^ {10}', '') -replace '\r?\n', "`r`n") + "`r`n")
    foreach ($m in Get-ChildItem (Join-Path $root 'native\assets\models') -Filter *.glb) {
        if (-not (Test-Path (Join-Path $pack "models\$($m.Name)"))) { Say "FAILED: models\$($m.Name) is not in the packed folder"; exit 1 }
    }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [IO.Compression.ZipFile]::CreateFromDirectory($pack, (Join-Path $out 'dirt-native-windows.zip'))
    $ver = [regex]::Match([IO.File]::ReadAllText((Join-Path $root 'native\CMakeLists.txt')), 'project\(dirt_native VERSION ([0-9.]+)').Groups[1].Value
    & makensis -V2 "-DSRC=$pack" "-DVERSION=$ver" "-DBUILD=0" "-DOUT=$(Join-Path $out 'DirtSandboxNative-Setup.exe')" (Join-Path $root 'native\installer\dirt_native.nsi')
    Must 'installer'
}
Say ''
if ($Quick) { Say "Done in $([int] $all.Elapsed.TotalMinutes) min. NOT TESTED (-Quick): for trying things out, not for sharing." }
else { Say "Done in $([int] $all.Elapsed.TotalMinutes) min: every test passed." }
Write-Host "The installer and the zip are in $out" -ForegroundColor Green
if ($onWindows) { Start-Process explorer.exe $out }
