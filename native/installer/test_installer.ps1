# The installer on a clean Windows account (CI, docs/NATIVE_PHASE7.md 7.4): install silently, check what it put
# where, run the installed game from another folder, install again over it (an update), uninstall, and check that
# only the files the player wrote are left.
#   pwsh -File native/installer/test_installer.ps1 -Setup <DirtSandboxNative-Setup.exe> -Dir <empty folder>
param([Parameter(Mandatory)] [string] $Setup, [Parameter(Mandatory)] [string] $Dir)
$ErrorActionPreference = 'Stop'
$failures = 0
function Check([bool] $ok, [string] $what) {
    if ($ok) { Write-Host "  ok    $what" } else { Write-Host "  FAIL  $what"; $script:failures++ }
}
function Run([string] $exe, [string[]] $argv, [string] $cwd = $env:TEMP) {
    $p = Start-Process -FilePath $exe -ArgumentList $argv -WorkingDirectory $cwd -Wait -PassThru -NoNewWindow
    return $p.ExitCode
}
$app = 'Dirt Sandbox Native'
$key = 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\DirtSandboxNative'
$desktop = [Environment]::GetFolderPath('Desktop')
$menu = Join-Path ([Environment]::GetFolderPath('Programs')) $app
if (Test-Path $Dir) { Remove-Item -Recurse -Force $Dir }

Write-Host "==== install (silent) into $Dir"
Check ((Run $Setup @('/S', "/D=$Dir")) -eq 0) 'setup exits with 0'
$files = 'dirt_native.exe', 'dirt_slump_bench.exe', 'dirt_water_bench.exe', 'bench_compare.html', 'README.txt', 'Uninstall.exe',
         'models\vegetation.glb', 'models\CREDITS.txt', 'sounds\sounds.json', 'sounds\CREDITS.txt',
         'checks\check_this_pc.bat', 'checks\dirt_gpu_grains_tests.exe', 'checks\data\grains_gpu_ref.f32'
# The native game's own models, as the source has them: a model added, renamed or dropped there needs no change here.
$own = @(Get-ChildItem (Join-Path $PSScriptRoot '..\assets\models') -Filter *.glb | ForEach-Object { "models\$($_.Name)" })
Check ($own.Count -gt 0) "the source folder has the game's own models ($($own.Count))"
$files += $own
foreach ($f in $files) { Check (Test-Path (Join-Path $Dir $f)) "installed: $f" }
Check ((Get-ChildItem (Join-Path $Dir 'sounds') -Filter *.mp3).Count -gt 0) 'installed: the sound recordings'
Check (-not (Test-Path (Join-Path $Dir 'ci_smoke_report.json'))) 'the CI report is not installed'
$reg = Get-ItemProperty $key -ErrorAction SilentlyContinue
Check ($null -ne $reg) 'listed in Installed apps'
if ($reg) {
    Write-Host "        $($reg.DisplayName) $($reg.DisplayVersion) in $($reg.InstallLocation)"
    Check ($reg.InstallLocation -eq $Dir) 'its install location'
}
Check (Test-Path (Join-Path $desktop "$app.lnk")) 'desktop shortcut'
foreach ($l in "$app.lnk", 'Check this PC (GPU tests).lnk', 'README.lnk', 'Uninstall.lnk') { Check (Test-Path (Join-Path $menu $l)) "Start menu: $l" }
$lnk = (New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path $menu 'Check this PC (GPU tests).lnk'))
Check ($lnk.WorkingDirectory -eq (Join-Path $Dir 'checks')) 'the checks shortcut starts in the checks folder'

Write-Host '==== the installed game, started from another folder (WARP: the loading pictures, then the garage)'
$report = Join-Path $env:TEMP 'installed_smoke.json'
$code = Run (Join-Path $Dir 'dirt_native.exe') @('--smoke', '120', '--warp', '--garage', '--report', $report)
Check ($code -eq 0) "dirt_native.exe exits with 0 (got $code)"
$ok = $false
if (Test-Path $report) { $ok = (Get-Content $report -Raw) -match '"ok":\s*true' }
Check $ok 'its report says ok (models and sounds found beside the program)'
if (-not $ok -and (Test-Path $report)) { Get-Content $report | Select-Object -First 40 }
$ver = (Get-Item (Join-Path $Dir 'dirt_native.exe')).VersionInfo
Check ($ver.ProductName -like 'Dirt Sandbox*') "version resource: $($ver.ProductName) $($ver.FileVersion)"

Write-Host '==== files the player writes, then an update over the top'
Set-Content (Join-Path $Dir 'report.json') '{}'
Set-Content (Join-Path $Dir 'checks\checks_report.txt') 'report'
Set-Content (Join-Path $Dir 'models\stale.glb') 'a model dropped from a later version'
Check ((Run $Setup @('/S', "/D=$Dir")) -eq 0) 'setup over an existing install exits with 0'
Check (-not (Test-Path (Join-Path $Dir 'models\stale.glb'))) 'the update replaces models\ whole'
Check (Test-Path (Join-Path $Dir 'report.json')) 'the update keeps the player''s files'

Write-Host '==== uninstall (silent)'
Check ((Run (Join-Path $Dir 'Uninstall.exe') @('/S')) -eq 0) 'uninstaller exits with 0'
# The uninstaller copies itself to TEMP and runs from there: wait for it to finish.
for ($i = 0; $i -lt 120 -and (Test-Path (Join-Path $Dir 'Uninstall.exe')); $i++) { Start-Sleep -Milliseconds 500 }
Start-Sleep -Seconds 1
$left = @()
if (Test-Path $Dir) { $left = Get-ChildItem $Dir -Recurse -File | ForEach-Object { $_.FullName.Substring($Dir.Length + 1) } | Sort-Object }
Write-Host "        left: $($left -join ', ')"
Check (($left -join '|') -eq 'checks\checks_report.txt|report.json') 'only the player''s files are left'
Check (-not (Test-Path $key)) 'no longer in Installed apps'
Check (-not (Test-Path (Join-Path $desktop "$app.lnk"))) 'desktop shortcut removed'
Check (-not (Test-Path $menu)) 'Start menu folder removed'

Remove-Item -Recurse -Force $Dir -ErrorAction SilentlyContinue
Write-Host "==== installer: $failures failed"
exit [int]($failures -gt 0)
