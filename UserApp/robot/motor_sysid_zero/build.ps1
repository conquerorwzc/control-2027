[CmdletBinding()]
param(
    [ValidateSet('right','left')] [string]$Side = 'right',
    [ValidateSet('horizontal','vertical')] [string]$Orientation = 'horizontal',
    [ValidateSet('grid','short','mid','long','dynamic','full')] [string]$Plan = 'full',
    [ValidateRange(30,80)] [int]$SpanDeg = 80
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$cache = Join-Path $root 'cmake-build-debug/CMakeCache.txt'
function Find-BuildProgram([string]$program, [string]$key) {
    $cmd = Get-Command $program -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($cmd) { return $cmd.Source }
    if (Test-Path -LiteralPath $cache) {
        $entry = Select-String -LiteralPath $cache -Pattern "^${key}:[^=]+=(.+)$" | Select-Object -First 1
        if ($entry) {
            $programPath = $entry.Matches[0].Groups[1].Value
            if (Test-Path -LiteralPath $programPath) { return $programPath }
        }
    }
    throw "Cannot locate $program. Put it on PATH or configure the CLion Debug project first."
}
$cmake = Find-BuildProgram 'cmake' 'CMAKE_COMMAND'
$ninja = Find-BuildProgram 'ninja' 'CMAKE_MAKE_PROGRAM'
$busMask = if ($Side -eq 'right') { 2 } else { 1 }
$Side = $Side.ToLowerInvariant()
$Orientation = $Orientation.ToLowerInvariant()
$Plan = $Plan.ToLowerInvariant()
$vertical = [int]($Orientation -eq 'vertical')
$version = 4 + $vertical
$build = Join-Path $root "build/zero-$Side-$Orientation-$Plan-$SpanDeg"
$hook = (Join-Path $PSScriptRoot 'zero.cmake').Replace('\','/')
$argsCmake = @('-G','Ninja','-S',$root,'-B',$build,'-DCMAKE_BUILD_TYPE=Debug',
    "-DCMAKE_MAKE_PROGRAM=$ninja","-DCMAKE_PROJECT_control-2026_INCLUDE:FILEPATH=$hook",
    "-DZERO_SIDE=$busMask","-DZERO_PLAN=$($Plan.ToUpperInvariant())",
    "-DZERO_VERTICAL=$vertical","-DZERO_SPAN=$SpanDeg",'-DSYSID_INIT_ALL=OFF','-DSYSID_RIGHT_CAN_DIAG=OFF','-DSYSID_LEFT_MAKEUP=OFF')
& $cmake @argsCmake
if ($LASTEXITCODE -ne 0) { throw 'Zero configure failed' }
$commands = Get-Content -LiteralPath (Join-Path $build 'compile_commands.json') -Raw | ConvertFrom-Json
$runner = @($commands | Where-Object { $_.file -match 'motor_sysid_zero[/\\]zero\.c$' })
$entry = @($commands | Where-Object { $_.file -match 'motor_sysid[/\\]robot\.c$' })
$log = @($commands | Where-Object { $_.file -match 'motor_sysid[/\\]vofa_watch\.c$' })
if ($log.Count -ne 1 -or $log[0].command -notmatch "SYSID_VOFA_VERSION=$version" -or
    $runner[0].command -notmatch "ZERO_VERTICAL=$vertical" -or $runner[0].command -notmatch "ZERO_SPAN=$SpanDeg" -or
    $runner.Count -ne 1 -or $runner[0].command -notmatch "ZERO_PLAN=PLAN_$($Plan.ToUpperInvariant())" -or
    $runner[0].command -notmatch "SYSID_TEST_SIDES=$busMask" -or
    $entry.Count -ne 1 -or $entry[0].command -notmatch 'SYSID_HORIZONTAL=1' -or
    ($commands.file -match 'motor_sysid[/\\]right_can_diag\.c$')) {
    throw 'Wrong runner in the build. Check the zero CMake include.'
}
& $cmake --build $build --target control-2026.elf -j 6
if ($LASTEXITCODE -ne 0) { throw 'Zero build failed' }
Write-Output (Join-Path $build 'control-2026.elf')
