[CmdletBinding()]
param(
    [ValidateSet('right','left')] [string]$Side = 'left',
    [ValidateSet('part1','part2','makeup','retest','check','grid','dynamic','full','extended','extended-grid','extended-dynamic')] [string]$Plan = 'part1'
)

$ErrorActionPreference = 'Stop'
if ($Plan -in @('makeup','retest') -and $Side -ne 'right') { throw 'These supplements are for the right leg only.' }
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
$Plan = $Plan.ToLowerInvariant()
$Side = $Side.ToLowerInvariant()
$planFlag = $Plan.Replace('-','_').ToUpperInvariant()
$build = Join-Path $root "build/spring-$Side-$Plan"
$hook = (Join-Path $PSScriptRoot 'spring.cmake').Replace('\','/')
$argsCmake = @('-G','Ninja','-S',$root,'-B',$build,'-DCMAKE_BUILD_TYPE=Debug',
    "-DCMAKE_MAKE_PROGRAM=$ninja","-DCMAKE_PROJECT_control-2026_INCLUDE:FILEPATH=$hook",
    "-DSPRING_SIDE=$busMask","-DSPRING_PLAN=$planFlag",
    '-DSYSID_INIT_ALL=OFF','-DSYSID_RIGHT_CAN_DIAG=OFF','-DSYSID_LEFT_MAKEUP=OFF')
& $cmake @argsCmake
if ($LASTEXITCODE -ne 0) { throw 'Spring-on configure failed' }
$commands = Get-Content -LiteralPath (Join-Path $build 'compile_commands.json') -Raw | ConvertFrom-Json
$runner = @($commands | Where-Object { $_.file -match 'motor_sysid_spring[/\\]spring\.c$' })
$entry = @($commands | Where-Object { $_.file -match 'motor_sysid[/\\]robot\.c$' })
$watch = @($commands | Where-Object { $_.file -match 'motor_sysid[/\\]vofa_watch\.c$' })
if ($watch.Count -ne 1 -or $watch[0].command -match 'SYSID_VOFA_VERSION=|SYSID_INIT_ALL=1' -or
    $runner.Count -ne 1 -or $runner[0].command -notmatch "SPRING_$planFlag=1" -or
    $runner[0].command -notmatch "SYSID_TEST_SIDES=$busMask" -or
    $entry.Count -ne 1 -or $entry[0].command -notmatch 'SYSID_HORIZONTAL=1' -or
    ($commands.file -match 'motor_sysid(_horizontal|_zero)[/\\]|motor_sysid[/\\]right_can_diag\.c$')) {
    throw 'Wrong runner in the build. Check the spring-on CMake include.'
}
& $cmake --build $build --target control-2026.elf -j 6
if ($LASTEXITCODE -ne 0) { throw 'Spring-on build failed' }
Write-Output (Join-Path $build 'control-2026.elf')
