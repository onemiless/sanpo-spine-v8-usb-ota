param(
    [string]$RootPath = (Split-Path -Parent $PSScriptRoot),
    [ValidateSet('Debug','Release')][string]$Configuration = 'Release',
    [string]$CubeIDEPath = 'D:\stm32cube\stm32cubeide\STM32CubeIDE_2.2.0\STM32CubeIDE'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $RootPath).Path
$ide = Join-Path $CubeIDEPath 'stm32cubeidec.exe'
if (!(Test-Path -LiteralPath $ide)) { throw 'Pass -CubeIDEPath with the STM32CubeIDE installation directory.' }
$gcc = Get-ChildItem -LiteralPath (Join-Path $CubeIDEPath 'plugins') -Directory -Filter '*gnu-tools-for-stm32*' | Sort-Object Name -Descending | Select-Object -First 1
$make = Get-ChildItem -LiteralPath (Join-Path $CubeIDEPath 'plugins') -Directory -Filter '*externaltools.make*' | Sort-Object Name -Descending | Select-Object -First 1
if (!$gcc -or !$make) { throw 'STM32CubeIDE ARM GCC and Make plugins are required.' }
$env:Path = (Join-Path $gcc.FullName 'tools\bin') + ';' + (Join-Path $make.FullName 'tools\bin') + ';' + $env:Path
$projects = @(Get-ChildItem -LiteralPath $root -Directory | Where-Object { Test-Path -LiteralPath (Join-Path $_.FullName '.project') })
$cacheBase = $root
$cachePrefix = '.ide'
if (Test-Path -LiteralPath (Join-Path $root '.project')) {
    $projects = @((Get-Item -LiteralPath $root))
    # Eclipse cannot import a project that contains the active workspace.
    $cacheBase = Split-Path -Parent $root
    $cachePrefix = '.' + (Split-Path -Leaf $root) + '.ide'
}
if (!$projects.Count) { throw 'No CubeIDE projects found under RootPath.' }
$projects = @($projects | Sort-Object @{Expression={if ($_.Name.StartsWith('loop_function')) {0} else {1}}},Name)
$argsList = @('--launcher.suppressErrors','-nosplash','-application','org.eclipse.cdt.managedbuilder.core.headlessbuild',
    '-configuration',(Join-Path $cacheBase ($cachePrefix + '_config')),'-data',(Join-Path $cacheBase ($cachePrefix + '_workspace')))
foreach ($project in $projects) { $argsList += @('-import',$project.FullName) }
foreach ($project in $projects) {
    [xml]$definition = Get-Content -LiteralPath (Join-Path $project.FullName '.project')
    $argsList += @('-cleanBuild',($definition.projectDescription.name + '/' + $Configuration))
}
$log = Join-Path $root ('build-' + $Configuration + '.log')
& $ide @argsList *> $log
$exitCode = $LASTEXITCODE
Get-Content -LiteralPath $log -Tail 16
$failures = Select-String -LiteralPath $log -Pattern 'error:|fatal error|Cannot run program|No Project matched|No Config matched|doesn.t appear to be a CDT project|Build Failed|make.*\*\*\*'
if ($exitCode -ne 0 -or $failures) { throw "Build failed. See $log" }
foreach ($project in $projects) {
    [xml]$definition = Get-Content -LiteralPath (Join-Path $project.FullName '.project')
    $name = $definition.projectDescription.name
    $artifact = if ($name.StartsWith('loop_function')) { 'lib' + $name + '.a' } else { $name + '.elf' }
    if (!(Test-Path -LiteralPath (Join-Path $project.FullName ($Configuration + '/' + $artifact)))) { throw "Missing artifact: $artifact" }
}
Write-Output "Build verified: $log"
