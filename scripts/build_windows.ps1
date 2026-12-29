param(
    [Parameter(Mandatory=$true)][string]$EigenDir,
    [string]$OutputDir = (Join-Path $PSScriptRoot '..\bin\windows-x64')
)
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$eigen = (Resolve-Path -LiteralPath $EigenDir).Path
if (-not (Test-Path -LiteralPath (Join-Path $eigen 'Eigen\Core'))) {
    throw 'Pass the Eigen directory containing Eigen\Core.'
}
$compiler = (Get-Command 'g++.exe' -ErrorAction Stop).Source
New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
$out = (Resolve-Path -LiteralPath $OutputDir).Path
$work = Join-Path $out ('objects-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $work | Out-Null
$flags = @('-std=c++17','-O2','-pthread','-I',(Join-Path $root 'include'),'-isystem',$eigen)
$objects = @()
try {
    foreach ($unit in @('src\geometry','src\dynamics','src\filter','src\measurements','src\schmidt','src\decoder','src\odometry','src\map','include\ikd-Tree\ikd_Tree')) {
        $obj = Join-Path $work ((Split-Path $unit -Leaf)+'.o')
        $objects += $obj
        & $compiler @flags -c (Join-Path $root ($unit+'.cpp')) -o $obj
        if ($LASTEXITCODE) {throw "Compilation failed for $unit"}
    }
    foreach ($unit in @('tests\test','src\replay')) {
        $exe = Join-Path $work ('lodestar_'+(Split-Path $unit -Leaf)+'.exe')
        & $compiler @flags -static -s (Join-Path $root ($unit+'.cpp')) @objects -o $exe
        if ($LASTEXITCODE) {throw "Link failed for $unit"}
        if ($unit -eq 'tests\test') {
            & $exe
            if ($LASTEXITCODE) {throw 'Regression failed'}
        } else {
            Copy-Item -LiteralPath $exe -Destination $out -Force
        }
    }
} finally {
    # This unique scratch directory only contains this invocation's .o/.exe files.
    $resolved = (Resolve-Path -LiteralPath $work).Path
    if ((Split-Path $resolved -Parent) -eq $out -and (Split-Path $resolved -Leaf) -match '^objects-[0-9a-f]{32}$') {
        Get-ChildItem -LiteralPath $resolved -File | Where-Object { $_.Extension -in @('.o','.exe') } |
            ForEach-Object { Remove-Item -LiteralPath $_.FullName }
        if (-not (Get-ChildItem -LiteralPath $resolved -Force)) {Remove-Item -LiteralPath $resolved}
    }
}
