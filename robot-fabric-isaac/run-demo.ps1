param([ValidateSet('1','2')][string]$Mission, [string]$Mapa = 'Industrial')
$ErrorActionPreference = 'Stop'
$pixi = Join-Path $env:LOCALAPPDATA 'pixi\bin\pixi.exe'
$manifest = 'C:\IsaacSim-ros_workspaces\jazzy_ws\pixi.toml'
$env:DEMO_RUN = Join-Path $PSScriptRoot ('runs\' + (Get-Date -Format yyyyMMdd-HHmmss-fff))
$env:DEMO_MISSION = $Mission
if ($Mapa -notin @('Industrial','Original','Empilhadeiras') -and $Mapa -notmatch '^https://') {
    $Mapa = (Resolve-Path -LiteralPath $Mapa -ErrorAction Stop).Path
}
$env:DEMO_MAPA = $Mapa
New-Item -ItemType Directory $env:DEMO_RUN | Out-Null
$env:DEMO_NATIVE_PATH = $env:Path
Write-Host "Evidencias em $env:DEMO_RUN"
& $pixi run --frozen --manifest-path $manifest python (Join-Path $PSScriptRoot 'demo\launch.py')
exit $LASTEXITCODE



