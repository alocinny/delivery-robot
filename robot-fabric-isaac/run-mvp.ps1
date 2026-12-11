param([string]$Mapa = 'Industrial', [switch]$TestarBloqueio, [string]$PosicaoInicial, [switch]$SomentePlataforma)
$ErrorActionPreference = 'Stop'
$pixi = Join-Path $env:LOCALAPPDATA 'pixi\bin\pixi.exe'
$manifest = 'C:\IsaacSim-ros_workspaces\jazzy_ws\pixi.toml'
$env:FACTORY_RUN = Join-Path $PSScriptRoot ('runs\' + (Get-Date -Format yyyyMMdd-HHmmss-fff))
$env:FACTORY_PLATFORM_ONLY = [int]$SomentePlataforma.IsPresent
$env:FACTORY_BLOCK = [int]$TestarBloqueio.IsPresent
if ($Mapa -notin @('Industrial','Original','Empilhadeiras') -and $Mapa -notmatch '^https://') {
    $Mapa = (Resolve-Path -LiteralPath $Mapa -ErrorAction Stop).Path
}
$env:FACTORY_MAP = $Mapa
$env:FACTORY_SPAWN = $null
if ($PosicaoInicial) {
    $xyz = @($PosicaoInicial.Split(',') | ForEach-Object {
        [double]::Parse($_, [Globalization.CultureInfo]::InvariantCulture)
    })
    if ($xyz.Count -ne 3) { throw 'Use -PosicaoInicial "X,Y,Z" em metros.' }
    $env:FACTORY_SPAWN = ConvertTo-Json -Compress -InputObject $xyz
}
New-Item -ItemType Directory $env:FACTORY_RUN | Out-Null
$env:DEMO_NATIVE_PATH = $env:Path
Write-Host "Evidencias em $env:FACTORY_RUN"
& $pixi run --frozen --manifest-path $manifest python (Join-Path $PSScriptRoot 'runtime\launch.py')
exit $LASTEXITCODE



