param(
    [string]$Mapa = 'Industrial',
    [switch]$TestarBloqueio,
    [string]$PosicaoInicial,
    [switch]$SomentePlataforma,
    [ValidateSet('mapping', 'operation')][string]$ModoRos,
    [string]$MapaRos,
    [switch]$CompilarRos,
    [string]$ManifestoPixi = 'C:\IsaacSim-ros_workspaces\jazzy_ws\pixi.toml'
)
$ErrorActionPreference = 'Stop'
$repository = Split-Path -Parent $PSScriptRoot
$pixiCommand = Get-Command pixi.exe -ErrorAction SilentlyContinue
$pixi = if ($pixiCommand) { $pixiCommand.Source } else { Join-Path $env:LOCALAPPDATA 'pixi\bin\pixi.exe' }
if (-not (Test-Path -LiteralPath $pixi -PathType Leaf)) { throw 'Pixi indisponível no Windows.' }
if (-not (Test-Path -LiteralPath $ManifestoPixi -PathType Leaf)) {
    throw "Manifesto Pixi não encontrado: $ManifestoPixi. Informe -ManifestoPixi."
}
$manifest = (Resolve-Path -LiteralPath $ManifestoPixi).Path
if ($CompilarRos) {
    Push-Location $repository
    try {
        & $pixi run --frozen --manifest-path $manifest colcon --log-base (Join-Path $repository 'log') build --merge-install --base-paths (Join-Path $repository 'src') --build-base (Join-Path $repository 'build') --install-base (Join-Path $repository 'install')
        exit $LASTEXITCODE
    } finally {
        Pop-Location
    }
}
if ($ModoRos -and $SomentePlataforma) { throw 'Escolha -ModoRos ou -SomentePlataforma.' }
if ($ModoRos -eq 'operation' -and -not $MapaRos) { throw 'Informe -MapaRos com o YAML salvo pelo SLAM.' }
if ($MapaRos -and $ModoRos -ne 'operation') { throw '-MapaRos se aplica a -ModoRos operation.' }
$env:FACTORY_ROS_MODE = $null
$env:FACTORY_ROS_MAP = $null
if ($ModoRos) {
    $setup = Join-Path $repository 'install\local_setup.bat'
    if (-not (Test-Path -LiteralPath $setup -PathType Leaf)) {
        throw 'Workspace ROS ausente. Compile com .\run-mvp.ps1 -CompilarRos.'
    }
    $env:FACTORY_ROS_MODE = $ModoRos
    if ($MapaRos) { $env:FACTORY_ROS_MAP = (Resolve-Path -LiteralPath $MapaRos).Path }
}
$env:FACTORY_RUN = Join-Path $PSScriptRoot ('runs\' + (Get-Date -Format yyyyMMdd-HHmmss-fff))
$env:FACTORY_PLATFORM_ONLY = [int]($SomentePlataforma.IsPresent -or [bool]$ModoRos)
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



