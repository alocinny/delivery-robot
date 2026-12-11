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
& (Join-Path $PSScriptRoot 'robot-fabric-isaac\run-mvp.ps1') @PSBoundParameters
exit $LASTEXITCODE
