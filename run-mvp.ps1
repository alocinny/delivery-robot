param(
    [string]$Mapa = 'Industrial',
    [switch]$TestarBloqueio,
    [string]$PosicaoInicial,
    [switch]$SomentePlataforma
)

$ErrorActionPreference = 'Stop'
& (Join-Path $PSScriptRoot 'robot-fabric-isaac\run-mvp.ps1') @PSBoundParameters
exit $LASTEXITCODE
