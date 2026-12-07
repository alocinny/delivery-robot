param(
    [string]$Mapa = 'Industrial',
    [switch]$TestarBloqueio,
    [string]$PosicaoInicial
)

$ErrorActionPreference = 'Stop'
& (Join-Path $PSScriptRoot 'robot-fabric-isaac\run-mvp.ps1') @PSBoundParameters
exit $LASTEXITCODE
