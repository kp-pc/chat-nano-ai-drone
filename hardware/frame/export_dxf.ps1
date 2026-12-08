param(
    [string]$OutFile = "unibody_50_pi5_usbc.dxf"
)

$scad = Join-Path $PSScriptRoot "unibody_50_pi5_usbc.scad"
$tmp = Join-Path $PSScriptRoot "_export_2d.scad"
"use <unibody_50_pi5_usbc.scad>`nprojection(cut = false) frame_2d();" | Set-Content -Path $tmp -Encoding UTF8
openscad -o (Join-Path $PSScriptRoot $OutFile) $tmp
Remove-Item $tmp -ErrorAction SilentlyContinue
Write-Host "Exported $OutFile"