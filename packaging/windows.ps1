<#
Builds the Windows package: out\PointPrep-<version>-win-x64.zip with one program file that needs no .NET.

  packaging\windows.ps1                                          not signed, for testing
  packaging\windows.ps1 -CertificateThumbprint <SHA-1 thumbprint>   signed with a certificate of the Windows certificate store

The certificate and its password stay in Windows or on the key; nothing of them is written here.
#>
param(
    [string]$CertificateThumbprint,
    [string]$TimestampUrl = 'http://timestamp.digicert.com'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
$version = ([xml](Get-Content "$root\Directory.Build.props" -Raw)).SelectSingleNode('//Version').InnerText
$name = "PointPrep-$version-win-x64"
$build = "$root\out\build-win-x64"
$package = "$root\out\$name"

function Invoke-Tool([string]$Tool, [string[]]$Arguments) {
    & $Tool @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Tool failed ($LASTEXITCODE)." }
}

foreach ($old in $build, $package, "$package.zip") { if (Test-Path $old) { Remove-Item $old -Recurse -Force } }
Invoke-Tool dotnet @('publish', "$root\src\PointPrep.App", '-c', 'Release', '-r', 'win-x64', '--self-contained', '-o', $build,
    '-p:PublishSingleFile=true', '-p:IncludeNativeLibrariesForSelfExtract=true', '-p:EnableCompressionInSingleFile=true', '-p:DebugType=none')

New-Item -ItemType Directory $package | Out-Null
Copy-Item "$build\PointPrep.exe", "$root\LICENSE" $package
Copy-Item "$PSScriptRoot\licenses" "$package\licenses" -Recurse

if ($CertificateThumbprint) {
    $signtool = Get-ChildItem "${env:ProgramFiles(x86)}\Windows Kits\10\bin\*\x64\signtool.exe" | Sort-Object { [version]$_.Directory.Parent.Name } | Select-Object -Last 1
    if (-not $signtool) { throw 'signtool.exe is missing: install the Windows SDK.' }
    Invoke-Tool $signtool.FullName @('sign', '/sha1', $CertificateThumbprint, '/fd', 'SHA256', '/tr', $TimestampUrl, '/td', 'SHA256', '/d', 'PointPrep', "$package\PointPrep.exe")
    Invoke-Tool $signtool.FullName @('verify', '/pa', "$package\PointPrep.exe")
}
else { Write-Warning 'Not signed: Windows warns about it when it is downloaded.' }

Compress-Archive $package "$package.zip"
Get-FileHash "$package.zip" | Format-List Path, Hash
