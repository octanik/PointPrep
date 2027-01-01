<#
Builds the Windows package: a zip in out\ with one program file that needs no .NET and no installation.

  packaging\windows.ps1                                   PointPrep-<version>-win-x64-unsigned.zip, for testing
  packaging\windows.ps1 -SigningMetadata <metadata.json>  PointPrep-<version>-win-x64.zip, signed for a release

Signed with Azure Artifact Signing (formerly Trusted Signing). metadata.json names the signing account, and is kept outside the
repository. It needs the client tools (winget install Microsoft.Azure.ArtifactSigningClientTools), the Windows SDK and "az login".
#>
param([string]$SigningMetadata)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
$version = ([xml](Get-Content "$root\Directory.Build.props" -Raw)).SelectSingleNode('//Version').InnerText
$name = "PointPrep-$version-win-x64" + $(if (-not $SigningMetadata) { '-unsigned' })
$build = "$root\out\build-win-x64"
$package = "$root\out\$name"

function Invoke-Tool([string]$Tool, [string[]]$Arguments) {
    & $Tool @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Tool failed ($LASTEXITCODE)." }
}

# What signing needs is looked for first, not after the build.
if ($SigningMetadata) {
    $SigningMetadata = (Resolve-Path $SigningMetadata).Path
    $signtool = Get-ChildItem "${env:ProgramFiles(x86)}\Windows Kits\10\bin\10.*\x64\signtool.exe" -ErrorAction SilentlyContinue |
        Sort-Object { [version]$_.Directory.Parent.Name } | Select-Object -Last 1
    if (-not $signtool) { throw 'signtool.exe is missing: install the Windows SDK.' }
    $library = "$env:LOCALAPPDATA\Microsoft\MicrosoftArtifactSigningClientTools\Azure.CodeSigning.Dlib.dll"
    if (-not (Test-Path $library)) { throw 'Install the client tools: winget install Microsoft.Azure.ArtifactSigningClientTools' }
}

foreach ($old in $build, $package, "$package.zip") { if (Test-Path $old) { Remove-Item $old -Recurse -Force } }
Invoke-Tool dotnet @('publish', "$root\src\PointPrep.App", '-c', 'Release', '-r', 'win-x64', '--self-contained', '-o', $build,
    '-p:PublishSingleFile=true', '-p:IncludeNativeLibrariesForSelfExtract=true', '-p:EnableCompressionInSingleFile=true', '-p:DebugType=none')

New-Item -ItemType Directory $package | Out-Null
Copy-Item "$build\PointPrep.exe", "$root\LICENSE" $package
Copy-Item "$PSScriptRoot\licenses" "$package\licenses" -Recurse

if ($SigningMetadata) {
    $exe = "$package\PointPrep.exe"
    Invoke-Tool $signtool.FullName @('sign', '/fd', 'SHA256', '/tr', 'http://timestamp.acs.microsoft.com', '/td', 'SHA256',
        '/d', 'PointPrep', '/dlib', $library, '/dmdf', $SigningMetadata, $exe)
    $signature = Get-AuthenticodeSignature $exe
    # The certificates are valid for three days only: without a time stamp the signature would end with them.
    if ($signature.Status -ne 'Valid' -or -not $signature.TimeStamperCertificate) { throw "The signature is not valid: $($signature.StatusMessage)" }
    "Signed by $($signature.SignerCertificate.Subject)"
}
else { Write-Warning 'Not signed: only for testing.' }

Compress-Archive $package "$package.zip"
Get-FileHash "$package.zip" | Format-List Path, Hash
