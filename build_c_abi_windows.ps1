[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateNotNullOrEmpty()]
    [string]$OdinExe,
    [ValidateNotNullOrEmpty()]
    [string]$VsDevCmd,
    [ValidateNotNullOrEmpty()]
    [string]$LlvmReadObjExe,
    [ValidateSet("Development", "Release")]
    [string]$Configuration = "Release",
    [ValidateSet("Float32", "Mixed64")]
    [string]$Precision = "Float32",
    [ValidateSet("Runtime", "Cooking", "All")]
    [string]$Library = "All",
    [ValidateSet("Shared", "Static", "All")]
    [string]$Linkage = "All"
)
. (Join-Path $PSScriptRoot "tools/abi/scripts/windows/c_abi_windows_common.ps1")
. (Join-Path $PSScriptRoot "tools/build/scripts/windows/odin_build.ps1")

$odin = Resolve-ToolchainOdin $OdinExe $VsDevCmd
$generator = Join-Path $script:Root "tools/abi/generate_abi"
if (-not (Test-Path -LiteralPath $generator -PathType Container))
{
    throw "ABI generator package was not found: $generator"
}
$exportDirectory = "generated/abi"
if ($Precision -eq "Mixed64")
{
    $exportDirectory += "/mixed64"
}
if ($Linkage -ne "Static")
{
    $llvmReadObj = Resolve-ToolchainExecutable "llvm" "bin/llvm-readobj.exe" $LlvmReadObjExe
    $exportVerifier = Join-Path $script:Root "tools/abi/verify_exports"
    if (-not (Test-Path -LiteralPath $exportVerifier -PathType Container))
    {
        throw "Export verifier package was not found: $exportVerifier"
    }
}
Push-Location $script:Root
try
{
    Invoke-Checked $odin @("run", $generator, "-vet", "-warnings-as-errors", "--", "--check")
}
finally
{
    Pop-Location
}
$buildRoot = Get-CAbiBuildRoot $Configuration $Precision
New-Item -ItemType Directory -Force -Path $buildRoot | Out-Null
$commonArguments = @(
    "-define:ENTASIS_PRECISION=$($Precision.ToLowerInvariant())",
    "-collection:entasis=$(Join-Path $script:Root 'src')",
    "-target:$script:OdinTarget",
    "-microarch:$script:OdinMicroarch",
    "-no-entry-point",
    "-thread-count:$script:OdinThreadCount",
    "-vet",
    "-warnings-as-errors"
)
$profileArguments = @(Get-OdinProfileArguments $Configuration)
Write-Host "C_ABI_BUILD_PROFILE configuration=$($Configuration.ToLowerInvariant()) precision=$($Precision.ToLowerInvariant()) library=$($Library.ToLowerInvariant()) linkage=$($Linkage.ToLowerInvariant()) root=$buildRoot"
[string[]]$libraries = @("Runtime", "Cooking")
if ($Library -ne "All")
{
    $libraries = @($Library)
}
foreach ($selected in $libraries)
{
    [string]$name = "entasis"
    [string]$package = Join-Path $script:Root "src/bindings/c"
    if ($selected -eq "Cooking")
    {
        $name = "entasis_cooking"
        $package = Join-Path $script:Root "src/bindings/c/cooking"
    }
    [string]$dll = Join-Path $buildRoot "$name.dll"
    [string]$importLibrary = Join-Path $buildRoot "$name.lib"
    [string]$staticLibrary = Join-Path $buildRoot "${name}_static.lib"
    [string]$pdb = Join-Path $buildRoot "$name.pdb"
    if ($Linkage -ne "Static")
    {
        [string]$defFile = Resolve-RequiredFile (Join-Path $script:Root "$exportDirectory/$name.def") "$selected DEF"
        Write-Host "C_ABI_BUILD_ARTIFACT library=$selected linkage=shared dll=$dll import=$importLibrary pdb=$pdb"
        Remove-Item -LiteralPath $dll, $importLibrary, $pdb, "$dll.obj" -Force -ErrorAction SilentlyContinue
        [string[]]$arguments = @("build", $package, "-build-mode:dll", "-linker:lld", "-out:$dll") + $commonArguments + $profileArguments
        if ($Configuration -eq "Development")
        {
            $arguments += "-pdb-name:$pdb"
        }
        $arguments += "-extra-linker-flags:/DEF:$defFile /IMPLIB:$importLibrary /DEFAULTLIB:libvcruntime.lib /DEFAULTLIB:libucrt.lib"
        Invoke-Checked $odin $arguments
        Push-Location $script:Root
        try
        {
            Invoke-Checked $odin @("run", $exportVerifier, "-vet", "-warnings-as-errors", "--", "--precision", $Precision.ToLowerInvariant(), "--format", "coff", "--tool", $llvmReadObj, $selected.ToLowerInvariant(), $dll)
        }
        finally
        {
            Pop-Location
        }
    }
    if ($Linkage -ne "Shared")
    {
        Write-Host "C_ABI_BUILD_ARTIFACT library=$selected linkage=static path=$staticLibrary"
        Remove-Item -LiteralPath $staticLibrary, "$staticLibrary.obj" -Force -ErrorAction SilentlyContinue
        [string[]]$arguments = @("build", $package, "-build-mode:lib", "-linker:msvc", "-out:$staticLibrary") + $commonArguments + $profileArguments
        Invoke-Checked $odin $arguments
    }
}
Assert-CAbiBuildArtifacts $buildRoot $Configuration $Library $Linkage
Write-Host "C_ABI_BUILD_OK configuration=$($Configuration.ToLowerInvariant()) precision=$($Precision.ToLowerInvariant()) library=$($Library.ToLowerInvariant()) linkage=$($Linkage.ToLowerInvariant()) root=$buildRoot"
