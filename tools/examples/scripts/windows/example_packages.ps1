
function Get-ExamplePackages([string]$Category)
{
    [string]$sourceGroup = if ($Category -eq "Showcase")
    {
        "showcases"
    }
    else
    {
        "api"
    }
    [string]$root = Join-Path $script:Root "examples/$sourceGroup"
    [System.IO.DirectoryInfo[]]$directories = @(Get-ChildItem -LiteralPath $root -Directory)
    [string[]]$packages = @(
        foreach ($directory in $directories)
        {
            [string]$source = Join-Path $directory.FullName "main.odin"
            if (Test-Path -LiteralPath $source -PathType Leaf)
            {
                if ($directory.Name -cnotmatch '^[a-z][a-z0-9_]*$')
                {
                    [Console]::Error.WriteLine("Invalid example package path: $source")
                    exit 2
                }
                $directory.Name
            }
        }
    )
    if ($packages.Count -eq 0)
    {
        [Console]::Error.WriteLine("No example packages in $root")
        exit 2
    }
    [Array]::Sort($packages, [StringComparer]::Ordinal)
    return $packages
}

function Assert-ExamplePackage([string]$Package, [string]$Category)
{
    [string]$sourceGroup = if ($Category -eq "Showcase")
    {
        "showcases"
    }
    else
    {
        "api"
    }
    if ($Package -cnotmatch '^[a-z][a-z0-9_]*$' -or
        -not (Test-Path -LiteralPath (Join-Path $script:Root "examples/$sourceGroup/$Package/main.odin") -PathType Leaf))
    {
        [Console]::Error.WriteLine("Unknown example package: $Package")
        exit 2
    }
}

function Get-ExampleBinary([string]$Package, [string]$Configuration, [string]$Precision, [string]$Category)
{
    [string]$artifactGroup = if ($Category -eq "Showcase")
    {
        "showcases"
    }
    else
    {
        "examples"
    }
    $profilePath = $Configuration.ToLowerInvariant()
    if ($Precision -eq "Mixed64")
    {
        $profilePath = Join-Path $profilePath "mixed64"
    }
    return (Join-Path $script:Root "build/$artifactGroup/$profilePath/$Package.exe")
}
