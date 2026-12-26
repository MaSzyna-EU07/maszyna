<#
.SYNOPSIS
Makes a game folder for a test run that can't change the game data it runs on.

.DESCRIPTION
The folders of the data (models, sounds, ...) become junctions to the game data, such as an SVN working copy, so they
take no space. Whatever a run may write into goes into real folders of its own:

- scenery: its root files are copied (without the .sbt caches, which the run neither reads nor writes), the subfolders
  named by -CopyScenery are copied, the rest are junctions; an editor self-test saves only into the copied ones. Its
  cache folders logic, source and shapes are never junctions: they are real folders of the run, empty unless named by
  -CopyScenery. The game writes the shared segments of its logic caches, the packages of world.source and the shared
  shape caches there, and removes the segments no cache of the folder names any more, so through a junction a run of
  another build would rewrite the caches of the data and delete those the data's own build wrote;
- textures, terrain, dynamic: the same, with -CopyTextures, -CopyTerrain and -CopyDynamic. The editor saves a
  heightmap terrain into terrain\<name>, and tests\scenarios\run.py writes its vehicle variants into
  dynamic\<vehicle dir>, so those are to be copied for such a test;
- scripts: the same, with scripts\kilometry always a real folder of its own (copied when the data has it): the Python
  cab screens of some vehicles write their mileage there. A vehicle whose screen keeps it in dynamic\<vehicle
  dir>\kilometry writes through the junction unless its folder is named in -CopyDynamic;
- a name may be a path of subfolders, such as -CopyDynamic pkp\e6act_v2: the folders on the way (pkp) are real
  folders with their files copied and their other subfolders junctions, and only the last one is copied whole. Name
  the vehicle folder rather than pkp, which would copy every vehicle of it;
- appdata and localappdata: the profile and the caches of the run (Start-TestGame.ps1 points APPDATA and LOCALAPPDATA
  at them), so the player's own %APPDATA%\MaSzyna\eu07.ini is never read and nothing is written into the player's
  profile;
- eu07.base.ini: the eu07.ini of the data with the settings that keep a run from writing through the junctions
  (convertmodels 0, file.binary.terrain no), a window that draws nothing (fullscreen no, gfxrenderer null: a run takes
  neither the user's screen nor the mouse, whose moves would turn the camera the black box records) and the lines of
  -IniLines after it, which win; a run that is to draw (a measurement, a screenshot) names its renderer there.

python64 (the Python of the game, which the build puts next to the binary) is a junction to the one in -Binaries;
without it the Python screens don't start. .testgame records where the data is, for the check of Start-TestGame.ps1.

A junction is followed by whatever writes into it, so remove the folder with Remove-TestGame.ps1 only, which takes
the junctions off before it deletes anything. When the making fails half way, what was made is removed that way.

Junctions need no administrator rights and no Developer Mode, unlike symbolic links, but they work on local NTFS
volumes only: the test folder can't be on FAT or exFAT, and the data can't be on a network share.

.EXAMPLE
.\New-TestGame.ps1 -Data C:\games\pctga -Destination C:\games\test-foliage -Shaders C:\src\maszyna\shaders `
    -CopyScenery linia053_wrzosy -CopyTextures l61_plants -Binaries C:\src\maszyna\build\bin\RelWithDebInfo `
    -IniLines 'vsync no', 'gfxrenderer full'
#>
param(
    [Parameter(Mandatory = $true)] [string] $Data,
    [Parameter(Mandatory = $true)] [string] $Destination,
    [string] $Shaders = '',
    [string[]] $CopyScenery = @(),
    [string[]] $CopyTextures = @(),
    [string[]] $CopyTerrain = @(),
    [string[]] $CopyDynamic = @(),
    [string] $Binaries = '',
    [string[]] $IniLines = @()
)
$ErrorActionPreference = 'Stop'

if (-not (Test-Path (Join-Path $Data 'eu07.ini'))) { throw "no eu07.ini in $Data, it doesn't look like game data" }
if (Test-Path $Destination) { throw "$Destination exists already; pick a new folder or remove it with Remove-TestGame.ps1" }
if ($Shaders -eq '') { $Shaders = Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) 'shaders' }
if (-not (Test-Path $Shaders)) { throw "no shaders in $Shaders" }
if ($Binaries -ne '' -and -not (Test-Path $Binaries)) { throw "no folder $Binaries" }
$Data = (Resolve-Path $Data).Path
$Shaders = (Resolve-Path $Shaders).Path

# a test folder inside the data would get a junction to itself, and the check after each run would find its own files
$full = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Destination).TrimEnd('\')
foreach ($root in $Data, $Shaders) {
    $inside = $full.StartsWith($root.TrimEnd('\') + '\', [System.StringComparison]::OrdinalIgnoreCase)
    if ($inside -or $full.Equals($root.TrimEnd('\'), [System.StringComparison]::OrdinalIgnoreCase)) {
        throw "$Destination is inside $root, so it would link to itself and every run would fail its check; pick a folder outside it"
    }
}

# a name of -Copy*: a subfolder, or a path of them such as pkp\e6act_v2, and nothing that leads out of the folder
function ConvertTo-CopyPath([string] $Name, [string] $Path) {
    $clean = ($Path -replace '/', '\').Trim('\')
    $parts = $clean -split '\\'
    if ($clean -eq '' -or [System.IO.Path]::IsPathRooted($clean) -or $parts -contains '..' -or $parts -contains '.') {
        throw "'$Path' isn't a subfolder of $Name; name one, or a path of them such as pkp\e6act_v2"
    }
    $clean
}

# folders filled the way scenery is, with the subfolders to copy and the root files to leave out
$split = [ordered]@{
    'scenery'  = @{ Copied = $CopyScenery; Excluded = @('*.sbt'); Own = @('logic', 'source', 'shapes') }
    'textures' = @{ Copied = $CopyTextures; Excluded = @(); Own = @() }
    'terrain'  = @{ Copied = $CopyTerrain; Excluded = @(); Own = @() }
    'dynamic'  = @{ Copied = $CopyDynamic; Excluded = @(); Own = @() }
    'scripts'  = @{ Copied = @('kilometry'); Excluded = @(); Own = @() }
}
foreach ($name in $split.Keys) {
    $split[$name].Copied = @(foreach ($copy in $split[$name].Copied) { ConvertTo-CopyPath $name $copy })
}
# folders of a run's own output, and the Python of the build
$skip = @('shaders', 'logs', 'screenshots', 'crashdumps', 'physicslog', 'python64', '.svn')

# the files of the folder itself copied, but the excluded ones
function Copy-FolderFiles([string] $Source, [string] $Target, [string[]] $Excluded) {
    foreach ($file in Get-ChildItem -LiteralPath $Source -File -Force) {
        $left = $false
        foreach ($pattern in $Excluded) { if ($file.Name -like $pattern) { $left = $true } }
        if (-not $left) { Copy-Item -LiteralPath $file.FullName $Target }
    }
}

# of the paths of subfolders those which lead through the folder of the name, from it on
function Get-PathsWithin([string] $Name, [string[]] $Paths) {
    $prefix = $Name + '\'
    foreach ($path in $Paths) {
        if ($path.StartsWith($prefix, [System.StringComparison]::OrdinalIgnoreCase)) { $path.Substring($prefix.Length) }
    }
}

# a real folder: its files copied (but the excluded ones), the subfolders named in $Copied copied whole, the ones on the
# way to a named subfolder made the same way, those named in $Own made empty, the other subfolders junctions
function New-SplitFolder([string] $Source, [string] $Target, [string[]] $Copied, [string[]] $Excluded, [string[]] $Own = @()) {
    New-Item -ItemType Directory $Target | Out-Null
    if (-not (Test-Path -LiteralPath $Source)) { return }
    Copy-FolderFiles $Source $Target $Excluded
    foreach ($folder in Get-ChildItem -LiteralPath $Source -Directory -Force) {
        $path = Join-Path $Target $folder.Name
        $within = @(Get-PathsWithin $folder.Name $Copied)
        if ($Copied -contains $folder.Name) { Copy-Item -LiteralPath $folder.FullName $path -Recurse }
        elseif ($within.Count -gt 0) { New-SplitFolder $folder.FullName $path $within @() }
        elseif ($Own -contains $folder.Name) { New-Item -ItemType Directory $path | Out-Null }
        else { New-Item -ItemType Junction -Path $path -Target $folder.FullName | Out-Null }
    }
}

# the mark goes in before the first junction, so Remove-TestGame.ps1 takes a half made folder off as well
New-Item -ItemType Directory $Destination | Out-Null
$Destination = (Resolve-Path $Destination).Path
[System.IO.File]::WriteAllText((Join-Path $Destination '.testgame'), "data=$Data`r`nshaders=$Shaders`r`n")

try {
    foreach ($folder in Get-ChildItem $Data -Directory -Force) {
        if ($split.Contains($folder.Name) -or $skip -contains $folder.Name) { continue }
        New-Item -ItemType Junction -Path (Join-Path $Destination $folder.Name) -Target $folder.FullName | Out-Null
    }
    New-Item -ItemType Junction -Path (Join-Path $Destination 'shaders') -Target $Shaders | Out-Null

    foreach ($name in $split.Keys) {
        $source = Join-Path $Data $name
        New-SplitFolder $source (Join-Path $Destination $name) $split[$name].Copied $split[$name].Excluded $split[$name].Own
        foreach ($copy in $split[$name].Copied) {
            if (-not (Test-Path -LiteralPath (Join-Path $source $copy))) { Write-Warning "$name\$copy isn't in the data, nothing copied" }
        }
    }
    # the cab screens write into scripts\kilometry, so it's the run's own even where the data has none
    $kilometry = Join-Path $Destination 'scripts\kilometry'
    if (-not (Test-Path -LiteralPath $kilometry)) { New-Item -ItemType Directory $kilometry | Out-Null }

    New-Item -ItemType Directory (Join-Path $Destination 'appdata') | Out-Null
    New-Item -ItemType Directory (Join-Path $Destination 'localappdata') | Out-Null

    foreach ($file in Get-ChildItem $Data -File -Filter 'eu07_input-*.ini') { Copy-Item $file.FullName $Destination }
    # the libraries the game loads from its folder, when they aren't next to the binary, and its Python
    $python = ''
    if ($Binaries -ne '') {
        foreach ($file in Get-ChildItem $Binaries -File -Filter '*.dll') { Copy-Item $file.FullName $Destination }
        $python = Join-Path $Binaries 'python64'
    }
    if ($python -ne '' -and (Test-Path $python)) {
        New-Item -ItemType Junction -Path (Join-Path $Destination 'python64') -Target (Resolve-Path $python).Path | Out-Null
    }
    else {
        Write-Warning "no python64 in -Binaries, so the Python screens won't start in the runs"
    }

    # later keys win, so the safety settings and the lines of the test come after the shipped ones
    $ini = [System.IO.File]::ReadAllText((Join-Path $Data 'eu07.ini'))
    $ini += "`r`n// test game: nothing written through the junctions into the data`r`nconvertmodels 0`r`nfile.binary.terrain no`r`n"
    $ini += "// test game: a window that draws nothing, unless -IniLines names a renderer`r`nfullscreen no`r`ngfxrenderer null`r`n"
    foreach ($line in $IniLines) { $ini += "$line`r`n" }
    [System.IO.File]::WriteAllText((Join-Path $Destination 'eu07.base.ini'), $ini)
}
catch {
    $failure = $_
    Write-Warning "making $Destination failed, what was made is taken off: $($failure.Exception.Message)"
    try { & (Join-Path $PSScriptRoot 'Remove-TestGame.ps1') -Game $Destination | Out-Null }
    catch { Write-Warning "and it couldn't be removed: $($_.Exception.Message); remove it with Remove-TestGame.ps1" }
    throw $failure
}

"test game made: $Destination"
$copied = foreach ($name in $split.Keys) { "$name [$($split[$name].Copied -join ', ')]" }
"copied: $($copied -join ', ')"
