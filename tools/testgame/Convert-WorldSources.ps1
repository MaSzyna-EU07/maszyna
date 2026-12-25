<#
.SYNOPSIS
Migrates the sceneries of a game folder to the packages of the world source, one scenario at a time, each checked to load
to the same scene from its packages as from its text.

.DESCRIPTION
The one-time migration of stage E3 (docs/world-format-eu07.md, section 10). -Game is a folder made by New-TestGame.ps1
from the data to migrate (such as the SVN working copy), so that the root of its scenery folder is a real folder and the
packages go into scenery\source there, never into the data. For each scenario (each .scn of the root of the scenery
folder, or those of -Scenario):

1. eu07 --build-caches <scenario> writes the packages of its maps in their binary form (and its caches, which are removed after the gate, so
   that only the packages take space);
2. a run in --test mode of -TestSeconds from the files (world.source no, world.source.read no, world.binary no);
3. the same run from the packages (world.source yes, world.binary.standalone yes);
4. the gate: every package the build wrote is read in place of its includes in run 3, no package is out of date or
   refused, and the physics logs of the two runs (physicslog yes) are the same, byte for byte: those of the AI drivers
   and the black box, which records every vehicle (the time of the run in its head left out). A scenario with no
   vehicle has none, so only the read of its packages is checked; the summary gives the number of logs compared.

-Output gets summary.txt, one line per scenario (converted, or failed with the reason), the logs of every run under
logs\<scenario> (of a scenario converted only the lines of the world source and of the test, in world.txt), and at the end scenery\source of the game folder, moved there, without the stored files no index of a scenario lists (eu07 -prune-stored-files). A package is named by the first file of its
map and a tag of the include directives it stands for, so scenarios which include the same map with the same directives
share it and those with others get their own. Should a later build still change the files of a package an earlier
scenario read, summary.txt lists that scenario as written over, as its package may no longer stand for it.

Each run gets -TimeoutMinutes and -MemoryLimitGB, and starts only once the machine has -MinFreeGB of memory free. No
scenario is started with less than -MinDiskGB free on the drive of the game folder; the migration stops there. The
window is hidden and the process is ended only by its own id. At the end the data is walked for files changed since the
start (without going into .svn), and any are listed in summary.txt.

The SVN commit of the migration is not made here.

.EXAMPLE
.\New-TestGame.ps1 -Data C:\msz\pctga -Destination C:\msz\migrate-game -Binaries C:\src\maszyna\build\bin\RelWithDebInfo `
    -IniLines 'physicslog yes'
.\Convert-WorldSources.ps1 -Game C:\msz\migrate-game -Exe C:\msz\migrate-game\eu07.exe -Output C:\msz\pctga-migrated
#>
param(
    [Parameter(Mandatory = $true)] [string] $Game,
    [Parameter(Mandatory = $true)] [string] $Exe,
    [Parameter(Mandatory = $true)] [string] $Output,
    [string[]] $Scenario = @(),
    [int] $TestSeconds = 30,
    [int] $TimeoutMinutes = 30,
    [double] $MemoryLimitGB = 6,
    [double] $MinFreeGB = 8,
    [double] $MinDiskGB = 15
)
$ErrorActionPreference = 'Stop'
$mark = Join-Path $Game '.testgame'
if (-not (Test-Path $mark)) { throw "$Game wasn't made by New-TestGame.ps1" }
$data = ((Get-Content $mark) | Where-Object { $_ -like 'data=*' } | Select-Object -First 1).Substring(5)
$scenery = Join-Path $Game 'scenery'
if ((Get-Item $scenery).Attributes -band [System.IO.FileAttributes]::ReparsePoint) { throw "$scenery is a junction; the packages would go into the data" }
New-Item -ItemType Directory -Force $Output | Out-Null
$summary = Join-Path $Output 'summary.txt'
$started = Get-Date
$env:APPDATA = Join-Path $Game 'appdata'
$env:LOCALAPPDATA = Join-Path $Game 'localappdata'
$env:PYTHONDONTWRITEBYTECODE = '1'
$base = Get-Content (Join-Path $Game 'eu07.base.ini') -Raw
if (-not $Scenario) { $Scenario = @(Get-ChildItem $scenery -File -Filter *.scn | ForEach-Object { $_.Name }) }

function Wait-Memory {
    while ((Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory * 1KB -lt $MinFreeGB * 1GB) { Start-Sleep -Seconds 20 }
}

# one run of the game: eu07.ini of the lines, the log and the physics logs into the folder. returns the exit code, or
# 'timeout' / 'memory'
function Invoke-Run([string] $Folder, [string[]] $Lines, [string] $Arguments) {
    New-Item -ItemType Directory -Force $Folder | Out-Null
    [System.IO.File]::WriteAllText((Join-Path $Game 'eu07.ini'), $base + "`r`nmultiplelogs no`r`n" + ($Lines -join "`r`n") + "`r`n")
    $physics = Join-Path $Game 'physicslog'
    if (Test-Path $physics) { Remove-Item -Recurse -Force $physics }
    Remove-Item -Force (Join-Path $Game 'log.txt') -ErrorAction SilentlyContinue
    Wait-Memory
    $process = Start-Process -FilePath $Exe -ArgumentList $Arguments -WorkingDirectory $Game -WindowStyle Hidden -PassThru
    $null = $process.Handle
    $deadline = (Get-Date).AddMinutes($TimeoutMinutes)
    $ended = ''
    while (-not $process.HasExited) {
        Start-Sleep -Milliseconds 500
        $process.Refresh()
        if ((Get-Date) -gt $deadline) { $ended = 'timeout' }
        elseif ($process.PrivateMemorySize64 -gt $MemoryLimitGB * 1GB) { $ended = 'memory' }
        if ($ended) { Stop-Process -Id $process.Id -Force; break }
    }
    $process.WaitForExit()
    Copy-Item (Join-Path $Game 'log.txt') (Join-Path $Folder 'log.txt') -ErrorAction SilentlyContinue
    if (Test-Path $physics) { Copy-Item -Recurse $physics (Join-Path $Folder 'physicslog') }
    if ($ended) { return $ended }
    return $process.ExitCode
}

# the physics logs of the run by name: those of the AI drivers (*.dat), and the black box, which records every vehicle of
# the scenery, as 'blackbox' with the time of the run in its head left out (its name holds the time too)
function Get-PhysicsLogs([string] $Folder) {
    $logs = @{}
    $path = Join-Path $Folder 'physicslog'
    if (-not (Test-Path $path)) { return $logs }
    foreach ($file in Get-ChildItem $path -File -Filter *.dat) { $logs[$file.Name] = (Get-FileHash $file.FullName -Algorithm SHA256).Hash }
    foreach ($file in Get-ChildItem $path -File -Filter *.blackbox) {
        $bytes = [System.IO.File]::ReadAllBytes($file.FullName)
        $head = [System.Text.Encoding]::ASCII.GetString($bytes, 0, [Math]::Min(512, $bytes.Length))
        $time = [regex]::Match($head, '\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}')
        if ($time.Success) { for ($index = $time.Index; $index -lt $time.Index + $time.Length; ++$index) { $bytes[$index] = 0 } }
        $sha = [System.Security.Cryptography.SHA256]::Create()
        $logs['blackbox'] = [System.BitConverter]::ToString($sha.ComputeHash($bytes))
    }
    $logs
}

function Get-LogLines([string] $Folder, [string] $Pattern) {
    $log = Join-Path $Folder 'log.txt'
    if (-not (Test-Path $log)) { return @() }
    @(Select-String -Path $log -Pattern $Pattern -SimpleMatch | ForEach-Object { $_.Line })
}

# the folders of the packages by the lines of the build, and whether the build wrote any of their files
function Get-PackageFolders([string[]] $Lines) {
    foreach ($line in $Lines) {
        if ($line -match '"([^"]+)"') {
            $folder = $Matches[1]
            $changes = if ($line -match 'its files: (\d+) written, \d+ as they were, (\d+) removed') { [int]$Matches[1] + [int]$Matches[2] } else { 0 }
            [pscustomobject]@{ Folder = $folder; Changed = $changes -gt 0 }
        }
    }
}

# the empty string when the physics logs of the run from the files and of the one from the packages are the same, else
# what differs
function Compare-PhysicsLogs([hashtable] $Left, [hashtable] $Right) {
    if ($Left.Count -ne $Right.Count) { return "$($Left.Count) physics logs from the files, $($Right.Count) from the packages" }
    foreach ($vehicle in $Left.Keys) {
        if ($Left[$vehicle] -ne $Right[$vehicle]) { return "the physics log $vehicle differs" }
    }
    return ''
}

# the gate of one scenario: the empty string when it passes, the reason otherwise
function Test-Scenario([string] $Name, [string] $Logs, [ref] $Packages, [ref] $Folders, [ref] $Compared) {
    # the packages in their binary form, which goes into the SVN (world.binary.standalone)
    $built = Invoke-Run (Join-Path $Logs 'build') @('world.binary.standalone yes') "--build-caches $Name"
    $written = @(Get-LogLines (Join-Path $Logs 'build') 'World source written: ') + @(Get-LogLines (Join-Path $Logs 'build') 'taken over from the package written before')
    $Packages.Value = $written.Count
    $Folders.Value = @(Get-PackageFolders $written)
    if ($built -ne 0) { return "the build of the packages ended with $built" }
    if ($written.Count -eq 0) { return 'no package was written' }
    $test = "--test -s $Name --test-timeout $TestSeconds"
    $files = Invoke-Run (Join-Path $Logs 'files') @('world.source no', 'world.source.read no', 'world.binary no') $test
    if ($files -in 'timeout', 'memory') { return "the run from the files: $files" }
    $packed = Invoke-Run (Join-Path $Logs 'packages') @('world.source yes', 'world.binary.standalone yes', 'world.binary no') $test
    if ($packed -in 'timeout', 'memory') { return "the run from the packages: $packed" }
    if ($packed -ne $files) { return "the run from the packages ended with $packed, from the files with $files" }
    # every package the build wrote or took over is read; a package written for an earlier scenario may be read too, when it is
    # current and stands for includes of this one
    $read = @(Get-LogLines (Join-Path $Logs 'packages') 'are read from the package')
    foreach ($folder in $Folders.Value) {
        if (-not ($read | Where-Object { $_.Contains('"' + $folder.Folder + '"') })) { return "the package $($folder.Folder) wasn't read" }
    }
    $refused = @(Get-LogLines (Join-Path $Logs 'packages') 'Bad world source') + @(Get-LogLines (Join-Path $Logs 'packages') 'is out of date (')
    if ($refused.Count -gt 0) { return "a package was refused: $($refused[0])" }
    $left = Get-PhysicsLogs (Join-Path $Logs 'files')
    $right = Get-PhysicsLogs (Join-Path $Logs 'packages')
    $Compared.Value = $left.Count
    return Compare-PhysicsLogs $left $right
}

"migration of $data, $(Get-Date -Format s), $($Scenario.Count) scenarios" | Out-File -Encoding utf8 $summary
$converted = @{}
# the scenarios converted, by the folders of the packages they read
$readers = @{}
$drive = (Get-Item $Game).PSDrive
foreach ($name in $Scenario) {
    if ((Get-PSDrive $drive.Name).Free -lt $MinDiskGB * 1GB) {
        "stopped`t$name`tless than $MinDiskGB GB free on $($drive.Name):" | Out-File -Append -Encoding utf8 $summary
        break
    }
    $logs = Join-Path (Join-Path $Output 'logs') ([System.IO.Path]::GetFileNameWithoutExtension($name))
    $clock = [System.Diagnostics.Stopwatch]::StartNew()
    $packages = 0
    $folders = @()
    $compared = 0
    $reason = Test-Scenario $name $logs ([ref] $packages) ([ref] $folders) ([ref] $compared)
    $seconds = [int]$clock.Elapsed.TotalSeconds
    # the caches of the run (the logic cache with its shared segments, the shapes, the heights) aren't a part of the migration
    Get-ChildItem $scenery -File -Filter *.eu07 | Where-Object { $_.LastWriteTime -gt $started } | Remove-Item -Force
    $segments = Get-Item (Join-Path $scenery 'logic') -ErrorAction SilentlyContinue
    if ($segments -and -not ($segments.Attributes -band [System.IO.FileAttributes]::ReparsePoint)) { Remove-Item -Recurse -Force $segments.FullName }
    foreach ($folder in $folders | Where-Object { $_.Changed }) {
        foreach ($earlier in @($readers[$folder.Folder]) | Where-Object { $_ -and $_ -ne $name }) {
            if ($converted.ContainsKey($earlier)) {
                $converted.Remove($earlier)
                "written over`t$earlier`tits package $($folder.Folder) was written anew for $name" | Out-File -Append -Encoding utf8 $summary
            }
        }
    }
    if ($reason -eq '') {
        # of a scenario converted only the lines of the world source and of the test are kept, as the logs of all would take gigabytes
        foreach ($run in Get-ChildItem $logs -Directory) {
            $log = Join-Path $run.FullName 'log.txt'
            if (Test-Path $log) {
                $kept = @(Get-LogLines $run.FullName 'World source') + @(Get-LogLines $run.FullName 'test: ')
                $kept | Set-Content -Encoding utf8 (Join-Path $run.FullName 'world.txt')
                Remove-Item $log
            }
            Remove-Item -Recurse -Force (Join-Path $run.FullName 'physicslog') -ErrorAction SilentlyContinue
        }
        $converted[$name] = $true
        foreach ($folder in $folders) { $readers[$folder.Folder] = @($readers[$folder.Folder]) + $name }
        # a scenario with no vehicle the test mode drives has no physics log: only the read of its packages is checked
        "converted`t$name`t$packages packages, $compared physics logs the same`t$seconds s" | Out-File -Append -Encoding utf8 $summary
    }
    else {
        "failed`t$name`t$reason`t$seconds s" | Out-File -Append -Encoding utf8 $summary
    }
}
$source = Join-Path $scenery 'source'
# the stored files no index of a scenario lists, which no scenario reads any more (a template or a catenary file a later build of a
# scenario stopped reading); a load never removes one
if (Test-Path $source) {
    $pruned = Start-Process -FilePath $Exe -ArgumentList '-prune-stored-files scenery' -WorkingDirectory $Game -WindowStyle Hidden -PassThru -Wait
    "pruned`tthe stored files no scenario reads`texit code $($pruned.ExitCode)" | Out-File -Append -Encoding utf8 $summary
}
# moved rather than copied, as it may take gigabytes; on the same drive that is a rename
if (Test-Path $source) { Move-Item $source (Join-Path $Output 'source') }
$changed = @(Get-ChildItem -LiteralPath $data -Recurse -Force -Attributes !ReparsePoint -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -notmatch '\\\.svn(\\|$)' -and $_.LastWriteTime -gt $started })
"$($converted.Count) of $($Scenario.Count) converted and standing; files of the data changed during the migration: $($changed.Count)" | Out-File -Append -Encoding utf8 $summary
foreach ($file in $changed) { "changed`t$($file.FullName)" | Out-File -Append -Encoding utf8 $summary }
