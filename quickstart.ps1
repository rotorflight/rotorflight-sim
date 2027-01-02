# Sets up the Rotorflight flight simulator on Windows and starts it in the browser. In PowerShell:
#
#   irm https://raw.githubusercontent.com/rotorflight/rotorflight-sim/master/quickstart.ps1 | iex
#
# Later, quickstart.cmd in the installed folder updates everything and starts it. Every heli keeps its settings.
#
#   -Dir DIR        where to install (default: this checkout, or rotorflight-sim in the user's folder; C:\rotorflight-sim if
#                   that one has letters like umlauts in its path)
#   -Firmware REF   firmware branch, tag or pull/<number>/head (default: master)
#   -NoUpdate       use what is there, without looking for updates
#   -NoStart        set up only
#   anything else goes to heli/fly.py, e.g. --heli bo105_200
#
# Needs no other program and no administrator: quickstart.sh does the work, in an MSYS2 (shell,
# make, git) of its own. Everything stays in the one folder: delete it to uninstall.

[CmdletBinding(PositionalBinding = $false)]     # or "--heli" would be taken for the -Dir
param([string]$Dir, [string]$Firmware, [switch]$NoUpdate, [switch]$NoStart,
      [Parameter(ValueFromRemainingArguments = $true)][string[]]$FlyArgs)

& {     # a scope of its own: "irm | iex" runs in that of the user's window

$ErrorActionPreference = 'Stop'
$raw = 'https://raw.githubusercontent.com/rotorflight/rotorflight-sim/master'
$msysUrl = 'https://github.com/msys2/msys2-installer/releases/latest/download/msys2-base-x86_64-latest.sfx.exe'

function Get-File($url, $path) {
    & curl.exe -fL --retry 3 --progress-bar -o $path $url
    if ($LASTEXITCODE) { throw "Could not download $url" }
}

# $PSScriptRoot is empty in "irm | iex"
$checkout = $PSScriptRoot -and (Test-Path "$PSScriptRoot\heli\fly.py")
# the compiler's linker finds nothing in a folder with an umlaut or the like in its path
$foreign = '[^\x20-\x7E]'
if (-not $Dir) {
    $Dir = if ($checkout) { $PSScriptRoot } else { "$env:USERPROFILE\rotorflight-sim" }
    if (-not $checkout -and $Dir -match $foreign) { $Dir = "$env:SystemDrive\rotorflight-sim" }
}
$Dir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Dir)
if ($Dir -match $foreign) { throw "The firmware cannot be compiled in ${Dir}: only plain letters (a-z) may be in the path. Choose another folder with -Dir" }
$work = "$Dir\work"
New-Item -ItemType Directory -Force $work | Out-Null

# MSYS2, unless it is there in full. The clean environment keeps other compilers and shells on the
# PATH out of the build; MSYS2 does its first-time setup when the HOME does not exist yet.
$msys = "$work\msys64"
$shell = @('HOME=/home/rotorflight', 'CHERE_INVOKING=1', 'MSYSTEM=MSYS', 'MSYS2_PATH_TYPE=minimal', '/usr/bin/bash', '-l')
if (-not (Test-Path "$msys\.complete")) {
    Write-Host "`n== Getting MSYS2 (40 MB)" -ForegroundColor Cyan
    if (Test-Path $msys) { Remove-Item -Recurse -Force $msys }
    Get-File $msysUrl "$work\msys2.exe"
    & "$work\msys2.exe" -y "-o$work" | Out-Null
    if ($LASTEXITCODE) { throw 'Could not unpack MSYS2' }
    Remove-Item "$work\msys2.exe"
    & "$msys\usr\bin\env.exe" $shell -c 'pacman -Sy --needed --noconfirm make git unzip curl'
    if ($LASTEXITCODE) { throw 'Could not install make and git into MSYS2' }
    New-Item -ItemType File "$msys\.complete" | Out-Null
} elseif (-not $NoUpdate -and (Get-Item "$msys\.complete").LastWriteTime -lt (Get-Date).AddDays(-1)) {
    # once a day, the check alone takes seconds. Twice: a new core ends all of MSYS2's programs, pacman too
    Write-Host "`n== Updating MSYS2" -ForegroundColor Cyan
    & "$msys\usr\bin\env.exe" $shell -c 'pacman -Sy'
    $current = -not $LASTEXITCODE
    if ($current) {
        & "$msys\usr\bin\env.exe" $shell -c 'pacman -Suu --noconfirm'
        & "$msys\usr\bin\env.exe" $shell -c 'pacman -Suu --noconfirm'
        $current = -not $LASTEXITCODE
    }
    if (-not $current) { Write-Warning 'MSYS2 was not updated, using it as it is' }
    else { (Get-Item "$msys\.complete").LastWriteTime = Get-Date }
}

$script = "$PSScriptRoot\quickstart.sh"
if (-not ($PSScriptRoot -and (Test-Path $script))) {
    $script = "$work\quickstart.sh"
    Get-File "$raw/quickstart.sh" $script
}
$options = @('--dir', $Dir, '--no-start')
if ($Firmware) { $options += '--firmware', $Firmware }
if ($NoUpdate) { $options += '--no-update' }
& "$msys\usr\bin\env.exe" $shell $script $options
if ($LASTEXITCODE) { throw 'The setup failed, see above' }

if ($NoStart) { return }
Write-Host "Starting the simulator. Ctrl-C here ends it. Next time: $Dir\quickstart.cmd"
& "$work\pypy\pypy3.exe" "$Dir\heli\fly.py" "$work\firmware\obj\main\rotorflight_SITL.elf" $FlyArgs
if ($LASTEXITCODE) { throw 'The simulator ended with an error, see above' }

}
