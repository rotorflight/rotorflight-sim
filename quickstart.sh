#!/usr/bin/env bash
#
# Sets up the Rotorflight flight simulator and starts it in the browser (Linux, WSL):
#
#   curl -fsSL https://raw.githubusercontent.com/rotorflight/rotorflight-sim/master/quickstart.sh | bash
#
# Run it again to update and fly: everything it got is brought up to date, and every heli keeps
# its settings (heli/settings.py). On Windows use quickstart.ps1, which runs this script.
#
# It gets this repository (into ~/rotorflight-sim, unless the script is started from a
# checkout), the firmware and PyPy, and compiles the firmware for the PC (SITL). All of it
# stays in that folder, the firmware and the tools under work/: delete it to uninstall.

set -euo pipefail

SIM_URL=https://github.com/rotorflight/rotorflight-sim.git
FIRMWARE_URL=https://github.com/rotorflight/rotorflight-firmware.git

# the compiler for Windows that the first versions of this script got, without noting which one it is
FIRST_MINGW=https://github.com/brechtsanders/winlibs_mingw/releases/download/13.3.0posix-11.0.1-ucrt-r1/winlibs-x86_64-posix-seh-gcc-13.3.0-mingw-w64ucrt-11.0.1-r1.zip
PYPY=pypy3.12-v8.1.1          # checksums: https://pypy.org/checksums.html
PYPY_SHA_linux64=19c877d8afcdf15bd7a05cb757ed7a8ad78a2f974cbbef942c3fc7b1c8586b99
PYPY_SHA_aarch64=f1841c126cc6c55eac52832c59c54afd62960f8672fc7a25b872ee1756fdf5d7
PYPY_SHA_win64=39b99a9d44966eb7e3daddb62263667d36015d8a6cb781f66a98e9e5c6791db7

usage() {
    cat <<'END'
usage: quickstart.sh [options] [options of heli/fly.py, e.g. --heli bo105_200]

  --dir DIR        where to install (default: this checkout, or ~/rotorflight-sim)
  --firmware REF   firmware branch, tag or pull/<number>/head (default: master)
  --no-update      use what is there, without looking for updates
  --no-start       set up only
END
}

say()  { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33mWarning: %s\033[0m\n' "$*" >&2; }
die()  { printf '\n\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

# Commands the setup needs; offers to install the missing ones with the system's package manager
need_tools() {
    local missing=() tool install answer
    for tool in git make gcc curl; do
        command -v "$tool" >/dev/null || missing+=("$tool")
    done
    [ ${#missing[@]} -gt 0 ] || return 0

    if   command -v apt-get >/dev/null; then install='apt-get install -y git make gcc libc6-dev curl ca-certificates'
    elif command -v dnf     >/dev/null; then install='dnf install -y git make gcc glibc-devel curl'
    elif command -v pacman  >/dev/null; then install='pacman -S --needed --noconfirm git make gcc curl'
    elif command -v zypper  >/dev/null; then install='zypper --non-interactive install git make gcc glibc-devel curl'
    else die "please install: ${missing[*]}"
    fi
    [ "$(id -u)" = 0 ] || install="sudo $install"

    echo "Missing: ${missing[*]}"
    # stdin is the script itself in "curl | bash": ask on the terminal
    ( : </dev/tty ) 2>/dev/null || die "please run: $install"
    read -r -p "Install with '$install'? [Y/n] " answer </dev/tty || die "please run: $install"
    case "$answer" in [nN]*) die "please run: $install" ;; esac
    if [[ "$install" == *apt-get* ]]; then ${install%%apt-get*} apt-get update; fi
    $install </dev/tty
}

get_simulator() {
    if [ ! -f "$SIM/heli/fly.py" ]; then
        say "Getting the simulator into $SIM"
        # not "git clone": on Windows work/ is there already
        mkdir -p "$SIM"
        [ -z "$(ls -A "$SIM" | grep -v -x -e work -e .git || true)" ] \
            || die "$SIM exists and is something else. Choose another folder with --dir"
        git init -q "$SIM"
        git -C "$SIM" config remote.origin.url "$SIM_URL"
        git -C "$SIM" config remote.origin.fetch '+refs/heads/*:refs/remotes/origin/*'
        git -C "$SIM" fetch origin master
        git -C "$SIM" checkout -q -B master --track origin/master
    elif [ "$UPDATE" = 1 ] && [ "$(git -C "$SIM" symbolic-ref -q --short HEAD 2>/dev/null)" = master ]; then
        # any other branch is somebody's work: left alone
        say "Updating the simulator"
        local before
        before=$(git -C "$SIM" rev-parse HEAD)
        git -C "$SIM" pull --ff-only || warn "not updated, using the simulator as it is"
        # a new version of this script knows what the new version needs: it takes over, once
        if [ -z "${QUICKSTART_UPDATED:-}" ] && ! git -C "$SIM" diff --quiet "$before" HEAD -- quickstart.sh; then
            echo "Going on with the new quickstart.sh"
            QUICKSTART_UPDATED=1 exec bash "$SIM/quickstart.sh" --dir "$SIM" ${ARGS[@]+"${ARGS[@]}"}
        fi
    fi
}

# fly.py carries the settings of the helis over to a new firmware, if it has the one that wrote
# them. It keeps that one itself, but did not always: what is there now goes to where it looks.
keep_firmware() {
    local id heli
    [ -f "$ELF" ] || return 0
    id=$(sha1sum < "$ELF" | cut -c 1-12)
    for heli in "$WORK"/*/; do
        [ -f "$heli/configured" ] && [ ! -f "$heli/firmware" ] || continue
        mkdir -p "$WORK/elf"
        cp -p "$ELF" "$WORK/elf/$id.elf"
        echo "$id" > "$heli/firmware"
    done
}

get_firmware() {
    # no update, and no other firmware asked for: keep the one that is there
    if [ "$UPDATE" = 0 ] && [ -f "$WORK/firmware.ref" ] \
       && [ "${FIRMWARE:-$(cat "$WORK/firmware.ref")}" = "$(cat "$WORK/firmware.ref")" ]; then return; fi
    FIRMWARE=${FIRMWARE:-master}
    say "Getting the firmware ($FIRMWARE)"
    [ -d "$FW/.git" ] || git init -q "$FW"
    # checkout refuses to overwrite changes made in there
    if ! { git -C "$FW" fetch --depth 1 "$FIRMWARE_URL" "$FIRMWARE" \
           && git -C "$FW" checkout -q --detach FETCH_HEAD; }; then
        # never fly another firmware than the one asked for
        [ -f "$ELF" ] && [ "$FIRMWARE" = "$(cat "$WORK/firmware.ref" 2>/dev/null)" ] \
            || die "could not get the firmware $FIRMWARE"
        warn "not updated, using the firmware as it is"
    fi
    echo "$FIRMWARE" > "$WORK/firmware.ref"
    git -C "$FW" log -1 --format='%h %s (%cs)'
}

# Puts folder $1 in the place of $2. What was there stays if that fails.
replace_folder() {
    rm -rf "$2.old"
    [ ! -e "$2.old" ] || return 1
    [ ! -e "$2" ] || mv "$2" "$2.old" || return 1
    if ! mv "$1" "$2"; then
        [ ! -e "$2.old" ] || mv "$2.old" "$2"
        return 1
    fi
    rm -rf "$2.old" || true
}

# An update of folder $1 was cut off, it has no file $2: back to what was there before
restore_folder() {
    [ -e "$1.old/$2" ] && [ ! -e "$1/$2" ] || return 0
    rm -rf "$1"
    mv "$1.old" "$1"
}

# Windows: the compiler that the firmware's makefile names, another one if it names another
get_compiler() {
    local gcc="$FW/tools/mingw64" wanted
    wanted=$(sed -n 's/^MINGW_SDK_URL *:= *//p' "$FW/make/tools.mk" | tr -d '\r')
    restore_folder "$gcc" .complete
    if [ -f "$gcc/.complete" ]; then
        [ -s "$gcc/.complete" ] || echo "$FIRST_MINGW" > "$gcc/.complete"
        [ "$(cat "$gcc/.complete")" != "$wanted" ] || return 0
        [ "$UPDATE" = 1 ] || return 0
    fi
    say "Getting the compiler (220 MB)"
    rm -rf "$gcc.old"
    [ ! -f "$gcc/.complete" ] || mv "$gcc" "$gcc.old"
    rm -rf "$gcc"
    if make "$@" mingw_sdk_install; then
        echo "$wanted" > "$gcc/.complete"
    elif [ -d "$gcc.old" ]; then
        rm -rf "$gcc"
        mv "$gcc.old" "$gcc"
        warn "could not get the new compiler, using the one that is there"
    else
        die "could not get the compiler"
    fi
    rm -rf "$gcc.old" "$FW"/downloads/winlibs-*.zip
}

build_firmware() {
    # The makefile wants the ARM compiler's folder to exist for every target, but the SITL is
    # built with the PC's own: any folder does, and saves the download.
    # -w: warnings of newer compilers than the firmware's own would stop the build.
    # JFLAG: the makefile calls itself with that many jobs, whatever -j says.
    local options=(-C "$FW" --no-print-directory TARGET=SITL ARM_SDK_DIR=. EXTRA_FLAGS=-w "JFLAG=-j $(nproc)")

    [ "$WINDOWS" = 0 ] || get_compiler "${options[@]}"

    say "Compiling the firmware"
    make "${options[@]}" \
        || die "the firmware did not compile. If a simulator is still running, end it and try again"
    [ -f "$ELF" ] || die "the build left no $ELF"
}

# Puts $archive of $platform into work/pypy, in the place of another one only once it is complete.
# Fails without touching that one.
fetch_pypy() {
    local sha=PYPY_SHA_$platform tmp="$WORK/pypy.tmp"
    say "Getting PyPy (40 MB)"
    rm -rf "$tmp"
    mkdir -p "$tmp"
    curl -fL --retry 3 --progress-bar -o "$tmp/$archive" "https://downloads.python.org/pypy/$archive" || return 1
    echo "${!sha}  $tmp/$archive" | sha256sum -c --quiet - || { warn "$archive is damaged"; return 1; }
    case "$archive" in
        *.zip) unzip -q "$tmp/$archive" -d "$tmp" || { warn "could not unpack $archive"; return 1; } ;;
        *)     tar -xzf "$tmp/$archive" -C "$tmp" || { warn "could not unpack $archive"; return 1; } ;;
    esac
    replace_folder "$tmp/$PYPY-$platform" "$WORK/pypy" || { warn "could not replace $WORK/pypy"; return 1; }
    rm -rf "$tmp"
}

# The simulator runs on any Python 3, but PyPy is twice as fast; fly.py looks for it in work/pypy
get_pypy() {
    local platform archive there exe=bin/pypy3
    if [ "$WINDOWS" = 1 ]; then
        platform=win64 archive=$PYPY-win64.zip exe=pypy3.exe
    else
        case "$(uname -m)" in
            x86_64)  platform=linux64 ;;
            aarch64) platform=aarch64 ;;
            *) warn "no PyPy for $(uname -m)"; return ;;
        esac
        archive=$PYPY-$platform.tar.gz
    fi
    restore_folder "$WORK/pypy" "$exe"
    if [ ! -f "$WORK/pypy/$exe" ]; then
        fetch_pypy || { [ "$WINDOWS" = 0 ] || die "could not get PyPy, please try again"; warn "could not get PyPy"; return; }
    elif [ "$UPDATE" = 1 ]; then
        # nothing if it does not run here: another one would not either
        there=$("$WORK/pypy/$exe" -c 'import sys; print("pypy%d.%d-v%d.%d.%d" % (sys.version_info[:2] + sys.pypy_version_info[:3]))' 2>/dev/null | tr -d '\r') || there=""
        if [ -n "$there" ] && [ "$there" != "$PYPY" ]; then
            fetch_pypy || warn "could not get the new PyPy, using the one that is there"
        fi
    fi
    # it can be there and not run: the C++ runtime on Windows, an old or a musl libc on Linux
    if "$WORK/pypy/$exe" -c 'import ctypes, socket' 2>/dev/null; then
        PYTHON="$WORK/pypy/$exe"
    elif [ "$WINDOWS" = 1 ]; then
        die "PyPy does not start. Install https://aka.ms/vs/17/release/vc_redist.x64.exe and try again"
    else
        warn "PyPy does not run on this system"
        FLY_ARGS+=(--no-pypy)
    fi
}

main() {
    local here="" start=1
    SIM="" FIRMWARE="" UPDATE=1 WINDOWS=0 PYTHON="" FLY_ARGS=() ARGS=()

    while [ $# -gt 0 ]; do
        case "$1" in
            --dir)       SIM=${2:?--dir needs a folder}; shift 2 ;;
            --firmware)  FIRMWARE=${2:?--firmware needs a branch or tag}; ARGS+=("$1" "$2"); shift 2 ;;
            --no-update) UPDATE=0; shift ;;
            --no-start)  start=0; ARGS+=("$1"); shift ;;
            -h|--help)   usage; return ;;
            *)           FLY_ARGS+=("$1"); ARGS+=("$1"); shift ;;
        esac
    done

    case "$(uname -s)" in
        Linux) ;;
        MSYS*|MINGW*) WINDOWS=1 ;;
        *) die "the simulated flight controller can be built on Linux and Windows only, not on $(uname -s)" ;;
    esac

    # BASH_SOURCE is empty in "curl | bash"
    if [ -z "$SIM" ]; then
        [ -z "${BASH_SOURCE[0]:-}" ] || here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
        if [ -n "$here" ] && [ -f "$here/heli/fly.py" ]; then SIM=$here; else SIM=$HOME/rotorflight-sim; fi
    fi
    if [ "$WINDOWS" = 1 ]; then
        SIM=$(cygpath -u "$SIM")       # the tools are quickstart.ps1's job
    else
        need_tools
    fi
    mkdir -p "$SIM"
    SIM=$(cd "$SIM" && pwd)
    WORK=$SIM/work FW=$SIM/work/firmware
    ELF=$FW/obj/main/rotorflight_SITL.elf

    get_simulator
    mkdir -p "$WORK"
    keep_firmware
    get_firmware
    build_firmware
    get_pypy

    PYTHON=${PYTHON:-$(command -v python3 || true)}
    [ -n "$PYTHON" ] || die "please install Python 3"
    say "Ready"
    [ "$start" = 1 ] || return 0
    echo "Starting the simulator. Ctrl-C here ends it."
    exec "$PYTHON" "$SIM/heli/fly.py" "$ELF" ${FLY_ARGS[@]+"${FLY_ARGS[@]}"}
}

# at the end and in one line: bash has read all of the script before anything changes it
main "$@"; exit
