#!/bin/ksh
# CarPlay (CPPlugin) installer for the BMW CIC HIGH (encoded as the stick's copie_scr.sh).
#
#  1. Copies dspload from the stick to /tmp: the helper for byte compares, the DSP image and the reboot.
#  2. CPL/install.sh: logs to the stick, CarPlay's files, its settings.
#  3. Reboots the CIC only if something changed (so it never loops).
# Its report goes to the stick only: CPLINSTALL.TXT.
#
# Run by the install-menu stick (com/instmenu) as a plain script, with settings the CarPlay stick never sets:
#   CPL_PROGRESS      a file: each step writes "<pct> <text>" (or "ERR <text>") to it for the menu's progress bar.
#   CPL_DEFER_REBOOT  a file: when something changed, it is created and the CIC is not rebooted (the menu reboots
#                     once, after the other plugin). Exit 86 when the install stopped on an error.
#   CPL_SKIP_LOGS     set: the logs are not collected (the menu has done it).
#   INST_STICK        the stick's folder, as the menu's launcher got it from the CIC.
# Exit 79: no stick folder given, or no CPL folder in it.
PATH=/bin:/usr/bin:/sbin:/usr/sbin:/opt/bin:/mnt/EFS_RO/opt/bin:/mnt/EFS_RO/bin:/proc/boot
export PATH
umask 022
# The stick: the install menu's (INST_STICK), else $1. The CIC's script launcher (proc_scriptlauncher) runs a decoded
# copy of this script from /HBpersistence ($0 is no help) and passes the folder it found copie_scr.sh in, the stick's
# own mount (/mnt/umass..., where vdev-medialaunch mounts it). Not a fixed path or a search: with two sticks in, that
# could be the other one.
USB=${INST_STICK:-$1}
if [ -z "$USB" ] || [ ! -d "$USB" ]; then
    # Nowhere on a stick to report it: the menu's INSTALL.TXT (this script's output there), else the CIC's /tmp
    # (until it restarts) and stderr.
    E="NO_STICK (\"$USB\" is not a folder: INST_STICK from the menu, else \$1 from the CIC's script launcher)"
    if [ -n "$INST_STICK" ]; then
        echo "$E"
        [ -n "$CPL_PROGRESS" ] && echo "ERR CARPLAY: NO STICK - SEE INSTALL.TXT" >"$CPL_PROGRESS"
    else
        echo "$E" >>/tmp/cpl_no_stick.txt
        echo "$E" >&2
    fi
    exit 79
fi
if [ ! -d "$USB/CPL" ]; then
    E="NO_CPL (no CPL folder in $USB: copy the whole stick)"
    echo "$E"
    [ -n "$INST_STICK" ] || echo "$E" >"$USB/CPLINSTALL.TXT"
    [ -n "$CPL_PROGRESS" ] && echo "ERR CARPLAY: NO CPL FOLDER - SEE INSTALL.TXT" >"$CPL_PROGRESS"
    exit 79
fi
PAY="$USB/CPL"
LOG="$USB/CPLINSTALL.TXT"
PLUG=/mnt/EFS_RO/Hmi/data/ro/Plugins
V=/tmp/cpl_dspload
VER=
[ -f "$USB/VERSION" ] && read VER <"$USB/VERSION"
echo "CarPlay installer ${VER:-(no VERSION on the stick)}" >"$LOG" || exit 80
exec >>"$LOG" 2>&1
flush() {
    /bin/sync 2>/dev/null
    sync 2>/dev/null
}
prog() {
    [ -n "$CPL_PROGRESS" ] && echo "$*" >"$CPL_PROGRESS"
    return 0
}
prog "2 STARTING"

cp "$PAY/dspload" "$V" && chmod 755 "$V" || {
    echo NO_HELPER
    prog "ERR CARPLAY: NO HELPER - SEE CPLINSTALL.TXT"
    flush
    exit 81
}
"$V" verify "$V" "$PAY/dspload" || {
    echo HELPER_BAD
    prog "ERR CARPLAY: HELPER BAD - SEE CPLINSTALL.TXT"
    flush
    exit 81
}
CHANGED=0
CPL_FAILED=0
# inst SRC DST MODE: copy only if different, verify, atomic rename
inst() {
    if "$V" verify "$2" "$1"; then
        echo "SAME $2"
        return 0
    fi
    cp "$1" "$2.new" || {
        echo "CP_FAIL $2"
        return 1
    }
    "$V" verify "$2.new" "$1" || {
        echo "VERIFY_FAIL $2"
        rm -f "$2.new"
        return 1
    }
    chmod "$3" "$2.new"
    mv -f "$2.new" "$2" || {
        echo "MV_FAIL $2"
        return 1
    }
    "$V" verify "$2" "$1" || {
        echo "FINAL_FAIL $2"
        return 1
    }
    echo "INSTALLED $2"
    CHANGED=1
}

. "$PAY/install.sh"

flush
if [ "$CPL_FAILED" = 1 ]; then
    prog "ERR CARPLAY INSTALL STOPPED - SEE CPLINSTALL.TXT"
elif [ "$CHANGED" = 1 ]; then
    prog "100 CARPLAY INSTALLED"
else
    prog "100 CARPLAY UP TO DATE"
fi
if [ "$CHANGED" = 1 ] && [ -n "$CPL_DEFER_REBOOT" ]; then
    if [ "$CPL_FAILED" = 1 ]; then
        echo "FAILED_REBOOT_DEFERRED (changes need the restart; the install menu reboots)"
    else
        echo "INSTALLED_REBOOT_DEFERRED (the install menu reboots)"
    fi
    : >"$CPL_DEFER_REBOOT"
elif [ "$CHANGED" = 1 ]; then
    if [ "$CPL_FAILED" = 1 ]; then
        echo "FAILED_REBOOTING (changes need the restart)"
    else
        echo "INSTALLED_REBOOTING"
    fi
    flush
    "$V" sysreboot
elif [ "$CPL_FAILED" = 1 ]; then
    echo "STOPPED_ON_AN_ERROR"
else
    echo "UP_TO_DATE_NO_REBOOT"
fi
flush
[ "$CPL_FAILED" = 1 ] && exit 86
exit 0
