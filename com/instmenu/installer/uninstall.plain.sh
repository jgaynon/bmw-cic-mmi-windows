#!/bin/ksh
# Uninstalls one plugin from the CIC for the install menu (INSTMENU/uninstall.sh cpl|aa, run by the menu's launcher).
#
#   flash /mnt/EFS_RO/Hmi/data/ro/Plugins/<CPL|AAP>
#   alt   /mnt/hbuser/*/ro/Plugins/<CPL|AAP> (if present)
#   HDD   /mnt/hbdebug/<cpl|aap>   (programs, settings, keys, pairing state)
# The other plugin's files are never touched. The flash goes first: if the plugin cannot be removed there, the HDD
# files it needs stay. Logs the launcher has not moved yet are copied to UNINSTALL/<cpl|aa>/ on the stick.
#
# UN_PROGRESS  a file: each step writes "<pct> <text>" (or "ERR <text>") to it for the menu's progress bar.
# UN_REBOOT    a file: created as soon as something was removed; the launcher then restarts the CIC.
# INST_STICK   the stick's folder, as the launcher got it from the CIC.
# Exit 0: removed, or nothing there. 2: usage (or no INST_STICK). 85: the flash could not be made writable. 86: files
# left. Output: the launcher's INSTALL.TXT. The CIC has no rmdir: directories go with rm -R.
USB=$INST_STICK
FLASH=/mnt/EFS_RO
case "$1" in
cpl) NAME=CARPLAY SUB=CPL HDD=/mnt/hbdebug/cpl ;;
aa) NAME="ANDROID AUTO" SUB=AAP HDD=/mnt/hbdebug/aap ;;
*)
    echo "UNINSTALL_USAGE cpl|aa"
    exit 2
    ;;
esac
if [ -z "$USB" ] || [ ! -d "$USB" ]; then
    echo "UNINSTALL_USAGE INST_STICK \"$USB\" is not the stick's folder: nothing removed"
    [ -n "$UN_PROGRESS" ] && echo "ERR $NAME: NO STICK - SEE INSTALL.TXT" >"$UN_PROGRESS"
    exit 2
fi
flush() {
    /bin/sync 2>/dev/null
    sync 2>/dev/null
}
prog() {
    [ -n "$UN_PROGRESS" ] && echo "$*" >"$UN_PROGRESS"
    return 0
}
changed() { [ -n "$UN_REBOOT" ] && : >"$UN_REBOOT"; }
fail() { # fail CODE TEXT
    echo "UNINSTALL_FAILED $2"
    flush
    prog "ERR $2 - SEE INSTALL.TXT"
    exit "$1"
}
# Removes a plugin folder: its files one by one, then the folder. 1 when a file is left; an empty folder left is none.
remove_dir() {
    LEFT=0
    for F in "$1"/* "$1"/.[!.]*; do
        [ -f "$F" ] || continue
        if rm -f "$F" && [ ! -f "$F" ]; then
            echo "REMOVED $F"
            changed
        else
            echo "REMOVE_FAILED $F"
            LEFT=1
        fi
    done
    [ "$LEFT" = 0 ] || return 1
    rm -Rf "$1"
    [ -d "$1" ] && echo "DIR_LEFT_EMPTY $1" || echo "DIR_REMOVED $1"
    return 0
}

echo "UNINSTALL $1"
prog "5 SAVING LOGS"
for F in "$HDD"/logs/*; do
    [ -f "$F" ] || continue
    for D in "$USB/UNINSTALL" "$USB/UNINSTALL/$1"; do [ -d "$D" ] || mkdir "$D"; done
    cp "$F" "$USB/UNINSTALL/$1/${F##*/}" && echo "LOG_SAVED ${F##*/}" || echo "LOG_SAVE_FAILED ${F##*/}"
done

prog "20 REMOVING PLUGIN"
T="$FLASH/Hmi/data/ro/Plugins/$SUB"
if [ -d "$T" ]; then
    flush
    mount -uw "$FLASH" || mount -u -w /dev/fs0p3 "$FLASH" || fail 85 "FLASH NOT WRITABLE"
    remove_dir "$T"
    RC=$?
    flush
    mount -ur "$FLASH" || mount -u -r /dev/fs0p3 "$FLASH" || echo "REMOUNT_RO_FAIL (until the restart)"
    flush
    [ "$RC" = 0 ] || fail 86 "PLUGIN NOT REMOVED"
else
    echo "PLUGIN_NONE $T"
fi
for ALT in /mnt/hbuser/*/ro/Plugins/$SUB; do
    [ -d "$ALT" ] || continue
    remove_dir "$ALT" || fail 86 "PLUGIN COPY NOT REMOVED"
done

prog "60 REMOVING FILES"
if [ -d "$HDD" ]; then
    changed
    # A running plugin may still write a log in between: a second try.
    rm -Rf "$HDD"
    [ -d "$HDD" ] && sleep 1 && rm -Rf "$HDD"
    if [ -d "$HDD" ]; then
        ls -lR "$HDD"
        fail 86 "FILES LEFT ON THE HARD DISK"
    fi
    echo "DIR_REMOVED $HDD"
else
    echo "HDD_NONE $HDD"
fi
flush
echo "UNINSTALLED $1"
prog "100 $NAME UNINSTALLED"
exit 0
