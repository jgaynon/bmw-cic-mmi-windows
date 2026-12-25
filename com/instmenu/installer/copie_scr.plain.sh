#!/bin/ksh
# Install menu for the BMW CIC HIGH (encoded as the stick's copie_scr.sh): one stick carrying CarPlay and Android Auto.
# The driver chooses on the CIC's screen, with the iDrive knob, what to install or uninstall (INSTMENU/instmenu).
#
#  1. Starts the menu and waits for the choice (/tmp/inst_choice): both, cpl, aa, uncpl, unaa, cancel, or none
#     (no menu). For each plugin found on the CIC the menu says Update and offers Uninstall.
#     Meanwhile the plugins' logs go from the CIC to the stick (the menu shows it bottom right): CarPlay's into
#     CPLOGS/<n>/ as its installer collects them, Android Auto's into AALOGS/ as its installer does. The menu's
#     Config submenu has CarPlay's switch toggles and Extract FS0 (no restart); Close after a toggle can ask for a
#     restart (/tmp/inst_reboot).
#  2. CarPlay first: INSTMENU/cpl.sh, the CarPlay stick's own installer, its reboot deferred to here.
#     Then Android Auto: INSTMENU/aa.sh, the Android Auto stick's own installer as it is. It reboots the CIC when
#     it changed something. A plugin that stops on an error stops the rest.
#     Uninstall (uncpl, unaa): INSTMENU/uninstall.sh removes that plugin only.
#  3. Reboots once if something changed and Android Auto's installer did not reboot.
# Its report: INSTALL.TXT. The menu's: INSTMENU.TXT. Each plugin's own: CPLINSTALL.TXT, AAINSTALL.TXT.
PATH=/bin:/usr/bin:/sbin:/usr/sbin:/opt/bin:/mnt/EFS_RO/opt/bin:/mnt/EFS_RO/bin:/proc/boot
export PATH
umask 022
# The stick: $1. The CIC's script launcher (proc_scriptlauncher) runs a decoded copy of this script from
# /HBpersistence ($0 is no help) and passes the folder it found copie_scr.sh in, the stick's own mount
# (/mnt/umass..., where vdev-medialaunch mounts it). Not a fixed path or a search: with two sticks in, that could be
# the other one. The menu and the installers get it in INST_STICK.
USB=$1
if [ -z "$USB" ] || [ ! -d "$USB" ]; then
    # Nowhere on a stick to report it: the CIC's /tmp (until it restarts) and stderr.
    E="NO_STICK (\$1 \"$USB\" is not a folder: run by the CIC's script launcher, it is the stick's)"
    echo "$E" >>/tmp/instmenu_no_stick.txt
    echo "$E" >&2
    exit 79
fi
if [ ! -d "$USB/INSTMENU" ]; then
    { echo "Install menu @VERSION@"; echo "NO_INSTMENU (no INSTMENU folder in $USB: copy the whole stick)"; } >"$USB/INSTALL.TXT"
    exit 79
fi
INST_STICK=$USB
export INST_STICK
DIR="$USB/INSTMENU"
M=/tmp/instmenu
CHOICE=/tmp/inst_choice
PR=/tmp/inst_progress
RB=/tmp/inst_reboot
LS=/tmp/inst_logs
LOG="$USB/INSTALL.TXT"
echo "Install menu @VERSION@" >"$LOG" || exit 80
exec >>"$LOG" 2>&1
date 2>/dev/null
echo "STICK $USB"
flush() {
    /bin/sync 2>/dev/null
    sync 2>/dev/null
}

HAVE=
[ -f "$DIR/cpl.sh" ] && [ -d "$USB/CPL" ] && HAVE="$HAVE cpl"
# Android Auto's own installer (aa.sh, as it is) takes its payload from /fs/usb0: offered only when /fs/usb0 is this
# stick. /fs/usb0 is the media side's (mme-update) link to a stick's mount, so it names the same folder as $1 (-ef: same
# device and inode) on a CIC that makes the link, and another stick's or none on one that does not.
if [ -f "$DIR/aa.sh" ] && [ -d "$USB/AAP" ]; then
    if [ /fs/usb0 -ef "$USB" ]; then
        HAVE="$HAVE aa"
    elif [ -d /fs/usb0 ]; then
        echo "AA_NOT_OFFERED (/fs/usb0 is another stick; its installer takes /fs/usb0)"
    else
        echo "AA_NOT_OFFERED (no /fs/usb0; its installer takes /fs/usb0)"
    fi
fi
echo "ON_STICK$HAVE"
[ -n "$HAVE" ] || {
    echo NOTHING_ON_STICK
    flush
    exit 81
}
# What is installed on the CIC, for the menu's update and uninstall buttons: the plugin on the flash. Files left in
# its HDD folder without it (an earlier test, a removal that stopped half way) are no plugin the HMI loads: logged only.
installed() { # installed FLASH_FILE HDD_DIR
    [ -f "/mnt/EFS_RO/Hmi/data/ro/Plugins/$1" ] && return 0
    for F in "$2"/*; do
        [ -e "$F" ] || continue
        echo "LEFT_ON_CIC $2 (no $1 on the flash)"
        break
    done
    return 1
}
ONCIC=
if [ -f "$DIR/uninstall.sh" ]; then
    installed CPL/CPPlugin.so /mnt/hbdebug/cpl && ONCIC="$ONCIC has-cpl"
    installed AAP/AAPlugin.so /mnt/hbdebug/aap && ONCIC="$ONCIC has-aa"
fi
echo "ON_CIC$ONCIC"
# Files of an earlier run (a stale "100" would end the progress screen early).
rm -f "$CHOICE" "$PR" "$RB" "$LS" /tmp/cpl_progress /tmp/aap_progress /tmp/uninst_progress
cp "$DIR/instmenu" "$M" && chmod 755 "$M" || {
    echo NO_MENU
    flush
    exit 82
}
LD_LIBRARY_PATH=/usr/lib:/lib:/lib/dll:/proc/boot:$LD_LIBRARY_PATH "$M" $HAVE $ONCIC </dev/null >/dev/null 2>&1 &
MP=$!
echo "MENU_STARTED pid $MP"

# The plugins' logs, CIC -> stick (moved: they are deleted on the CIC once copied). The status for the menu goes to
# $LS: COPYING, then DONE <files> or ERR <files>. The installers then have none left to copy (CarPlay's is told to
# skip its own collection: CPL_SKIP_LOGS).
logs_copy() {
    echo COPYING >"$LS"
    N=0
    BAD=0
    if [ -d /mnt/hbdebug/cpl ]; then
        L=
        [ -d "$USB/CPLOGS" ] || mkdir "$USB/CPLOGS"
        for K in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30; do
            [ -d "$USB/CPLOGS/$K" ] && continue
            L="$USB/CPLOGS/$K"
            break
        done
        if [ -z "$L" ] || ! mkdir "$L"; then
            echo "LOGS_NO_DIR (CPLOGS holds 30 folders: copy it off the stick and delete it; CarPlay's logs left on the car)"
            BAD=1
        else
            echo "LOGS -> CPLOGS/${L##*/}"
            sloginfo >"$L/slog.txt" 2>&1 && echo "LOG_SLOG" || echo "LOG_SLOG_FAILED"
            if [ -d /mnt/hbdebug/core ] && mkdir "$L/core"; then
                ls -l /mnt/hbdebug/core >"$L/core/ls.txt" 2>&1
                for F in /mnt/hbdebug/core/*; do
                    [ -f "$F" ] || continue
                    cp "$F" "$L/core/" && echo "LOG_CORE_COPIED ${F##*/}" || {
                        echo "LOG_CORE_COPY_FAILED ${F##*/}"
                        BAD=1
                    }
                done
            fi
            for F in /mnt/hbdebug/cpl/logs/*; do
                [ -f "$F" ] || continue
                if cp "$F" "$L/${F##*/}" && rm -f "$F"; then
                    N=$((N + 1))
                    echo "LOG_COPIED cpl/${F##*/}"
                else
                    echo "LOG_COPY_FAILED cpl/${F##*/}"
                    BAD=1
                fi
            done
        fi
    fi
    if [ -d /mnt/hbdebug/aap/logs ]; then
        mkdir -p "$USB/AALOGS"
        for F in /mnt/hbdebug/aap/logs/*; do
            [ -f "$F" ] || continue
            if cp "$F" "$USB/AALOGS/${F##*/}" && rm -f "$F"; then
                N=$((N + 1))
                echo "LOG_COPIED aap/${F##*/}"
            else
                echo "LOG_COPY_FAILED aap/${F##*/}"
                BAD=1
            fi
        done
    fi
    flush
    if [ "$BAD" = 0 ]; then echo "DONE $N" >"$LS"; else echo "ERR $N" >"$LS"; fi
    echo "LOGS_DONE files $N, errors $BAD"
}
logs_copy &
LP=$!
flush
while [ ! -s "$CHOICE" ] && kill -0 "$MP" 2>/dev/null; do sleep 1; done
C=
[ -s "$CHOICE" ] && read C <"$CHOICE"
echo "CHOICE ${C:-(the menu ended without one)}"

# After the menu has ended: HmiMain gets the knob back if the menu could not give it back itself.
menu_end() {
    wait "$LP"
    wait "$MP"
    echo "MENU_EXIT $?"
    "$M" restore
    echo "KNOB_RESTORE $?"
    flush
}

# Reboot via dspload (either left by cpl.sh or copied from the stick / CIC).
do_reboot() {
    RBIN=
    if [ -x /tmp/cpl_dspload ]; then
        RBIN=/tmp/cpl_dspload
    else
        for H in "$USB/CPL/dspload" "$USB/AAP/dspload" /mnt/hbdebug/cpl/dspload; do
            [ -f "$H" ] || continue
            if cp "$H" /tmp/inst_dspload && chmod 755 /tmp/inst_dspload && /tmp/inst_dspload verify /tmp/inst_dspload "$H"; then
                RBIN=/tmp/inst_dspload
                echo "REBOOT_HELPER $H"
                break
            fi
            rm -f /tmp/inst_dspload
        done
    fi
    flush
    if [ -n "$RBIN" ]; then
        "$RBIN" sysreboot
        echo "REBOOT_FAILED rc=$?"
    else
        echo "REBOOT_NO_HELPER"
    fi
    rm -f /tmp/inst_dspload
}

case "$C" in
both | cpl | aa | uncpl | unaa) ;;
*)
    echo NOTHING_INSTALLED
    menu_end
    if [ -f "$RB" ]; then
        echo "CONFIG_REBOOTING"
        do_reboot
    fi
    exit 0
    ;;
esac

echo "0 FINISHING THE LOG COPY" >"$PR"
wait "$LP" # the (un)installers must not move the logs while they are being copied
FAILED=0
LO=0
WHAT=INSTALLED
UN=
[ "$C" = uncpl ] && UN=cpl && T=CARPLAY
[ "$C" = unaa ] && UN=aa && T="ANDROID AUTO"
if [ -n "$UN" ]; then
    WHAT=UNINSTALLED
    echo "SEG 0 100 /tmp/uninst_progress $T" >"$PR"
    UN_PROGRESS=/tmp/uninst_progress UN_REBOOT="$RB" ksh "$DIR/uninstall.sh" "$UN"
    RC=$?
    echo "UNINSTALL_EXIT $UN $RC"
    [ "$RC" = 0 ] || FAILED=1
fi
if [ -z "$UN" ] && [ "$C" != aa ]; then
    HI=100
    [ "$C" = both ] && HI=50
    echo "SEG 0 $HI /tmp/cpl_progress CARPLAY" >"$PR"
    CPL_PROGRESS=/tmp/cpl_progress CPL_DEFER_REBOOT="$RB" CPL_SKIP_LOGS=1 ksh "$DIR/cpl.sh"
    RC=$?
    echo "CARPLAY_EXIT $RC"
    [ "$RC" = 0 ] || FAILED=1
    LO=$HI
fi
if [ -z "$UN" ] && [ "$FAILED" = 0 ] && [ "$C" != cpl ]; then
    echo "SEG $LO 100 /tmp/aap_progress ANDROID AUTO" >"$PR"
    flush
    ksh "$DIR/aa.sh"
    RC=$?
    echo "ANDROID_AUTO_EXIT $RC"
    [ "$RC" = 0 ] || FAILED=1
fi
flush
if [ -f "$RB" ]; then
    if [ "$FAILED" = 1 ]; then
        echo "FAILED_REBOOTING (changes need the restart)"
        sleep 8 # the error stays on the screen
    else
        echo "${WHAT}_REBOOTING"
        echo "100 DONE - RESTARTING CIC" >"$PR"
        sleep 4
    fi
    do_reboot
fi
[ "$FAILED" = 1 ] && echo "STOPPED_ON_AN_ERROR" || echo "UP_TO_DATE_NO_REBOOT"
menu_end
exit 0
