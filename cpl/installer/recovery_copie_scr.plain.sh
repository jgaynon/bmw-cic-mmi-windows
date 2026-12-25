#!/bin/ksh
# CarPlay (CPPlugin) recovery / uninstall script for the BMW CIC HIGH (encoded as the stick's copie_scr.sh).
#
# Removes CarPlay from the CIC:
#   flash /mnt/EFS_RO/Hmi/data/ro/Plugins/CPL
#   alt   /mnt/hbuser/*/ro/Plugins/CPL (if present)
#   HDD   /mnt/hbdebug/cpl
#
# Saves existing CarPlay logs (and sloginfo) to CPLRECOVERY/<n>/ on the stick before removing /mnt/hbdebug/cpl.
# Reboots the CIC once if anything was removed (so it never loops).
# Report goes to the stick: CPLRECOVERY.TXT.
PATH=/bin:/usr/bin:/sbin:/usr/sbin:/opt/bin:/mnt/EFS_RO/opt/bin:/mnt/EFS_RO/bin:/proc/boot
export PATH
umask 022
# The stick: $1. The CIC's script launcher (proc_scriptlauncher) runs a decoded copy of this script from
# /HBpersistence ($0 is no help) and passes the folder it found copie_scr.sh in, the stick's own mount (/mnt/umass...,
# where vdev-medialaunch mounts it). Not a fixed path or a search: with two sticks in, that could be the other one.
USB=$1
if [ -z "$USB" ] || [ ! -f "$USB/copie_scr.sh" ]; then
    # Not the stick's folder: nowhere on a stick to report it, so the CIC's /tmp (until it restarts) and stderr.
    E="NO_STICK (\$1 \"$USB\" has no copie_scr.sh: run by the CIC's script launcher, it is the stick's folder)"
    echo "$E" >>/tmp/cplrecovery_no_stick.txt
    echo "$E" >&2
    exit 79
fi
LOG="$USB/CPLRECOVERY.TXT"
PLUG=/mnt/EFS_RO/Hmi/data/ro/Plugins
CTARGET="$PLUG/CPL"
CDIR=/mnt/hbdebug/cpl
V=/tmp/cpl_dspload

echo "=== CarPlay recovery / uninstall ===" >>"$LOG" || exit 80
exec >>"$LOG" 2>&1
flush() {
    /bin/sync 2>/dev/null
    sync 2>/dev/null
}

# Check whether any CarPlay directories exist before modifying anything or writing log backups.
ANY=0
[ -d "$CTARGET" ] && ANY=1
[ -d "$CDIR" ] && ANY=1
for ALT in /mnt/hbuser/*/ro/Plugins; do
    [ -d "$ALT/CPL" ] && ANY=1
done
if [ "$ANY" = 0 ]; then
    echo "NOTHING_TO_REMOVE"
    echo "ALREADY_CLEAN_NO_REBOOT"
    flush
    exit 0
fi

# Copy dspload to /tmp before removing /mnt/hbdebug/cpl so it can reboot the CIC at the end.
REBOOT_BIN=
for H in "$CDIR/dspload" "$USB/CPL/dspload"; do
    [ -f "$H" ] || continue
    if cp "$H" "$V" && chmod 755 "$V" && "$V" verify "$V" "$H"; then
        REBOOT_BIN="$V"
        echo "REBOOT_HELPER $H"
        break
    fi
    rm -f "$V"
done

# Back up sloginfo and existing CarPlay logs (never MFi keys) before removing /mnt/hbdebug/cpl.
# One mkdir per level: the CIC's mkdir -p fails across /mnt.
save_logs() {
    [ -d "$USB/CPLRECOVERY" ] || mkdir "$USB/CPLRECOVERY" || {
        echo "LOG_BACKUP_NO_DIR (continuing uninstall)"
        return 0
    }
    L=
    for N in 1 2 3 4 5 6 7 8 9 10; do
        [ -d "$USB/CPLRECOVERY/$N" ] && continue
        L="$USB/CPLRECOVERY/$N"
        break
    done
    if [ -z "$L" ] || ! mkdir "$L"; then
        echo "LOG_BACKUP_FULL (continuing uninstall)"
        return 0
    fi
    sloginfo >"$L/slog.txt" 2>&1 && echo "LOG_SLOG -> CPLRECOVERY/${L##*/}/slog.txt" || echo "LOG_SLOG_FAILED"
    if [ -d "$CDIR/logs" ]; then
        for F in "$CDIR"/logs/*; do
            [ -f "$F" ] || continue
            cp "$F" "$L/${F##*/}" && echo "LOG_SAVED ${F##*/}" || echo "LOG_SAVE_FAILED ${F##*/}"
        done
    fi
    flush
}

save_logs

CHANGED=0
FLASH_OK=1

# ---- 1. Plugin on flash (/mnt/EFS_RO/Hmi/data/ro/Plugins/CPL) ----
FCHG=0
for F in "$CTARGET"/* "$CTARGET"/.CPPlugin.*; do
    [ -f "$F" ] && FCHG=1
done
FDIR=0
[ -d "$CTARGET" ] && FDIR=1
if [ "$FCHG" = 1 ] || [ "$FDIR" = 1 ]; then
    flush
    if mount -uw /mnt/EFS_RO || mount -u -w /dev/fs0p3 /mnt/EFS_RO; then
        for F in "$CTARGET"/* "$CTARGET"/.CPPlugin.*; do
            [ -f "$F" ] || continue
            rm -f "$F" && {
                echo "REMOVED $F"
                CHANGED=1
            } || {
                echo "REMOVE_FAILED $F"
                FLASH_OK=0
            }
        done
        if [ "$FLASH_OK" = 1 ] && [ "$FDIR" = 1 ]; then
            rm -Rf "$CTARGET"
            if [ -d "$CTARGET" ]; then
                echo "DIR_LEFT_EMPTY $CTARGET"
            else
                echo "DIR_REMOVED $CTARGET"
            fi
        fi
        flush
        mount -ur /mnt/EFS_RO || mount -u -r /dev/fs0p3 /mnt/EFS_RO
        flush
        if [ "$FLASH_OK" = 1 ]; then
            if [ "$FCHG" = 1 ]; then
                echo "CPL_PLUGIN_REMOVED"
            else
                echo "CPL_PLUGIN_NONE"
            fi
        else
            echo "CPL_PLUGIN_REMOVE_FAILED (HDD files left in place)"
            ls -l "$CTARGET"
        fi
    else
        echo "REMOUNT_RW_FAIL (nothing changed on flash; HDD files left in place)"
        FLASH_OK=0
    fi
else
    echo "CPL_PLUGIN_NONE"
fi

# ---- 2. Alternative HmiMain plugin copies (/mnt/hbuser/*/ro/Plugins/CPL) ----
for ALT in /mnt/hbuser/*/ro/Plugins; do
    [ -d "$ALT/CPL" ] || continue
    AOK=1
    for F in "$ALT/CPL"/* "$ALT/CPL"/.CPPlugin.*; do
        [ -f "$F" ] || continue
        rm -f "$F" && {
            echo "REMOVED $F"
            CHANGED=1
        } || {
            echo "REMOVE_FAILED $F"
            AOK=0
        }
    done
    [ "$AOK" = 1 ] || continue
    rm -Rf "$ALT/CPL"
    if [ -d "$ALT/CPL" ]; then
        echo "ALT_DIR_LEFT_EMPTY $ALT/CPL"
    else
        echo "ALT_DIR_REMOVED $ALT/CPL"
    fi
done

# ---- 3. HDD files (/mnt/hbdebug/cpl) ----
if [ "$FLASH_OK" = 1 ] && [ -d "$CDIR" ]; then
    HCHG=0
    for F in "$CDIR"/* "$CDIR"/.[!.]*; do
        if [ -f "$F" ] || [ -d "$F" ] || [ -L "$F" ]; then
            HCHG=1
            break
        fi
    done
    rm -Rf "$CDIR"
    if [ -d "$CDIR" ]; then
        if [ "$HCHG" = 1 ]; then
            echo "HDD_DIR_REMOVE_FAILED $CDIR"
            ls -lR "$CDIR"
        else
            echo "HDD_DIR_LEFT_EMPTY $CDIR"
        fi
    else
        echo "HDD_DIR_REMOVED $CDIR"
        [ "$HCHG" = 1 ] && CHANGED=1
    fi
elif [ ! -d "$CDIR" ]; then
    echo "CPL_HDD_NONE"
fi

ls -l "$PLUG" /mnt/hbdebug
flush

if [ "$CHANGED" = 1 ]; then
    if [ -n "$REBOOT_BIN" ]; then
        echo "REMOVED_REBOOTING"
        flush
        "$REBOOT_BIN" sysreboot
    else
        echo "REMOVED_NO_REBOOT_HELPER (restart the CIC manually: hold volume knob 25 s)"
    fi
else
    echo "NOTHING_CHANGED_NO_REBOOT"
fi
rm -f "$V"
flush
exit 0
