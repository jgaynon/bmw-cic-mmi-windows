# instmenu: one stick for CarPlay and Android Auto

An install stick that carries both plugins. When it is plugged into the running CIC, a menu comes up on the screen:
turn the iDrive knob to choose **Install both**, **Install CarPlay**, **Install Android Auto**, **Config** or
**Close**, and press to confirm. A progress bar follows each plugin's install, then the CIC restarts once.

Under the title the menu shows the stick's version and **CIC Supported** when the CIC's own `codingtool` reads
`REMOTE_HMI` aktiv (HmiMain loads plugins only then), else **Coding: REMOTE_HMI not aktiv** (another value) or
**Coding: REMOTE_HMI not read** (no answer from `codingtool`). Either is the coding, not the build: the whole menu is
still offered. The menu only reads the coding; code the CIC as the main README says.

The menu also checks the running HmiMain against the builds CarPlay supports, the way the plugin does (the build
profiles in `cpl/src/plugin/iba_profiles.h`, their code fingerprints read from HmiMain). On a build that is not
among them the menu offers only **Extract FS0** (its flash copy is what adding the build takes, see CarPlay's
README) and **Close**, under **CIC Unsupported**. A build whose HmiMain does not load `libAppFramework.A.so`
(B1008-515-0831B, B1108-520-0835C and B0903-500-0846A, all 2008) cannot load any plugin: the same two items, under
**CIC Update Required**, and the CIC's software has to be updated first. The log (`INSTMENU.TXT`) names the running
build as HmiMain carries it (`build: HmiMain CIC_L6_..._Release B....-...-.... Build N ...`), whether CarPlay supports it or not.

A plugin already on the CIC (its `.so` in the flash's `Plugins/` folder; files left on the hard disk alone do not count)
has **Update CarPlay** or **Update Android Auto** instead (its installer replaces only the files that differ; **Update both** when both are there), and **Uninstall CarPlay** or **Uninstall Android Auto**.
Uninstall asks once more, then removes that plugin (flash and hard disk, with its settings and pairing) and restarts
the CIC; the other plugin stays. Logs not yet on the stick are saved to `UNINSTALL/` first.

**Config** offers:

- **Auto-open: ON / OFF** (shown when CarPlay is installed or on the stick) — toggles `/mnt/hbdebug/cpl/autostart.off` (clearing any
  stale `autostart.run` crash marker and `autostart.retry` when enabling) and mirrors it in `CPLSET/autostart.off` on the stick.
- **Drive side: LHD / RHD** (shown as Auto-open) — the side CarPlay tells the phone the driver sits on: writes
  `/mnt/hbdebug/cpl/drive.txt` (`0` LHD, `1` RHD) and the same in `CPLSET/drive.txt` on the stick, whose copy CarPlay's
  install puts on the CIC.
- **Disconnect delay: N s** (shown as Auto-open) — how long CarPlay waits after the car is switched off before it
  disconnects (the phone is paused meanwhile, and plays again if the car comes back on in time). Press it, turn the
  knob (left -, right +) from 0 to 30 s in steps of 5, and press again to confirm. Writes
  `/mnt/hbdebug/cpl/offdelay.txt` and `CPLSET/offdelay.txt` on the stick, whose copy CarPlay's install puts on the CIC.
  Without the file it is 5 s; 0 disconnects at once.
- **ASN nav prompts: ON / OFF** (shown when CarPlay is installed or on the stick, on Asian CICs with `/usr/bin/apnnav`
  or whenever `apnnav.on` is already present) — toggles `/mnt/hbdebug/cpl/apnnav.on` and mirrors it in
  `CPLSET/apnnav.on` on the stick. Off by default; enables the experimental in-RAM `apnnav` patch for CarPlay
  navigation prompts on connection `0x58` (see CarPlay's README).
- **Clear paired phones** (shown when CarPlay is installed) — asks once more (**Back** / **Clear**), then removes
  every phone's CarPlay pairing from `/mnt/hbdebug/cpl/state` and restarts the CIC at once: the Bluetooth link keys
  (the Phones list), the wired pair records (`lockdown/`, with their RSA keys), the phones' AirPlay keys, the CIC's
  own AirPlay and screen mirroring identities, and the Wi-Fi password. The MFi identity and the settings stay. Each
  iPhone then pairs again as with a new car: forget the car on it first (Bluetooth, and CarPlay's list of cars).
- **Extract FS0** — raw copy of `/dev/fs0` to `CICVER/` on the stick (no restart).

The switches apply from the next CIC start: **Close** after changing one on the CIC asks **Restart now** or **Later**.
Before CarPlay is installed they are set on the stick only, and CarPlay's install takes them (no restart of its own);
**Close** with nothing changed just says so.

Every text the menu shows is in `src/instmenu_text.h`.

Nothing of the menu is installed. While it is on screen the BMW screen behind it does not react to the
knob or the buttons around it; the knob goes back to normal when the menu closes, and at the
latest when the CIC restarts. If the menu cannot find the iDrive controller, it installs nothing, and after a
10 second countdown it extracts the FS0. Pull the stick during the countdown to skip it.

Each plugin is installed by its own stick's installer, unchanged, so the result is the same as with the separate
sticks.

## Use

Copy the install stick's files to the root of a FAT32 stick. Plug it into the glove box USB port after the CIC has
fully started.

The scripts use the stick the CIC ran them from (the folder its script launcher passes them), so another stick
plugged in at the same time is not touched. On a CIC that never links the stick to `/fs/usb0` (it is then only under
`/mnt/umass*`), or where `/fs/usb0` is another stick, the menu offers CarPlay only: Android Auto's installer looks for
its files in fixed paths. `INSTALL.TXT` then says `AA_NOT_OFFERED`.

Reports on the stick: `INSTALL.TXT` (the menu's launcher and uninstall), `INSTMENU.TXT` (the menu), `CPLINSTALL.TXT` and
`AAINSTALL.TXT` (each plugin's installer).

## Building a CarPlay-only menu stick

The scripts in `tools/` make a menu stick that carries **CarPlay only**: Android Auto is not on it, and the menu does
not offer to install it. From the repository's root, with `QNX_HOST` / `QNX_TARGET` set as for CarPlay's build
(`cpl/README.md`, also for Windows):

```bash
python3 cpl/tools/build.py                           # the CarPlay payload: cpl/out/usb/
python3 com/instmenu/tools/build_instmenu.py         # the menu: out/instmenu/instmenu
python3 com/instmenu/tools/stage_menu_stick.py       # the stick: out/menu-usb/
```

Then copy the contents of `out/menu-usb/` to the root of a FAT32 stick. On Windows, `build_instmenu.py --out` must be
on the repository's drive.

`stage_menu_stick.py` takes:

- `--cpl-usb DIR`, `--instmenu FILE`: a payload and a menu built elsewhere. Both must be of the source tree's
  `CPL_VERSION` (the payload's `VERSION`, and `instmenu.version` beside the menu if it is there).
- `--out DIR`: the staging directory, whose whole contents are replaced. Not the stick itself: the root of a drive is
  refused, and so is a directory that overlaps the inputs or the sources.
- `--force`: needed when the staging directory is not empty, also to stage again. **Everything in it is deleted**, once
  the new stick is complete.
- `--mfi DIR`: take `certificate.p7b` and `identity.pk8` (nothing else) from there instead of the payload's `MFI/`.
  They are private: do not publish a stick that has them.
- `--drive 0|1`: the drive side, `0` LHD or `1` RHD (`CPLSET/drive.txt`).
- `--autostart on|off`: Auto-open; `on` removes `CPLSET/autostart.off`, `off` writes it.

Without `--drive` and `--autostart` these settings stay as in the payload.

Licence: PolyForm Noncommercial 1.0.0 (`LICENSE.md`, `NOTICE.md`).
