"""Run once on Raspberry Pi OS as admin, via bricq music setup."""
from pathlib import Path
import os
import shutil
import subprocess

LEGACY = 'dtoverlay=max98357a,no-sdmode'
OVERLAY = 'dtoverlay=max98357a,sdmode-pin=17'


def configure(boot):
    path = boot / 'config.txt'
    existing = path.read_text()
    active = [line.partition('#')[0].strip() for line in existing.splitlines()]
    if (sum(line.startswith('dtoverlay=max98357a') for line in active) > 1 or
            any(line not in (OVERLAY, LEGACY) and
                line.startswith(('dtoverlay=max98357a', 'dtoverlay=hifiberry',
                                 'dtoverlay=i2s-', 'dtparam=i2s=off', 'gpio=17='))
                for line in active)):
        raise SystemExit('Existing I2S configuration found. Review ' + str(path))
    if OVERLAY in active:
        return
    if not (boot / 'overlays/max98357a.dtbo').is_file():
        raise SystemExit('Missing MAX98357A overlay. Check Raspberry Pi OS firmware.')
    backup = boot / ('config.txt.before-bricq-shutdown' if LEGACY in active
                     else 'config.txt.before-bricq-audio')
    if not backup.exists():
        shutil.copyfile(path, backup)
    if LEGACY in active:
        lines = existing.splitlines(keepends=True)
        i = active.index(LEGACY)
        lines[i] = lines[i].replace(LEGACY, OVERLAY, 1)
        updated = ''.join(lines)
    else:
        updated = existing + '\n[all]\n# BRICQ speaker GPIO18/19/21, SD GPIO17\n' + OVERLAY + '\n'
    temp = boot / 'config.txt.bricq-new'
    with temp.open('x') as out:
        out.write(updated)
        out.flush()
        os.fsync(out.fileno())
    temp.replace(path)


if __name__ == '__main__':
    if os.geteuid() != 0:
        raise SystemExit('Use sudo as the Pi administrator.')
    boot = Path('/boot/firmware')
    if not (boot / 'config.txt').exists():
        boot = Path('/boot')
    subprocess.run(['id', 'bricq'], check=True)
    print('Requires a verified 3.3 V compatible SD_MODE input wired to free BCM17 (pin 11).')
    print('Never connect a pin tied to 5 V. Leave the speaker disconnected for inspection.')
    if input('Type GPIO17 to confirm the wiring and configure the driver: ').strip() != 'GPIO17':
        raise SystemExit('Cancelled without changes.')
    subprocess.run(['apt-get', 'update'], check=True)
    subprocess.run(['apt-get', 'install', '-y', '--no-install-recommends',
                    'mpv', 'alsa-utils'], check=True)
    subprocess.run(['usermod', '-aG', 'audio', 'bricq'], check=True)
    configure(boot)
    print('Audio configured. Stop robot modes and reboot the Pi before playback.')
