"""Run once on Raspberry Pi OS as admin, via bricq music setup."""
from pathlib import Path
import os
import shutil
import subprocess

OVERLAY = 'dtoverlay=max98357a,no-sdmode'


def configure(boot):
    path = boot / 'config.txt'
    existing = path.read_text()
    active = [line.partition('#')[0].strip() for line in existing.splitlines()]
    if OVERLAY in active:
        return
    if any(line.startswith(('dtoverlay=max98357a', 'dtoverlay=hifiberry',
                            'dtoverlay=i2s-', 'dtparam=i2s=off')) for line in active):
        raise SystemExit('Existing I2S configuration found. Review ' + str(path))
    if not (boot / 'overlays/max98357a.dtbo').is_file():
        raise SystemExit('Missing MAX98357A overlay. Check Raspberry Pi OS firmware.')
    backup = boot / 'config.txt.before-bricq-audio'
    if not backup.exists():
        shutil.copyfile(path, backup)
    with path.open('a') as f:
        f.write('\n[all]\n# BRICQ speaker GPIO18/19/21\n' + OVERLAY + '\n')


if __name__ == '__main__':
    if os.geteuid() != 0:
        raise SystemExit('Use sudo as the Pi administrator.')
    boot = Path('/boot/firmware')
    if not (boot / 'config.txt').exists():
        boot = Path('/boot')
    subprocess.run(['id', 'bricq'], check=True)
    subprocess.run(['apt-get', 'update'], check=True)
    subprocess.run(['apt-get', 'install', '-y', '--no-install-recommends',
                    'mpv', 'alsa-utils'], check=True)
    subprocess.run(['usermod', '-aG', 'audio', 'bricq'], check=True)
    configure(boot)
    print('Audio configured. Stop robot modes and reboot the Pi before playback.')
