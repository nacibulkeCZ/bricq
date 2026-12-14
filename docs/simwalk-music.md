# BRICQ speaker and Simwalk

Use the I²S MAX98357A breakout with BCLK on GPIO18 (pin 12), LRCLK on GPIO19 (pin 35), and DIN on GPIO21 (pin 40). Use a common ground. This configuration assumes the board enables SD_MODE by default. Disconnect power before changing wiring. See the [breakout guide](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/raspberry-pi-wiring).

## Installation

From the updated repository in Windows PowerShell, run each command separately. Stop active robot modes first. The Pi needs internet for the package installation.

1. Run `./tools/install-windows-command.ps1` to refresh the Windows command.
2. Run `bricq push` to install this firmware on the Pi.
3. Run `bricq music setup` once. The default admin account is `stepanek@bricq.local`. To override it use `bricq music setup username@hostname`. This installs mpv and alsa-utils, adds bricq to the audio group, and enables the MAX98357A overlay with no SD_MODE GPIO. It backs up config.txt next to the original before adding the overlay.
4. Reboot the Pi from the admin account. After reboot, use `ssh bricq "aplay -l"` to check for MAX98357A. If missing, check the overlay and boot configuration. Card detection alone cannot confirm the wiring.

## Music commands

| Windows command | What happens |
|---|---|
| `bricq music` | Pick a file, upload it and play it |
| `bricq music upload` | Pick and save a file without playing |
| `bricq music "C:\Music\My song.mp3"` | Upload and play the specified file |
| `bricq music upload "C:\Music\My song.mp3"` | Upload the specified file silently |

MP3, WAV, FLAC, OGG and M4A files are stored in `~/.local/share/bricq/music` on the Pi across updates. Uploading the same name replaces that song. Keep the terminal open for standalone playback and press Ctrl+C to stop. If Simwalk is already running, it handles playback and you can stop it from the phone.

On the Pi, use `bricq music` to list songs and `bricq music "My song.mp3"` for standalone playback. Stop standalone playback before starting Simwalk. For phone playback, run `bricq simwalk`, open [the controls](http://bricq.local:5000) and select a song. Play and Stop song operate independently of motor controls. Only use the unauthenticated controller on a trusted network.

## Movement

Stand first, release the sticks, then tap Wiggle for two sways over 2.4 seconds. STOP or loss of the control heartbeat interrupts the sway. The stride range is 4–65 mm. The default stays at 12 mm. Long strides at short cycle times can hit the rate limiter.
