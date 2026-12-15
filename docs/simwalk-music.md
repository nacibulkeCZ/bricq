# BRICQ speaker and Simwalk

Use the I²S MAX98357A breakout with BCLK on GPIO18 (pin 12), LRCLK on GPIO19 (pin 35), and DIN on GPIO21 (pin 40). Use a common ground for the Pi and amplifier. Connect the speaker only across the two amplifier outputs. Disconnect battery and USB before changing wiring. See the [breakout guide](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/raspberry-pi-wiring).

After overheating, leave the speaker and amplifier disconnected until inspected. The software cannot detect a damaged coil, a failed output stage or DC across the speaker. Before enabling sound verify that GPIO17 (physical pin 11) is unused and the module has an SD_MODE input compatible with 3.3 V control. Never tie a GPIO to a 5 V rail. The SD control connection requires verification on the actual board. The kernel manages shutdown on stream stop. Mute does not close the stream. Driving SD high may select the left channel.

## Installation

From the updated repository in Windows PowerShell, run each command separately. Stop active robot modes first. The Pi needs internet for the package installation.

1. Run `./tools/install-windows-command.ps1` to refresh the Windows command.
2. Run `bricq push` to install this firmware on the Pi.
3. Only after verifying SD_MODE wiring, run `bricq music setup` and confirm GPIO17. The default admin account is `stepanek@bricq.local`. To override it use `bricq music setup username@hostname`. This installs mpv and alsa-utils, adds bricq to the audio group and configures `dtoverlay=max98357a,sdmode-pin=17`. The old no-sdmode configuration is backed up as config.txt.before-bricq-shutdown before migration. Playback stays locked until the running device tree shows the expected configuration. This check cannot verify a physical connection.
4. Reboot the Pi from the admin account. After reboot, use `ssh bricq "aplay -l"` to check for MAX98357A. If missing, check the overlay and boot configuration. Card detection alone cannot confirm the wiring.

## Music commands

Volume ranges from 0% to 100%. A new player session restores saved values through 30% and starts at 10% otherwise. The slider cannot limit electrical fault current. Simwalk requests the terminal music code on first remote Play. Stop song remains available without pairing.

Run `bricq music web` in Windows PowerShell to open the player automatically.
Leave that window open during standalone playback. From a Pi terminal the same
command prints a link. On a phone connected to the same network, open
[Music](http://bricq.local:5000/player) and enter the code shown in the terminal.
USB users can use [the USB address](http://10.12.194.1:5000/player).
The code changes each time the server starts. Keep the link private and use
this HTTP service only on a trusted network.

To walk and play music together, start `bricq simwalk` first. Use its music
library link or run `bricq music web` from Windows to open the existing player.
If you started standalone music first, close it with Ctrl+C before starting
Simwalk. Switching away from the driving page stops motion.

Use the volume slider during playback. The level carries over between
songs in the current session. Mute is temporary. Select a song to play, then
pause, resume, seek, skip or stop. Drop files or choose Upload to transfer
one or more local songs up to 64 MiB each. The web page rejects duplicate
names. The down arrow downloads a copy from the Pi. The bin permanently
removes the selected file after confirmation.

| Windows command | What happens |
|---|---|
| `bricq music` | Pick a file, upload it and play it |
| `bricq music upload` | Pick and save a file without playing |
| `bricq music "C:\Music\My song.mp3"` | Upload and play the specified file |
| `bricq music upload "C:\Music\My song.mp3"` | Upload the specified file silently |

MP3, WAV, FLAC, OGG and M4A files are stored in `~/.local/share/bricq/music` on the Pi across updates. Uploading the same name replaces that song. Keep the terminal open for standalone playback and press Ctrl+C to stop. If Simwalk is already running, it handles playback and you can stop it from the phone.

On the Pi, use `bricq music` to list songs and `bricq music "My song.mp3"` for standalone playback. Stop standalone playback before starting Simwalk. For phone playback, run `bricq simwalk`, open [the controls](http://bricq.local:5000) and select a song. Play and Stop song operate independently of motor controls. Only use the unauthenticated controller on a trusted network.

## Movement

Crawl cycles span 0.40–3.00 s and trot cycles span 0.50–3.00 s. The pace display divides the full stride by the stance time. It assumes straight travel at full stick, no slipping and perfect tracking. The Rate limited indicator appears for 0.6 seconds after a walking command exceeds the 5-degree limit per update. It cannot measure physical speed or detect slipping.

Stand first, release the sticks, then tap Wiggle for two sways over 2.4 seconds. STOP or loss of the control heartbeat interrupts the sway. The stride range is 4–80 mm. The default stays at 12 mm. Long strides at short cycle times can hit the rate limiter.
