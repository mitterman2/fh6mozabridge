# Forza FFB Bridge for Linux

Replaces Forza Horizon 6's broken Linux force feedback on a Moza R5
wheelbase. Reads the game's UDP telemetry, models steering torque,
damping, centering and tire scrub, and writes them through evdev.

Four effect layers: `FF_CONSTANT` (Pacejka SAT + rear-slip oversteer),
`FF_DAMPER` (speed weight), `FF_SPRING` (geometric centering),
`FF_PERIODIC` sine (tire scrub).

## Install (Arch Linux)

```
sudo pacman -S --needed python python-evdev
sudo gpasswd -a "$USER" input
```

Log out and back in (or reboot) so the `input` group membership
applies. Verify:

```
id -nG | tr ' ' '\n' | grep '^input$' && echo ok
```

Other distros: install Python 3.11+ and `python-evdev` (`pip install
evdev` in a venv if there's no system package), and add yourself to
the `input` group the same way.

Kernel must be 6.18 or newer for the hid-pidff Moza fixes. Check:

```
uname -r
```

Drop the project anywhere; no build step.

```
cd ~/fhmozabridge
```

## Configure Forza Horizon 6

Settings -> HUD and Gameplay -> Data Out:

- Data Out: **On**
- IP: `127.0.0.1`
- Port: `20066`

Same screen, FFB settings:

- FFB Scale: **0** (silences Wine's broken stream)
- Center Spring, Wheel Damper, Mechanical Trail: 0

In Boxflat: FFB strength 100%, damper / friction / inertia sliders 0.

## Run

```
python3 bridge.py
```

Expected startup:

```
forza ffb bridge starting
wheel found at /dev/input/by-id/usb-Gudsen_MOZA_R5_Base_...-event-joystick
opened device: Gudsen MOZA R5 Base
constant force effect uploaded id 0
damper effect uploaded id 1
spring effect uploaded id 2
periodic effect uploaded id 3
listening on udp 0.0.0.0:20066
```

Ctrl-C stops cleanly; the wheel returns to free.

## Tuning

All knobs are constants at the top of `bridge.py`. Edit and restart.
The main intensity dial is `SAT_MASTER_GAIN`. See the comments next
to each constant for what to change when something feels wrong.

## References

Aligning torque (front + rear-sideslip Pacejka) is adapted from
[irFFB2026](https://github.com/thogue95/irFFB2026); see the docstring
on `compute_sat` in `bridge.py` for the source citation and the
deviations.
