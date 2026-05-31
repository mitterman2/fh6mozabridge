"""
Forza FFB Bridge for Linux.

Reads Forza Horizon 6 telemetry over UDP, models the forces a real
steering column would experience from the car's physics state, and
writes those forces to a Moza R5 wheelbase through Linux evdev. This
is a full replacement for FH6's broken Linux force feedback, not a
damper add-on. Wine is not in the loop.
"""

import glob
import math
import signal
import socket
import struct
import sys
import time
from typing import Optional, Tuple

import evdev
from evdev import ecodes, ff


# Network and device discovery.
UDP_HOST = "127.0.0.1"
UDP_PORT = 20066
WHEEL_GLOB = "/dev/input/by-id/usb-Gudsen_MOZA_R5_Base_*-event-joystick"

# Aligning torque (the main steering force). The output uses the
# Pacejka Magic Formula; see compute_sat for the source and adaptation.
# SAT_GAIN is the front-axle scalar applied after Pacejka. Raise for
# more front steering weight.
SAT_GAIN = 1.0

# Final master gain applied to the summed (front + oversteer) constant
# force before scaling and clamping. Use this as the single knob to
# dial overall constant-force intensity up or down without changing
# the front-to-rear balance set by SAT_GAIN and OVERSTEER_GAIN.
# Target: peak SAT (100%) should land at the front-tire grip limit,
# with a gradual buildup through normal cornering.
SAT_MASTER_GAIN = 0.55

# Pacejka Magic Formula coefficients (Front SAT). Adapted from
# irFFB2026 (https://github.com/thogue95/irFFB2026 irFFB2026.cpp
# "Understeer (Front SAT Pacejka)", around line 1613). B reduced from
# 3.0 to 1.2 because Forza pre-normalizes slip angle (|alpha|=1 means
# grip limit) whereas iRacing slip is in radians; with B=1.2 the curve
# peaks at alpha ~= 1.0.
PACEJKA_B = 1.2
PACEJKA_C = 1.75
PACEJKA_D = 0.70
PACEJKA_E = -0.55

# Exponential moving average factor applied per packet to the slip
# angle inputs. Forza's raw slip stream is noisy at 60 Hz; without
# smoothing the constant force jitters audibly. alpha=0.15 gives a
# time constant of ~0.11 s at 60 Hz.
SLIP_SMOOTHING_ALPHA = 0.15

# Oversteer / traction-loss feel. The Pacejka shape is adapted from
# irFFB2026 (https://github.com/thogue95/irFFB2026 irFFB2026.cpp
# around line 1590, "Oversteer (Rear SAT Pacejka)"). The reference
# uses chassis sideslip Vy/Vx; we substitute Forza's per-tire rear
# slip angle (TireSlipAngleRear{L,R}, normalized so |val|=1 means at
# grip limit). Two reasons: per-tire slip is frame-independent (no
# guessing whether velocity is world or local), and it directly
# reflects rear-tire slip rather than full-chassis kinematics. B is
# adjusted from 2.5 to 1.5 so the curve peaks near rear_slip=1, the
# same kind of rescaling we already do for the front SAT.
OVERSTEER_GAIN = 0.4
OVERSTEER_PACEJKA_B = 1.5
OVERSTEER_PACEJKA_C = 1.85
OVERSTEER_PACEJKA_D = 0.85
OVERSTEER_PACEJKA_E = -0.88
OVERSTEER_SOFT_RAMP = 0.05
# irFFB2026 uses alpha=0.030, which is a ~0.55s time constant at
# 60 Hz. We tried faster (0.10) and got the symptom the reference
# slow filter is designed to suppress: the moment a slide ends and
# Forza's reported rear slip flips sign, an under-filtered signal
# yanks the wheel violently the other way. Slow smoothing matches
# the natural relaxation-length lag of real tires and the inertia
# of a real steering column. Stick with the reference value.
OVERSTEER_SMOOTHING_ALPHA = 0.03

# SAT / oversteer speed ramp. At low speed there is no significant
# tire lateral force, therefore no aligning torque in a real car.
# Without this gate, the constant force would still fire from
# whatever small slip values Forza reports while the car is
# stationary or rolling, and at those speeds the damper and spring
# are both at zero (their own ramps) so nothing resists the constant
# force. The wheel slams to its stops. Below SAT_DEADZONE_KMH the
# constant force is hard zero; ramps linearly to full at
# SAT_FULL_KMH.
SAT_DEADZONE_KMH = 5.0
SAT_FULL_KMH = 30.0

# Grip fade: as tires move past their slip limit (combined slip > 1),
# fade the damper and centering spring so the "wheel goes light"
# transition is felt. This is how real cars and physics-derived sims
# (AC, iRacing) feel at the limit: tire lateral force drops, so all
# the forces that depend on it drop too. We can't drop the front SAT
# from physics, but we can fade the two synthesized force layers
# that would otherwise mask the change. RESIDUALs are the fraction
# of each force kept at full slip; if they go too low the wheel has
# no authority during the slide and whips to the stops.
GRIP_FADE_START = 1.0
GRIP_FADE_END = 2.0
SPRING_SLIP_RESIDUAL = 0.50
DAMPER_SLIP_RESIDUAL = 0.85

# Tire-scrub vibration (FF_PERIODIC sine wave). Fires when either
# axle's slip exceeds the peak-grip threshold, scaling magnitude with
# how far past peak the tires are pushed. Uses Forza's per-tire slip
# values; the constants are named *_DEG to follow the original spec
# but Forza transmits slip already normalized (|val|=1 at the grip
# limit), so 1.0 here means "right at the grip limit". With
# SLIDE_FULL_DEG=2.0, vibration ramps from 0% at the limit to 100%
# once slip has progressed 2.0 normalized units past it.
MAX_VIBRATION = 5000
PEAK_SLIP_DEG = 0.8
SLIDE_FULL_DEG = 1.5
VIBRATION_FREQ_HZ = 30
# Scrub speed ramp: tire scrub is friction x sliding-speed, so a
# low-speed spin should not produce full-intensity buzz. Hard zero
# below SCRUB_DEADZONE_KMH, linear ramp to full at SCRUB_FULL_KMH.
SCRUB_DEADZONE_KMH = 5.0
SCRUB_FULL_KMH = 60.0

# Speed-dependent damping (the "heavier at speed" component).
DEADZONE_KMH = 5
MAX_SPEED_KMH = 200
MAX_DAMPER = 18000

# Geometric centering via FF_SPRING. Forza FH6 Data Out does not
# expose the player's Steer input (verified empirically by scanning
# every byte of the packet across full-range cornering, see
# find_steer_offset.py), so a pure telemetry model has no way to
# "pull the wheel back" because it does not know where the wheel is.
# FF_SPRING delegates centering to the kernel: the wheel hardware
# reports its own absolute position, the kernel applies a force
# toward the spring center, and the result feels like the caster/KPI
# geometric centering of a real car. Strength scales with speed.
SPRING_MAX_COEFFICIENT = 8000
SPRING_MAX_SATURATION = 8000
SPRING_FULL_KMH = 60.0

# Cap on the FF_CONSTANT magnitude. The signed int16 range is +/-32767;
# leaving headroom prevents clipping during transient peaks.
CONSTANT_FORCE_MAX = 28000

# Flip if countersteer pulls the wheel the wrong way during a slide.
INVERT_SAT_DIRECTION = False

# Forza Sled packet field offsets (little-endian). Verified against FH6
# packet dumps. The PROJECT.md table was inaccurate for both speed and
# slip angle: 132 is WheelInPuddleDepth (always 0), 232 is something
# else (PositionX-like), so we read velocity directly and slip angle
# from the standard Sled position 164/168.
OFFSET_IS_RACE_ON = 0
OFFSET_VELOCITY_X = 32
OFFSET_VELOCITY_Y = 36
OFFSET_VELOCITY_Z = 40
OFFSET_SLIP_ANGLE_FL = 164
OFFSET_SLIP_ANGLE_FR = 168
OFFSET_SLIP_ANGLE_RL = 172
OFFSET_SLIP_ANGLE_RR = 176
OFFSET_COMBINED_SLIP_FL = 180
OFFSET_COMBINED_SLIP_FR = 184
OFFSET_COMBINED_SLIP_RL = 188
OFFSET_COMBINED_SLIP_RR = 192
PACKET_MIN_LEN = 196

SOCKET_TIMEOUT_SEC = 1.0
LOG_INTERVAL_SEC = 1.0
RECV_BUFFER_SIZE = 2048

# FF_CONSTANT direction. 0x4000 is the conventional "left" cardinal in
# the evdev direction encoding; combined with a signed level, positive
# level drives one rotational direction and negative drives the other.
FF_DIRECTION = 0x4000


_running = True


def _handle_signal(signum: int, frame) -> None:
    global _running
    _running = False


def log(msg: str) -> None:
    print(msg, flush=True)


def find_wheel() -> str:
    matches = sorted(glob.glob(WHEEL_GLOB))
    if not matches:
        log("error: moza r5 wheel not found at " + WHEEL_GLOB)
        log("plug it in and run again")
        sys.exit(1)
    return matches[0]


def clamp(value: float, lo: float, hi: float) -> float:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


def _compute_oversteer_norm(rear_slip_smoothed: float) -> float:
    """Pacejka oversteer torque from rear-tire slip angle. Pacejka
    shape and soft-ramp logic from irFFB2026 (Oversteer (Rear SAT
    Pacejka) block). Reference uses chassis sideslip Vy/Vx; we
    substitute Forza's per-tire rear slip angle which is frame-
    independent and directly reflects the rear tires' state. B is
    adjusted (2.5 -> 1.5) to match Forza's normalized slip scale
    (|val|=1 = grip limit).

    Deliberate deviation from the reference: the `(2 - |sa|)`
    amplification factor is dropped. That term was tuned for
    irFFB2026's chassis-sideslip input (Vy/Vx) where sa stays well
    below 1; applied to our per-tire input where sa can reach
    Pacejka's D peak (0.85), it produced 1.3x-1.9x over-amplification
    that saturated the cap during ordinary mid-corner driving."""
    a = abs(rear_slip_smoothed)
    br = OVERSTEER_PACEJKA_B * rear_slip_smoothed
    inner = br - OVERSTEER_PACEJKA_E * (br - math.atan(br))
    sa = OVERSTEER_PACEJKA_D * math.sin(OVERSTEER_PACEJKA_C * math.atan(inner))
    if a < OVERSTEER_SOFT_RAMP:
        ramp = a / OVERSTEER_SOFT_RAMP
    else:
        ramp = 1.0
    return sa * ramp * OVERSTEER_GAIN


def compute_sat(
    slip_fl: float,
    slip_fr: float,
    load_fl: float,
    load_fr: float,
    rear_slip_smoothed: float,
    speed_kmh: float,
) -> int:
    """Self-aligning torque, returned as a signed int16 ready for
    FF_CONSTANT.level. Two contributions are summed:

    1. Front-axle SAT via Pacejka Magic Formula
       F_y = D * sin(C * atan(B*x - E*(B*x - atan(B*x)))).
       Adapted from irFFB2026
       (https://github.com/thogue95/irFFB2026 irFFB2026.cpp around
       line 1613, "Understeer (Front SAT Pacejka)").

    2. Rear-axle oversteer torque, also Pacejka but with different
       coefficients, driven by per-tire rear slip angle. Adapted
       from the same file around line 1590. This is what makes the
       breakaway audible through the wheel and pulls toward
       countersteer during a slide.

    slip_fl, slip_fr:     Forza TireSlipAngle front, normalized so
                          |val|=1 means at the grip limit. Sign
                          preserves direction.
    load_fl, load_fr:     per-tire vertical-load proxy in [0, 1].
                          Forza FH6 Data Out does not expose Fz
                          directly, so the caller passes
                          clamp(TireCombinedSlip, 0, 1) as the v1
                          fallback. Load scales the Pacejka peak D.
    rear_slip_smoothed:   EMA-filtered average of TireSlipAngleRear
                          left+right, signed. Frame-independent
                          replacement for the irFFB2026 chassis-
                          sideslip input.
    """
    alpha = (slip_fl + slip_fr) / 2.0
    load = (load_fl + load_fr) / 2.0
    if load < 0.0:
        load = 0.0
    elif load > 1.0:
        load = 1.0

    peak = PACEJKA_D * load
    bx = PACEJKA_B * alpha
    inner = bx - PACEJKA_E * (bx - math.atan(bx))
    front_norm = peak * math.sin(PACEJKA_C * math.atan(inner)) * SAT_GAIN

    over_norm = _compute_oversteer_norm(rear_slip_smoothed)

    speed_factor = _compute_sat_speed_factor(speed_kmh)
    total_norm = (front_norm + over_norm) * speed_factor * SAT_MASTER_GAIN
    if INVERT_SAT_DIRECTION:
        total_norm = -total_norm
    level = int(total_norm * 32767)
    return int(clamp(level, -CONSTANT_FORCE_MAX, CONSTANT_FORCE_MAX))


def _compute_sat_speed_factor(speed_kmh: float) -> float:
    """Returns a multiplier in [0, 1] that ramps the constant-force
    output by speed. Hard zero below SAT_DEADZONE_KMH so the wheel
    stays free when the car is stationary or crawling (where damper
    and spring are also zero and have no authority to control any
    applied constant force)."""
    if speed_kmh < SAT_DEADZONE_KMH:
        return 0.0
    if speed_kmh >= SAT_FULL_KMH:
        return 1.0
    return (speed_kmh - SAT_DEADZONE_KMH) / (SAT_FULL_KMH - SAT_DEADZONE_KMH)


def compute_grip_fade(max_combined_slip: float) -> float:
    """Returns a multiplier in [0, 1]: 1.0 when grip is intact, 0.0
    when far past the limit, linear ramp between. Used to fade the
    centering spring and damper as the tires saturate, so the
    dynamic SAT/oversteer changes can be felt instead of being
    masked by constant centering."""
    if max_combined_slip <= GRIP_FADE_START:
        return 1.0
    if max_combined_slip >= GRIP_FADE_END:
        return 0.0
    return 1.0 - (max_combined_slip - GRIP_FADE_START) / (
        GRIP_FADE_END - GRIP_FADE_START
    )


def compute_damper(speed_kmh: float, grip_fade: float) -> int:
    if speed_kmh < DEADZONE_KMH:
        return 0
    mag = MAX_DAMPER * speed_kmh / MAX_SPEED_KMH
    if mag > MAX_DAMPER:
        mag = MAX_DAMPER
    # Damper fades partway during slip (residual ensures the wheel
    # is not completely free during a slide).
    fade = DAMPER_SLIP_RESIDUAL + (1.0 - DAMPER_SLIP_RESIDUAL) * grip_fade
    return int(mag * fade)


def compute_scrub(
    fslip_avg: float, rslip_avg: float, speed_kmh: float,
) -> Tuple[int, float]:
    """Tire-scrub vibration magnitude. Returns (magnitude, intensity)
    where intensity is the [0, 1] fraction of MAX_VIBRATION applied.
    Either axle's slip excess past PEAK_SLIP_DEG drives the effect;
    whichever is more saturated wins. Intensity is then scaled by a
    speed factor so a low-speed spin does not buzz at full strength
    (tire scrub is friction x sliding speed)."""
    front_excess = abs(fslip_avg) - PEAK_SLIP_DEG
    if front_excess < 0.0:
        front_excess = 0.0
    rear_excess = abs(rslip_avg) - PEAK_SLIP_DEG
    if rear_excess < 0.0:
        rear_excess = 0.0
    intensity = max(front_excess, rear_excess) / SLIDE_FULL_DEG
    if intensity > 1.0:
        intensity = 1.0
    elif intensity < 0.0:
        intensity = 0.0
    if speed_kmh < SCRUB_DEADZONE_KMH:
        speed_factor = 0.0
    elif speed_kmh >= SCRUB_FULL_KMH:
        speed_factor = 1.0
    else:
        speed_factor = (speed_kmh - SCRUB_DEADZONE_KMH) / (
            SCRUB_FULL_KMH - SCRUB_DEADZONE_KMH
        )
    intensity = intensity * speed_factor
    return int(MAX_VIBRATION * intensity), intensity


def compute_spring(speed_kmh: float, grip_fade: float) -> Tuple[int, int]:
    """Returns (coefficient, saturation) for the centering spring.
    Ramps from 0 at standstill to max at SPRING_FULL_KMH, then is
    faded down by grip_fade so that during a slide the spring
    releases and the SAT/oversteer changes show through."""
    speed_ratio = speed_kmh / SPRING_FULL_KMH
    if speed_ratio > 1.0:
        speed_ratio = 1.0
    elif speed_ratio < 0.0:
        speed_ratio = 0.0
    fade = SPRING_SLIP_RESIDUAL + (1.0 - SPRING_SLIP_RESIDUAL) * grip_fade
    coeff = int(SPRING_MAX_COEFFICIENT * speed_ratio * fade)
    sat = int(SPRING_MAX_SATURATION * speed_ratio * fade)
    return coeff, sat


def build_constant_effect(effect_id: int, level: int) -> ff.Effect:
    envelope = ff.Envelope(0, 0, 0, 0)
    constant = ff.Constant(level=level, ff_envelope=envelope)
    effect_type = ff.EffectType(ff_constant_effect=constant)
    return ff.Effect(
        ecodes.FF_CONSTANT,
        effect_id,
        FF_DIRECTION,
        ff.Trigger(0, 0),
        ff.Replay(0, 0),
        effect_type,
    )


def build_damper_effect(effect_id: int, magnitude: int) -> ff.Effect:
    condition = ff.Condition(
        right_saturation=magnitude,
        left_saturation=magnitude,
        right_coeff=magnitude,
        left_coeff=magnitude,
        deadband=0,
        center=0,
    )
    conditions = (ff.Condition * 2)(condition, condition)
    effect_type = ff.EffectType(ff_condition_effect=conditions)
    return ff.Effect(
        ecodes.FF_DAMPER,
        effect_id,
        0,
        ff.Trigger(0, 0),
        ff.Replay(0, 0),
        effect_type,
    )


def build_periodic_effect(effect_id: int, magnitude: int) -> ff.Effect:
    """FF_PERIODIC sine wave for tire-scrub vibration. Period derived
    from VIBRATION_FREQ_HZ. Infinite duration; magnitude is updated
    in place per packet. Direction matches the constant-force
    convention (0x4000); the kernel's fftest.c reference uses the
    same value for its periodic example, and some HID PID
    translations treat direction=0 as no-output."""
    periodic = ff.Periodic(
        waveform=ecodes.FF_SINE,
        period=int(1000 / VIBRATION_FREQ_HZ),
        magnitude=magnitude,
        offset=0,
        phase=0,
        envelope=ff.Envelope(0, 0, 0, 0),
        custom_len=0,
        custom_data=None,
    )
    effect_type = ff.EffectType(ff_periodic_effect=periodic)
    return ff.Effect(
        ecodes.FF_PERIODIC,
        effect_id,
        FF_DIRECTION,
        ff.Trigger(0, 0),
        ff.Replay(0, 0),
        effect_type,
    )


def build_spring_effect(
    effect_id: int, coefficient: int, saturation: int,
) -> ff.Effect:
    """Position-based centering spring: kernel computes
    force = coefficient * (wheel_position - center), clamped to
    +/- saturation."""
    condition = ff.Condition(
        right_saturation=saturation,
        left_saturation=saturation,
        right_coeff=coefficient,
        left_coeff=coefficient,
        deadband=0,
        center=0,
    )
    conditions = (ff.Condition * 2)(condition, condition)
    effect_type = ff.EffectType(ff_condition_effect=conditions)
    return ff.Effect(
        ecodes.FF_SPRING,
        effect_id,
        0,
        ff.Trigger(0, 0),
        ff.Replay(0, 0),
        effect_type,
    )


def parse_packet(data: bytes) -> Optional[dict]:
    """Returns parsed fields as a dict, or None if the packet is too
    short. Using a dict here because the field count has grown past
    what an ordered tuple stays readable for."""
    if len(data) < PACKET_MIN_LEN:
        return None
    is_race_on = struct.unpack_from("<i", data, OFFSET_IS_RACE_ON)[0]
    vx, vy, vz = struct.unpack_from("<fff", data, OFFSET_VELOCITY_X)
    speed_ms = math.sqrt(vx * vx + vy * vy + vz * vz)
    slip_fl = struct.unpack_from("<f", data, OFFSET_SLIP_ANGLE_FL)[0]
    slip_fr = struct.unpack_from("<f", data, OFFSET_SLIP_ANGLE_FR)[0]
    slip_rl = struct.unpack_from("<f", data, OFFSET_SLIP_ANGLE_RL)[0]
    slip_rr = struct.unpack_from("<f", data, OFFSET_SLIP_ANGLE_RR)[0]
    cs_fl = struct.unpack_from("<f", data, OFFSET_COMBINED_SLIP_FL)[0]
    cs_fr = struct.unpack_from("<f", data, OFFSET_COMBINED_SLIP_FR)[0]
    cs_rl = struct.unpack_from("<f", data, OFFSET_COMBINED_SLIP_RL)[0]
    cs_rr = struct.unpack_from("<f", data, OFFSET_COMBINED_SLIP_RR)[0]
    return {
        "is_race_on": is_race_on,
        "speed_ms": speed_ms,
        "slip_fl": slip_fl,
        "slip_fr": slip_fr,
        "slip_rl": slip_rl,
        "slip_rr": slip_rr,
        "cs_fl": cs_fl,
        "cs_fr": cs_fr,
        "cs_rl": cs_rl,
        "cs_rr": cs_rr,
    }


def main() -> int:
    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    log("forza ffb bridge starting")

    wheel_path = find_wheel()
    log("wheel found at " + wheel_path)

    try:
        device = evdev.InputDevice(wheel_path)
    except PermissionError:
        log("error: cannot open wheel device, permission denied")
        log("add your user to the 'input' group and re-login")
        return 1
    log("opened device: " + device.name)

    try:
        constant_id = device.upload_effect(build_constant_effect(-1, 0))
    except OSError as e:
        log("error: failed to upload constant force effect: " + str(e))
        device.close()
        return 1
    device.write(ecodes.EV_FF, constant_id, 1)
    log("constant force effect uploaded id " + str(constant_id))

    try:
        damper_id = device.upload_effect(build_damper_effect(-1, 0))
    except OSError as e:
        log("error: failed to upload damper effect: " + str(e))
        try:
            device.erase_effect(constant_id)
        except OSError:
            pass
        device.close()
        return 1
    device.write(ecodes.EV_FF, damper_id, 1)
    log("damper effect uploaded id " + str(damper_id))

    try:
        spring_id = device.upload_effect(build_spring_effect(-1, 0, 0))
    except OSError as e:
        log("error: failed to upload spring effect: " + str(e))
        for eid in (constant_id, damper_id):
            try:
                device.erase_effect(eid)
            except OSError:
                pass
        device.close()
        return 1
    device.write(ecodes.EV_FF, spring_id, 1)
    log("spring effect uploaded id " + str(spring_id))

    try:
        periodic_id = device.upload_effect(build_periodic_effect(-1, 0))
    except OSError as e:
        log("error: failed to upload periodic effect: " + str(e))
        for eid in (constant_id, damper_id, spring_id):
            try:
                device.erase_effect(eid)
            except OSError:
                pass
        device.close()
        return 1
    device.write(ecodes.EV_FF, periodic_id, 1)
    log("periodic effect uploaded id " + str(periodic_id))

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(SOCKET_TIMEOUT_SEC)
    try:
        sock.bind((UDP_HOST, UDP_PORT))
    except OSError as e:
        log("error: failed to bind udp socket: " + str(e))
        for eid in (constant_id, damper_id, spring_id, periodic_id):
            try:
                device.erase_effect(eid)
            except OSError:
                pass
        device.close()
        return 1
    log("listening on udp " + UDP_HOST + ":" + str(UDP_PORT))

    last_race_on: Optional[int] = None
    last_log_time = 0.0
    current_speed_kmh = 0.0
    current_slip_avg = 0.0
    current_rear_slip = 0.0
    current_grip_fade = 1.0
    current_sat = 0
    current_damper = 0
    current_spring = 0
    current_scrub_intensity = 0.0
    # Persistent EMA state for slip-angle smoothing (front, rear).
    slip_fl_smooth = 0.0
    slip_fr_smooth = 0.0
    rear_slip_smooth = 0.0
    smoothing_initialized = False

    try:
        while _running:
            try:
                data, _addr = sock.recvfrom(RECV_BUFFER_SIZE)
            except socket.timeout:
                # No packet this tick. Periodic log still fires below.
                now = time.monotonic()
                if now - last_log_time >= LOG_INTERVAL_SEC:
                    _log_status(
                        current_speed_kmh, current_slip_avg,
                        current_rear_slip, current_grip_fade,
                        current_sat, current_damper, current_spring,
                        current_scrub_intensity,
                        last_race_on,
                    )
                    last_log_time = now
                continue
            except OSError as e:
                log("socket error: " + str(e))
                break

            parsed = parse_packet(data)
            if parsed is None:
                continue
            is_race_on = parsed["is_race_on"]

            if is_race_on == 0:
                # Reset smoothing so the wheel does not carry old state
                # into the next session.
                slip_fl_smooth = 0.0
                slip_fr_smooth = 0.0
                rear_slip_smooth = 0.0
                smoothing_initialized = False
                speed_kmh = 0.0
                slip_avg_smooth = 0.0
                grip_fade = 1.0
                sat_level = 0
                damper_mag = 0
                spring_coeff = 0
                spring_sat = 0
                scrub_mag = 0
                scrub_intensity = 0.0
            else:
                slip_fl = parsed["slip_fl"]
                slip_fr = parsed["slip_fr"]
                slip_rl = parsed["slip_rl"]
                slip_rr = parsed["slip_rr"]
                rear_slip_raw = (slip_rl + slip_rr) / 2.0

                if not smoothing_initialized:
                    slip_fl_smooth = slip_fl
                    slip_fr_smooth = slip_fr
                    rear_slip_smooth = rear_slip_raw
                    smoothing_initialized = True
                else:
                    a = SLIP_SMOOTHING_ALPHA
                    slip_fl_smooth = a * slip_fl + (1.0 - a) * slip_fl_smooth
                    slip_fr_smooth = a * slip_fr + (1.0 - a) * slip_fr_smooth
                    ao = OVERSTEER_SMOOTHING_ALPHA
                    rear_slip_smooth = (
                        ao * rear_slip_raw + (1.0 - ao) * rear_slip_smooth
                    )

                load_fl = clamp(abs(parsed["cs_fl"]), 0.0, 1.0)
                load_fr = clamp(abs(parsed["cs_fr"]), 0.0, 1.0)
                # Grip-fade signal: any tire past the limit triggers
                # the spring/damper to back off so the dynamic SAT
                # and oversteer torques can be felt.
                max_cs = max(
                    abs(parsed["cs_fl"]), abs(parsed["cs_fr"]),
                    abs(parsed["cs_rl"]), abs(parsed["cs_rr"]),
                )
                grip_fade = compute_grip_fade(max_cs)

                speed_kmh = parsed["speed_ms"] * 3.6
                slip_avg_smooth = (slip_fl_smooth + slip_fr_smooth) / 2.0
                sat_level = compute_sat(
                    slip_fl_smooth, slip_fr_smooth,
                    load_fl, load_fr,
                    rear_slip_smooth,
                    speed_kmh,
                )
                damper_mag = compute_damper(speed_kmh, grip_fade)
                spring_coeff, spring_sat = compute_spring(speed_kmh, grip_fade)
                # Scrub vibration intentionally uses RAW per-tire slip,
                # not the oversteer-EMA values. The oversteer filter
                # (alpha=0.03) is calibrated to suppress direction
                # whipsaw on the constant force, not for a magnitude
                # signal. For a vibration "intensity" any jitter is
                # fine and faster response wins; understeer transients
                # otherwise get smoothed away before the threshold.
                front_slip_raw_avg = (parsed["slip_fl"] + parsed["slip_fr"]) / 2.0
                scrub_mag, scrub_intensity = compute_scrub(
                    front_slip_raw_avg, rear_slip_raw, speed_kmh,
                )

            try:
                device.upload_effect(build_constant_effect(constant_id, sat_level))
            except OSError as e:
                log("warning: constant force update failed: " + str(e))
            try:
                device.upload_effect(build_damper_effect(damper_id, damper_mag))
            except OSError as e:
                log("warning: damper update failed: " + str(e))
            try:
                device.upload_effect(
                    build_spring_effect(spring_id, spring_coeff, spring_sat)
                )
            except OSError as e:
                log("warning: spring update failed: " + str(e))
            try:
                device.upload_effect(
                    build_periodic_effect(periodic_id, scrub_mag)
                )
            except OSError as e:
                log("warning: periodic update failed: " + str(e))

            current_speed_kmh = speed_kmh
            current_slip_avg = slip_avg_smooth
            current_rear_slip = rear_slip_smooth
            current_grip_fade = grip_fade
            current_sat = sat_level
            current_damper = damper_mag
            current_spring = spring_coeff
            current_scrub_intensity = scrub_intensity

            if last_race_on is None or (is_race_on != 0) != (last_race_on != 0):
                if is_race_on != 0:
                    log("race on")
                else:
                    log("race off, forces zeroed")
                last_race_on = is_race_on

            now = time.monotonic()
            if now - last_log_time >= LOG_INTERVAL_SEC:
                _log_status(
                    current_speed_kmh, current_slip_avg,
                    current_rear_slip, current_grip_fade,
                    current_sat, current_damper, current_spring,
                    current_scrub_intensity,
                    last_race_on,
                )
                last_log_time = now
    finally:
        log("shutting down")
        for eid, name in (
            (constant_id, "constant"),
            (damper_id, "damper"),
            (spring_id, "spring"),
            (periodic_id, "periodic"),
        ):
            try:
                device.write(ecodes.EV_FF, eid, 0)
            except OSError as e:
                log("warning: stop " + name + " failed: " + str(e))
            try:
                device.erase_effect(eid)
            except OSError as e:
                log("warning: erase " + name + " failed: " + str(e))
        try:
            device.close()
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass
        log("bye")

    return 0


def _log_status(
    speed_kmh: float,
    front_slip_avg: float,
    rear_slip_avg: float,
    grip_fade: float,
    sat_level: int,
    damper_mag: int,
    spring_coeff: int,
    scrub_intensity: float,
    last_race_on: Optional[int],
) -> None:
    sat_pct = round(abs(sat_level) * 100 / CONSTANT_FORCE_MAX)
    damper_pct = round(damper_mag * 100 / MAX_DAMPER) if MAX_DAMPER else 0
    spring_pct = (
        round(spring_coeff * 100 / SPRING_MAX_COEFFICIENT)
        if SPRING_MAX_COEFFICIENT else 0
    )
    scrub_pct = round(scrub_intensity * 100)
    raceon = "yes" if (last_race_on is not None and last_race_on != 0) else "no"
    # Forza's TireSlipAngle is normalized so 1.0 = grip limit. grip
    # is the grip-fade multiplier on spring/damper (1.0 = full grip,
    # 0.0 = far past limit). scrub is the FF_PERIODIC sine intensity.
    log(
        "speed=" + str(round(speed_kmh, 1)) + " kmh"
        + ", fslip=" + str(round(front_slip_avg, 2))
        + ", rslip=" + str(round(rear_slip_avg, 2))
        + ", grip=" + str(round(grip_fade, 2))
        + ", sat=" + str(sat_pct) + "%"
        + ", damper=" + str(damper_pct) + "%"
        + ", spring=" + str(spring_pct) + "%"
        + ", scrub=" + str(scrub_pct) + "%"
        + ", raceon=" + raceon
    )


if __name__ == "__main__":
    sys.exit(main())
