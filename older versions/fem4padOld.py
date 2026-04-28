# Micropython program for Raspberry Pi Pico to measure very lower
# capacitances (tens of femtofarad) between GPIO9 and ground or
# between GPIO9 and GPIO20 by measuring how many nanoseconds it
# takes for the internal pull-down to pull the GPIO pin to zero.
#
# For capacitance to ground, this can detect if a person comes 
# into proximity of an electrode, provide the electrode is the size
# of a soda can or larger.
#
# Matthias Wandel April 2026

import rp2
from machine import Pin
import time
import math


# ---- One Euro Filter -------------------------------------------------
# Adaptive low-pass filter from Casiez et al. (2012).  Heavy smoothing
# when the signal is stationary (kills jitter), light smoothing when it
# is moving fast (stays responsive / low lag).  Tunables:
#   min_cutoff -- low cutoff (Hz) at zero speed.  Lower = smoother at
#                 rest, but more lag when starting to move.
#   beta       -- how aggressively the cutoff opens with speed.  Higher
#                 = snappier response while moving.
#   d_cutoff   -- cutoff (Hz) for the speed estimate itself.
class OneEuro:
    def __init__(self, min_cutoff=1.0, beta=0.5, d_cutoff=1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = 0

    def reset(self):
        self.x_prev = None
        self.dx_prev = 0.0

    @staticmethod
    def _alpha(cutoff, te):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / te)

    def __call__(self, x, t_us):
        if self.x_prev is None:
            self.x_prev = x
            self.t_prev = t_us
            return x
        te = (t_us - self.t_prev) / 1_000_000.0
        if te <= 0:
            te = 1e-3
        dx = (x - self.x_prev) / te
        a_d = self._alpha(self.d_cutoff, te)
        edx = a_d * dx + (1 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(edx)
        a = self._alpha(cutoff, te)
        x_smooth = a * x + (1 - a) * self.x_prev
        self.x_prev = x_smooth
        self.dx_prev = edx
        self.t_prev = t_us
        return x_smooth

# PIO state machine program to do all the precise timing.  The PIO staate
# machine will actually do a group of 8 readings and pack the restuls
# into 4 words to take the load off of micropython.
# this bit written by Google Gemini AI -- with a lot of iterations and guidance.
@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW, out_init=rp2.PIO.OUT_LOW)
def pio_octo_pack_loop():
    wrap_target()

    # 1. SETUP (2 instructions)
    set(pindirs, 1)         # set our sense line as output to drive it high.
    pull(block)             # get new order from python
    set(x, 7)               # Loop 8 times (7 down to 0)

    label("main_loop")      # Loop over order word

    # CONFIG (3 bits: Start, Kick, Jitter)
    set(pindirs, 1)         # set our sense line as output to drive it high.
    out(pins, 1)            # Bit 0: Start State
    set(pins, 1) [31]       # Charge
    set(pindirs, 0) [31]    # Discharge Start and delay before kick
    out(pins, 1)            # Bit 1: Kick
    out(y, 1)               # Bit 2: Jitter Flag
    jmp(not_y, "skip_jit")  # Because we can only count every other clock,
    nop()                   # We have the option of adding 1 clock of "jitter" to get
    label("skip_jit")       # more precision in the average in absence of noise.

    # Timeout value (max 32 bit -- too long -- gets stuck for a long time if
    # the GPIO pin is held high.
    mov(y, invert(null))

    label("timer")
    jmp(pin, "still_h")
    jmp("done_m")
    label("still_h")
    jmp(y_dec, "timer")     # Decrement loop checking the GPIO line.
    label("done_m")

    # PACK & CONDITIONAL PUSH
    in_(y, 15)              # Shift 15-bit count into ISR
    out(y, 1)               # Bit 3: THE PUSH FLAG
    jmp(y_dec, "no_push")
    push()                  # Push flag is only set every other iteration
    label("no_push")        # which combines two 15 bit words into 30 bits.
                            # Why not 32 bits?  Cause that triggers micropython
                            # to use "bigints" which are slow!

    jmp(x_dec, "main_loop")
    wrap()

# Sense pins -- one PIO state machine per pin, all in single-ended mode.
# RP2040 has 8 PIO state machines total (2 PIO blocks x 4 SMs) so we can
# read up to 8 pins simultaneously. Edit this list to suit your wiring.
# SENSE_PINS = [10, 5, 15, 0]


# SENSE_PINS = [21, 18, 6, 9]
SENSE_PINS = [20, 19, 7, 8]


# Reset every PIO state machine and clear loaded programs so re-running
# this script doesn't require a soft reboot to recover from a previously
# active SM still holding pins / FIFOs.
for pio_id in range(2):
    pio = rp2.PIO(pio_id)
    for sm_id in range(4):
        try:
            rp2.StateMachine(pio_id*4 + sm_id).active(0)
        except Exception:
            pass
    pio.remove_program()

state_machines = []
sense_pins = []
for sm_id, pin_num in enumerate(SENSE_PINS):
    p = Pin(pin_num, Pin.OUT, Pin.PULL_DOWN)
    sense_pins.append(p)
    # In single-ended mode set_base, out_base and jmp_pin can all be the
    # same sense pin -- there is no separate "kick" line to drive.
    sm = rp2.StateMachine(sm_id, pio_octo_pack_loop, freq=125_000_000,
                          set_base=p,
                          out_base=p,
                          jmp_pin=p,
                          out_shiftdir=rp2.PIO.SHIFT_RIGHT) # Essential!
    sm.active(1)
    state_machines.append(sm)


@micropython.native
# Using @micropython.native gets aquisition speed to around 250 kilosamples
# per second.  Using @micropython.viper would be even faster and probably
# make grouping the readings in the PIO unnecessary, but I didn't know about
# @micropython.viper when I implemented this.
def get_many_bursts(sm, kick_mode, num_reps):
    # Setup the base bits
    start = 1 if kick_mode < 0 else 0
    kick  = 1 if kick_mode > 0 else 0

    # Pack the 32-bit command word
    # Each unit is: [PushFlag][Jit][Kick][Start]
    cmd = 0
    for i in range(4):
        push_flag = 0 if (i % 2 == 1) else 1
        jit = 1 if (i & 2) else 0
        unit = (push_flag << 3) | (jit << 2) | (kick << 1) | start
        # Shift in the next 4-bit unit
        cmd |= (unit << (i * 4))

    cmd |= cmd << 16 # Duplicate first half to second half

    rsum1 = rsum2 = 0
    loop_reps = int(num_reps/8)
    for reps in range (0,loop_reps):
        sm.put(cmd) # Ask for 8 readings.

        res = sm.get() # Get the 4 packed result words and add them up.
        res_sum = ((32767+(32767<<15)) - res )
        res = sm.get()
        res_sum = res_sum + ((32767+(32767<<15)) - res )
        res = sm.get()
        res_sum = res_sum + ((32767+(32767<<15)) - res )
        res = sm.get()
        res_sum = res_sum + ((32767+(32767<<15)) - res )

        rsum1 += res_sum & 32767
        rsum2 += (res_sum>>15) & 32767

    sumall = rsum1+rsum2

    #print(f"sum all:{sumall}")
    return sumall/loop_reps*16


def graph_capacitance():
    # Single-ended only. One bargraph row per sense pin; the screen is
    # cleared and redrawn each frame so the bars stay in fixed positions
    # instead of scrolling.

    max_hashes = 120     # width of ascii graph
    hash_per_ns = 0.1    # Graph scale (can also be less than 1)
    grid_repeat_ns = 12   # nanoseconds between major grid lines.

    scale_width_ns = max_hashes / hash_per_ns

    # Build a long template of '#' bar characters and a matching grid of
    # dots/colons so we can window into them with the right phase as the
    # baseline drifts.
    fill = ("."+" "*(int(hash_per_ns)-1))*grid_repeat_ns
    fill = fill[1:]

    HashSrc = ""
    GridSrc = ""
    while len(HashSrc) <= max_hashes+int(hash_per_ns)*grid_repeat_ns*2:
        HashSrc = HashSrc + "$"+(int(hash_per_ns)*grid_repeat_ns-1)*"#"
        GridSrc = GridSrc + ":"+fill

    # Each pin tracks its own baseline because stray capacitance differs
    # quite a bit from one trace/electrode to the next.
    baselines = [100.0] * len(state_machines)

    num_get = 493 # roughly three 1/60ths of a second periods                 #! tune this 

    # 2D position readout configuration. The 4 sensors are assumed to be
    # arranged in a 2x2 grid in this index order:
    #   SENSE_PINS[0] = top-left      SENSE_PINS[1] = top-right
    #   SENSE_PINS[2] = bottom-left   SENSE_PINS[3] = bottom-right
    # Reorder SENSE_PINS at the top of the file to match your physical
    # layout.
    pos_w = 100                    # width of the top-down (X-Y) box (chars)
    pos_h = 40                    # height of the top-down (X-Y) box (lines)
    pos_d = 20                    # height of the side-view (X-Z) box (lines)
    pos_min_signal = 5.0        # signal needed to ENTER tracking mode        #! tune this 
    pos_keep_signal =  4.0       # signal needed to STAY in tracking mode     #! tune this 

    # Z-axis ("how close is the hand") calibration. We don't know the max
    # signal in advance because it depends on hand size, electrode area
    # and ground coupling, so we adaptively learn it from the running peak
    # and slowly let it shrink so a one-time spike doesn't ruin the scale
    # forever.  z_frac = 0 means hand right at the sensor plane, 1 means
    # at the tracking threshold (about to lose lock).
    z_max_signal = pos_min_signal * 1.5   # initial guess; auto-grows
    z_max_decay = 0.99995                  # per-frame decay toward current

    # ---- sensor fusion / smoothing state --------------------------------
    # Per-sensor weight EMA -- knocks the worst high-frequency noise off
    # the raw signal before it goes into the centroid.  Small alpha = more
    # smoothing.  This is fixed (not adaptive) because it only needs to
    # take the edge off; the adaptive filter on the centroid does the
    # heavy lifting.
    weight_ema = [0.0] * len(state_machines)
    weight_alpha = 0.32                                                    #! tune this 

    # Smoothed magnitude (used for hysteresis on the tracking gate so a
    # single noisy frame can't toggle TRACKING / idle).
    mag_smooth = 0.0
    mag_alpha = 0.32                                                       #! tune this 

    # One Euro filter on each axis.  Tweak these to taste:
    #   min_cutoff smaller -> smoother when still
    #   beta       larger  -> snappier when moving
    pos_filter_x = OneEuro(min_cutoff=0.50, beta=3.8, d_cutoff=1.0)        #! tune this 
    pos_filter_y = OneEuro(min_cutoff=0.50, beta=3.8, d_cutoff=1.0)        #! tune this 
    pos_filter_z = OneEuro(min_cutoff=0.50, beta=3.8, d_cutoff=1.0)        #! tune this 
    tracking = False

    # Capture a reference (no-hand) baseline so we can tell how much each
    # sensor's reading is being lifted by the hand's proximity. Keep your
    # hand away from the sensors during this brief sample.
    print("\033[2JSampling no-hand reference baseline -- keep hand away ...")
    ref_baseline = []
    for sm in state_machines:
        s = 0.0
        for _ in range(4):
            s += get_many_bursts(sm, 0, num_get)
        ref_baseline.append(s / 4)
    print("Reference baseline:", [f"{b:.2f}" for b in ref_baseline])
    time.sleep(1)

    # Clear the screen once at startup so we have a blank canvas to draw
    # on top of with the cursor-home escape each frame.
    print("\033[2J", end="")

    while True:
        # Park the cursor at the top-left so each frame overwrites the
        # previous one in place.
        out_lines = ["\033[H"]

        readings = [0.0] * len(state_machines)

        for idx, sm in enumerate(state_machines):
            average_ns = get_many_bursts(sm, 0, num_get)
            readings[idx] = average_ns
            baseline_ns = baselines[idx]

            # Adjust the scale, as it can move quite a LOT but we want
            # to be able to see small changes.
            scale_adj = average_ns - baseline_ns
            if scale_adj < 0:
                if scale_adj > (-scale_width_ns*.4):
                    baseline_ns -= 1/hash_per_ns # scroll for small offset
                else:
                    baseline_ns += scale_adj # jump for large offset

            scale_adj = average_ns - (baseline_ns + max_hashes/hash_per_ns)
            if scale_adj > 0:
                if scale_adj < (scale_width_ns*.4):
                    baseline_ns += 1/hash_per_ns
                else:
                    baseline_ns += scale_adj

            baselines[idx] = baseline_ns

            # Figure out how many #'s in a bargraph line.
            numhashes = int((average_ns-baseline_ns)*hash_per_ns*2)
            if numhashes < 0: numhashes = 0
            if numhashes > max_hashes*2: numhashes = max_hashes*2
            odd = numhashes & 1 # append a '!' for odd values (half a '#')
            numhashes >>= 1

            GridOffset = int((baseline_ns % grid_repeat_ns)*hash_per_ns)

            HashStr = HashSrc[GridOffset:GridOffset+numhashes] + ("!" if odd else "")
            GridStr = GridSrc[GridOffset+len(HashStr):GridOffset+max_hashes]

            # \033[K clears any leftover characters from a previously
            # longer line (e.g. when the bar shrinks).
            out_lines.append(
                f"GP{SENSE_PINS[idx]:>2} {average_ns:6.2f}ns "
                f"[base {baseline_ns:6.1f}] {HashStr}{GridStr}\033[K"
            )

        # ---- 2D position readout ---------------------------------------
        # Weight each corner by how much the hand has lifted that sensor's
        # reading above its no-hand reference. Negative differences (drift
        # below baseline) are clamped to zero.  The raw weights are first
        # passed through a per-sensor EMA to take the edge off shot noise.
        if len(readings) >= 4:
            for i in range(4):
                raw_w = readings[i] - ref_baseline[i]
                if raw_w < 0:
                    raw_w = 0.0
                weight_ema[i] = (weight_alpha * raw_w
                                 + (1.0 - weight_alpha) * weight_ema[i])

            w0, w1, w2, w3 = weight_ema
            total = w0 + w1 + w2 + w3
            mag_smooth = mag_alpha * total + (1.0 - mag_alpha) * mag_smooth

            # Hysteresis: it takes pos_min_signal to grab tracking, but
            # only pos_keep_signal to keep it -- so the marker doesn't
            # blink in and out near the threshold.
            if not tracking and mag_smooth > pos_min_signal:
                tracking = True
                pos_filter_x.reset()
                pos_filter_y.reset()
                pos_filter_z.reset()
            elif tracking and mag_smooth < pos_keep_signal:
                tracking = False

            if total > 0.0:
                x_raw = (w1 + w3) / total   # 0=left, 1=right
                y_raw = (w2 + w3) / total   # 0=top,  1=bottom
            else:
                x_raw = 0.5
                y_raw = 0.5

            # Z (depth) -- adaptive auto-calibration.  Grow z_max_signal
            # immediately if we see a stronger signal than ever, otherwise
            # let it slowly decay toward the current value so transient
            # spikes don't permanently squash the scale.
            if mag_smooth > z_max_signal:
                z_max_signal = mag_smooth
            else:
                z_max_signal = (z_max_decay * z_max_signal
                                + (1.0 - z_max_decay) * max(mag_smooth,
                                                            pos_min_signal))

            z_span = z_max_signal - pos_keep_signal
            if z_span < 1.0:
                z_span = 1.0
            # 0.0 = closest (signal at the running max),
            # 1.0 = farthest still-tracking (signal at keep threshold).
            z_raw = 1.0 - (mag_smooth - pos_keep_signal) / z_span

            now_us = time.ticks_us()
            x_frac = pos_filter_x(x_raw, now_us)
            y_frac = pos_filter_y(y_raw, now_us)
            z_frac = pos_filter_z(z_raw, now_us)

            # Clamp post-filter (filter overshoot can poke past 0..1).
            if x_frac < 0.0: x_frac = 0.0
            if x_frac > 1.0: x_frac = 1.0
            if y_frac < 0.0: y_frac = 0.0
            if y_frac > 1.0: y_frac = 1.0
            if z_frac < 0.0: z_frac = 0.0
            if z_frac > 1.0: z_frac = 1.0

            mx = int(x_frac * (pos_w - 1) + 0.5)
            my = int(y_frac * (pos_h - 1) + 0.5)
            mz = int(z_frac * (pos_d - 1) + 0.5)   # 0 = top of side view

            # Pick a marker glyph for the top-down view that grows /
            # brightens as the hand approaches the plane.  Gives a
            # "pseudo-3D" feel to the X-Y panel even on its own.
            depth_glyphs = ".oO@#"
            depth_idx = int((1.0 - z_frac) * (len(depth_glyphs) - 1) + 0.5)
            marker = depth_glyphs[depth_idx]

            out_lines.append("\033[K")
            out_lines.append(
                f"3D position  signal={mag_smooth:6.2f}ns  zmax={z_max_signal:6.1f}  "
                f"x={x_frac:4.2f} y={y_frac:4.2f} z={z_frac:4.2f}  "
                f"{'TRACKING' if tracking else ' (idle) '}\033[K"
            )

            # ---- Top-down view (X-Y) -----------------------------------
            out_lines.append("  top-down (X horizontal, Y vertical)\033[K")
            out_lines.append("  +" + "-"*pos_w + "+\033[K")
            for row in range(pos_h):
                line = [" "] * pos_w
                if tracking and row == my:
                    line[mx] = marker
                if row == pos_h // 2 and line[pos_w // 2] == " ":
                    line[pos_w // 2] = "+"
                out_lines.append("  |" + "".join(line) + "|\033[K")
            out_lines.append("  +" + "-"*pos_w + "+\033[K")

            # ---- Side view (X-Z) ---------------------------------------
            # Top edge = tracking-loss distance (z=1, hand far away).
            # Bottom edge = sensor plane (z=0, hand right on the sensors).
            # The bottom edge is drawn with '===' to flag the sensor plane,
            # so the picture matches physical reality: hand floats above
            # the sensors, which sit at the bottom of the view.
            mz_view = (pos_d - 1) - mz
            out_lines.append("  side view (X horizontal, Z = distance from sensor plane)\033[K")
            out_lines.append("  +" + "-"*pos_w + "+  <- far (tracking-loss range)\033[K")
            for row in range(pos_d):
                line = [" "] * pos_w
                if tracking and row == mz_view:
                    line[mx] = marker
                if row == pos_d // 2 and line[pos_w // 2] == " ":
                    line[pos_w // 2] = "."
                out_lines.append("  |" + "".join(line) + "|\033[K")
            out_lines.append("  +" + "="*pos_w + "+  <- sensor plane (close)\033[K")

        print("\n".join(out_lines))

graph_capacitance()
