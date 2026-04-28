
```
  ╭─────╮ ╭─────╮ ╭──╮ ╭──╮ ╭─────╮ ╭─────╮ ╭──╮ ╭─╮ ╭─╮  ╭─╮ ╭─╮
  │  ╭──╯ │  ╭──╯ │  ╰─╯  │ ╰─╮ ╭─╯ │ ╭─╮ │ │  │ │ │ │ │  │ │ │ │
  │  ╰╮   │  ╰─╮  │ ╭╮ ╭╮ │   │ │   │ │ │ │ │  ╰╮│ │ ╰╮╰╮╭╯╭╯ │ │
  │ ╭─╯   │  ╭─╯  │ │╰─╯│ │   │ │   │ │ │ │ │ ╭╮╰╯ │  ╰╮╰╯╭╯  │ │        
  │ │     │  ╰──╮ │ │   │ │   │ │   │ ╰─╯ │ │ │╰╮  │   │  │   │ ╰──╮
  ╰─╯     ╰─────╯ ╰─╯   ╰─╯   ╰─╯   ╰─────╯ ╰─╯ ╰──╯   ╰──╯   ╰────╯
           3D gesture sensing with PIO and nothing else
```
##### (This ASCII header was drawn by a human, basically everything else here is LLM stuff with days of tweaking to get it be relatively responsive and accurate)

I saw [Matthias Wandel's video](https://github.com/Matthias-Wandel/Pico-femtofarad) about measuring femtofarad-level capacitance changes with just a Pi Pico's GPIO pins and got completely [nerd sniped](https://xkcd.com/356/). Instead of doing the things I was supposed to be doing, I spent a week drawing pads on copper clad with a Sharpie and dunking it in ferric chloride trying to turn it into a 3D gesture tracker. It sort of works? No external components, no analog anything -- just 8 GPIO pins connected to 8 etched pads, the RP2040's internal pull-downs, and a whole lot of averaging.

The filtering and position math are held together with vibes and EMA. If you actually know DSP, the code will probably make you wince, and I'd love a PR.

## Demo

[![Femtonyl demo video](https://img.youtube.com/vi/TEftWLTrPcM/maxresdefault.jpg)](https://www.youtube.com/watch?v=TEftWLTrPcM)

## How it works

This uses **single-ended sensing** -- each pad measures capacitance between itself and ground. Your body is a big bag of conductive water connected to earth ground (capacitively, through your feet or whatever you're sitting on), so when your hand gets near a pad, you're effectively adding a few tens of femtofarads between that pad and ground. That's what we're measuring.

Each GPIO pin is briefly driven high, then switched to an input with the internal pull-down enabled. A PIO state machine counts clock cycles until the voltage drops below the logic threshold. More capacitance on the pin = longer discharge = your hand is nearby.

All 8 PIO state machines run simultaneously (~250k samples/sec per channel). The readings get smoothed, the common-mode background gets subtracted out, the centroid gets computed, and a [One Euro filter](https://gery.casiez.net/1euro/) tries to make the result not look like a seismograph. The terminal draws bargraphs, a top-down X-Y view, and a side X-Z view so you can see where it thinks your hand is.

### Single-ended vs. cross-capacitance

Matthias's original code also supports a **cross-capacitance** (differential) mode, where you use *two* GPIO lines -- one sense pin and one "kick" pin. While the sense pin is discharging, the kick pin toggles high or low. Any capacitance *between* the two pins changes the discharge time depending on whether the kick is high or low, so you can isolate the mutual capacitance between two electrodes. That mode needs two electrodes facing each other (like plates on either side of a slot) and is great for detecting objects passing between them, but it's less sensitive to hand proximity.

Femtonyl only uses single-ended mode (`kick_mode=0` in the code). Every pad just measures its own capacitance to ground. No ground plane needed, no second electrode, no differential pair. You could literally just solder 8 random wires to GPIO pins and wave your hand over them and it would work (badly, but it would work).

## Hardware setup

### What you need

- **Raspberry Pi Pico** (RP2040) or **Pico 2** (RP2350) running MicroPython
- **8 copper pads** -- I drew mine with a Sharpie on copper clad and etched with ferric chloride. Copper tape, aluminum foil, whatever conducts. You could just use 8 bare wires if you wanted to -- it'll be noisy but it works. Bigger pads = more range but less spatial precision
- **8 wires** connecting pads to GPIO pins

### Pad layout

2 rows, 4 columns. Wire them to GPIO pins in this order:

```
  Top row:    SENSE_PINS[0]  [1]  [2]  [3]     (left to right)
  Bottom row: SENSE_PINS[4]  [5]  [6]  [7]     (left to right)
```

The defaults in `femtonyl.py`:

```
  Top row:    GP21  GP20  GP19  GP18
  Bottom row: GP6   GP7   GP8   GP9
```

Change the `SENSE_PINS` array at the top of the script to match however you wired yours.

### Wiring

1. Connect each pad (or wire, or piece of foil, or whatever) to its GPIO pin
2. That's it. No ground plane, no pull-ups, no series resistors, no external components. Single-ended sensing doesn't need a second electrode

## Getting MicroPython on your Pico

### Step 1: Enter bootloader mode

Hold **BOOTSEL** while plugging in USB. It shows up as a USB drive called **RPI-RP2**.

### Step 2: Download the firmware

| Board | Chip | Firmware |
|---|---|---|
| Pico / Pico W | RP2040 | [micropython.org/download/RPI_PICO](https://micropython.org/download/RPI_PICO/) |
| Pico 2 / Pico 2 W | RP2350 | [micropython.org/download/RPI_PICO2](https://micropython.org/download/RPI_PICO2/) |

### Step 3: Flash it

Drag the `.uf2` onto the **RPI-RP2** drive. It reboots, the USB drive disappears, a serial port appears. Done.

### Step 4: Sanity check

Open a serial terminal at 115200 baud. You should get `>>>`. Type `import machine; print(machine.freq())` and make sure something reasonable comes back.

## Running the script

# JumperIDE

[JumperIDE](https://ide.jumperless.org/) is a browser-based MicroPython IDE that talks to your Pico over WebSerial. No install, no drivers (on Chrome/Edge).

1. Go to **[ide.jumperless.org](https://ide.jumperless.org/)**
2. Click **Connect** and pick your Pico's serial port
3. Click the **logo icon** at the very bottom of the left sidebar to open the **JumperNet Registry**
4. Find **Femtonyl** and load it
5. Hit **Run**

More details in the [Jumperless MicroPython docs](https://docs.jumperless.org/08-micropython/#now-you-can-live-code-with-jumperide).

## Calibration

On startup it takes a few seconds of no-hand baseline readings -- **keep your hands away from the pads** while it does this. It needs to know what "empty" looks like.

If you set `USE_FIXED_PER_SENSOR_GAIN = True`, there's a second step where you put your hand flat on the pads so it can measure the max signal and compensate for per-pad sensitivity differences. Optional -- the defaults are fine without it.

Thermal drift gets compensated automatically when the system is idle, so it doesn't go haywire after sitting for a while.

## Tuning

These are the main things to fiddle with, all near the top of `graph_capacitance()`:

| Parameter | What it does |
|---|---|
| `pos_min_signal` | How much signal to enter tracking mode. Lower = more range, more false triggers |
| `pos_keep_signal` | How much signal to *stay* in tracking mode. Lower than `pos_min_signal` for hysteresis |
| `weight_alpha` | Per-sensor smoothing. Higher = more responsive, noisier |
| `mag_noise_floor` | Per-pad noise floor. Keeps idle noise across 8 pads from summing into a ghost signal |
| `pos_cutoff_close` / `pos_cutoff_far` | One Euro filter smoothing at close vs. far range |
| `pos_beta_close` / `pos_beta_far` | One Euro filter speed response at close vs. far range |
| `centroid_contrast_max` | Common-mode suppression at far range. Higher = better position accuracy far away, but more aggressive |
| `num_get` | Samples averaged per frame. More = cleaner, slower |

I arrived at the current values by trial and error. They work okay on my setup but they'll almost certainly need adjusting for yours -- different pad geometry, different ground coupling, different ambient noise. **Please mess with them.** If you find better values, or a better filtering approach entirely, open a PR. The One Euro filter is doing most of the heavy lifting and I'm sure there are better options -- I just grabbed it because it was easy to implement and had "adaptive" in the description.

## Contributing

This whole thing is an afternoon hack that got out of hand. There's plenty of room to improve it:

- **Better filtering** -- Kalman, particle filters, something that actually models the physics instead of just throwing EMAs at it? I'm all ears
- **More pads** -- the RP2040 has exactly 8 PIO state machines so 8 is the max per Pico, but you could do interesting things with different grid layouts, or use two Picos
- **Actual applications** -- I made a thing that tracks a hand in 3D and then... draws ASCII art in a terminal. If you do something cool with it, let me know
- **Tuning presets** -- if you dial in good parameters for a specific pad geometry, PR them as a comment or config block so the next person doesn't have to start from scratch

PRs, issues, whatever -- I'm happy to merge improvements. The bar is low.

## How it actually works (the long version)

If you want to understand what every part of the code is doing and why, this section walks through the whole thing from the underlying physics up through the final filtered output.

### The physics: why does waving your hand near a wire change anything?

A capacitor is just two conductors near each other with a gap between them. The closer they are and the bigger their surface area, the more charge they can hold -- that's capacitance. A copper pad on a PCB has a tiny capacitance to ground already, just from the trace, the chip's internals, and the general environment -- maybe 5 picofarads (5,000 femtofarads).

Your body is a big sack of salty conductive water. You're capacitively coupled to earth ground through your feet, your chair, the floor, whatever. When you move your hand near a copper pad, your hand becomes one plate of a capacitor and the pad becomes the other, with air as the insulator between them. You've just added a few tens of femtofarads to the pad's total capacitance. That's maybe a 0.5% change -- incredibly tiny, but measurable if you're clever about it.

Here's the trick: the RP2040's GPIO pins have built-in pull-down resistors (~50-80 kΩ). If you charge the pad up to 3.3V by driving the pin high, then let go by switching the pin to an input, the voltage will decay through that pull-down resistor back toward 0V. How fast it decays depends on the capacitance -- it's a simple RC circuit. More capacitance = slower decay = takes more time to drop below the chip's digital logic threshold (~1.1V).

```
  3.3V ─┐
        │╲  ← hand nearby: decays slower (more capacitance)
        │  ╲
        │   ╲╲
        │     ╲╲╲
  1.1V ─│───────╳─────╳── ← digital threshold (PIO reads 0 here)
        │        ╲      ╲
   0V ──┴─────────╲──────╲──→ time
              t₁        t₂

         t₁ = no hand      t₂ = hand nearby
         (~350 ns)          (~355 ns)
```

The math works out to roughly t = 1.1 × R × C. With R ≈ 65 kΩ and C ≈ 5 pF, the no-hand discharge time is about 350 ns. Your hand adds maybe 5 ns. That's the entire signal we're working with -- a few nanoseconds of extra delay, buried in noise. The way we dig it out is by repeating the measurement hundreds of thousands of times and averaging.

### The PIO state machine: how do you time nanoseconds from MicroPython?

You don't. MicroPython is way too slow -- just calling a function takes microseconds. Instead, the RP2040 has a hardware feature called PIO (Programmable I/O): two blocks of 4 tiny state machines each, 8 total. Each one runs its own little program at the full 125 MHz system clock (one instruction every 8 nanoseconds), completely independently of the CPU. This is what makes the whole project possible.

The PIO program (`pio_octo_pack_loop`) runs in a loop doing the charge-discharge-time cycle over and over. MicroPython just sends it a command word saying "do 8 readings" and then waits to read back the packed results. Here's what each measurement cycle looks like inside the PIO:

**1. Charge** -- The pin is set as an output and driven to 3.3V for 32 clock cycles (256 ns). This charges the pad capacitance fully.

**2. Release and start timing** -- The pin is flipped from output to input. The pull-down resistor (which was enabled at init time and stays on) starts draining the charge. The PIO waits 32 more clocks for things to settle, then starts counting.

**3. Dither** -- Here's a subtlety. The timing loop is 2 instructions long (check pin, decrement counter), so each tick of the counter represents 16 ns. That's our quantization limit -- we can't tell the difference between a 350 ns discharge and a 358 ns discharge because they both round to the same count. To get around this, half the readings in each burst have one extra NOP instruction inserted before the count starts, offsetting them by 8 ns. When you average a dithered and un-dithered reading together, you effectively get 8 ns resolution. Over thousands of readings, this fills in the quantization steps and gets you sub-step precision from the average.

**4. Count** -- The Y register starts at its max value (all 1s) and decrements every 2 clock cycles. Each iteration checks: is the pin still high? If yes, keep decrementing. If no, stop. When it stops, Y tells you how many ticks were left -- subtract from the starting value and you know how long the discharge took.

**5. Pack and send** -- To avoid bottlenecking on the slow MicroPython ↔ PIO handoff, results are packed tight. Each count is truncated to 15 bits and two counts are crammed into one 30-bit word before being pushed to the output FIFO. So 8 readings become 4 FIFO words. Why 15 bits instead of 16? Because if the packed value exceeds 30 bits, MicroPython promotes it to a "big integer" object (heap-allocated, slow). Keeping it under 30 bits means it stays as a fast native int. This single detail matters a lot for throughput.

The command word MicroPython sends to kick off a burst is 32 bits encoding 8 × 4-bit chunks. Each chunk has: a start-state bit and a kick bit (both used in cross-capacitance mode, both 0 in Femtonyl), a jitter bit (alternates 0/1 for the dithering trick), and a push bit (set every other reading to trigger the 2-into-1 packing). The PIO shifts these out one at a time as it loops through the 8 readings.

### `get_many_bursts`: turning packed PIO data into a usable number

The `get_many_bursts(sm, kick_mode, num_reps)` function is where MicroPython talks to one state machine. It sends `num_reps / 8` command words (each producing 8 readings) and reads back the packed results.

For each burst, it reads 4 packed words from the FIFO. Each word has two 15-bit "ticks remaining" counts crammed together. The function flips "ticks remaining" into "ticks elapsed" by subtracting from `(32767 + (32767 << 15))` -- this inverts both 15-bit fields in a single subtraction. All 4 words from a burst are summed, then the sum is split back into its two 15-bit halves and accumulated into separate running totals (`rsum1` and `rsum2`). This two-accumulator approach keeps all the intermediate values small enough to stay in MicroPython's fast native integer range.

The final value returned is `(rsum1 + rsum2) / loop_reps * 16`, giving an average discharge time in nanoseconds-ish units (each counter tick represents 16 ns because the 2-instruction timing loop runs at 125 MHz).

The whole function is decorated with `@micropython.native`, which tells MicroPython to compile it to native ARM machine code instead of interpreted bytecode. This is the difference between ~50k and ~250k samples per second.

### Startup calibration

Before the main loop, the script captures a **no-hand reference baseline** -- 4 averaged readings per pad with nothing near the array. This `ref_baseline[i]` value for each pad represents its stray capacitance in the absence of any hand, and all subsequent position math works on the *difference* between the live reading and this baseline.

If `USE_FIXED_PER_SENSOR_GAIN` is enabled, a second calibration step asks you to place your hand flat on the pads. During this window it captures the peak smoothed signal per pad and derives per-sensor gain values (normalized so their mean is 1.0). These gains compensate for per-pad sensitivity differences caused by trace length, placement, and ground coupling, so that each fully-touched pad contributes equally to the centroid. A floor on the calibration peaks prevents a dead pad from getting infinite gain and hijacking the position.

### Per-frame signal processing pipeline

Each frame, all 8 pads are read sequentially (each call to `get_many_bursts` averages `num_get` = 351 individual PIO readings). The readings then go through several processing stages:

#### 1. Per-sensor EMA smoothing (`weight_ema`)

Each pad's raw lift above baseline (`reading[i] - ref_baseline[i]`) is fed through an exponential moving average:

```
weight_ema[i] = alpha * raw_w + (1 - alpha) * weight_ema[i]
```

with `weight_alpha = 0.39`. This knocks off the worst high-frequency noise before the centroid computation. Importantly, negative raw values are *not* clamped to zero -- clamping would half-wave-rectify the noise, turning zero-mean random fluctuations into a small positive bias on every pad that sums across 8 pads into a steady ghost signal of tens of ns.

#### 2. Robust background estimation

The "background" is the common-mode signal -- the amount by which *all* pads are lifted equally, whether from a distant hand, thermal drift, or correlated noise. To estimate it robustly, the code sorts all 8 `weight_ema` values and takes the mean of the lower half (the 4 smallest). This is much more stable than using the strict minimum (which is just the single noisiest sample) and resistant to one or two pads being strongly activated.

This per-frame background estimate is then smoothed across frames with its own EMA (`background_alpha = 0.25`) to prevent rank-flipping noise (where a noisy pad pops in and out of the "low half" each frame) from making the background estimate itself jittery.

#### 3. Drift-immune magnitude

The tracking magnitude (`mag_raw`) is computed by summing each pad's excess above `background_smooth + mag_noise_floor`, clamping negatives to zero:

```
for each pad:
    excess = weight_ema[i] - background_smooth - mag_noise_floor
    if excess > 0: mag_raw += excess
```

Subtracting the common-mode background means that uniform drift across all pads contributes zero to the magnitude -- it can't false-trigger tracking. The additional per-pad `mag_noise_floor` (2.0 ns) kills the small random per-pad excesses that would otherwise accumulate across 8 pads into a fake signal.

This raw magnitude is then smoothed: `mag_smooth = mag_alpha * mag_raw + (1 - mag_alpha) * mag_smooth` with `mag_alpha = 0.55`.

#### 4. Tracking gate (hysteresis)

The system enters TRACKING mode when `mag_smooth > pos_min_signal` (12.0 ns) and exits when it drops below `pos_keep_signal` (5.0 ns). The gap between these thresholds prevents the marker from blinking in and out when the signal is near the edge. When entering tracking, all three One Euro filters (X, Y, Z) are reset so they don't drag the new position from wherever the hand was last seen.

#### 5. Long-term drift compensation

When the system has been idle (not tracking) and quiet (`mag_smooth < 0.4 * pos_min_signal`) for at least 5 seconds continuously, it starts slowly nudging `ref_baseline[i]` toward the current readings:

```
ref_baseline[i] += (readings[i] - ref_baseline[i]) * DRIFT_ALPHA
```

with `DRIFT_ALPHA = 0.003` per frame. A guard (`DRIFT_GUARD_NS = 25.0`) prevents this from activating on any pad whose reading has drifted more than 25 ns from its baseline -- so a hand hovering just below the tracking threshold can't quietly train the system to ignore it.

#### 6. Z-axis (depth) mapping

The proximity signal grows roughly logarithmically with the inverse of physical distance (classic capacitive coupling). To make `z_frac` closer to linear in actual centimeters, the code uses a log-spaced mapping:

```
z_raw = 1.0 - log(mag_smooth / pos_keep_signal) / log(z_max_signal / pos_keep_signal)
```

where `z_max_signal` is either captured during calibration or defaults to `pos_min_signal * 8.0`. This maps `z_raw = 0.0` at the calibrated maximum signal (hand on pads) and `z_raw = 1.0` at the tracking-loss threshold.

#### 7. Common-mode suppression for the centroid

When the hand is far away, every pad gets a similar small lift. This common-mode component drowns out the smaller per-pad differences that carry the actual position information, and the centroid drifts toward the geometric center of the array.

Before computing the centroid, the code subtracts a **z-scaled multiple** of `background_smooth` from each pad's weight:

```
contrast = centroid_contrast_min + z_raw * (centroid_contrast_max - centroid_contrast_min)
floor_w = background_smooth * contrast
w_adj[i] = max(0, weight_ema[i] - floor_w)
```

At close range (`z_raw ≈ 0`), contrast is near `centroid_contrast_min` (0.0), so almost nothing is subtracted -- one pad already dominates anyway. At far range (`z_raw ≈ 1`), contrast ramps up to `centroid_contrast_max` (2.0), aggressively subtracting the background so only the pads with the *most* excess contribute. Pads near or below the background level drop to zero weight and fall out of the centroid entirely. This is what keeps the position marker from collapsing to the center of the array when the hand is far away.

#### 8. Weighted centroid

The X and Y raw position are computed as a standard weighted centroid over the 8 pads:

```
x_raw = (sum of w_adj[i] * PAD_COLS[i]) / (sum of w_adj[i]) / PAD_COL_MAX
y_raw = (sum of w_adj[i] * PAD_ROWS[i]) / (sum of w_adj[i]) / PAD_ROW_MAX
```

`PAD_COLS` maps each pad to its column index (0-3) and `PAD_ROWS` to its row index (0-1). Dividing by `PAD_COL_MAX` and `PAD_ROW_MAX` normalizes the result to the 0.0-1.0 range.

#### 9. Distance-adaptive One Euro filtering

The raw X, Y, and Z positions are passed through [One Euro filters](https://gery.casiez.net/1euro/) -- adaptive low-pass filters that smooth heavily when the signal is stationary (killing jitter) but open up when motion is detected (reducing lag).

Each One Euro filter has two parameters that matter:
- **`min_cutoff`** -- the cutoff frequency at zero speed. Lower = smoother when still, more lag when starting to move.
- **`beta`** -- how aggressively the cutoff increases with speed. Higher = snappier response while moving.

For X and Y, **both parameters are adapted per-frame based on the current Z value**:

```
adaptive_cutoff = pos_cutoff_close + z_raw * (pos_cutoff_far - pos_cutoff_close)
adaptive_beta   = pos_beta_close   + z_raw * (pos_beta_far   - pos_beta_close)
```

At close range (`z_raw ≈ 0`): `min_cutoff = 1.6 Hz`, `beta = 9.8` -- the centroid is rock-solid so the filter stays open and responsive. At far range (`z_raw ≈ 1`): `min_cutoff = 0.9 Hz`, `beta = 0.0` -- the SNR is poor, so the filter clamps down hard. Setting `beta = 0` at far range is critical: beta opens the cutoff when it detects "motion," but at long range, "motion" is just noise, so a high beta would let the noise straight through and the marker would jitter around.

The Z filter uses fixed parameters (`min_cutoff = 1.5`, `beta = 4.0`) since depth doesn't need the same adaptive behavior.

Internally, the One Euro filter works like this per sample:

1. Estimate the instantaneous speed: `dx = (x - x_prev) / dt`
2. Smooth the speed with a low-pass filter at `d_cutoff` Hz: `edx = alpha_d * dx + (1 - alpha_d) * edx_prev`
3. Set the adaptive cutoff: `cutoff = min_cutoff + beta * |edx|`
4. Low-pass filter the position at this adaptive cutoff: `x_out = alpha * x + (1 - alpha) * x_prev`

where `alpha = 1 / (1 + tau / dt)` and `tau = 1 / (2π × cutoff)`.

#### 10. Touch detection

Separate from the position tracking, each pad is checked for physical contact. When any pad's reading exceeds its `ref_baseline` by more than `TOUCH_SPIKE_NS` (450 ns), that pad is flagged as touched. Touched pads light up white in the top-down view and the position marker turns red. Touched pads are also excluded from the bargraph auto-scaling so a single finger press doesn't squash all the other bars to nothing.

### Summary of the full pipeline

```
GPIO pad capacitance
  → PIO discharge timing (8 ns resolution via jitter dithering)
    → get_many_bursts averaging (~351 readings per pad per frame)
      → subtract ref_baseline (no-hand reference)
        → per-sensor EMA (weight_alpha = 0.39)
          → robust background (mean of lower half, time-smoothed)
            → drift-immune magnitude → tracking gate (hysteresis)
            → z mapping (log-spaced signal → linear distance)
            → z-scaled common-mode subtraction
              → weighted centroid (X, Y)
                → distance-adaptive One Euro filter (X, Y, Z)
                  → terminal display
```

## Credits

- [Matthias Wandel](https://github.com/Matthias-Wandel/Pico-femtofarad) -- the femtofarad measurement technique that started this whole distraction
- PIO state machine assembly by Google Gemini with guidance from Matthias
- [One Euro filter](https://gery.casiez.net/1euro/) by Casiez et al.
- Kevin Santo Cappuccio -- duct-taped the rest together instead of doing real work
