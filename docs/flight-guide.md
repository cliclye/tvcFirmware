# EasyTVC: from bench to first flight

This is the procedure for the `easytvc_bench` and `easytvc_flight` images. **EasyTVC Studio.app**
does every step below from one window (Rocket setup → Build & flash → Live board → Launch
checklist → Flight logs); the commands are here for reference. Everything specific
to your rocket is in [`Core/Inc/vehicle_config.h`](../Core/Inc/vehicle_config.h). After changing
it, rebuild with `./scripts/build-firmware.sh` and repeat the bench checks.

> **v5.7 remains grounded with firmware 0.6.1.** The current image has no release servo
> and its pyrotechnic outputs are locked. The board refuses both arming requests. Keep
> the lock in place. An independent review of the physical recovery system and motor
> suitability is still needed. The E12 examples below describe another vehicle.

### Changes in 0.6.1

All of these were found by flying the real board program on a simulated F15 rocket with the
parachute output live (`tests/test_board_flight.c`). None of them has been on hardware yet.

- **A false launch no longer sets off the parachute charge on the ground.** A knock on the stand,
  or grabbing the armed rocket, can look like a launch for 40 ms. The charge then fired 5.8 s
  later, or within a second or two if the rocket was tipped over. Now the flight clock stands
  still, and apogee can't be declared, until the barometer has seen 10 m or the accelerometer
  15 m of climb. Pulling the two halves apart sucks air out of the electronics bay and reads as
  tens of metres up, so if the accelerometer felt no flight the barometer has to see it for 2 s.
  Once the rocket has been at rest for 2 s the board sends `FALSE_LAUNCH` and goes
  back to ARMED. It is still armed: DISARM works again, and tipping it over disarms it. If too much
  IMU data was lost to tell, it counts as flying, so a sensor fault can't hold the parachute in.
  A flight that never gets 10 m up does not deploy anything: treat that charge as live. This is a
  second line of defence, not permission to handle an armed rocket: DISARM first, always.
- **A glitch at ignition no longer cancels the arm.** One clipped or missed reading, a slow
  barometer or a card error used to disarm on the spot, and the rocket then flew with no
  steering and no parachute. Bad data must now last 100 ms (0.5 s for the barometer and the
  card). Bad data still never counts toward a launch, and there is still no automatic re-arm.
- **Launch is seen through motor vibration.** The 1.8 g check needs 40 ms of readings with not one
  below it. A real motor shakes the sensor by an unknown amount. At 1 g of vibration (Studio's sim
  assumes 0.3 g) that check missed nine launches out of ten, and a missed launch means no steering
  and no parachute. Now 2 m/s of speed gained counts as a launch too, and vibration averages out of
  a speed.
- **A pressure pulse at burnout is not apogee.** The F15-0 vents forward. A puff in the
  electronics bay read as a fall, and the parachute came out at burnout at about 20 m/s. The
  accelerometer now has to agree that the climb is nearly over (under 6 m/s).
- **The motor never swings further diagonally than along one axis.** Both servos at full travel
  used to reach 1.4 times that, into the mount's round stop.
- **LANDED is detected with this barometer's real noise,** so the servos stop after the landing.
- The log's parachute flag is now also set when the charge's output switches on.
- Studio shows the pyro lock only as reported by the board, never from the file on the Mac.

A reboot in the air is still not covered: the charge never fires after one.

### Changes in 0.6.0

- Flight and bench TVC outputs stay inactive until the firmware validates a matching
  SD record. A missing card, invalid calibration, settings reset or recovery boot leaves
  those outputs inactive. A zero pulse in the log means output off. The sensor-test
  image also sends no servo pulses. The dedicated centre and demo images use their
  own settings and are outside this check.
- A stored record is checked for corruption, compatible compiled tunables and travel
  limits. The record cannot verify mechanical alignment. A new firmware build with
  different compiled tunables can invalidate the record. Studio reads the effective
  endpoints from the board. Saving or resetting settings clears the live preview.
- Replayed IMU data interrupts the confirmation timers. A hard sensor error or
  saturation before confirmed launch still disarms. There is no automatic re-arm.
- A flat pressure trace alone cannot establish a landing. After an in-flight fault,
  landing confirmation waits for an earlier apogee event or the existing failsafe
  interval, then requires fresh data consistent with rest near the pad. A transition
  from FAULT to LANDED does not imply apogee. Timers remain independent.
- The simulator can evaluate hypothetical ascents with recovery unavailable. The board
  checks recovery availability separately. Acceptance of a configuration or a simulated
  ascent provides no evidence of physical deployment.
- Studio labels simulations that assume a locked recovery output is available. The
  checklist ignores this assumption and uses the local project settings. The batch
  report counts ascents separately from modeled recoveries. A saved flash record
  identifies the file Studio last wrote. It cannot establish which image is on a
  board today.

## 1. Parts list (Estes E12 build)

Exact specs, quantities and substitutes for every item to buy: [shopping-list.md](shopping-list.md).

| Part | Recommendation | Notes |
|---|---|---|
| Flight computer | EasyTVC v0.1 (you have it) | XT30 battery input; servos run from its onboard 5 V linear regulator |
| TVC servos (2) | **TowerPro MG90D** (metal gear, digital, ~13 g) | Alternative: Emax ES08MD II. Avoid plastic-gear SG90s, which are sloppy around centre. Buy one or two spares |
| Parachute servo (1) | Any 9 g micro servo (MG90D or SG90) | Only needs to pull a pin or release a latch |
| Battery | **2S (7.4 V) LiPo, 300–450 mAh, XT30 plug**, e.g. a small FPV pack | **Not 3S.** See the power note below. Around 20–30 g |
| LiPo charger | Any balance charger that does 2S | Charge before every flight; don't fly below 7.6 V resting |
| microSD | 1–32 GB SDHC, a **dedicated** card | The logger writes raw sectors and wipes any file system after sector 1024 |
| USB-UART adapter | 3.3 V CP2102 or FT232 module | Wire it to the `TX2/RX2/GND` header to see live telemetry. USB-C on the board is only for flashing (no USB serial yet) |
| Motors | **Estes E12-0** (no ejection charge) | The firmware releases the parachute with a servo. With E12-4/-6 the ejection charge also fires through the gimbal, so that needs a gas path and a retained motor |
| Igniters + launch controller | Estes starters and a standard controller | |
| Recovery | 24" (61 cm) nylon parachute, Kevlar shock cord, swivel, Nomex blanket | The rocket model assumes ≥ 55 cm; enter the chute you buy in Rocket setup |
| Launch stand | A vertical stand or tower that holds the rocket upright and lets go freely | A finless TVC rocket can't stabilise itself off a long rod. It has to be vertical before ignition |
| Hardware | M2/M2.5 nylon standoffs, servo pushrods (1 mm wire with Z-bends or ball links), heat-set inserts | Use PETG/ASA, not PLA, for anything near the motor |

**Mass budget:** the E12 averages about 12 N. The firmware detects launch above 2.5 g, so liftoff
mass must stay **under about 0.4 kg**, motor included. Weigh the finished rocket.

**Power warning:** the servo headers' 5 V comes from the board's 7805, a linear regulator. It
burns off (battery − 5 V) × current as heat, and two loaded servos can pull peaks near 1 A.
On 2S that's fine for short bursts, but on 3S it overheats. A sag can also reset the MCU. The
firmware now detects a reboot in the air and fails safe (gimbal centred, parachute released),
but don't rely on that: do the power test in step 4. If it fails, power the servo `+` wires
from a separate 5–6 V, ≥3 A switching UBEC on the same 2S pack. Keep the signal wires and a
common ground on the board.

Don't connect anything to pyro channel P2. Its MOSFET gate is on PA13 (SWDIO), which the MCU
pulls *up* at reset. Pyro outputs are compiled out of this firmware altogether.

## 2. Wiring (EasyTVC v0.1, matched to the board photos)

- **Servo headers** are the two 3×2 pin blocks at the bottom edge: **J9 = servos 1 and 2**
  (left of the XT30) and **J10 = servos 3 and 4** (right). In each column the top pin is the
  signal, the middle is **5V** and the bottom is **GND**, as printed on the board. Plug the brown
  or black servo wire onto GND. Default use: servo A → 1, servo B → 2, parachute servo → 3.
- **Battery:** 2S LiPo into the **XT30** at the bottom. Unplugging it is the power switch.
- **Telemetry/serial:** the 7-pin white connector on the right side (3.3V, 5V, TX2, RX2, SCL2,
  SDA2, GND). It's much bigger than the 1 mm Qwiic connector on the back, probably JST-PH
  (2.0 mm) or JST-XH (2.5 mm) pitch. **Measure it before buying a mating cable.** A USB-UART
  adapter or a telemetry radio goes here: their TX → **RX2**, their RX → **TX2**, plus GND (and
  5V to power a radio). For a XIAO ESP32-C3 with DroneBridge, see
  [wireless-telemetry.md](wireless-telemetry.md): pins, settings and how to connect Studio.
- **4-pin RX4/TX4 connector** (left, UART4): not used by this firmware.
- **P1/P2/P3/SW screw terminals** (top): pyro outputs and the vendor's pyro arming switch. Pyro is
  compiled out, so **leave them all empty**, and especially never use P2.
- **Qwiic connector** (back) and the unpopulated through-holes: not used.
- **On USB power alone** the servo rail is fed from your Mac's USB port, which can't supply
  moving servos. **Always connect the LiPo for anything that moves a servo**, including the
  bench image's power-up sweep. Plug in USB only to flash, or with the LiPo also connected.
- **Dedicated microSD card** in the slot on the back.

**Status LED:** at power-up it shows red, green, then blue, one at a time. If instead you see the
LED mostly lit with one colour missing each step, set `EASYTVC_LED_ACTIVE_LOW` to 0 (Rocket
setup → "Status LED is active-low"), save, build and flash again.

## 3. Flash

Enter DFU: hold **boot**, press and release **RST** (or plug in USB-C), then release boot.

```bash
python3 scripts/dfu.py inspect build-arm/easytvc_bench.bin
```

```bash
python3 scripts/dfu.py flash build-arm/easytvc_bench.bin --board easytvc-v0.1 --sha256 <hash printed by inspect>
```

Then **unplug USB and the battery** (a full power cycle). If the board comes up with the red LED
on and the parachute servo open, it either saw a non-power-on reset or was moving when it
powered up. That's the in-air safety mode, and a power cycle with the board at rest clears it.

### Sensor test (`easytvc_sensortest` image), the quickest first check

In Studio, click **◎ Sensor test** under *Install on board* (or *Flash sensor test* on Build &
flash). It installs a firmware that never arms and never moves a servo. It checks every sensor,
then records every reading to the SD card.

1. Put a microSD card in the board, lay the board flat and still, and power it up.
2. LEDs go red, green, blue, then one beep. Green blinks fast for 3 s while it tests: don't touch it.
3. **Two short beeps + steady green**: everything passed. **N long beeps + red blinking N
   times**: group N failed (1 IMU, 2 barometer, 3 SD card, 4 power).
4. Leave it running as long as you want (blue blinks while recording; one power-up holds about
   9 minutes). Move it, warm it with your hand, blow on the barometer: it's all recorded.
5. Put the card in your Mac, **Flight logs → Read from SD card**. Studio shows each check
   (pass/fail at power-up and at the end), every channel's mean, noise and range, charts, and
   **CSV ↓** exports every single reading.

What it records:

| Sensor | Rate | Values |
|---|---|---|
| BMI088 accelerometer + gyroscope | 400 Hz (its full output rate) | raw counts for all 6 axes, read time, error count |
| BMI088 die temperature | 10 Hz | °C |
| BME280 | 50 Hz | pressure, temperature, humidity, and the raw ADC values behind them |
| STM32 ADC | 10 Hz | battery pin (PA4) voltage, 3.3 V rail (from the factory reference), MCU temperature |
| Status | 1 Hz | chip IDs, check results, sample/error counters, SD dropped/write errors, loop timing |

The checks: chip IDs answer (0x1E, 0x0F, 0x60); 1 g at rest; gyro bias under 5 °/s and noise
under 3 °/s; values not stuck; 99 % of IMU and 95 % of barometer reads succeed; pressure 60–110
kPa; temperatures and humidity sane; SD recording with nothing lost; 3.3 V rail 3.0–3.6 V. "1 g"
and "gyro quiet" need the board still: once they pass (in the first 3 s or any later still
second) they stay passed, so a bump during the test turns green once you leave the board alone,
and picking it up later doesn't fail them. With a USB-UART on TX2/RX2, **Live board** shows the values and checks live (USB-C on the
board has no serial port yet).

## 4. Bench checks (`easytvc_bench` image). Do all of them.

The bench image never arms. With valid saved calibration, the gimbal attempts to
correct tilt. Keep motors and energetic devices disconnected during bench checks.

1. **Power-up self test** (LiPo connected). Red → green → blue on the LED (the bench image is silent; the flight
   image adds a short beep), then (after the SD card is read, so the saved trim is used) servo A
   sweeps centre → max → min → centre around the trimmed centre, then
   servo B does the same, then the parachute servo opens and closes. Make sure the right servo
   moves at each step. Watch for binding: if the gimbal hits a stop, shrink `MIN_US`/`MAX_US`
   for that servo. To check the buzzer, use Live → Pad tools → "LED + buzzer check", or listen for the flight image's power-up beep; note it if there is none.
2. **Nose axis.** Stand the rocket nose-up and keep it still. A **solid green LED** means the
   board thinks it's vertical, so `EASYTVC_NOSE_AXIS` is right. If the green LED is off, open
   **Live → Pad tools**: it reads the bench image's raw accelerometer and suggests the nose axis
   (one of the three raw numbers is near +1 g or −1 g). Set `EASYTVC_NOSE_AXIS` to that axis
   (`POS_`/`NEG_`), rebuild and reflash.
   With a wireless link (or USB-UART) you can also drive each servo from **Live → Pad tools → TVC
   gimbal test**: sweep A then B, hold a slider to move one, and trim the centres until the motor
   points straight along the body. Then use "Save trim to Rocket setup" and reinstall over USB-C.
3. **Channel and direction (the tilt test).** Hold the rocket vertical, then lean the nose about
   10° toward one side. **The motor nozzle must swing to the opposite side** of the lean,
   because that pushes the tail back under the nose. Repeat for all four directions.
   - If the wrong servo responds to a lean, swap `SERVO_A_CHANNEL` and `SERVO_B_CHANNEL`.
   - If the right servo moves the wrong way, flip that servo's `DIRECTION` to `-1`.
   - Past 25° of lean the bench gimbal centres (a bench-only safety). In flight it keeps steering at any tilt.
4. **Power test.** With the battery connected, push against the gimbal by hand while tilting the
   rocket around for 30 s. The blue LED must keep blinking steadily, and the power-up sweep
   must **not** run again (that would be a brownout reset). Then feel the 7805 on the back of
   the board: if it's too hot to touch, use the UBEC described above.
5. **Logging.** Power-cycle twice, then put the card in your Mac and run
   `./scripts/read-sd-data.sh /dev/diskN`. It should report the latest session, and
   `python3 scripts/telemetry_viewer.py session_N.bin` should show your tilt test.

### Pyro bench test (only if you want an ejection charge on P1 or P3)

The vendor hasn't tested the pyro circuit, so the firmware ships with the outputs **locked**
(`EASYTVC_PYRO_OUTPUTS_COMPILED_IN 0` in `Core/Inc/easytvc_safety.h`). Locked, the board still
counts down and logs when the charge is due (Live shows "DUE · locked"), but the pin never switches
on. Don't connect an igniter or a charge until every step below has passed with a **test load**: an
LED with a 1 kΩ resistor across the terminal (or a small bulb), never a real igniter.

1. Pick the terminal in **Rocket setup → Board outputs** (P1 or P3; P2 can't be used: it's the
   processor's debug pin and goes high at every reset). Set the delay and on-time under Recovery,
   then save and install.
2. **Locked image:** with the test load on the terminal, power up, unplug and replug, press reset, and
   install firmware over USB-C. The LED must stay **off** the whole time. A meter across the terminal
   reads 0 V.
3. **Pyro bench image:** Install on board → **Pyro bench test**. It never arms and never flies, and
   its pyro outputs are live: only Studio's pyro test switches them. It blinks red fast and chirps
   every 5 s so it can't be mistaken for the flight image.
4. Repeat step 2 with it: the test LEDs still stay dark at power-up, reset and in DFU mode (hold
   BOOT and plug in USB: the pins are not driven by our firmware then, so this is the board's own
   pull-down being tested).
5. In Studio, **Live → Pad tools → Pyro channel test** (IDLE, disarmed) pulses the channel once for
   100–500 ms. The LED must light once with the unlocked image, and must stay dark with the locked
   one. Reboot: it must not light again.
   Then the opposite check: **Live → Slide to arm**, stand the board vertical and still until it arms
   (solid green, chirps), and give it a sharp upward jerk so it detects a launch. The LED must stay
   **dark** (since 0.6.1 nothing fires until the rocket has climbed 10 m). After 2 s at rest the
   event log shows `FALSE_LAUNCH`. DISARM when you are done.
6. During the pulse, the meter across the terminal should read about the battery voltage. If it reads
   much less, the output can't drive an igniter: stay with the parachute servo.

Then note the Pyro tile's continuity dots with the load connected and disconnected: that tells us
what "continuity" reads as on this board. When every step passes on P1 and P3, unlock the flight
image (**Rocket setup → Recovery → Unlock pyro outputs…**, which sets
`EASYTVC_PYRO_OUTPUTS_COMPILED_IN 1` in `easytvc_safety.h`) and install it. Then connect in Live: the
Pyro tile must say LIVE. If any step fails, stay locked.

**Barometer and ejection charges:** the charge's gas and pressure pulse must not reach the
barometer. Put the board in a sealed avionics bay with 1–3 small static-port holes to the outside
(about 1 mm each, away from the nose/body joint), and keep the charge in the parachute bay. Even after a pass, connect the igniter **last**, at the
pad, with the rocket pointed away from people, following your club's safety code.

## 5. Flight image

Flash `build-arm/easytvc_flight.bin` the same way as in step 3. The power-up self test only
moves the TVC servos. The parachute servo stays where it is, so it can't drop a packed chute.

### Pad procedure

1. Pack the parachute and close the release. Fit the E12-0 and the igniter. Put the rocket on
   the stand.
2. Connect the battery with the rocket still. You get a beep and the gimbal sweep, then the green LED
   blinks slowly. Every light and beep is explained in [flight-computer-manual.txt](flight-computer-manual.txt).
3. **Arm from Studio.** It does not arm by itself any more. In **Live**, slide **Slide to arm**.
   Then, hands off: once the rocket has stood vertical (within 10°) and still for 3 s, the green
   LED goes **solid** and the buzzer chirps once a second. It is now **ARMED**. It also takes the
   final gyro calibration from those 3 s. TVC only starts when it detects the launch.
   - **DISARM** (red button in Live) cancels the arm while the rocket is on the pad (IDLE or
     ARMED). After liftoff the board ignores everything from the ground.
   - If it gets tipped more than 20°, or a sensor problem lasts, it disarms and stays
     disarmed: slide to arm again once the rocket is back upright. It never re-arms by itself.
   - A knock on the pad isn't a launch: launch needs 1.8 g sustained for 40 ms with nearly all of
     it along the rocket (a sideways bump is ignored), and a repeated reading after a failed sensor
     read never counts toward it. A harder knock or a grab can still pass for one: nothing fires
     while the rocket is on the ground, and after 2 s at rest it says `FALSE_LAUNCH` and is back to
     ARMED. Still, never pick up an armed rocket: DISARM first.
   - **Override** (tick it before sliding, then confirm): arms at once even if the rocket is
     leaning or moving, and won't disarm if it tips. It does **not** re-take the gyro calibration,
     so use it only if the board was powered up standing still. Refused if the power-up
     calibration failed.
   - Power-cycling always comes back unarmed. Losing the link changes nothing on the board, so
     without a link you can't arm: arm before you walk away.
   - **Red LED with a long beep every 2 s means do not launch.** Check the board issues in
     Studio. The interlock also covers unavailable recovery, missing calibration, stale
     pressure data and failures of required storage.
4. Clear the area and launch. Launch is detected after 40 ms above `EASYTVC_LAUNCH_ACCEL_G` (1.8 g now)
   along the nose, or once the rocket has gained 2 m/s, and TVC starts 80 ms later. It keeps steering through burnout, coast, apogee and
   descent, and only stops once landing is confirmed (slow, within 30 m of the pad's altitude, for 2 s).
   If the sensor data drops out for more than 100 ms the gimbal centres, and steering resumes the
   moment the data is back. Nothing in the air switches TVC off for good.
5. Recovery fires at detected apogee, or at the latest the backup time after launch (5.8 s now), and only
   once the rocket has climbed at least 10 m: the
   release servo if one is configured, and the ejection charge on P1/P3 only once the pyro outputs are
   unlocked (see "Pyro bench test"). **Set the backup to your simulated apogee time + about 0.5 s.**
6. 20 s after launch the buzzer starts a locator double-beep.

**If the motor doesn't light** (also in Studio's Launch checklist): key out of the launch controller, and
nobody goes near the rocket for 60 seconds. Press DISARM in Live and wait until it says IDLE. Walk up from
the side, out of line with the nose, open the charge's wire first and then unplug the battery. Only then
touch anything else. Never pull the two halves apart while the charge is connected: that sucks air out of
the electronics bay, which the barometer can take for a climb.

### After the flight

Switching the board back on is safe: every power-up is a new session, and the 32 most recent
are kept. Read the flight with `./scripts/read-sd-data.sh /dev/diskN <session>` and the viewer.
It prints the state timeline, the worst tilt during boost, and any controller fault. Logging
runs at 100 Hz from arming to landing and 10 Hz on the bench or pad.

## 6. Rocket model, gimbal and 3D flight sim (do this before building)

**Rocket setup → Mass, thrust & apogee** is a millimetre model of the rocket: body outer diameter,
tube length, nose-cone length and shape, motor size, how far the motor sticks out, the gimbal
pivot height, and every part's mass, centre position (mm from the nose tip) and length. Studio
computes from it, OpenRocket-style:

- CG at liftoff and at burnout (the propellant burns away, so the CG moves forward);
- pitch moment of inertia;
- CP by Barrowman's method (finless: only the nose cone lifts at small angles) and the stability
  margin in calibers (negative = unstable, which is normal for TVC);
- the pivot-to-CG lever (TVC authority) and the CG-to-CP distance (how hard the air flips it).

A to-scale side view shows the parts, motor, CG, CP and pivot. Weigh each part on a 1 g scale and
measure its position with a ruler from the nose tip; it's worth it.

The **TVC gimbal view** inside the 3D flight sim (Rocket / Split / TVC gimbal buttons) shows both servos, horns, pushrods and the two gimbal rings in mm, driven by the
pulse sliders, the firmware's power-up self-test sweep, the flight playback (same timeline as the rocket), or the live board. Its
linkage numbers (horn radius, lever radius, servo °/µs and speed, mechanical stop) feed the sim:
gimbal angle = asin(horn/lever × sin(horn angle)). Measure the real holes with calipers.

**3D flight sim** then flies exactly that rocket with the real flight software in the loop. It is a
closed loop, not an animation: every millisecond the rocket's state becomes simulated IMU/baro
readings, the real flight code turns them into servo pulses, the servo model (PWM frame rate,
deadband, position loop with speed and acceleration limits, gear backlash, mechanical stop) turns
the pulses into a gimbal angle, the gimbal tilts the thrust, and only that torque (plus the air's)
turns the rocket. The "What turns the rocket" charts show TVC torque against aerodynamic torque.
**Fly live** steps the same engine in real time and lets you kick the rocket, add a gust, or jam
a servo mid-flight; tests confirm a live flight is bit-identical to a batch run.

What the physics includes:
- **Motor**: the measured NAR thrust curve for the Estes E12 (27.2 N·s, 33 N spike at 0.29 s,
  ~9.7 N sustain, 2.44 s burn), with mass burning off in proportion to impulse delivered. Import
  any other motor with **Import .eng** (files from thrustcurve.org).
- **Air**: ISA density from launch-site altitude and temperature, Dryden-style turbulence on top
  of the wind, Barrowman nose lift at the CP, body lift, aero pitch damping and jet damping.
- **Gimbal**: motor-mount inertia (its reaction torque kicks the rocket when the gimbal swings),
  servo stall torque (servos slow down under load), backlash, deadband and response time.
- **Sensors**: the IMU's real offset from the CG (so spin shows up as false acceleration), the
  BMI088's own low-pass filters and quantization, gyro bias and noise.
- **Roll**: a finless rocket has nothing stopping it rolling. A steady roll torque (asymmetry,
  motor swirl; 0.1 N·mm gives about 60°/s by burnout) spins it up against skin-friction damping,
  and the gyroscopic coupling between roll and pitch/yaw is in the rigid-body equations.
- **40 random flights** also vary thrust ±5 %, CG ±5 mm, inertia ±10 % and a random roll torque.

**Roll and the TVC.** The servos push in the rocket's own frame, so roll matters. The controller
takes the tilt from the full attitude quaternion (always in the current body frame), carries the
derivative across the roll between samples so spin doesn't read as tilt rate, and aims each command
15 ms ahead of the roll to cover the servo lag (`EASYTVC_ROLL_LEAD_S` in `controller.h`). Before
this the sim lost control above ~500°/s of roll; now it holds up to 2000°/s. Studio warns if a
flight rolls past 720°/s: look for what's twisting it (a launch lug, a crooked motor mount).
**Spin 720°/s** in Fly live tests it.

**Manual TVC**: while flying live, the joystick beside the view switches the TVC from Auto to
Manual. The flight software still runs the pad arming, launch detection and parachute, but the
servo pulses come from the stick (drag it, or hold W A S D / arrow keys; Sensitivity scales the
throw). Switch back to Auto and the controller takes over from wherever the rocket is, but if the
tilt is already past MAX_TILT_DEG (25°) the run counts as lost (the firmware keeps steering, as it
would in a real flight). The rocket is unstable, so hand-flying it is hard: that's the point.

What the model found for the default E12 rocket (610 mm, 66 mm tube, 150 mm ogive):
- **Without nose weight it can't be flown**: CG 401 mm, CP 70 mm (−5 cal), pivot only 164 mm
  behind the CG. No gains held it; above ~35 m/s the air overpowers the gimbal.
- **With 80 g of nose weight** and a 10.5 mm horn / 30 mm lever (≈7.7° gimbal): CG 325 mm,
  −3.9 cal, pivot 240 mm behind the CG, 380 g liftoff, about 105 m apogee on the measured E12 curve.
- **Default gains: KP 10.4, KI 1.2, KD 0.92, D filter 30 Hz, slew 30/s**, from a gain search on
  random flights (wind to 6 m/s, misalignment, pad lean, mid-boost kicks), checked on 60 flights
  it never saw: mean boost tilt 0.89° (the earlier KP 8 / KI 0.5 / KD 0.8 / 20 Hz / 20/s gave
  1.14°), never lost control, and stayed better with the model deliberately wrong (±30 %
  inertia, ±40 % thrust, 2° servo slop, slower servo, 3× sensor noise, CP 3 cm forward). A more
  aggressive set scored better on paper but oscillated when the rocket was lighter than modelled.
  Thrust-based gain scheduling and gyro-rate damping were also tried and did not help this
  rocket, so they are not used.
- KD amplifies motor vibration into roughly ±1° of gimbal jitter. If the servos buzz or get hot,
  lower KD or the D filter cutoff.

With the measured E12 curve the default rocket reaches about 103 m and held 40/40 random flights.
The model still leaves out airframe flex, nozzle erosion, roll from asymmetric parts and
wind-tunnel data. A good sim result is
necessary, not sufficient: do the bench checks and fly the first flight on a calm day.

## 7. What changed in this pass (review findings)

| Area | Problem | Effect | Fix |
|---|---|---|---|
| Controller | Any invalid sample, even on the pad, latched the controller fault forever | One slow barometer retry or one missed IMU read before launch made the rocket go to FAULT at liftoff with a centred gimbal | Faults only latch while TVC is active. Regression test `pad_glitch_does_not_disable_tvc_in_flight` |
| Flight FSM | A bad sample while ARMED latched FAULT (power cycle needed) | Silent "never flies" state on the pad | ARMED disarms and re-qualifies; in flight it's still FAULT |
| Arming | `physical_arm_qualified` hard-wired false | Could never arm, so TVC could never run | Pad auto-arm: vertical + still for 3 s, disarms if tipped (`pad_arm.c`, tested) |
| IMU mounting | Sensor-to-body rotation was the identity | Wrong axes = TVC steering the wrong way | `EASYTVC_NOSE_AXIS` with all six right-handed mappings, plus a bench LED check |
| Gyro bias | Only calibrated at power-up, often while the rocket is in someone's hand | Tilt drift during boost | Re-taken from the 3 s still window on the pad |
| Recovery | Pyro compiled out and no other deployment path | With E12-0, no parachute at all | Servo release at apogee, with backup timer, fault fallback and in-air-reboot fallback |
| Resets | A watchdog reset or brownout in the air rebooted into normal start-up | The servo sweep would run in flight; a brownout looks like a power-on | Reset-cause and in-motion boot detection lead to a safe mode: gimbal centred, chute out, no arming |
| SD log | Restarted at sector 1024 on every boot | Powering the board on after a flight overwrote the flight log | Session directory: 32 sessions × 8 MB |
| SD log | 10 Hz with no attitude, servo or state data | Nothing to diagnose a TVC flight with | 100 Hz in flight, 32-byte records with tilt, servo pulses, state and flags; new viewer with CSV export |
| SD log | One sector of buffering | A slow card dropped data | 8-sector RAM queue |
| Main loop | Blocking sensor re-probes (60 ms or more) could run at any time | Broke the 20 ms timing limit, and in flight that's a FAULT | Re-probes only happen while IDLE |
| Buzzer | Driven as a DC level | A passive transducer stays silent, so there's no armed or error warning | 2.7 kHz tone from TIM1 on PA8 |
| Config | Servo channels, endpoints and gains could only be changed through an unimplemented USB path | Couldn't set up a rocket at all | `vehicle_config.h` |

Notes on the vendor `hwdef` (ArduPilot only, not used by this firmware): `#define HAL_BUZZER_PIN`
is commented out (`#` starts a comment in hwdef), so ArduPilot would have no buzzer. There's
no `HAL_BATT_VOLT_PIN`/scale, so battery monitoring isn't configured. The "H743 has 16 pages"
comment and the duplicate `STORAGE_FLASH_PAGE`/`HAL_STORAGE_SIZE` lines are copy-paste leftovers.
`PA13` (SWDIO) is used as the pyro 2 output.

## 8. Still not verified

- Nothing here has run on hardware. Servo direction, the IMU axis, gains, buzzer type,
  regulator heat and SD card compatibility are all things the bench steps exist to prove.
- No USB serial (CDC) yet. Use the UART header for live telemetry.
- Battery voltage (PA4) isn't measured, because the divider ratio is unknown. Check the pack
  with a meter before every flight.
- The `SW`/arming terminal's function isn't known, so the firmware doesn't read it.
