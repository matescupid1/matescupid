# Build Momoo Pocket

Work in this order. Each step ends with a check; do not go on until it passes.

## Safety first

- **Slow the charger down before the first charge.** The usual charger board charges at about 1 A. That is at the limit for
  a 1000 mAh battery, and the board can get hot enough to soften PLA, vents or not. Change its charge-current resistor (RPROG)
  (a tiny part marked 122) from 1.2 k to about **3 k ohm** (about 400 mA, for a battery of 800 mAh or more). A 1 k and a 2 k resistor in a row
  make 3 k. Not sure you can solder that small? Buy a board that is already set to 0.5 A or less.
- Do the first full charge outside Momoo and feel the charger board now and then: warm is fine, too hot to touch is not.
- Charge on a surface that cannot burn, stay in the room, switch Momoo off. Stop if it gets hot or the battery swells.
- **Battery unplugged** whenever you solder, screw, glue or route cables. Momoo's switch is not enough: the
  battery and charger wires stay live behind it. Give the battery a plug that only fits one way round.
- Never short, pierce or bend a LiPo, and never solder its two wires at the same time. No hot glue on any part of it, edges
  included. It lives alone in its bay in the back cover, behind a screwed lid, with about 1 mm to swell.
- Battery plugs have no standard polarity. Measure which wire is +, do not trust the colours.
- Check the ratings. Estimated from the simulator: standing 0.5 A, walking 1.9 A, and peaks of 3-4.5 A for up to 0.05 s while it walks or gets up.
  - **battery: protected, and allowed to deliver at least 3 A (3C) continuously.** Many flat 1000 mAh cells only allow 1-2 A: those sag, get warm and wear out fast;
  - charger board with six pads (B+, B-, OUT+, OUT- and the input), which is the protected type;
  - a slide switch of the **SS12D10** type, which shops list with 2-3 A. Very small ones are often made for 0.5 A or less: do not use those;
  - wire: 26 AWG is fine if you run **two side by side** for battery, charger, switch and the servo rail, and keep them short;
  - a slow 3 A fuse in the battery's + wire, close to the battery;
  - the 1000 uF capacitor 6.3 V or more, and never the wrong way round.
- Not a toy for children: small parts and a LiPo. Let it walk on the floor only, it cannot see table edges.
- Ask someone who knows electronics to look at your wiring before the first charge.

## 1. Print

Bambu A1, PLA, 0.4 mm nozzle, 0.2 mm layers, 3 walls, 15 % infill. About 135 g white and 66 g pink.
Parts from before the leg redesign do not fit any more: print all of them fresh.

1. Print `print/stl/01_fit_test_PRINT_FIRST.stl` (white). A servo must slide into the frame, and a
   servo horn must drop into the pocket. Too tight: see "If something does not fit" below.
2. Print `print/PLATE_white.stl` with **tree supports on** (they are needed in the
   shoulder pockets of the torso and under the shin plate of each leg).
3. Print `print/PLATE_pink.stl` without supports. The two boots lie on their top; the servo space inside needs none.
4. If you have PETG, print `03_torso_back` and `25_battery_lid` in it instead: it takes more heat than PLA. The lid must be
   smooth, so cut off any strings or blobs.

The parts are already lying the right way. Keep their orientation.

## 2. Test the electronics on the table

Before soldering anything permanently, use the breadboard and wires from the Elegoo kit.

1. Arduino IDE: in Preferences add the board address
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`,
   install **esp32 by Espressif**, choose board **XIAO_ESP32S3**.
2. Open `firmware/MomooBenchTest/MomooBenchTest.ino` and upload it. Do not use NOVA's old test: two pins have moved.
3. In the Serial Monitor (115200), `i` must find the screen, tilt sensor and laser. `t` tests touch, `b` the buzzer.
   Servos and `v` (battery voltage) need the battery power from step 3.

## 3. Wiring

![Wiring plan](renders/wiring.png)

| Part | Connect to XIAO |
|---|---|
| Neck servo signal (orange) | **D7** (was D10 on NOVA) |
| Left arm / right arm signal | D9 / D8 |
| Left hip / left ankle signal | D1 / D3 |
| Right hip / right ankle signal | D0 / D2 |
| OLED, MPU-6050, VL53L0X | SDA to D4, SCL to D5, power to **3V3**, GND |
| TTP223 touch | I/O through a 100k resistor to **D10**, power to **3V3**, GND |
| Battery voltage | servo rail (after the switch) through two 100k resistors in a row to **D10** |
| D10 itself | 100k resistor to GND, and a 100 nF capacitor (marked 104) to GND |
| Passive buzzer | **D6** through a 100 ohm resistor, other leg to GND |

Left and right are always **Momoo's** left and right.

Power:

```
battery + ── TP4056 B+      TP4056 OUT+ ── switch ──┬── all servo + (red)
battery - ── TP4056 B-                              ├── 1000 uF capacitor +
                                                    └── 1N5817 ──▶|── XIAO 5V, 100 uF capacitor +
                            TP4056 OUT- ── all GND: servos (brown), XIAO, sensors, both capacitors -
```

- The ring on the 1N5817 points **to the XIAO**. The stripe on a capacitor marks **minus**.
- The switch sits between the charger and everything else.
- The resistors and the 100 uF and 100 nF capacitors are usually in the Elegoo kit: check yours.
- The four 100k resistors let one pin read touch and battery: the XIAO has no pin left. Solder them in a small star and cover it with heat-shrink.
- Leave the two battery pads on the back of the XIAO empty. The TP4056 is the only charger.
- Cover every joint with heat-shrink or tape.

**Check, before the battery is connected** (multimeter on beep/continuity, switch on): no steady beep between servo + and
GND, none between XIAO 5V and GND, none between 3V3 and GND, none between B+ and B-. Also measure the plug: its + must reach B+. A short chirp from a capacitor is fine.
**Check, battery connected:** about 3.7-4.2 V on the servo rail, slightly less at XIAO 5V. Anything hot or smelling: switch off.

Then run the bench test again: `v` must show the same voltage as your multimeter (0.1 V off is fine), `1` to `7` wiggle the servos one by one, and `c` holds all at the centre.

**Now unplug the battery.** Plug it in only for the moments when you centre servos, and unplug it again before you touch a screwdriver.

## 4. Assemble

![Exploded view](renders/exploded.png)

Keep all servos **centred** (bench test, `c`) whenever you push a horn on. Turn screws in
gently: PLA strips easily.

1. **Horns into parts.** Every horn has one arm (cut the second arm off a double one) except the head's.
   Screw them in with M2x6: both pink hip plates, both arms, the front of both shin plates (the flat tongue
   under each leg, horn arm pointing up), and the head (bottom).
2. **Torso servos.** From outside, slide in the neck servo (top) and the two shoulder servos (sides). Two M2x8 each.
   Lead the cables inside.
3. **Torso electronics.** XIAO behind the heart hole, USB-C down. MPU-6050 flat on the floor of the torso, on Momoo's left.
   Trim sharp solder tails.
   **Back cover:** put the battery, still unplugged, flat in its bay with a small piece of thin foam tape. Lead its wires out through a notch
   in the side, close the lid with two M2x6, and check that the lid does not press on the battery. Charger in the rails above the bay, in front of
   the air slots (keep them free), its USB-C at the slot in the top. Switch in
   the back cover. Fix boards with a little hot glue, never on the battery or on hot chips.
4. **Boots.**
   - Put the leg's shin plate down through the slot in the boot's top and hold it as far **back** in the slot as it goes.
   - Push the ankle servo up into the boot from below, shaft to the back, until it stops. The ribs hold it by its ears.
   - Boot level with the leg: slide the leg forward so that the horn goes onto the shaft. Centre screw through the small hole in the heel.
   - Lead the cable up through the slot, along the back of the leg and into the groove at the top. Leave a loose loop in the boot.
   - Close the sole with four M2x8. The boot must still tilt about 18 degrees to both sides.
5. **Hips.**
   - Slide the hip servo into the leg from outside, shaft at the top, two M2x8. Lead its cable through the same groove. Press on the small white cap.
   - Push the pink hip plate onto the shaft, plate straight up, leg straight down. Centre screw from outside.
   - Lead both cables through the hole in the torso floor with enough slack for the leg to swing fully forward and back.
   - Put the plate into its seat on the side of the torso and fix it with two M2x8.
6. **Head.** OLED behind the window, laser behind the "mouth" (remove its protective film), touch sensor under the top.
   Feed the cables through the hole in the torso top. Push the head on, looking ahead. Its centre screw goes in
   through the hole in the head top.
7. **Arms.** Push on hanging straight down, centre screw.
8. Turn every joint by hand, slowly, with the power off: no cable may catch. Plug the battery in last, then close the torso (four M2x8) and
   head (two M2x8).
9. Glue on the heart, face ring, ears and pat button (it covers the head screw).

## 5. Put Momoo's brain in

1. Arduino IDE, Library Manager: install **Adafruit SSD1306**, **Adafruit GFX Library** and **VL53L0X by Pololu**.
2. Open `firmware/MomooPocket/MomooPocket.ino`. Set Tools > PSRAM to **OPI PSRAM**. Upload.
3. On your phone, join Wi-Fi **Momoo**, password **momoo1234**, and open `http://192.168.4.1`.

### What it does by itself

- **Battery:** the phone page shows the charge. Low: it says "I'm hungry", stops practising and its own tricks. Empty: motors off. Nearly flat: it
  switches itself to deep sleep, and wakes when you switch it off and on. Always charge it switched **off**.
- **Heat:** above 75 C inside the chip it rests until it has cooled down. Practising pauses for two minutes after every ten.
- **Nap:** three minutes without company and it lets its motors go. A touch, a sound, somebody in front or a button on the page wakes it.

No fan or heat sink is needed: the camera stays off and the Wi-Fi runs at reduced power.

## 6. Set up (once)

Hold Momoo in your hand, feet free. On the phone page open **Set-up**:

1. **Servos.** Press Test for each. If it moves opposite to what the page says, press Flip. Then use - and + until it
   stands straight.
2. **Tilt sensor.** Standing on a flat table: A. Tipped forward about 30 degrees: B. Then check that "Lean now" follows
   your hand. Walking stays locked until this is done.
3. **Screen.** Turn the face around if it is upside down.
4. **After a fall.** Momoo waits until it lies still, then gets up by itself. If a try fails it tries again, with a
   20-second rest after every five, and asks for help after 30. It kicks and rolls while
   doing that, so give it about 30 cm of free floor. Press *Stay down* when it stands on a table.
5. **Home Wi-Fi and Hub** (optional), for talking and for sending new skills.

**First test of getting up:** on the floor, lay it gently on its front and watch. If a motor jams, smells or gets hot, switch off.

Now try *stand*, *wave*, then *Forward* on the **floor**. Then let it practise: facing a wall, 30-100 cm away.

## If something does not fit

Measure first. Numbers are at the top of `cad/pocket_gen.py`: `TOL` loosens the tight places. Send me the
fit-test result and I can change them for you.

| Problem | Try |
|---|---|
| Restarts when it moves | Battery low or too weak (needs 3 A), thin or long wires, or the 1000 uF capacitor missing or the wrong way round |
| Switches itself off when it gets up, then starts again | The charger board's protection reacts at about 3 A. Stop and ask before you bypass anything |
| "Battery not measured" on the phone page | Check the four 100k resistors at D10 |
| A servo buzzes at rest | Trim it a degree or two; check that the horn is not jammed |
| Falls over while standing | Repeat Set-up steps 1 and 2 |
| Does not get up | Charge the battery; check that the arms and legs swing freely; a hard, not too smooth floor helps |
| Walks on the spot | Dust-free soles, then let it practise on that floor |
| Page does not open | Join the "Momoo" Wi-Fi again and switch mobile data off |
