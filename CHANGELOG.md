# Changelog

## Updates since v1.0.0 - 2026-10-15 (from Mainsail's update list)

**The modular bed in Mainsail and KlipperScreen.** The bed is now a normal
heated bed for Klipper's screens: a **Heater Bed** row with a target box in
Mainsail and in its presets, the bed on KlipperScreen with its number pad,
and `B:` in `M105`. The bed's own stock firmware still does the heating. The
separate "Modular Bed" temperature row is gone - it showed the same.

**Bed zones.** On the bedlet grid camera: tap bedlets, set a temperature and
press **Heat selected** - the chosen bedlets heat and their neighbours are
warmed part-way, as Prusa does around a print area; **Heat all** and **Off**
too, and each bedlet shows its own target. Console:
`SET_BED_ZONES ZONES=1,2,5 S=60` or `ZONES=ALL`. Not while printing: a
print's own area takes over, and the whole bed comes back after it.

**Start-up clock check.** Each tool's clock estimate now settles before the
next tool boots. The occasional "MCU 'dwarf_t3' configured for 56Mhz but
running at 55Mhz" warning at start-up came from that first estimate - the
tools' crystals were always right (56.000 MHz); none showed in the test
restarts after the change. Start-up takes a few seconds longer.

**Bedlet grid page** always loads fresh after an update (browsers re-check
it, and the camera's address is now `/bedlet_grid.html?v=2`); any spelling
of its address works. Its camera is taller now (3:4): in Mainsail's camera
panel on a computer screen the whole page shows without scrolling. A camera
still at v1.0.0's 1:1 is changed; any other shape you chose is kept.

**Parked tools get their tool-change retract back.** In a multi-tool print
the slicer pulls a tool's filament back a little when it parks it (2 mm in
our OrcaSlicer tests) and pushes it back when it picks that tool again - but
not on a tool's first pick in the next print, so each parked tool started
that print short. Now, as stock Prusa firmware does, every tool's extruder
moves are counted, how far each tool is pulled back is remembered at the end
of a print or a cancel, and it is given back on that tool's first extrusion
of the next print.

**Probe waits for the head to settle.** Before every loadcell tap (Z home,
each mesh point, `PROBE`) the head now stands still 0.5 s and the loadcell is
zeroed over 0.15 s, as the original KlipperXL did. Klipper zeroed it the
moment the travel move ended, with the head still shaking: in our test the
first tap at a point read on average 0.021 mm high (up to 0.044 mm), with
the wait 0.007 mm. A 7x6 mesh takes about 24 s longer.

**Installer log open from the start.** The installer page's log window
(now called **Installer log**) is open when the page loads, so you can see
the installer working from the first step.

**Start-up clock check, last tool too.** The same warning could still show
for the last tool to boot ("MCU 'dwarf_t4' configured for 56Mhz but running
at 55Mhz"). Right after a tool connects, Klipper measures its clock from a
few quick samples; one of them sometimes waited behind another tool's
traffic on the shared bus - the more tools already running, the more often
(last 19 start-ups: the first tool never, the last tool 12 times). The other
tools now leave the bus to the connecting tool for that half second. None
showed in the test restarts after the change; start-up takes the same time.

**Small fixes from a code review.**
- `M140 B<n> S<temp>` (one bedlet) now refuses a target above the bed's
  `max_temp` and refuses while the bed isn't running, the same checks the
  whole-bed `M140` already had.
- `SAVE_TOOL_Z_OFFSET TOOL=<n>` without `Z=` refuses when that tool isn't
  the picked one: it read the picked tool's offset and saved it for the
  other tool. Give `Z=` to set a parked tool.
- A tool that doesn't report parked after a park gets its offset and
  loadcell back - it is still on the carriage, and a later `T<n>` ran it
  with neither.
- `XL_PROBE_Z RETRIES=0` is refused (the minimum is 1); with 0 the probe
  always failed.

**Load asks which filament.** As stock Prusa does, a load or autoload stops
once the gears have the filament and asks its type in a pop-up (Mainsail and
KlipperScreen): PLA 215, PETG 230, ASA 260, PC 275, PVB 215, ABS 255,
HIPS 220, PP 240, FLEX 240, PA 285 C - stock's temperatures - or Cancel,
which takes it back out of the gears. It heats to that, then loads and
purges; a tool already heating keeps its temperature and is not asked. Each
tool remembers its type and its unload heats for it; the Unload button on a
tool whose type is not known asks the same question before anything moves.
Before, everything loaded and unloaded at 215 C unless you typed a
temperature - ABS went in at 215. The Load / Unload buttons have no TEMP box
any more; `LOAD_FILAMENT` / `UNLOAD_FILAMENT TOOL=n TEMP=t` in the console
still take one. FLEX stays in the nozzle after loading (stock: no pull-back
for FLEX).

**Load / Unload buttons no longer fall back to T0.** With no TOOL and no
tool picked they refuse and ask for TOOL. Before, they used T0: a 4 typed
into the TEMP box picked T0 and started heating it.

**Tool lock alignment can't drive into the left frame.** Homing X and Y with
no tool on bumps the right edge twice (as stock), then goes back to the
left. Stock goes back at 400 mm/s, trusting the bump; once the two hits
tripped near the front-left corner instead of at the edge, and that run
drove the carriage into the left frame. The way back is now made at homing
speed, stopping at the frame and measuring the width (378-379 mm in our
tests); a short one stops with an error instead. A full home with no tool
on takes about 6 s longer.

**Every print homes Z with its first tool, as stock.** A multi-tool print
now picks the tool it starts with, homes Z and meshes the bed with that
tool's loadcell; the other tools ride on their calibrated offsets from it.
Before, a multi-tool print always homed and meshed with T0, so a print that
started on another tool laid its first layer through that tool's Z offset
from T0. Single-tool prints already homed with their own tool. If you tuned
a tool's multi-tool Z fine-tune on prints that started on that tool, check
its first layer once.

**Z fine-tune per filament type.** While a tool is loaded with a filament
type (the load pop-up's choice), Mainsail's Z offset **Save** stores the
fine-tune for that tool and that type (`z_adjust_t4_abs`, or
`z_adjust_single_t4_abs` in a single-tool print), and it is used whenever
the tool has that type loaded again; a type without its own value uses the
tool's. The console says when a type's value is applied (`T4 Z fine-tune
for ABS: +0.020`). `SET_TOOL_Z_OFFSET` / `SAVE_TOOL_Z_OFFSET` take
`FILAMENT=` (`NONE` = the tool's own value); `GET_TOOL_Z_OFFSETS` lists them.

**Faster tool changes.** Pick and park now run their moves back to back and
stop only where stock Prusa firmware stops: in front of the dock, after the
lock moves and where a dock sensor is read. Before, the head stopped after
every move - 13 times per tool change, now 6. At each of the 3 dock sensor
checks in a tool change the head goes on as soon as the sensor reads right,
as stock does, instead of always waiting 0.3 s; a sensor that doesn't read
right within 0.3 s gets the same wiggle as before. A tool change takes about
2.6 s less (10.5 s -> 7.8 s on average in our tests); the moves themselves
(positions, speeds, motor currents) and every sensor check are unchanged.

**Not for the Prusa XL+.** KlipperXL-Plus is for the original Prusa XL. At
each start Klipper now asks for the XL-CAN board that only an XL+ has (the
same check stock Prusa firmware makes), and so do the installer and the tool
flasher before they flash anything. On an XL+ Klipper stops with a message
and nothing is flashed. On an original XL nothing changes; start-up takes
about half a second longer.

**Side filament sensors: no more false autoload.** The side sensors are read
in turn through a switch, and a reading could be filed under the wrong tool:
the scan took the moment it sent the switch as the moment it happened, and
after a Klipper restart it assumed the switch was in its first position.
When the XLBuddy was busy, or right after a restart, a loaded T3 or T4 could
briefly read "empty" and then "inserted" - and autoload ran on a tool that
was already loaded. Now the XLBuddy reports when the switch really happened,
and the first step sets the switch fully.

**The stock XL screen now works with KlipperXL-Plus.** The XL's own colour
screen and knob look and work like a stock XL's - Prusa's own icons, font,
colours and layout:
- **Home**: Print, Preheat, Filament, Control and Info, with the clock,
  nozzle and bed temperatures, the bedlet grid and the loaded filament.
- **Print**: the files on the Pi, newest first. Before a print starts the
  screen asks, and if the file wants a different filament than a tool has
  loaded it says so, with Back selected.
- **Print screen**: progress and time left, **Tune** (Change, Load and Purge
  Filament, speed, nozzle, bed, fan, Live Z, flow), Pause / Resume and Stop;
  at the end Finished, with **Reprint**.
- **Filament**: Load and Unload per tool, asking the filament type as stock
  does. A change of the same filament keeps the tool's type and its Z
  fine-tune, and the screen follows an autoload when filament is fed into an
  empty tool.
- **Preheat**: a filament type, then one tool or all of them, and Cooldown.
- **Control**: Auto Home, Move Axis, Disable Motors, Pick / Park Tool.
- **Info**: network, versions and sensors.

**First start, setup and calibrations still need Mainsail** (or
KlipperScreen): the installer page, the calibration wizards and settings are
not on the XL's screen - its Settings tile has no page. The knob does
everything; the screen is not used as a touch screen.

The XLBuddy firmware draws the screen, so it needs the new XLBuddy firmware:
after this update Mainsail says the XLBuddy needs it, and the installer page
builds it and takes you through the flash. Until then the screen stays as it
was. Nothing to add to `printer.cfg` - `[xl_display]` is in `xl_base.cfg`
now (a `[xl_display]` you added yourself for the first step does no harm).

**No blob on top of a finished print.** At the end of a print the tool
pulled its filament out of the nozzle (about 17 s) while still just above
the last spot of the print, and the plastic that sequence pushes out first
left a blob on the part. Now, as stock Prusa firmware does on a 5-tool XL,
the head lifts, goes to the back and parks the tool, and nothing is pulled
out; the slicer's small retract is still remembered and given back on that
tool's next print. A cancel still pulls the filament out, as stock does, but
after the 20 mm lift and the move to the back.

**Bed mesh taps come down slower, as stock.** Each mesh point (and `PROBE`)
now comes down to the bed at stock's 70 mm/min (1.17 mm/s). It used Klipper's
default 5 mm/s - about four times stock and the original KlipperXL (1.0 mm/s) -
so the nozzle pressed harder before the loadcell stopped it. Z homing (its
slow taps are 0.5 mm/s) and the tool offsets (1 mm/s) are unchanged. A full
mesh takes about half a minute longer. The installer puts it in each tool's
file.

**A print start homes X and Y once, as stock.** `G28 Z` homed Y and X again
before probing Z even when they were already homed, so every print start
bumped Y and X, picked the tool, then bumped Y and X again. Now Z homes alone
when X and Y are known, as stock's start code does (`G28 XY`, pick the tool,
`G28 Z`). A print starts about 20 s sooner. A plain `G28`, or `G28 Z` with X
or Y not homed, homes them as before.

**The bed soaks before the mesh, as stock ("Absorbing heat").** Stock waits
before probing the bed until its estimate of the bed frame's temperature has
caught up with the bed (`G29 G` in the XL start code). KlipperXL-Plus meshed a
minute or two after the bed reached its temperature, while the bed was still
moving: in our test the middle sank up to 0.08 mm over the next 10 minutes.
Now `START_PRINT` waits the same way after the Z home, with stock's frame
estimate, and Mainsail shows "Absorbing heat" with a percentage. From a cold
bed that is about 3 minutes at 60 C (2.7 in our test) and about 15 at 100 C;
a warm bed waits less, a soaked one not at all. As on stock's screen, where
the Pause button turns into Skip during the wait: **Pause** in Mainsail skips
it and the print goes on to the mesh; **Cancel** ends the print at once.
`XL_ABSORB_HEAT` runs it by hand.

**Cancelling a part no longer stops the printer.** Cancelling one object of a
print (`EXCLUDE_OBJECT`, "cancel object" in Mainsail) could
stop the printer a few layers later with "MCU 'dwarf_t0' shutdown: Timer too
close". The XLBuddy only talked to a tool when the Pi asked it to, one
exchange at a time, and every exchange waited its turn in Klipper's main loop
on the Pi. Skipping a cancelled part can keep that loop busy for about 0.2 s;
in that time no tool was served, the printing tool's send buffer filled up,
and a heater command reached it after its time. Now, the way stock Prusa
firmware runs its tools, the XLBuddy polls the tools by itself: the Pi only
hands it what to send, and the tools' replies are passed on without waiting
for Klipper's main loop. While a tool takes its first clock readings at
start-up, the XLBuddy serves only that tool and starts once the bus is free,
as before. In our tests - a two-part round print with one part cancelled at
layer 4, three times, running on for 29 to 59 layers after the cancel - the
printer did not stop, and the printing tool never waited longer than about
0.05 s for the XLBuddy, also while Klipper was busy for 0.19 s.

It needs the new XLBuddy firmware: after this update Mainsail asks you to
finish it with the installer page, which builds the firmware and takes you
through the flash. Until then the tools are served the old way. To keep the
old way with the new firmware, add `autonomous: False` under
`[serial_bridge]`.

A `[gcode_arcs] resolution` far below Klipper's default (1.0) in your own
`printer.cfg` makes Klipper work much harder on round parts: right after
skipping a cancelled part it plans the next whole arc in one go - with 0.1 mm
pieces about 0.2 s of work on a 125 mm wall. That no longer stops a print,
but it is time the Pi spends on one core.

**Precise homing with stock's corner bumps.** Homing X and Y by running into
the frame can land a motor step or more off from one time to the next. As on
stock Prusa firmware, the head now taps both frames several times after a home,
counts the motor steps and corrects X and Y to the same spot every time. In our
test 35 plain homes were up to 0.65 mm apart in Y; the same homes corrected
landed on the same motor step, every one. A home takes about 8 seconds longer.

The first home after the update learns the corner of your printer (about two
minutes of small taps) and saves it. Like stock it learns it again by itself
when three tries do not agree, or when 6 of the last 10 homes were uncertain.
Stock's `G28` options work too: `G28 C` learns the corner again, `G28 D` does
not learn in this home, `G28 I` homes without the bumps. Stock asks Calibrate /
Skip / Always / Never before it learns again; Klipper cannot wait for an
answer in the middle of a home, so it goes ahead, as stock does when nobody
answers - `XL_HOME_AUTO_CALIBRATE MODE=NEVER` (or `ALWAYS`, `ASK`) sets your
choice. If the bumps fail, the home stops with a message that says what to do.
`XL_HOME_PRECISE ENABLE=0` turns them off until Klipper restarts.

**Measure your docks.** The zero of X and Y now comes from the frames, where
stock has it - on our printer 0.6 mm in X and 1.5 mm in Y from where the old
home put it. The dock positions used until now, also ones you calibrated, can
be that far off, and a tool may not be picked up. **Run CALIBRATION_WIZARDS →
Dock positions for every tool before the first tool pick**, as stock has it in
its own setup. The installer, its page and the wizard menu say so too.

**Homing backs off first, as stock.** Before X and before Y the head moves
3 mm away from the frame, so a home that starts right next to it no longer
bumps it hard.

**"No trigger on stepper_x after full movement" at a home.** It came up when
the head stood at the front edge with no tool on it. The tool lock alignment
now backs off the front edge first (10 mm), as stock.

**Cancelling a part in a multi-tool print.** Klipper keeps one filament total
for all tools while it skips a cancelled part. When another tool came next it
could push or pull a large amount of filament in one move. Each tool now
keeps its own total (`xl_exclude.py`). Tested on a three-tool print with one
part cancelled.

**Prusa's XL+ nozzle wiper on an XL.** If you fitted the wiper (the silicone
pad with the metal joint, left of the bed), the installer asks about it and
every print start uses it with stock's steps: touch the joint with the
loadcell, wipe in a zigzag 0.3 mm below it, cool down 20 C on the joint, then
home Z with the clean nozzle. Without one, answer no and nothing changes.
Your own `_KXL_NOZZLE_CLEAN` macro in `printer.cfg` is left alone.

**Less traffic between the XLBuddy and the tools.** The pauses between their
messages are shorter now; in our test print the line was about a quarter less
busy, which leaves more room when a lot happens at once. The XLBuddy and the
tools have to run the new firmware together - if one of them does not, a
warning in Mainsail names it. Do not print until it is gone.

**A new install did not start (fixed 2026-12-16).** Since the XL screen update
the installer left out the screen's file, and Klipper stopped with "Section
'xl_display' is not a valid config section". Update and run the installer
again.

**The DOCK_CAL button is gone.** It started the typed version of the dock
calibration, next to the one with dialogs in CALIBRATION_WIZARDS. In the
console `DOCK_CALIBRATE` still runs it.

**After this update** Mainsail asks you to finish it with the installer page:
power menu (top right) → **Service Control** → **KlipperXL-Plus-installer** →
start, then open `http://<your Pi>:8099`. This time it

1. builds new firmware and takes you through the XLBuddy flash (USB stick),
2. flashes the tools when you run it again,
3. asks about the nozzle wiper and updates the configs.

Then, **before anything picks a tool** (a full `G28` and every print do):

4. `G28 X Y` in the console - it learns the corner,
5. CALIBRATION_WIZARDS → **Dock positions**, every tool, and Save.

## v1.0.0 - 2026-10-13

The first public release of KlipperXL-Plus: everything
[KlipperXL](https://github.com/racoutlaw/KlipperXL) does, with Klipper
firmware on the tools themselves. See the [README](README.md) for the full
list; the highlights:

**Klipper on every tool.** Each Dwarf runs Klipper firmware (its own heater,
extruder, loadcell, sensors, fan and lights); the XLBuddy's Klipper firmware
is the bridge to them on the printer's RS485 bus; the modular bed keeps its
stock Prusa firmware.

**Install from one SD card.** A Raspberry Pi Imager image (MainsailOS +
KlipperXL-Plus) boots into an installer page in the browser: it builds the
firmware on the Pi, guides the XLBuddy flash with a USB stick, flashes every
tool over the bus (backup first, read back and checked) and writes the
configs for the tools it found. Updates come from Mainsail's update list; a
firmware check at every start says plainly when a board needs new firmware.
The installer also adds the bedlet grid (the bed's 16 zone temperatures) as
a camera in Mainsail.

**Guided calibration wizards** (Macros → CALIBRATION_WIZARDS): loadcell
reference, heater PID, filament sensors, Z alignment, dock positions, tool
offsets, input shaper, pressure advance.

**Like stock Prusa firmware:**
- filament: load / unload / autoload at the front of the bed, autoload into
  the gears, the end of print pulls the filament out of the melt zone and the
  next print gives it back on the tool's first extrusion, cold unload, stock
  `M600` and `M591`
- tool changer: follows a tool taken off or put on by hand, refuses to pick a
  tool that is not in its dock, tool status LEDs in stock's colours, homing
  lines up the tool locks (right edge bump), an X/Y home leaves an unknown Z
  un-homed, pick and park use each dock's own calibrated position
- tool offsets on the pin with stock G425's checks and stock's loadcell touch
  filter
- motor drivers: stock currents, microsteps, chopper and StallGuard pair

**Mainsail:** a filament sensor row for each tool's side and tool sensor;
KlipperScreen Load / Unload, and its Cooldown turns the modular bed off.

Test images before this release: v0.1.0 and v0.1.1 (2026-10-10, not public).
