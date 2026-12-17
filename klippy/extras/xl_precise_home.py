# KlipperXL-Plus - Prusa's corner bumps (precise homing), host side
#
# A plain stall home can land a motor step or more off.  The bumps measure the
# distance to both frames from a known motor phase; with the corner learned
# once (XL_HOME_LEARN) that tells which step the home really landed on.
#
# In use (owner 2026-12-10): [homing_override] calls XL_HOME_REFINE after X and
# Y are homed.  Owner 2026-12-13: "follow stock as close as we can and only
# not follow it when we cant get klipper to follow".  So, as stock 8.0.3
# (homing_corexy.cpp corexy_home_refine, G28.cpp corexy_refine_during_G28):
#  - the zero comes from the frames: X/Y = the home position (X -8 / Y -9,
#    stock X_MIN_POS / Y_MIN_POS = our position_endstop) + the whole motor
#    cycles the bumps counted (the 12/10 "shift" from averaged plain homes is
#    gone - it put this printer 0.61 / 1.49 mm off stock's frame)
#  - saved like stock's config_store, in [save_variables]: the corner
#    (corexy_grid_origin: origin + distance), the last homes' shaky record
#    (precise_homing_instability_history) and the re-learn choice
#    (auto_recalibrate_precise_homing)
#  - 3 tries, home again between them; re-learn when 6 of the last 10 homes
#    were shaky or the 3 tries fail; a re-learn near half a cycle keeps the
#    old phase (origin hysteresis); a failed re-learn clears the corner
#  - G28 C = re-learn now, G28 D = never re-learn in this home, G28 I = no
#    corner bumps (stock's G28 flags)
# Where Klipper cannot follow: stock asks Calibrate / Skip / Always / Never in
# the middle of the home and waits; a Klipper G-code button waits behind the
# running G28, so it is never heard.  So the choice is set beforehand
# (XL_HOME_AUTO_CALIBRATE MODE=ASK|ALWAYS|NEVER, stock's Always / Never) and
# ASK goes ahead as stock does when nobody answers in 60 s: it calibrates.
# Stock's Retry / Abort / Ignore after a failed refine waits too - here the
# home stops with an error and says what each choice is in Klipper.
#   XL_HOME_PRECISE ENABLE=0|1   off / on until Klipper restarts
#
# Tests, none of them changes anything:
#   XL_BUMP_TEST    the bumps alone: step counts and time
#   XL_HOME_LEARN   re-learn the corner now and save it (stock's Homing
#                   Calibration menu item = G28 C)
#   XL_HOME_CHECK   home again and again from different spots and compare the
#                   plain home and the corrected one with the motors' own step
#                   counters, which no home changes
#   XL_STEP_CHECK   do the step counters and the drivers agree?  (the check
#                   above showed motor B 2 steps apart more after each home)
#
# The bumping itself is firmware/xlbuddy/xlplus_corexy.c: one command starts
# the whole series on the XLBuddy and the step counts come back.  This file
# works out the driver settings, the speeds and the limits, all from stock
# 8.0.3 (homing_corexy.cpp, Configuration_XL_adv.h l.938-960).  All distances
# are in motor steps; A = stepper_x = X+Y, B = stepper_y = X-Y, one "cycle" is
# one electrical period of the motor (4 full steps, 64 steps at 16 microsteps,
# 0.8 mm of belt).
#
# Only motor B (stepper_y, back right) turns.  Its stall output is wired to
# the pin the config calls [stepper_x] endstop_pin - the two are crossed on
# the XL (proven 2026-08-14); a normal home moves both motors and cannot tell.
#
# Without the matching XLBuddy firmware this module does nothing.
#
#   [xl_precise_home]
#
# Copyright (C) 2026  Richard Crook
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math

CFG_CMD = "xl_corexy_config step_pin=%u dir_pin=%u diag_pin=%u"
REG_CMD = "xl_corexy_reg idx=%c list=%c spi_oid=%c data=%*s"
START_CMD = ("xl_corexy_start bumps=%c dir=%c max_steps=%u rest=%u ramp=%u"
             " cruise=%u regs=%c")
RL_BEGIN, RL_ARM, RL_DISARM, RL_END = range(4)
MAX_BUMPS = 32

# Stock XL values
HOME_DIFF = 0.2        # mm, axis_home_xy_diff (marlin_stubs/XL)
FLEX_CYCLES = 1        # XY_HOMING_GANTRY_FLEX_CYCLES
TCOOLTHRS = 300        # STALL_THRESHOLD_TMC2130
BUMP_RETRIES = 6       # XY_HOMING_ORIGIN_BUMP_RETRIES
PHASE_TARGET = 1024 - 1024 // 8   # MSCNT both motors are parked at: 45
                       # degrees, both coils on = strongest (zero_phase_mscnt)
LEARN_POINTS = ((1, -3), (-3, -1), (3, 1), (-1, 3), (0, 0))   # cycles off
LEARN_PASSES = 10      # origin_max_passes
LEARN_CI = .5          # origin_min_cycle_ci
CHECK_POINT = (-1, 3)  # corexy_home_refine's second opinion
UNSTABLE = .25 / 2.    # unstable_phase_threshold, one side
HOME_RETRIES = 3       # PRECISE_HOMING_COREXY_RETRIES
HISTORY_WINDOW = 10    # G28.cpp history_window
HISTORY_THRESHOLD = 6  # G28.cpp history_threshold
HISTORY_BITS = 16      # stock keeps it in a uint16
AUTO_MODES = ('ask', 'always', 'never')   # Tristate other / yes / no
# [save_variables] names (stock config_store items)
VAR_ORIGIN = 'xl_home_origin'          # corexy_grid_origin.origin
VAR_DISTANCE = 'xl_home_distance'      # corexy_grid_origin.distance
VAR_HISTORY = 'xl_home_history'        # precise_homing_instability_history
VAR_AUTO = 'xl_home_auto_calibrate'    # auto_recalibrate_precise_homing
T95 = (12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262)
# Where XL_HOME_CHECK homes from (bed area only - the docks start at Y 360)
SPOTS = ((180, 180), (40, 40), (320, 60), (60, 320), (320, 320), (180, 60),
         (60, 180), (250, 250), (120, 300), (300, 120))

def with_fields(fh, reg, val, **fields):
    # A register value with some fields changed; FieldHelper.set_field would
    # also change what Klipper believes is in the driver
    for name, v in fields.items():
        mask = fh.all_fields[reg][name]
        shift = (mask & -mask).bit_length() - 1
        val = (val & ~mask) | ((int(v) << shift) & mask)
    return val

def unstable(c, origin):
    # Too close to half way between two cycles to trust the rounding
    return any(abs(math.fmod(abs(c[i] - origin[i]), 1.) - .5) < UNSTABLE
               for i in (0, 1))

def to_cell(c, origin):
    # cdist_translate: round to whole cycles as seen from the learned origin
    return tuple(int(round(c[i] - origin[i])) + int(round(origin[i]))
                 for i in (0, 1))

def fit_origin(points, anchor):
    # estimate_origin: the fraction of a cycle all points fit best to (stock's
    # 128 x 128 sweep - the two axes do not mix, so one at a time)
    out = []
    for i in (0, 1):
        vals = [c[i] for seq, c in points]
        def cost(d):
            r = [abs(v - math.floor(v) - d) for v in vals]
            return sum(min(x, 1. - x)**2 for x in r)
        best = min((k / 128. for k in range(128)), key=cost)
        rough = vals[0] - anchor[i]
        out.append(round(rough - best) + best)
    return tuple(out)

class XLPreciseHome:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        cf = config.getfloat
        self.offset = cf('origin_offset', 5., minval=3., maxval=8.)
        self.speed = cf('speed', 52., above=20., maxval=80.)
        self.accel = cf('accel', 1250., above=100., maxval=3000.)
        self.bump_current = cf('bump_current', 0.75, above=0., maxval=0.95)
        # Stock holds the locked motor at 0.95 A.  August: 0.95 A over a
        # 60-155 s test tripped the driver's heat warning, 0.75 A did not
        self.hold_current = cf('hold_current', 0.75, above=0., maxval=0.95)
        self.sgt = config.getint('sensitivity', 1, minval=-64, maxval=63)
        self.retreat = (cf('retreat_x', 10.), cf('retreat_y', 12.))
        # The same pins the two [stepper] sections use
        sx, sy = [config.getsection(s) for s in ('stepper_x', 'stepper_y')]
        self.pins = [self._plain_pin(config, sy, 'step_pin'),
                     self._plain_pin(config, sy, 'dir_pin', invert_ok=True),
                     self._plain_pin(config, sx, 'endstop_pin')]
        self.microsteps = sy.getint('microsteps')
        self.mcu = self.printer.lookup_object('mcu')
        self.mcu.register_config_callback(self._build_config)
        # The learned corner, in cycles.  Saved in [save_variables] (read at
        # connect); origin_a / origin_b here only seed it before the first save
        self.origin = (cf('origin_a', None), cf('origin_b', None))
        if None in self.origin:
            self.origin = None
        self.distance = None
        self.history = 0
        self.auto = 'ask'
        self.enabled = config.getboolean('enabled', True)
        self.failed = None            # why the last XL_HOME_REFINE failed
        self.printer.register_event_handler('klippy:connect',
                                            self._load_saved)
        self.busy = False
        self.mscnt_dir = [None, None]
        self.ready = False
        self.bumps = []
        self.done = None
        self.last = {}
        for name in ('XL_BUMP_TEST', 'XL_HOME_LEARN', 'XL_HOME_CHECK',
                     'XL_STEP_CHECK', 'XL_HOME_REFINE', 'XL_HOME_PRECISE',
                     'XL_HOME_AUTO_CALIBRATE', 'XL_HOME_RESULT'):
            self.gcode.register_command(
                name, getattr(self, 'cmd_' + name),
                desc=getattr(self, 'cmd_' + name + '_help'))
    # ---- saved state (stock config_store)
    def _load_saved(self):
        sv = self.printer.lookup_object('save_variables', None)
        if sv is None:
            return
        v = sv.allVariables
        if VAR_ORIGIN in v:
            o = v[VAR_ORIGIN]
            self.origin = tuple(o) if o else None
        if VAR_DISTANCE in v:
            self.distance = v[VAR_DISTANCE]
        self.history = int(v.get(VAR_HISTORY, 0))
        if v.get(VAR_AUTO) in AUTO_MODES:
            self.auto = v[VAR_AUTO]
    def _save(self, name, value):
        if self.printer.lookup_object('save_variables', None) is None:
            return
        # in double quotes: Klipper takes one layer of quotes off, and a word
        # ('always') must still reach SAVE_VARIABLE as a quoted literal
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=%s VALUE="%s"' % (name, repr(value)))
    def _save_origin(self, origin):
        # corexy_grid_origin: origin and origin_to_distance() (stock only logs
        # the distance; saved the same)
        self.origin = tuple(origin) if origin else None
        self.distance = self._origin_to_distance(origin) if origin else None
        self._save(VAR_ORIGIN, list(self.origin) if origin else None)
        self._save(VAR_DISTANCE, self.distance)
    def _origin_to_distance(self, origin):
        # origin_to_distance(B_AXIS, origin): mm from the endstop, diagonal
        cycle = 4 * self.microsteps
        a, b = origin[0] * cycle, origin[1] * cycle
        k = self._steppers()[1].get_step_dist() / math.sqrt(2.)
        return [round((a + b) * k, 4), round((a - b) * k, 4)]
    def _plain_pin(self, config, section, option, invert_ok=False):
        pin = section.get(option)
        name = pin.strip().lstrip('^~! ')
        if ':' in name or ('!' in pin and not invert_ok):
            raise config.error("xl_precise_home: cannot use %s '%s'"
                               % (option, pin))
        return name
    def _build_config(self):
        if self.mcu.try_lookup_command(CFG_CMD) is None:
            logging.info("xl_precise_home: this XLBuddy firmware has no"
                         " xlplus_corexy - off")
            return
        self.mcu.add_config_cmd("xl_corexy_config step_pin=%s dir_pin=%s"
                                " diag_pin=%s" % tuple(self.pins))
        self.reg_cmd = self.mcu.lookup_command(REG_CMD)
        self.start_cmd = self.mcu.lookup_command(START_CMD)
        serial = self.mcu._serial        # as xl_puppies.py
        serial.register_response(self._handle_bump, 'xl_corexy_bump')
        serial.register_response(self._handle_done, 'xl_corexy_done')
        self.ready = True
    # ---- background thread (serialhdl)
    def _handle_bump(self, params):
        self.bumps.append((params['dir'], params['hit'], params['steps']))
    def _handle_done(self, params):
        if self.done is not None:
            self.reactor.async_complete(self.done, params)
    # ---- driver registers
    def _driver(self, name):
        tmc = self.printer.lookup_object('tmc2130 ' + name)
        return tmc, tmc.mcu_tmc, tmc.mcu_tmc.get_fields()
    def _register_lists(self, hold, current, sgt):
        out = []
        def put(lst, drv, reg, val):
            tmc, mt, fh = drv
            addr = mt.name_to_reg[reg] | 0x80
            out.append((lst, mt.tmc_spi.spi.get_oid(),
                        [addr] + [(val >> s) & 0xff for s in (24, 16, 8, 0)]))
        a, b = self._driver('stepper_x'), self._driver('stepper_y')
        regs = {}
        for key, drv in (('a', a), ('b', b)):
            r = drv[2].registers
            regs[key] = {n: r.get(n, 0) for n in (
                'GCONF', 'CHOPCONF', 'COOLCONF', 'IHOLD_IRUN', 'TCOOLTHRS')}
        def currents(drv, key, amps):
            # run = hold, stock's hold multiplier 1.0
            helper = drv[0].get_status.__self__.current_helper
            vsense, irun, ihold = helper._calc_current(amps, amps)
            return (with_fields(drv[2], 'CHOPCONF', regs[key]['CHOPCONF'],
                                vsense=vsense),
                    with_fields(drv[2], 'IHOLD_IRUN', regs[key]['IHOLD_IRUN'],
                                irun=irun, ihold=ihold))
        # The locked motor's current is set once for the whole series
        chop, ihold = currents(a, 'a', hold)
        put(RL_BEGIN, a, 'CHOPCONF', chop)
        put(RL_BEGIN, a, 'IHOLD_IRUN', ihold)
        # tmc_enable_stallguard on both, current + sensitivity on motor B
        chop, ihold = currents(b, 'b', current)
        put(RL_ARM, b, 'CHOPCONF', chop)
        put(RL_ARM, b, 'IHOLD_IRUN', ihold)
        put(RL_ARM, b, 'COOLCONF', with_fields(
            b[2], 'COOLCONF', regs['b']['COOLCONF'], sfilt=0, sgt=sgt))
        put(RL_ARM, a, 'COOLCONF', with_fields(
            a[2], 'COOLCONF', regs['a']['COOLCONF'], sfilt=0))
        for drv, key in ((a, 'a'), (b, 'b')):
            put(RL_ARM, drv, 'TCOOLTHRS', TCOOLTHRS)
            put(RL_ARM, drv, 'GCONF', with_fields(
                drv[2], 'GCONF', regs[key]['GCONF'], en_pwm_mode=0,
                diag1_stall=1, diag1_pushpull=1))
        # ... and everything back to what Klipper had in there
        for drv, key in ((a, 'a'), (b, 'b')):
            for reg in ('GCONF', 'TCOOLTHRS', 'COOLCONF'):
                put(RL_DISARM, drv, reg, regs[key][reg])
        for reg in ('CHOPCONF', 'IHOLD_IRUN'):
            put(RL_DISARM, b, reg, regs['b'][reg])
            put(RL_END, a, reg, regs['a'][reg])
        return out
    # ---- one series on the board
    def _limits(self, step_dist, cell=(0, 0)):
        # Stock's shortest believable and longest allowed travel for a bump to
        # the side and to the front, in steps of motor B, 'cell' cycles away
        # from the usual spot (measure_phase_cycles)
        cycle = 4 * self.microsteps
        expect = int(2. * self.offset / step_dist) + cell[0] * cycle
        eps = int(max(2. * HOME_DIFF * math.sqrt(2.),
                      .5 * cycle * step_dist) / step_dist + cycle + cycle // 2)
        ramp = int(self.speed**2 / (2. * self.accel) * math.sqrt(2.)
                   / step_dist)
        return [(e - eps, e + eps + FLEX_CYCLES * cycle + ramp)
                for e in (expect + cell[1]*cycle, expect - cell[1]*cycle)]
    def run_series(self, count, max_steps, rest=0., hold=None, current=None,
                   sgt=None):
        """count bumps, side first.  Returns [(direction, stalled, steps)],
        seconds on the board.  The head ends where it was."""
        toolhead = self.printer.lookup_object('toolhead')
        stepper = toolhead.get_kinematics().rails[1].get_steppers()[0]
        if not stepper.get_pulse_duration()[1]:
            raise self.printer.command_error(
                "xl_precise_home: stepper_y does not step on both edges")
        step_dist = stepper.get_step_dist()
        freq = self.mcu.seconds_to_clock(1.)
        # The head moves at 45 degrees, so the one turning motor runs at
        # sqrt(2) times the head's speed and acceleration
        msteps = math.sqrt(2.) / step_dist
        ramp = int(.676 * freq * math.sqrt(2. / (self.accel * msteps)))
        cruise = int(freq / (self.speed * msteps))
        regs = self._register_lists(hold or self.hold_current,
                                    current or self.bump_current,
                                    self.sgt if sgt is None else sgt)
        # motor B forward = X+ Y- = the front; stock starts at the side
        first = 1 if stepper.get_dir_inverted()[0] else 0
        self._counters()      # the board has really finished moving
        locks = []
        for name in ('stepper_x', 'stepper_y'):
            m = self._driver(name)[1].mutex
            if m not in locks:
                locks.append(m)
        # Klipper reads the drivers about once a second with two messages; a
        # write of ours between them would give it a wrong answer
        for m in locks:
            m.__enter__()
        try:
            for i, (lst, oid, data) in enumerate(regs):
                self.reg_cmd.send([i, lst, oid, data])
            self.bumps = []
            self.done = self.reactor.completion()
            self.start_cmd.send([count, first, max_steps, int(rest * freq),
                                 ramp, cruise, len(regs)])
            params = self.done.wait(self.reactor.monotonic()
                                    + 5. + count * (1. + rest))
            self.done = None
        finally:
            for m in locks:
                m.__exit__(None, None, None)
        if params is None:
            self.printer.invoke_shutdown(
                "xl_precise_home: no answer from the XLBuddy - the head may"
                " not be where Klipper thinks it is")
            raise self.printer.command_error("xl_precise_home: no answer")
        bumps = [((d ^ first), hit, steps) for d, hit, steps in self.bumps]
        return bumps, params['ticks'] / float(freq)
    def _readback(self):
        # What the two drivers hold now against what Klipper last set, their
        # phase counters and the heat warning
        res = {}
        for name in ('stepper_x', 'stepper_y'):
            tmc, mt, fh = self._driver(name)
            for reg in ('GCONF', 'CHOPCONF'):
                if mt.get_register(reg) != fh.registers.get(reg, 0):
                    raise self.printer.command_error(
                        "xl_precise_home: %s %s was not put back - restart"
                        " the firmware before moving" % (name, reg))
            st = mt.get_register('DRV_STATUS')
            res[name] = (mt.get_register('MSCNT') & 0x3ff,
                         fh.get_field('otpw', st, 'DRV_STATUS'))
        return res
    # ---- moving in whole motor steps
    def _steppers(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        return [r.get_steppers()[0] for r in kin.rails[:2]]
    def _counters(self):
        # The motors' step counters on the board.  A home sets a new position
        # but never these.  Between homes nothing else changes their meaning
        # as long as no step is lost and the motors stay on
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        toolhead.flush_step_generation()
        host = [s.get_mcu_position() for s in self._steppers()]
        # wait_moves() returns when the move's time is up, but with the input
        # shaper on the last steps come a little later.  2026-12-10: the bumps
        # started on top of them and turned the direction pin under 1-2 steps
        # - 2 to 4 steps off after every home.  So ask the board itself
        for n in range(50):
            board = [self._board_count(s) for s in self._steppers()]
            if board == host:
                return host
            self.reactor.pause(self.reactor.monotonic() + .01)
        raise self.printer.command_error(
            "xl_precise_home: the board did %s steps, Klipper counts %s"
            % (board, host))
    def _board_count(self, stepper):
        if self.mcu.is_fileoutput():
            return stepper.get_mcu_position()
        n = stepper._get_position_cmd.send([stepper.get_oid()])['pos']
        return -n if stepper.get_dir_inverted()[0] else n
    def _step_motors(self, a, b):
        # Turn motor A and B by whole steps and make sure that is what they did
        if not a and not b:
            return
        toolhead = self.printer.lookup_object('toolhead')
        dist = self._steppers()[1].get_step_dist()
        start = self._counters()
        pos = toolhead.get_position()
        toolhead.manual_move([pos[0] + .5 * (a + b) * dist,
                              pos[1] + .5 * (a - b) * dist, None], self.speed)
        now = self._counters()
        if [now[0] - start[0], now[1] - start[1]] != [a, b]:
            raise self.printer.command_error(
                "xl_precise_home: asked for %s steps, got %s" % (
                    (a, b), (now[0] - start[0], now[1] - start[1])))
    def _mscnt(self, i):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.dwell(.05)
        toolhead.wait_moves()
        name = ('stepper_x', 'stepper_y')[i]
        return self._driver(name)[1].get_register('MSCNT') & 0x3ff
    def _learn_dirs(self):
        # Which way each driver's phase counter runs when its motor goes
        # forward (8 steps forward, read it)
        for i in (0, 1):
            if self.mscnt_dir[i] is not None:
                continue
            before = self._mscnt(i)
            self._step_motors(*((8, 0), (0, 8))[i])
            diff = (self._mscnt(i) - before + 512) % 1024 - 512
            if abs(diff) != 8 * (256 // self.microsteps):
                raise self.printer.command_error(
                    "xl_precise_home: motor %s phase moved %d for 8 steps"
                    % ('AB'[i], diff))
            self.mscnt_dir[i] = 1 if diff > 0 else -1
    def _apart(self):
        # Steps the board counted minus steps the driver made, within a cycle
        per_step = 256 // self.microsteps
        phase = [self._mscnt(i) for i in (0, 1)]
        count = self._counters()
        return [(count[i] - phase[i] * self.mscnt_dir[i] / float(per_step))
                % (4 * self.microsteps) for i in (0, 1)]
    def _align(self):
        # corexy_rehome_and_phase: turn both motors, always away from the
        # frames, to the same point of their electrical period
        per_step = 256 // self.microsteps
        self._learn_dirs()
        move = []
        for i in (0, 1):
            left = (PHASE_TARGET - self._mscnt(i)) * self.mscnt_dir[i] % 1024
            move.append((left + per_step // 2) // per_step)
        self._step_motors(*move)
        for i in (0, 1):
            off = (self._mscnt(i) - PHASE_TARGET + 512) % 1024 - 512
            if abs(off) > per_step // 2:
                raise self.printer.command_error(
                    "xl_precise_home: motor %s did not line up (%d)"
                    % ('AB'[i], off))
    # ---- measuring
    def measure(self, cell=(0, 0)):
        """measure_phase_cycles: bump until two tries in a row agree, at
        least three tries.  Returns the spot in cycles (A, B), the tries"""
        dist = self._steppers()[1].get_step_dist()
        cycle = 4 * self.microsteps
        limits = self._limits(dist, cell)
        most = max(l[1] for l in limits)
        tries = []
        count, retries = 3, 0
        while 1:
            bumps, secs = self.run_series(2 * count, most)
            if any(not hit for front, hit, steps in bumps):
                raise self.printer.command_error(
                    "xl_precise_home: never felt the frame: %s" % (bumps,))
            for side, front in zip(bumps[::2], bumps[1::2]):
                t = (side[2], front[2])
                if any(t[i] < limits[i][0] for i in (0, 1)):
                    retries += 1      # felt something too early - try again
                    continue
                tries.append(t)
            if len(tries) >= 3:
                (s1, f1), (s2, f2) = tries[-2:]
                if abs(s1 - s2) < cycle // 2 and abs(f1 - f2) < cycle // 2:
                    break
                retries += 1
            if retries > BUMP_RETRIES:
                raise self.printer.command_error(
                    "xl_precise_home: the bumps do not agree: %s" % (tries,))
            count = max(1, 3 - len(tries))
        side, front = (s1 + s2) / 2., (f1 + f2) / 2.
        a = (side + front) / 2.
        return (a / cycle, (side - a) / cycle), tries
    def _goto_cell(self, cell, at):
        # Whole cycles, so the motors stay lined up
        cycle = 4 * self.microsteps
        self._step_motors(*[(cell[i] - at[i]) * cycle for i in (0, 1)])
        return cell
    def learn(self, say):
        """measure_origin_multipoint, standing lined up at the usual spot"""
        n = len(LEARN_POINTS)
        points, at = [], (0, 0)
        for done in range(1, LEARN_PASSES + 1):
            for seq in LEARN_POINTS:
                at = self._goto_cell(seq, at)
                points.append((seq, self.measure(seq)[0]))
            say("pass %d: %s" % (done, "  ".join(
                "%.2f/%.2f" % (c[0] - s[0], c[1] - s[1])
                for s, c in points[-n:])))
            if done < 2:
                continue
            worst = 0.
            for k in range(n):
                for i in (0, 1):
                    v = [points[j * n + k][1][i] for j in range(done)]
                    if max(v) - min(v) >= 1.:
                        raise self.printer.command_error(
                            "xl_precise_home: spot %s moved a whole cycle -"
                            " a motor skipped" % (LEARN_POINTS[k],))
                    mean = sum(v) / done
                    dev = math.sqrt(sum((x - mean)**2 for x in v) / (done - 1))
                    worst = max(worst,
                                2. * T95[done - 2] * dev / math.sqrt(done))
            if worst < LEARN_CI:
                break
        else:
            raise self.printer.command_error(
                "xl_precise_home: did not settle in %d passes" % LEARN_PASSES)
        origin = fit_origin(points, LEARN_POINTS[0])
        o_int = [int(round(o)) for o in origin]
        shaky = 0
        for seq, c in points:
            cell = to_cell(c, origin)
            if [cell[i] - seq[i] for i in (0, 1)] != o_int:
                raise self.printer.command_error(
                    "xl_precise_home: spot %s does not fit the others"
                    % (seq,))
            shaky += unstable(c, origin)
        self._goto_cell((0, 0), at)
        origin = list(origin)
        # origin hysteresis (corexy_home_refine, force mode): a new phase near
        # half a cycle keeps the previous calibration's phase, so the zero
        # does not jump a cycle; a phase that moved too far ignores it
        prev = self.origin
        if prev is not None and all(
                abs((origin[i] - prev[i]) - round(origin[i] - prev[i]))
                < UNSTABLE * 2 for i in (0, 1)):
            for i in (0, 1):
                frac = origin[i] - math.floor(origin[i])
                if abs(frac - .5) < UNSTABLE:
                    origin[i] = prev[i] + round(origin[i] - prev[i])
                    say("corner hysteresis: %s kept the old phase" % 'AB'[i])
        return tuple(origin), done, shaky
    def refine(self):
        """corexy_home_refine, standing lined up at the usual spot: the cell
        the head really is in, or None when the second spot disagrees"""
        c = self.measure()[0]
        cell = to_cell(c, self.origin)
        at = self._goto_cell(CHECK_POINT, (0, 0))
        c2 = self.measure(CHECK_POINT)[0]
        cell2 = to_cell(c2, self.origin)
        self._goto_cell((0, 0), at)
        agree = all(cell2[i] - CHECK_POINT[i] == cell[i] for i in (0, 1))
        shaky = unstable(c, self.origin) and unstable(c2, self.origin)
        return cell, agree, shaky, c, c2
    # ---- commands
    def _check_ready(self, gcmd, need_z=False):
        if not self.ready:
            raise gcmd.error("This XLBuddy firmware has no corner bumps yet")
        now = self.reactor.monotonic()
        stats = self.printer.lookup_object('print_stats', None)
        if stats and stats.get_status(now)['state'] in ('printing', 'paused'):
            raise gcmd.error("Not during a print")
        st = self.printer.lookup_object('toolhead').get_status(now)
        if 'x' not in st['homed_axes'] or 'y' not in st['homed_axes']:
            raise gcmd.error("Home X and Y first (G28 X Y)")
        if 'z' in st['homed_axes']:
            if st['position'].z < 5.:
                raise gcmd.error("Raise Z to 5 mm or more first")
        elif need_z:
            raise gcmd.error("Home everything first (G28) - with Z unknown"
                             " every home lowers the bed another 10 mm")
    def _corner(self):
        # Where a plain home says the two frames are
        rails = self.printer.lookup_object(
            'toolhead').get_kinematics().rails[:2]
        return [r.get_homing_info().position_endstop for r in rails]
    def _go_to_spot(self):
        corner = self._corner()
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.manual_move([corner[0] + self.offset,
                              corner[1] + self.offset, None], self.speed)
        toolhead.wait_moves()
    def _retreat(self):
        self.printer.lookup_object('toolhead').manual_move(
            [self.retreat[0], self.retreat[1], None], self.speed)
    cmd_XL_HOME_LEARN_help = ("Re-learn the homing corner now and save it"
                              " (stock Homing Calibration = G28 C)")
    def cmd_XL_HOME_LEARN(self, gcmd):
        self._check_ready(gcmd)
        self.gcode.run_script_from_command("G28 X Y C")
    cmd_XL_HOME_CHECK_help = ("Home from different spots and compare the plain"
                              " home with the corrected one; changes nothing")
    def cmd_XL_HOME_CHECK(self, gcmd):
        self._check_ready(gcmd, need_z=True)
        if self.origin is None:
            raise gcmd.error("Run XL_HOME_LEARN first")
        homes = gcmd.get_int('HOMES', 10, minval=2, maxval=50)
        toolhead = self.printer.lookup_object('toolhead')
        dist = self._steppers()[1].get_step_dist()
        cycle = 4 * self.microsteps
        plain, fixed = [], []
        wrong = shaky = 0
        for n in range(homes):
            spot = SPOTS[n % len(SPOTS)]
            toolhead.manual_move([spot[0], spot[1], None], 150.)
            self.busy = True           # the plain home, uncorrected
            try:
                self.gcode.run_script_from_command("G28 X Y")
            finally:
                self.busy = False
            t0 = self.reactor.monotonic()
            self._go_to_spot()
            try:
                self._align()
                cell, agree, weak, c, c2 = self.refine()
                count = self._counters()
                pos = toolhead.get_position()
                self._readback()
            finally:
                self._retreat()
            secs = self.reactor.monotonic() - t0
            # Step counter minus position = where this home put its zero
            zero = [count[0] - (pos[0] + pos[1]) / dist,
                    count[1] - (pos[0] - pos[1]) / dist]
            plain.append(zero)
            shaky += weak
            text = "home %d from X%d Y%d: " % ((n + 1,) + spot)
            if agree:
                # corexy_home_refine: position = frames + whole cycles
                fixed.append([count[i] - cell[i] * cycle for i in (0, 1)])
                text += "cell %d,%d%s" % (cell + (" shaky" if weak else "",))
            else:
                wrong += 1
                text += "REJECTED, the two spots disagree"
            text += ", plain %+.0f/%+.0f" % tuple(
                zero[i] - plain[0][i] for i in (0, 1))
            if agree:
                text += ", corrected %+d/%+d steps" % tuple(
                    fixed[-1][i] - fixed[0][i] for i in (0, 1))
            gcmd.respond_info(text + " (%.1f s)" % (secs,))
            logging.info("xl_precise_home: home %d spot=%s c=%s c2=%s cell=%s"
                         " agree=%s count=%s pos=%s", n + 1, spot, c, c2, cell,
                         agree, count, pos[:2])
        def spread(zeros):
            # A/B steps -> how far apart the homes put X and Y, in mm
            xy = [((a + b) / 2. * dist, (a - b) / 2. * dist) for a, b in zeros]
            return tuple(max(v) - min(v) for v in zip(*xy))
        lines = ["%d homes, %d rejected, %d shaky" % (homes, wrong, shaky),
                 "plain home:     X within %.3f mm, Y within %.3f mm"
                 % spread(plain)]
        if fixed:
            lines.append("corrected home: X within %.3f mm, Y within %.3f mm"
                         % spread(fixed))
        gcmd.respond_info("\n".join(lines))
    cmd_XL_HOME_PRECISE_help = "Corrected homing on or off: ENABLE=0|1"
    def cmd_XL_HOME_PRECISE(self, gcmd):
        self.enabled = bool(gcmd.get_int('ENABLE', int(self.enabled)))
        gcmd.respond_info("Corrected homing is %s%s" % (
            "on" if self.enabled else "off",
            "" if self.ready and self.origin else
            " - the corner is not learned yet: the next home learns it"))
    cmd_XL_HOME_AUTO_CALIBRATE_help = (
        "Stock's Always / Never answer for re-learning the homing corner:"
        " MODE=ASK|ALWAYS|NEVER")
    def cmd_XL_HOME_AUTO_CALIBRATE(self, gcmd):
        mode = gcmd.get('MODE', None)
        if mode is not None:
            mode = mode.lower()
            if mode not in AUTO_MODES:
                raise gcmd.error("MODE must be ASK, ALWAYS or NEVER")
            self.auto = mode
            self._save(VAR_AUTO, mode)
        gcmd.respond_info("Re-learning the homing corner when needed: %s" % {
            'ask': "ASK (Klipper cannot ask in the middle of a home, so it"
                   " re-learns, as stock when nobody answers)",
            'always': "ALWAYS", 'never': "NEVER"}[self.auto])
    cmd_XL_HOME_RESULT_help = ("Called by G28 after the homing settings are"
                               " back: stops it if the corner bumps failed")
    def cmd_XL_HOME_RESULT(self, gcmd):
        why, self.failed = self.failed, None
        if why:
            self.gcode.run_script_from_command(
                "SET_KINEMATIC_POSITION CLEAR_HOMED=xy")
            raise gcmd.error(why)
    cmd_XL_HOME_REFINE_help = ("Correct the X/Y home with stock's corner bumps"
                               " (called by G28): [FORCE=1] [CAN_CALIBRATE=0]")
    def cmd_XL_HOME_REFINE(self, gcmd):
        """G28.cpp corexy_refine_during_G28_once"""
        self.failed = None
        if not self.ready or not self.enabled or self.busy:
            return
        toolhead = self.printer.lookup_object('toolhead')
        homed = toolhead.get_status(self.reactor.monotonic())['homed_axes']
        if 'x' not in homed or 'y' not in homed:
            return
        can_cal = bool(gcmd.get_int('CAN_CALIBRATE', 1))
        force = bool(gcmd.get_int('FORCE', 0))
        t0 = self.reactor.monotonic()
        why = ""
        self.busy = True
        try:
            if force or self.origin is None:
                # calibration is required: do not even try to refine
                result, why = self._calibrate_during_home(gcmd, t0, can_cal,
                                                          force)
            else:
                result = None
                for attempt in range(HOME_RETRIES):
                    if attempt:
                        # stock: not again on the same spot - home again
                        gcmd.respond_info("Corner bumps: %s - homing again"
                                          % why)
                        self._rehome()
                    ok, shaky, why = self._try_refine(gcmd, t0, attempt)
                    if not ok:
                        continue
                    # record whether this home was shaky (stable or not)
                    self.history = (((self.history << 1) | int(shaky))
                                    & ((1 << HISTORY_BITS) - 1))
                    self._save(VAR_HISTORY, self.history)
                    recent = bin(self.history
                                 & ((1 << HISTORY_WINDOW) - 1)).count('1')
                    if can_cal and recent >= HISTORY_THRESHOLD:
                        gcmd.respond_info(
                            "Corner bumps: %d of the last %d homes were shaky"
                            % (recent, HISTORY_WINDOW))
                        break         # -> calibration
                    result = 'success'
                    break
                if result is None:
                    # retries used up or too often shaky: calibrate
                    result, why = self._calibrate_during_home(gcmd, t0, can_cal,
                                                              False)
        finally:
            self.busy = False
        if result == 'from_menu':
            self.failed = ("The homing corner needs learning, but this home"
                           " may not learn it (G28 D).  Stock: run Homing"
                           " Calibration.  Here: XL_HOME_LEARN, or G28 C")
        elif result != 'success':
            self.failed = (
                "Corner bumps failed (%s).  Stock stops here and asks Retry /"
                " Abort / Ignore; Klipper cannot wait for an answer during a"
                " home, so X/Y are left un-homed.  Retry: G28.  Ignore: "
                "XL_HOME_PRECISE ENABLE=0, then G28 (a plain home until Klipper"
                " restarts)." % (why or "no reason",))
            logging.warning("xl_precise_home: %s", self.failed)
    def _rehome(self):
        # corexy_rehome_xy: X and Y again, stock homeaxis() 3 mm off first
        self.gcode.run_script_from_command(
            "XL_HOME_MOVE_BACK AXIS=Y\n"
            "G28 Y0\nG90\nG1 Y12 F3000\nM400\n"
            "XL_HOME_MOVE_BACK AXIS=X\n"
            "G28 X0\nG90\nG1 X10 F3000\nM400")
    def _try_refine(self, gcmd, t0, attempt):
        """corexy_home_refine(disallow): (ok, shaky, why)"""
        self._go_to_spot()
        try:
            self._align()
            cell, agree, shaky, c, c2 = self.refine()
        except self.printer.command_error as e:
            if self.printer.is_shutdown():
                raise
            self._retreat()
            return False, False, str(e).replace("xl_precise_home: ", "")
        if not agree:
            logging.info("xl_precise_home: disagree try=%d c=%s c2=%s",
                         attempt + 1, c, c2)
            self._retreat()
            return False, False, "the two spots disagree"
        self._apply(cell, gcmd, t0, attempt, shaky, c, c2)
        self._retreat()
        return True, shaky, ""
    def _calibrate_during_home(self, gcmd, t0, can_cal, force):
        """G28.cpp corexy_calibrate_homing_during_G28"""
        if not can_cal:
            return 'from_menu', ""
        approved = 'always' if force else self.auto
        if approved == 'ask':
            gcmd.respond_info(
                "Homing calibration needed.  Stock asks Calibrate / Skip /"
                " Always / Never here and calibrates when nobody answers in"
                " 60 s; Klipper cannot wait for an answer during a home, so"
                " it calibrates now.  For next time: XL_HOME_AUTO_CALIBRATE"
                " MODE=ALWAYS or MODE=NEVER")
            approved = 'always'
        # a clean slate either way, so it does not ask again right away
        self.history = 0
        self._save(VAR_HISTORY, 0)
        if approved == 'never':
            # stock: the user's choice, at his own risk - home as it is
            gcmd.respond_info("Homing calibration skipped (NEVER)")
            return 'success', ""
        gcmd.respond_info("Recalibrating home. Printer may vibrate and be"
                          " noisier.")
        why = ""
        for attempt in range(HOME_RETRIES):    # corexy_calibrate_origin_
            if attempt:                        # with_retries: home again
                self._rehome()
            self._go_to_spot()
            try:
                self._align()
                origin, passes, shaky = self.learn(gcmd.respond_info)
                self._save_origin(origin)
                gcmd.respond_info("Corner learned: A %.3f B %.3f (%d passes,"
                                  " %d shaky)" % (origin[0], origin[1],
                                                  passes, shaky))
                cell, agree, weak, c, c2 = self.refine()
            except self.printer.command_error as e:
                if self.printer.is_shutdown():
                    raise
                why = str(e).replace("xl_precise_home: ", "")
                self._retreat()
                continue
            if not agree:
                why = "the two spots disagree"
                self._retreat()
                continue
            self._apply(cell, gcmd, t0, attempt, weak, c, c2)
            self._retreat()
            return 'success', ""
        # a re-learn that failed: the old corner is known bad - clear it
        self._save_origin(None)
        return 'refine_fail', why
    def _apply(self, cell, gcmd, t0, attempt, shaky, c, c2):
        """corexy_home_refine: the head stands lined up at the spot; its X/Y
        = the home position (stock base_home_pos = X/Y_MIN_POS, here the
        rails' position_endstop) + the whole cycles the bumps counted"""
        toolhead = self.printer.lookup_object('toolhead')
        dist = self._steppers()[1].get_step_dist()
        count = self._counters()
        cycle = 4 * self.microsteps
        a, b = cell[0] * cycle, cell[1] * cycle
        corner = self._corner()
        new = (corner[0] + (a + b) / 2. * dist, corner[1] + (a - b) / 2. * dist)
        pos = toolhead.get_position()
        off = [new[i] - pos[i] for i in (0, 1)]
        logging.info("xl_precise_home: refined try=%d cell=%s c=%s c2=%s"
                     " shaky=%s off=%.4f,%.4f zero=%d,%d %.1fs", attempt + 1,
                     cell, c, c2, shaky, off[0], off[1], count[0] - a,
                     count[1] - b, self.reactor.monotonic() - t0)
        pos[0], pos[1] = new
        toolhead.set_position(pos)
        gcmd.respond_info("Home corrected: X %+.3f Y %+.3f mm%s" % (
            off[0], off[1], " (shaky)" if shaky else ""))
    cmd_XL_STEP_CHECK_help = ("Which kind of move makes the step counters and"
                              " the motor drivers disagree; changes nothing")
    def cmd_XL_STEP_CHECK(self, gcmd):
        self._check_ready(gcmd, need_z=True)
        times = gcmd.get_int('TIMES', 5, minval=1, maxval=20)
        toolhead = self.printer.lookup_object('toolhead')
        dist = self._steppers()[1].get_step_dist()
        half = 2 * self.microsteps
        def go(x, y, speed):
            toolhead.manual_move([x, y, None], speed)
        def bed():
            for x, y in SPOTS:
                go(x, y, 150.)
                toolhead.wait_moves()
        def flow():
            for x, y in SPOTS:
                go(x, y, 150.)
        def back_forth(sx, sy):
            for k in range(10):
                go(180. + 5. * sx, 180. + 5. * sy, 100.)
                go(180., 180., 100.)
        def bumps():
            self._go_to_spot()
            most = max(l[1] for l in self._limits(dist))
            try:
                self.run_series(6, most)
            finally:
                self._retreat()
        script = self.gcode.run_script_from_command
        parts = (("bed moves, stopping at each", bed),
                 ("bed moves, no stops", flow),
                 ("motor A back and forth", lambda: back_forth(1, 1)),
                 ("motor B back and forth", lambda: back_forth(1, -1)),
                 ("home Y", lambda: script("G28 Y")),
                 ("home X", lambda: script("G28 X")),
                 ("corner bumps", bumps))
        go(180., 180., 150.)
        self._learn_dirs()
        for name, func in parts:
            go(180., 180., 150.)
            last = self._apart()
            each = []
            for n in range(times):
                func()
                now = self._apart()
                each.append([(now[i] - last[i] + half) % (2 * half) - half
                             for i in (0, 1)])
                last = now
            text = "%s: A %s, B %s" % ((name,) + tuple(
                " ".join("%+g" % e[i] if e[i] else "0" for e in each)
                for i in (0, 1)))
            logging.info("xl_precise_home: step check %s", text)
            gcmd.respond_info(text)
        go(180., 180., 150.)
    cmd_XL_BUMP_TEST_help = ("Stock's corner bumps, run on the XLBuddy: shows"
                             " the step counts, changes nothing")
    def cmd_XL_BUMP_TEST(self, gcmd):
        self._check_ready(gcmd)
        tries = gcmd.get_int('TRIES', 3, minval=1, maxval=MAX_BUMPS // 2)
        runs = gcmd.get_int('RUNS', 1, minval=1, maxval=20)
        rest = gcmd.get_float('REST', 0., minval=0., maxval=1000.) / 1000.
        hold = gcmd.get_float('HOLD', self.hold_current, above=0., maxval=.95)
        cur = gcmd.get_float('CURRENT', self.bump_current, above=0., maxval=.95)
        sgt = gcmd.get_int('SGT', self.sgt, minval=-64, maxval=63)
        dist = self._steppers()[1].get_step_dist()
        limits = self._limits(dist)
        most = max(l[1] for l in limits)
        self._go_to_spot()
        every = [[], []]
        bad = 0
        try:
            for run in range(runs):
                before = self._readback()
                t0 = self.reactor.monotonic()
                bumps, secs = self.run_series(2 * tries, most, rest, hold,
                                              cur, sgt)
                wall = self.reactor.monotonic() - t0
                after = self._readback()
                text = []
                for front, hit, steps in bumps:
                    ok = hit and steps >= limits[front][0]
                    bad += not ok
                    if ok:
                        every[front].append(steps)
                    text.append("%s %d%s" % (
                        "front" if front else "side", steps, "" if ok else
                        " (early)" if hit else " (NEVER STALLED)"))
                gcmd.respond_info("%s\n%d bumps in %.2f s on the board"
                                  " (%.2f s in all)" % (
                                      ", ".join(text), len(bumps), secs, wall))
                logging.info("xl_precise_home: rest=%.3f hold=%.2f cur=%.2f"
                             " sgt=%d bumps=%s board=%.3f all=%.3f drv=%s->%s",
                             rest, hold, cur, sgt, bumps, secs, wall, before,
                             after)
                if any(after[n][0] != before[n][0] for n in before):
                    raise gcmd.error("The motors did not come back to the same"
                                     " step: %s -> %s" % (before, after))
                if any(a[1] for a in after.values()):
                    gcmd.respond_info("WARNING: a motor driver reports it is"
                                      " getting hot - let it cool")
                if len(bumps) < 2 * tries:
                    break
        finally:
            self._retreat()
        out = []
        for name, vals in zip(("side", "front"), every):
            if vals:
                spread = max(vals) - min(vals)
                out.append("%s %d-%d (spread %d steps, %.3f mm)" % (
                    name, min(vals), max(vals), spread, spread * dist))
        self.last = {'side': list(every[0]), 'front': list(every[1]),
                     'bad': bad}
        gcmd.respond_info("%s\nallowed %d to %d steps, %d bad" % (
            "\n".join(out) or "no good bumps", limits[0][0], most, bad))
    def get_status(self, eventtime):
        return dict(self.last, ready=self.ready, origin=self.origin,
                    distance=self.distance, enabled=self.enabled,
                    auto_calibrate=self.auto,
                    shaky_recent=bin(self.history & ((1 << HISTORY_WINDOW)
                                                     - 1)).count('1'))

def load_config(config):
    return XLPreciseHome(config)
