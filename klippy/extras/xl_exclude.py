# KlipperXL-Plus - EXCLUDE_OBJECT that is safe in a multi-tool print
#
# Klipper's exclude_object.py (stock; upstream master identical on 2026-11-30)
# keeps ONE set of "how far has E gone / where was it last" numbers
# (max_position_extruded / _excluded, last_position_extruded / _excluded,
# in_excluded_region, extruder_adj) for the whole printer.  But every extruder
# has its own E total: ACTIVATE_EXTRUDER puts the toolhead's E back to that
# extruder's own last position and gcode_move re-reads it.  When an excluded
# object ends, _move_from_excluded_region subtracts those numbers to undo the
# retraction difference (extruder_adj) - in a multi-tool print they come from
# DIFFERENT tools, and the difference of two tools' E totals is added to the
# next move.
#
# Seen 2026-11-30: T1's only part excluded on layer 3; on layer 5, leaving
# T1's skipped part, the next travel move (G1 X Y, no E) became a 70+ mm
# extrusion -> "Move exceeds maximum extrusion (40.055mm^2 vs 4.000mm^2)" and
# the print stopped.  An offline replay of the sliced file through the stock
# code gave extruder_adj -72 mm there; a positive one would have pulled the
# filament back silently instead.
#
# Fix: each extruder gets its own set of those numbers, swapped in around
# every move, so the correction only ever compares a tool with itself - what
# the stock code does on a one-extruder printer (where this changes nothing).
# Stock Klipper files are not edited.  If exclude_object's internals are not
# what this was written against, nothing is patched and Mainsail says so.
#
#   [xl_exclude]
#
# Copyright (C) 2026  Richard Crook
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

# the stock attributes that hold one tool's exclude state
PER_TOOL = ('in_excluded_region', 'extruder_adj',
            'max_position_extruded', 'max_position_excluded',
            'last_position_extruded', 'last_position_excluded')
# what the stock code must still read, for the swap to mean the same thing
EXPECT = {
    '_move_from_excluded_region': ('extruder_adj', 'max_position_excluded',
                                   'last_position_excluded',
                                   'max_position_extruded',
                                   'last_position_extruded'),
    '_normal_move': ('max_position_extruded', 'last_position_extruded',
                     'last_position_excluded', 'extruder_adj',
                     'last_position'),
    '_ignore_move': ('max_position_excluded', 'last_position_excluded',
                     'last_position_extruded', 'last_position'),
    'move': ('in_excluded_region',),
    '_register_transform': ('next_transform', 'max_position_extruded',
                            'max_position_excluded', 'extruder_adj',
                            'last_position'),
}


def check_stock(cls):
    """'' if exclude_object.ExcludeObject is what this was written for,
    else what differs."""
    for meth, names in sorted(EXPECT.items()):
        f = getattr(cls, meth, None)
        code = getattr(f, '__code__', None)
        if code is None:
            return "ExcludeObject.%s is missing" % (meth,)
        missing = [n for n in names if n not in code.co_names]
        if missing:
            return "ExcludeObject.%s no longer uses %s" % (
                meth, ", ".join(missing))
    return ''


def per_tool(eo, extruder_name):
    """Give an ExcludeObject instance per-extruder state.  extruder_name()
    returns the active extruder's name.  Must run before the transform is
    registered (gcode_move keeps the bound move it is given)."""
    state = {}
    orig_move = eo.move
    orig_register = eo._register_transform

    def register_transform():
        was = eo.next_transform
        orig_register()
        if was is None and eo.next_transform is not None:
            state.clear()          # loaded for a new print: every tool fresh

    def move(newpos, speed):
        name = extruder_name()
        st = state.get(name)
        if st is None:
            # this tool's first move since the transform was loaded: its
            # history starts here, where gcode_move says it is (re-read at
            # ACTIVATE_EXTRUDER) - nothing excluded, nothing to correct
            pos = list(eo.last_position)
            st = state[name] = {
                'in_excluded_region': False, 'extruder_adj': 0.,
                'max_position_extruded': pos[3],
                'max_position_excluded': pos[3],
                'last_position_extruded': list(pos),
                'last_position_excluded': list(pos)}
        for k in PER_TOOL:
            setattr(eo, k, st[k])
        try:
            orig_move(newpos, speed)
        finally:
            # the two lists are updated in place; the rest are re-bound
            for k in PER_TOOL:
                st[k] = getattr(eo, k)

    eo._register_transform = register_transform
    eo.move = move
    return state


class XLExclude:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.applied = False
        self.problem = ''
        self.printer.register_event_handler("klippy:connect", self._connect)

    def _connect(self):
        eo = self.printer.lookup_object('exclude_object', None)
        if eo is None:
            logging.info("xl_exclude: no [exclude_object] - nothing to do")
            return
        self.problem = check_stock(type(eo))
        if not self.problem and eo.next_transform is not None:
            self.problem = "the exclude transform was already loaded"
        if self.problem:
            logging.error("xl_exclude: NOT applied - %s", self.problem)
            self.printer.lookup_object('configfile').runtime_warning(
                "KlipperXL-Plus: the multi-tool fix for EXCLUDE_OBJECT could"
                " not be applied (%s). Do not cancel objects in a multi-tool"
                " print until KlipperXL-Plus is updated." % (self.problem,))
            return
        toolhead = self.printer.lookup_object('toolhead')
        per_tool(eo, lambda: toolhead.get_extruder().get_name())
        self.applied = True
        logging.info("xl_exclude: EXCLUDE_OBJECT keeps its E bookkeeping"
                     " per extruder")

    def get_status(self, eventtime):
        return {'applied': self.applied, 'problem': self.problem}


def load_config(config):
    return XLExclude(config)
