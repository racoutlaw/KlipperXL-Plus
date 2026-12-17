// KlipperXL-Plus - Prusa's corner bumps (precise homing), run on the XLBuddy
//
// Stock homes X/Y, stands 5 mm off both frames, locks one CoreXY motor and
// turns only the other: the head runs diagonally into one frame, back to
// where it started, into the other frame, back ... (homing_corexy.cpp
// measure_axis_distance / measure_phase_cycles, firmware 8.0.3).  The step
// counts of those bumps tell which motor step the home landed on.
//
// The first KlipperXL port (2026-08, corexy_home.py) ran every bump from the
// Pi: driver settings as g-code, a settle wait and a homing move each time -
// the head stood still in the middle before every bump, 15-18 s in all
// (owner: "nothing like stock").  Here the whole series runs in this file;
// the Pi only starts it and gets the step counts.
//
// One bump, as stock:
//   arm      driver registers (stall output on, bump current, sensitivity)
//   out      motor B alone, ramp + constant speed, until its driver reports
//            a stall or max_steps are done
//   disarm   driver registers back (stall output off) - stock switches stall
//            detection off for the way back and on again before each bump
//   back     the same number of steps the other way
// So the head always ends on the exact step it started from: Klipper's own
// position stays valid and nothing has to be told to it.  The caller makes
// sure nothing else moves X/Y and that no one else talks to the two drivers.
//
// The register values come from the host (xl_precise_home.py) as ready-made
// SPI writes in four lists, so no driver knowledge lives here.
//
// Both edges of the step pin are a step (Klipper sets the TMC2130's dedge) -
// the host refuses to start otherwise.
//
// Copyright (C) 2026  Richard Crook
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "board/gpio.h" // gpio_out_setup
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "internal.h" // GPIO_TypeDef
#include "sched.h" // struct timer
#include "spicmds.h" // spidev_transfer

#define REG_MAX      32         // SPI writes in all four lists
#define RAMP_MAX     512        // steps from standstill to full speed
#define STEPS_LIMIT  1600       // never push further than 20 mm of belt
#define BUMPS_LIMIT  32
#define SAMPLE_US    15         // stall must hold for 4 reads 15 us apart -
#define SAMPLE_COUNT 4          //   as Klipper's homing (ENDSTOP_SAMPLE_*)
#define START_US     200        // first step after a direction change

enum { RL_BEGIN, RL_ARM, RL_DISARM, RL_END, RL_NUM };
enum { ST_IDLE, ST_BEGIN, ST_ARM, ST_OUT, ST_BACK };
enum { DONE_OK = 0, DONE_NO_STALL = 1, DONE_STOPPED = 2 };

struct xc_reg {
    struct spidev_s *spi;
    uint8_t list;
    uint8_t data[5];
};

static struct {
    struct timer timer;
    struct gpio_out step, dir;
    struct gpio_in diag;
    struct xc_reg regs[REG_MAX];
    uint32_t ramp[RAMP_MAX], cruise, rest, max_steps, start_time;
    uint32_t pos, count;        // steps done / to do in this move
    uint16_t ramp_len;
    uint8_t configured, reg_count;
    volatile uint8_t state, moving;
    uint8_t watch, samples, hit;
    uint8_t dir_saved, dir_first, bumps, bump, stop;
} xc;

static struct task_wake xc_wake;

// Time from step 'pos' to the next one: the ramp up, its mirror at the end
static uint32_t
xc_interval(uint32_t pos, uint32_t count)
{
    uint32_t i = pos - 1, left = count - pos - 1;
    if (left < i)
        i = left;
    return i < xc.ramp_len ? xc.ramp[i] : xc.cruise;
}

static uint_fast8_t
xc_event(struct timer *t)
{
    if (xc.watch && gpio_in_read(xc.diag)) {
        // Stall reported - stand still and make sure it is not a glitch
        if (++xc.samples < SAMPLE_COUNT) {
            xc.timer.waketime = timer_read_time() + timer_from_us(SAMPLE_US);
            return SF_RESCHEDULE;
        }
        xc.hit = 1;
        goto done;
    }
    if (xc.samples) {
        xc.samples = 0;
        xc.timer.waketime = timer_read_time();
    }
    gpio_out_toggle_noirq(xc.step);
    if (++xc.pos >= xc.count)
        goto done;
    xc.timer.waketime += xc_interval(xc.pos, xc.count);
    return SF_RESCHEDULE;
done:
    xc.moving = 0;
    sched_wake_task(&xc_wake);
    return SF_DONE;
}

static void
xc_move(uint8_t dir, uint32_t count, uint8_t watch, uint32_t delay)
{
    gpio_out_write(xc.dir, dir);
    xc.pos = 0;
    xc.count = count;
    xc.samples = xc.hit = 0;
    xc.watch = watch;
    xc.moving = 1;
    xc.timer.func = xc_event;
    irq_disable();
    xc.timer.waketime = timer_read_time() + timer_from_us(START_US) + delay;
    sched_add_timer(&xc.timer);
    irq_enable();
}

static void
xc_write_list(uint8_t list)
{
    uint_fast8_t i;
    for (i = 0; i < xc.reg_count; i++) {
        struct xc_reg *r = &xc.regs[i];
        if (r->list != list)
            continue;
        // spidev_transfer() may write into the buffer it is given
        uint8_t msg[sizeof(r->data)];
        memcpy(msg, r->data, sizeof(msg));
        spidev_transfer(r->spi, 0, sizeof(msg), msg);
    }
}

static void
xc_finish(uint8_t status)
{
    xc_write_list(RL_END);
    gpio_out_write(xc.dir, xc.dir_saved);
    xc.state = ST_IDLE;
    sendf("xl_corexy_done bumps=%c status=%c ticks=%u"
          , xc.bump, status, timer_read_time() - xc.start_time);
}

void
xl_corexy_task(void)
{
    if (!sched_check_wake(&xc_wake) || xc.moving)
        return;
    uint8_t dir = xc.dir_first ^ (xc.bump & 1);
    switch (xc.state) {
    case ST_BEGIN:
        xc_write_list(RL_BEGIN);
        // no break
    case ST_ARM:
        xc_write_list(RL_ARM);
        xc.state = ST_OUT;
        xc_move(dir, xc.max_steps, 1, xc.rest);
        break;
    case ST_OUT: {
        // At the frame (or out of steps) - go back the way it came
        uint32_t steps = xc.pos;
        uint8_t hit = xc.hit;
        xc_write_list(RL_DISARM);
        sendf("xl_corexy_bump bump=%c dir=%c hit=%c steps=%u"
              , xc.bump, dir, hit, steps);
        if (!hit)
            xc.stop = DONE_NO_STALL;
        xc.state = ST_BACK;
        if (steps) {
            xc_move(!dir, steps, 0, 0);
            break;
        }
        // Stalled before the first step: nothing to go back
    }
        // no break
    case ST_BACK:
        xc.bump++;
        if (xc.stop || xc.bump >= xc.bumps) {
            xc_finish(xc.stop);
            break;
        }
        xc.state = ST_ARM;
        sched_wake_task(&xc_wake);
        break;
    default:
        break;
    }
}
DECL_TASK(xl_corexy_task);

void
command_xl_corexy_config(uint32_t *args)
{
    if (xc.state != ST_IDLE)
        shutdown("xl_corexy is running");
    // Same level Klipper's config_stepper leaves them at (both idle here)
    xc.step = gpio_out_setup(args[0], 0);
    xc.dir = gpio_out_setup(args[1], 0);
    xc.diag = gpio_in_setup(args[2], 0);
    xc.configured = 1;
}
DECL_COMMAND(command_xl_corexy_config,
             "xl_corexy_config step_pin=%u dir_pin=%u diag_pin=%u");

void
command_xl_corexy_reg(uint32_t *args)
{
    uint8_t idx = args[0], list = args[1], len = args[3];
    if (xc.state != ST_IDLE)
        shutdown("xl_corexy is running");
    if (idx >= REG_MAX || list >= RL_NUM || len != sizeof(xc.regs[0].data))
        shutdown("Invalid xl_corexy_reg");
    struct xc_reg *r = &xc.regs[idx];
    r->spi = spidev_oid_lookup(args[2]);
    r->list = list;
    memcpy(r->data, command_decode_ptr(args[4]), len);
}
DECL_COMMAND(command_xl_corexy_reg,
             "xl_corexy_reg idx=%c list=%c spi_oid=%c data=%*s");

// ramp = ticks to the first step (Q0), cruise = ticks per step at speed
void
command_xl_corexy_start(uint32_t *args)
{
    if (!xc.configured || xc.state != ST_IDLE)
        shutdown("xl_corexy not ready");
    uint32_t max_steps = args[2], ramp = args[4], cruise = args[5];
    if (!args[0] || args[0] > BUMPS_LIMIT || args[6] > REG_MAX
        || !max_steps || max_steps > STEPS_LIMIT
        || cruise < timer_from_us(20) || ramp < cruise || ramp >= (1 << 23))
        shutdown("Invalid xl_corexy_start");
    xc.bumps = args[0];
    xc.dir_first = !!args[1];
    xc.max_steps = max_steps;
    xc.rest = args[3];
    xc.cruise = cruise;
    xc.reg_count = args[6];
    // Constant acceleration: c(n) = c(n-1) - 2 c(n-1) / (4n + 1)
    uint32_t c = ramp << 8, n = 0;
    while (n < RAMP_MAX && (c >> 8) > cruise) {
        xc.ramp[n++] = c >> 8;
        c -= 2 * c / (4 * n + 1);
    }
    if (n >= RAMP_MAX)
        shutdown("xl_corexy ramp too long");
    xc.ramp_len = n;
    GPIO_TypeDef *regs = xc.dir.regs;
    xc.dir_saved = !!(regs->ODR & xc.dir.bit);
    xc.bump = xc.stop = xc.moving = 0;
    xc.start_time = timer_read_time();
    xc.state = ST_BEGIN;
    sched_wake_task(&xc_wake);
}
DECL_COMMAND(command_xl_corexy_start,
             "xl_corexy_start bumps=%c dir=%c max_steps=%u rest=%u ramp=%u"
             " cruise=%u regs=%c");

// Finish the bump it is on (and the way back), then stop
void
command_xl_corexy_stop(uint32_t *args)
{
    if (xc.state != ST_IDLE && !xc.stop)
        xc.stop = DONE_STOPPED;
}
DECL_COMMAND(command_xl_corexy_stop, "xl_corexy_stop");

void
xl_corexy_shutdown(void)
{
    // All timers are gone after a shutdown; the host sets the drivers up
    // again when it restarts
    xc.state = ST_IDLE;
    xc.moving = 0;
}
DECL_SHUTDOWN(xl_corexy_shutdown);
