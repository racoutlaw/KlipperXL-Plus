// KlipperXL+ - non-blocking RS485 engine for the Prusa XL XLBuddy (STM32F407)
//
// The XLBuddy talks to the five Dwarf toolheads and the modular bed over ONE
// shared half-duplex RS485 bus (USART3).  This module is the only custom code
// on the XLBuddy in KlipperXL+.  It carries:
//   - Klipper frames to/from the Dwarfs (they have no USB of their own), and
//   - raw frames to the modular bed (MODBUS) and to the Prusa bootloaders.
//
// Klipper rule: a command handler never blocks.  Commands only queue a job
// and return.  TX and RX run by DMA, a Klipper timer watches gaps and
// timeouts, and a task sends the reply to the host.  Every fact used here is
// in FACTS.md (sections 2-4) with its source.
//
// Copyright (C) 2026  Richard Crook
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/gpio.h" // gpio_out_setup
#include "board/internal.h" // gpio_peripheral, enable_pclock
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_add_timer

void usb_bulk_in_task(void); // src/generic/usb_cdc.c - flush replies to the host

/****************************************************************
 * Hardware (FACTS.md section 2)
 ****************************************************************/

#define RS485_USART       USART3
#define RS485_IRQn        USART3_IRQn
#define RS485_TX_PIN      GPIO('D', 8)    // AF7
#define RS485_RX_PIN      GPIO('D', 9)    // AF7, pull-up
#define RS485_DE_PIN      GPIO('G', 1)    // PFB RS485FlowControlPuppies, high = transmit
#define RS485_BAUD        230400

// DMA1: USART3_RX = Stream1 / Channel4, USART3_TX = Stream3 / Channel4
#define RX_STREAM         DMA1_Stream1
#define TX_STREAM         DMA1_Stream3
#define DMA_CHANNEL4      (4 << DMA_SxCR_CHSEL_Pos)
#define RX_CLEAR_FLAGS    (DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 \
                           | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1)
#define TX_CLEAR_FLAGS    (DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 \
                           | DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3)

/****************************************************************
 * Timing (FACTS.md sections 2-3)
 ****************************************************************/

#define POLL_US           100     // timer period while a job is active
#define QUIET_US          200     // bus silent this long before we transmit
#define QUIET_MAX_US      3000    // ...but never wait longer than this for it
#define FRAME_GAP_US      1100    // silence before every frame, counted from the
                                  // last byte on the bus (C1).  C3 (11/30): was
                                  // 3000 for the Dwarfs' old 500-bit RTOR (2.17 ms);
                                  // their patch 0011 RTOR is 162 bits = 703 us, so
                                  // 1100 leaves ~400 us.  Bed (MODBUS 3.5 chars,
                                  // 152 us) and bootloaders (>= 348 us) are far
                                  // below.  Exported (RS485_FRAME_GAP_US) so the
                                  // host can warn about a Dwarf whose RTOR is longer.
#define TX_MAX_US         20000   // a 260 byte frame takes 11.3 ms at 230400
#define RX_BYTE_GAP_US    500     // reply complete after this much silence
#define BRIDGE_FIRST_US   3000    // a Dwarf answers within 3 ms or not at all
#define BRIDGE_CAP_US     15000   // hard cap on one bridge reply
#define FRAME_FIRST_US    100000  // bed / bootloader: first byte within 100 ms
#define BED_FIRST_US      30000   // C2: the modular bed itself (BED_ADDR) - stock
                                  // MODBUS_READ_TIMEOUT_MS 30 (PuppyModbus.hpp:189)
#define BOOT_FIRST_US     500000  // bootloader: WRITE/FINALIZE_FLASH, Prusa
                                  // READ_TIMEOUT_FINALIZE_FLASH = 500 ms
                                  // (include/puppies/BootloaderProtocol.hpp:271)
#define FRAME_CAP_US      600000  // hard cap on one raw-frame reply

/****************************************************************
 * Jobs
 ****************************************************************/

#define TX_MAX            320     // address/len header + 247 B flash block + CRC
#define RX_MAX            300     // bridge replies are capped at 192 by the Dwarf
#define BRIDGE_RX_MAX     192
#define STAGE_MAX         TX_MAX
#define QUEUE_LEN         4
#define NUM_DWARFS        5
#define CHUNK             54      // reply bytes per message (Klipper 64 B limit)

enum { JOB_BRIDGE = 1, JOB_MODBUS = 2, JOB_BOOT = 3 };
// M2 timing counters (rs485_timing): what kind of exchange a job is
enum { TC_POLL, TC_BLOCK, TC_BED, TC_OTHER, TC_NUM };
#define BED_ADDR          0x1A    // modular bed (xl_puppies.py ADDR_MODULAR_BED)

// serial_bridge_done status (protocol 2, FACTS.md section 3)
enum { DONE_OK = 0, DONE_BAD_DWARF = 1, DONE_REFUSED = 2, DONE_TX_FAIL = 5 };
// rs485_frame_done status
enum { FRAME_OK = 0, FRAME_TIMEOUT = 1, FRAME_CRC = 2, FRAME_REFUSED = 3,
       FRAME_TX_FAIL = 5 };

struct job {
    uint8_t kind, dwarf;
    uint16_t tx_len;
    uint8_t tx[TX_MAX];
};

enum { ST_IDLE, ST_QUIET, ST_TX, ST_RX, ST_DONE };

static struct {
    struct job queue[QUEUE_LEN];
    uint8_t q_head, q_count;              // jobs waiting (head = next to run)
    struct job *active;
    volatile uint8_t state;
    uint8_t tx_failed;
    uint32_t phase_start, last_rx_change, last_frame_end;
    uint16_t rx_len, last_rx_count, rx_sent;
    uint32_t first_byte_us, gap_us, cap_us;
    uint16_t rx_max;
    uint8_t rx[RX_MAX];
    struct timer timer;
    struct gpio_out de;
    // host staging buffers: bridge per Dwarf, raw frames shared
    uint8_t bridge_stage[NUM_DWARFS][64];
    uint8_t bridge_stage_len[NUM_DWARFS];
    uint8_t frame_stage[STAGE_MAX];
    uint16_t frame_stage_len;
    // diagnostics (rs485_stats, readable after a shutdown)
    struct {
        uint32_t jobs, tx_fail, rx_empty, rx_full, rx_bytes, refused, giveup;
        uint32_t ore, fe, ne, dma_rx_err, dma_tx_err;
    } st;
    // M2 timing counters (rs485_timing).  They only read the clock at points
    // the engine already passes; no bus timing depends on them.
    struct {
        uint64_t busy, quiet, post;     // ticks: job begin->finish (whole
                                        // exchange incl. the gap wait),
                                        // begin->transmit (quiet + frame
                                        // gap), finish->idle (reply to host)
        uint32_t t_begin, t_finish;
        uint8_t cls;                    // TC_* of the running job
        uint32_t fb_max[TC_NUM];        // first reply byte after TX end
        uint32_t igap_max[TC_NUM];      // longest silence inside a reply
        uint32_t none[TC_NUM];          // no reply byte before the timeout
        uint32_t fb_05[2], fb_1[2], fb_2[2]; // poll / block: first byte
                                        // later than 0.5 / 1 / 2 ms
    } tm;
} rs;

static struct task_wake rs485_wake;

/****************************************************************
 * Autonomous Dwarf polling (protocol 3)
 *
 * The XLBuddy runs the Dwarf schedule itself, the way stock Prusa
 * firmware runs its puppy bus (src/puppies/puppy_task.cpp:101-195: the
 * selected Dwarf is pulled again while its FIFO has more, the others
 * take turns; the host is never asked).  Protocol 2 needed one host
 * command per bus exchange, so every exchange waited for klippy's
 * Python loop: on 11/22 a cancelled object's arcs (~0.2 s of work) left
 * all five Dwarfs unpolled for 0.21-0.24 s, T0's transmit buffer
 * overflowed and its heater update reached it 77 ms late ("Timer too
 * close").  Here the host only queues Klipper blocks per Dwarf
 * (serial_bridge_send) and receives every reply unasked
 * (serial_bridge_read chunks closed by serial_bridge_end).  Bus timing
 * (FRAME_GAP_US, RX_BYTE_GAP_US, ...) was unchanged; since C1 (11/30) the
 * frame gap counts from the last byte on the bus (job_finish), and since C3
 * (11/30) it is 1.1 ms (the Dwarfs' RTOR is 703 us, patch 0011).
 *
 * Host commands (protocol 2 commands keep working alongside):
 *   serial_bridge_poll dwarf interval_us  - poll this Dwarf at most this
 *       far apart (0 = off, its queue dropped); dwarf 0 = all off.  Has
 *       to be repeated within AUTO_LEASE_US or polling stops by itself.
 *   serial_bridge_send dwarf flags data   - last chunk of a block (after
 *       serial_bridge_append), queued; flags are echoed in the end msg.
 *   serial_bridge_exclusive dwarf         - 0 serve all, 1-5 only that
 *       Dwarf, 0x80|n only the blocks the host queued for Dwarf n (no
 *       polls of our own: its clock connect), 255 none (the host holds
 *       the bus, eg a Dwarf boot).
 *   serial_bridge_stats dwarf             - counters, gap_max reset.
 ****************************************************************/

#define AUTO_FIFO         16      // blocks per Dwarf; serialqueue keeps <= 12
                                  // unacked (MAX_PENDING_BLOCKS)
#define AUTO_BLOCK_MAX    66      // optional 0x7e + a 64 B block
#define AUTO_LEASE_US     5000000 // polling stops 5 s after the last renewal
#define AUTO_MORE         96      // reply this big: poll again at once - the
                                  // host's poll_margin * reply cap (0.5 * 192,
                                  // serial_bridge.py _service), stock's "more"
#define AUTO_RATE_US      1000000 // byte rate measured over >= 1 s
#define EXCL_NONE         255
#define EXCL_DWARF        0x7f    // serial_bridge_exclusive: the Dwarf served
#define EXCL_SENDS_ONLY   0x80    // ...and only the blocks the host queued

struct auto_dwarf {
    uint8_t blk[AUTO_FIFO][AUTO_BLOCK_MAX];
    uint8_t len[AUTO_FIFO], flags[AUTO_FIFO];
    uint32_t queued_at[AUTO_FIFO];
    uint8_t head, count;
    uint32_t interval;            // ticks, 0 = off
    uint32_t next_poll, lease_end;
    uint32_t last_service;
    uint8_t have_service;
    uint32_t rate_start, rate_bytes, rate;     // rate in B/s
    // stats (serial_bridge_stats)
    uint32_t polls, sends, drops, full, bytes, gap_max, tx_fail;
    uint32_t qwait_max;           // M2: longest wait of a queued block (ticks)
};

static struct {
    struct auto_dwarf d[NUM_DWARFS];
    uint8_t exclusive;
    uint8_t rr;                   // round-robin start for equal due times
    uint8_t active_dwarf;         // 1-5 while job runs, 0 = none
    uint8_t active_flags;
    uint8_t timer_armed;
    struct timer timer;           // wakes the task when a poll falls due
} au;

static struct job auto_job;
// serial_bridge_exclusive_sync is answered once no exchange is on the bus
static uint8_t excl_sync_pending;

/****************************************************************
 * CRC16 (MODBUS, init 0xFFFF) - used to check bed / bootloader replies
 ****************************************************************/

static uint16_t
crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= *buf++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

/****************************************************************
 * Hardware helpers
 ****************************************************************/

static void
rx_dma_stop(void)
{
    RX_STREAM->CR &= ~DMA_SxCR_EN;
    while (RX_STREAM->CR & DMA_SxCR_EN)
        ;
    RS485_USART->CR3 &= ~USART_CR3_DMAR;
    DMA1->LIFCR = RX_CLEAR_FLAGS;
}

static void
tx_dma_stop(void)
{
    TX_STREAM->CR &= ~DMA_SxCR_EN;
    while (TX_STREAM->CR & DMA_SxCR_EN)
        ;
    RS485_USART->CR3 &= ~USART_CR3_DMAT;
    DMA1->LIFCR = TX_CLEAR_FLAGS;
}

// Back to listening: driver off, receiver on, any stale byte dropped.
static void
bus_listen(void)
{
    gpio_out_write(rs.de, 0);
    RS485_USART->CR1 |= USART_CR1_RE;
    (void)RS485_USART->SR;
    (void)RS485_USART->DR;
}

static void
rx_dma_start(uint16_t max)
{
    rx_dma_stop();
    (void)RS485_USART->SR;
    (void)RS485_USART->DR;
    RX_STREAM->PAR = (uint32_t)&RS485_USART->DR;
    RX_STREAM->M0AR = (uint32_t)rs.rx;
    RX_STREAM->NDTR = max;
    RX_STREAM->CR = DMA_CHANNEL4 | DMA_SxCR_MINC;   // periph -> memory
    RS485_USART->CR3 |= USART_CR3_DMAR;
    RX_STREAM->CR |= DMA_SxCR_EN;
}

/****************************************************************
 * Job state machine (timer + USART interrupt)
 ****************************************************************/

static uint_fast8_t rs485_event(struct timer *t);

static void
timer_start(uint32_t delay_us)
{
    rs.timer.func = rs485_event;
    rs.timer.waketime = timer_read_time() + timer_from_us(delay_us);
    sched_add_timer(&rs.timer);
}

static void
job_finish(void)
{
    uint32_t sr = RS485_USART->SR, lisr = DMA1->LISR;
    if (sr & USART_SR_ORE)
        rs.st.ore++;
    if (sr & USART_SR_FE)
        rs.st.fe++;
    if (sr & USART_SR_NE)
        rs.st.ne++;
    if (lisr & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1))
        rs.st.dma_rx_err++;
    if (lisr & (DMA_LISR_TEIF3 | DMA_LISR_DMEIF3))
        rs.st.dma_tx_err++;
    rx_dma_stop();
    tx_dma_stop();
    RS485_USART->CR1 &= ~USART_CR1_TCIE;
    bus_listen();
    // C1 (owner 11/30): the frame gap counts from the last activity on the
    // bus, as stock counts MINIMAL_PAUSE_BETWEEN_REQUESTS_US from
    // last_operation_time_us (PuppyBus.cpp:90-103) - not from here, which
    // is RX_BYTE_GAP_US after a reply's last byte or BRIDGE_FIRST_US after
    // an unanswered poll.  In RX that is last_rx_change: the tick that saw
    // the last reply byte (at most POLL_US late, so the silence is never
    // shorter than FRAME_GAP_US), or the end of our own TX (set by the TC
    // irq) when nothing came back.  A wedged TX keeps "now".  Every Dwarf
    // still sees >= FRAME_GAP_US of silence before the next frame (RTOR
    // 703 us since C3); a reply cannot start later than ~2.64 ms after a poll
    // (patch 0004 window, measured max first byte 2.72 ms incl. the tick)
    // and the 3 ms first-byte wait is unchanged.
    uint32_t now = timer_read_time();
    rs.last_frame_end = rs.state == ST_RX ? rs.last_rx_change : now;
    rs.tm.busy += now - rs.tm.t_begin;
    rs.tm.t_finish = now;
    if (!rs.rx_len && !rs.tx_failed)
        rs.tm.none[rs.tm.cls]++;
    rs.state = ST_DONE;
    sched_wake_task(&rs485_wake);
}

// Start transmitting the active job (bus is quiet and the frame gap is over)
static void
job_transmit(void)
{
    struct job *j = rs.active;
    rs.state = ST_TX;
    rs.phase_start = timer_read_time();
    rs.tm.quiet += rs.phase_start - rs.tm.t_begin;
    // Receiver off while we drive the bus: no echo of our own bytes
    // (same order as Prusa HAL_RS485.cpp:196-198 / 249-252).
    RS485_USART->CR1 &= ~USART_CR1_RE;
    gpio_out_write(rs.de, 1);
    tx_dma_stop();
    RS485_USART->SR &= ~USART_SR_TC;
    TX_STREAM->PAR = (uint32_t)&RS485_USART->DR;
    TX_STREAM->M0AR = (uint32_t)j->tx;
    TX_STREAM->NDTR = j->tx_len;
    TX_STREAM->CR = DMA_CHANNEL4 | DMA_SxCR_MINC | DMA_SxCR_DIR_0; // mem -> periph
    RS485_USART->CR3 |= USART_CR3_DMAT;
    TX_STREAM->CR |= DMA_SxCR_EN;
    RS485_USART->CR1 |= USART_CR1_TCIE;   // USART3_IRQHandler ends the TX phase
}

// Last bit has left the shift register: release the bus and capture the reply
void
USART3_IRQHandler(void)
{
    if ((RS485_USART->SR & USART_SR_TC) && (RS485_USART->CR1 & USART_CR1_TCIE)
        && rs.state == ST_TX && !TX_STREAM->NDTR) {
        RS485_USART->CR1 &= ~USART_CR1_TCIE;
        tx_dma_stop();
        bus_listen();
        rx_dma_start(rs.rx_max);
        rs.last_rx_count = 0;
        rs.phase_start = rs.last_rx_change = timer_read_time();
        rs.state = ST_RX;
    }
}

// M2: a reply's byte count moved (timer context, before last_rx_* update).
// Resolution is the POLL_US tick: a gap reads up to 100 us long.
static void
tm_rx_change(uint32_t now)
{
    uint8_t c = rs.tm.cls;
    if (!rs.last_rx_count) {
        uint32_t fb = now - rs.phase_start;
        if (fb > rs.tm.fb_max[c])
            rs.tm.fb_max[c] = fb;
        if (c <= TC_BLOCK) {
            if (fb > timer_from_us(500))
                rs.tm.fb_05[c]++;
            if (fb > timer_from_us(1000))
                rs.tm.fb_1[c]++;
            if (fb > timer_from_us(2000))
                rs.tm.fb_2[c]++;
        }
    } else {
        uint32_t gap = now - rs.last_rx_change;
        if (gap > rs.tm.igap_max[c])
            rs.tm.igap_max[c] = gap;
    }
}

static uint_fast8_t
rs485_event(struct timer *t)
{
    uint32_t now = timer_read_time();
    switch (rs.state) {
    case ST_QUIET: {
        // Any byte on the bus restarts the quiet window
        if (RS485_USART->SR & USART_SR_RXNE) {
            (void)RS485_USART->DR;
            rs.last_rx_change = now;
        }
        int quiet = timer_is_before(rs.last_rx_change + timer_from_us(QUIET_US)
                                    , now);
        // Frame gap as an UNSIGNED interval: last_frame_end can be any age
        // (the bus may idle for minutes), and timer_is_before() - a signed
        // 32-bit compare - is only right within +-12.8 s at 168 MHz.  After
        // 12.8-25.6 s of silence (mod 25.6 s) it read "gap not over" and the
        // first job waited until the compare flipped back: up to 12.8 s,
        // measured 10/10 (idle 18 s -> 7.57 s, idle 14 s -> 11.57 s; the
        // installer's first scan after a power-up missed T0/T1).  Unsigned
        // modular difference is exact up to 25.6 s; past that it can only
        // make us wait at most one extra gap (3 ms).
        int gap = (uint32_t)(now - rs.last_frame_end)
                  >= timer_from_us(FRAME_GAP_US);
        int give_up = timer_is_before(rs.phase_start
                                      + timer_from_us(QUIET_MAX_US), now);
        if ((quiet || give_up) && gap) {
            if (!quiet)
                rs.st.giveup++;
            job_transmit();
        }
        break;
    }
    case ST_TX:
        if (timer_is_before(rs.phase_start + timer_from_us(TX_MAX_US), now)) {
            rs.tx_failed = 1;            // TX wedged: report, never hang
            rs.rx_len = 0;
            job_finish();
            return SF_DONE;
        }
        break;
    case ST_RX: {
        uint16_t count = rs.rx_max - RX_STREAM->NDTR;
        if (count != rs.last_rx_count) {
            tm_rx_change(now);
            rs.last_rx_count = count;
            rs.last_rx_change = now;
            if (count - rs.rx_sent >= CHUNK)
                sched_wake_task(&rs485_wake);   // stream it while capturing
        }
        uint32_t since_start = now - rs.phase_start;
        int done = count >= rs.rx_max
            || (count && timer_is_before(rs.last_rx_change
                                         + timer_from_us(rs.gap_us), now))
            || (!count && since_start > timer_from_us(rs.first_byte_us))
            || since_start > timer_from_us(rs.cap_us);
        if (done) {
            rs.rx_len = count;
            job_finish();
            return SF_DONE;
        }
        break;
    }
    default:
        return SF_DONE;
    }
    rs.timer.waketime = now + timer_from_us(POLL_US);
    return SF_RESCHEDULE;
}

// Start job j on the idle engine (irqs must be disabled)
static void
job_begin(struct job *j)
{
    rs.active = j;
    if (j->kind == JOB_BRIDGE) {
        rs.first_byte_us = BRIDGE_FIRST_US;
        rs.cap_us = BRIDGE_CAP_US;
        rs.rx_max = BRIDGE_RX_MAX;
    } else {
        // C2 (owner 11/30): a silent bed holds the bus 30 ms, not 100 ms, as
        // in stock.  Only frames to the bed's own MODBUS address - the
        // SET_ADDRESS broadcast (0x00) and the XL+ probe (0x13) keep 100 ms,
        // bootloader frames 500 ms.  Measured 11/30: the bed's first byte
        // came within 0.53 ms (idle, prints, power-up), never later.
        if (j->kind == JOB_BOOT)
            rs.first_byte_us = BOOT_FIRST_US;
        else if (j->kind == JOB_MODBUS && j->tx[0] == BED_ADDR)
            rs.first_byte_us = BED_FIRST_US;
        else
            rs.first_byte_us = FRAME_FIRST_US;
        rs.cap_us = FRAME_CAP_US;
        rs.rx_max = RX_MAX;
    }
    rs.gap_us = RX_BYTE_GAP_US;
    rs.tx_failed = 0;
    rs.rx_len = rs.rx_sent = 0;
    rs.state = ST_QUIET;
    rs.phase_start = rs.last_rx_change = timer_read_time();
    rs.tm.t_begin = rs.phase_start;
    if (j->kind == JOB_BRIDGE)
        rs.tm.cls = j->tx_len == 2 && j->tx[1] == 0x7e ? TC_POLL : TC_BLOCK;
    else
        rs.tm.cls = j->kind == JOB_MODBUS && j->tx[0] == BED_ADDR
                    ? TC_BED : TC_OTHER;
    timer_start(POLL_US);
}

// Start the next host-queued job if the engine is free (irqs must be
// disabled).  Host jobs (protocol 2 bridge writes, bed MODBUS, bootloader
// frames) go before autonomous polling: the host is waiting for them.
static void
job_start_next(void)
{
    if (rs.state != ST_IDLE || !rs.q_count)
        return;
    au.active_dwarf = 0;
    job_begin(&rs.queue[rs.q_head]);
}

/****************************************************************
 * Autonomous polling - scheduling (task context)
 ****************************************************************/

static uint_fast8_t
auto_timer_event(struct timer *t)
{
    au.timer_armed = 0;
    sched_wake_task(&rs485_wake);
    return SF_DONE;
}

// Wake the task `delay` ticks from now.  Never less than POLL_US ahead:
// sched_add_timer() shuts the MCU down ("Timer too close") for a timer
// that is already in the past when it is added (src/sched.c).
static void
auto_arm(uint32_t delay)
{
    if (delay < timer_from_us(POLL_US))
        delay = timer_from_us(POLL_US);
    irqstatus_t flag = irq_save();
    if (au.timer_armed)
        sched_del_timer(&au.timer);
    au.timer.func = auto_timer_event;
    au.timer.waketime = timer_read_time() + delay;
    au.timer_armed = 1;
    sched_add_timer(&au.timer);
    irq_restore(flag);
}

static void
auto_disarm(void)
{
    irqstatus_t flag = irq_save();
    if (au.timer_armed)
        sched_del_timer(&au.timer);
    au.timer_armed = 0;
    irq_restore(flag);
}

static void
auto_dwarf_off(struct auto_dwarf *a)
{
    a->interval = 0;
    a->head = a->count = 0;
}

// Pick the Dwarf whose turn is most overdue - a queued block is due from
// the moment it was queued, a poll at next_poll - and start its exchange.
// Otherwise arm the timer for the next poll.  Called with the engine idle.
static void
auto_start(void)
{
    if (rs.q_count || rs.state != ST_IDLE || au.exclusive == EXCL_NONE)
        return;
    uint32_t now = timer_read_time();
    int best = -1, have_wake = 0;
    int32_t best_late = 0, next_wait = 0;
    for (int k = 0; k < NUM_DWARFS; k++) {
        int i = (au.rr + k) % NUM_DWARFS;
        struct auto_dwarf *a = &au.d[i];
        if (!a->interval)
            continue;
        // The clock is 32 bits (25.6 s at 168 MHz); a lease ends at most
        // AUTO_LEASE_US ahead, so anything else has ended (also after a
        // wrap)
        uint32_t lease_left = a->lease_end - now;
        if (lease_left > timer_from_us(AUTO_LEASE_US)) {
            auto_dwarf_off(a);          // host gone quiet: stop polling
            continue;
        }
        if (au.exclusive && (au.exclusive & EXCL_DWARF) != i + 1)
            continue;
        // "Sends only": while klippy takes a Dwarf's first clock samples
        // (serial_bridge.py _guard_clock_connect) a poll of our own in
        // flight would hold a clock query back by one exchange + the frame
        // gap - measured 11/23: a sample 3.5 ms late, estimate 59.6 MHz.
        // Every queued block's exchange drains the Dwarf anyway.
        if ((au.exclusive & EXCL_SENDS_ONLY) && !a->count)
            continue;
        uint32_t due = a->count ? a->queued_at[a->head] : a->next_poll;
        int32_t late = now - due;
        // A due time is never more than the 1 s interval cap ahead
        // (queued_at <= now, next_poll <= now + interval): "ahead" by more
        // means it is more than 12.8 s overdue and the compare wrapped -
        // after a long hold of the bus (boot retries, exclusive).
        if (late < -(int32_t)timer_from_us(1100000)) {
            a->next_poll = now;
            late = 0x3fffffff;
        }
        if (late >= 0) {
            if (best < 0 || late > best_late) {
                best = i;
                best_late = late;
            }
        } else if (!have_wake || -late < next_wait) {
            have_wake = 1;
            next_wait = -late;
        }
    }
    if (best < 0) {
        if (have_wake)
            auto_arm(next_wait);
        return;
    }
    auto_disarm();
    au.rr = (best + 1) % NUM_DWARFS;
    struct auto_dwarf *a = &au.d[best];
    struct job *j = &auto_job;
    j->kind = JOB_BRIDGE;
    j->dwarf = best + 1;
    j->tx[0] = 0x80 | (best + 1);
    if (a->count) {
        uint8_t h = a->head;
        uint32_t qw = now - a->queued_at[h];
        if (qw > a->qwait_max)
            a->qwait_max = qw;
        memcpy(&j->tx[1], a->blk[h], a->len[h]);
        j->tx_len = 1 + a->len[h];
        au.active_flags = a->flags[h];
        a->head = (h + 1) % AUTO_FIFO;
        a->count--;
        a->sends++;
    } else {
        // A bare sync byte: the Dwarf's parser drops it without a nak
        // (src/command.c:312-316) and the Dwarf may talk (POLL_FRAME in
        // serial_bridge.py)
        j->tx[1] = 0x7e;
        j->tx_len = 2;
        au.active_flags = 0;
        a->polls++;
    }
    irq_disable();
    au.active_dwarf = best + 1;
    job_begin(j);
    irq_enable();
}

// An autonomous exchange has finished and its reply has gone to the host
static void
auto_finish(uint16_t avail)
{
    struct auto_dwarf *a = &au.d[au.active_dwarf - 1];
    uint32_t now = timer_read_time();
    if (a->have_service) {
        uint32_t gap = now - a->last_service;
        if (gap > a->gap_max)
            a->gap_max = gap;
    }
    a->last_service = now;
    a->have_service = 1;
    a->bytes += avail;
    if (rs.tx_failed)
        a->tx_fail++;
    if (avail >= BRIDGE_RX_MAX)
        a->full++;
    a->rate_bytes += avail;
    uint32_t elapsed = now - a->rate_start;
    if (elapsed >= timer_from_us(AUTO_RATE_US)) {
        a->rate = (uint32_t)((uint64_t)a->rate_bytes * CONFIG_CLOCK_FREQ
                             / elapsed);
        a->rate_start = now;
        a->rate_bytes = 0;
    }
    // When to poll again - the host's rule (serial_bridge.py _service and
    // _repoll_wait): a reply of AUTO_MORE or more means more is waiting,
    // otherwise wait until the measured rate would fill AUTO_MORE, at most
    // the interval the host set.
    uint32_t wait = 0;
    if (avail < AUTO_MORE) {
        wait = a->interval;
        if (a->rate) {
            uint64_t fill = (uint64_t)AUTO_MORE * CONFIG_CLOCK_FREQ / a->rate;
            if (fill < wait)
                wait = fill;
        }
    }
    a->next_poll = now + wait;
}

// Queue a job; returns 0 if the queue is full.  Called from command context.
static int
job_queue(uint8_t kind, uint8_t dwarf, const uint8_t *pre, uint16_t pre_len
          , const uint8_t *a, uint16_t a_len, const uint8_t *b, uint16_t b_len)
{
    if (pre_len + a_len + b_len > TX_MAX)
        return 0;
    irqstatus_t flag = irq_save();
    if (rs.q_count >= QUEUE_LEN) {
        rs.st.refused++;
        irq_restore(flag);
        return 0;
    }
    struct job *j = &rs.queue[(rs.q_head + rs.q_count) % QUEUE_LEN];
    j->kind = kind;
    j->dwarf = dwarf;
    memcpy(j->tx, pre, pre_len);
    memcpy(j->tx + pre_len, a, a_len);
    memcpy(j->tx + pre_len + a_len, b, b_len);
    j->tx_len = pre_len + a_len + b_len;
    rs.q_count++;
    job_start_next();
    irq_restore(flag);
    return 1;
}

/****************************************************************
 * Replies to the host (task context - sendf is not allowed in irqs)
 ****************************************************************/

// Klipper's USB transmit buffer is 192 B and a message that does not fit
// is dropped (usb_cdc.c:34,72), so a reply is streamed one chunk per task
// run while it is still arriving (one chunk per 2.3 ms at 230400, USB
// drains 64 B per 1 ms frame) - the same pacing fw4 used.  The done
// message goes out on a later run than the last chunk.
static void
send_chunk(struct job *j, const uint8_t *data, uint8_t n)
{
    if (j->kind == JOB_BRIDGE)
        sendf("serial_bridge_read dwarf=%c data=%*s", j->dwarf, n, data);
    else
        sendf("rs485_frame_read data=%*s", n, data);
    usb_bulk_in_task();
}

static void
send_done(struct job *j, uint16_t len)
{
    if (j->kind == JOB_BRIDGE) {
        uint8_t status = rs.tx_failed ? DONE_TX_FAIL : DONE_OK;
        sendf("serial_bridge_done dwarf=%c status=%c total=%c"
              , j->dwarf, status, (uint8_t)len);
    } else {
        uint8_t status = rs.tx_failed ? FRAME_TX_FAIL : FRAME_OK;
        if (!rs.tx_failed && !len)
            status = FRAME_TIMEOUT;
        else if (!rs.tx_failed && (len < 4 || crc16(rs.rx, len - 2)
                 != (rs.rx[len - 2] | (rs.rx[len - 1] << 8))))
            status = FRAME_CRC;
        sendf("rs485_frame_done status=%c total=%u", status, len);
    }
    usb_bulk_in_task();
}

// Protocol 3: end of one autonomous exchange's reply (only sent when the
// reply had data).  flags = what the host queued the block with (0 for a
// poll), total = reply bytes so a lost chunk shows.
static void
send_end(uint8_t dwarf, uint8_t flags, uint16_t len)
{
    sendf("serial_bridge_end dwarf=%c flags=%c total=%c"
          , dwarf, flags, (uint8_t)len);
    usb_bulk_in_task();
}

// Answer a pending serial_bridge_exclusive_sync: the bus is idle now and
// what runs next follows the new exclusive setting (task context, engine
// idle)
static void
excl_sync_answer(void)
{
    if (!excl_sync_pending || rs.state != ST_IDLE)
        return;
    excl_sync_pending = 0;
    sendf("serial_bridge_exclusive_synced dwarf=%c", au.exclusive);
    usb_bulk_in_task();
}

void
rs485_task(void)
{
    if (!sched_check_wake(&rs485_wake))
        return;
    irq_disable();
    uint8_t state = rs.state;
    uint16_t avail = state == ST_DONE ? rs.rx_len : rs.last_rx_count;
    irq_enable();
    if (state == ST_IDLE) {
        excl_sync_answer();
        auto_start();
        return;
    }
    if (state != ST_RX && state != ST_DONE)
        return;
    struct job *j = rs.active;
    uint16_t pending = avail - rs.rx_sent;
    if (pending >= CHUNK || (state == ST_DONE && pending)) {
        uint8_t n = pending > CHUNK ? CHUNK : pending;
        send_chunk(j, rs.rx + rs.rx_sent, n);
        rs.rx_sent += n;
        if (state == ST_DONE)
            sched_wake_task(&rs485_wake);   // rest / done on the next run
        return;
    }
    if (state != ST_DONE)
        return;
    int is_auto = j == &auto_job;
    if (is_auto) {
        if (avail)
            send_end(au.active_dwarf, au.active_flags, avail);
        auto_finish(avail);
    } else {
        send_done(j, avail);
    }
    rs.st.jobs++;
    rs.st.rx_bytes += avail;
    if (rs.tx_failed)
        rs.st.tx_fail++;
    else if (!avail)
        rs.st.rx_empty++;
    if (avail >= rs.rx_max)
        rs.st.rx_full++;
    irq_disable();
    if (!is_auto) {
        rs.q_head = (rs.q_head + 1) % QUEUE_LEN;
        rs.q_count--;
    }
    au.active_dwarf = 0;
    rs.active = NULL;
    rs.tm.post += timer_read_time() - rs.tm.t_finish;
    rs.state = ST_IDLE;
    job_start_next();
    irq_enable();
    excl_sync_answer();     // only if no host job took the bus just now
    auto_start();
}
DECL_TASK(rs485_task);

/****************************************************************
 * Host commands
 ****************************************************************/

// 3 = protocol 2 (serial_bridge_append/write/read/done) plus autonomous
// polling (serial_bridge_poll/send/exclusive/stats, serial_bridge_end)
DECL_CONSTANT("SERIAL_BRIDGE_PROTOCOL", 3);
// serial_bridge_exclusive understands EXCL_SENDS_ONLY (0x80|n); firmware
// without this constant would read 0x80|n as "serve nobody"
DECL_CONSTANT("SERIAL_BRIDGE_SENDS_ONLY", 1);
DECL_CONSTANT("RS485_FRAME_PROTOCOL", 1);
// C3: the frame gap every Dwarf's RTOR (its RS485_RTOR_BITS) must fit in -
// xl_fw_check.py compares them at every start
DECL_CONSTANT("RS485_FRAME_GAP_US", FRAME_GAP_US);

// Bridge: stage the first part of a Klipper block for a Dwarf (<= 48 B)
void
command_serial_bridge_append(uint32_t *args)
{
    uint8_t dwarf = args[0], len = args[1];
    uint8_t *data = command_decode_ptr(args[2]);
    if (dwarf < 1 || dwarf > NUM_DWARFS)
        return;
    uint8_t i = dwarf - 1;
    if (rs.bridge_stage_len[i] + len > sizeof(rs.bridge_stage[i])) {
        rs.bridge_stage_len[i] = 0;          // overflow: host re-sends whole
        return;
    }
    memcpy(rs.bridge_stage[i] + rs.bridge_stage_len[i], data, len);
    rs.bridge_stage_len[i] += len;
}
DECL_COMMAND(command_serial_bridge_append,
             "serial_bridge_append dwarf=%c data=%*s");

// Bridge: send [0x80|dwarf] + staged + data to a Dwarf; reply is streamed as
// serial_bridge_read chunks and ended by serial_bridge_done.
void
command_serial_bridge_write(uint32_t *args)
{
    uint8_t dwarf = args[0], len = args[1];
    uint8_t *data = command_decode_ptr(args[2]);
    if (dwarf < 1 || dwarf > NUM_DWARFS) {
        sendf("serial_bridge_done dwarf=%c status=%c total=%c"
              , dwarf, DONE_BAD_DWARF, 0);
        return;
    }
    uint8_t i = dwarf - 1, addr = 0x80 | dwarf;
    int ok = job_queue(JOB_BRIDGE, dwarf, &addr, 1, rs.bridge_stage[i]
                       , rs.bridge_stage_len[i], data, len);
    rs.bridge_stage_len[i] = 0;
    if (!ok)
        sendf("serial_bridge_done dwarf=%c status=%c total=%c"
              , dwarf, DONE_REFUSED, 0);
}
DECL_COMMAND(command_serial_bridge_write,
             "serial_bridge_write dwarf=%c data=%*s");

// Protocol 3: queue staged + data as one block for the Dwarf's next turn.
// Never answered: the Dwarf's reply comes back like any poll's.  A block
// that does not fit is dropped and counted - the Dwarf link's own
// retransmit recovers it, as for a block lost on the wire.
void
command_serial_bridge_send(uint32_t *args)
{
    uint8_t dwarf = args[0], flags = args[1], len = args[2];
    uint8_t *data = command_decode_ptr(args[3]);
    if (dwarf < 1 || dwarf > NUM_DWARFS)
        return;
    uint8_t i = dwarf - 1;
    struct auto_dwarf *a = &au.d[i];
    uint16_t total = rs.bridge_stage_len[i] + len;
    if (total > AUTO_BLOCK_MAX || a->count >= AUTO_FIFO || !a->interval) {
        a->drops++;
        rs.bridge_stage_len[i] = 0;
        return;
    }
    uint8_t slot = (a->head + a->count) % AUTO_FIFO;
    memcpy(a->blk[slot], rs.bridge_stage[i], rs.bridge_stage_len[i]);
    memcpy(a->blk[slot] + rs.bridge_stage_len[i], data, len);
    a->len[slot] = total;
    a->flags[slot] = flags;
    a->queued_at[slot] = timer_read_time();
    a->count++;
    rs.bridge_stage_len[i] = 0;
    sched_wake_task(&rs485_wake);
}
DECL_COMMAND(command_serial_bridge_send,
             "serial_bridge_send dwarf=%c flags=%c data=%*s");

// Protocol 3: poll a Dwarf at most interval_us apart (0 = off and its
// queue dropped; dwarf 0 = every Dwarf off).  Repeat within AUTO_LEASE_US.
void
command_serial_bridge_poll(uint32_t *args)
{
    uint8_t dwarf = args[0];
    uint32_t interval_us = args[1];
    if (!dwarf) {
        for (int i = 0; i < NUM_DWARFS; i++)
            auto_dwarf_off(&au.d[i]);
        au.exclusive = 0;
        auto_disarm();
        return;
    }
    if (dwarf > NUM_DWARFS)
        return;
    struct auto_dwarf *a = &au.d[dwarf - 1];
    if (!interval_us) {
        auto_dwarf_off(a);
        return;
    }
    if (interval_us > 1000000)
        interval_us = 1000000;      // stay inside the signed due compare
    uint32_t now = timer_read_time();
    if (!a->interval) {
        a->next_poll = now;
        a->have_service = 0;
        a->rate = a->rate_bytes = 0;
        a->rate_start = now;
    }
    a->interval = timer_from_us(interval_us);
    a->lease_end = now + timer_from_us(AUTO_LEASE_US);
    sched_wake_task(&rs485_wake);
}
DECL_COMMAND(command_serial_bridge_poll,
             "serial_bridge_poll dwarf=%c interval_us=%u");

// Protocol 3: 0 = serve every Dwarf, 1-5 = only that one, 0x80|n = only
// the blocks queued for n, 255 = none
void
command_serial_bridge_exclusive(uint32_t *args)
{
    au.exclusive = args[0];
    sched_wake_task(&rs485_wake);
}
DECL_COMMAND(command_serial_bridge_exclusive,
             "serial_bridge_exclusive dwarf=%c");

// Protocol 3: as serial_bridge_exclusive, answered with
// serial_bridge_exclusive_synced once no exchange is on the bus - so the
// host can start something timing-critical (a clock connect) knowing that
// an exchange begun under the old setting has finished (measured 11/23:
// one in flight made a Dwarf's first clock sample 4.4 ms late)
void
command_serial_bridge_exclusive_sync(uint32_t *args)
{
    au.exclusive = args[0];
    excl_sync_pending = 1;
    sched_wake_task(&rs485_wake);
}
DECL_COMMAND(command_serial_bridge_exclusive_sync,
             "serial_bridge_exclusive_sync dwarf=%c");

// Protocol 3: one Dwarf's counters; gap_max (us, longest time between two
// finished exchanges) restarts at every read
void
command_serial_bridge_stats(uint32_t *args)
{
    uint8_t dwarf = args[0];
    if (dwarf < 1 || dwarf > NUM_DWARFS)
        return;
    struct auto_dwarf *a = &au.d[dwarf - 1];
    sendf("serial_bridge_stats_result dwarf=%c polls=%u sends=%u drops=%u"
          " full=%u gap_max=%u bytes=%u tx_fail=%u q=%c", dwarf, a->polls
          , a->sends, a->drops, a->full, a->gap_max / timer_from_us(1)
          , a->bytes, a->tx_fail, a->count);
    a->gap_max = 0;
}
DECL_COMMAND_FLAGS(command_serial_bridge_stats, HF_IN_SHUTDOWN,
                   "serial_bridge_stats dwarf=%c");

// Raw frames (bed MODBUS, Prusa bootloader): stage long frames in pieces
void
command_rs485_frame_load(uint32_t *args)
{
    uint8_t len = args[0];
    uint8_t *data = command_decode_ptr(args[1]);
    if (rs.frame_stage_len + len > STAGE_MAX) {
        rs.frame_stage_len = 0;
        return;
    }
    memcpy(rs.frame_stage + rs.frame_stage_len, data, len);
    rs.frame_stage_len += len;
}
DECL_COMMAND(command_rs485_frame_load, "rs485_frame_load data=%*s");

// Send staged + data as one frame (the host appends the CRC); boot=1 allows
// the longer bootloader reply time.  Reply: rs485_frame_read chunks, then
// rs485_frame_done (status checks the reply CRC).
void
command_rs485_frame_send(uint32_t *args)
{
    uint8_t boot = args[0], len = args[1];
    uint8_t *data = command_decode_ptr(args[2]);
    int ok = job_queue(boot ? JOB_BOOT : JOB_MODBUS, 0, NULL, 0
                       , rs.frame_stage, rs.frame_stage_len, data, len);
    rs.frame_stage_len = 0;
    if (!ok)
        sendf("rs485_frame_done status=%c total=%u", FRAME_REFUSED, 0);
}
DECL_COMMAND(command_rs485_frame_send, "rs485_frame_send boot=%c data=%*s");

// Diagnostics: two messages (Klipper's 64 B message limit).  Allowed in
// shutdown so a failure can be read after Klipper has stopped.
void
command_rs485_stats(uint32_t *args)
{
    sendf("rs485_stats_a jobs=%u tx_fail=%u rx_empty=%u rx_full=%u"
          " rx_bytes=%u refused=%u giveup=%u", rs.st.jobs, rs.st.tx_fail
          , rs.st.rx_empty, rs.st.rx_full, rs.st.rx_bytes, rs.st.refused
          , rs.st.giveup);
    sendf("rs485_stats_b ore=%u fe=%u ne=%u dmarx=%u dmatx=%u state=%c q=%c"
          " sr=%u cr1=%u cr3=%u de=%c ndtr=%u", rs.st.ore, rs.st.fe, rs.st.ne
          , rs.st.dma_rx_err, rs.st.dma_tx_err, rs.state, rs.q_count
          , RS485_USART->SR, RS485_USART->CR1, RS485_USART->CR3
          , (uint8_t)!!(GPIOG->ODR & (1 << 1)), RX_STREAM->NDTR);
}
DECL_COMMAND_FLAGS(command_rs485_stats, HF_IN_SHUTDOWN, "rs485_stats");

// M2 timing counters, ONE message per call (part 0-3): a read never puts
// more than one extra message into the 192 B USB transmit buffer that the
// bridge replies share.  Sums and counts keep running (the host takes
// differences; the us sums wrap every 71 min); the maxima restart when their
// part is read.  Allowed in shutdown, like rs485_stats.
static uint32_t
tm_us(uint64_t ticks)
{
    return (uint32_t)(ticks / timer_from_us(1));
}

void
command_rs485_timing(uint32_t *args)
{
    uint8_t part = args[0];
    uint32_t v[9];
    irqstatus_t flag = irq_save();
    if (part == 0) {
        v[0] = tm_us(rs.tm.busy);
        v[1] = tm_us(rs.tm.quiet);
        v[2] = tm_us(rs.tm.post);
        for (int c = 0; c < TC_NUM; c++) {
            v[3 + c] = tm_us(rs.tm.fb_max[c]);
            rs.tm.fb_max[c] = 0;
        }
    } else if (part == 1) {
        v[0] = rs.tm.fb_05[TC_POLL];
        v[1] = rs.tm.fb_1[TC_POLL];
        v[2] = rs.tm.fb_2[TC_POLL];
        v[3] = rs.tm.fb_05[TC_BLOCK];
        v[4] = rs.tm.fb_1[TC_BLOCK];
        v[5] = rs.tm.fb_2[TC_BLOCK];
        v[6] = rs.tm.none[TC_POLL];
        v[7] = rs.tm.none[TC_BLOCK];
        v[8] = rs.tm.none[TC_BED];
    } else if (part == 2) {
        for (int c = 0; c < TC_NUM; c++) {
            v[c] = tm_us(rs.tm.igap_max[c]);
            rs.tm.igap_max[c] = 0;
        }
        v[4] = rs.tm.none[TC_OTHER];
    } else {
        for (int i = 0; i < NUM_DWARFS; i++) {
            v[i] = tm_us(au.d[i].qwait_max);
            au.d[i].qwait_max = 0;
        }
    }
    irq_restore(flag);
    if (part == 0)
        sendf("rs485_timing_a busy_us=%u quiet_us=%u post_us=%u fb_poll=%u"
              " fb_blk=%u fb_bed=%u fb_oth=%u"
              , v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    else if (part == 1)
        sendf("rs485_timing_b fb05_poll=%u fb1_poll=%u fb2_poll=%u"
              " fb05_blk=%u fb1_blk=%u fb2_blk=%u none_poll=%u none_blk=%u"
              " none_bed=%u", v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]
              , v[8]);
    else if (part == 2)
        sendf("rs485_timing_c igap_poll=%u igap_blk=%u igap_bed=%u"
              " igap_oth=%u none_oth=%u", v[0], v[1], v[2], v[3], v[4]);
    else
        sendf("rs485_timing_d qw1=%u qw2=%u qw3=%u qw4=%u qw5=%u"
              , v[0], v[1], v[2], v[3], v[4]);
}
DECL_COMMAND_FLAGS(command_rs485_timing, HF_IN_SHUTDOWN, "rs485_timing part=%c");

/****************************************************************
 * Init / shutdown
 ****************************************************************/

void
rs485_init(void)
{
    enable_pclock((uint32_t)RS485_USART);
    // Not enable_pclock(): its AHB1 bit is (base - AHB1PERIPH_BASE) / 0x400
    // (src/stm32/stm32f4.c:29-31), right for GPIOx but bit 24 for DMA1,
    // whose enable is DMA1EN = bit 21 (RM0090 AHB1ENR).
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    gpio_peripheral(RS485_TX_PIN, GPIO_FUNCTION(7), 0);
    gpio_peripheral(RS485_RX_PIN, GPIO_FUNCTION(7), 1);
    rs.de = gpio_out_setup(RS485_DE_PIN, 0);
    uint32_t pclk = get_pclock_frequency((uint32_t)RS485_USART);
    RS485_USART->BRR = (pclk + RS485_BAUD / 2) / RS485_BAUD;
    RS485_USART->CR3 = 0;
    RS485_USART->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    // Same priority as SysTick (armcm_timer.c:106): the TC irq and the
    // job timer never preempt each other mid state change.
    armcm_enable_irq(USART3_IRQHandler, RS485_IRQn, 2);
    rs.last_frame_end = timer_read_time();
    rs.state = ST_IDLE;
}
DECL_INIT(rs485_init);

void
rs485_shutdown(void)
{
    sched_del_timer(&rs.timer);
    RS485_USART->CR1 &= ~USART_CR1_TCIE;
    rx_dma_stop();
    tx_dma_stop();
    bus_listen();
    rs.q_count = 0;
    rs.active = NULL;
    rs.state = ST_IDLE;
    memset(rs.bridge_stage_len, 0, sizeof(rs.bridge_stage_len));
    rs.frame_stage_len = 0;
    // autonomous polling stops with the MCU, like every host job above
    sched_del_timer(&au.timer);
    au.timer_armed = 0;
    for (int i = 0; i < NUM_DWARFS; i++)
        auto_dwarf_off(&au.d[i]);
    au.exclusive = 0;
    au.active_dwarf = 0;
    excl_sync_pending = 0;
}
DECL_SHUTDOWN(rs485_shutdown);
