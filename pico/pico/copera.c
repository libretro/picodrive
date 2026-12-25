/*
 * PicoDrive
 * Yamaha Mixt Book Player Copera
 *
 * This work is licensed under the terms of MAME license.
 * See COPYING file in the top-level directory.
 *
 * The Copera is a Pico with the sound hardware of an AdLib Gold card on the
 * cartridge bus side: a YMF262 (OPL3), a YMZ263B (MMA: two channels of PCM or
 * ADPCM fed through FIFOs, three timers and a MIDI port) and two YM7128B
 * surround processors. Copera cartridges have no Sega header; they are told
 * apart by CRC in carthw.cfg ("hw = copera").
 *
 * Its I/O sits at 0xbff800 (from the cartridges' code):
 *  - 0xbff801  MMA status (read)
 *  - 0xbff803  MMA data, channel 0
 *  - 0xbff805  MMA register number
 *  - 0xbff807  MMA data, channel 1
 *  - 0xbff820  OPL3 status (read)
 *  - 0xbff824  OPL3 register number, bank 0
 *  - 0xbff828  OPL3 data
 *  - 0xbff834  OPL3 register number, bank 1
 *  - 0xbff840  the YM7128Bs' serial interface (bit-banged)
 * The MMA's interrupt is the 68000's level 2.
 *
 * MMA registers (channel 0 alone has the timers and MIDI):
 *  - 02h-03h timer 0, 04h-05h base counter (and timer 1 in 05h's high
 *    nibble), 06h-07h timer 2 (reading 06h latches its count), 08h timer
 *    control (start bits 0-3: T0, T1, T2, base; masks in bits 4-6)
 *  - 09h playback: RST (7), R (6), L (5), FREQ (4-3), PCM (2), P/R (1), GO (0)
 *  - 0Ah volume, 0Bh FIFO, 0Ch format: DATA FMT (6-5), FIFO INT (4-2),
 *    MSK (1), ENB (0)
 *  - 0Dh MIDI control: bit 1 enables the transmit interrupt (the cartridges
 *    write 3Fh/33h to send and 35h when done), bit 5 masks the overrun one
 *  - 0Eh MIDI data
 * Status: OV (7), T2-T0 (6-4), TRQ (3), RRQ (2), FIF1 (1), FIF0 (0). Reading
 * it clears everything but RRQ.
 *
 * The cartridges send their MIDI bytes from the transmit interrupt and wait
 * until the queue is empty, so the transmitter has to finish each byte in
 * its time (10 bits at 31250 baud) and raise TRQ.
 */
#include "../pico_int.h"
#include "../memory.h"
#include "../sound/ymf262.h"

#define MMA_CLOCK     529200          // 16.9344 MHz / 32
#define MMA_RATE      44100           // 12 MMA ticks
#define MMA_FIFO      128
#define MIDI_BYTE_TICKS (MMA_CLOCK * 10 / 31250)

#define ST_FIF0 0x01
#define ST_FIF1 0x02
#define ST_RRQ  0x04
#define ST_TRQ  0x08
#define ST_T0   0x10
#define ST_T1   0x20
#define ST_T2   0x40
#define ST_OV   0x80

#define OPL3_CLOCK    (OSC_NTSC / 15 * 4) // 14.31818 MHz

struct copera_timer {
  u8  running;
  u32 left;   // MMA ticks to the next expiry
  u32 period;
};

struct copera_chan {
  u8  regs[16];
  u8  fifo[MMA_FIFO];
  u8  fifo_rd, fifo_len;
  u8  low_nibble;  // ADPCM: the low nibble of the current byte is next
  u8  cur;         // ADPCM: the current byte
  s16 out;         // the DAC's level
  s16 pad;
  s32 adpcm_pred, adpcm_step;
  u32 countdown;   // MMA 44.1 kHz frames to the next sample
};

static struct {
  u8  index;
  u8  status;
  u8  opl_addr_hi; // bank of the last OPL3 register number
  u8  ym7128_port;
  u16 opl_addr;
  u16 timer0_latch, base_latch, timer2_latch, timer2_read;
  u8  timer1_latch;
  u8  midi_busy;
  u16 pad;
  u32 midi_left;   // MMA ticks until the byte being sent is out
  u32 tick_frac;   // Q16 MMA ticks owed to the next line
  u32 frame_frac;  // MMA ticks towards the next 44.1 kHz frame
  struct copera_timer timers[4]; // T0, base, T1, T2
  struct copera_chan ch[2];
  u8  opl_regs[0x200];
} cop;

int PicoCopera;
static void *opl3;
static int opl3_rate;

// MMA output at 44.1 kHz, collected during a frame and resampled at its end
#define MMA_BUF_LEN (MMA_RATE / 50 + 64)
static s16 mma_buf[MMA_BUF_LEN * 2];
static int mma_buf_len;

// OPL3 output already rendered in this frame, in output samples
static int opl_pos;
static OPL3SAMPLE opl_tmp[4][1024];

static int copera_irq_pending(void)
{
  u8 s = cop.status;
  u8 *r = cop.ch[0].regs;
  return ((s & ST_FIF0) && !(r[0xc] & 2))
      || ((s & ST_FIF1) && !(cop.ch[1].regs[0xc] & 2))
      || ((s & ST_T0) && !(r[8] & 0x10))
      || ((s & ST_T1) && !(r[8] & 0x20))
      || ((s & ST_T2) && !(r[8] & 0x40))
      || ((s & ST_OV) && !(r[0xd] & 0x20))
      || ((s & ST_TRQ) && (r[0xd] & 0x02));
}

static void copera_irq_update(void)
{
  if (copera_irq_pending()) {
    if (SekIrqLevel < 2)
      SekInterrupt(2);
  } else if (SekIrqLevel == 2)
    SekInterrupt(0);
}

PICO_INTERNAL int PicoCoperaIrqAck(void)
{
  return copera_irq_pending() ? 2 : 0;
}

/* OPL3 */

static void opl3_render(int to)
{
  OPL3SAMPLE *bufs[4] = { opl_tmp[0], opl_tmp[1], opl_tmp[2], opl_tmp[3] };
  s16 *out;
  int len, i, stereo = PicoIn.opt & POPT_EN_STEREO ? 1 : 0;

  if (opl3 == NULL || PicoIn.sndOut == NULL)
    return;
  if (to > Pico.snd.len_use)
    to = Pico.snd.len_use;
  out = PicoIn.sndOut + (opl_pos << stereo);
  while (opl_pos < to) {
    len = to - opl_pos;
    if (len > 1024)
      len = 1024;
    ymf262_update_one(opl3, bufs, len);
    for (i = 0; i < len; i++) {
      // A and C left, B and D right; the OPL3's output is quiet next to
      // the PCM, so it is doubled
      s32 l = (opl_tmp[0][i] + opl_tmp[2][i]) * 2;
      s32 r = (opl_tmp[1][i] + opl_tmp[3][i]) * 2;
      if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
      if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
      if (stereo) {
        *out++ += l;
        *out++ += r;
      } else
        *out++ += (l + r) >> 1;
    }
    opl_pos += len;
  }
}

static void opl3_catch_up(void)
{
  int lines = Pico.m.pal ? 313 : 262;
  opl3_render(Pico.snd.len_use * Pico.m.scanline / lines);
}

static void opl3_write(int reg, int val)
{
  opl3_catch_up();
  cop.opl_regs[reg & 0x1ff] = val;
  if (opl3) {
    ymf262_write(opl3, reg & 0x100 ? 2 : 0, reg & 0xff);
    ymf262_write(opl3, reg & 0x100 ? 3 : 1, val);
  }
}

static void opl3_setup(void)
{
  int r;

  if (opl3 != NULL && opl3_rate == PicoIn.sndRate)
    return;
  if (opl3 != NULL)
    ymf262_shutdown(opl3);
  opl3_rate = PicoIn.sndRate;
  opl3 = ymf262_init(OPL3_CLOCK, opl3_rate > 0 ? opl3_rate : 44100);
  if (opl3 == NULL)
    return;
  ymf262_reset_chip(opl3);
  // the OPL3 enable first, so the other bank's registers take
  ymf262_write(opl3, 2, 0x05);
  ymf262_write(opl3, 3, cop.opl_regs[0x105]);
  for (r = 0; r < 0x200; r++) {
    if (r == 0x105 || (r & 0xff) == 0x04)
      continue;
    ymf262_write(opl3, r & 0x100 ? 2 : 0, r & 0xff);
    ymf262_write(opl3, r & 0x100 ? 3 : 1, cop.opl_regs[r]);
  }
}

/* MMA */

static void timer_start(struct copera_timer *t, u32 period)
{
  t->running = 1;
  t->period = period ? period : 1;
  t->left = t->period;
}

static u32 base_period(void)
{
  return cop.base_latch ? cop.base_latch : 4096;
}

static void mma_timer_control(u8 v)
{
  u8 rising = v & ~cop.ch[0].regs[8];
  if (rising & 1)
    timer_start(&cop.timers[0], cop.timer0_latch ? cop.timer0_latch : 65536);
  if (rising & 8)
    timer_start(&cop.timers[1], base_period());
  if (rising & 2)
    timer_start(&cop.timers[2], (cop.timer1_latch ? cop.timer1_latch : 16) * base_period());
  if (rising & 4)
    timer_start(&cop.timers[3], (cop.timer2_latch ? cop.timer2_latch : 65536) * base_period());
  if (!(v & 1)) cop.timers[0].running = 0;
  if (!(v & 8)) cop.timers[1].running = 0;
  if (!(v & 2)) cop.timers[2].running = 0;
  if (!(v & 4)) cop.timers[3].running = 0;
}

static int timer_run(struct copera_timer *t, u32 ticks)
{
  int fired = 0;
  if (!t->running)
    return 0;
  while (ticks >= t->left) {
    ticks -= t->left;
    t->left = t->period;
    fired = 1;
  }
  t->left -= ticks;
  return fired;
}

static void mma_run_timers(u32 ticks)
{
  if (timer_run(&cop.timers[0], ticks))
    cop.status |= ST_T0;
  // timers 1 and 2 count the base counter's periods
  if (cop.timers[1].running) {
    timer_run(&cop.timers[1], ticks);
    if (timer_run(&cop.timers[2], ticks))
      cop.status |= ST_T1;
    if (timer_run(&cop.timers[3], ticks))
      cop.status |= ST_T2;
  }
}

static void chan_reset(struct copera_chan *c)
{
  c->fifo_rd = c->fifo_len = 0;
  c->low_nibble = 0;
  c->out = 0;
  c->adpcm_pred = 0;
  c->adpcm_step = 127;
}

static int chan_playing(struct copera_chan *c)
{
  return (c->regs[9] & 0x81) == 0x01;
}

// the channel's sample period in 44.1 kHz frames
static u32 chan_period(u8 r9)
{
  static const u8 pcm[4] = { 1, 2, 4, 6 }, adpcm[4] = { 2, 4, 6, 8 };
  int n = (r9 >> 3) & 3;
  return r9 & 4 ? pcm[n] : adpcm[n];
}

static int fifo_level(u8 rc)
{
  return (7 - ((rc >> 2) & 7)) * 16;
}

static void fifo_push(struct copera_chan *c, u8 v)
{
  if (c->fifo_len < MMA_FIFO) {
    c->fifo[(c->fifo_rd + c->fifo_len) & (MMA_FIFO-1)] = v;
    c->fifo_len++;
  }
}

static int fifo_pop(struct copera_chan *c)
{
  int v;
  if (c->fifo_len == 0)
    return -1;
  v = c->fifo[c->fifo_rd];
  c->fifo_rd = (c->fifo_rd + 1) & (MMA_FIFO-1);
  c->fifo_len--;
  return v;
}

static s16 adpcm_decode(struct copera_chan *c, int code)
{
  static const int adjust[8] = { 57, 57, 57, 57, 77, 102, 128, 153 };
  int mag = code & 7;
  int delta = ((mag * 2 + 1) * c->adpcm_step) >> 3;
  c->adpcm_pred += code & 8 ? -delta : delta;
  if (c->adpcm_pred > 32767) c->adpcm_pred = 32767;
  if (c->adpcm_pred < -32768) c->adpcm_pred = -32768;
  c->adpcm_step = (c->adpcm_step * adjust[mag]) >> 6;
  if (c->adpcm_step < 127) c->adpcm_step = 127;
  if (c->adpcm_step > 24576) c->adpcm_step = 24576;
  return c->adpcm_pred;
}

// one sample of a playing channel; 0 if the FIFO ran dry
static int chan_take_sample(struct copera_chan *c)
{
  u8 r9 = c->regs[9], rc = c->regs[0xc];
  int b0, b1;

  if (!(r9 & 2)) {
    // recording: the microphone is silent
    fifo_push(c, r9 & 4 ? 0x00 : 0x80);
    return c->fifo_len < MMA_FIFO;
  }
  if (!(r9 & 4)) {
    // ADPCM, the high nibble first
    if (!c->low_nibble) {
      if ((b0 = fifo_pop(c)) < 0)
        return 0;
      c->cur = b0;
      c->out = adpcm_decode(c, b0 >> 4);
    } else
      c->out = adpcm_decode(c, c->cur & 0xf);
    c->low_nibble ^= 1;
    return 1;
  }
  switch ((rc >> 5) & 3) {
  case 1: // 8 LSBs, then the 4 MSBs
    if (c->fifo_len < 2) return 0;
    b0 = fifo_pop(c); b1 = fifo_pop(c);
    c->out = (s16)(((b1 << 8) | b0) << 4);
    break;
  case 2: // the 4 LSBs in the high nibble, then the 8 MSBs
    if (c->fifo_len < 2) return 0;
    b0 = fifo_pop(c); b1 = fifo_pop(c);
    c->out = (s16)((b1 << 8) | (b0 & 0xf0));
    break;
  default: // the 8 MSBs
    if ((b0 = fifo_pop(c)) < 0) return 0;
    c->out = (s16)((s8)b0 << 8);
    break;
  }
  return 1;
}

static void mma_frame(void)
{
  int ch, l = 0, r = 0;

  for (ch = 0; ch < 2; ch++) {
    struct copera_chan *c = &cop.ch[ch];
    if (!chan_playing(c))
      continue;
    if (c->countdown > 1) {
      c->countdown--;
      continue;
    }
    c->countdown = chan_period(c->regs[9]);
    if (!chan_take_sample(c))
      cop.status |= ST_OV;
    if (c->regs[9] & 2) {
      if (c->fifo_len < fifo_level(c->regs[0xc]))
        cop.status |= 1 << ch;
    } else if (c->fifo_len >= MMA_FIFO - fifo_level(c->regs[0xc]))
      cop.status |= 1 << ch;
  }
  for (ch = 0; ch < 2; ch++) {
    struct copera_chan *c = &cop.ch[ch];
    int v;
    if (!chan_playing(c) || !(c->regs[9] & 2))
      continue;
    v = c->out * c->regs[0xa] / 255;
    if (c->regs[9] & 0x20) l += v;
    if (c->regs[9] & 0x40) r += v;
  }
  if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
  if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
  if (mma_buf_len < MMA_BUF_LEN) {
    mma_buf[mma_buf_len*2]   = l / 2;
    mma_buf[mma_buf_len*2+1] = r / 2;
    mma_buf_len++;
  }
}

static void mma_run(u32 ticks)
{
  mma_run_timers(ticks);

  if (cop.midi_busy) {
    if (ticks >= cop.midi_left) {
      cop.midi_busy = 0;
      cop.status |= ST_TRQ;
    } else
      cop.midi_left -= ticks;
  }

  cop.frame_frac += ticks;
  while (cop.frame_frac >= MMA_CLOCK / MMA_RATE) {
    cop.frame_frac -= MMA_CLOCK / MMA_RATE;
    mma_frame();
  }
}

static u8 mma_read_status(void)
{
  u8 s = cop.status;
  cop.status &= ST_RRQ;
  copera_irq_update();
  return s;
}

static u8 mma_read_data(int ch)
{
  struct copera_chan *c = &cop.ch[ch];
  int reg = cop.index;
  int v;

  if (reg >= 0xf)
    return 0xff;
  if (ch == 0 && reg == 6) {
    struct copera_timer *t = &cop.timers[3];
    cop.timer2_read = t->running ? (t->left + base_period() - 1) / base_period()
                                 : cop.timer2_latch;
    return cop.timer2_read;
  }
  if (ch == 0 && reg == 7)
    return cop.timer2_read >> 8;
  if (reg == 0xb && !(c->regs[9] & 2)) {
    // recording: the CPU empties the FIFO
    if ((v = fifo_pop(c)) >= 0)
      c->regs[0xb] = v;
  }
  return c->regs[reg];
}

static void mma_write_data(int ch, u8 v)
{
  struct copera_chan *c = &cop.ch[ch];
  int reg = cop.index;
  u8 old;

  if (reg >= 0xf)
    return;
  if (ch == 0) {
    switch (reg) {
    case 2: cop.timer0_latch = (cop.timer0_latch & 0xff00) | v; break;
    case 3: cop.timer0_latch = (cop.timer0_latch & 0x00ff) | (v << 8); break;
    case 4: cop.base_latch = (cop.base_latch & 0xf00) | v; break;
    case 5: cop.base_latch = (cop.base_latch & 0xff) | ((v & 0xf) << 8);
            cop.timer1_latch = v >> 4; break;
    case 6: cop.timer2_latch = (cop.timer2_latch & 0xff00) | v; break;
    case 7: cop.timer2_latch = (cop.timer2_latch & 0x00ff) | (v << 8); break;
    case 8: mma_timer_control(v); break;
    case 0xe:
      // MIDI out: nothing is connected, the byte just takes its time
      cop.status &= ~ST_TRQ;
      cop.midi_busy = 1;
      cop.midi_left = MIDI_BYTE_TICKS;
      break;
    }
  }
  old = c->regs[reg];
  c->regs[reg] = v;
  switch (reg) {
  case 9:
    if (v & 0x80) {
      chan_reset(c);
      cop.status &= ~(1 << ch);
    } else if ((v & 3) == 3 && (old & 3) != 3)
      c->countdown = chan_period(v);
    if ((v ^ old) & 6) {
      c->adpcm_pred = 0;
      c->adpcm_step = 127;
      c->low_nibble = 0;
    }
    break;
  case 0xb:
    fifo_push(c, v);
    break;
  }
  copera_irq_update();
}

/* memory */

static u32 copera_read8(u32 a)
{
  u32 d = 0xff;

  switch (a & 0xffff) {
  case 0xf801: d = mma_read_status(); break;
  case 0xf803: d = mma_read_data(0); break;
  case 0xf805: d = cop.status; break;
  case 0xf807: d = mma_read_data(1); break;
  case 0xf820: d = opl3 ? ymf262_read(opl3, 0) : 0; break;
  case 0xf840: d = cop.ym7128_port; break;
  default:
    elprintf(EL_UIO, "copera: unmapped r8 [%06x] @%06x", a, SekPc);
    break;
  }
  return d & 0xff;
}

static u32 copera_read16(u32 a)
{
  return copera_read8(a | 1) | (copera_read8(a & ~1) << 8);
}

static void copera_write8(u32 a, u32 d)
{
  d &= 0xff;
  switch (a & 0xffff) {
  case 0xf801: break;
  case 0xf803: mma_write_data(0, d); break;
  case 0xf805: cop.index = d; break;
  case 0xf807: mma_write_data(1, d); break;
  case 0xf824: cop.opl_addr = d; break;
  case 0xf834: cop.opl_addr = 0x100 | d; break;
  case 0xf828: opl3_write(cop.opl_addr, d); break;
  case 0xf840:
    // the YM7128Bs' serial lines; their surround effect is not emulated
    cop.ym7128_port = d;
    break;
  default:
    elprintf(EL_UIO, "copera: unmapped w8 [%06x] %02x @%06x", a, d, SekPc);
    break;
  }
}

static void copera_write16(u32 a, u32 d)
{
  copera_write8(a & ~1, d >> 8);
  copera_write8(a | 1, d);
}

static void copera_mem_setup(void)
{
  cpu68k_map_set(m68k_read8_map,   0xbf0000, 0xbfffff, copera_read8, 1);
  cpu68k_map_set(m68k_read16_map,  0xbf0000, 0xbfffff, copera_read16, 1);
  cpu68k_map_set(m68k_write8_map,  0xbf0000, 0xbfffff, copera_write8, 1);
  cpu68k_map_set(m68k_write16_map, 0xbf0000, 0xbfffff, copera_write16, 1);
}

/* timing, sound */

PICO_INTERNAL void PicoCoperaLine(void)
{
  int lines = Pico.m.pal ? 313 : 262;
  int fps = Pico.m.pal ? 50 : 60;
  u32 ticks;

  cop.tick_frac += (u32)(((u64)MMA_CLOCK << 16) / (fps * lines));
  ticks = cop.tick_frac >> 16;
  cop.tick_frac &= 0xffff;
  mma_run(ticks);
  copera_irq_update();
}

PICO_INTERNAL void PicoCoperaUpdate(short *buffer, int length, int stereo)
{
  int i;

  // the rest of the OPL3, then the MMA resampled from 44.1 kHz
  opl3_render(length);
  opl_pos = 0;

  if (buffer != NULL && mma_buf_len > 0) {
    for (i = 0; i < length; i++) {
      int j = i * mma_buf_len / length;
      int l = mma_buf[j*2], r = mma_buf[j*2+1];
      if (stereo) {
        *buffer++ += l;
        *buffer++ += r;
      } else
        *buffer++ += (l + r) >> 1;
    }
  }
  mma_buf_len = 0;
}

PICO_INTERNAL void PicoCoperaReset(void)
{
  memset(&cop, 0, sizeof(cop));
  chan_reset(&cop.ch[0]);
  chan_reset(&cop.ch[1]);
  cop.ch[0].regs[0xc] = cop.ch[1].regs[0xc] = 2; // FIFO interrupts masked
  cop.ch[0].regs[8] = 0x70;                       // timer interrupts masked
  cop.ch[0].regs[0xd] = 0x20;
  mma_buf_len = 0;
  opl_pos = 0;
  if (opl3)
    ymf262_reset_chip(opl3);
}

PICO_INTERNAL void PicoCoperaRerate(void)
{
  opl3_setup();
  opl_pos = 0;
}

static void copera_statef(void)
{
  // the OPL3 is restored from its registers
  if (opl3) {
    ymf262_shutdown(opl3);
    opl3 = NULL;
  }
  opl3_setup();
  opl_pos = 0;
  mma_buf_len = 0;
  copera_irq_update();
}

static void copera_unload(void)
{
  if (opl3)
    ymf262_shutdown(opl3);
  opl3 = NULL;
  PicoCopera = 0;
}

static carthw_state_chunk copera_state[] =
{
  { CHUNK_CARTHW, sizeof(cop), &cop },
  { 0,            0,           NULL }
};

void carthw_copera_startup(void)
{
  elprintf(EL_STATUS, "Copera startup");
  PicoIn.AHW = PAHW_PICO;
  PicoCopera = 1;
  memset(&cop, 0, sizeof(cop));

  PicoCartMemSetup   = copera_mem_setup;
  PicoLoadStateHook  = copera_statef;
  PicoCartUnloadHook = copera_unload;
  carthw_chunks      = copera_state;
}
