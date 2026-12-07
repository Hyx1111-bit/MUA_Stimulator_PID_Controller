How it works
Purpose

This chip is the feedback controller of a closed-loop cortical visual prosthesis. The feedback signal is multi-unit activity (MUA) recorded at the stimulation site. For each stimulation channel the chip compares the measured MUA level with a target level. It then computes the next stimulation command with a discrete-time PID law. The aim is to hold the evoked neural response at the target as conditions drift (for example adaptation, or changes at the electrode-tissue interface), instead of delivering a fixed open-loop stimulus.

The chip controls 4 independent channels. All four share one PID datapath (time-multiplexed), and each channel keeps its own controller state and its own gains.

System overview

Three devices share one synchronous serial bus. They all use the same SCLK and CS_n.

Master board (SPI master). It drives SCLK and CS_n. It sends the measured value (Bs) and the target value (Ds) on MOSI_PID, and receives the stimulation command (Ss) and the error (Es) on MISO_PID.
AI block (gain adaptation). It sends PID gain updates on its own serial output MISO_AI, which this chip listens to. It can also monitor MISO_PID to see Ss and Es.
This chip (SPI slave). It decodes the incoming frames, runs the PID update, and returns the result.
                    SCLK, CS_n (from master)
                            |
                 +----------v-----------+  Bs, Ds, ch   +---------------------+
 MOSI_PID  ----->|  SPI slave           |-------------->|  PID datapath       |
 (master)        |  PID_SPI_Slave_      |  kp/ki/kd, ch |  one shared ALU,    |
 MISO_AI   ----->|  Interface           |-------------->|  per-channel state  |
 (AI block)      |                      |  Ss, Es, ch   |  and gains (x4)     |
 MISO_PID  <-----|                      |<--------------|  PID_Algorithm      |
 (to master, AI) +----------------------+               +---------------------+
Pins
Pin	Signal	Dir	Function
clk	SCLK	in	Serial clock from the master. This is the only clock in the design. Nominal 2^20 Hz = 1.048576 MHz
ui[0]	CS_n	in	Frame sync. High for one SCLK period at the end of every 16-bit frame
ui[1]	MOSI_PID	in	Bs / Ds frames from the master
ui[2]	MISO_AI	in	Gain frames from the AI block
uo[0]	MISO_PID	out	Ss / Es frames to the master and the AI block
uo[7:1]	-	out	Unused, driven 0
uio[7:0]	-	-	Unused, all configured as inputs
rst_n, ena	-	in	Not used. The design has no reset (see "Power-up state")
Bus protocol
SPI mode 0, MSB first, 16-bit frames. MOSI_PID, MISO_AI and CS_n change on the falling edge of SCLK, and the chip samples them on the rising edge. MISO_PID changes on the falling edge, and the master samples it on the rising edge.
A frame is the 16 bits sampled on 16 consecutive rising edges. The last bit (D0) is the one sampled on the rising edge at which CS_n is high. CS_n is therefore low for 15 SCLK periods (D15...D1) and high for 1 period (D0).
The MOSI_PID frame and the MISO_AI frame of a window are decoded together, at the same CS_n-high edge.
At the falling edge that follows the CS_n-high edge, the chip loads its next MISO_PID word. That word goes out in the next 16-bit window, aligned to the input frames:
rising edge in window   1    2    3   ...   15   16  | 1 (next window)
CS_n                    0    0    0   ...    0    1  | 0
MOSI_PID, MISO_AI      D15  D14  D13  ...   D1   D0  | D15
MISO_PID               D15  D14  D13  ...   D1   D0  | D15
                       (word loaded at the end of the previous window)

Bus rule. The chip treats every rising edge with CS_n high as the end of a frame. While SCLK is running, CS_n must therefore never be high on two consecutive rising edges. When there is nothing to send, either:

keep framing continuously with null frames (MOSI_PID with D10 = 0, MISO_AI with select = 00), or
stop SCLK between frames.

If CS_n is held high while SCLK keeps running, the contents of the shift registers are decoded again at every edge. In simulation this produced spurious Ds updates and gain writes on arbitrary channels. Hold MOSI_PID and MISO_AI low whenever the bus is idle.

Frame formats

MOSI_PID (master to chip)

Bits	Field	Meaning
D15:D14	type	00 = Bs, 01 = Ds, 10 / 11 = reserved (no action)
D13:D11	ch	Channel. Only D12:D11 are used, so channels 4-7 alias to 0-3. Ignored in Bs frames
D10	valid	1 = act on the frame, 0 = null frame
D9:D8	-	Reserved, write 0
D7:D0	data	Signed 8-bit (two's complement)

MISO_AI (AI block to chip)

Bits	Field	Meaning
D15:D14	select	00 = none (null frame), 01 = kp, 10 = ki, 11 = kd
D13:D11	ch	Channel. Only D12:D11 are used (4-7 alias to 0-3)
D10:D6	code	Gain code, unsigned, 0-31
D5:D3	shift	Right shift, 0-7
D2:D0	-	Don't care

One gain is written per frame. A gain written in the same frame as a Ds frame for the same channel is already used for that update.

MISO_PID (chip to master and AI block)

Bits	Field	Meaning
D15:D14	type	00 = Ss, 01 = Es
D13:D11	ch	Channel of the reported update (0-3; D13 is always 0)
D10	-	Always 1
D9:D8	-	Always 00
D7:D0	value	Signed 8-bit

Each MISO_PID frame carries one of the two results of the latest update, and successive frames alternate between Ss and Es. The phase of this alternation is arbitrary after power-up, so receivers must decode the type field (D15:D14) rather than count frames.

Signals
Name	Meaning
Bs	Feedback value: the measured MUA level. There is one Bs register shared by all channels, so the channel field of a Bs frame is ignored. Send Bs before the Ds of each channel whenever it differs between channels
Ds	Target (desired) MUA level for channel ch. Every valid Ds frame triggers one PID update of that channel
Es	Error of the latest update, e = sat8(Ds - Bs)
Ss	Stimulation command of the latest update

All four are signed 8-bit integers in [-128, +127]. The master board does the scaling to physical units (MUA envelope, stimulation amplitude).

Control law

Each valid Ds frame for channel c performs one update n of that channel. The code and shift of each gain are (kp, sp), (ki, si) and (kd, sd), and the effective gain is K = code / 2^shift. The operators are:

R(x, s)  = floor((x + 2^(s-1)) / 2^s)  for s > 0,   R(x, 0) = x     (round half up)
sat_N(x) = x clamped to [-2^(N-1), 2^(N-1) - 1]
L(x)     = R(x, 6) if |x| >= 32, else 0                             (integrator leak)

and the update is:

e[n]  = sat_8( Ds - Bs )
P[n]  = sat_10( R(kp * e[n], sp) )
I[n]  = sat_8( I[n-1] - L(I[n-1]) + sat_10( R(ki * e[n], si) ) )
D[n]  = sat_8( D[n-1] - R(D[n-1], 2) + sat_10( R(kd * (e[n] - e[n-1]), sd) ) )
Ss[n] = sat_8( P[n] + I[n] + D[n] )
Es[n] = e[n]

I[n], D[n] and e[n] are stored as the channel's state. Leaving out rounding and saturation, the controller transfer function is:

C(z) = Ss(z) / E(z) = Kp + Ki / (1 - a z^-1) + Kd (1 - z^-1) / (1 - 0.75 z^-1)

a = 1           for |I| < 32
a = 1 - 2^-6    for |I| >= 32

Properties:

Gains. K = code / 2^shift, so each gain is 0 or lies between 1/128 and 31. The gains are unsigned, so the controller is direct-acting: a positive error (target above measurement) increases Ss. If the plant is inverting, swap the roles of Ds and Bs at the master.
Integral term. Ki is a gain per update. The equivalent continuous integral gain is Ki / Ts, where Ts is the update period of the channel. Below |I| = 32 the integrator is ideal. At or above |I| = 32 it leaks by about I/64 per update (time constant about 63.5 updates). With zero error, a saturated integrator relaxes to +31 or -32 within 80 updates and then holds. Together with the clamp of I to [-128, 127], this is the anti-windup mechanism.
Integrator dead zone. R(ki * e, si) is 0 whenever -2^(si-1) <= ki * e < 2^(si-1). With si > 0, integration therefore stops for errors smaller than about 2^(si-1) / ki, and the residual steady-state error is bounded by this, not zero. Use the smallest shift that gives the gain resolution you need.
Derivative term. It acts on the error, with a first-order filter pole at z = 0.75 (time constant about 3.5 updates). Under constant error the stored D settles to a rounding residual in {-2, -1, 0, +1} LSB, not exactly 0.
Word lengths. The products are kept at full width (14 bits for P and I, 15 bits for D). P is clamped to 10 bits. I and D are clamped to 8 bits, and the output Ss is clamped to 8 bits.
Channel aliasing. Only channels 0-3 exist. A frame addressed to channel 4-7 acts on channel (ch mod 4), and MISO_PID reports the channel as 0-3.
Timing
Quantity	Value at SCLK = 2^20 Hz
SCLK period	953.7 ns (timing closed at 954 ns)
Frame	16 SCLK = 15.26 µs, 65,536 frames/s
Result latency	The Ss and Es of a Ds frame sent in window N are output in windows N+2 and N+3, one in each, in an order set by the Ss/Es phase. The first complete word arrives 32 SCLK = 30.5 µs after the D0 of the Ds frame. If another Ds frame is sent in window N+1, window N+3 carries the newer result instead
Update rate	Each update takes 2 frames (Bs + Ds). That gives 32,768 updates/s in total, or 8,192 updates/s per channel with 4 channels in round robin (Ts = 122.07 µs). With this schedule both Ss and Es of every update appear on MISO_PID
Filter time constants at Ts = 122.07 µs	D filter about 0.42 ms. Integrator leak about 7.75 ms

The logic is fully static, so SCLK can be run at any lower frequency, including single-stepping. All times above scale with 1/f_SCLK.

Inside the chip, rising edges deserialise and decode frames and latch Bs, Ds and gains. Falling edges compute the PID result, write the channel state and shift out MISO_PID. The PID arithmetic therefore has half an SCLK period to settle.

Power-up state

There is no reset: rst_n and ena are not connected to any logic. After power-up every register holds an unknown value. That includes all gains, the I, D and e[n-1] state of every channel, Bs, the MISO_PID holding registers and the Ss/Es phase. The initial values set by the parameters in PID_Algorithm.v (KP_INIT etc.) apply only to FPGA builds and simulation. They are not present in the ASIC. The host must initialise the chip as described in "How to test".

How to test
Power-up initialisation (required)
Start SCLK with normal CS_n framing and send at least two null frames (MOSI_PID = 0x0000, MISO_AI = 0x0000). This flushes the random contents of the shift registers.
Write all 12 gains (4 channels x kp, ki, kd) through MISO_AI.
Clear the I and D state of each channel:
With all gains of the channel set to 0, run 32 updates with Ds = Bs (e = 0), and keep the last Ss.
Set ki to code 1, shift 0.
Run one update with Ds - Bs = -Ss.
Set ki back to 0.
From any power-up state this leaves |I| <= 3 and |D| <= 3 LSB (checked against a bit-exact model of the RTL).
Load the operating gains.

In closed-loop use the state would converge anyway. Step 3 makes bench results repeatable.

Bench test with the Tiny Tapeout demo board

No external hardware is needed. The demo board's RP2 microcontroller acts as both the master and the AI block: it bit-bangs SCLK on the project clock and CS_n, MOSI_PID and MISO_AI on ui[2:0], and reads MISO_PID on uo[0]. The script below uses the ttboard MicroPython SDK.

python
from ttboard.demoboard import DemoBoard, RPMode

tt = DemoBoard.get()
tt.shuttle.tt_um_hyx_MUA_Stimulator.enable()
tt.mode = RPMode.ASIC_RP_CONTROL
tt.uio_oe_pico.value = 0          # uio pins not used
tt.clock_project_stop()           # SCLK is bit-banged below
tt.ui_in.value = 0

BS, DS = 0, 1                     # MOSI_PID frame types
KP, KI, KD = 1, 2, 3              # MISO_AI select codes

def s8(x):
    return x - 256 if x & 0x80 else x

def pid_word(typ, ch, data):      # MOSI_PID frame with valid = 1
    return (typ << 14) | (ch << 11) | (1 << 10) | (data & 0xFF)

def gain_word(sel, ch, code, shift):
    return (sel << 14) | (ch << 11) | (code << 6) | (shift << 3)

def xfer(mosi=0, ai=0):
    """Clock one 16-bit frame; return the MISO_PID word received in it."""
    rx = 0
    for b in range(15, -1, -1):
        cs_n = 1 if b == 0 else 0            # CS_n high only while D0 is sampled
        tt.ui_in.value = cs_n | (((mosi >> b) & 1) << 1) | (((ai >> b) & 1) << 2)
        rx = (rx << 1) | (int(tt.uo_out.value) & 1)   # MISO_PID is valid before the rising edge
        tt.clock_project_once()              # rising edge (sample), then falling edge (shift)
    return rx

def set_gain(ch, sel, code, shift):
    xfer(0, gain_word(sel, ch, code, shift))

def update(ch, bs, ds):
    """Bs frame, Ds frame for channel ch, three null frames. Returns (Ss, Es, ch)."""
    xfer(pid_word(BS, 0, bs))
    xfer(pid_word(DS, ch, ds))
    words = [xfer() for _ in range(3)][1:]   # result arrives 2 and 3 frames after Ds
    out = {}
    for w in words:
        out['Ss' if (w >> 14) == 0 else 'Es'] = s8(w & 0xFF)
    return out['Ss'], out['Es'], (words[0] >> 11) & 7

# ---- power-up initialisation ----
xfer(); xfer()                                   # flush shift registers
for ch in range(4):
    for sel in (KP, KI, KD):
        set_gain(ch, sel, 0, 0)                  # all gains 0
for ch in range(4):                              # clear I and D state
    for _ in range(32):
        ss, es, _ = update(ch, 0, 0)
    set_gain(ch, KI, 1, 0)
    update(ch, 0, min(127, -ss))
    set_gain(ch, KI, 0, 0)

# ---- test 1: error path and channel tag ----
print(update(1, 10, 30))       # Es = 20, ch = 1

# ---- test 2: proportional gain, Kp = 8 / 2^2 = 2 on channel 1 ----
set_gain(1, KP, 8, 2)
update(1, 10, 10)
ref = update(1, 10, 10)[0]
print(update(1, 10, 30)[0] - ref)   # exactly 40 (= Kp x 20)

# ---- test 3: integrator, Ki = 1 on channel 2 ----
set_gain(2, KI, 1, 0)
print([update(2, 0, 5)[0] for _ in range(5)])   # Ss rises by exactly 5 per update
set_gain(2, KI, 0, 0)

# ---- test 4: derivative, Kd = 1 on channel 3, error step 0 -> 40 ----
set_gain(3, KD, 1, 0)
print([update(3, 0, v)[0] for v in (0, 40, 40, 40, 40, 40)])
# about 0, 40, 30, 22, 16, 12 (each within the +-3 LSB residual state)

# ---- test 5: saturation and channel aliasing, Kp = 31 on channel 1 ----
set_gain(1, KP, 31, 0)
print(update(1, -128, 127))    # Es = 127, Ss = 127
print(update(1, 127, -128))    # Es = -128, Ss = -128
print(update(5, 0, 1))         # channel 5 aliases to 1: ch = 1, Ss about 31

Further checks:

Channel independence. Give each channel a different Kp, interleave updates across channels, and confirm that each Ss follows its own channel's gain.
Integrator leak. Drive I into saturation with a large positive error, then hold e = 0. Ss should relax towards +31 within about 80 updates and then stay constant.
Simulation

The cocotb testbench in test/ runs with make -B (RTL) or make -B GATES=yes (gate level). The SPI registers have no reset, so MISO_PID is X in simulation unless the testbench first initialises those registers. The provided test only checks the idle state of the unused outputs.

External hardware

For the bench test: none. The Tiny Tapeout demo board provides SCLK, CS_n, MOSI_PID and MISO_AI, and reads MISO_PID.

In the target closed-loop system:

SPI master (microcontroller or FPGA). It generates SCLK (nominally 2^20 Hz) and CS_n, sends Bs and Ds, and maps Ss to a stimulation amplitude. In this system SCLK drives the project clock input, so on the demo board the RP2's own clock output must be disabled.
Neural recording front end with MUA extraction, for example band-pass filtering, rectification and smoothing. It runs on the master side and produces the Bs values.
AI / gain-adaptation block. It drives MISO_AI on the shared SCLK and CS_n, and can read MISO_PID.
Current-controlled stimulator and electrode array. These are driven by the master from Ss.
