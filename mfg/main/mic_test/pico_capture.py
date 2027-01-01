# ruff: noqa  (PIO assembly names are injected by rp2.asm_pio)
# MicroPython (1.22+) on a Raspberry Pi Pico. Run by mic_analyze.py; LU4H is set by mpremote exec.
# Wiring: GP2 = CLK, GP3 = DATA, GP4 = VDD (power-cycles the mic), SELECT = GND, 100 nF at the mic.
import binascii, machine, rp2, time

LU4H = globals().get('LU4H', False)
WORDS = 32768  # 1,048,576 PDM bits, 0.34 s at 3.072 MHz
machine.freq(153_600_000)


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW)
def clock():  # 50 cycles: 25 high, 25 low
    nop().side(1)[15]
    nop().side(1)[8]
    nop().side(0)[15]
    nop().side(0)[8]


@rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT, autopush=True, push_thresh=32)
def sample():  # SELECT=GND: data is valid through the low phase, take it at the rising edge
    wait(0, gpio, 2)
    wait(1, gpio, 2)
    in_(pins, 1)


buf = bytearray(WORDS * 4)  # allocated once: a temporary copy would not fit
vdd = machine.Pin(4, machine.Pin.OUT, value=0)
time.sleep_ms(200)
vdd.value(1)
time.sleep_ms(10)
# LU4H must not start in ultrasonic mode: half speed first, then change the divider without stopping
clk = rp2.StateMachine(0, clock, freq=76_800_000 if LU4H else 153_600_000, sideset_base=machine.Pin(2))
clk.active(1)
time.sleep_ms(100)
if LU4H:
    machine.mem32[0x502000C8] = 1 << 16  # PIO0 SM0_CLKDIV = 1
    time.sleep_ms(100)

rx = rp2.StateMachine(1, sample, in_base=machine.Pin(3, machine.Pin.IN))
dma = rp2.DMA()
ctrl = dma.pack_ctrl(size=2, inc_read=False, inc_write=True, treq_sel=5)  # 5 = PIO0 RX1
dma.config(read=rx, write=buf, count=WORDS, ctrl=ctrl, trigger=True)
rx.active(1)
while dma.active():
    pass
rx.active(0)
clk.active(0)
dma.close()
vdd.value(0)

print('BEGIN')
view = memoryview(buf)
for i in range(0, WORDS * 4, 768):
    print(binascii.b2a_base64(view[i:i + 768]).decode().strip())
print('END')
