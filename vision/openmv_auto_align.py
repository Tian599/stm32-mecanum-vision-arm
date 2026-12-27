import sensor
import image
import time
from pyb import UART, LED

# OpenMV -> STM32 protocol:
#   A<cx>X<cy>Y : target found, cx/cy are pixel coordinates in QVGA.
#   Q           : target lost.
#
# STM32 UART4 is initialized at 115200 baud. On OpenMV UART3 is usually P4(TX)
# and P5(RX). Connect OpenMV P4 to STM32 UART4 RX, and share GND.

TARGET_THRESHOLD = (15, 58, 39, 74, 18, 62)
MIN_PIXELS = 80
MIN_AREA = 80
SEND_INTERVAL_MS = 40

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)  # 320 x 240; STM32 center is 160,120.
sensor.skip_frames(time=1000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

uart = UART(3, 115200)
uart.init(115200, bits=8, parity=None, stop=1, timeout_char=1000)

led_r = LED(1)
led_g = LED(2)
clock = time.clock()
last_send = time.ticks_ms()


def find_max_blob(blobs):
    max_blob = None
    max_size = 0
    for blob in blobs:
        size = blob.pixels()
        if size > max_size:
            max_blob = blob
            max_size = size
    return max_blob


while True:
    clock.tick()
    img = sensor.snapshot()

    blobs = img.find_blobs(
        [TARGET_THRESHOLD],
        pixels_threshold=MIN_PIXELS,
        area_threshold=MIN_AREA,
        merge=True,
        margin=8,
    )

    now = time.ticks_ms()
    if time.ticks_diff(now, last_send) < SEND_INTERVAL_MS:
        continue
    last_send = now

    blob = find_max_blob(blobs)
    if blob:
        cx = blob.cx()
        cy = blob.cy()
        img.draw_rectangle(blob.rect(), color=(255, 0, 0))
        img.draw_cross(cx, cy, color=(0, 255, 0))
        uart.write("A%dX%dY" % (cx, cy))
        led_g.toggle()
        led_r.off()
        print("A%dX%dY" % (cx, cy))
    else:
        uart.write("Q")
        led_r.toggle()
        led_g.off()
        print("Q")
