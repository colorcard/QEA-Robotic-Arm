import time, os
from media.sensor import *
from media.display import *
from media.media import *
from machine import Pin, FPIOA, I2C_Slave

import ulab.numpy as np
import nncase_runtime as nn
import image


DISPLAY_WIDTH = 640
DISPLAY_HEIGHT = 480
FRAME_AREA = DISPLAY_WIDTH * DISPLAY_HEIGHT

I2C_SLAVE_ADDR = 0x10

color_data = bytearray([0, 0, 0, 0, 0, 0, 0, 0, 0])

DIGIT_KMODEL_PATH = "/sdcard/digit.kmodel"
DIGIT_INPUT_W = 32
DIGIT_INPUT_H = 32
DIGIT_CONF_THRESH = 0.50

COLOR_THRESHOLDS = [
    (1, "RED",    [(21, 82, 35, 127, 0, 82)]),
    (2, "GREEN",  [(33, 100, -46, -26, -61, 127)]),
    (3, "BLUE",   [(34, 100, -20, 18, -41, -11)]),
    (4, "YELLOW", [(65, 78, -10, -5, 38, 50)]),
    (5, "PURPLE", [(20, 50, 17, 37, -34, -14)]),
]

MIN_BLOB_PIXELS = 50
MIN_BLOB_AREA = 500
MAX_BLOB_AREA = FRAME_AREA * 9 // 10


def init_i2c_slave():
    fpioa = FPIOA()

    fpioa.set_function(14, FPIOA.GPIO14)
    notify_pin = Pin(14, Pin.OUT, pull=Pin.PULL_UP, drive=7)
    notify_pin.value(1)

    fpioa.set_function(9, FPIOA.IIC1_SCL, pu=1)
    fpioa.set_function(10, FPIOA.IIC1_SDA, pu=1)

    device_id = I2C_Slave.list()
    print("Find I2C slave device:", device_id)

    if 1 not in device_id:
        raise RuntimeError("I2C1 Slave 没有启用，请检查固件是否开启 I2C1 Slave")

    i2c_slave = I2C_Slave(1, addr=I2C_SLAVE_ADDR, mem_size=20)
    return i2c_slave, notify_pin


def init_sensor():
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    return sensor


def init_display():
    Display.init(Display.ST7701, to_ide=True)
    MediaManager.init()


def init_digit_model():
    kpu = nn.kpu()
    kpu.load_kmodel(DIGIT_KMODEL_PATH)
    return kpu


def clear_color_data():
    for i in range(9):
        color_data[i] = 0


def set_color_data(color_id, cx, cy, w, h):
    color_data[0] = color_id

    color_data[1] = cx & 0xFF
    color_data[2] = (cx >> 8) & 0xFF

    color_data[3] = cy & 0xFF
    color_data[4] = (cy >> 8) & 0xFF

    color_data[5] = w & 0xFF
    color_data[6] = (w >> 8) & 0xFF

    color_data[7] = h & 0xFF
    color_data[8] = (h >> 8) & 0xFF


def write_i2c_data(i2c_slave, notify_pin):
    notify_pin.value(1)
    i2c_slave.writeto_mem(0x00, color_data)
    notify_pin.value(0)


def get_blob_area(blob):
    return blob[2] * blob[3]


def select_largest_valid_blob(blobs):
    largest_blob = None
    largest_area = 0

    for blob in blobs:
        if not blob:
            continue

        area = get_blob_area(blob)

        if area < MIN_BLOB_AREA:
            continue

        if area > MAX_BLOB_AREA:
            continue

        if area > largest_area:
            largest_area = area
            largest_blob = blob

    return largest_blob


def find_best_color_blob(img):
    best_blob = None
    best_color_id = 0
    best_color_name = ""

    for color_id, color_name, threshold in COLOR_THRESHOLDS:
        blobs = img.find_blobs(
            threshold,
            pixels_threshold=MIN_BLOB_PIXELS,
            area_threshold=MIN_BLOB_AREA,
            merge=True,
            margin=10
        )

        blob = select_largest_valid_blob(blobs)

        if blob:
            if best_blob is None or get_blob_area(blob) > get_blob_area(best_blob):
                best_blob = blob
                best_color_id = color_id
                best_color_name = color_name

    return best_color_id, best_color_name, best_blob


def softmax(x):
    x = np.array(x)
    x = x - np.max(x)
    e = np.exp(x)
    return e / np.sum(e)


def recognize_digit_by_model(kpu, img, roi):
    x, y, w, h = roi

    pad = 4
    x = max(0, x - pad)
    y = max(0, y - pad)
    w = min(DISPLAY_WIDTH - x, w + pad * 2)
    h = min(DISPLAY_HEIGHT - y, h + pad * 2)

    digit_img = img.copy(roi=(x, y, w, h))
    digit_img = digit_img.resize(DIGIT_INPUT_W, DIGIT_INPUT_H)

    digit_np = digit_img.to_numpy_ref()

    input_data = np.array(digit_np, dtype=np.uint8)

    input_tensor = nn.from_numpy(input_data)
    kpu.set_input_tensor(0, input_tensor)
    kpu.run()

    output_tensor = kpu.get_output_tensor(0)
    output_data = output_tensor.to_numpy()
    output_data = output_data.reshape((-1,))

    prob = softmax(output_data)
    digit = int(np.argmax(prob))
    conf = float(prob[digit])

    if conf < DIGIT_CONF_THRESH:
        return 0, conf

    return digit, conf


def main():
    sensor = None
    kpu = None

    try:
        i2c_slave, notify_pin = init_i2c_slave()

        init_display()

        sensor = init_sensor()
        sensor.run()

        kpu = init_digit_model()

        clock = time.clock()

        while True:
            clock.tick()

            img = sensor.snapshot()

            clear_color_data()

            color_id, color_name, blob = find_best_color_blob(img)

            if blob:
                x = blob[0]
                y = blob[1]
                w = blob[2]
                h = blob[3]
                cx = blob[5]
                cy = blob[6]

                digit, conf = recognize_digit_by_model(kpu, img, (x, y, w, h))

                # 编码方式：颜色ID * 10 + 数字
                # 例如 RED + 3 = 13，BLUE + 7 = 37
                result_id = color_id * 10 + digit

                img.draw_rectangle((x, y, w, h), color=(255, 255, 255), thickness=3)
                img.draw_cross(cx, cy, color=(255, 255, 255), thickness=2)
                img.draw_string(
                    x,
                    max(0, y - 20),
                    color_name + ":" + str(digit) + " " + str(round(conf, 2)),
                    color=(255, 255, 255)
                )

                set_color_data(result_id, cx, cy, w, h)
            else:
                clear_color_data()

            write_i2c_data(i2c_slave, notify_pin)

            print(" ".join(str(x) for x in color_data))

            Display.show_image(img)

            os.exitpoint()

    except KeyboardInterrupt as e:
        print("用户中断:", e)

    except Exception as e:
        print("发生错误:", e)

    finally:
        if sensor:
            sensor.stop()

        try:
            Display.deinit()
        except:
            pass

        try:
            MediaManager.deinit()
        except:
            pass


if __name__ == "__main__":
    main()