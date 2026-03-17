"""
Smart Helmet - Fall & Helmet-Removal Detection System
ENGG1101 Project

Hardware:
  - Raspberry Pi 5
  - MPU6050   (I2C, addr 0x68) — IMU (accel + gyro)
  - HC-SR04   (GPIO Trig/Echo)  — Ultrasonic distance (front)
  - VL53L0X   (I2C, addr 0x29) — ToF distance (side/top)
  - IR Sensor (GPIO digital in) — Proximity / helmet removal
  - DHT22     (GPIO data pin)   — Temperature & Humidity
  - BH1750    (I2C, addr 0x23) — Ambient light
  - SSD1306   (I2C, addr 0x3C) — 128x64 OLED display
  - Buzzer    (GPIO digital out)— Audio alert

Install dependencies:
  pip install adafruit-circuitpython-mpu6050
              adafruit-circuitpython-vl53l0x
              adafruit-circuitpython-ssd1306
              adafruit-circuitpython-bh1750
              adafruit-blinka
              RPi.GPIO
              Adafruit_DHT
              pillow
"""

import time
import board
import busio
import RPi.GPIO as GPIO
import adafruit_mpu6050
import adafruit_vl53l0x
import adafruit_ssd1306
import adafruit_bh1750
import Adafruit_DHT
from PIL import Image, ImageDraw, ImageFont
import math

# ── GPIO pin assignments (BCM numbering) ───────────────────────────────────────
HC_TRIG      = 23   # HC-SR04 trigger
HC_ECHO      = 24   # HC-SR04 echo
IR_PIN       = 17   # IR sensor digital output (LOW = object detected)
DHT_PIN      = 4    # DHT22 data
BUZZER_PIN   = 18   # Active buzzer

# ── Thresholds ─────────────────────────────────────────────────────────────────
FALL_ACCEL_THRESHOLD   = 2.5   # g  — free-fall detected below this total accel
IMPACT_ACCEL_THRESHOLD = 3.0   # g  — sudden impact above this total accel
PROXIMITY_WARN_CM      = 80    # cm — obstacle too close (HC-SR04)
TOF_WARN_MM            = 500   # mm — edge/object too close (VL53L0X)
HEAT_INDEX_WARN        = 32    # °C — heat stress warning
HEAT_INDEX_DANGER      = 38    # °C — danger, immediate rest required
BUZZER_DURATION        = 2.0   # seconds per alert beep

# ── I2C & GPIO setup ───────────────────────────────────────────────────────────
i2c = busio.I2C(board.SCL, board.SDA)

mpu    = adafruit_mpu6050.MPU6050(i2c)
vl53   = adafruit_vl53l0x.VL53L0X(i2c)
oled   = adafruit_ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3C)
light  = adafruit_bh1750.BH1750(i2c)

GPIO.setmode(GPIO.BCM)
GPIO.setup(HC_TRIG,   GPIO.OUT, initial=GPIO.LOW)
GPIO.setup(HC_ECHO,   GPIO.IN)
GPIO.setup(IR_PIN,    GPIO.IN,  pull_up_down=GPIO.PUD_UP)
GPIO.setup(BUZZER_PIN, GPIO.OUT, initial=GPIO.LOW)

DHT_SENSOR = Adafruit_DHT.DHT22

# ── Helper: clear OLED canvas ──────────────────────────────────────────────────
def oled_clear():
    oled.fill(0)
    oled.show()

def oled_write(lines: list[str]):
    """Render up to 4 lines of text on the OLED."""
    image  = Image.new("1", (oled.width, oled.height))
    draw   = ImageDraw.Draw(image)
    font   = ImageFont.load_default()
    for i, line in enumerate(lines[:4]):
        draw.text((0, i * 16), line, font=font, fill=255)
    oled.image(image)
    oled.show()

# ── Helper: buzzer ─────────────────────────────────────────────────────────────
def buzz(duration: float = BUZZER_DURATION):
    GPIO.output(BUZZER_PIN, GPIO.HIGH)
    time.sleep(duration)
    GPIO.output(BUZZER_PIN, GPIO.LOW)

# ── Sensor readers ─────────────────────────────────────────────────────────────
def read_mpu6050():
    """Return acceleration (g) and gyro (deg/s) tuples."""
    ax, ay, az = mpu.acceleration          # m/s²
    gx, gy, gz = mpu.gyro                  # rad/s
    # Convert to g
    g = 9.81
    ax_g, ay_g, az_g = ax/g, ay/g, az/g
    total_accel = math.sqrt(ax_g**2 + ay_g**2 + az_g**2)
    return (ax_g, ay_g, az_g, total_accel), (gx, gy, gz)

def read_hcsr04() -> float:
    """Return distance in cm from HC-SR04 ultrasonic sensor."""
    GPIO.output(HC_TRIG, GPIO.HIGH)
    time.sleep(0.00001)
    GPIO.output(HC_TRIG, GPIO.LOW)

    timeout = time.time() + 0.05
    while GPIO.input(HC_ECHO) == 0:
        if time.time() > timeout:
            return 999.0
    pulse_start = time.time()

    timeout = time.time() + 0.05
    while GPIO.input(HC_ECHO) == 1:
        if time.time() > timeout:
            return 999.0
    pulse_end = time.time()

    distance_cm = (pulse_end - pulse_start) * 17150
    return round(distance_cm, 1)

def read_vl53l0x() -> int:
    """Return distance in mm from VL53L0X ToF sensor."""
    return vl53.range

def read_ir() -> bool:
    """Return True if IR sensor detects an object (helmet ON head)."""
    return GPIO.input(IR_PIN) == GPIO.LOW   # active-low

def read_dht22():
    """Return (temperature °C, humidity %) from DHT22."""
    humidity, temperature = Adafruit_DHT.read_retry(DHT_SENSOR, DHT_PIN)
    if humidity is None or temperature is None:
        return None, None
    return round(temperature, 1), round(humidity, 1)

def read_bh1750() -> float:
    """Return ambient light in lux from BH1750."""
    return round(light.lux, 1)

# ── Heat index (simplified Steadman formula) ───────────────────────────────────
def heat_index(T: float, RH: float) -> float:
    """Compute apparent temperature (°C) from dry-bulb temp and relative humidity."""
    # Rothfusz regression (valid for T > 27°C, RH > 40%)
    T_f = T * 9/5 + 32  # Fahrenheit for formula
    HI_f = (-42.379
            + 2.04901523  * T_f
            + 10.14333127 * RH
            - 0.22475541  * T_f * RH
            - 0.00683783  * T_f**2
            - 0.05481717  * RH**2
            + 0.00122874  * T_f**2 * RH
            + 0.00085282  * T_f * RH**2
            - 0.00000199  * T_f**2 * RH**2)
    return round((HI_f - 32) * 5/9, 1)

# ── Alert logic ────────────────────────────────────────────────────────────────
def check_fall_impact(total_accel: float) -> str | None:
    if total_accel < FALL_ACCEL_THRESHOLD:
        return "FALL DETECTED!"
    if total_accel > IMPACT_ACCEL_THRESHOLD:
        return "IMPACT DETECTED!"
    return None

def check_proximity(dist_cm: float, tof_mm: int) -> str | None:
    if dist_cm < PROXIMITY_WARN_CM:
        return f"OBSTACLE {dist_cm}cm!"
    if tof_mm < TOF_WARN_MM:
        return f"EDGE {tof_mm}mm!"
    return None

def check_heat(hi: float) -> str | None:
    if hi >= HEAT_INDEX_DANGER:
        return f"DANGER HI={hi}C REST!"
    if hi >= HEAT_INDEX_WARN:
        return f"HEAT WARN HI={hi}C"
    return None

def check_helmet_removal(ir_on: bool) -> str | None:
    if not ir_on:
        return "HELMET REMOVED!"
    return None

# ── Main loop ──────────────────────────────────────────────────────────────────
def main():
    print("Smart Helmet System Starting…")
    oled_write(["Smart Helmet", "Initialising...", "", "ENGG1101"])
    time.sleep(2)

    try:
        while True:
            loop_start = time.time()

            # 1. Read all sensors
            (ax, ay, az, total_accel), (gx, gy, gz) = read_mpu6050()
            dist_cm   = read_hcsr04()
            tof_mm    = read_vl53l0x()
            ir_on     = read_ir()
            temp, rh  = read_dht22()
            lux       = read_bh1750()

            # 2. Compute derived values
            hi = heat_index(temp, rh) if (temp and rh) else None

            # 3. Check for alerts (priority order)
            alert = (
                check_fall_impact(total_accel)
                or check_helmet_removal(ir_on)
                or check_proximity(dist_cm, tof_mm)
                or (check_heat(hi) if hi else None)
            )

            # 4. Update OLED
            temp_str = f"{temp}C {rh}%" if temp else "DHT: err"
            hi_str   = f"HI:{hi}C" if hi else ""
            oled_write([
                f"Prox:{dist_cm}cm ToF:{tof_mm}mm",
                f"Acc:{total_accel:.2f}g Lux:{lux}",
                temp_str + " " + hi_str,
                alert if alert else "Status: OK",
            ])

            # 5. Print to serial console
            print(
                f"[{time.strftime('%H:%M:%S')}] "
                f"Accel={total_accel:.2f}g | HC={dist_cm}cm | ToF={tof_mm}mm | "
                f"IR={'ON' if ir_on else 'OFF'} | "
                f"T={temp}C RH={rh}% HI={hi}C | "
                f"Lux={lux} | "
                f"ALERT={alert or 'None'}"
            )

            # 6. Buzzer if alert
            if alert:
                buzz(0.5)

            # 7. Maintain ~5 Hz loop
            elapsed = time.time() - loop_start
            time.sleep(max(0, 0.2 - elapsed))

    except KeyboardInterrupt:
        print("\nShutting down…")
    finally:
        oled_clear()
        GPIO.cleanup()


if __name__ == "__main__":
    main()
