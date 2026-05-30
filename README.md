# esp32-flight-radar
LICENSE: CC-BY-NC-SA-4.0

Wiring — ESP32 WROOM-32D → GC9A01 1.28"

7-pin module (VCC GND SCL SDA DC CS RST). All signals are 3.3 V — never connect 5 V to the display.

ESP32 pin |	GC9A01 pin   | Function

3.3V	VCC |	Power supply | (3.3 V only)

GND       |	GND	         | Ground

GPIO 23	  | SDA	         | SPI MOSI — data out

GPIO 18	  | SCL          | SPI clock

GPIO 5	  | CS	         | Chip select

GPIO 2	  | DC	         | Data / Command select

GPIO 4	  | RST	         | Hardware reset

Use female-to-female Dupont jumper wires. Backlight is hardwired on the 7-pin module — no additional connection needed.
