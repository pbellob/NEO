# Firmware NEO (ESP32-S3)

Sketch de la interfaz y el manejo de actuadores de la incubadora NEO.

- Placa: ESP32-S3-DevKitC-1 N16R8, USB nativo.
- Núcleo: esp32 3.x (Arduino).
- Bibliotecas: LovyanGFX, OneWire, DallasTemperature, DHT sensor library, Adafruit Unified Sensor.

Compilar y subir:

```
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc -u -p /dev/ttyACM0 firmware/neo_incubadora_s3
```

Pines según el esquemático `Neo_datos`: pantalla en bus paralelo de 8 bits, AHT10 (SDA 15, SCL 7), DHT11 (GPIO6), DS18B20 (GPIO5), MQ-135 (GPIO4), calefactor (GPIO40), humidificador (GPIO41), ventilador (GPIO42), buzzer (GPIO2), batería (GPIO1).

Comandos por serial (115200): `v NN` ventilador %, `r NN` calefactor %, `h 1/0` humidificador, `b 1/0` buzzer.
