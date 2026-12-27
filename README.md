# FireBot

An autonomous firefighting robot prototype developed using
an STM32 microcontroller and a four-wheel-drive robotic platform.

The system integrates environmental sensing, autonomous
navigation, obstacle detection and directional water delivery
through an embedded finite-state controller.

## Hardware Components

| Component | Purpose |
|---|---|
| STM32 Microcontroller | Central processing and control |
| L298 Motor Driver | DC motor control |
| Flame Sensors | Directional flame detection |
| HC-SR04 | Ultrasonic distance measurement |
| Servo Motor | Directional nozzle positioning |
| Water Pump | Water delivery |
| OLED Display | Real-time system monitoring |
| DHT11 | Environmental monitoring |

## Embedded Systems Concepts

- General-purpose input and output
- Analog-to-digital conversion
- Direct memory access
- Pulse-width modulation
- Timer-based peripheral control
- Finite-state machines
- I2C communication

## Software Architecture

| File | Responsibility |
|---|---|
| Core/Src/main.c | Peripheral initialization |
| Core/Src/firebot.c | Robot control and decision logic |
| Core/Inc/firebot.h | Configuration and control parameters |
| Core/Src/ssd1306.c | OLED display driver |

## Development Environment

- Embedded C
- STM32CubeMX
- STM32 HAL
- Keil MDK-ARM

## Project Status

Academic robotics prototype developed to investigate
embedded control systems and autonomous robotic behavior.

The prototype is intended for educational demonstration
and is not certified for real-world firefighting operations.
