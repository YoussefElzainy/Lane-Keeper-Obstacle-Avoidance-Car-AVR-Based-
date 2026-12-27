# Lane Keeper and Obstacle Avoidance Car

An ATmega32A-based car that stays within a lane and avoids obstacles. Final project of the Embedded Systems Diploma at Telecom Egypt Training Sector.

## Overview Diagram

![Lane Keeper and Obstacle Avoidance Car overview diagram](docs/overview.png)

## Operation

- Two IR sensors detect the lane markings and trigger a correction state machine.
- An ultrasonic sensor on a servo measures distance and scans for a clear direction.
- An L293D driver controls two DC motors using PWM.
- Status messages are sent over UART.

## Structure

| Folder | Contents |
|---|---|
| `C files/` | Application, motor, servo, ultrasonic and UART sources |
| `Header files/` | Module headers and pin definitions |

## Tools

Embedded C, Microchip Studio, Proteus.
