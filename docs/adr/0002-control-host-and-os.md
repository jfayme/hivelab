# ADR-0002: Control host and OS

**Status:** Accepted (2026-12-14)

## Context

The workstation talks to RobStride motors 1-7 at 1 Mbit/s through a PCAN-USB adapter (`can0`, host ID `0xFD`). While `motorbridge 0.6.1` ships Windows wheels for Python 3.10-3.14, its documentation marks the Windows PCAN backend as experimental (`can0` maps to `PCAN_USBBUS1`). On Ubuntu, `can0` uses native Linux SocketCAN, and Seeed's `rebot_control` reference material is Linux-only.

## Options considered

- **Ubuntu 24.04, native (SocketCAN):** Uses the supported SocketCAN path on `can0` directly on the control machine.
- **Windows 11 laptop (PCAN-USB):** Rejected for talking to the arm because `motorbridge`'s Windows PCAN backend is marked experimental.
- **WSL2 on Windows:** Rejected because USB-CAN passthrough is fragile.

## Decision

We use **Ubuntu 24.04, native**, for everything that talks to the arm (all hardware sessions, read-only M0 bring-up, and powered M1 runs over SocketCAN `can0`). The **Windows 11 laptop is used for offline development and simulation only** (running against `SimArm`).

## Consequences

- All real hardware communication runs on the supported SocketCAN backend rather than an experimental Windows driver.
- Offline development, Pinocchio kinematics, safety-gate tests, and `SimArm` drills run identically on Windows and Ubuntu.
- MotorBridge Studio and its gateway must be closed before HiveLab opens `can0`, because they share host ID `0xFD`.
