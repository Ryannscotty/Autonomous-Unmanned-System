# Autonomous Unmanned System: An Open-Source UAS Platform
<p align="center"><img src="https://github.com/user-attachments/assets/a252c92d-16fa-4429-a04a-f04903e216d0" width="800" alt="Autonomous Unmanned System"></p>

## **Project Description**
The Autonomous Unmanned System is an open-source Unmanned Aircraft System (UAS) built around a custom FPV drone, a ground control station (GCS), and an RC controller, designed as an end-to-end embedded systems and RF project. At its core is a bare-metal STM32H7 flight controller with its own scheduler, sensor fusion, and control loops, with an FPGA video downlink, an SDR telemetry link, and a Jetson Nano vision pipeline in development alongside it.

The project mirrors the architecture of production UAS and avionics firmware, the kind of concept-to-flight ownership that companies such as Anduril, Shield AI, and Joby Aviation hire embedded engineers for. Instead of an off-the-shelf flight stack (PX4, ArduPilot, Betaflight), it implements its own scheduler, sensor fusion, and control architecture, because that is where the engineering judgment lies.

### **Hardware Specifications**
| Components | Part |
|:---------------|:---------:|
| MCU | STM32H723ZG (480 MHz Cortex-M7) |
| IMU | ICM-42670-P |
| Magnetometer | MMC5603NJ |
| Barometer | BMP388 |
| GPS | u-blox NEO-M9N |
| ESCs | Commercial ESC board |
| FPGA | Lattice MachXO3LF |
| Camera | Sony IMX219 |
| SDR RF Transceiver | ADALM-PLUTO |
| Companion Computer | NVIDIA Jetson Nano |
| LoRa RF | Adafruit RFM95W |

## **UAS Top-Level Block Diagram**
<p align="center"><img src="https://github.com/user-attachments/assets/6fdc9972-4499-48d8-96c8-2671672261f2" width="800" alt="UAS Top Level"></p>

The ground control station and the FPGA/SDR telemetry link live in separate repos; see [Related Work](#related-work).

## **Bare-Metal STM32H7 Flight Controller**
<p align="center"><img src="https://github.com/user-attachments/assets/add1e0f3-78e3-4968-a752-b1b474c120cf" width="800" alt="Flight Controller"></p>

A from-scratch flight controller firmware stack for the STM32H723: a cooperative SysTick scheduler, hardware-backed fault detection, 9-DOF sensor fusion, and a flight mode state machine that degrades gracefully when sensors drop out.

> Core firmware infrastructure and drivers are in progress. See [Implementation Status](#implementation-status).

### **Scheduler Architecture**
A cooperative, run-to-completion scheduler (`scheduler/scheduler.c`). The 1 kHz SysTick interrupt only decides which tasks are due; the superloop runs them in table order and times each one with the DWT cycle counter.

```text
+------------------------ STM32H723 @ 480 MHz, bare-metal ------------------------+
|                                                                                 |
|  SysTick_Handler()  1 kHz             SchedulerRun()  superloop                 |
|  +----------------------------+       +--------------------------------------+  |
|  | ++msTicks                  |       | for each task, in table order:       |  |
|  | for each enabled task:     |  sets |   skip if !isTaskPending             |  |
|  |   if msTicks - last_tick   |------>|   StartTaskStopWatch()  TIM3 10 ms   |  |
|  |        >= taskperiod:      |pending|   task_func()  run to completion     |  |
|  |     if still pending:      | flags |   elapsed us from DWT cycle count    |  |
|  |       missed_deadlines++   |       |   > 200 us: overruns++               |  |
|  |       last_tick += period  |       |   update MaxTaskTime, TaskCount      |  |
|  |     isTaskPending = true   |       |   clear pending, last_tick=msTicks   |  |
|  +----------------------------+       | Toggle_IWTDG()  IWDG reload ~100ms   |  |
|                                       | update healthStatus.max_loop_time    |  |
|                                       +--------------------------------------+  |
+---------------------------------------------------------------------------------+
```

#### **Task Table**
`SchedulerList` holds up to 18 tasks (`MAX_SCH_CNT`). Each entry stores a function pointer, name, period in ms (1 tick = 1 ms), priority (0 = highest), an enable flag, and run-time stats (`TaskCount`, `overruns`, `MaxTaskTime`). `Scheduler_Init()` staggers each task's first release across 16 ms so tasks with the same period don't all fire on the same tick. With `MOCK_LIST` defined, every entry points to an empty stub in `HIL_UNIT_TEST/Mock_task.c`, so the scheduler core can run on hardware before the real drivers exist.

| Rate | Period | Priority | Tasks |
|:---------------|:---------:|:---------:|:---------------|
| 1&nbsp;kHz | 1&nbsp;ms | 0 | `READ_IMU_TASK`, `IMU_DSP_TASK`, `RUN_PID_TASK` |
| 500&nbsp;Hz | 2&nbsp;ms | 1 | `GET_Z_AXIS_ACCEL_TASK` |
| 250&nbsp;Hz | 4&nbsp;ms | 2 | `TX_TELEMETRY_PAYLOAD_TASK` |
| 125&nbsp;Hz | 8&nbsp;ms | 2 | `ALTITUDE_ESTIMATION_TASK` |
| 100&nbsp;Hz | 10&nbsp;ms | 1 | `CHECK_COMPASS_TASK`, `ATTITUDE_ESTIMATION_TASK`, `CHECK_GPS_TASK`, `POSITION_ESTIMATION_TASK`, `FAILSAFE_TASK` |
| 100&nbsp;Hz | 10&nbsp;ms | 2 | `CHECK_WAYPOINT_TASK`, `ALTHOLD_TASK`, `POSHOLD_TASK` |
| 50&nbsp;Hz | 20&nbsp;ms | 1 | `LOG_SYSTEM_HEALTH_TASK`, `CHECK_BAT_HEALTH_TASK` |
| 50&nbsp;Hz | 20&nbsp;ms | 2 | `GET_BAROMETER_DATA_TASK` |
| 25&nbsp;Hz | 40&nbsp;ms | 0 | `RX_GCS_PAYLOAD_TASK` |

System-wide counters live in `healthStatus` (`TotalTickTime`, `missed_deadlines`, `max_loop_time`). The priority field is stored but not yet used; tasks currently run in table order.

### **Sensor Fusion**
Three cooperating filters:
- 9-DOF Madgwick quaternion filter (gyroscope, accelerometer, magnetometer)
- Complementary filter (linear z-axis acceleration and barometer)
- Kalman filter (GPS)

<p align="center"><img src="https://github.com/user-attachments/assets/5cc8959a-407c-4550-a99e-e9fae534709c" width="800" alt="Sensor Fusion"></p>

### **Cascading PID Controller**
Cascaded rate → attitude → position PID loops feed a motor mix matrix. The inner rate loop reads raw gyro data to avoid filter phase lag; only the D-term gets a light PT1 low-pass filter. *(Planned in `pid.c`.)*

## **Flight Controller PCB (Rev A0)**
A custom flight controller board designed in KiCad, currently in progress. The schematic is split into an MCU sheet (STM32H723) and two sensor sheets.
<p align="center">
  <img src="https://github.com/user-attachments/assets/beb0ad78-16e2-4d22-91d5-616a4f1ae915" width="400" alt="MCU">
  <img src="https://github.com/user-attachments/assets/c9fa9051-f383-41ac-8185-bacfccb0430e" width="400" alt="Sensors1">
</p>

[View Flight Controller Hardware details](Flight%20Controller%20Hardware/)

## **Implementation Status**
- [x] `Mock_task.c`: Empty stub for each of the 18 scheduler tasks (`MOCK_LIST`), so the scheduler core can be flashed and verified on hardware
- [ ] `main.c` *(in progress)*: Runs the HIL clock test (480 MHz clock tree, MCO clock outputs, 1 kHz SysTick); scheduler start-up, peripheral init, and watchdog readback still to add
- [ ] `scheduler.c` *(in progress)*: 18-task table, SysTick release, DWT per-task profiling, overrun and missed-deadline counters; not yet started from `main.c`
- [ ] `watchdog.c` *(in progress; IWDG and TIM3 code currently in `Clocks.c`)*: IWDG reset (~100 ms) reloaded once per scheduler pass, plus a TIM3 one-pulse task stopwatch (10 ms); saving the hung task to an RTC backup register is still to do
- [ ] `imu.c`: SPI DMA driver plus IIR filter
- [ ] `mag.c`: Magnetometer SPI driver
- [ ] `baro.c`: BMP388 driver plus altitude IIR filter
- [ ] `gps.c`: u-blox UBX parser, NED conversion
- [ ] `ahrs.c`: 9-DOF Madgwick filter, online gyro bias estimation, hard-iron magnetometer calibration
- [ ] `task_sensorfusion.c`: Scheduler glue connecting the IMU/magnetometer drivers to the AHRS update task
- [ ] `pid.c`: Cascaded rate/attitude/position PID, motor mix matrix
- [ ] `flight_mode.c`: Flight mode FSM (STABILIZE, ALT_HOLD, LOITER, AUTO, RTL, LAND, FAILSAFE) with automatic graceful degradation when required sensors are unavailable
- [ ] `battery.c`: ADC voltage/current monitoring, mAh integration
- [ ] `mavlink.c`: MAVLink 2.0 telemetry TX/RX, command parsing
- [ ] `dshot.c`: DShot600 ESC output via TIM1 DMA
- [ ] `mission.c`: Waypoint sequencing for AUTO mode
- [ ] `failsafe.c`: Pre-arm checks, link-loss detection, arm/disarm gating

### **Repository Layout**
```text
├── src/                         main.c, startup and system files (STM32H723)
├── Clocks/                      Clock tree, SysTick ISR, IWDG, TIM3, DWT timing
├── PeriphDrivers/               I2C, SPI, and DMA drivers
├── scheduler/                   Cooperative SysTick scheduler
├── HIL_UNIT_TEST/               Hardware-in-the-loop clock test, mock tasks
├── headers/                     Module headers and device headers
├── Linker/                      stm32h723xx_flash.ld linker script
├── STM32H7/                     CMSIS vendor headers
├── Flight Controller Hardware/  KiCad schematic and PCB
└── CMakeLists.txt               Build configuration and flash target
```

## **Build & Flash**
### **Prerequisites (Ubuntu / Debian)**
```bash
sudo apt install gcc-arm-none-eabi cmake openocd
```

### **Build**
```bash
cmake -S . -B Build
cmake --build Build -j$(nproc)
```
This produces `Build/FlightController_FW.elf` and `FlightController_FW.bin` in the project root.

### **Flash (ST-Link V3 + OpenOCD)**
```bash
cmake --build Build --target flash
```
The `flash` target runs OpenOCD with `interface/stlink.cfg` and `target/stm32h7x.cfg`, then programs, verifies, and resets the board.

## **Related Work**
- **Ground Control Station:** HTML/JS GCS with live MAVLink telemetry and tile-map mission planning. *(Not yet written)*
- **SDR Telemetry Link:** GNU Radio flowgraph for an ADALM-PLUTO ground station, bridged to MAVLink over a local TCP socket. *(Not yet written)*
- **FPGA Video Feed Link:** Custom Lattice MachXO3LF board with a Sony IMX219 camera and RF downlink. *(Not yet written)*
- **[Custom V4L2 Camera Driver with YOLOv8 + TensorRT](https://github.com/Ryannscotty/Custom-V4L2-Camera-Driver-with-YOLOv8-TensorRT-Object-detection):** Logitech C270 webcam on a Jetson Nano via V4L2, running YOLOv8 object detection with TensorRT. *(In progress)*

## **Safety**
> **Warning:** This firmware can spin propellers at lethal speed.

- Remove all propellers for every bench test until the rate and attitude loops are verified stable.
- Confirm `healthStatus.missed_deadlines == 0` after a 60-second bench run.
- Verify the watchdog resets the MCU within the configured timeout by deliberately hanging a test task.
- Confirm failsafe triggers with the radio link physically disconnected before any flight test.

## **Design Decisions**
- **Bare-metal scheduler instead of FreeRTOS:** A cooperative dispatcher gives full control over execution order, with no priority inversion or context-switch jitter. Tasks run to completion in a fixed table order and are timed with the DWT cycle counter. An RTOS earns its keep with many asynchronous workloads; this system is a small set of strictly periodic tasks.
- **Two-layer watchdog:** Scheduler stats are only written after a task returns, so a hung task would be invisible to them. The hardware IWDG (LSI-clocked, ~100 ms timeout) guarantees recovery and is reloaded once per scheduler pass. TIM3 runs in one-pulse mode (10 ms) and is armed before each task call; the plan is for its interrupt to save the task index to an RTC backup register so the next boot can report which task hung.
