# !! UNTESTED !!

# VL53L4CX Toit Driver

A Toit driver for the STMicroelectronics VL53L4CX Time-of-Flight (ToF) distance sensor.

## Overview
The VL53L4CX is a high-performance ToF sensor capable of measuring distances up to 6 meters. Unlike older IR sensors that rely on signal intensity, a ToF sensor calculates distance by measuring the precise time it takes for a pulse of infrared light to travel to an object and bounce back (Speed of Light).

This driver provides a simple and efficient way to interact with the sensor over I2C, configure Regions of Interest (ROIs), and gather distance measurements using Toit.

## Features
*   Standard distance measurements (mm).
*   Configurable distance modes (Short, Medium, Long) for different environments.
*   Configurable Region of Interest (ROI) scanning to simulate multi-zone capabilities.
*   Automatic calibration value loading and offset corrections utilizing Non-Volatile Memory (NVM) data.
*   Background polling architecture without blocking the host microcontroller.

---

## Installation

Add the package to your project:
```bash
toit pkg install github.com/username/toit-tof-vl53l4cx
```

## Basic Usage

```toit
import gpio
import i2c
import vl53l4cx show *

main:
  bus := i2c.Bus
    --sda=gpio.Pin 21
    --scl=gpio.Pin 22

  // The default I2C address is 0x52
  device := bus.device Vl53l4cx.I2C-ADDRESS
  sensor := Vl53l4cx device

  sensor.init
  sensor.start-measurement

  while true:
    distance := sensor.read
    if distance:
      print "Distance: $(distance) mm"
    else:
      print "No object detected."
    sleep --ms=50
```

---

<details>
<summary><b>Advanced Topics: Zones, ROIs, Calibration, and Registers</b></summary>
<br>

### Understanding the SPAD Array and ROIs
The receiver array of the VL53L4CX is a 16x16 grid of SPADs (Single Photon Avalanche Diodes). 
While the sensor calculates one composite distance at a time (it is not a true 3D camera), you have control over *which* SPADs are active.

By shrinking the active grid (the Region of Interest or ROI), you can:
1.  **Reduce the Field of View (FoV):** Making the beam narrower.
2.  **Pan the Field of View:** Moving the smaller active box to the edges of the sensor array.

The `rois` coordinates are provided as `[top-left-X, top-left-Y, bottom-right-X, bottom-right-Y]` running from `0` to `15`. 
For example, `[0, 15, 15, 0]` represents the full sensor grid, whereas `[0, 15, 7, 8]` represents the top-left quadrant.

### Scanning "Zones"
Although the VL53L4CX isn't physically capable of outputting multiple distances from a single flash, the driver simulates "Multi-Zone" sensing by rapidly reconfiguring the ROI between flashes.

```toit
  rois := [
    [0, 15, 7, 8],   // Top-Left Zone
    [8, 15, 15, 8],  // Top-Right Zone
    [0, 7, 7, 0],    // Bottom-Left Zone
    [8, 7, 15, 0]    // Bottom-Right Zone
  ]
  
  // Scans through each zone sequentially and returns 4 distances.
  distances := sensor.read-zones rois
```

### Distance Modes
The sensor configures its internal VCSEL laser pulse periods and timeout macroblocks based on the selected distance mode. 
*   `DISTANCE-MODE-SHORT` (~1.3m): Extremely fast laser pulses and short listening windows. Highly immune to ambient background light (e.g., direct sunlight or bright halogens).
*   `DISTANCE-MODE-MEDIUM` (~3m): The default setting. A balanced mode providing solid range indoors while maintaining decent ambient light immunity.
*   `DISTANCE-MODE-LONG` (~6m): Longest laser pulses and listening timeouts. Can detect very weak reflections for maximum range, but is highly susceptible to ambient light noise (best for dark environments).

Change the mode using `sensor.set-distance-mode` before starting measurements.

### Factory Calibration and NVM Data
Unlike simpler sensors, the VL53L4CX carries custom calibration data burned into its Non-Volatile Memory (NVM) at the factory. 

During the `sensor.init` phase, the Toit driver executes a `load-and-apply-calibration_` sequence. 
It queries the sensor over I2C, reads the raw NVM calibration blocks, specifically isolates the `algo__part_to_part_range_offset_mm`, processes the byte values, and re-writes them into the sensor's live configuration registers. 
This guarantees the data returned by the raw `read` method correctly leverages ST's internal tuning algorithms and avoids static ±10mm manufacturing variances.

### The Underlying Registers & I2C
This sensor does not have a simple "Start Measurement" register that magically returns a value. It operates using a complex state machine requiring extensive setup over I2C:

*   **Static Config:** Fixed environmental setup (e.g. ambient constraints and internal routing logic).
*   **General Config:** Defines high-level setup like signal thresholds, targets, and oscillator speeds.
*   **Timing Config:** Calculates timing budgets ("macro-periods") driving how long the VCSELs pulse for different distance modes (Short vs. Medium).
*   **Dynamic Config:** Fast-swapping constraints including updating ROI tracking targets on the fly.
*   **System_Mode_Start:** Combining the above configurations, this final register triggers different hardware modes (`HISTOGRAM | BACKTOBACK`) telling the VL53L4CX's internal firmware how to sequence up to four interlaced SPAD measurement blocks.

This complexity is fully abstracted by the `vl53l4cx.toit` driver.
</details>

## Licensing
Published under the MIT License.
