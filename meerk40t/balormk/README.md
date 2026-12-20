# BalorMK - JCZ Galvo Laser Controller Module

## Overview

BalorMK began life as the meerk40t plugin-driver for Balor by Bryce Schroeder which controls the LMC ezcad2 galvo laser boards. This was eventually rewritten but still uses many of the original names. Even as the backend was rewritten.

The BalorMK module provides comprehensive support for JCZ Technologies galvo laser controllers, including the EZCAD2 series and compatible devices. It implements the complete MeerK40t device driver pattern with device service, driver, and controller components for high-performance galvo laser control.

## Architecture

### Core Components

- **`device.py`** - Main BalorDevice service class (1136 lines)
  - Inherits from MeerK40t Service and Status classes
  - Manages device lifecycle, settings, and console commands
  - Registers device choices for configuration panels
  - Handles device activation and service integration

- **`driver.py`** - BalorDriver implementation (795 lines)
  - Translates MeerK40t cutcode operations to galvo commands
  - Manages laser power control, timing, and positioning
  - Implements cutcode processing pipeline for vector operations
  - Handles hardware-specific optimizations

- **`controller.py`** - GalvoController class (1650 lines)
  - Implements LMC (Laser Marking Controller) command protocol
  - Manages USB communication with galvo controllers
  - Processes command queues and hardware responses
  - Handles real-time control and status monitoring

- **`plugin.py`** - Device registration and plugin lifecycle
  - Registers BalorDevice with MeerK40t kernel
  - Supports multiple JCZ controller variants
  - Configures device capabilities and settings

### Supporting Files

- **`balor_params.py`** - Hardware parameter definitions and calibration data
- **`galvo_commands.py`** - LMC command structure definitions
- **`usb_connection.py`** - USB communication layer using pyusb
- **`mock_connection.py`** - Mock interface that prints the packets it receives
- **`simulator.py`** - Simulated LMC board that runs jobs and records a burn log (see below)
- **`corfile.py`** - Correction (.cor) files: read, write, apply, and calibration without EZCAD (see below)
- **`cell.py`** - Mark-cell interface for an outside vision runner (see below)
- **`livelightjob.py`** - Real-time light operations and preview
- **`clone_loader.py`** - Device configuration loading utilities

### GUI Components (`gui/`)

- **`gui.py`** - Main GUI integration and panel registration
- **`balorconfig.py`** - Device configuration interface
- **`balorcontroller.py`** - Controller status and monitoring panels
- **`baloroperationproperties.py`** - Operation-specific property panels
- **`corscene.py`** - Coordinate system visualization

## Hardware Support

### Supported Controllers

- **JCZ EZCAD2 Series**: Full compatibility with EZCAD2 controllers
- **LMC Controllers**: Laser Marking Controller protocol implementation
- **Galvo Systems**: XY galvo mirror positioning systems

### Laser Types

- **Fiber Lasers**: Q-switched and MOPA (Master Oscillator Power Amplifier)
- **CO2 Lasers**: Infrared gas lasers for organic materials
- **UV Lasers**: Ultraviolet lasers for specialized applications
- **Multi-wavelength Support**: Configurable for different laser sources

### Interface Protocols

- **USB Communication**: High-speed USB interface using pyusb/libusb
- **EPP 1.9 Protocol**: Enhanced Parallel Port protocol for legacy support
- **Real-time Control**: Low-latency command processing for precise timing

## Technical Features

### LMC Command Protocol

The controller implements the complete LMC command set including:

- **Positioning Commands**: Absolute and relative galvo positioning
- **Laser Control**: Power modulation, pulse timing, and frequency control
- **Marking Operations**: Vector drawing, raster scanning, and complex patterns
- **Calibration**: Galvo calibration and correction algorithms
- **Status Monitoring**: Real-time feedback and error reporting

### Performance Optimizations

- **Command Batching**: Efficient command queue processing
- **Real-time Processing**: Low-latency execution for smooth operations
- **Memory Management**: Optimized data structures for large jobs
- **Threading**: Asynchronous processing for UI responsiveness

### Integration Features

- **MeerK40t Kernel**: Full service integration with kernel channels and settings
- **Cutcode Processing**: Compatible with MeerK40t's cutcode data structures
- **Device Management**: Automatic device detection and configuration
- **Console Commands**: Extensive command-line interface for control

## Configuration

### Device Settings

The module provides comprehensive configuration options:

```python
# Example device registration choices
choices = [
    {
        "attr": "laser_type",
        "object": self,
        "default": "fiber",
        "type": str,
        "choices": ["fiber", "co2", "uv"],
        "label": _("Laser Type"),
        "section": "_10_Balor"
    },
    {
        "attr": "max_power",
        "object": self,
        "default": 100.0,
        "type": float,
        "label": _("Maximum Power %"),
        "section": "_10_Balor"
    }
]
```

### Hardware Parameters

- **Galvo Calibration**: XY positioning correction matrices
- **Laser Parameters**: Power curves, pulse characteristics
- **Timing Settings**: Command delays, synchronization
- **Safety Limits**: Power and speed constraints

## Usage Examples

### Basic Device Setup

```python
# Register Balor device
kernel.register("provider/device/balor", BalorDevice)

# Activate device service
kernel.activate("balor", balor_device)
```

### Console Commands

```bash
# List available Balor commands
balor list

# Start device connection
balor connect

# Execute light operations
balor light <x> <y> <power>
```

### Cutcode Processing

```python
# Process cutcode operations
driver.process_cutcode(cutcode_list)

# Execute marking job
controller.execute_job(job_data)
```

## Simulated LMC Board

`simulator.py` holds `GalvoSimulator`, a stand-in for the LMC board with the same connection interface as
`usb_connection.py`, so the real driver and controller run against it unchanged. It keeps the board state the
controller sets, buffers command lists and runs them when the controller asks (ExecuteList, StopList, RestartList,
StopExecute, ResetList), and runs each list on a virtual clock. The result is a burn log: one `Burn` per jump, mark
or dwell, with start and end times (virtual microseconds), positions (galvo units), laser state, effective power
and frequency.

Lists run instantly in wall time. Command meanings follow the encodings in `controller.py`, which come from
reverse engineering; commands the simulator does not model are recorded as unknown, not guessed. It checks what
MeerK40t sends, not how material burns.

From the console:

```
lmc_sim on              # next connection uses the simulated board (setting: lmc_simulator)
lmc_sim status          # lists, jumps, marks, dwells, burn time, max power
lmc_sim check -m 50     # safety checks, with a 50% power limit
lmc_sim clear           # forget the burn log
lmc_sim off             # back to USB
```

`check()` reports:
- `power-unset`: the laser emits with no power set;
- `speed-unset`: a mark with no mark speed;
- `power-limit`: power above `max_power`;
- `repeat-burn`: the same segment marked twice, unless `allow_repeats`;
- `outside-region`: a mark leaving `region`;
- `unknown-command`: a command the simulator does not model.

In tests, pass a simulator to the driver and read its log (see `test/test_galvo_simulator.py`):

```python
sim = GalvoSimulator(source="fiber")
driver = BalorDriver(service, connection_factory=lambda log, dev: sim)
driver.pulse(50, power=200)
sim.assert_safe(max_power=20)
```

## Field Calibration Without EZCAD

The board corrects lens distortion with a 65 x 65 table of (dx, dy) offsets, uploaded on connect from the
`corfile` setting. `corfile.py` can make that file from MeerK40t's own calibration burn:

1. Open the corfile screen and burn the calibration pattern (a square with centre lines, 80% of the field by
   default).
2. Measure the 12 half edges and centre lines in mm and enter them as cf_1 .. cf_12 (Correction-Values).
3. Export from the corfile screen, or on the console: `cor_generate --use my.cor` (`-s` for a pattern size
   other than the default 0x6666 galvo units).
4. Reconnect: the table is uploaded. Burn the pattern again and check.

`cor_generate` fits a model of the field (scale per axis, pincushion/barrel bow per axis, trapezoid) to the 12
lengths and writes the table that cancels it for the current lens size, in the float `LMC1COR_1.0` format.
Distances alone cannot show a shift or rotation of the whole field.

Assumptions still to confirm on a real board (see the `corfile.py` docstring): grid spacing of 1024 galvo units,
row-by-row file order (`OUTER_AXIS`), offsets added to the commanded position with bilinear interpolation. It is
also not verified that EZCAD opens the files written here (only the scale is filled in their header).

The simulator applies the uploaded table and can model a distorted lens (`GalvoSimulator(distortion=...)`), so
the whole loop is tested in `test/test_galvo_simulator.py` (`test_calibration_without_ezcad_end_to_end`): on a
simulated lens that is off by up to 2.7 mm, the generated file brings every pattern length within 0.002 mm.

## Mark-Cell Interface (vision runner)

`cell.py` lets an outside program run a stop-and-mark cell: it finds each part with a camera, switches the belt,
and tells MeerK40t where the part is. `cellserver start` listens on **127.0.0.1 only** (port 2082, `--port`),
newline-delimited JSON, one reply per request. Set the device setting `cell_token` to require `"token"` in every
request.

| Request | Does |
|---|---|
| `{"cmd":"hello"}` | protocol version, device, belt state |
| `{"cmd":"teach","x":40,"y":30,"angle":0}` | the design as it is now sits on a part at this pose (mm, degrees, scene coordinates) |
| `{"cmd":"place","x":61.2,"y":48.9,"angle":12.5}` | moves the design onto a part at this pose; absolute (relative to teach), so nothing drifts |
| `{"cmd":"run","wait":true,"timeout":60}` | plans and marks; refused while the belt is on; replies when done (`time_s`) |
| `{"cmd":"io","belt":true}` | switches the belt output: board bit `cell_belt_bit` (default 4 = Out4), `cell_belt_active_low` inverts |
| `{"cmd":"status"}` | idle or running, belt, taught and placed poses |
| `{"cmd":"abort"}` | belt off first, then estop |

Tests: `test/test_galvo_cell.py`, on the simulated LMC board.

## GUI Integration

The module provides several GUI panels:

- **Configuration Panel**: Device settings and hardware parameters
- **Controller Panel**: Real-time status monitoring and control
- **Operation Properties**: Laser-specific operation settings
- **Coordinate Scene**: Visual coordinate system calibration

## Development Notes

### Threading Model

- **Main Thread**: UI and kernel communication
- **Controller Thread**: Hardware communication and command processing
- **Driver Thread**: Cutcode translation and optimization

### Error Handling

- **USB Communication**: Robust error recovery and reconnection
- **Hardware Limits**: Automatic constraint checking and warnings
- **Status Monitoring**: Comprehensive error reporting and diagnostics

### Testing

- **Mock Connection**: `mock_connection.py` for offline testing
- **Unit Tests**: Comprehensive test coverage in `test_drivers_galvo.py`
- **Integration Tests**: End-to-end hardware validation

## Licensing

Balor's original code was GPL licenced but was completely scrapped in pieces over time for this project. The new code still uses the name balor but was recoded from scratch based on various needs. For example the old balor code wasn't well suited to run uncompleted code and send packets while code in another thread is building that data. The replacement uses the name balor but is only based on some of the original research and none of the original code, outside of sections which were written specifically by me (Tatarize) originally anyway. 
