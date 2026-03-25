# RFM9x InvalidVersion Error - Diagnostic Guide

## The Error
You're getting `InvalidVersion` when initializing the RFM9x. This means the version register (0x42) is not reading `0x12` as expected for an SX1276 chip.

## Common Causes

### 1. **SPI Communication Issues**
- Wrong wiring (MISO/MOSI swapped, wrong CS pin)
- Incorrect SPI mode (should be Mode 0)
- SPI clock too fast (try reducing to 1MHz or lower)
- Poor connections or loose wires

### 2. **Timing Issues**
- Insufficient reset delays (fixed in latest code with `new_with_delay`)
- ESP32 spin loops may be optimized away by compiler

### 3. **Hardware Issues**
- RFM9x module not powered (needs 3.3V)
- Incompatible module (not an SX1276-based RFM9x)
- Defective module

## Diagnostic Steps

### Step 1: Add Debug Output
Add this diagnostic code **before** creating the radio:

```rust
use log::*;

// Test SPI communication with manual register reads
info!("Testing SPI communication...");

// Read version register multiple times
for i in 0..5 {
    let mut read_buf = [0x42 & 0x7F, 0x00]; // Read register 0x42
    if let Ok(()) = spi_device.transfer_in_place(&mut read_buf) {
        info!("Attempt {}: Version register = 0x{:02X} (expected 0x12)", i, read_buf[1]);
    } else {
        error!("Attempt {}: SPI transfer failed!", i);
    }
    FreeRtos::delay_ms(100);
}

// Read operation mode register (0x01)
let mut read_buf = [0x01 & 0x7F, 0x00];
if let Ok(()) = spi_device.transfer_in_place(&mut read_buf) {
    info!("OpMode register = 0x{:02X}", read_buf[1]);
}
```

### Step 2: Check Expected Readings
- **Version register (0x42)**: Should read `0x12` for SX1276
- **If you read `0x00` or `0xFF`**: SPI communication is broken
  - Check wiring
  - Verify CS pin is correct
  - Check power supply
- **If you read a different value**: You might have a different chip variant

### Step 3: Verify SPI Configuration
Your current SPI setup uses:
```rust
baudrate: 1MHz    // Good, conservative speed
// Mode should be 0 (CPOL=0, CPHA=0) - check if this is default
```

Try explicitly setting SPI mode if needed:
```rust
use esp_idf_svc::hal::spi::config::MODE_0;

let spi_device = SpiDeviceDriver::new(
    spi,
    Some(peripherals.pins.gpio5), // cs
    &Config::new()
        .baudrate(1_u32.MHz().into())
        .data_mode(MODE_0),  // Explicitly set mode 0
).unwrap();
```

### Step 4: Use the New `new_with_delay` Method
The library now has improved delay handling. Update your code to use FreeRTOS delays:

```rust
use esp_idf_svc::hal::delay::FreeRtos;

let mut delay = FreeRtos;
let mut radio = Rfm9x::new_with_delay(spi_device, rst, FREQUENCY, &mut delay)
    .map_err(|e| {
        error!("Radio init failed: {:?}", e);
        e
    })
    .expect("Radio init failed");
```

This will show you the actual version number being read, helping diagnose the issue.

## Hardware Wiring Checklist
Double-check your connections:

```
RFM9x          ESP32
------         -----
VCC     →      3.3V
GND     →      GND
MISO    →      GPIO19 (your CIPO)
MOSI    →      GPIO23 (your COPI)
SCK     →      GPIO18
CS      →      GPIO5
RST     →      GPIO14
```

## Additional Resources

### If the module uses a different chip:
- **RFM95/96/97/98** all use SX1276 (version 0x12)
- **Earlier models** might use SX1272 (version 0x22)
- Check your module's datasheet

### SPI Mode Reference:
- RFM9x uses **SPI Mode 0**: CPOL=0 (clock idle low), CPHA=0 (sample on leading edge)
