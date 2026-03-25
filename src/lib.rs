use embedded_hal::spi::SpiDevice;
use embedded_hal::digital::OutputPin;
use embedded_hal::delay::DelayNs;

// ── Register addresses ────────────────────────────────────────────────────────
const REG_FIFO: u8          = 0x00;
const REG_OP_MODE: u8       = 0x01;
const REG_FRF_MSB: u8       = 0x06;
const REG_FRF_MID: u8       = 0x07;
const REG_FRF_LSB: u8       = 0x08;
const REG_LNA: u8           = 0x0C;
const REG_FIFO_ADDR_PTR: u8 = 0x0D;
const REG_FIFO_RX_BASE: u8  = 0x0F;
const REG_FIFO_RX_CURR: u8  = 0x10;
const REG_IRQ_FLAGS: u8     = 0x12;
const REG_RX_NB_BYTES: u8   = 0x13;
const REG_MODEM_CONFIG1: u8 = 0x1D;
const REG_MODEM_CONFIG2: u8 = 0x1E;
const REG_MODEM_CONFIG3: u8 = 0x26;
const REG_SYNC_WORD: u8     = 0x39;

// ── OpMode values ─────────────────────────────────────────────────────────────
const MODE_LONG_RANGE: u8   = 0x80; // LoRa bit
const MODE_SLEEP: u8        = 0x00;
const MODE_STDBY: u8        = 0x01;
const MODE_RX_CONT: u8      = 0x05;

// ── IRQ flags ─────────────────────────────────────────────────────────────────
const IRQ_RX_DONE: u8       = 0x40;
const IRQ_CRC_ERROR: u8     = 0x20;

// ── Sensible defaults ─────────────────────────────────────────────────────────
// BW = 125kHz, CR = 4/5, explicit header
const MODEM_CONFIG1: u8     = 0x72;
// SF = 7, CRC on
const MODEM_CONFIG2: u8     = 0x74;
// LNA boost, LowDataRateOptimize off
const MODEM_CONFIG3: u8     = 0x04;

#[derive(Debug)]
pub enum Error<SpiE, PinE> {
    Spi(SpiE),
    Pin(PinE),
    CrcError,
    InvalidVersion(u8), // Now includes the version that was read
}

pub struct Rfm9x<SPI, RST> {
    spi: SPI,
    rst: RST,
}

// Simple no-delay implementation for backwards compatibility
struct NoDelay;
impl embedded_hal::delay::DelayNs for NoDelay {
    fn delay_ns(&mut self, _ns: u32) {}
    fn delay_us(&mut self, _us: u32) {}
    fn delay_ms(&mut self, _ms: u32) {}
}

impl<SPI, RST, SpiE, PinE> Rfm9x<SPI, RST>
where
    SPI: SpiDevice<u8, Error = SpiE>,
    RST: OutputPin<Error = PinE>,
{
    /// Initialize the RFM9x in LoRa RX mode.
    /// `frequency_mhz`: e.g. 915 for 915MHz, 868 for 868MHz
    /// 
    /// NOTE: This uses spin loops for delays. Use `new_with_delay()` for better timing control.
    pub fn new(spi: SPI, rst: RST, frequency_mhz: u32) -> Result<Self, Error<SpiE, PinE>> {
        Self::new_with_delay(spi, rst, frequency_mhz, &mut NoDelay)
    }

    /// Initialize the RFM9x with a custom delay provider for better timing control.
    /// Recommended for production use as it provides accurate delays.
    pub fn new_with_delay<D: DelayNs>(
        mut spi: SPI,
        mut rst: RST,
        frequency_mhz: u32,
        delay: &mut D,
    ) -> Result<Self, Error<SpiE, PinE>> {
        // Hardware reset - RFM9x needs at least 100us low, 5ms high
        rst.set_low().map_err(Error::Pin)?;
        delay.delay_ms(10); // 10ms to be safe
        rst.set_high().map_err(Error::Pin)?;
        delay.delay_ms(10); // 10ms for chip to stabilize

        // Verify we're talking to an SX1276 (version register = 0x42, should read 0x12)
        let version = reg_read(&mut spi, 0x42).map_err(Error::Spi)?;
        if version != 0x12 {
            return Err(Error::InvalidVersion(version));
        }

        // Enter sleep mode, then set LoRa mode bit (must be done in sleep)
        reg_write(&mut spi, REG_OP_MODE, MODE_LONG_RANGE | MODE_SLEEP).map_err(Error::Spi)?;
        delay.delay_ms(10); // Wait for mode change

        // Set frequency
        let frf = (((frequency_mhz as u64) * 1_000_000) << 19) / 32_000_000;
        reg_write(&mut spi, REG_FRF_MSB, ((frf >> 16) & 0xFF) as u8).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_FRF_MID, ((frf >>  8) & 0xFF) as u8).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_FRF_LSB, ( frf        & 0xFF) as u8).map_err(Error::Spi)?;

        // Modem config (BW 125kHz, SF7, CR 4/5, CRC on)
        reg_write(&mut spi, REG_MODEM_CONFIG1, MODEM_CONFIG1).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_MODEM_CONFIG2, MODEM_CONFIG2).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_MODEM_CONFIG3, MODEM_CONFIG3).map_err(Error::Spi)?;

        // Max LNA gain
        reg_write(&mut spi, REG_LNA, 0x23).map_err(Error::Spi)?;

        // LoRa sync word (0x12 = private network, 0x34 = LoRaWAN)
        reg_write(&mut spi, REG_SYNC_WORD, 0x12).map_err(Error::Spi)?;

        // Set RX base address and go into continuous RX
        reg_write(&mut spi, REG_FIFO_RX_BASE, 0x00).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_FIFO_ADDR_PTR, 0x00).map_err(Error::Spi)?;
        reg_write(&mut spi, REG_OP_MODE, MODE_LONG_RANGE | MODE_RX_CONT).map_err(Error::Spi)?;

        Ok(Self { spi, rst })
    }

    /// Poll for a received packet. Returns `Ok(None)` if nothing yet,
    /// `Ok(Some(buf))` on success, or `Err` on CRC/SPI failure.
    pub fn poll_recv(&mut self, buf: &mut [u8]) -> Result<Option<usize>, Error<SpiE, PinE>> {
        let irq = reg_read(&mut self.spi, REG_IRQ_FLAGS).map_err(Error::Spi)?;

        if irq & IRQ_RX_DONE == 0 {
            return Ok(None); // Nothing received yet
        }

        // Clear IRQ flags immediately
        reg_write(&mut self.spi, REG_IRQ_FLAGS, irq).map_err(Error::Spi)?;

        if irq & IRQ_CRC_ERROR != 0 {
            return Err(Error::CrcError);
        }

        let len = reg_read(&mut self.spi, REG_RX_NB_BYTES).map_err(Error::Spi)? as usize;
        let rx_addr = reg_read(&mut self.spi, REG_FIFO_RX_CURR).map_err(Error::Spi)?;

        // Point FIFO ptr at the start of the received packet
        reg_write(&mut self.spi, REG_FIFO_ADDR_PTR, rx_addr).map_err(Error::Spi)?;

        let read_len = len.min(buf.len());
        for byte in buf[..read_len].iter_mut() {
            *byte = reg_read(&mut self.spi, REG_FIFO).map_err(Error::Spi)?;
        }

        Ok(Some(read_len))
    }

    /// Read a register value for debugging purposes
    pub fn read_register(&mut self, reg: u8) -> Result<u8, Error<SpiE, PinE>> {
        reg_read(&mut self.spi, reg).map_err(Error::Spi)
    }
}

// ── SPI helpers ───────────────────────────────────────────────────────────────
// SX1276 SPI protocol: address byte with bit 7 = 0 for read, 1 for write

fn reg_read<SPI: SpiDevice<u8>>(spi: &mut SPI, reg: u8) -> Result<u8, SPI::Error> {
    let mut buf = [reg & 0x7F, 0x00]; // bit 7 clear = read
    spi.transfer_in_place(&mut buf)?;
    Ok(buf[1])
}

fn reg_write<SPI: SpiDevice<u8>>(spi: &mut SPI, reg: u8, val: u8) -> Result<(), SPI::Error> {
    spi.write(&[reg | 0x80, val]) // bit 7 set = write
}
