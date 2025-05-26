pub(crate) mod err;

use core::convert::TryInto;
use err::SpiError;

use crate::conf::Config;
use crate::op::*;
use crate::reg::*;
// use err::OutputPinError;

use self::err::{PinError, SxError};

type Pins<TNRST, TBUSY, TANT, TDIO1> = (TNRST, TBUSY, TANT, TDIO1);

const NOP: u8 = 0x00;

/// Calculates the rf_freq value that should be passed to SX126x::set_rf_frequency
/// based on the desired RF frequency and the XTAL frequency.
///
/// Example calculation for 868MHz:
/// 13.4.1.: RFfrequecy = (RFfreq * Fxtal) / 2^25 = 868M
/// -> RFfreq =
/// -> RFfrequecy ~ ((RFfreq >> 12) * (Fxtal >> 12)) >> 1
pub fn calc_rf_freq(rf_frequency: f32, f_xtal: f32) -> u32 {
    (rf_frequency * (33554432. / f_xtal)) as u32
}

/// Wrapper around a Semtech SX1261/62 LoRa modem
pub struct SX126x<TSPI, TNRST, TBUSY, TANT, TDIO1> {
    spi: TSPI,
    nrst_pin: TNRST,
    busy_pin: TBUSY,
    ant_pin: TANT,
    dio1_pin: TDIO1,
}

impl<TSPI, TNRST, TBUSY, TANT, TDIO1> SX126x<TSPI, TNRST, TBUSY, TANT, TDIO1> {
    // Create a new SX126x
    pub fn new(spi: TSPI, pins: Pins<TNRST, TBUSY, TANT, TDIO1>) -> Self {
        let (nrst_pin, busy_pin, ant_pin, dio1_pin) = pins;
        Self {
            spi,
            nrst_pin,
            busy_pin,
            ant_pin,
            dio1_pin,
        }
    }
}

#[cfg(not(any(feature = "async", feature = "blocking")))]
compile_error!("At least one of \"async\" and \"blocking\" features must be enabled");

#[cfg(feature = "blocking")]
impl<TSPI, TNRST, TBUSY, TANT, TDIO1, TSPIERR, TPINERR> SX126x<TSPI, TNRST, TBUSY, TANT, TDIO1>
where
    TPINERR: core::fmt::Debug,
    TSPI: embedded_hal::spi::SpiDevice<Error = TSPIERR>,
    TNRST: embedded_hal::digital::OutputPin<Error = TPINERR>,
    TBUSY: embedded_hal::digital::InputPin<Error = TPINERR>,
    TANT: embedded_hal::digital::OutputPin<Error = TPINERR>,
    TDIO1: embedded_hal::digital::InputPin<Error = TPINERR>,
{

    // Initialize and configure the SX126x using the provided Config
    pub fn init(&mut self, conf: Config) -> Result<(), SxError<TSPIERR, TPINERR>> {
        // Reset the sx
        self.reset()?;

        // 1. If not in STDBY_RC mode, then go to this mode with the command SetStandby(...)
        self.set_standby(crate::op::StandbyConfig::StbyRc)?;

        // 2. Define the protocol (LoRa® or FSK) with the command SetPacketType(...)
        self.set_packet_type(conf.packet_type)?;

        // 3. Define the RF frequency with the command SetRfFrequency(...)
        self.set_rf_frequency(conf.rf_freq)?;

        if let Some((tcxo_voltage, tcxo_delay)) = conf.tcxo_opts {
            self.set_dio3_as_tcxo_ctrl(tcxo_voltage, tcxo_delay)?;
        }

        // Calibrate
        self.calibrate(conf.calib_param)?;
        self.calibrate_image(CalibImageFreq::from_rf_frequency(conf.rf_frequency))?;

        // 4. Define the Power Amplifier configuration with the command SetPaConfig(...)
        self.set_pa_config(conf.pa_config)?;

        // 5. Define output power and ramping time with the command SetTxParams(...)
        self.set_tx_params(conf.tx_params)?;

        // 6. Define where the data payload will be stored with the command SetBufferBaseAddress(...)
        self.set_buffer_base_address(0x00, 0x00)?;

        // 7. Send the payload to the data buffer with the command WriteBuffer(...)
        // This is done later in SX126x::write_bytes

        // 8. Define the modulation parameter according to the chosen protocol with the command SetModulationParams(...) 1
        self.set_mod_params(conf.mod_params)?;

        // 9. Define the frame format to be used with the command SetPacketParams(...) 2
        if let Some(packet_params) = conf.packet_params {
            self.set_packet_params(packet_params)?;
        }

        // 10. Configure DIO and IRQ: use the command SetDioIrqParams(...) to select TxDone IRQ and map this IRQ to a DIO (DIO1,
        // DIO2 or DIO3)
        self.set_dio_irq_params(
            conf.dio1_irq_mask,
            conf.dio1_irq_mask,
            conf.dio2_irq_mask,
            conf.dio3_irq_mask,
        )?;
        self.set_dio2_as_rf_switch_ctrl(true)?;

        // 11. Define Sync Word value: use the command WriteReg(...) to write the value of the register via direct register access
        self.set_sync_word(conf.sync_word)?;

        // The rest of the steps are done by the user
        Ok(())
    }

    /// Set the LoRa Sync word
    /// Use 0x3444 for public networks like TTN
    /// Use 0x1424 for private networks
    pub fn set_sync_word(&mut self, sync_word: u16) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.write_register(Register::LoRaSyncWordMsb, &sync_word.to_be_bytes())
    }

    /// Set the modem packet type, which can be either GFSK of LoRa
    /// Note: GFSK is not fully supported by this crate at the moment
    pub fn set_packet_type(
        &mut self,
        packet_type: PacketType,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x8A, packet_type as u8])
    }

    /// Put the modem in standby mode
    pub fn set_standby(
        &mut self,

        standby_config: StandbyConfig,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x80, standby_config as u8])
    }

    /// Get the current status of the modem
    pub fn get_status(&mut self) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut result = [0xC0, NOP];
        self.spi_transfer_in_place(&mut result)?;

        Ok(result[1].into())
    }

    pub fn set_fs(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0xC1])
    }

    pub fn get_stats(&mut self) -> Result<Stats, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x10, NOP, NOP, NOP, NOP, NOP, NOP, NOP];
        self.spi_transfer_in_place(&mut result)?;

        Ok(TryInto::<[u8; 7]>::try_into(&result[1..]).unwrap().into())
    }

    /// Calibrate image
    pub fn calibrate_image(
        &mut self,

        freq: CalibImageFreq,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let freq: [u8; 2] = freq.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x98]), embedded_hal::spi::Operation::Write(&freq)];
        self.spi_transaction(&mut ops)
    }

    /// Calibrate modem
    pub fn calibrate(&mut self, calib_param: CalibParam) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x89, calib_param.into()])
    }

    /// Write data into a register
    pub fn write_register(
        &mut self,

        register: Register,
        data: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let start_addr = (register as u16).to_be_bytes();
        let mut ops = [
            embedded_hal::spi::Operation::Write(&[0x0D]),
            embedded_hal::spi::Operation::Write(&start_addr),
            embedded_hal::spi::Operation::Write(data),
        ];

        self.spi_transaction(&mut ops)
    }

    /// Read data from a register
    pub fn read_register(
        &mut self,

        start_addr: u16,
        result: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        debug_assert!(!result.is_empty());
        let start_addr = start_addr.to_be_bytes();

        let mut ops = [
            embedded_hal::spi::Operation::Write(&[0x1D]),
            embedded_hal::spi::Operation::Write(&start_addr),
            embedded_hal::spi::Operation::Read(result),
        ];

        self.spi_transaction(&mut ops)?;
        Ok(())
    }

    /// Write data into the buffer at the defined offset
    pub fn write_buffer(
        &mut self,

        offset: u8,
        data: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x0E, offset];
        let mut ops = [embedded_hal::spi::Operation::Write(&header), embedded_hal::spi::Operation::Write(data)];
        self.spi_transaction(&mut ops)
    }

    /// Read data from the data from the defined offset
    pub fn read_buffer(
        &mut self,

        offset: u8,
        result: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x1E, offset, NOP];
        let mut ops = [embedded_hal::spi::Operation::Write(&header), embedded_hal::spi::Operation::Read(result)];
        self.spi_transaction(&mut ops)
    }

    /// Configure the dio2 pin as RF control switch
    pub fn set_dio2_as_rf_switch_ctrl(
        &mut self,

        enable: bool,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x9D, enable as u8])
    }

    pub fn get_packet_status(&mut self) -> Result<PacketStatus, SxError<TSPIERR, TPINERR>> {
        let header = [0x14, NOP];
        let mut result = [NOP; 3];
        let mut ops = [embedded_hal::spi::Operation::Write(&header), embedded_hal::spi::Operation::Read(&mut result)];
        self.spi_transaction(&mut ops)?;

        Ok(result.into())
    }

    /// Configure the dio3 pin as TCXO control switch
    pub fn set_dio3_as_tcxo_ctrl(
        &mut self,

        tcxo_voltage: TcxoVoltage,
        tcxo_delay: TcxoDelay,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x97, tcxo_voltage as u8];
        let tcxo_delay: [u8; 3] = tcxo_delay.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&header), embedded_hal::spi::Operation::Write(&tcxo_delay)];
        self.spi_transaction(&mut ops)
    }

    /// Clear device error register
    pub fn clear_device_errors(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x07, NOP, NOP])
    }

    /// Get current device errors
    pub fn get_device_errors(&mut self) -> Result<DeviceErrors, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x17, NOP, NOP, NOP];
        self.spi_transfer_in_place(&mut result)?;
        Ok(DeviceErrors::from(u16::from_le_bytes(
            result[2..].try_into().unwrap(),
        )))
    }

    /// Reset the device py pulling nrst low for a while
    pub fn reset(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        critical_section::with(|_| -> Result<(), SxError<TSPIERR, TPINERR>> {
            self.nrst_pin.set_low()
                .map_err(PinError::Output)?;
            // 8.1: The pin should be held low for typically 100 μs for the Reset to happen
            self.spi.transaction(&mut [embedded_hal::spi::Operation::DelayNs(200_000)])
                .map_err(SpiError::Write)?;
            self.nrst_pin.set_high()
                .map_err(PinError::Output)?;
            Ok(())
        })?;
        // Wait for busy line to go low
        self.wait_on_busy()
    }

    /// Enable antenna
    pub fn set_ant_enabled(&mut self, enabled: bool) -> Result<(), TPINERR> {
        if enabled {
            self.ant_pin.set_high()
        } else {
            self.ant_pin.set_low()
        }
    }

    /// Configure IRQ
    pub fn set_dio_irq_params(
        &mut self,

        irq_mask: IrqMask,
        dio1_mask: IrqMask,
        dio2_mask: IrqMask,
        dio3_mask: IrqMask,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let irq = (Into::<u16>::into(irq_mask)).to_be_bytes();
        let dio1 = (Into::<u16>::into(dio1_mask)).to_be_bytes();
        let dio2 = (Into::<u16>::into(dio2_mask)).to_be_bytes();
        let dio3 = (Into::<u16>::into(dio3_mask)).to_be_bytes();
        let mut ops = [
            embedded_hal::spi::Operation::Write(&[0x08]),
            embedded_hal::spi::Operation::Write(&irq),
            embedded_hal::spi::Operation::Write(&dio1),
            embedded_hal::spi::Operation::Write(&dio2),
            embedded_hal::spi::Operation::Write(&dio3),
        ];
        self.spi_transaction(&mut ops)
    }

    /// Get the current IRQ status
    pub fn get_irq_status(&mut self) -> Result<IrqStatus, SxError<TSPIERR, TPINERR>> {
        let mut status = [NOP, NOP, NOP];
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x12]), embedded_hal::spi::Operation::Read(&mut status)];
        self.spi_transaction(&mut ops)?;
        let irq_status: [u8; 2] = [status[1], status[2]];
        Ok(u16::from_be_bytes(irq_status).into())
    }

    /// Clear the IRQ status
    pub fn clear_irq_status(&mut self, mask: IrqMask) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let mask = Into::<u16>::into(mask).to_be_bytes();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x02]), embedded_hal::spi::Operation::Write(&mask)];
        self.spi_transaction(&mut ops)
    }

    /// Put the device in TX mode. It will start sending the data written in the buffer,
    /// starting at the configured offset
    pub fn set_tx(&mut self, timeout: RxTxTimeout) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut buf = [0x83u8; 4];
        let timeout: [u8; 3] = timeout.into();
        buf[1..].copy_from_slice(&timeout);

        self.spi_transfer_in_place(&mut buf)?;
        Ok(timeout[1].into())
    }

    pub fn set_rx(&mut self, timeout: RxTxTimeout) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut buf = [0x82u8; 4];
        let timeout: [u8; 3] = timeout.into();
        buf[1..].copy_from_slice(&timeout);

        self.spi_write(&buf)?;
        Ok(timeout[0].into())
    }

    /// Set packet parameters
    pub fn set_packet_params(
        &mut self,

        params: PacketParams,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 9] = params.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x8C]), embedded_hal::spi::Operation::Write(&params)];
        self.spi_transaction(&mut ops)
    }

    /// Set modulation parameters
    pub fn set_mod_params(&mut self, params: ModParams) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 8] = params.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x8B]), embedded_hal::spi::Operation::Write(&params)];
        self.spi_transaction(&mut ops)
    }

    /// Set TX parameters
    pub fn set_tx_params(&mut self, params: TxParams) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 2] = params.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x8E]), embedded_hal::spi::Operation::Write(&params)];
        self.spi_transaction(&mut ops)
    }

    /// Set RF frequency. This writes the passed rf_freq directly to the modem.
    /// Use sx1262::calc_rf_freq to calulate the correct value based
    /// On the XTAL frequency and the desired RF frequency
    pub fn set_rf_frequency(&mut self, rf_freq: u32) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let rf_freq = rf_freq.to_be_bytes();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x86]), embedded_hal::spi::Operation::Write(&rf_freq)];
        self.spi_transaction(&mut ops)
    }

    /// Set Power Amplifier configuration
    pub fn set_pa_config(&mut self, pa_config: PaConfig) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let pa_config: [u8; 4] = pa_config.into();
        let mut ops = [embedded_hal::spi::Operation::Write(&[0x95]), embedded_hal::spi::Operation::Write(&pa_config)];
        self.spi_transaction(&mut ops)
    }

    /// Configure the base addresses in the buffer
    pub fn set_buffer_base_address(
        &mut self,

        tx_base_addr: u8,
        rx_base_addr: u8,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write(&[0x8F, tx_base_addr, rx_base_addr])
    }

    /// High level method to send a message. This methods writes the data in the buffer,
    /// puts the device in TX mode, and waits until the devices
    /// is done sending the data or a timeout occurs.
    /// Please note that this method updates the packet params
    pub fn write_bytes(
        &mut self,
        data: &[u8],
        timeout: RxTxTimeout,
        preamble_len: u16,
        crc_type: packet::LoRaCrcType,
    ) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        use packet::LoRaPacketParams;
        // Write data to buffer
        self.write_buffer(0x00, data)?;

        // Set packet params
        let params = LoRaPacketParams::default()
            .set_preamble_len(preamble_len)
            .set_payload_len(data.len() as u8)
            .set_crc_type(crc_type)
            .into();

        self.set_packet_params(params)?;

        // Set tx mode
        let status = self.set_tx(timeout)?;
        // Wait on dio1 going high
        self.wait_on_dio1()?;
        // Clear IRQ
        self.clear_irq_status(IrqMask::all())?;
        // Write completed!
        Ok(status)
    }

    /// Get Rx buffer status, containing the length of the last received packet
    /// and the address of the first byte received.
    pub fn get_rx_buffer_status(&mut self) -> Result<RxBufferStatus, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x13, NOP, NOP, NOP];
        self.spi_transfer_in_place(&mut result)?;
        Ok(TryInto::<[u8; 2]>::try_into(&result[2..]).unwrap().into())
    }

    /// Busily wait for the busy pin to go low
    pub fn wait_on_busy(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_transaction(&mut [embedded_hal::spi::Operation::DelayNs(1000)])
    }

    /// Busily wait for the dio1 pin to go high
    fn wait_on_dio1(&mut self) -> Result<(), PinError<TPINERR>> {
        while let Ok(true) = self.dio1_pin.is_low() {
            // NOP
        }
        Ok(())
    }

    fn spi_transaction(
        &mut self,
        operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .transaction(operations)
            .map_err(SpiError::Transfer)?;
        while let Ok(true) = self.busy_pin.is_high() {
            // NOP
        }
        Ok(())
    }

    fn spi_transfer_in_place(
        &mut self,
        bytes: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .transfer_in_place(bytes)
            .map_err(SpiError::Transfer)?;
        while let Ok(true) = self.busy_pin.is_high() {
            // NOP
        }
        Ok(())
    }

    fn spi_write(
        &mut self,
        bytes: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .write(bytes)
            .map_err(SpiError::Write)?;
        while let Ok(true) = self.busy_pin.is_high() {
            // NOP
        }
        Ok(())
    }
}

#[cfg(feature = "async")]
impl<TSPI, TNRST, TBUSY, TANT, TDIO1, TSPIERR, TPINERR> SX126x<TSPI, TNRST, TBUSY, TANT, TDIO1>
where
    TPINERR: core::fmt::Debug,
    TSPI: embedded_hal_async::spi::SpiDevice<Error = TSPIERR>,
    TNRST: embedded_hal::digital::OutputPin<Error = TPINERR>,
    TBUSY: embedded_hal_async::digital::Wait<Error = TPINERR>,
    TANT: embedded_hal::digital::OutputPin<Error = TPINERR>,
    TDIO1: embedded_hal_async::digital::Wait<Error = TPINERR>,
{

    // Initialize and configure the SX126x using the provided Config
    pub async fn init_async(&mut self, conf: Config) -> Result<(), SxError<TSPIERR, TPINERR>> {
        // Reset the sx
        self.reset_async().await?;

        // 1. If not in STDBY_RC mode, then go to this mode with the command SetStandby(...)
        self.set_standby_async(crate::op::StandbyConfig::StbyRc).await?;

        // 2. Define the protocol (LoRa® or FSK) with the command SetPacketType(...)
        self.set_packet_type_async(conf.packet_type).await?;

        // 3. Define the RF frequency with the command SetRfFrequency(...)
        self.set_rf_frequency_async(conf.rf_freq).await?;

        if let Some((tcxo_voltage, tcxo_delay)) = conf.tcxo_opts {
            self.set_dio3_as_tcxo_ctrl_async(tcxo_voltage, tcxo_delay).await?;
        }

        // Calibrate
        self.calibrate_async(conf.calib_param).await?;
        self.calibrate_image_async(CalibImageFreq::from_rf_frequency(conf.rf_frequency)).await?;

        // 4. Define the Power Amplifier configuration with the command SetPaConfig(...)
        self.set_pa_config_async(conf.pa_config).await?;

        // 5. Define output power and ramping time with the command SetTxParams(...)
        self.set_tx_params_async(conf.tx_params).await?;

        // 6. Define where the data payload will be stored with the command SetBufferBaseAddress(...)
        self.set_buffer_base_address_async(0x00, 0x00).await?;

        // 7. Send the payload to the data buffer with the command WriteBuffer(...)
        // This is done later in SX126x::write_bytes

        // 8. Define the modulation parameter according to the chosen protocol with the command SetModulationParams(...) 1
        self.set_mod_params_async(conf.mod_params).await?;

        // 9. Define the frame format to be used with the command SetPacketParams(...) 2
        if let Some(packet_params) = conf.packet_params {
            self.set_packet_params_async(packet_params).await?;
        }

        // 10. Configure DIO and IRQ: use the command SetDioIrqParams(...) to select TxDone IRQ and map this IRQ to a DIO (DIO1,
        // DIO2 or DIO3)
        self.set_dio_irq_params_async(
            conf.dio1_irq_mask,
            conf.dio1_irq_mask,
            conf.dio2_irq_mask,
            conf.dio3_irq_mask,
        ).await?;
        self.set_dio2_as_rf_switch_ctrl_async(true).await?;

        // 11. Define Sync Word value: use the command WriteReg(...) to write the value of the register via direct register access
        self.set_sync_word_async(conf.sync_word).await?;

        // The rest of the steps are done by the user
        Ok(())
    }

    /// Set the LoRa Sync word
    /// Use 0x3444 for public networks like TTN
    /// Use 0x1424 for private networks
    pub async fn set_sync_word_async(&mut self, sync_word: u16) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.write_register_async(Register::LoRaSyncWordMsb, &sync_word.to_be_bytes()).await
    }

    /// Set the modem packet type, which can be either GFSK of LoRa
    /// Note: GFSK is not fully supported by this crate at the moment
    pub async fn set_packet_type_async(
        &mut self,
        packet_type: PacketType,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x8A, packet_type as u8]).await
    }

    /// Put the modem in standby mode
    pub async fn set_standby_async(
        &mut self,

        standby_config: StandbyConfig,
    )
    -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x80, standby_config as u8]).await
    }

    /// Get the current status of the modem
    pub async fn get_status_async(&mut self) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut result = [0xC0, NOP];
        self.spi_transfer_in_place_async(&mut result).await?;

        Ok(result[1].into())
    }

    pub async fn set_fs_async(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0xC1]).await
    }

    pub async fn get_stats_async(&mut self) -> Result<Stats, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x10, NOP, NOP, NOP, NOP, NOP, NOP, NOP];
        self.spi_transfer_in_place_async(&mut result).await?;

        Ok(TryInto::<[u8; 7]>::try_into(&result[1..]).unwrap().into())
    }

    /// Calibrate image
    pub async fn calibrate_image_async(
        &mut self,

        freq: CalibImageFreq,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let freq: [u8; 2] = freq.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x98]), embedded_hal_async::spi::Operation::Write(&freq)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Calibrate modem
    pub async fn calibrate_async(&mut self, calib_param: CalibParam) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x89, calib_param.into()]).await
    }

    /// Write data into a register
    pub async fn write_register_async(
        &mut self,

        register: Register,
        data: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let start_addr = (register as u16).to_be_bytes();
        let mut ops = [
            embedded_hal_async::spi::Operation::Write(&[0x0D]),
            embedded_hal_async::spi::Operation::Write(&start_addr),
            embedded_hal_async::spi::Operation::Write(data),
        ];

        self.spi_transaction_async(&mut ops).await
    }

    /// Read data from a register
    pub async fn read_register_async(
        &mut self,

        start_addr: u16,
        result: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        debug_assert!(!result.is_empty());
        let start_addr = start_addr.to_be_bytes();

        let mut ops = [
            embedded_hal_async::spi::Operation::Write(&[0x1D]),
            embedded_hal_async::spi::Operation::Write(&start_addr),
            embedded_hal_async::spi::Operation::Read(result),
        ];

        self.spi_transaction_async(&mut ops).await
    }

    /// Write data into the buffer at the defined offset
    pub async fn write_buffer_async(
        &mut self,

        offset: u8,
        data: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x0E, offset];
        let mut ops = [embedded_hal_async::spi::Operation::Write(&header), embedded_hal_async::spi::Operation::Write(data)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Read data from the data from the defined offset
    pub async fn read_buffer_async(
        &mut self,

        offset: u8,
        result: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x1E, offset, NOP];
        let mut ops = [embedded_hal_async::spi::Operation::Write(&header), embedded_hal_async::spi::Operation::Read(result)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Configure the dio2 pin as RF control switch
    pub async fn set_dio2_as_rf_switch_ctrl_async(
        &mut self,

        enable: bool,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x9D, enable as u8]).await
    }

    pub async fn get_packet_status_async(&mut self) -> Result<PacketStatus, SxError<TSPIERR, TPINERR>> {
        let header = [0x14, NOP];
        let mut result = [NOP; 3];
        let mut ops = [embedded_hal_async::spi::Operation::Write(&header), embedded_hal_async::spi::Operation::Read(&mut result)];
        self.spi_transaction_async(&mut ops).await?;

        Ok(result.into())
    }

    /// Configure the dio3 pin as TCXO control switch
    pub async fn set_dio3_as_tcxo_ctrl_async(
        &mut self,

        tcxo_voltage: TcxoVoltage,
        tcxo_delay: TcxoDelay,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let header = [0x97, tcxo_voltage as u8];
        let tcxo_delay: [u8; 3] = tcxo_delay.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&header), embedded_hal_async::spi::Operation::Write(&tcxo_delay)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Clear device error register
    pub async fn clear_device_errors_async(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x07, NOP, NOP]).await
    }

    /// Get current device errors
    pub async fn get_device_errors_async(&mut self) -> Result<DeviceErrors, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x17, NOP, NOP, NOP];
        self.spi_transfer_in_place_async(&mut result).await?;

        Ok(DeviceErrors::from(u16::from_le_bytes(
            result[2..].try_into().unwrap(),
        )))
    }

    /// Reset the device py pulling nrst low for a while
    pub async fn reset_async(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.nrst_pin.set_low().map_err(PinError::Output)?;
        // 8.1: The pin should be held low for typically 100 μs for the Reset to happen
        self.spi
            .transaction(&mut [embedded_hal_async::spi::Operation::DelayNs(200_000)]).await
            .map_err(SpiError::Write)?; // FIXME: Maybe SpiError::Transaction
        self.nrst_pin
            .set_high()
            .map_err(PinError::Output)?;
        self.wait_on_busy_async().await
    }

    /// Enable antenna
    pub async fn set_ant_enabled_async(&mut self, enabled: bool) -> Result<(), TPINERR> {
        if enabled {
            self.ant_pin.set_high()
        } else {
            self.ant_pin.set_low()
        }
    }

    /// Configure IRQ
    pub async fn set_dio_irq_params_async(
        &mut self,

        irq_mask: IrqMask,
        dio1_mask: IrqMask,
        dio2_mask: IrqMask,
        dio3_mask: IrqMask,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let irq = (Into::<u16>::into(irq_mask)).to_be_bytes();
        let dio1 = (Into::<u16>::into(dio1_mask)).to_be_bytes();
        let dio2 = (Into::<u16>::into(dio2_mask)).to_be_bytes();
        let dio3 = (Into::<u16>::into(dio3_mask)).to_be_bytes();
        let mut ops = [
            embedded_hal_async::spi::Operation::Write(&[0x08]),
            embedded_hal_async::spi::Operation::Write(&irq),
            embedded_hal_async::spi::Operation::Write(&dio1),
            embedded_hal_async::spi::Operation::Write(&dio2),
            embedded_hal_async::spi::Operation::Write(&dio3),
        ];
        self.spi_transaction_async(&mut ops).await
    }

    /// Get the current IRQ status
    pub async fn get_irq_status_async(&mut self) -> Result<IrqStatus, SxError<TSPIERR, TPINERR>> {
        let mut status = [NOP, NOP, NOP];
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x12]), embedded_hal_async::spi::Operation::Read(&mut status)];
        self.spi_transaction_async(&mut ops).await?;
        let irq_status: [u8; 2] = [status[1], status[2]];
        Ok(u16::from_be_bytes(irq_status).into())
    }

    /// Clear the IRQ status
    pub async fn clear_irq_status_async(&mut self, mask: IrqMask) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let mask = Into::<u16>::into(mask).to_be_bytes();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x02]), embedded_hal_async::spi::Operation::Write(&mask)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Put the device in TX mode. It will start sending the data written in the buffer,
    /// starting at the configured offset
    pub async fn set_tx_async(&mut self, timeout: RxTxTimeout) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut buf = [0x83u8; 4];
        let timeout: [u8; 3] = timeout.into();
        buf[1..].copy_from_slice(&timeout);

        self.spi_transfer_in_place_async(&mut buf).await?;

        Ok(timeout[1].into())
    }

    pub async fn set_rx_async(&mut self, timeout: RxTxTimeout) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        let mut buf = [0x82u8; 4];
        let timeout: [u8; 3] = timeout.into();
        buf[1..].copy_from_slice(&timeout);

        self.spi_write_async(&buf).await?;

        Ok(timeout[0].into())
    }

    /// Set packet parameters
    pub async fn set_packet_params_async(
        &mut self,

        params: PacketParams,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 9] = params.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x8C]), embedded_hal_async::spi::Operation::Write(&params)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Set modulation parameters
    pub async fn set_mod_params_async(&mut self, params: ModParams) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 8] = params.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x8B]), embedded_hal_async::spi::Operation::Write(&params)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Set TX parameters
    pub async fn set_tx_params_async(&mut self, params: TxParams) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let params: [u8; 2] = params.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x8E]), embedded_hal_async::spi::Operation::Write(&params)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Set RF frequency. This writes the passed rf_freq directly to the modem.
    /// Use sx1262::calc_rf_freq to calulate the correct value based
    /// On the XTAL frequency and the desired RF frequency
    pub async fn set_rf_frequency_async(&mut self, rf_freq: u32) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let rf_freq = rf_freq.to_be_bytes();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x86]), embedded_hal_async::spi::Operation::Write(&rf_freq)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Set Power Amplifier configuration
    pub async fn set_pa_config_async(&mut self, pa_config: PaConfig) -> Result<(), SxError<TSPIERR, TPINERR>> {
        let pa_config: [u8; 4] = pa_config.into();
        let mut ops = [embedded_hal_async::spi::Operation::Write(&[0x95]), embedded_hal_async::spi::Operation::Write(&pa_config)];
        self.spi_transaction_async(&mut ops).await
    }

    /// Configure the base addresses in the buffer
    pub async fn set_buffer_base_address_async(
        &mut self,

        tx_base_addr: u8,
        rx_base_addr: u8,
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_write_async(&[0x8F, tx_base_addr, rx_base_addr]).await
    }

    /// High level method to send a message. This methods writes the data in the buffer,
    /// puts the device in TX mode, and waits until the devices
    /// is done sending the data or a timeout occurs.
    /// Please note that this method updates the packet params
    pub async fn write_bytes_async(
        &mut self,
        data: &[u8],
        timeout: RxTxTimeout,
        preamble_len: u16,
        crc_type: packet::LoRaCrcType,
    ) -> Result<Status, SxError<TSPIERR, TPINERR>> {
        use packet::LoRaPacketParams;
        // Write data to buffer
        self.write_buffer_async(0x00, data).await?;

        // Set packet params
        let params = LoRaPacketParams::default()
            .set_preamble_len(preamble_len)
            .set_payload_len(data.len() as u8)
            .set_crc_type(crc_type)
            .into();

        self.set_packet_params_async(params).await?;

        // Set tx mode
        let status = self.set_tx_async(timeout).await?;
        // Wait on dio1 going high
        self.wait_on_dio1_async().await?;
        // Clear IRQ
        self.clear_irq_status_async(IrqMask::all()).await?;
        // Write completed!
        Ok(status)
    }

    /// Get Rx buffer status, containing the length of the last received packet
    /// and the address of the first byte received.
    pub async fn get_rx_buffer_status_async(&mut self) -> Result<RxBufferStatus, SxError<TSPIERR, TPINERR>> {
        let mut result = [0x13, NOP, NOP, NOP];
        self.spi_transfer_in_place_async(&mut result).await?;

        Ok(TryInto::<[u8; 2]>::try_into(&result[2..]).unwrap().into())
    }

    /// Busily wait for the busy pin to go low
    pub async fn wait_on_busy_async(&mut self) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi_transaction_async(&mut [embedded_hal_async::spi::Operation::DelayNs(1000)]).await
    }

    /// Busily wait for the dio1 pin to go high
    async fn wait_on_dio1_async(&mut self) -> Result<(), PinError<TPINERR>> {
        self.dio1_pin.wait_for_high().await
            .map_err(PinError::Input)
            .map_err(Into::into)
    }

    async fn spi_transaction_async(
        &mut self,
        operations: &mut [embedded_hal_async::spi::Operation<'_, u8>],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .transaction(operations).await
            .map_err(SpiError::Transfer)?;
        self.busy_pin.wait_for_low().await
            .map_err(PinError::Input)
            .map_err(Into::into)
    }

    async fn spi_transfer_in_place_async(
        &mut self,
        bytes: &mut [u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .transfer_in_place(bytes).await
            .map_err(SpiError::Transfer)?;
        self.busy_pin.wait_for_low().await
            .map_err(PinError::Input)
            .map_err(Into::into)
    }

    async fn spi_write_async(
        &mut self,
        bytes: &[u8],
    ) -> Result<(), SxError<TSPIERR, TPINERR>> {
        self.spi
            .write(bytes).await
            .map_err(SpiError::Write)?;
        self.busy_pin.wait_for_low().await
            .map_err(PinError::Input)
            .map_err(Into::into)
    }
}
