#![no_std]
#![allow(incomplete_features)]
#![feature(generic_const_exprs)]

#[cfg(feature = "embedded-onewire-traits")]
use embassy_futures::block_on;
use embassy_futures::select::*;
#[cfg(feature = "embedded-onewire-traits")]
use embedded_onewire::OneWireResult;
use esp_hal::{
    gpio::{
        interconnect::*, DriveMode, DriveStrength, Flex, InputConfig, Level, OutputConfig, Pin,
        Pull,
    },
    rmt::{
        PulseCode, Rmt, RxChannel, RxConfig, RxError, RxInstance, TxChannel, TxConfig, TxError,
        TxInstance,
    },
    time::Rate,
    Async,
};

pub struct OneWire<'a> {
    rx: RxChannel<'a, Async>,
    tx: TxChannel<'a, Async>,
    input: InputSignal<'a>,
    #[cfg(feature = "embedded-onewire-traits")]
    overdrive_mode: bool,
}

impl<'a> OneWire<'a> {
    /// Creates the bus on one TX and one RX channel of `rmt`.
    ///
    /// The channels borrow `rmt`, so it must outlive the bus. All timing constants in this
    /// crate assume a 1 MHz tick (1 us), which `new` sets on both channels.
    pub fn new<Txc: TxInstance + 'a, Rxc: RxInstance + 'a, P: Pin + 'a>(
        rmt: &'a Rmt<'_, Async>,
        txc: Txc,
        rxc: Rxc,
        pin: P,
    ) -> Result<Self, Error> {
        // One tick is 1 us. The receiver ends a frame after 1 ms of idle line and ignores
        // pulses shorter than 125 ns (10 cycles of an 80 MHz clock).
        let rx_config = RxConfig::default()
            .with_tick_rate(Rate::from_mhz(1))
            .with_idle_ns(1_000_000)
            .with_min_pulse_ns(125);
        let tx_config = TxConfig::default().with_tick_rate(Rate::from_mhz(1));

        let mut pin: Flex = Flex::new(pin);

        pin.apply_input_config(&InputConfig::default().with_pull(Pull::Up));
        pin.apply_output_config(
            &OutputConfig::default()
                .with_drive_mode(DriveMode::OpenDrain)
                .with_drive_strength(DriveStrength::_40mA),
        );
        pin.set_input_enable(true);
        pin.set_output_enable(true);
        let (input, output) = pin.split();
        let tx_output = output.with_output_inverter(true);
        let rx_input = input.clone().with_input_inverter(true);

        let tx = rmt
            .async_tx_channel(txc, tx_config)
            .map_err(Error::ConfigError)?
            .with_pin(tx_output);
        let rx = rmt
            .async_rx_channel(rxc, rx_config)
            .map_err(Error::ConfigError)?
            .with_pin(rx_input);

        Ok(Self {
            rx,
            tx,
            input,
            #[cfg(feature = "embedded-onewire-traits")]
            overdrive_mode: false,
        })
    }

    pub async fn reset(&mut self) -> Result<bool, Error> {
        let data = [
            PulseCode::new(Level::Low, 60, Level::High, 600),
            PulseCode::new(Level::Low, 600, Level::Low, 0),
        ];
        let mut indata = [PulseCode::default(); 10];

        self.send_and_receive(&mut indata, &data).await?;

        Ok(indata[0].length1() > 0
            && indata[0].length2() > 0
            && indata[1].length1() > 100
            && indata[1].length1() < 200)
    }

    pub async fn send_and_receive(
        &mut self,
        indata: &mut [PulseCode],
        data: &[PulseCode],
    ) -> Result<(), Error> {
        let delay = [PulseCode::new(Level::Low, 30000, Level::Low, 0)]; // timeout delay for 30ms using the RMT tx peripheral.
        if self.input.level() == Level::Low {
            Err(Error::InputNotHigh)?;
        }
        // This relies on select polling in order to set up the rx & tx registers, which is not strictly documented behavior.
        let res = select(self.rx.receive_async(indata), async {
            let r = self.tx.transmit_async(data).await;
            let _ = self.tx.transmit_async(&delay).await;
            r
        })
        .await;

        match res {
            Either::First(Ok(_count)) => Ok(()),
            Either::First(Err(r)) => Err(Error::ReceiveError(r)),
            Either::Second(Ok(())) => Err(Error::ReceiveTimedOut),
            Either::Second(Err(e)) => Err(Error::SendError(e)),
        }
    }

    const ZERO_BIT_LEN: u16 = 70;
    const ONE_BIT_LEN: u16 = 3;

    pub fn encode_bit(bit: bool) -> PulseCode {
        if bit {
            PulseCode::new(
                Level::High,
                Self::ONE_BIT_LEN,
                Level::Low,
                Self::ZERO_BIT_LEN,
            )
        } else {
            PulseCode::new(
                Level::High,
                Self::ZERO_BIT_LEN,
                Level::Low,
                Self::ONE_BIT_LEN,
            )
        }
    }

    pub fn decode_bit(code: PulseCode) -> bool {
        let len = code.length1();
        len < 20
    }

    pub async fn exchange_byte(&mut self, byte: u8) -> Result<u8, Error> {
        let mut data = [PulseCode::end_marker(); 10];
        let mut indata = [PulseCode::default(); 10];
        (0..8).for_each(|n| {
            data[n] = Self::encode_bit(0 != byte & 1 << n);
        });
        self.send_and_receive(&mut indata, &data).await?;
        let mut res: u8 = 0;
        (0..8).for_each(|n| {
            if Self::decode_bit(indata[n]) {
                res |= 1 << n;
            }
        });
        Ok(res)
    }

    pub async fn send_byte(&mut self, byte: u8) -> Result<(), Error> {
        let mut data = [PulseCode::end_marker(); 10];
        (0..8).for_each(|n| {
            data[n] = Self::encode_bit(0 != byte & 1 << n);
        });
        self.tx.transmit_async(&data).await?;
        Ok(())
    }

    pub async fn exchange_bits<const N: usize>(
        &mut self,
        bits: [bool; N],
    ) -> Result<[bool; N], Error>
    where
        [(); N + 1]:,
    {
        let mut data = [PulseCode::end_marker(); N + 1];
        let mut indata = [PulseCode::default(); N + 1];
        for n in 0..N {
            data[n] = Self::encode_bit(bits[n]);
        }
        self.send_and_receive(&mut indata, &data).await?;
        let mut res: [bool; N] = [false; N];
        for n in 0..N {
            res[n] = Self::decode_bit(indata[n]);
        }
        Ok(res)
    }

    pub async fn send_u64(&mut self, val: u64) -> Result<(), Error> {
        for byte in val.to_le_bytes() {
            self.send_byte(byte).await?;
        }
        Ok(())
    }

    pub async fn send_address(&mut self, val: Address) -> Result<(), Error> {
        self.send_u64(val.0).await
    }
}

#[derive(Debug)]
pub enum Error {
    InputNotHigh,
    ReceiveTimedOut,
    ReceiveError(RxError),
    SendError(TxError),
    ConfigError(esp_hal::rmt::ConfigError),
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        match self {
            Error::InputNotHigh => write!(f, "1-Wire input pin is not high at start of operation"),
            Error::ReceiveTimedOut => write!(f, "Timed out waiting for 1-Wire response"),
            Error::ReceiveError(e) => write!(f, "Error receiving 1-Wire response: {:?}", e),
            Error::SendError(e) => write!(f, "Error sending 1-Wire signal: {:?}", e),
            Error::ConfigError(e) => write!(f, "Error configuring 1-Wire RMT channel: {:?}", e),
        }
    }
}

impl core::error::Error for Error {}

#[cfg(feature = "embedded-onewire-traits")]
#[derive(Copy, Clone, Debug)]
pub struct Status {
    presence: bool,
    shortcircuit: bool,
    logic_level: Option<bool>,
}

#[cfg(feature = "embedded-onewire-traits")]
impl embedded_onewire::OneWireStatus for Status {
    fn presence(&self) -> bool {
        self.presence
    }

    fn shortcircuit(&self) -> bool {
        self.shortcircuit
    }

    fn logic_level(&self) -> Option<bool> {
        self.logic_level
    }
}

impl From<TxError> for Error {
    fn from(e: TxError) -> Error {
        Error::SendError(e)
    }
}

impl From<RxError> for Error {
    fn from(e: RxError) -> Error {
        Error::ReceiveError(e)
    }
}

#[derive(PartialEq, Eq, Clone, Copy)]
pub struct Address(pub u64);

impl core::fmt::Debug for Address {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        core::write!(f, "{:X?}", self.0.to_le_bytes())
    }
}

impl core::fmt::Display for Address {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        for k in self.0.to_le_bytes() {
            core::write!(f, "{:X}", k)?;
        }
        Ok(())
    }
}

pub struct Search {
    command: u8,
    address: u64,
    #[cfg(feature = "search-masks")]
    address_mask: u64,
    last_discrepancy: Option<usize>,
    complete: bool,
}

#[derive(Debug)]
pub enum SearchError {
    SearchComplete,
    NoDevicesPresent,
    BusError(Error),
}

impl From<Error> for SearchError {
    fn from(e: Error) -> SearchError {
        SearchError::BusError(e)
    }
}

impl Search {
    pub fn new() -> Search {
        Search {
            command: 0xF0,
            address: 0,
            #[cfg(feature = "search-masks")]
            address_mask: 0,
            last_discrepancy: None,
            complete: false,
        }
    }
    pub fn new_alarm() -> Search {
        Search {
            command: 0xEC,
            address: 0,
            #[cfg(feature = "search-masks")]
            address_mask: 0,
            last_discrepancy: None,
            complete: false,
        }
    }
    #[cfg(feature = "search-masks")]
    pub fn new_with_mask(fixed_bits: u64, bit_mask: u64) -> Search {
        Search {
            command: 0xEC,
            address: fixed_bits,
            address_mask: bit_mask,
            last_discrepancy: None,
            complete: false,
        }
    }
    pub async fn next<'d>(&mut self, ow: &mut OneWire<'d>) -> Result<Address, SearchError> {
        if self.complete {
            return Err(SearchError::SearchComplete);
        }
        let have_devices = ow.reset().await?;
        let mut last_zero = None;
        ow.send_byte(self.command).await?;
        if have_devices {
            for id_bit_number in 0..64 {
                let id_bits = ow.exchange_bits([true, true]).await?;
                let search_direction = match id_bits {
                    #[cfg(feature = "search-masks")]
                    _ if self.address_mask & (1 << id_bit_number) != 0 => {
                        self.address & (1 << id_bit_number) != 0
                    }
                    [false, true] => false,
                    [true, false] => true,
                    [true, true] => {
                        return Err(SearchError::NoDevicesPresent);
                    }
                    [false, false] => {
                        if self.last_discrepancy == Some(id_bit_number) {
                            true
                        } else if Some(id_bit_number) > self.last_discrepancy {
                            last_zero = Some(id_bit_number);
                            false
                        } else {
                            self.address & (1 << id_bit_number) != 0
                        }
                    }
                };
                if search_direction {
                    self.address |= 1 << id_bit_number;
                } else {
                    self.address &= !(1 << id_bit_number);
                }
                ow.exchange_bits([search_direction]).await?;
            }
            self.last_discrepancy = last_zero;
            self.complete = last_zero.is_none();
            Ok(Address(self.address))
        } else {
            Err(SearchError::NoDevicesPresent)
        }
    }
}

impl Default for Search {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "embedded-onewire-traits")]
impl embedded_onewire::OneWire for OneWire<'_> {
    type Status = Status;

    type BusError = Error;

    fn reset(&mut self) -> OneWireResult<Self::Status, Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::reset(self))
    }

    fn write_byte(&mut self, byte: u8) -> OneWireResult<(), Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::write_byte(
            self, byte,
        ))
    }

    fn read_byte(&mut self) -> OneWireResult<u8, Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::read_byte(self))
    }

    fn write_bit(&mut self, bit: bool) -> OneWireResult<(), Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::write_bit(
            self, bit,
        ))
    }

    fn read_bit(&mut self) -> OneWireResult<bool, Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::read_bit(self))
    }

    fn get_overdrive_mode(&mut self) -> bool {
        self.overdrive_mode
    }

    fn set_overdrive_mode(&mut self, enable: bool) -> OneWireResult<(), Self::BusError> {
        block_on(<Self as embedded_onewire::OneWireAsync>::set_overdrive_mode(self, enable))
    }
}

#[cfg(feature = "embedded-onewire-traits")]
impl embedded_onewire::OneWireAsync for OneWire<'_> {
    type Status = Status;

    type BusError = Error;

    async fn reset(&mut self) -> OneWireResult<Self::Status, Self::BusError> {
        let presence = OneWire::reset(self).await?;
        let logic_level = Some(self.input.level() == Level::High);
        let shortcircuit = !presence && logic_level == Some(false);

        Ok(Status {
            presence,
            shortcircuit,
            logic_level,
        })
    }

    async fn write_byte(&mut self, byte: u8) -> OneWireResult<(), Self::BusError> {
        OneWire::send_byte(self, byte).await?;
        Ok(())
    }

    async fn read_byte(&mut self) -> OneWireResult<u8, Self::BusError> {
        Ok(OneWire::exchange_byte(self, 0xFF).await?)
    }

    async fn write_bit(&mut self, bit: bool) -> OneWireResult<(), Self::BusError> {
        let _ = OneWire::exchange_bits(self, [bit]).await?;
        Ok(())
    }

    async fn read_bit(&mut self) -> OneWireResult<bool, Self::BusError> {
        let bits = OneWire::exchange_bits(self, [true]).await?;
        Ok(bits[0])
    }

    fn get_overdrive_mode(&mut self) -> bool {
        self.overdrive_mode
    }

    async fn set_overdrive_mode(&mut self, enable: bool) -> OneWireResult<(), Self::BusError> {
        self.overdrive_mode = enable;
        Ok(())
    }
}
