//! A board whose parts are JavaScript: the page's own models of the LEDs, buttons, screens and
//! sensors wired to the pins, in place of the ones built into this tree. `esp32sim_new` makes it for
//! the board names `esp32,host`, `esp32s3,host` and `esp32c3,host`.
//!
//! What the chip does calls out through the `host_board_*` imports, at once and in order, with the
//! bus cycle. The page may not call back into the emulator from inside one; it answers through the
//! `Mailbox`, whose address `esp32sim_board_mailbox` gives: levels to put on pins, and the cycle at
//! which it wants to be called next. `esp32sim_board_poke` delivers the mailbox between runs.
use super::Emu;
use esp_periph::i2c::I2cDevice;
use esp_periph::i2s::{PcmPins, PcmSource};
use esp_soc::board::{BoardEdge, BoardModel, I2sPins, SpiPins, VirtualCycle};
use esp_soc::uart::{UartInput, UartRoute};
use std::cell::UnsafeCell;
use std::rc::Rc;

pub const MAILBOX_EDGES: usize = 1024;
pub const MAILBOX_BYTES: usize = 256;
const LOW: u32 = 0;
const HIGH: u32 = 1;

/// Written by the page, read here. `edges[n]` is `pin | what << 8`: 0 low, 1 high, 2 let go.
#[repr(C)]
pub struct Mailbox {
    /// The bus cycle at which to call `host_board_due`, or infinity.
    deadline: f64,
    count: u32,
    _pad: u32,
    edges: [u32; MAILBOX_EDGES],
    /// Bytes that have come in on a pin a UART listens on: `pin | byte << 8`, then the baud they came at.
    byte_count: u32,
    _pad2: u32,
    bytes: [[u32; 2]; MAILBOX_BYTES],
}

#[link(wasm_import_module = "env")]
extern "C" {
    /// The levels the chip puts on its pins, and GPIO_ENABLE: one call for each change.
    fn host_board_gpio(cycle: f64, high_lo: u32, high_hi: u32, enabled_lo: u32, enabled_hi: u32);
    /// A finished RMT transmission on this pin, a byte (0 or 1) for each bit.
    fn host_board_rmt(cycle: f64, pin: u32, bits: *const u8, len: usize);
    /// Audio an I2S transmitter has sent, with the pins its signals are routed to: left and right in turn, 16 bits each.
    fn host_board_i2s(cycle: f64, bclk_lo: u32, bclk_hi: u32, ws_lo: u32, ws_hi: u32, data_lo: u32, data_hi: u32, rate: u32, samples: *const i16, frames: usize);
    /// An SPI transaction, with the pins its signals are routed to. `rx` is what an open MISO reads.
    fn host_board_spi(sclk_lo: u32, sclk_hi: u32, mosi_lo: u32, mosi_hi: u32, miso: i32, tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize);
    /// The address phase of an I2C transfer; pins are -1 when the controller's are not known. Returns 1 to acknowledge.
    fn host_board_i2c_start(bus: u32, sda: i32, scl: i32, address: u32, read: u32) -> u32;
    fn host_board_i2c_write(bus: u32, byte: u32) -> u32;
    fn host_board_i2c_read(bus: u32) -> u32;
    fn host_board_i2c_stop(bus: u32);
    /// A byte that a UART starts to send, with the pins it sends on, the one it listens on (or -1), and its baud (0
    /// when none is set). The transmit side has no FIFO here, so bytes can come faster than the line would take them.
    /// `esp32sim_board_uarts` calls it with a `byte` of -1, for the routes alone.
    fn host_board_uart(cycle: f64, port: u32, tx_lo: u32, tx_hi: u32, rx: i32, baud: u32, byte: i32);
    /// The mailbox's deadline has come.
    fn host_board_due(cycle: f64);
    /// The chip has restarted, and drives nothing.
    fn host_board_reset(cycle: f64);
}

#[derive(Clone)]
struct Mail(Rc<UnsafeCell<Mailbox>>);

impl Mail {
    fn new() -> Self {
        Self(Rc::new(UnsafeCell::new(Mailbox {
            deadline: f64::INFINITY, count: 0, _pad: 0, edges: [0; MAILBOX_EDGES], byte_count: 0, _pad2: 0, bytes: [[0; 2]; MAILBOX_BYTES],
        })))
    }
    // SAFETY (all): the page writes the mailbox only while no Rust code runs, or from inside an
    // import, which these never span; volatile, as the compiler can't see those writes.
    fn deadline(&self) -> f64 { unsafe { std::ptr::addr_of!((*self.0.get()).deadline).read_volatile() } }
    fn clear_deadline(&self) { unsafe { std::ptr::addr_of_mut!((*self.0.get()).deadline).write_volatile(f64::INFINITY) } }
    /// Whether something in it is still to be taken.
    fn waiting(&self) -> bool {
        unsafe {
            let m = self.0.get();
            std::ptr::addr_of!((*m).count).read_volatile() != 0 || std::ptr::addr_of!((*m).byte_count).read_volatile() != 0
        }
    }
    fn take_bytes(&self) -> Vec<UartInput> {
        unsafe {
            let count = std::ptr::addr_of_mut!((*self.0.get()).byte_count);
            let n = (count.read_volatile() as usize).min(MAILBOX_BYTES);
            if n == 0 { return Vec::new(); }
            count.write_volatile(0);
            let bytes = std::ptr::addr_of!((*self.0.get()).bytes) as *const [u32; 2];
            (0..n).map(|i| bytes.add(i).read_volatile()).map(|[b, baud]| UartInput::new(b as u8, baud, vec![(b >> 8) as u8])).collect()
        }
    }
    fn take(&self) -> Vec<(u8, u32)> {
        unsafe {
            let count = std::ptr::addr_of_mut!((*self.0.get()).count);
            let n = (count.read_volatile() as usize).min(MAILBOX_EDGES);
            if n == 0 { return Vec::new(); }
            count.write_volatile(0);
            let edges = std::ptr::addr_of!((*self.0.get()).edges) as *const u32;
            (0..n).map(|i| edges.add(i).read_volatile()).map(|e| (e as u8, e >> 8)).collect()
        }
    }
}

pub struct HostBoard {
    mail: Mail,
    cycle: VirtualCycle,
    high: u64,
    enabled: u64,
    /// What the page holds pins at, to put back after a chip reset.
    held: [Option<bool>; 64],
    released: Vec<u8>,
}

impl HostBoard {
    pub fn new() -> Self {
        Self { mail: Mail::new(), cycle: 0, high: 0, enabled: 0, held: [None; 64], released: Vec::new() }
    }
    fn tell(&self) {
        // SAFETY: a call out with plain numbers.
        unsafe { host_board_gpio(self.cycle as f64, self.high as u32, (self.high >> 32) as u32, self.enabled as u32, (self.enabled >> 32) as u32); }
    }
}

impl BoardModel for HostBoard {
    fn name(&self) -> &'static str { "host" }
    fn gpio_output_at(&mut self, cycle: VirtualCycle, changes: &[(u8, bool)], enabled: u64, _output: u64) {
        self.cycle = cycle;
        let mut told = self.enabled == enabled;
        self.enabled = enabled;
        for &(pin, level) in changes {
            let bit = 1u64 << (pin & 63);
            if (self.high & bit != 0) == level { continue; }
            self.high ^= bit;
            self.tell();
            told = true;
        }
        if !told { self.tell(); }
    }
    fn rmt_frame(&mut self, pin: u8, bits: &[bool]) {
        // SAFETY: a `bool` is one byte, 0 or 1.
        unsafe { host_board_rmt(self.cycle as f64, u32::from(pin), bits.as_ptr() as *const u8, bits.len()); }
    }
    fn i2s_frames(&mut self, pins: I2sPins, rate: u32, frames: &[[i16; 2]]) {
        // SAFETY: the samples live through the call, and the page doesn't keep them.
        unsafe {
            host_board_i2s(self.cycle as f64, pins.bclk as u32, (pins.bclk >> 32) as u32, pins.ws as u32, (pins.ws >> 32) as u32,
                pins.data as u32, (pins.data >> 32) as u32, rate, frames.as_ptr() as *const i16, frames.len());
        }
    }
    fn uses_spi_pins(&self) -> bool { true }
    fn spi_transfer_pins(&mut self, _host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let mut rx = vec![0xff; rx_len];
        // SAFETY: both buffers live through the call, and the page keeps neither.
        unsafe {
            host_board_spi(pins.sclk as u32, (pins.sclk >> 32) as u32, pins.mosi as u32, (pins.mosi >> 32) as u32,
                pins.miso.map_or(-1, i32::from), tx.as_ptr(), tx.len(), rx.as_mut_ptr(), rx_len);
        }
        rx
    }
    fn uses_uart_pins(&self) -> bool { true }
    fn uart_tx(&mut self, cycle: VirtualCycle, route: UartRoute, byte: u8) {
        self.cycle = self.cycle.max(cycle);
        tell_uart(cycle, route, i32::from(byte));
    }
    fn uart_rx(&mut self, _cycle: VirtualCycle) -> Vec<UartInput> { self.mail.take_bytes() }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        (0..2).map(|bus| (bus, 0, Box::new(HostI2c { bus: u32::from(bus), pins: None }) as Box<dyn I2cDevice>)).collect()
    }
    fn input_levels(&self) -> Vec<(u8, bool)> {
        self.held.iter().enumerate().filter_map(|(pin, level)| level.map(|level| (pin as u8, level))).collect()
    }
    fn next_deadline(&self) -> Option<VirtualCycle> {
        // What a UART's byte did to the pins (`uart_tx`) waits in the mailbox: no event of the page's own is due for it.
        if self.mail.waiting() { return Some(self.cycle + 1); }
        let at = self.mail.deadline();
        at.is_finite().then(|| (at.max(0.0) as u64).max(self.cycle + 1))
    }
    fn advance_to(&mut self, cycle: VirtualCycle) {
        self.cycle = self.cycle.max(cycle);
        if self.mail.deadline() <= cycle as f64 {
            self.mail.clear_deadline();
            // SAFETY: a call out with a plain number. It may set the next deadline.
            unsafe { host_board_due(cycle as f64); }
        }
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> {
        let mail = self.mail.take();
        let mut edges = Vec::new();
        for (i, &(pin, what)) in mail.iter().enumerate() {
            if pin >= 64 { continue; }
            if what == LOW || what == HIGH {
                self.held[usize::from(pin)] = Some(what == HIGH);
                edges.push(BoardEdge { cycle: self.cycle, pin, level: what == HIGH });
            } else if !mail[i + 1..].iter().any(|&(later, _)| later == pin) {
                self.held[usize::from(pin)] = None;
                self.released.push(pin);
            }
        }
        edges
    }
    fn released_inputs(&mut self) -> Vec<u8> { std::mem::take(&mut self.released) }
    fn guest_reset(&mut self, cycle: VirtualCycle, _cause: u32) {
        self.cycle = cycle;
        (self.high, self.enabled) = (0, 0);
        self.tell();
        // SAFETY: a call out with a plain number.
        unsafe { host_board_reset(cycle as f64); }
    }
}

fn tell_uart(cycle: VirtualCycle, route: UartRoute, byte: i32) {
    // SAFETY: a call out with plain numbers.
    unsafe { host_board_uart(cycle as f64, route.port as u32, route.tx_pins as u32, (route.tx_pins >> 32) as u32, route.rx_pin.map_or(-1, i32::from), route.baud.unwrap_or(0), byte); }
}

/// Every address on a bus: the page decides which of its parts answers.
struct HostI2c { bus: u32, pins: Option<(u8, u8)> }

impl I2cDevice for HostI2c {
    fn wants_route(&self) -> bool { true }
    fn route(&mut self, pins: Option<(u8, u8)>) { self.pins = pins; }
    fn start_address(&mut self, _configured: u8, address: u8, read: bool) -> bool {
        let (sda, scl) = self.pins.map_or((-1, -1), |(sda, scl)| (i32::from(sda), i32::from(scl)));
        // SAFETY (here and below): calls out with plain numbers.
        unsafe { host_board_i2c_start(self.bus, sda, scl, u32::from(address), u32::from(read)) != 0 }
    }
    fn write(&mut self, b: u8) -> bool { unsafe { host_board_i2c_write(self.bus, u32::from(b)) != 0 } }
    fn read(&mut self) -> u8 { unsafe { host_board_i2c_read(self.bus) as u8 } }
    fn stop(&mut self) { unsafe { host_board_i2c_stop(self.bus) } }
}

pub(super) struct HostMail(Mail);
impl HostMail {
    pub(super) fn of(board: &HostBoard) -> Self { Self(board.mail.clone()) }
}

/// The mailbox of a host board, or null.
///
/// # Safety
/// `e` must point to a live emulator, and no mutable access may overlap this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_mailbox(e: *mut Emu) -> *mut Mailbox {
    // SAFETY: the caller provides shared access to a live emulator.
    unsafe { &*e }.host_mail.as_ref().map_or(std::ptr::null_mut(), |m| m.0.0.get())
}

/// Put the mailbox's levels on the pins now. For input from the page, between runs.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_poke(e: *mut Emu) {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let bus = unsafe { &mut *e }.m.bus();
    let edges = bus.board().take_edges();
    let released = bus.board().released_inputs();
    for edge in edges { bus.gpio_set_input(edge.pin, edge.level); }
    for pin in released { bus.gpio_release_input(pin); }
    *bus.irq_dirty() = true;
}

/// Call `host_board_uart` for each of the chip's UARTs, with a byte of -1. For between runs.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_uarts(e: *mut Emu) {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let bus = unsafe { &mut *e }.m.bus();
    for route in (0..).map_while(|port| bus.uart_route(port)) { tell_uart(bus.cycles(), route, -1); }
}

/// Hold an analog pin at this many volts.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_analog(e: *mut Emu, pin: u32, volts: f64) {
    // SAFETY: the caller provides exclusive access to a live emulator.
    unsafe { &mut *e }.m.bus().analog_set(pin as u8, esp_periph::AnalogSource::Const(volts as f32));
}

/// The duty (0 to 65535) of the PWM on this pin, or -1 without one.
///
/// # Safety
/// `e` must point to a live emulator, and no mutable access may overlap this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_pwm_duty(e: *mut Emu, pin: u32) -> i32 {
    // SAFETY: the caller provides access to a live emulator.
    unsafe { &mut *e }.m.bus().pwm_output(pin as u8).map_or(-1, |(_, duty)| duty as i32)
}
/// The frequency of the PWM on this pin, or 0 without one.
///
/// # Safety
/// `e` must point to a live emulator, and no mutable access may overlap this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_pwm_hz(e: *mut Emu, pin: u32) -> f64 {
    // SAFETY: the caller provides access to a live emulator.
    unsafe { &mut *e }.m.bus().pwm_output(pin as u8).map_or(0.0, |(hz, _)| hz)
}

/// Sound for the I2S microphone wired to these pins: mono 16-bit samples at `rate` a second, which
/// follow those sent before. Several microphones may be wired up. Returns 1 if the pins can't be.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access, and `samples` must be
/// readable for `len` samples.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_board_microphone(e: *mut Emu, bclk: u32, ws: u32, data: u32, rate: u32, samples: *const i16, len: usize) -> u32 {
    let (Ok(bclk), Ok(ws), Ok(data)) = (u8::try_from(bclk), u8::try_from(ws), u8::try_from(data)) else { return 1 };
    let pins = PcmPins::I2s { bclk, ws, data };
    // SAFETY: the caller provides the samples and exclusive access to a live emulator.
    let (bus, samples) = unsafe { ((&mut *e).m.bus(), if len == 0 { &[] } else { std::slice::from_raw_parts(samples, len) }) };
    let Some(bank) = bus.attach_pcm_sources() else { return 1 };
    let slot = bank.inputs.iter().position(|s| s.as_ref().is_some_and(|s| s.pins() == Some(pins)));
    let slot = match slot {
        Some(slot) => slot,
        None => {
            let Ok(source) = PcmSource::new(rate, pins) else { return 1 };
            bank.inputs.push(Some(source));
            bank.inputs.len() - 1
        }
    };
    let frames: Vec<_> = samples.iter().map(|&s| [s; 2]).collect();
    bank.inputs[slot].as_mut().map_or(1, |source| { source.push(&frames); 0 })
}
