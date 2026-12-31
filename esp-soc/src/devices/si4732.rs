//! Si4732-A10 (and Si4735-D60) AM/SSB/FM receiver in I2C mode: its commands, properties and the stations it hears.
//! Commands, replies and defaults: Skyworks AN332 (207003A, October 29, 2024). No audio comes out, and no RDS.
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use esp_periph::i2c::I2cDevice;

/// SENB high, as on the LILYGO T-Embed SI4732; 0x11 with SENB low.
pub const SI4732_ADDRESS: u8 = 0x63;
const CTS: u8 = 0x80;
const ERR: u8 = 0x40;
const STC: u8 = 0x01;
const PATCH_BIT: u8 = 0x20;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Function { Off, Fm, Am }

/// A carrier and how strong it is at the aerial, in dBµV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Station { pub khz: u32, pub rssi: u8, pub fm: bool }

/// Made-up stations on frequencies any band plan has.
const STATIONS: [Station; 6] = [
    Station { khz: 1_000, rssi: 49, fm: false }, Station { khz: 7_074, rssi: 22, fm: false },
    Station { khz: 9_600, rssi: 52, fm: false }, Station { khz: 15_400, rssi: 45, fm: false },
    Station { khz: 94_700, rssi: 40, fm: true }, Station { khz: 100_000, rssi: 57, fm: true },
];

pub struct Si4732 {
    function: Function, patched: bool, properties: BTreeMap<u16, u16>, stations: Vec<Station>,
    /// Tuned frequency in the chip's units, 10 kHz on FM and 1 kHz on AM; bits 7:6 of the tune command pick the sideband.
    frequency: u16, sideband: u8, stc: bool, failed: bool,
    command: Vec<u8>, reply: Vec<u8>, at: usize,
}

impl Default for Si4732 { fn default() -> Self { Self::new() } }
impl Si4732 {
    pub fn new() -> Self {
        Self { function: Function::Off, patched: false, properties: BTreeMap::new(), stations: STATIONS.to_vec(), frequency: 0,
            sideband: 0, stc: false, failed: false, command: Vec::new(), reply: vec![CTS], at: 0 }
    }
    pub fn set_stations(&mut self, stations: &[Station]) { self.stations = stations.to_vec(); }

    fn property(&self, p: u16) -> u16 {
        self.properties.get(&p).copied().unwrap_or(match p {
            0x1100 => 2, 0x1400 => 8750, 0x1401 => 10790, 0x1402 => 10, 0x1403 => 3, 0x1404 => 20,
            0x3400 => 520, 0x3401 => 1710, 0x3402 => 10, 0x3403 => 5, 0x3404 => 25,
            0x4000 => 63, _ => 0,
        })
    }
    fn khz(&self, f: u16) -> u32 { u32::from(f) * if self.function == Function::Fm { 10 } else { 1 } }
    /// RSSI in dBµV and SNR in dB within `reach` kHz of a station; 0 and 0 in the noise. The SNR is the RSSI over a floor of 10.
    fn signal(&self, f: u16, reach: u32) -> (u8, u8) {
        let (khz, fm) = (self.khz(f), self.function == Function::Fm);
        let rssi = self.stations.iter().filter(|s| s.fm == fm && s.khz.abs_diff(khz) <= reach).map(|s| s.rssi).max().unwrap_or(0);
        (rssi, rssi.saturating_sub(10))
    }
    fn here(&self) -> (u8, u8) { self.signal(self.frequency, if self.function == Function::Fm { 50 } else { 3 }) }
    fn thresholds(&self) -> (u16, u16) {
        let base = if self.function == Function::Fm { 0x1400 } else { 0x3400 };
        (self.property(base + 4), self.property(base + 3))
    }
    fn valid(&self, (rssi, snr): (u8, u8)) -> bool {
        let (r, s) = self.thresholds();
        rssi > 0 && u16::from(rssi) >= r && u16::from(snr) >= s
    }

    /// Seeks end at once: the time a real tuner takes is not modelled.
    fn seek(&mut self, up: bool, wrap: bool) {
        let base = if self.function == Function::Fm { 0x1400 } else { 0x3400 };
        let (low, high, step) = (i32::from(self.property(base)), i32::from(self.property(base + 1)), i32::from(self.property(base + 2)).max(1));
        self.failed = true;
        self.stc = true;
        if low > high { return; }
        let from = i32::from(self.frequency);
        let mut f = from;
        for _ in 0..=(high - low) / step + 1 {
            f += if up { step } else { -step };
            if !(low..=high).contains(&f) {
                if !wrap { self.frequency = if up { high } else { low } as u16; return; }
                f = if up { low } else { high };
            }
            // The carrier nearest to this channel, and not its skirts on the one before.
            let near = self.khz(step as u16) / 2;
            if self.valid(self.signal(f as u16, near)) { self.frequency = f as u16; self.failed = false; return; }
        }
        self.frequency = from as u16;
    }

    fn status(&self) -> u8 { CTS | if self.stc { STC } else { 0 } }
    fn answer(&mut self, body: &[u8]) { self.reply = vec![self.status()]; self.reply.extend_from_slice(body); }

    fn run(&mut self) {
        let c = std::mem::take(&mut self.command);
        let Some(&code) = c.first() else { return };
        let arg = |n: usize| c.get(n).copied().unwrap_or(0);
        let word = |n: usize| u16::from(arg(n)) << 8 | u16::from(arg(n + 1));
        // What tunes and measures belongs to the function the chip was started with (AN332 §5.1, §5.2)
        let allowed = match code {
            0x01 => true,
            0x20..=0x28 => self.function == Function::Fm,
            0x40..=0x48 => self.function == Function::Am,
            _ => self.function != Function::Off,
        };
        self.at = 0;
        if !allowed { self.reply = vec![self.status() | ERR]; return; }
        match code {
            0x01 => {
                let function = match arg(1) & 15 {
                    0 => Function::Fm,
                    1 => Function::Am,
                    15 => { self.answer(&[32, b'6', b'0', 0, 0, b'D', 0]); return; } // library ID, the chip stays off
                    _ => { self.reply = vec![self.status() | ERR]; return; }
                };
                let stations = std::mem::take(&mut self.stations);
                *self = Self { function, patched: arg(1) & PATCH_BIT != 0, stations, ..Self::new() };
            }
            0x10 => self.answer(&[32, b'6', b'0', 0, 0, b'6', b'0', b'D']),
            0x11 => { self.function = Function::Off; self.patched = false; self.stc = false; self.answer(&[]); }
            0x12 => { self.properties.insert(word(2), word(4)); self.answer(&[]); }
            0x13 => { let v = self.property(word(2)); self.answer(&[0, (v >> 8) as u8, v as u8]); }
            // the patch goes in eight bytes at a time and is not looked at
            0x14 | 0x15 | 0x16 | 0x80 | 0x81 | 0x28 | 0x48 => self.answer(&[]),
            0x20 | 0x40 => {
                self.sideband = if code == 0x40 && self.patched { arg(1) >> 6 } else { 0 };
                self.frequency = word(2); self.failed = false; self.stc = true; self.reply = vec![CTS];
            }
            0x21 | 0x41 => { self.seek(arg(1) & 8 != 0, arg(1) & 4 != 0); self.reply = vec![CTS]; }
            0x22 | 0x42 => {
                let (signal, f) = (self.here(), self.frequency);
                let flags = u8::from(self.failed) << 7 | u8::from(self.valid(signal));
                self.answer(&[flags, (f >> 8) as u8, f as u8, signal.0, signal.1, 0, 1]);
                if arg(1) & 1 != 0 { self.stc = false; }
            }
            0x23 | 0x43 => {
                let signal = self.here();
                let pilot = if self.function == Function::Fm && signal.1 >= 30 { 0x80 | 100 } else { 0 };
                self.answer(&[0, u8::from(self.valid(signal)), pilot, signal.0, signal.1, 0, 0]);
            }
            0x24 => self.answer(&[0; 12]),
            0x27 | 0x47 => self.answer(&[0, 0]),
            _ => self.reply = vec![self.status() | ERR],
        }
    }

    /// "AM 9600 kHz, 52 dBuV, volume 35", for the board's report.
    pub fn summary(&self) -> String {
        let mode = match (self.function, self.sideband) {
            (Function::Off, _) => return "off".into(),
            (Function::Fm, _) => "FM", (_, 1) => "LSB", (_, 2) => "USB", _ => "AM",
        };
        let muted = if self.property(0x4001) & 3 == 3 { ", muted" } else { "" };
        format!("{mode} {} kHz, {} dBuV, volume {}{muted}", self.khz(self.frequency), self.here().0, self.property(0x4000))
    }
}

impl I2cDevice for Si4732 {
    fn start(&mut self, read: bool) -> bool { self.run(); if read { self.at = 0; } true }
    fn write(&mut self, b: u8) -> bool { if self.command.len() < 8 { self.command.push(b); } true }
    fn read(&mut self) -> u8 { let b = self.reply.get(self.at).copied().unwrap_or(0); self.at += 1; b }
    fn stop(&mut self) { self.run(); }
}

/// The receiver on the bus and in the report: its supply does not go with a reset of the ESP32.
#[derive(Clone, Default)]
pub struct Si4732Shared(pub Arc<Mutex<Si4732>>);
impl I2cDevice for Si4732Shared {
    fn start(&mut self, read: bool) -> bool { self.0.lock().unwrap().start(read) }
    fn write(&mut self, b: u8) -> bool { self.0.lock().unwrap().write(b) }
    fn read(&mut self) -> u8 { self.0.lock().unwrap().read() }
    fn stop(&mut self) { self.0.lock().unwrap().stop() }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn order(d: &mut Si4732, bytes: &[u8], n: usize) -> Vec<u8> {
        d.start(false); for &b in bytes { assert!(d.write(b)); } d.stop();
        d.start(true); let r = (0..n).map(|_| d.read()).collect(); d.stop(); r
    }

    #[test]
    fn starts_says_who_it_is_and_refuses_what_it_is_not_started_for() {
        let mut d = Si4732::new();
        assert_eq!(order(&mut d, &[0x10], 1), [CTS | ERR], "off");
        assert_eq!(order(&mut d, &[0x01, 0x1f, 0x05], 2), [CTS, 32]);
        assert_eq!(d.summary(), "off", "asking for the library starts nothing");
        assert_eq!(order(&mut d, &[0x01, 0x10, 0x05], 1), [CTS]);
        assert_eq!(order(&mut d, &[0x10], 4), [CTS, 32, b'6', b'0']);
        assert_eq!(order(&mut d, &[0x40, 0, 0x25, 0x80, 0, 0], 1), [CTS | ERR], "an AM order to an FM receiver");
        assert_eq!(order(&mut d, &[0x11], 1), [CTS]);
        assert_eq!(d.summary(), "off");
    }

    #[test]
    fn tunes_measures_and_clears_the_flag_when_told() {
        let mut d = Si4732::new();
        order(&mut d, &[0x01, 0x11, 0x05], 1);
        order(&mut d, &[0x40, 0, 0x25, 0x80, 0, 0], 1); // 9600 kHz
        assert_eq!(order(&mut d, &[0x14], 1), [CTS | STC]);
        assert_eq!(order(&mut d, &[0x42, 1], 6), [CTS | STC, 1, 0x25, 0x80, 52, 42]);
        assert_eq!(order(&mut d, &[0x14], 1), [CTS]);
        assert_eq!(order(&mut d, &[0x43, 0], 6)[4..], [52, 42]);
        order(&mut d, &[0x40, 0, 0x25, 0xe4, 0, 0], 1); // 9700, nobody there
        assert_eq!(order(&mut d, &[0x43, 0], 6)[4..], [0, 0]);
    }

    #[test]
    fn seeks_find_the_next_station_or_say_they_did_not() {
        let mut d = Si4732::new();
        order(&mut d, &[0x01, 0x10, 0x05], 1);
        order(&mut d, &[0x20, 0, 0x22, 0x2e, 0], 1); // 87.5 MHz
        order(&mut d, &[0x21, 0x0c], 1);
        assert!(d.summary().starts_with("FM 94700 kHz, 40 dBuV"), "{}", d.summary());
        order(&mut d, &[0x21, 0x0c], 1);
        assert!(d.summary().starts_with("FM 100000 kHz"));
        order(&mut d, &[0x21, 0x08], 1);
        assert_eq!(order(&mut d, &[0x22, 1], 4), [CTS | STC, 0x80, 0x2a, 0x26], "no wrap: the top of the band, and BLTF");
        d.set_stations(&[]);
        order(&mut d, &[0x21, 0x0c], 1);
        assert_eq!(order(&mut d, &[0x22, 1], 4), [CTS | STC, 0x80, 0x2a, 0x26], "nobody: back where it was");
    }

    #[test]
    fn properties_keep_their_defaults_until_set() {
        let mut d = Si4732::new();
        order(&mut d, &[0x01, 0x31, 0x05], 1); // AM with a patch: sidebands
        assert_eq!(order(&mut d, &[0x13, 0, 0x40, 0], 4), [CTS, 0, 0, 63]);
        order(&mut d, &[0x12, 0, 0x40, 0, 0, 35], 1); order(&mut d, &[0x12, 0, 0x40, 1, 0, 3], 1);
        order(&mut d, &[0x15, 0, 0, 0, 0, 0, 0, 0], 1);
        order(&mut d, &[0x40, 0x80, 0x1b, 0xa2, 0, 0], 1);
        assert_eq!(d.summary(), "USB 7074 kHz, 22 dBuV, volume 35, muted");
        order(&mut d, &[0x01, 0x11, 0x05], 1);
        assert_eq!(order(&mut d, &[0x13, 0, 0x40, 0], 4)[3], 63, "starting again forgets");
        for c in 0..=255 { order(&mut d, &[c; 8], 16); order(&mut d, &[c], 16); }
    }
}
