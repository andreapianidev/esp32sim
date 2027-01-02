//! Sitronix ST7701S 480×480 panel on an RGB bus: its settings come by a 9-bit serial line, its picture by LCD_CAM.
//!
//! * Serial interface (ST7701S datasheet V1.2, 3-line 9-bit): CS low opens a transfer, SDA is taken on SCLK rising edges,
//!   the first bit of nine is D/CX (0 command, 1 parameter), then D7..D0.
//! * FFh with 77 01 00 00 1x opens a bank of Command2, where the numbers of the DCS commands mean other things; 77 01 00 00 00
//!   closes it. Only outside it 01h, 10h, 11h, 28h and 29h are the DCS ones.
//! * The controller has no frame memory on this path: the glass shows the last frame LCD_CAM sent, and nothing while it is
//!   held in reset, asleep or off.
//!
//! Not modelled: the voltages and the gamma of Command2, MADCTL, and which data line goes to which colour. The picture is the
//! RGB565 the chip sends.

pub const ST7701_SIDE: usize = 480;

pub struct St7701 {
    sclk_pin: u8, sda_pin: u8, cs_pin: u8,
    /// The GPIO on RESX, when it is one: on other boards RESX hangs on an I2C expander.
    reset_pin: Option<u8>,
    sclk: bool, sda: bool, cs: bool, held: bool,
    shift: u16, nbits: u8,
    command: u8, params: Vec<u8>,
    command2: bool, awake: bool, on: bool,
    frame: Vec<u16>,
    /// RGB frames received, and how many times what the glass shows changed.
    pub frames: u64, pub version: u64,
}

impl St7701 {
    pub fn new(sclk_pin: u8, sda_pin: u8, cs_pin: u8, reset_pin: Option<u8>) -> Self {
        St7701 {
            sclk_pin, sda_pin, cs_pin, reset_pin, sclk: false, sda: false, cs: true, held: false, shift: 0, nbits: 0, command: 0, params: Vec::new(),
            command2: false, awake: false, on: false, frame: vec![0; ST7701_SIDE * ST7701_SIDE], frames: 0, version: 0,
        }
    }

    pub fn lit(&self) -> bool { self.awake && self.on && !self.held }

    /// RESX. Low puts every register back to power-on: asleep and off.
    pub fn reset_line(&mut self, level: bool) {
        let was = self.lit();
        self.held = !level;
        if self.held { self.command2 = false; self.awake = false; self.on = false; self.nbits = 0; self.params.clear(); }
        if was != self.lit() { self.version += 1; }
    }

    pub fn pin(&mut self, pin: u8, level: bool) {
        if Some(pin) == self.reset_pin { self.reset_line(level); }
        else if pin == self.sda_pin { self.sda = level; }
        else if pin == self.cs_pin { self.cs = level; self.nbits = 0; }
        else if pin == self.sclk_pin {
            let rising = level && !self.sclk;
            self.sclk = level;
            if !rising || self.cs || self.held { return; }
            self.shift = self.shift << 1 | u16::from(self.sda);
            self.nbits += 1;
            if self.nbits == 9 { self.nbits = 0; self.word(self.shift & 0x1ff); }
        }
    }

    fn word(&mut self, word: u16) {
        let byte = word as u8;
        if word & 0x100 != 0 {
            if self.params.len() < 5 { self.params.push(byte); }
            if self.command == 0xff && self.params.len() == 5 && self.params[..4] == [0x77, 1, 0, 0] { self.command2 = self.params[4] & 0x10 != 0; }
            return;
        }
        self.command = byte; self.params.clear();
        if self.command2 { return; }
        let was = self.lit();
        match byte {
            0x01 => { self.awake = false; self.on = false; }
            0x10 => self.awake = false,
            0x11 => self.awake = true,
            0x28 => self.on = false,
            0x29 => self.on = true,
            _ => {}
        }
        if was != self.lit() { self.version += 1; }
    }

    /// One frame of the RGB bus. The version moves only when a pixel does: the bus sends the same picture over and over.
    pub fn rgb_frame(&mut self, w: u32, h: u32, rgb565: &[u8]) {
        self.frames += 1;
        let (w, h) = (w as usize, h as usize);
        if w == 0 { return; }
        let mut changed = false;
        for (row, line) in rgb565.chunks_exact(w * 2).take(h.min(ST7701_SIDE)).enumerate() {
            let glass = &mut self.frame[row * ST7701_SIDE..(row + 1) * ST7701_SIDE];
            for (px, bytes) in glass.iter_mut().zip(line.as_chunks::<2>().0) {
                let new = u16::from_le_bytes(*bytes);
                changed |= *px != new;
                *px = new;
            }
        }
        if changed && self.lit() { self.version += 1; }
    }

    pub fn visible(&self) -> Vec<u16> { if self.lit() { self.frame.clone() } else { vec![0; self.frame.len()] } }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(p: &mut St7701, word: u16) {
        p.pin(16, false);
        for i in (0..9).rev() { p.pin(2, false); p.pin(1, word >> i & 1 != 0); p.pin(2, true); }
        p.pin(16, true);
    }
    fn cmd(p: &mut St7701, c: u8, params: &[u8]) { send(p, u16::from(c)); for &b in params { send(p, 0x100 | u16::from(b)); } }

    #[test]
    fn shows_frames_only_awake_on_and_out_of_reset() {
        let mut p = St7701::new(2, 1, 16, Some(5));
        let red = [0x00, 0xf8].repeat(480 * 480);
        p.rgb_frame(480, 480, &red);
        assert!(p.visible().iter().all(|&px| px == 0));
        cmd(&mut p, 0x11, &[]);
        assert!(!p.lit());
        cmd(&mut p, 0x29, &[]);
        assert!(p.lit() && p.visible().iter().all(|&px| px == 0xf800));
        p.pin(5, false); p.pin(5, true);
        assert!(!p.lit(), "a reset puts it back to sleep");
    }

    #[test]
    fn command2_hides_the_dcs_commands() {
        let mut p = St7701::new(2, 1, 16, None);
        cmd(&mut p, 0xff, &[0x77, 1, 0, 0, 0x11]);
        cmd(&mut p, 0x11, &[]); cmd(&mut p, 0x29, &[]);
        assert!(!p.lit());
        cmd(&mut p, 0xff, &[0x77, 1, 0, 0, 0x00]);
        cmd(&mut p, 0x11, &[]); cmd(&mut p, 0x29, &[]);
        assert!(p.lit());
    }

    #[test]
    fn the_same_frame_again_is_no_change() {
        let mut p = St7701::new(2, 1, 16, None);
        cmd(&mut p, 0x11, &[]); cmd(&mut p, 0x29, &[]);
        let mut picture = vec![0u8; 480 * 480 * 2];
        picture[2] = 1;
        p.rgb_frame(480, 480, &picture);
        let seen = p.version;
        p.rgb_frame(480, 480, &picture);
        assert_eq!((p.version, p.frames), (seen, 2));
        picture[480 * 480 * 2 - 1] = 1;
        p.rgb_frame(480, 480, &picture);
        assert_eq!(p.version, seen + 1);
    }
}
