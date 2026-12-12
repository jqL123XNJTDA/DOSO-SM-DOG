use doso_core::RemotePadState;

pub const SUBS_SYNC: u8 = 0x0F;
pub const SUBS_FRAME_SIZE: usize = 35;
pub const STANDARD_SBUS_FRAME_SIZE: usize = 25;

pub const SBUS_HIGH: u16 = 1722;
pub const SBUS_CENTER: u16 = 1002;
pub const SBUS_LOW: u16 = 282;

pub fn decode_yunzhuo_channels(channels: &[u16; 16], flags: u8, now_us: u64) -> RemotePadState {
    let healthy = (flags & 0x0C) == 0;
    RemotePadState {
        active: healthy,
        lx: (channels[3] as f64 - SBUS_CENTER as f64) / 720.0,
        ly: (channels[2] as f64 - SBUS_CENTER as f64) / 720.0,
        rx: (channels[0] as f64 - SBUS_CENTER as f64) / 720.0,
        ry: -(channels[1] as f64 - SBUS_CENTER as f64) / 720.0,
        l1: channels[10] == SBUS_HIGH,
        l2: channels[6] == SBUS_HIGH,
        r1: channels[14] == SBUS_HIGH,
        r2: channels[15] == SBUS_HIGH,
        damp_btn: channels[12] == SBUS_HIGH,
        h_enabled: Some(channels[5] == SBUS_HIGH),
        timestamp_us: now_us,
    }
}

/// Streaming decoder for 35-byte XOR-checked YunZhuo SUBS frames (`robo_device_proto/src/subs/state.dart`).
#[derive(Default)]
pub struct SubsStreamDecoder {
    buf: Vec<u8>,
}

impl SubsStreamDecoder {
    pub fn push_and_decode<F: FnMut([u16; 16], u8)>(&mut self, chunk: &[u8], mut on_frame: F) {
        self.buf.extend_from_slice(chunk);
        let mut start = 0usize;
        while start + SUBS_FRAME_SIZE <= self.buf.len() {
            if self.buf[start] != SUBS_SYNC {
                start += 1;
                continue;
            }
            let rest = &self.buf[start + 1..start + SUBS_FRAME_SIZE];
            let xor_expected = rest[33];
            let xor_actual = rest[0..33].iter().fold(0u8, |acc, &b| acc ^ b);
            if xor_actual == xor_expected {
                let mut channels = [0u16; 16];
                for (i, ch) in channels.iter_mut().enumerate() {
                    *ch = u16::from_be_bytes([rest[i * 2], rest[i * 2 + 1]]);
                }
                on_frame(channels, rest[32]);
                start += SUBS_FRAME_SIZE;
            } else {
                start += 1;
            }
        }
        if start > 0 {
            self.buf.drain(0..start);
        }
    }
}

/// Decodes standard 25-byte Futaba SBUS frame (`0x0F` + 22 packed bytes + flags + end).
pub fn decode_standard_sbus_frame(
    frame: &[u8; STANDARD_SBUS_FRAME_SIZE],
) -> Option<([u16; 16], u8)> {
    if frame[0] != SUBS_SYNC {
        return None;
    }
    let end = frame[24];
    if end != 0x00 && (end & 0x0F) != 0x04 {
        return None;
    }
    let data = &frame[1..23];
    let mut channels = [0u16; 16];
    for (ch_idx, out) in channels.iter_mut().enumerate() {
        let bit_offset = ch_idx * 11;
        let byte_offset = bit_offset >> 3;
        let shift = bit_offset & 7;
        let mut packed = (data[byte_offset] as u32) | ((data[byte_offset + 1] as u32) << 8);
        if byte_offset + 2 < data.len() {
            packed |= (data[byte_offset + 2] as u32) << 16;
        }
        *out = ((packed >> shift) & 0x07FF) as u16;
    }
    Some((channels, frame[23]))
}

/// Wire framing protocol locked by [`YunZhuoStreamDecoder`] or serial mode probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum YunZhuoWireProtocol {
    /// 35-byte XOR-checksummed YunZhuo SUBS framing (`115200 8N1`).
    Subs35,
    /// Standard 25-byte packed Futaba SBUS framing over `115200 8N1`.
    StandardSbus25,
    /// Standard 25-byte packed Futaba SBUS framing over native `100000 8E2`.
    Sbus100k8E2,
}

impl YunZhuoWireProtocol {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Subs35 => "SUBS 115200 8N1",
            Self::StandardSbus25 => "SBUS 115200 8N1",
            Self::Sbus100k8E2 => "SBUS 100000 8E2",
        }
    }
}

/// Auto-locking stream decoder that prefers XOR-checksummed 35-byte YunZhuo SUBS
/// and only falls back to 25-byte SBUS after confirming two back-to-back 25-byte frames.
///
/// Locking prevents partial reads (e.g. 25..34 bytes of a 35-byte SUBS frame) from
/// false-matching unchecksummed 25-byte SBUS frames and injecting bogus failsafe flags.
#[derive(Default)]
pub struct YunZhuoStreamDecoder {
    subs: SubsStreamDecoder,
    sbus_buf: Vec<u8>,
    locked: Option<YunZhuoWireProtocol>,
}

impl YunZhuoStreamDecoder {
    pub fn protocol(&self) -> Option<YunZhuoWireProtocol> {
        self.locked
    }

    pub fn reset(&mut self) {
        self.subs = SubsStreamDecoder::default();
        self.sbus_buf.clear();
        self.locked = None;
    }

    pub fn push_and_decode<F: FnMut([u16; 16], u8, YunZhuoWireProtocol)>(
        &mut self,
        chunk: &[u8],
        mut on_frame: F,
    ) {
        match self.locked {
            Some(YunZhuoWireProtocol::Subs35) => {
                self.subs.push_and_decode(chunk, |channels, flags| {
                    on_frame(channels, flags, YunZhuoWireProtocol::Subs35);
                });
            }
            Some(YunZhuoWireProtocol::StandardSbus25 | YunZhuoWireProtocol::Sbus100k8E2) => {
                self.sbus_buf.extend_from_slice(chunk);
                self.drain_standard_sbus(&mut on_frame);
            }
            None => {
                let mut decoded_subs = false;
                self.subs.push_and_decode(chunk, |channels, flags| {
                    decoded_subs = true;
                    on_frame(channels, flags, YunZhuoWireProtocol::Subs35);
                });
                if decoded_subs {
                    self.locked = Some(YunZhuoWireProtocol::Subs35);
                    self.sbus_buf.clear();
                    return;
                }

                self.sbus_buf.extend_from_slice(chunk);
                // Require 2 consecutive aligned 25-byte frames before locking StandardSbus25
                // so a partial 35-byte SUBS frame never false-triggers SBUS decoding.
                let two_frames = STANDARD_SBUS_FRAME_SIZE * 2;
                let mut i = 0usize;
                while i + two_frames <= self.sbus_buf.len() {
                    if self.sbus_buf[i] != SUBS_SYNC
                        || self.sbus_buf[i + STANDARD_SBUS_FRAME_SIZE] != SUBS_SYNC
                    {
                        i += 1;
                        continue;
                    }
                    let mut raw1 = [0u8; STANDARD_SBUS_FRAME_SIZE];
                    let mut raw2 = [0u8; STANDARD_SBUS_FRAME_SIZE];
                    raw1.copy_from_slice(&self.sbus_buf[i..i + STANDARD_SBUS_FRAME_SIZE]);
                    raw2.copy_from_slice(
                        &self.sbus_buf[i + STANDARD_SBUS_FRAME_SIZE..i + two_frames],
                    );
                    if decode_standard_sbus_frame(&raw1).is_some()
                        && decode_standard_sbus_frame(&raw2).is_some()
                    {
                        if i > 0 {
                            self.sbus_buf.drain(..i);
                        }
                        self.locked = Some(YunZhuoWireProtocol::StandardSbus25);
                        self.subs = SubsStreamDecoder::default();
                        self.drain_standard_sbus(&mut on_frame);
                        return;
                    }
                    i += 1;
                }
                if self.sbus_buf.len() > 256 {
                    let drop_len = self.sbus_buf.len() - (two_frames - 1);
                    self.sbus_buf.drain(..drop_len);
                }
            }
        }
    }

    fn drain_standard_sbus<F: FnMut([u16; 16], u8, YunZhuoWireProtocol)>(
        &mut self,
        on_frame: &mut F,
    ) {
        while self.sbus_buf.len() >= STANDARD_SBUS_FRAME_SIZE {
            if self.sbus_buf[0] != SUBS_SYNC {
                self.sbus_buf.remove(0);
                continue;
            }
            let mut raw25 = [0u8; STANDARD_SBUS_FRAME_SIZE];
            raw25.copy_from_slice(&self.sbus_buf[..STANDARD_SBUS_FRAME_SIZE]);
            if let Some((channels, flags)) = decode_standard_sbus_frame(&raw25) {
                self.sbus_buf.drain(..STANDARD_SBUS_FRAME_SIZE);
                on_frame(channels, flags, YunZhuoWireProtocol::StandardSbus25);
            } else {
                self.sbus_buf.remove(0);
            }
        }
        if self.sbus_buf.len() > 256 {
            self.sbus_buf.clear();
        }
    }
}
