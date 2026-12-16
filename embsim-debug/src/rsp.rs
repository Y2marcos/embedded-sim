//! GDB Remote Serial Protocol framing.
//!
//! Packets are `$<payload>#<two hex digit checksum>`; the receiver answers
//! `+` (ack) or `-` (resend). Inside a payload `}` escapes the next byte
//! (xor `0x20`); `$`, `#`, `}` and `*` must be escaped when sent. A lone
//! `0x03` outside a packet is an interrupt request.

/// One decoded item from the byte stream.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Incoming {
    /// A packet whose checksum matched (payload already unescaped).
    Packet(Vec<u8>),
    /// A packet with a bad checksum (answer `-`).
    Corrupt,
    /// `0x03`: stop the target.
    Interrupt,
    /// `+` / `-` acknowledgements from the client.
    Ack,
    /// `-` from the client: resend the last packet.
    Nak,
}

/// Incremental decoder: feed bytes, pull items.
#[derive(Debug, Default)]
pub struct Decoder {
    buf: Vec<u8>,
}

impl Decoder {
    /// Empty decoder.
    pub fn new() -> Self {
        Self::default()
    }

    /// Append received bytes.
    pub fn feed(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    /// Next complete item, if any.
    pub fn next_item(&mut self) -> Option<Incoming> {
        loop {
            let first = *self.buf.first()?;
            match first {
                b'+' => {
                    self.buf.remove(0);
                    return Some(Incoming::Ack);
                }
                b'-' => {
                    self.buf.remove(0);
                    return Some(Incoming::Nak);
                }
                0x03 => {
                    self.buf.remove(0);
                    return Some(Incoming::Interrupt);
                }
                b'$' => {
                    let hash = self.buf.iter().position(|&b| b == b'#')?;
                    if self.buf.len() < hash + 3 {
                        return None;
                    }
                    let raw: Vec<u8> = self.buf[1..hash].to_vec();
                    let sum = std::str::from_utf8(&self.buf[hash + 1..hash + 3])
                        .ok()
                        .and_then(|s| u8::from_str_radix(s, 16).ok());
                    self.buf.drain(..hash + 3);
                    let ok = sum == Some(checksum(&raw));
                    return Some(if ok {
                        Incoming::Packet(unescape(&raw))
                    } else {
                        Incoming::Corrupt
                    });
                }
                _ => {
                    // Noise between packets.
                    self.buf.remove(0);
                }
            }
        }
    }
}

/// Modulo-256 sum of the (escaped) payload bytes.
pub fn checksum(payload: &[u8]) -> u8 {
    payload.iter().fold(0u8, |a, &b| a.wrapping_add(b))
}

fn unescape(raw: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(raw.len());
    let mut it = raw.iter();
    while let Some(&b) = it.next() {
        if b == b'}' {
            if let Some(&n) = it.next() {
                out.push(n ^ 0x20);
            }
        } else {
            out.push(b);
        }
    }
    out
}

/// Frame `payload` as a packet (escaping as needed).
pub fn encode(payload: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(payload.len() + 4);
    for &b in payload {
        if matches!(b, b'$' | b'#' | b'}' | b'*') {
            body.push(b'}');
            body.push(b ^ 0x20);
        } else {
            body.push(b);
        }
    }
    let mut out = Vec::with_capacity(body.len() + 4);
    out.push(b'$');
    out.extend_from_slice(&body);
    out.push(b'#');
    out.extend_from_slice(format!("{:02x}", checksum(&body)).as_bytes());
    out
}

/// Lower-case hex of `bytes`.
pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Decode hex pairs.
pub fn unhex(s: &[u8]) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    s.chunks(2)
        .map(|c| {
            std::str::from_utf8(c)
                .ok()
                .and_then(|t| u8::from_str_radix(t, 16).ok())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_with_escapes_and_checksum() {
        let payload = b"m}$#*x";
        let framed = encode(payload);
        assert_eq!(&framed[..1], b"$");
        let mut d = Decoder::new();
        d.feed(b"+");
        d.feed(&framed[..4]);
        assert_eq!(d.next_item(), Some(Incoming::Ack));
        assert_eq!(d.next_item(), None, "incomplete");
        d.feed(&framed[4..]);
        d.feed(&[0x03]);
        assert_eq!(d.next_item(), Some(Incoming::Packet(payload.to_vec())));
        assert_eq!(d.next_item(), Some(Incoming::Interrupt));
    }

    #[test]
    fn known_packet_and_bad_checksum() {
        assert_eq!(encode(b"OK"), b"$OK#9a".to_vec());
        let mut d = Decoder::new();
        d.feed(b"$g#67$g#00");
        assert_eq!(d.next_item(), Some(Incoming::Packet(b"g".to_vec())));
        assert_eq!(d.next_item(), Some(Incoming::Corrupt));
        assert_eq!(unhex(b"48690a"), Some(b"Hi\n".to_vec()));
        assert_eq!(hex(b"Hi"), "4869");
    }
}
