//! Optional, read-only checks on the FastConnect 7800. A successful USB
//! write is not evidence that a controller scheduled the SDU over the air.
//! These reads never return HCI buffer credits or change the stall timeout.

use std::collections::VecDeque;

use super::{CisOut, IsoOut};
use btstack_sys::consts::{BTSTACK_ACL_BUFFERS_FULL, HCI_EVENT_COMMAND_COMPLETE, HCI_EVENT_COMMAND_STATUS};

const SAMPLES_MS: [u64; 2] = [200, 1200];
const END_MS: u64 = 1900;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Read {
    TxSync(u16),
    Codecs,
    Delay,
}

impl Read {
    fn opcode(self) -> u16 {
        match self {
            Self::TxSync(_) => 0x2061,
            Self::Codecs => 0x100d,
            Self::Delay => 0x100f,
        }
    }

    fn send(self, out: &dyn IsoOut) -> u8 {
        let [lo, hi] = self.opcode().to_le_bytes();
        match self {
            Self::TxSync(h) => out.send_probe_read(&[lo, hi, 2, h as u8, (h >> 8) as u8]),
            Self::Codecs => out.send_probe_read(&[lo, hi, 0]),
            // Transparent coding, LE CIS, host to controller, empty codec configuration.
            Self::Delay => out.send_probe_read(&[lo, hi, 8, 3, 0, 0, 0, 0, 2, 0, 0]),
        }
    }
}

#[derive(Default)]
pub(super) struct Probe {
    round: usize,
    todo: VecDeque<Read>,
    pending: Option<Read>,
    reading_round: bool,
}

impl Probe {
    pub(super) fn finished(&self) -> bool {
        self.round >= SAMPLES_MS.len() && !self.reading_round
    }

    /// Return true once per round to schedule the existing link-quality
    /// reads. Run only on the unicast timer, never recursively in a reply.
    pub(super) fn poll(&mut self, out: &dyn IsoOut, cis: &[CisOut], elapsed: u64) -> bool {
        if elapsed >= END_MS {
            tracing::warn!("FC7800 probe: startup window ended with unfinished reads, pending {:?}", self.pending);
            self.round = SAMPLES_MS.len();
            self.reading_round = false;
            return false;
        }
        if self.pending.is_some() {
            return false;
        }
        if !self.reading_round {
            if SAMPLES_MS.get(self.round).is_none_or(|&ms| elapsed < ms) {
                return false;
            }
            for c in cis.iter().filter(|c| c.alive && c.sent != 0) {
                tracing::info!(
                    "FC7800 probe: +{elapsed} ms CIS 0x{:04X}, sent {}, completed {}, outstanding {}",
                    c.handle,
                    c.sent,
                    c.completed,
                    c.in_flight.len()
                );
                self.todo.push_back(Read::TxSync(c.handle));
            }
            if self.todo.is_empty() {
                return false;
            }
            if self.round == 0 {
                self.todo.extend([Read::Codecs, Read::Delay]);
            }
            self.reading_round = true;
            self.round += 1;
        }
        let Some(&read) = self.todo.front() else {
            self.reading_round = false;
            return true;
        };
        if let Read::TxSync(handle) = read
            && !cis.iter().any(|c| c.handle == handle && c.alive)
        {
            self.todo.pop_front();
            return false;
        }
        if !out.can_send_command() {
            return false;
        }
        let status = read.send(out);
        if status != BTSTACK_ACL_BUFFERS_FULL {
            self.todo.pop_front();
            if status == 0 {
                self.pending = Some(read);
            } else {
                tracing::warn!("FC7800 probe: {read:?} submit failed: 0x{status:02X}");
            }
        }
        false
    }

    pub(super) fn on_event(&mut self, p: &[u8]) {
        let Some(read) = self.pending else { return };
        let Some(result) = reply(p, read) else { return };
        self.pending = None;
        match (read, result) {
            (Read::TxSync(handle), Ok(data)) => {
                let (seq, timestamp, offset) = tx_sync(data);
                tracing::info!(
                    "FC7800 probe: CIS 0x{handle:04X} TX Sync seq {seq}, timestamp {timestamp} us, offset {offset} us"
                );
            }
            // 0x0C before the first transmission is legal. Try again next round.
            (Read::TxSync(handle), Err(status)) => {
                tracing::info!("FC7800 probe: CIS 0x{handle:04X} TX Sync status 0x{status:02X}")
            }
            (Read::Delay, Ok(data)) => {
                tracing::info!("FC7800 probe: transparent LE CIS input delay {}..{} us", u24(data), u24(&data[3..]))
            }
            (Read::Codecs, Ok(data)) => {
                for [codec, mask] in data[1..].as_chunks::<2>().0.iter().take(data[0] as usize) {
                    tracing::info!("FC7800 probe: standard codec 0x{codec:02X} transport mask 0x{mask:02X}");
                }
            }
            (_, Err(status)) => tracing::info!("FC7800 probe: {read:?} status 0x{status:02X}"),
        }
    }
}

/// Core Vol 4, Part E, 7.8.96, 7.4.8 v2 and 7.4.11. Some controllers omit the handle on error.
fn reply(p: &[u8], read: Read) -> Option<Result<&[u8], u8>> {
    if p.len() < 6 || p[1] as usize + 2 != p.len() {
        return None;
    }
    if p[0] == HCI_EVENT_COMMAND_STATUS && p[4..6] == read.opcode().to_le_bytes() {
        return (p[2] != 0).then_some(Err(p[2]));
    }
    if p[0] != HCI_EVENT_COMMAND_COMPLETE || p[3..5] != read.opcode().to_le_bytes() {
        return None;
    }
    if p[5] != 0 {
        return Some(Err(p[5]));
    }
    let data = &p[6..];
    match read {
        Read::TxSync(h) if data.len() < 11 || data[..2] != h.to_le_bytes() => None,
        Read::Delay if data.len() < 6 => None,
        Read::Codecs if data.is_empty() || data.len() < 2 + 2 * data[0] as usize => None,
        _ => Some(Ok(data)),
    }
}

fn u24(b: &[u8]) -> u32 {
    u32::from_le_bytes([b[0], b[1], b[2], 0])
}

fn tx_sync(data: &[u8]) -> (u16, u32, u32) {
    (u16::from_le_bytes([data[2], data[3]]), u32::from_le_bytes([data[4], data[5], data[6], data[7]]), u24(&data[8..]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_sync_checks_the_reported_handle_and_all_three_fields() {
        let p = [0x0e, 15, 1, 0x61, 0x20, 0, 4, 1, 1, 2, 3, 4, 5, 6, 7, 8, 9];
        let read = Read::TxSync(0x104);
        for n in 0..p.len() {
            assert!(reply(&p[..n], read).is_none());
        }
        assert!(reply(&p, Read::TxSync(4)).is_none());
        assert!(reply(&p, Read::Delay).is_none());
        assert_eq!(tx_sync(reply(&p, read).unwrap().unwrap()), (0x201, 0x06050403, 0x090807));
    }

    #[test]
    fn accepts_errors_without_return_parameters_and_ignores_unrelated_status() {
        let r = Read::TxSync(4);
        assert_eq!(reply(&[14, 4, 1, 0x61, 0x20, 12], r), Some(Err(12)));
        assert_eq!(reply(&[15, 4, 1, 1, 0x61, 0x20], r), Some(Err(1)));
        assert_eq!(reply(&[15, 4, 0, 1, 0x61, 0x20], r), None);
        assert_eq!(reply(&[14, 4, 1, 0x75, 0x20, 12], r), None);
        assert_eq!(reply(&[14, 4, 1, 0x61, 0x20, 0], r), None);
    }

    #[test]
    fn bounds_checks_codec_and_delay_replies() {
        assert!(reply(&[14, 6, 1, 13, 16, 0, 1, 3], Read::Codecs).is_none());
        assert!(reply(&[14, 8, 1, 13, 16, 0, 1, 3, 14, 0], Read::Codecs).unwrap().is_ok());
        assert!(reply(&[14, 5, 1, 15, 16, 0, 1], Read::Delay).is_none());
        let p = [14, 10, 1, 15, 16, 0, 1, 0, 0, 1, 0, 0];
        let values = reply(&p, Read::Delay).unwrap().unwrap();
        assert_eq!((u24(values), u24(&values[3..])), (1, 1));
    }
}
