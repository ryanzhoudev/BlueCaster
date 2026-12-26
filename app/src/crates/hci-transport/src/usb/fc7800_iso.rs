//! Opt-in FC7800 experiment. Submit an unmodified HCI ISO packet on
//! interface 1 as one WinUSB write. No H4 prefix, SCO header or padding.
//! A USB completion never supplies a controller credit.

use std::collections::VecDeque;
use std::sync::mpsc;
use std::thread::JoinHandle;
use std::time::Duration;

use win_sys::usb_isoch::{self, IsochOut};

use super::{Sco, le16};

const SLOTS: usize = 4;
const MAX_PACKET: usize = 512;

pub(super) struct Iso03 {
    port: Sco,
    alt: u8,
    tx: Option<mpsc::SyncSender<Vec<u8>>>,
    worker: Option<JoinHandle<()>>,
    failed: bool,
}

// Restrict the experiment to complete, timestamp-free SDUs from the LE
// unicast sender. No attempts to reinterpret fragments as voice data.
fn complete_sdu(p: &[u8]) -> bool {
    (9..=MAX_PACKET).contains(&p.len())
        && le16(p) & 0xf000 == 0x2000
        && usize::from(le16(&p[2..])) == p.len() - 4
        && usize::from(le16(&p[6..])) == p.len() - 8
}

impl Iso03 {
    pub(super) fn new(port: Sco, alt: u8) -> Self {
        Self { port, alt, tx: None, worker: None, failed: false }
    }

    fn start(&mut self) -> Result<(), String> {
        let alt = self.alt;
        self.port.select_alt(alt)?;
        self.port.alt = Some(alt);
        let (_, ep) = self.port.endpoints(alt)?;
        if self.port.high_speed
            || ep.address != 0x03
            || ep.interval != 1
            || !matches!((alt, ep.packet_len), (5, 49) | (6, 63) | (7, 65))
        {
            return Err(format!("unexpected alt {alt} endpoint {ep:?}"));
        }
        let stride = MAX_PACKET.div_ceil(ep.packet_len) * ep.packet_len;
        let output = IsochOut::new(&self.port.interface, ep.address, SLOTS, stride)
            .map_err(|e| format!("cannot register USB OUT 0x03 buffer, error {e}"))?;
        let (tx, rx) = mpsc::sync_channel(16);
        let worker = std::thread::Builder::new()
            .name("usb-fc7800-iso".into())
            .spawn(move || {
                let _priority = crate::thread_priority("USB ISO writer");
                if let Err(e) = write_loop(output, rx) {
                    tracing::warn!("FC7800 probe: USB OUT 0x03 stopped: {e}");
                }
            })
            .map_err(|e| e.to_string())?;
        self.worker = Some(worker);
        self.tx = Some(tx);
        tracing::info!("FC7800 probe: USB OUT 0x03 interface 1 alt {alt}, {} bytes/ms", ep.packet_len);
        Ok(())
    }

    pub(super) fn send(&mut self, packet: &[u8]) -> bool {
        if self.failed {
            return false;
        }
        if !complete_sdu(packet) {
            tracing::warn!("FC7800 probe: refused unexpected ISO packet of {} bytes", packet.len());
        } else if self.tx.is_none()
            && let Err(e) = self.start()
        {
            tracing::warn!("FC7800 probe: USB OUT 0x03 setup failed: {e}");
        } else if self.tx.as_ref().is_some_and(|tx| tx.try_send(packet.to_vec()).is_ok()) {
            return true;
        } else {
            tracing::warn!("FC7800 probe: USB OUT 0x03 queue full or stopped");
        }
        self.failed = true;
        false
    }
}

impl Drop for Iso03 {
    fn drop(&mut self) {
        drop(self.tx.take());
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
        // All registered WinUSB buffers must be gone before switching back.
        self.port.stop();
    }
}

fn write_loop(mut output: IsochOut, rx: mpsc::Receiver<Vec<u8>>) -> Result<(), String> {
    let mut pending = VecDeque::with_capacity(SLOTS);
    let mut completed = 0u64;
    let mut next = 0;
    loop {
        while pending.len() < SLOTS {
            let data = if pending.is_empty() {
                let Ok(data) = rx.recv() else {
                    tracing::info!("FC7800 probe: USB OUT 0x03 finished {completed} WinUSB requests");
                    return Ok(());
                };
                data
            } else {
                let Ok(data) = rx.try_recv() else { break };
                data
            };
            let continuous = !pending.is_empty();
            if let Err(e) = output.submit(next, &data, continuous) {
                if !continuous {
                    return Err(format!("submit {} bytes, error {e}", data.len()));
                }
                // A missed frame can reject a continuation synchronously.
                // Never resubmit an accepted or partially completed write.
                output
                    .submit(next, &data, false)
                    .map_err(|retry| format!("continuation error {e}, restart error {retry}"))?;
            }
            pending.push_back((next, le16(&data) & 0x0fff, data.len()));
            next = (next + 1) % SLOTS;
        }
        let Some((slot, cis, len)) = pending.pop_front() else { continue };
        usb_isoch::wait_any(&[output.wait_handle(slot)], Duration::from_millis(100));
        match output.complete(slot) {
            // WinUSB reports zero transferred bytes for isochronous I/O.
            // Only the request status is meaningful here. See Microsoft Learn,
            // "Send USB isochronous transfers from a WinUSB desktop app".
            Some(Ok(_)) => {
                completed += 1;
                if completed <= 16 {
                    tracing::info!("FC7800 probe: USB OUT 0x03 CIS 0x{cis:04X}, {len} bytes requested, WinUSB OK");
                }
            }
            Some(Err(e)) => return Err(format!("completion error {e}")),
            None => return Err("completion timed out".into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_explicit_modes_use_interface_one() {
        use super::super::Fc7800Mode::*;
        for mode in [Probe, Delay, Serial, Framed, Late] {
            assert_eq!(mode.iso03_alt(), None);
        }
        assert_eq!(Iso03.iso03_alt(), Some(7));
        assert_eq!(Iso03Alt6.iso03_alt(), Some(6));
        assert_eq!(Iso03Alt5.iso03_alt(), Some(5));
    }

    #[test]
    fn accepts_only_whole_unpadded_iso_sdus() {
        for size in [90, 117] {
            let mut p = vec![0x15, 0x20, size + 4, 0, 1, 0, size, 0];
            p.resize(usize::from(size) + 8, 0);
            assert!(complete_sdu(&p));
            for end in 0..p.len() {
                assert!(!complete_sdu(&p[..end]));
            }
            for i in [1, 2, 6] {
                p[i] ^= 0x10;
                assert!(!complete_sdu(&p));
                p[i] ^= 0x10;
            }
            p.push(0);
            assert!(!complete_sdu(&p));
        }
    }
}
