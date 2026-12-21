// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Normative `#128` `500 B` RNS MTU (`383 B` `ENCRYPTED_MDU`) single-packet and restart-safe
//! `370 B` HaLow COP fragmentation and sender+`msg_id` reassembly (`openspec/specs/bblink-ipc/spec.md`).

use std::collections::HashMap;

use crate::ipc::{CopPriority, IpcLinkTier, random_nonzero_u64};

/// Normative `RNS ENCRYPTED_MDU` inner RF payload ceiling (`383` bytes).
pub const ENCRYPTED_MDU: usize = 383;
/// Maximum single-packet COP body (`383 - 1 = 382` bytes).
pub const SINGLE_COP_MAX: usize = 382;
/// Fragmented COP header length (`rf_kind:1 + msg_id:8 + frag_idx:1 + frag_total:1 + total_len:2 = 13` bytes).
pub const FRAG_HEADER_LEN: usize = 13;
/// Exact non-final HaLow COP fragment chunk length (`383 - 13 = 370` bytes).
pub const FRAG_CHUNK_LEN: usize = 370;
/// Maximum reassembled COP object size (`4096` bytes).
pub const MAX_COP_OBJECT_LEN: usize = 4096;
/// Minimum and maximum fragment counts (`2..=12`).
pub const MIN_FRAG_TOTAL: u8 = 2;
pub const MAX_FRAG_TOTAL: u8 = 12;
/// Maximum global concurrent sender reassembly slots (`8` = `32 KiB`).
pub const MAX_GLOBAL_REASSEMBLIES: usize = 8;
/// Reassembly stall expiry (`10_000_000 us` = `10 s`).
pub const REASSEMBLY_TIMEOUT_US: u64 = 10_000_000;

/// Normative RF COP kind bytes (carried inside `traffic_class = 0x01` `cop_sync`).
pub const RF_KIND_SINGLE_P1: u8 = 0x01;
pub const RF_KIND_SINGLE_P2: u8 = 0x02;
pub const RF_KIND_FRAG_P1: u8 = 0x11;
pub const RF_KIND_FRAG_P2: u8 = 0x12;

/// Errors when encoding or decoding COP RF payloads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FragmentError {
    EmptyPayload,
    PayloadTooLarge(usize),
    UnavailableTier,
    P2DisallowedOnTier,
    LoRaPayloadExceedsSinglePacket(usize),
    InvalidKind(u8),
    FrameTooShort(usize),
    FrameExceedsMdu(usize),
    ZeroMsgId,
    InvalidFragCount(u8),
    InvalidFragIndex { idx: u8, total: u8 },
    InvalidTotalLen { total_len: u16, frag_total: u8 },
    InvalidChunkLen { got: usize, expected: usize },
    RngFailed(String),
}

/// Encodes one COP object for `tier` into `1..=12` inner RF frames, each `<= 383 B` (`ENCRYPTED_MDU`).
pub fn encode_cop_rf_frames(
    priority: CopPriority,
    tier: IpcLinkTier,
    payload: &[u8],
) -> Result<Vec<Vec<u8>>, FragmentError> {
    let msg_id = if payload.len() > SINGLE_COP_MAX {
        random_nonzero_u64().map_err(FragmentError::RngFailed)?
    } else {
        0
    };
    encode_cop_rf_frames_with_id(priority, tier, payload, msg_id)
}

/// Deterministic inner encoder allowing explicit `msg_id` injection in unit tests.
pub fn encode_cop_rf_frames_with_id(
    priority: CopPriority,
    tier: IpcLinkTier,
    payload: &[u8],
    msg_id: u64,
) -> Result<Vec<Vec<u8>>, FragmentError> {
    if payload.is_empty() {
        return Err(FragmentError::EmptyPayload);
    }
    if payload.len() > MAX_COP_OBJECT_LEN {
        return Err(FragmentError::PayloadTooLarge(payload.len()));
    }
    match tier {
        IpcLinkTier::Unavailable => return Err(FragmentError::UnavailableTier),
        IpcLinkTier::MeshSupervisory => {
            if priority == CopPriority::P2 {
                return Err(FragmentError::P2DisallowedOnTier);
            }
            if payload.len() > SINGLE_COP_MAX {
                return Err(FragmentError::LoRaPayloadExceedsSinglePacket(payload.len()));
            }
        }
        IpcLinkTier::MeshHighRate => {}
    }

    if payload.len() <= SINGLE_COP_MAX {
        let kind = match priority {
            CopPriority::P1 => RF_KIND_SINGLE_P1,
            CopPriority::P2 => RF_KIND_SINGLE_P2,
        };
        let mut frame = Vec::with_capacity(1 + payload.len());
        frame.push(kind);
        frame.extend_from_slice(payload);
        return Ok(vec![frame]);
    }

    if msg_id == 0 {
        return Err(FragmentError::ZeroMsgId);
    }
    let kind = match priority {
        CopPriority::P1 => RF_KIND_FRAG_P1,
        CopPriority::P2 => RF_KIND_FRAG_P2,
    };
    let frag_total_usize = payload.len().div_ceil(FRAG_CHUNK_LEN);
    let frag_total = u8::try_from(frag_total_usize)
        .map_err(|_| FragmentError::PayloadTooLarge(payload.len()))?;
    let total_len =
        u16::try_from(payload.len()).map_err(|_| FragmentError::PayloadTooLarge(payload.len()))?;
    let mut frames = Vec::with_capacity(frag_total_usize);
    for (idx, chunk) in payload.chunks(FRAG_CHUNK_LEN).enumerate() {
        let mut frame = Vec::with_capacity(FRAG_HEADER_LEN + chunk.len());
        frame.push(kind);
        frame.extend_from_slice(&msg_id.to_le_bytes());
        frame.push(idx as u8);
        frame.push(frag_total);
        frame.extend_from_slice(&total_len.to_le_bytes());
        frame.extend_from_slice(chunk);
        debug_assert!(frame.len() <= ENCRYPTED_MDU);
        frames.push(frame);
    }
    Ok(frames)
}

/// Decoded single-packet or fragmented COP inner RF frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodedCopRf<'a> {
    Single {
        priority: CopPriority,
        payload: &'a [u8],
    },
    Fragment {
        priority: CopPriority,
        rf_kind: u8,
        msg_id: u64,
        frag_idx: u8,
        frag_total: u8,
        total_len: u16,
        chunk: &'a [u8],
    },
}

/// Strictly validates and decodes a single inner COP RF frame (`<= 383 B`).
pub fn decode_cop_rf_frame(frame: &[u8]) -> Result<DecodedCopRf<'_>, FragmentError> {
    if frame.is_empty() {
        return Err(FragmentError::FrameTooShort(0));
    }
    if frame.len() > ENCRYPTED_MDU {
        return Err(FragmentError::FrameExceedsMdu(frame.len()));
    }
    let kind = frame[0];
    match kind {
        RF_KIND_SINGLE_P1 | RF_KIND_SINGLE_P2 => {
            if frame.len() < 2 {
                return Err(FragmentError::EmptyPayload);
            }
            let priority = if kind == RF_KIND_SINGLE_P1 {
                CopPriority::P1
            } else {
                CopPriority::P2
            };
            Ok(DecodedCopRf::Single {
                priority,
                payload: &frame[1..],
            })
        }
        RF_KIND_FRAG_P1 | RF_KIND_FRAG_P2 => {
            if frame.len() <= FRAG_HEADER_LEN {
                return Err(FragmentError::FrameTooShort(frame.len()));
            }
            let msg_id = u64::from_le_bytes(frame[1..9].try_into().unwrap());
            if msg_id == 0 {
                return Err(FragmentError::ZeroMsgId);
            }
            let frag_idx = frame[9];
            let frag_total = frame[10];
            let total_len = u16::from_le_bytes([frame[11], frame[12]]);
            if !(MIN_FRAG_TOTAL..=MAX_FRAG_TOTAL).contains(&frag_total) {
                return Err(FragmentError::InvalidFragCount(frag_total));
            }
            if frag_idx >= frag_total {
                return Err(FragmentError::InvalidFragIndex {
                    idx: frag_idx,
                    total: frag_total,
                });
            }
            let total_usize = usize::from(total_len);
            let min_total = usize::from(frag_total - 1) * FRAG_CHUNK_LEN + 1;
            let max_total = (usize::from(frag_total) * FRAG_CHUNK_LEN).min(MAX_COP_OBJECT_LEN);
            if total_usize <= SINGLE_COP_MAX || total_usize < min_total || total_usize > max_total {
                return Err(FragmentError::InvalidTotalLen {
                    total_len,
                    frag_total,
                });
            }
            let chunk = &frame[FRAG_HEADER_LEN..];
            let expected_chunk_len = if frag_idx + 1 < frag_total {
                FRAG_CHUNK_LEN
            } else {
                total_usize - usize::from(frag_total - 1) * FRAG_CHUNK_LEN
            };
            if chunk.len() != expected_chunk_len {
                return Err(FragmentError::InvalidChunkLen {
                    got: chunk.len(),
                    expected: expected_chunk_len,
                });
            }
            let priority = if kind == RF_KIND_FRAG_P1 {
                CopPriority::P1
            } else {
                CopPriority::P2
            };
            Ok(DecodedCopRf::Fragment {
                priority,
                rf_kind: kind,
                msg_id,
                frag_idx,
                frag_total,
                total_len,
                chunk,
            })
        }
        other => Err(FragmentError::InvalidKind(other)),
    }
}

/// Completed inbound COP object ready for IPC emission.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReassembledCop {
    pub sender: [u8; 16],
    pub priority: CopPriority,
    pub payload: Vec<u8>,
}

struct ActiveAssembly {
    msg_id: u64,
    rf_kind: u8,
    priority: CopPriority,
    frag_total: u8,
    total_len: u16,
    started_us: u64,
    received_mask: u16,
    buf: Vec<u8>,
}

/// Restart-safe COP fragment reassembler (`1` active per sender, `8` global, `10_000 ms` expiry).
#[derive(Default)]
pub struct CopReassembler {
    by_sender: HashMap<[u8; 16], ActiveAssembly>,
}

impl CopReassembler {
    #[must_use]
    pub fn new() -> Self {
        Self {
            by_sender: HashMap::new(),
        }
    }

    #[must_use]
    pub fn active_count(&self) -> usize {
        self.by_sender.len()
    }

    /// Expires stalled assemblies (`now_us - started_us >= REASSEMBLY_TIMEOUT_US` or clock rollback).
    pub fn prune_expired(&mut self, now_us: u64) {
        self.by_sender.retain(|_, asm| {
            now_us
                .checked_sub(asm.started_us)
                .is_some_and(|age| age < REASSEMBLY_TIMEOUT_US)
        });
    }

    /// Invalidates any in-progress assembly for `sender` (called on link session reset/teardown).
    pub fn invalidate_sender(&mut self, sender: &[u8; 16]) {
        self.by_sender.remove(sender);
    }

    /// Ingests one authenticated inner COP RF frame from `sender` at `now_us`.
    /// Returns `Ok(Some(ReassembledCop))` when a complete object is ready, `Ok(None)` when a
    /// valid fragment is buffered or silently dropped per `#128` capacity/competing-ID rules.
    pub fn ingest(
        &mut self,
        sender: [u8; 16],
        frame: &[u8],
        now_us: u64,
    ) -> Result<Option<ReassembledCop>, FragmentError> {
        self.prune_expired(now_us);
        match decode_cop_rf_frame(frame)? {
            DecodedCopRf::Single { priority, payload } => Ok(Some(ReassembledCop {
                sender,
                priority,
                payload: payload.to_vec(),
            })),
            DecodedCopRf::Fragment {
                priority,
                rf_kind,
                msg_id,
                frag_idx,
                frag_total,
                total_len,
                chunk,
            } => {
                if let Some(existing) = self.by_sender.get_mut(&sender) {
                    if existing.msg_id != msg_id {
                        // Competing msg_id from same sender drops silently until completion/expiry.
                        return Ok(None);
                    }
                    if existing.rf_kind != rf_kind
                        || existing.frag_total != frag_total
                        || existing.total_len != total_len
                    {
                        return Err(FragmentError::InvalidTotalLen {
                            total_len,
                            frag_total,
                        });
                    }
                } else {
                    if self.by_sender.len() >= MAX_GLOBAL_REASSEMBLIES {
                        return Ok(None);
                    }
                    self.by_sender.insert(
                        sender,
                        ActiveAssembly {
                            msg_id,
                            rf_kind,
                            priority,
                            frag_total,
                            total_len,
                            started_us: now_us,
                            received_mask: 0,
                            buf: vec![0u8; usize::from(total_len)],
                        },
                    );
                }

                let asm = self.by_sender.get_mut(&sender).unwrap();
                let bit = 1u16 << frag_idx;
                let offset = usize::from(frag_idx) * FRAG_CHUNK_LEN;
                asm.buf[offset..offset + chunk.len()].copy_from_slice(chunk);
                asm.received_mask |= bit;
                let full_mask = (1u16 << asm.frag_total) - 1;
                if asm.received_mask == full_mask {
                    let done = self.by_sender.remove(&sender).unwrap();
                    return Ok(Some(ReassembledCop {
                        sender,
                        priority: done.priority,
                        payload: done.buf,
                    }));
                }
                Ok(None)
            }
        }
    }
}
