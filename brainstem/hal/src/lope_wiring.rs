//! V67 board routes. Logical joints always use leg-local IDs (hip=1, thigh=2,
//! calf=3). Only the physical SocketCAN boundary knows about shared CAN6.
use crate::robostride::RawCanFrame;
use anyhow::{bail, Context, Result};
use doso_core::LegId;
use std::path::Path;

pub const SPI_BY_LEG: [&str; 4] = ["spi1.1", "spi1.1", "spi4.0", "spi4.1"];

/// FDs are owned by FR (CAN6), RR (CAN2) and RL (CAN3). FL has no FD.
pub fn bus_owner(leg: LegId) -> LegId {
    if leg == LegId::Fl {
        LegId::Fr
    } else {
        leg
    }
}

/// Host-to-motor destination is bits 0..7. Torque is in bits 8..23 for
/// control frames and must be preserved, as must the entire data payload.
pub fn tx(leg: LegId, raw: RawCanFrame) -> Option<(LegId, RawCanFrame)> {
    let local = raw.id as u8;
    if !(1..=3).contains(&local) {
        return None;
    }
    let wire = if leg == LegId::Fl { local + 3 } else { local };
    Some((
        bus_owner(leg),
        RawCanFrame {
            id: (raw.id & !0xff) | u32::from(wire),
            ..raw
        },
    ))
}

/// Motor-to-host source is bits 8..15; leave status, errors and host intact.
pub fn rx(owner: LegId, raw: RawCanFrame) -> Option<(LegId, RawCanFrame)> {
    let wire = (raw.id >> 8) as u8;
    let (leg, local) = match (owner, wire) {
        (LegId::Fr, 4..=6) => (LegId::Fl, wire - 3),
        (LegId::Fr | LegId::Rr | LegId::Rl, 1..=3) => (owner, wire),
        _ => return None,
    };
    Some((
        leg,
        RawCanFrame {
            id: (raw.id & !0xff00) | (u32::from(local) << 8),
            ..raw
        },
    ))
}

/// Resolve only the three permitted SPI devices. A Linux canN name can change
/// on reboot; it must never be taken from the board connector number.
pub fn resolve_spi_names(requested: [&str; 4], root: &Path) -> Result<[String; 4]> {
    if requested != SPI_BY_LEG {
        bail!("V67 requires DOSO_CAN_IFACES=spi1.1,spi1.1,spi4.0,spi4.1 (FR,FL,RR,RL); CAN1 is disabled");
    }
    let mut out: [String; 4] = Default::default();
    for owner in [LegId::Fr, LegId::Rr, LegId::Rl] {
        let i = owner as usize;
        let net = root.join(SPI_BY_LEG[i]).join("net");
        let entries = std::fs::read_dir(&net)
            .with_context(|| format!("enumerate permitted V67 interfaces in {}", net.display()))?
            .collect::<std::io::Result<Vec<_>>>()?;
        if entries.len() != 1 {
            bail!("expected one network interface in {}", net.display());
        }
        let name = entries[0]
            .file_name()
            .into_string()
            .map_err(|_| anyhow::anyhow!("invalid interface name"))?;
        if name.is_empty() || name.len() > 15 || out.contains(&name) {
            bail!(
                "invalid or ambiguous SocketCAN interface {name} in {}",
                net.display()
            );
        }
        out[i] = name;
    }
    out[LegId::Fl as usize] = out[LegId::Fr as usize].clone();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn resolves_only_three_permitted_spi_devices_and_rejects_ambiguity() {
        let root = std::env::temp_dir().join(format!(
            "doso-routes-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        for (spi, name) in [("spi1.1", "can8"), ("spi4.0", "can9"), ("spi4.1", "can0")] {
            std::fs::create_dir_all(root.join(spi).join("net").join(name)).unwrap();
        }
        assert_eq!(
            resolve_spi_names(SPI_BY_LEG, &root).unwrap(),
            ["can8", "can8", "can9", "can0"]
        );
        assert!(resolve_spi_names(["spi1.1", "spi1.0", "spi4.0", "spi4.1"], &root).is_err());
        std::fs::create_dir(root.join("spi1.1/net/can7")).unwrap();
        assert!(resolve_spi_names(SPI_BY_LEG, &root).is_err());
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn shared_front_demultiplexes_all_twelve_destinations_and_preserves_frames() {
        let mut endpoints = std::collections::HashSet::new();
        for leg in LegId::ALL {
            for id in 1..=3 {
                for mode in [1, 3, 4, 17, 18, 24] {
                    let cmd = RawCanFrame {
                        id: (mode << 24) | 0x51a500 | id,
                        data: [7; 8],
                    };
                    let (owner, wire) = tx(leg, cmd).unwrap();
                    assert_eq!(wire.id & !0xff, cmd.id & !0xff);
                    assert_eq!(wire.data, cmd.data);
                    let dest = wire.id & 0xff;
                    if mode == 1 {
                        assert!(endpoints.insert((owner as usize, dest)));
                    }
                    let reply = RawCanFrame {
                        id: (2 << 24) | 0xc30000 | (dest << 8) | 0xfd,
                        data: [3; 8],
                    };
                    let (decoded_leg, local) = rx(owner, reply).unwrap();
                    assert_eq!(decoded_leg, leg);
                    assert_eq!(local.id, (reply.id & !0xff00) | (id << 8));
                    assert_eq!(local.data, reply.data);
                }
            }
        }
        assert_eq!(endpoints.len(), 12);
        assert!(rx(
            LegId::Rr,
            RawCanFrame {
                id: 0x020006fd,
                data: [0; 8]
            }
        )
        .is_none());
        assert!(rx(
            LegId::Fl,
            RawCanFrame {
                id: 0x020001fd,
                data: [0; 8]
            }
        )
        .is_none());
        assert!(tx(
            LegId::Fl,
            RawCanFrame {
                id: 0x01000004,
                data: [0; 8]
            }
        )
        .is_none());
    }
}
