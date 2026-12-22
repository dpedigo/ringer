//! H.265 (HEVC) parameter sets, UniFi codec-id-8 FLV framing, and the
//! Protect feature flags / video reply that advertise the codec.

mod common;

use common::flv_tags;
use ringer::camera::Capabilities;
use ringer::media::hevc::{self, ParameterSets};
use ringer::media::xflv::Muxer;
use ringer::protect::hello::{feature_flags, hello_payload, Device};
use ringer::protect::video::Video;
use serde_json::json;
use std::collections::HashMap;

const TAG_OPUS: u8 = 0x0A;
const TAG_VIDEO: u8 = 0x09;
const TAG_SCRIPT: u8 = 0x12;

fn sample_sets() -> ParameterSets {
    // NAL header bytes: VPS type 32, SPS type 33, PPS type 34.
    let vps = vec![0x40, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x01, 0x60, 0x00];
    let mut sps = vec![0x42, 0x01, 0x01, 0x01, 0x60];
    sps.extend_from_slice(&[0u8; 16]);
    let pps = vec![0x44, 0x01, 0xc1, 0x72, 0xb4, 0x62, 0x40];
    ParameterSets::new(&vps, &sps, &pps)
}

#[test]
fn unifi_config_shape() {
    let sets = sample_sets();
    assert!(sets.complete());
    // The real camera's config tag is not hvcC: 0x68 0x01 then bare u16
    // length-prefixed VPS, SPS and PPS.
    let cfg = sets.unifi_config().expect("UniFi config");
    assert_eq!(&cfg[..2], &[0x68, 0x01]);
    let mut pos = 2;
    for want in [
        sets.vps.as_deref().unwrap(),
        sets.sps.as_deref().unwrap(),
        sets.pps.as_deref().unwrap(),
    ] {
        let len = u16::from_be_bytes([cfg[pos], cfg[pos + 1]]) as usize;
        pos += 2;
        assert_eq!(&cfg[pos..pos + len], want);
        pos += len;
    }
    assert_eq!(pos, cfg.len());
}

#[test]
fn nal_types_irap_and_length_prefixed_framing() {
    for (typ, name) in [(32, "VPS"), (33, "SPS"), (34, "PPS"), (35, "AUD")] {
        let nal = [typ << 1, 0x01, 0xaa];
        assert_eq!(hevc::nal_type(&nal), Some(typ), "{name}");
    }
    for typ in 16u8..=21 {
        let nal = [typ << 1, 0x01, 0xbb];
        assert!(hevc::is_irap(&nal), "IRAP {typ}");
    }
    for typ in [0u8, 1, 15, 22, 23, 32, 33, 34] {
        assert!(!hevc::is_irap(&[typ << 1, 0x01]));
    }
    let vps = [32u8 << 1, 0x01, 0x0c];
    let idr = [19u8 << 1, 0x01, 0xaf, 0x08];
    let mut au = Vec::new();
    au.extend_from_slice(&(vps.len() as u32).to_be_bytes());
    au.extend_from_slice(&vps);
    au.extend_from_slice(&(idr.len() as u32).to_be_bytes());
    au.extend_from_slice(&idr);
    let units = hevc::split_length_prefixed(&au, 4);
    assert_eq!(units, vec![&vps[..], &idr[..]]);
    assert!(hevc::au_has_irap(&au, 4));
    let trail = [1u8 << 1, 0x01, 0x9a];
    let mut non_key = Vec::new();
    non_key.extend_from_slice(&(trail.len() as u32).to_be_bytes());
    non_key.extend_from_slice(&trail);
    assert!(!hevc::au_has_irap(&non_key, 4));
    let mut sets = ParameterSets::default();
    assert!(sets.set(&vps));
    assert!(!sets.set(&vps), "unchanged");
    assert!(!sets.set(&idr), "not a parameter set");
    assert_eq!(sets.vps.as_deref(), Some(&vps[..]));
    assert!(!sets.complete());
}

#[test]
fn muxer_emits_unifi_hevc_config_and_frames() {
    let sets = sample_sets();
    let mut m = Muxer::new();
    let hdr = m.hevc_sequence_header(&sets);
    let ts = flv_tags(&hdr);
    assert!(ts.iter().any(|(k, _)| *k == TAG_OPUS), "Opus header");
    let cfg = ts
        .iter()
        .find(|(k, b)| *k == TAG_VIDEO && b[0] == 0x68)
        .map(|(_, b)| b)
        .expect("HEVC sequence header tag");
    assert_eq!(&cfg[..2], &[0x68, 0x01]);
    assert_eq!(&cfg[2..], &sets.unifi_config().unwrap()[2..]);

    // A keyframe with parameter sets and AUD in band, plus an IDR slice (19).
    // Pass keyframe=false: the IRAP NAL must still mark it as a keyframe.
    let vps = sets.vps.clone().unwrap();
    let sps = sets.sps.clone().unwrap();
    let pps = sets.pps.clone().unwrap();
    let aud = [0x46u8, 0x01, 0x50];
    let idr = [0x26u8, 0x01, 0xaf, 0x08, 0x80];
    let mut au = Vec::new();
    for nal in [&vps[..], &sps[..], &pps[..], &aud[..], &idr[..]] {
        au.extend_from_slice(&(nal.len() as u32).to_be_bytes());
        au.extend_from_slice(nal);
    }
    let out = m.feed_hevc_access_unit(&au, 0, false);
    let ts = flv_tags(&out);
    assert_eq!(
        ts.iter().filter(|(k, _)| *k == TAG_SCRIPT).count(),
        2,
        "keyframe gets onMpma + onClockSync"
    );
    let body = &ts.last().unwrap().1;
    assert_eq!(&body[..5], &[0x18, 1, 0, 0, 0], "key frame, codec 8");
    let units = hevc::split_length_prefixed(&body[5..], 4);
    assert_eq!(units, vec![&idr[..]], "VPS/SPS/PPS/AUD stripped");
    assert_eq!(m.stats.keyframes, 1);

    // An inter frame (Trail N, type 1) is frame type 2, no sync tags.
    let trail = [0x02u8, 0x01, 0x9a];
    let mut p = Vec::new();
    p.extend_from_slice(&(trail.len() as u32).to_be_bytes());
    p.extend_from_slice(&trail);
    let out = m.feed_hevc_access_unit(&p, 66, false);
    let ts = flv_tags(&out);
    assert!(!ts.iter().any(|(k, _)| *k == TAG_SCRIPT));
    let body = &ts.last().unwrap().1;
    assert_eq!(&body[..5], &[0x28, 1, 0, 0, 0], "inter frame, codec 8");
    assert_eq!(hevc::split_length_prefixed(&body[5..], 4), vec![&trail[..]]);
    assert_eq!(m.stats.keyframes, 1);

    // An IRAP type 21 (CRA) with keyframe=false also counts as a keyframe.
    let cra = [0x2au8, 0x01, 0xaf];
    let mut c = Vec::new();
    c.extend_from_slice(&(cra.len() as u32).to_be_bytes());
    c.extend_from_slice(&cra);
    let out = m.feed_hevc_access_unit(&c, 132, false);
    assert_eq!(m.stats.keyframes, 2);
    let ts = flv_tags(&out);
    assert_eq!(ts.last().unwrap().1[0], 0x18);
}

#[test]
fn feature_flags_and_video_reply_advertise_h265() {
    let dev = Device {
        mac: "AABBCCDDEEFF".into(),
        name: "cam".into(),
        model: "UVC G5 Pro".into(),
        sysid: "0xa598".into(),
        platform: "sav837gw".into(),
        fw_version: "5.5.51".into(),
        fw_build: "5.5.51".into(),
        doorbell: false,
        host: None,
        token: None,
        ip: None,
        talkback_port: None,
        adopt_port: 443,
        discovery_port: 10001,
    };
    let caps = Capabilities::default();
    assert_eq!(caps.main_codec, "h264");
    let flags = feature_flags(&dev, &caps);
    assert_eq!(flags["videoCodecs"], json!(["h264"]));
    let hello = hello_payload(&dev, &caps);
    assert_eq!(hello["features"]["videoCodecs"], json!(["h264"]));

    let h265_caps = Capabilities {
        main_codec: "h265",
        ..Capabilities::default()
    };
    let flags = feature_flags(&dev, &h265_caps);
    assert_eq!(flags["videoCodecs"], json!(["h264", "h265"]));
    let hello = hello_payload(&dev, &h265_caps);
    assert_eq!(hello["features"]["videoCodecs"], json!(["h264", "h265"]));

    let video = Video::default();
    let payload = video.video_payload(&HashMap::new(), 100);
    assert_eq!(payload["video"]["videoCodec"], "h264");
    assert_eq!(payload["video"]["video1"]["type"], "h264");
    video.set_codec("video1", "h265");
    // Protect asking for h264 does not change the reply: it reports h265.
    video.apply_video_settings("video1", &json!({"type": "h264"}));
    let payload = video.video_payload(&HashMap::new(), 100);
    assert_eq!(payload["video"]["videoCodec"], "h265");
    assert_eq!(payload["video"]["video1"]["type"], "h265");
    assert_eq!(payload["video"]["video1"]["codec"], "h265");
    assert_eq!(payload["video"]["video2"]["type"], "h264");
}
