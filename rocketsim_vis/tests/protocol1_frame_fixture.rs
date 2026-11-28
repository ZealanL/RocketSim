//! Protocol 1 wire fixture from the 0.3 baseline.
//!
//! The fixture is the exact output of [`encode_sim`] for a mixed-preset
//! [`VisFrame`] from the pre-change checkout. The current encoder must
//! reproduce it byte for byte, and the current decoder must accept it.
//!
//! See `fixtures/PROTOCOL_1_FRAME.md` for the baseline revision and the
//! generation procedure.

mod support;

use rocketsim_vis::proto::{PROTOCOL_VERSION, SimMsg, decode_sim, encode_sim};
use support::{assert_representative_frame, representative_frame};

const FIXTURE: &[u8] = include_bytes!("fixtures/protocol1_frame_v1.bin");

#[test]
fn prechange_frame_fixture_has_stable_bytes() {
    let encoded = encode_sim(&SimMsg::Frame(representative_frame()));
    assert_eq!(
        encoded, FIXTURE,
        "the protocol 1 frame encoder must keep the 0.3 byte layout"
    );

    assert_eq!(
        u32::from_le_bytes(FIXTURE[..4].try_into().unwrap()) as usize,
        FIXTURE.len() - 4,
        "the length prefix must cover the version and payload"
    );
    assert_eq!(
        u32::from_le_bytes(FIXTURE[4..8].try_into().unwrap()),
        PROTOCOL_VERSION
    );
}

#[test]
fn prechange_frame_fixture_decodes_and_reencodes() {
    let (message, consumed) = decode_sim(FIXTURE)
        .expect("the fixture must decode")
        .expect("the fixture must contain one complete message");
    assert_eq!(consumed, FIXTURE.len());

    let SimMsg::Frame(frame) = message else {
        panic!("the fixture must contain a frame");
    };
    assert_representative_frame(&frame);
    assert_eq!(
        encode_sim(&SimMsg::Frame(frame)),
        FIXTURE,
        "a decoded 0.3 frame must re-encode to the same bytes"
    );
}
