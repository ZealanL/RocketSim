# Protocol 1 frame fixture

`protocol1_frame_v1.bin` is the exact `encode_sim` output for one
`SimMsg::Frame` from the pre-change 0.3 checkout.

- Size: 2115 bytes.
- SHA-256: `00dbea5559b8dc107646e38ff995627e390b6449e4913cdbc20ce370dcf1d44d`.
- Protocol version: 1.
- Generation date: 2026-11-27.
- Source: revision `505e567c` plus the staged physics changes later included in
  `68dc6d24`. The fixture was generated before the 0.4 API edits.

## Content

The frame uses the Dropshot game mode. It contains:

- Three cars with the Octane, Dominus, and Psyclops presets.
- Non-default wheel contact, previous controls, boost cache, jump, flip, bump,
  and demo timer values.
- A moving ball with Heatseeker and Dropshot state and a deactivation timer.
- The full 34-pad boost layout with cooldowns and car membership.
- Damaged and broken Dropshot tiles.
- Two collision meshes in the scene metadata.
- A non-zero `debug_tick`.

## Generation

Use `representative_frame()` from `rocketsim_vis/tests/support/mod.rs` in a
copy of the 0.3 source. Call `encode_sim(&SimMsg::Frame(representative_frame()))`
to get the expected bytes. Call `decode_sim` on those bytes and check the
values with `assert_representative_frame`. Write the bytes to a separate
file. Do not update the fixture from the 0.4 encoder.

## Test

`rocketsim_vis/tests/protocol1_frame_fixture.rs` checks both directions:

- The current encoder must reproduce the fixture bytes.
- The current decoder must accept the bytes, report the expected values, and
  re-encode them to the same bytes.

Run it with:

```sh
cargo test --locked -p rocketsim_vis --test protocol1_frame_fixture
```
