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

## Test

`rocketsim_vis/tests/protocol1_frame_fixture.rs` decodes the fixture, checks
selected field values, and re-encodes the frame to the same bytes. It checks the
recorded car geometry, not the current car presets. A physics change can alter
a preset without changing the wire layout. Do not regenerate this fixture from
the current presets.

Run it with:

```sh
cargo test --locked -p rocketsim_vis --test protocol1_frame_fixture
```
