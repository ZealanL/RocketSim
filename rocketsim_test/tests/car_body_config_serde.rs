//! Legacy `CarBodyConfig` JSON and preset identity.
//!
//! A 0.3 JSON file has only the eight geometry and handling fields. The new
//! decoder infers a preset from stock geometry when the file has no preset.
//! An explicit `null` preset stays custom. The new demo respawn height is
//! optional.

use rocketsim::{CarBodyConfig, CarBodyPreset};
use serde_json::{Value, json};

/// Serialize a config, then remove the fields that a 0.3 file does not have.
fn legacy_json(config: &CarBodyConfig) -> Value {
    let mut value = serde_json::to_value(config).expect("serialize config");
    let object = value.as_object_mut().expect("config object");
    object.remove("preset");
    object.remove("respawn_height_uu");
    value
}

#[test]
fn legacy_json_infers_each_stock_preset() {
    for config in [
        CarBodyConfig::OCTANE,
        CarBodyConfig::DOMINUS,
        CarBodyConfig::PLANK,
        CarBodyConfig::BREAKOUT,
        CarBodyConfig::HYBRID,
        CarBodyConfig::MERC,
        CarBodyConfig::PSYCLOPS,
    ] {
        let legacy = legacy_json(&config);
        let decoded: CarBodyConfig = serde_json::from_value(legacy).expect("legacy decode");
        assert_eq!(decoded, config);
        assert_eq!(decoded.preset(), config.preset());
    }
}

#[test]
fn explicit_null_preset_stays_custom() {
    let mut legacy = legacy_json(&CarBodyConfig::DOMINUS);
    legacy["preset"] = Value::Null;
    let config: CarBodyConfig = serde_json::from_value(legacy).expect("explicit null decode");
    assert_eq!(config.preset(), None);
    // The geometry from the file is unchanged.
    assert_eq!(config.hitbox_size(), CarBodyConfig::DOMINUS.hitbox_size());
}

#[test]
fn tuning_override_keeps_preset() {
    let tuned = CarBodyConfig::DOMINUS.with_dodge_deadzone(0.35);
    let value = serde_json::to_value(tuned).expect("serialize");
    assert_eq!(value["preset"], json!("Dominus"));

    let decoded: CarBodyConfig = serde_json::from_value(value).expect("decode");
    assert_eq!(decoded, tuned);
    assert_eq!(decoded.preset(), Some(CarBodyPreset::Dominus));
    assert_eq!(decoded.dodge_deadzone(), 0.35);

    // The 0.3.7 Dominus used the same curves as Octane. Preserve the
    // stored curves when the decoder infers the preset from geometry.
    let legacy = include_str!("fixtures/car_body_config_v03.json");
    let decoded: CarBodyConfig = serde_json::from_str(legacy).expect("legacy decode");
    let legacy_tuned = tuned
        .with_steer_angle_curve(*CarBodyConfig::OCTANE.steer_angle_curve())
        .with_powerslide_steer_angle_curve(*CarBodyConfig::OCTANE.powerslide_steer_angle_curve());
    assert_eq!(decoded, legacy_tuned);
}

#[test]
fn custom_config_and_respawn_height_round_trip() {
    let custom = CarBodyConfig::custom(
        CarBodyConfig::MERC.hitbox_size(),
        CarBodyConfig::MERC.hitbox_pos_offset(),
        CarBodyConfig::MERC.front_wheels(),
        CarBodyConfig::MERC.back_wheels(),
    )
    .with_respawn_height_uu(36.0);
    assert_eq!(custom.preset(), None);
    assert_eq!(custom.respawn_height_uu(), Some(36.0));

    let value = serde_json::to_value(custom).expect("serialize");
    assert_eq!(value["preset"], Value::Null);
    assert_eq!(value["respawn_height_uu"], json!(36.0));

    let decoded: CarBodyConfig = serde_json::from_value(value).expect("decode");
    assert_eq!(decoded, custom);
    // Explicit `null` must not infer Merc from the stock geometry.
    assert_eq!(decoded.preset(), None);
    assert_eq!(decoded.respawn_height_uu(), Some(36.0));
}
