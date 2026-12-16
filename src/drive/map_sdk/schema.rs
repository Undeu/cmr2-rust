use std::{fmt, fs::File, io::{self, BufReader}, path::Path};

use crate::gfx::{Vec3, vec3};
use serde::{Deserialize, Serialize};

use crate::Result;

/// Typed error enum at Map SDK (`stage.json` / manifest) I/O boundaries.
#[derive(Debug)]
#[allow(dead_code)]
pub(crate) enum MapSdkError {
    Io(io::Error),
    Json(serde_json::Error),
    InvalidManifest(String),
    ValidationFailed(String),
}

impl fmt::Display for MapSdkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "{err}"),
            Self::Json(err) => write!(f, "{err}"),
            Self::InvalidManifest(msg) | Self::ValidationFailed(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for MapSdkError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            Self::Json(err) => Some(err),
            _ => None,
        }
    }
}

impl From<io::Error> for MapSdkError {
    fn from(err: io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<serde_json::Error> for MapSdkError {
    fn from(err: serde_json::Error) -> Self {
        Self::Json(err)
    }
}

pub(super) const FILE: &str = "stage.json";
pub(super) const VERSION: u32 = 1;
pub(super) const MAX_EDGE: f32 = 128.0;

#[allow(dead_code)]
pub(super) const STAGE_SCHEMA_JSON: &str = include_str!("../../../maps/schemas/stage.schema.json");

// World metres, Y up, +Z forward. UVs use the image's top-left origin.
pub(crate) type Vertex = [f32; 5];

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Manifest {
    pub version: u32,
    pub id: String,
    pub name: String,
    pub start: [f32; 3],
    pub heading: f32,
    pub route: Vec<Node>,
    pub layers: Vec<Layer>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Node {
    pub position: [f32; 3],
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub split: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub call: Option<u32>,
}

#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Kind {
    Terrain,
    Scenery,
    Collision,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Layer {
    pub name: String,
    pub kind: Kind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub repeat: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub utility_pole: Option<String>,
    pub vertices: Vec<Vertex>,
}

pub(super) fn filename(value: &str) -> bool {
    !value.is_empty()
        && value
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.'))
        && value.as_bytes()[0].is_ascii_alphanumeric()
}

pub(super) fn read(folder: &Path) -> Result<Manifest> {
    let path = folder.join(FILE);
    let file = File::open(&path).map_err(|e| format!("{} : {e}", path.display()))?;
    let manifest = serde_json::from_reader(BufReader::new(file))
        .map_err(|e| format!("{} : {e}", path.display()))?;
    Ok(manifest)
}

pub(super) fn position(v: Vertex) -> Vec3 {
    vec3(v[0], v[1], v[2])
}

pub(super) fn valid_point(p: Vec3) -> bool {
    p.is_finite() && p.abs().max_element() < 100_000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;

    fn validate_against_schema(
        schema: &Value,
        value: &Value,
        path: &str,
    ) -> std::result::Result<(), String> {
        if let Some(expected) = schema.get("const")
            && value != expected
        {
            return Err(format!("{path}: expected const {expected}, got {value}"));
        }
        if let Some(variants) = schema.get("enum").and_then(Value::as_array)
            && !variants.contains(value)
        {
            return Err(format!("{path}: value {value} not in enum"));
        }
        if let Some(t) = schema.get("type").and_then(Value::as_str) {
            let ok = match t {
                "boolean" => value.is_boolean(),
                "integer" => {
                    value.is_i64()
                        || value.is_u64()
                        || value.as_f64().is_some_and(|n| n.fract() == 0.0)
                }
                "number" => value.is_number(),
                "string" => value.is_string(),
                "array" => value.is_array(),
                "object" => value.is_object(),
                _ => false,
            };
            if !ok {
                return Err(format!("{path}: type mismatch (expected {t})"));
            }
        }
        if let Some(n) = value.as_f64() {
            if let Some(min) = schema.get("minimum").and_then(Value::as_f64)
                && n < min
            {
                return Err(format!("{path}: {n} < minimum {min}"));
            }
            if let Some(max) = schema.get("maximum").and_then(Value::as_f64)
                && n > max
            {
                return Err(format!("{path}: {n} > maximum {max}"));
            }
        }
        if let Some(s) = value.as_str()
            && let Some(min_len) = schema.get("minLength").and_then(Value::as_u64)
            && (s.chars().count() as u64) < min_len
        {
            return Err(format!("{path}: shorter than minLength {min_len}"));
        }
        if let Some(arr) = value.as_array() {
            if let Some(min) = schema.get("minItems").and_then(Value::as_u64)
                && (arr.len() as u64) < min
            {
                return Err(format!("{path}: len {} < minItems {min}", arr.len()));
            }
            if let Some(max) = schema.get("maxItems").and_then(Value::as_u64)
                && (arr.len() as u64) > max
            {
                return Err(format!("{path}: len {} > maxItems {max}", arr.len()));
            }
            if let Some(item_schema) = schema.get("items") {
                for (i, item) in arr.iter().enumerate() {
                    validate_against_schema(item_schema, item, &format!("{path}[{i}]"))?;
                }
            }
        }
        if let Some(obj) = value.as_object() {
            if let Some(required) = schema.get("required").and_then(Value::as_array) {
                for req in required.iter().filter_map(Value::as_str) {
                    if !obj.contains_key(req) {
                        return Err(format!("{path}: missing required '{req}'"));
                    }
                }
            }
            let props = schema.get("properties").and_then(Value::as_object);
            let deny_unknown = schema.get("additionalProperties") == Some(&Value::Bool(false));
            for (k, v) in obj {
                if let Some(prop_schema) = props.and_then(|p| p.get(k)) {
                    validate_against_schema(prop_schema, v, &format!("{path}.{k}"))?;
                } else if deny_unknown {
                    return Err(format!("{path}: unknown field '{k}'"));
                }
            }
        }
        Ok(())
    }

    #[test]
    fn stage_schema_validates_minimal_example_and_rejects_invalid_docs() {
        let schema: Value = serde_json::from_str(STAGE_SCHEMA_JSON).expect("valid stage.schema.json");
        let (manifest, _) = super::super::loader::minimal_example().expect("minimal example");
        let doc = serde_json::to_value(&manifest).expect("serialize manifest");
        validate_against_schema(&schema, &doc, "stage").expect("minimal example must match schema");

        // Unknown top-level field
        let mut bad_extra = doc.clone();
        bad_extra
            .as_object_mut()
            .unwrap()
            .insert("unexpected".into(), Value::Bool(true));
        assert!(validate_against_schema(&schema, &bad_extra, "bad_extra").is_err());

        // Wrong version
        let mut bad_ver = doc.clone();
        bad_ver["version"] = serde_json::json!(2);
        assert!(validate_against_schema(&schema, &bad_ver, "bad_ver").is_err());

        // Invalid layer kind
        let mut bad_kind = doc.clone();
        bad_kind["layers"][0]["kind"] = serde_json::json!("water");
        assert!(validate_against_schema(&schema, &bad_kind, "bad_kind").is_err());

        // Route too short (< 3 nodes)
        let mut bad_route = doc.clone();
        bad_route["route"] = serde_json::json!([
            {"position": [0.0, 0.0, 0.0]},
            {"position": [0.0, 0.0, 10.0], "split": true}
        ]);
        assert!(validate_against_schema(&schema, &bad_route, "bad_route").is_err());
    }
}
