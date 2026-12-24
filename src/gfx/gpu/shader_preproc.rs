//! Minimal WGSL `#include` preprocessor shared by all shaders.
//!
//! Supports directives of the form `// #include "common_pass_uniforms.wgsl"` on their own line.

const INCLUDES: &[(&str, &str)] = &[
    (
        "common_pass_uniforms.wgsl",
        include_str!("../shaders/common_pass_uniforms.wgsl"),
    ),
    (
        "common_draw_uniforms.wgsl",
        include_str!("../shaders/common_draw_uniforms.wgsl"),
    ),
    (
        "common_effects_preamble.wgsl",
        include_str!("../shaders/common_effects_preamble.wgsl"),
    ),
    (
        "common_vehicle_lights.wgsl",
        include_str!("../shaders/common_vehicle_lights.wgsl"),
    ),
];

pub(super) fn preprocess_wgsl(source: &str) -> String {
    let mut stack = Vec::new();
    expand(source, &mut stack)
}

fn expand(source: &str, stack: &mut Vec<String>) -> String {
    let mut out = String::with_capacity(source.len());
    for line in source.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("// #include ") {
            let name = rest.trim().trim_matches('"');
            assert!(
                !stack.iter().any(|s| s == name),
                "WGSL include cycle detected: {name} (stack: {stack:?})"
            );
            let snippet = INCLUDES
                .iter()
                .find(|(k, _)| *k == name)
                .map(|(_, v)| *v)
                .unwrap_or_else(|| panic!("Unknown WGSL include: {name}"));
            stack.push(name.to_string());
            out.push_str(&expand(snippet, stack));
            stack.pop();
            if !out.ends_with('\n') {
                out.push('\n');
            }
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preprocess_expands_common_uniforms() {
        let src = "// #include \"common_pass_uniforms.wgsl\"\n// #include \"common_draw_uniforms.wgsl\"\n// #include \"common_effects_preamble.wgsl\"\nfn main() {}\n";
        let expanded = preprocess_wgsl(src);
        assert!(expanded.contains("struct PassUniforms"));
        assert!(expanded.contains("shadow_params: vec4<f32>"));
        assert!(expanded.contains("struct DrawUniforms"));
        assert!(expanded.contains("ALPHA_FLAG_BROKEN_GLASS"));
        assert!(expanded.contains("fn apply_aerial_perspective"));
        assert!(expanded.contains("fn main() {}"));
    }

    #[test]
    #[should_panic(expected = "Unknown WGSL include")]
    fn preprocess_panics_on_unknown_include() {
        let _ = preprocess_wgsl("// #include \"does_not_exist.wgsl\"\n");
    }
}
