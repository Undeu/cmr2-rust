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
        "common_sky.wgsl",
        include_str!("../shaders/common_sky.wgsl"),
    ),
    (
        "common_clouds.wgsl",
        include_str!("../shaders/common_clouds.wgsl"),
    ),
    (
        "common_shadows.wgsl",
        include_str!("../shaders/common_shadows.wgsl"),
    ),
    (
        "common_effects_lights.wgsl",
        include_str!("../shaders/common_effects_lights.wgsl"),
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

    #[test]
    fn all_wgsl_shaders_parse_and_validate_with_naga() {
        let shader_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/gfx/shaders");
        let mut entries: Vec<_> = std::fs::read_dir(&shader_dir)
            .expect("read src/gfx/shaders")
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|ext| ext == "wgsl"))
            .collect();
        entries.sort();

        let mut validated = 0usize;
        for path in entries {
            let name = path
                .file_name()
                .and_then(|n| n.to_str())
                .expect("utf-8 shader filename");
            // Skip partial include snippets (validated indirectly through every shader that includes them).
            if name.starts_with("common_") {
                continue;
            }
            let raw = std::fs::read_to_string(&path).expect("read wgsl source");
            let expanded = preprocess_wgsl(&raw);
            let module = wgpu::naga::front::wgsl::parse_str(&expanded)
                .unwrap_or_else(|err| panic!("Naga WGSL parse failed for {name}:\n{}", err.emit_to_string(&expanded)));
            let caps = if name == "scene3d_rt.wgsl" {
                wgpu::naga::valid::Capabilities::all()
            } else {
                wgpu::naga::valid::Capabilities::empty()
            };
            let mut validator = wgpu::naga::valid::Validator::new(
                wgpu::naga::valid::ValidationFlags::all(),
                caps,
            );
            validator
                .validate(&module)
                .unwrap_or_else(|err| panic!("Naga validation failed for {name}: {err:?}"));
            validated += 1;
        }
        assert!(validated >= 16, "expected at least 16 main shaders, validated {validated}");
    }
}
