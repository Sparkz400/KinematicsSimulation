// The section plane (`section`): Bevy's standard material on one side of a plane, nothing on the other. The faces the plane
// cuts through the parts are meshes of their own (`section::cap_parts`), drawn with this shader too: matt and hatched as
// on a drawing. Where a part has none, since its CAD mesh is not closed, the inside of its far wall is seen, as matt.
// The same file is the shader of the passes that draw depths alone (the lamps' shadows, the shade in corners).

import bevy_pbr::render::{
    mesh_bindings::mesh,
    mesh_view_bindings::view,
    pbr_bindings,
    pbr_functions,
    pbr_types,
};

@if(PREPASS_PIPELINE)
import bevy_pbr::{prepass::io::VertexOutput, render::pbr_prepass_functions};
@if(PREPASS_FRAGMENT)
import bevy_pbr::prepass::io::FragmentOutput;
@if(!PREPASS_PIPELINE)
import bevy_pbr::render::{forward_io::{FragmentOutput, VertexOutput}, pbr_fragment::pbr_input_from_standard_material};

@if(MATERIAL_OIT_ENABLED)
import bevy_core_pipeline::oit::draw::oit_draw;

// The plane's normal, towards the side taken away, and its distance from the origin along it.
@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> plane: vec4<f32>;
// How far apart the hatching's lines are on a cut face, in m; and 1 for a cut face, 0 for what is cut.
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var<uniform> hatch: vec4<f32>;

// Whether a point is on the side taken away. A cut face lies in the plane itself.
fn gone(at: vec3<f32>) -> bool {
    return hatch.y == 0.0 && dot(plane.xyz, at) > plane.w;
}

fn is_front_face(instance: u32, front: bool) -> bool {
    return pbr_functions::winding_corrected_front_facing(mesh[instance].flags, front);
}

fn both_sides() -> bool {
    return (pbr_bindings::material.flags & pbr_types::STANDARD_MATERIAL_FLAGS_DOUBLE_SIDED_BIT) != 0u;
}

// Depths alone.
@if(PREPASS_PIPELINE && !PREPASS_FRAGMENT)
@fragment
fn fragment(in: VertexOutput) {
    pbr_prepass_functions::prepass_sample_color_and_alpha_discard(in);
    if gone(in.world_position.xyz) {
        discard;
    }
}

@if(PREPASS_PIPELINE && PREPASS_FRAGMENT)
@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) front: bool) -> FragmentOutput {
    pbr_prepass_functions::prepass_sample_color_and_alpha_discard(in);
    if gone(in.world_position.xyz) {
        discard;
    }
    var out: FragmentOutput;
    @if(UNCLIPPED_DEPTH_ORTHO_EMULATION)
    out.frag_depth = in.unclipped_depth;
    @if(NORMAL_PREPASS) {
    let is_front = is_front_face(in.instance_index, front);
    var normal = pbr_functions::prepare_world_normal(in.world_normal, both_sides(), is_front);
    @if(VERTEX_UVS && VERTEX_TANGENTS && STANDARD_MATERIAL_NORMAL_MAP) {
    let uv = (pbr_bindings::material.uv_transform * vec3(in.uv, 1.0)).xy;
    let bump = textureSampleBias(pbr_bindings::normal_map_texture, pbr_bindings::normal_map_sampler, uv, view.mip_bias);
    normal = pbr_functions::apply_normal_mapping(
        pbr_bindings::material.flags,
        pbr_functions::calculate_tbn_mikktspace(normal, in.world_tangent),
        both_sides(),
        is_front,
        bump.rgb,
    );
    }
    if !is_front && !both_sides() {
        normal = plane.xyz;
    }
    out.normal = vec4(normal * 0.5 + vec3(0.5), 1.0);
    }
    return out;
}

@if(!PREPASS_PIPELINE)
@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) front: bool) -> FragmentOutput {
    var input = pbr_input_from_standard_material(in, front);
    input.material.base_color = pbr_functions::alpha_discard(
        input.material.flags,
        input.material.alpha_cutoff,
        input.material.base_color,
    );
    if gone(in.world_position.xyz) {
        discard;
    }
    if hatch.y != 0.0 || (!is_front_face(in.instance_index, front) && !both_sides()) {
        input.N = plane.xyz;
        input.world_normal = plane.xyz;
        input.clearcoat_N = plane.xyz;
        // Matt, as sawn; darker than the outside, on which the light plays.
        input.material.metallic = 0.0;
        input.material.clearcoat = 0.0;
        input.material.perceptual_roughness = 0.7;
        input.material.reflectance = vec3(0.3);
        let color = input.material.base_color.rgb * 0.65;
        // The lines of a drawing's section; fainter where they would be finer than the pixels.
        let at = in.world_position.xyz;
        let across = normalize(cross(plane.xyz, vec3(0.31, 0.77, 0.55)));
        let aslant = dot(at, normalize(across + cross(plane.xyz, across))) / hatch.x;
        let far = select(distance(at, view.world_position.xyz), 1.0, input.is_orthographic);
        let pixel = 2.0 * far / (view.clip_from_view[1][1] * view.viewport.w * hatch.x);
        let line = abs(fract(aslant) - 0.5);
        let ink = hatch.y * (1.0 - smoothstep(0.08 - pixel, 0.08 + pixel, line)) * (1.0 - smoothstep(0.2, 0.6, pixel));
        // Dark on a light part, light on a dark one.
        let dark = dot(color, vec3(0.2126, 0.7152, 0.0722)) > 0.05;
        input.material.base_color = vec4(mix(color, select(color * 3.0 + 0.05, color * 0.4, dark), ink),
            input.material.base_color.a);
    }
    var out: FragmentOutput;
    if (input.material.flags & pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u {
        out.color = pbr_functions::apply_pbr_lighting(input);
    } else {
        out.color = input.material.base_color;
    }
    out.color = pbr_functions::main_pass_post_lighting_processing(input, out.color);
    @if(MATERIAL_OIT_ENABLED) {
    let mode = input.material.flags & pbr_types::STANDARD_MATERIAL_FLAGS_ALPHA_MODE_RESERVED_BITS;
    if mode == pbr_types::STANDARD_MATERIAL_FLAGS_ALPHA_MODE_BLEND {
        oit_draw(in.position, vec4(out.color.rgb * out.color.a, out.color.a));
        discard;
    }
    }
    return out;
}
