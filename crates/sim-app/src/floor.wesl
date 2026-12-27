// The studio's floor: Bevy's standard material, and over it the machine's mirror image, drawn by a camera below the
// floor (`stage::Mirror`) and softened by taking the mean of a few places around each point.

import bevy_pbr::render::{
    forward_io::{FragmentOutput, VertexOutput},
    mesh_view_bindings::view,
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

// The backdrop's colour, into which the floor fades; and where: the middle's x and z, from how far out and to where.
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var<uniform> backdrop: vec4<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(104) var<uniform> pool: vec4<f32>;
// How much is mirrored looking straight down, and how far the places lie apart, as a share of the picture's height.
@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> mirror: vec4<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var picture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var picture_sampler: sampler;

// How far the floor is gone into the backdrop so far out: evenly over the picture's height, which shrinks as 1 / distance. By
// the distance itself all of it would lie in the last few pixels under the horizon and look like an edge.
fn faded(distance: f32) -> f32 {
    return smoothstep(0.0, 1.0, (1.0 - pool.z / max(distance, pool.z)) / (1.0 - pool.z / pool.w));
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var input = pbr_input_from_standard_material(in, is_front);
    var out: FragmentOutput;
    out.color = apply_pbr_lighting(input);
    let distance_to_centre = distance(in.world_position.xz, pool.xy);
    // No mirror samples outside the pool. The rough floor reflects a wider
    // cone at grazing angles than straight down.
    if mirror.x > 0.0 && distance_to_centre < pool.w {
        let flat_on = 1.0 - saturate(dot(input.N, input.V));
        let spread = mirror.y * (0.6 + flat_on);
        let at = (in.position.xy - view.viewport.xy) / view.viewport.zw;
        let aspect = view.viewport.w / view.viewport.z;
        var seen = vec4<f32>(0.0);
        // Sixteen places on a sunflower's spiral.
        for (var i = 0; i < 16; i += 1) {
            let turn = f32(i) * 2.399963;
            let away = sqrt((f32(i) + 0.5) / 16.0) * spread;
            let place = at + vec2<f32>(cos(turn) * aspect, sin(turn)) * away;
            // The camera below sees left and right swapped.
            let one = textureSampleLevel(picture, picture_sampler, vec2<f32>(1.0 - place.x, place.y), 0.0);
            // A glint far brighter than white would show as sixteen dots.
            seen += min(one, vec4<f32>(1.2, 1.2, 1.2, 1.0)) / 16.0;
        }
        // More the flatter it is looked at, as any smooth floor.
        let share = mirror.x + (1.0 - mirror.x) * pow(flat_on, 5.0);
        out.color = vec4<f32>(out.color.rgb * (1.0 - share * seen.a) + seen.rgb * share, out.color.a);
    }
    out.color = mix(out.color, backdrop, faded(distance_to_centre));
    out.color = main_pass_post_lighting_processing(input, out.color);
    return out;
}
