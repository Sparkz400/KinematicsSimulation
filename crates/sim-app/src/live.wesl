// The live ray-traced picture made smooth: what `bevy_solari` traces is a few paths a pixel, and so grainy. The light that
// falls on each place is averaged over the last pictures where the place was seen in them (its motion vector says where),
// then over its neighbours on the same face, further out each time and less where the light itself changes (after Schied et
// al., "Spatiotemporal Variance-Guided Filtering", High-Performance Graphics 2017). The colour of the part is taken out
// first and put back at the end, so that no pattern of it is smeared.

import bevy_pbr::deferred::types::unpack_24bit_normal;
import bevy_render::utils::octahedral_decode;
import bevy_render::view::View;

// Round where the floor fades (x, z, from, to), into what, and the floor's height and whether what was kept is of no use.
struct Room { pool: vec4<f32>, backdrop: vec4<f32>, floor: vec4<f32> }

@group(0) @binding(0) var<uniform> view: View;
@group(0) @binding(1) var faces: texture_2d<u32>;
@group(0) @binding(2) var depth: texture_depth_2d;
@group(0) @binding(3) var motion: texture_2d<f32>;
@group(0) @binding(4) var<uniform> room: Room;

@if(GATHER) {
@group(1) @binding(0) var picture: texture_storage_2d<rgba16float, read_write>;
// Light and its variance; its mean brightness, that squared's, and of how many pictures; the way out of the face and how far.
@group(1) @binding(1) var old_light: texture_2d<f32>;
@group(1) @binding(2) var old_kept: texture_2d<f32>;
@group(1) @binding(3) var old_place: texture_2d<f32>;
@group(1) @binding(4) var light: texture_storage_2d<rgba16float, write>;
@group(1) @binding(5) var kept: texture_storage_2d<rgba16float, write>;
@group(1) @binding(6) var place: texture_storage_2d<rgba16float, write>;
}
@if(!GATHER) {
@group(1) @binding(0) var from_light: texture_2d<f32>;
@group(1) @binding(1) var to_light: texture_storage_2d<rgba16float, read_write>;
}

// A picture kept counts for so many at most: more is smoother, and slower to follow a shadow.
const MOST = 20.0;

fn bright(c: vec3<f32>) -> f32 { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
fn size() -> vec2<i32> { return vec2<i32>(view.main_pass_viewport.zw); }
fn within(p: vec2<i32>) -> bool { return all(p >= vec2(0)) && all(p < size()); }

fn traced(p: vec2<i32>) -> bool {
    return textureLoad(depth, p, 0) > 0.0 && any(textureLoad(faces, p, 0) != vec4(0u));
}
// The part's colour, and what every surface mirrors besides.
fn colour(p: vec2<i32>) -> vec3<f32> {
    let base = unpack4x8unorm(textureLoad(faces, p, 0).r).rgb;
    return pow(base, vec3(2.2)) + 0.01;
}
fn way_out(p: vec2<i32>) -> vec3<f32> {
    return octahedral_decode(unpack_24bit_normal(textureLoad(faces, p, 0).a));
}
fn spot(p: vec2<i32>) -> vec3<f32> {
    let at = (vec2<f32>(p) + 0.5) / view.main_pass_viewport.zw;
    let there = view.world_from_clip * vec4((at - 0.5) * vec2(2.0, -2.0), textureLoad(depth, p, 0), 1.0);
    return there.xyz / there.w;
}

@if(GATHER)
fn new_light(p: vec2<i32>) -> vec3<f32> {
    let light = max(textureLoad(picture, p).rgb, vec3(0.0)) / colour(p);
    // One path that met a lamp by chance does not make a dot that stays.
    return light * min(1.0, 200.0 / max(bright(light), 1e-6));
}

@if(GATHER)
@compute @workgroup_size(8, 8, 1)
fn gather(@builtin(global_invocation_id) id: vec3<u32>) {
    let p = vec2<i32>(id.xy);
    if !within(p) { return; }
    if !traced(p) {
        textureStore(light, p, vec4(0.0));
        textureStore(kept, p, vec4(0.0));
        textureStore(place, p, vec4(0.0));
        return;
    }
    let now = new_light(p);
    let normal = way_out(p);
    let here = spot(p);
    let away = distance(here, view.world_position);

    // How bright the light is around here in this picture alone, and how much it varies.
    var mean = vec3(0.0);
    var square = vec3(0.0);
    var count = 0.0;
    for (var y = -2; y <= 2; y += 1) {
        for (var x = -2; x <= 2; x += 1) {
            let q = p + vec2(x, y);
            if !within(q) || !traced(q) || dot(way_out(q), normal) < 0.9 { continue; }
            let c = new_light(q);
            mean += c;
            square += c * c;
            count += 1.0;
        }
    }
    mean /= count;
    let spread = sqrt(max(square / count - mean * mean, vec3(0.0)));

    // What the four pixels nearest to where this place was have kept of it.
    let was = vec2<f32>(id.xy) - textureLoad(motion, p, 0).xy * view.main_pass_viewport.zw;
    let corner = vec2<i32>(floor(was));
    let share = fract(was);
    var old = vec3(0.0);
    var known = vec3(0.0);
    var weight = 0.0;
    for (var k = 0; k < 4; k += 1) {
        let step = vec2(k & 1, k >> 1);
        let q = corner + step;
        if !within(q) || room.floor.y > 0.0 { continue; }
        let there = textureLoad(old_place, q, 0);
        if there.w <= 0.0 || dot(there.xyz, normal) < 0.9 || abs(there.w - away) > 0.03 * away { continue; }
        let near = mix(1.0 - share, share, vec2<f32>(step));
        let w = near.x * near.y;
        old += w * textureLoad(old_light, q, 0).rgb;
        known += w * textureLoad(old_kept, q, 0).xyz;
        weight += w;
    }
    let l = bright(now);
    var out = now;
    var moments = vec3(l, l * l, 1.0);
    if weight > 0.01 {
        old /= weight;
        known /= weight;
        // A shadow that went on leaves no trail: what was kept is held within what this picture has around here.
        old = clamp(old, mean - 1.5 * spread, mean + 1.5 * spread);
        let pictures = min(known.z + 1.0, MOST);
        out = mix(old, now, 1.0 / pictures);
        moments = vec3(mix(known.xy, vec2(l, l * l), max(1.0 / pictures, 0.1)), pictures);
    }
    var variance = max(moments.y - moments.x * moments.x, 0.0);
    if moments.z < 4.0 {
        let around = bright(spread);
        variance = max(variance, around * around);
    }
    textureStore(light, p, vec4(out, variance / moments.z));
    textureStore(kept, p, vec4(moments, 0.0));
    textureStore(place, p, vec4(normal, away));
}

@if(SMOOTH)
@compute @workgroup_size(8, 8, 1)
fn smooth_out(@builtin(global_invocation_id) id: vec3<u32>) {
    let p = vec2<i32>(id.xy);
    if !within(p) { return; }
    let own = textureLoad(from_light, p, 0);
    if !traced(p) {
        textureStore(to_light, p, own);
        return;
    }
    let normal = way_out(p);
    let here = spot(p);
    let away = distance(here, view.world_position);
    let l = bright(own.rgb);
    let noise = 3.0 * sqrt(own.a) + 0.01 * l + 1e-4;
    var sum = own.rgb;
    var variance = own.a;
    var weight = 1.0;
    let apart = i32(constants::APART);
    for (var y = -1; y <= 1; y += 1) {
        for (var x = -1; x <= 1; x += 1) {
            let q = p + vec2(x, y) * apart;
            if (x == 0 && y == 0) || !within(q) || !traced(q) { continue; }
            let c = textureLoad(from_light, q, 0);
            // On the same face: as far out as this one along its way out, and turned the same way.
            let off = abs(dot(normal, spot(q) - here)) / (0.002 * away);
            let turned = pow(saturate(dot(normal, way_out(q))), 128.0);
            let near = select(0.25, 0.5, x == 0 || y == 0);
            let w = near * turned * exp(-off - abs(bright(c.rgb) - l) / noise);
            sum += w * c.rgb;
            variance += w * w * c.a;
            weight += w;
        }
    }
    textureStore(to_light, p, vec4(sum / weight, variance / (weight * weight)));
}

@if(FINISH)
@compute @workgroup_size(8, 8, 1)
fn finish(@builtin(global_invocation_id) id: vec3<u32>) {
    let p = vec2<i32>(id.xy);
    if !within(p) || !traced(p) { return; }
    var out = textureLoad(from_light, p, 0).rgb * colour(p);
    // The floor fades into the background, as `floor.wesl` has it.
    let here = spot(p);
    if room.floor.z > 0.0 && abs(here.y - room.floor.x) < 0.002 + 0.0005 * distance(here, view.world_position) {
        // As `floor.wesl` has it.
        let away = max(distance(here.xz, room.pool.xy), room.pool.z);
        let gone = (1.0 - room.pool.z / away) / (1.0 - room.pool.z / room.pool.w);
        out = mix(out, room.backdrop.rgb, smoothstep(0.0, 1.0, gone));
    }
    textureStore(to_light, p, vec4(out, 1.0));
}
