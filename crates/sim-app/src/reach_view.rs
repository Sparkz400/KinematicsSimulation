//! The places the machine can take its tool to (`Model::reach`) as a see-through body in the 3D view, coloured as the
//! workspace map colours its slice.

use crate::marks::Annotation;
use crate::*;
use sim_app::facets;
use sim_app::insight::WorkspaceColour;
use sim_components::reach::Reach;
use std::sync::Arc;

/// How solid the body is drawn: the machine is seen through both its walls.
const SOLID: f32 = 0.2;

/// Of what the drawn body was made: the reach, its colouring and whether the colours are the distinct ones.
type Of = (Arc<Reach>, WorkspaceColour, bool);

pub fn draw(
    state: Res<State>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawn: Local<Option<(Entity, Of)>>,
) {
    let reach = (state.overlays.reach && !state.model.views.machine_hidden()).then(|| state.model.reach());
    let of = reach.flatten().flatten().map(|r| (r, state.model.inputs.workspace_by, state.panels.distinct));
    let same = match (&*drawn, &of) {
        (Some((_, a)), Some(b)) => Arc::ptr_eq(&a.0, &b.0) && (a.1, a.2) == (b.1, b.2),
        (None, None) => true,
        _ => false,
    };
    if same {
        return;
    }
    if let Some((entity, _)) = drawn.take() {
        commands.entity(entity).despawn();
    }
    let Some(of) = of else { return };
    let material = materials.add(StandardMaterial {
        base_color: Color::WHITE.with_alpha(SOLID),
        alpha_mode: AlphaMode::Blend,
        perceptual_roughness: 1.0,
        reflectance: 0.0,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    let look = (Mesh3d(meshes.add(mesh(&of.0, of.1))), MeshMaterial3d(material), NotShadowCaster, Annotation);
    *drawn = Some((commands.spawn(look).id(), of));
}

fn mesh(reach: &Reach, by: WorkspaceColour) -> Mesh {
    let corners = |t: &[u32; 3]| t.map(|i| to_bevy(reach.points[i as usize]));
    let triangles: Vec<[Vec3; 3]> = reach.triangles.iter().map(corners).collect();
    let normals = facets::normals(&triangles, facets::CREASE);
    let best = reach.acceleration.iter().copied().fold(0.0, f64::max);
    let color = |i: &u32| {
        let color = color(reach, by, best, *i as usize).to_linear();
        [color.red, color.green, color.blue, 1.0]
    };
    let colors: Vec<[f32; 4]> = reach.triangles.iter().flatten().map(color).collect();
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, triangles.concat())
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals.concat())
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
}

fn color(reach: &Reach, by: WorkspaceColour, best: f64, i: usize) -> Color {
    match (reach.condition.get(i), reach.acceleration.get(i)) {
        (Some(condition), Some(acceleration)) => {
            palette(ui::workspace_color(by, *condition, *acceleration, (reach.limit, best)))
        }
        // What moves its tool equally well everywhere has nothing to tell apart.
        _ => palette(ui::measured()),
    }
}
