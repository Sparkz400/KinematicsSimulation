//! End-to-end GPU experiment for the stress view. The sizing calculation
//! stays on the CPU in double precision. Include the copy and the wait.
use super::*;
use bevy::render::render_resource::*;
use bevy::render::renderer::RenderQueue;
use std::time::Instant;

#[test]
#[ignore = "requires a compute-capable graphics adapter"]
fn stress_field_against_the_cpu() {
    let studio = Studio::of(Model::new(MACHINES[0], "en"), false);
    let world = studio.0.world();
    let card = world.resource::<RenderDevice>();
    let queue = world.resource::<RenderQueue>();
    let device = card.wgpu_device();
    let shader = card.create_and_validate_shader_module(ShaderModuleDescriptor {
        label: Some("stress field"),
        source: ShaderSource::Wgsl(
            r#"
@group(0) @binding(0) var<storage, read> section: array<vec4<f32>, 2>;
@group(0) @binding(1) var<storage, read_write> result: array<f32>;
@compute @workgroup_size(8,8)
fn main(@builtin(global_invocation_id) id: vec3<u32>){
    let n=u32(sqrt(f32(arrayLength(&result))));
    let xi=f32(id.x)/f32(n-1u);
    let y=2.*f32(id.y)/f32(n-1u)-1.;
    let s=mix(section[0],section[1],xi);
    let normal=s.x+y*s.y;
    let shear=y*s.w;
    result[id.y*n+id.x]=sqrt(normal*normal+3.*shear*shear);
}
"#
            .into(),
        ),
    });
    let pipeline = device.create_compute_pipeline(&RawComputePipelineDescriptor {
        label: Some("stress"),
        layout: None,
        module: &shader,
        entry_point: Some("main"),
        compilation_options: default(),
        cache: None,
    });
    let section =
        sim_core::scene::Stress { size: [0.1; 2], round: false, ends: [[0., 60., -10., 30.], [20., 20., 10., 30.]] };
    let bytes: Vec<_> = section.ends.into_iter().flatten().flat_map(|x| (x as f32).to_ne_bytes()).collect();
    let input = card.create_buffer_with_data(&BufferInitDescriptor {
        label: None,
        contents: &bytes,
        usage: BufferUsages::STORAGE,
    });
    for n in [64usize, 512, 1024] {
        let size = (n * n * 4) as u64;
        let buffer =
            |usage| device.create_buffer(&BufferDescriptor { label: None, size, usage, mapped_at_creation: false });
        let out = buffer(BufferUsages::STORAGE | BufferUsages::COPY_SRC);
        let stage = buffer(BufferUsages::MAP_READ | BufferUsages::COPY_DST);
        let group = device.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                BindGroupEntry { binding: 0, resource: input.as_entire_binding() },
                BindGroupEntry { binding: 1, resource: out.as_entire_binding() },
            ],
        });
        let mut cpu = vec![];
        let mut gpu = vec![];
        let mut worst = 0_f64;
        for _ in 0..9 {
            let at = Instant::now();
            let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
            {
                let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor::default());
                pass.set_pipeline(&pipeline);
                pass.set_bind_group(0, &group, &[]);
                pass.dispatch_workgroups((n / 8) as u32, (n / 8) as u32, 1);
            }
            encoder.copy_buffer_to_buffer(&out, 0, &stage, 0, size);
            queue.submit([encoder.finish()]);
            let slice = stage.slice(..);
            slice.map_async(MapMode::Read, |r| r.unwrap());
            card.poll(PollType::wait_indefinitely()).unwrap();
            let mapped = slice.get_mapped_range().unwrap();
            let values = mapped.as_chunks::<4>().0.iter().map(|b| f32::from_ne_bytes(*b)).collect::<Vec<_>>();
            drop(mapped);
            stage.unmap();
            gpu.push(at.elapsed());
            let start = Instant::now();
            let den = (n - 1) as f64;
            let reference = (0..n * n)
                .map(|i| section.at((i % n) as f64 / den, 2. * (i / n) as f64 / den - 1., 0.))
                .collect::<Vec<_>>();
            cpu.push(start.elapsed());
            assert_eq!(values.len(), reference.len());
            for (x, y) in values.iter().zip(reference) {
                assert!(x.is_finite());
                worst = worst.max((f64::from(*x) - y).abs());
            }
        }
        // At xi=0.5 and y=1 the normal stress is 50 Pa and shear 30 Pa.
        // 8e-5 Pa allows ~10 f32 ulps at the scale of this test.
        assert!((section.at(0.5, 1., 0.) - 5200_f64.sqrt()).abs() < 1e-12);
        assert!(worst < 8e-5, "{worst}");
        cpu.sort();
        gpu.sort();
        println!(
            "stress grid {n} x {n}, median CPU {:?}, GPU with readback {:?}, max error {worst:.3e} Pa",
            cpu[4], gpu[4]
        );
    }
}
