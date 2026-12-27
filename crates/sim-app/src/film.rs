//! Films of the machine's motion: which moment each picture shows, many pictures' light added up to one, and the file. The
//! file is made by the user's own ffmpeg, which is looked for and never shipped, or is a folder of numbered PNG pictures,
//! which needs none.

use crate::model::Message;
use bevy::math::Vec4;
use sim_components::analysis::{Progress, threads};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::OnceLock;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::mpsc::sync_channel;

/// What a film shows and how fast.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Timing {
    /// The simulated time it starts at, from the start of the motion, and how much of it is shown, s.
    pub start: f64,
    pub length: f64,
    /// Simulated seconds per second of film: 0.1 is ten times slower than it is.
    pub speed: f64,
    pub fps: u32,
    /// So many moments are drawn for each picture and averaged, spread over the share `open` of the time to the next.
    pub samples: usize,
    pub open: f64,
}

impl Timing {
    pub fn frames(&self) -> usize {
        ((self.length / self.speed * f64::from(self.fps)).round() as usize).max(1)
    }

    /// The simulated time of a picture's sample. A picture is of the time from its own on.
    pub fn time(&self, frame: usize, sample: usize) -> f64 {
        let within = (sample as f64 + 0.5) / self.samples as f64 * self.open;
        self.start + (frame as f64 + within) * self.speed / f64::from(self.fps)
    }
}

/// The light of many pictures added up, as a camera's film does while its shutter is open: their values are taken out of
/// the screen's own scale first, in which a half is not half the light. As large as one picture, however many there are.
pub struct Exposure {
    size: [u32; 2],
    /// Per pixel red, green and blue as they cover it, and how much of it is covered.
    sum: Vec<Vec4>,
    pub taken: usize,
}

impl Exposure {
    pub fn new(size: [u32; 2]) -> Self {
        Self { size, sum: Vec::new(), taken: 0 }
    }

    pub fn size(&self) -> [u32; 2] {
        self.size
    }

    /// A single opaque sample is already encoded. Reuse its allocation
    /// and discard GPU row padding in place. At 4K this avoids the 126.6
    /// MiB float accumulator and a second 31.6 MiB image.
    pub fn capture(&mut self, mut pixels: Vec<u8>, samples: usize, clear: bool) -> Option<Vec<u8>> {
        if samples == 1 && !clear {
            let (width, height) = (4 * self.size[0] as usize, self.size[1] as usize);
            let stride = pixels.len() / height;
            assert!(stride >= width && stride * height == pixels.len());
            if width != stride {
                for y in 1..height {
                    pixels.copy_within(y * stride..y * stride + width, y * width);
                }
                pixels.truncate(width * height);
            }
            for p in pixels.as_chunks_mut::<4>().0 {
                p[3] = 255;
            }
            return Some(pixels);
        }
        self.add(&pixels);
        (self.taken == samples).then(|| self.develop(clear))
    }

    /// A picture as the graphics card gives it: 8 bits for each of red, green, blue and alpha, its rows padded to equal
    /// lengths.
    pub fn add(&mut self, pixels: &[u8]) {
        static LINEAR: OnceLock<[f32; 256]> = OnceLock::new();
        let linear = LINEAR.get_or_init(|| std::array::from_fn(|v| to_linear(v as f32 / 255.0)));
        let (width, height) = (self.size[0] as usize, self.size[1] as usize);
        let row = pixels.len() / height;
        assert!(row >= 4 * width && row * height == pixels.len());
        self.sum.resize(width * height, Vec4::ZERO);
        let first = self.taken == 0;
        in_bands(&mut self.sum, width, |y, band| {
            for (sums, from) in band.chunks_mut(width).zip(pixels[y * row..].chunks(row)) {
                for (sum, p) in sums.iter_mut().zip(from.as_chunks::<4>().0) {
                    let sample = Vec4::new(
                        linear[p[0] as usize],
                        linear[p[1] as usize],
                        linear[p[2] as usize],
                        f32::from(p[3]) / 255.,
                    );
                    *sum = if first { sample } else { *sum + sample };
                }
            }
        });
        self.taken += 1;
    }

    /// The picture, 8 bits each of red, green, blue and alpha, and the next can be taken. `clear`: where nothing is drawn
    /// it is transparent, and the colours are those of what covers the pixel; else it is opaque.
    pub fn develop(&mut self, clear: bool) -> Vec<u8> {
        // Finer than the darkest step of 8 bits.
        const FINE: usize = 1 << 14;
        static SCALE: OnceLock<Vec<u8>> = OnceLock::new();
        let scale = SCALE
            .get_or_init(|| (0..=FINE).map(|i| (from_linear(i as f32 / FINE as f32) * 255.0).round() as u8).collect());
        if self.taken == 0 {
            return [0, 0, 0, if clear { 0 } else { 255 }].repeat(self.size[0] as usize * self.size[1] as usize);
        }
        let whole = 1.0 / self.taken.max(1) as f32;
        let width = self.size[0] as usize;
        let mut out = vec![[0u8; 4]; self.sum.len()];
        let sums = &self.sum;
        in_bands(&mut out, width, |y, band| {
            for (out, sum) in band.iter_mut().zip(&sums[y * width..]) {
                let covered = if clear { sum[3] * whole } else { 1.0 };
                let share = if covered > 0.0 { whole / covered } else { 0.0 };
                let color = |c: usize| scale[((sum[c] * share).clamp(0.0, 1.0) * FINE as f32 + 0.5) as usize];
                *out = [color(0), color(1), color(2), (covered.min(1.0) * 255.0).round() as u8];
            }
        });
        // The first sample of the next frame overwrites every channel.
        self.taken = 0;
        out.into_flattened()
    }
}

/// Makes a film. `draw` is told the moments one after the other, as the number of a picture and of its sample, and hands
/// their pictures on in the same order, at once or some later; `None` asks for all still on their way. However long the film,
/// no more than a picture's sum, the one being written and the one waiting for it are kept.
pub fn shoot(
    mut reel: Reel,
    timing: &Timing,
    clear: bool,
    progress: &Progress,
    mut draw: impl FnMut(Option<(usize, usize)>, &mut dyn FnMut(Vec<u8>)) -> Result<(), Message>,
) -> Result<PathBuf, Message> {
    let frames = timing.frames();
    progress.total.store(frames, Relaxed);
    let mut exposure = Exposure::new(reel.size);
    let (developed, to_write) = sync_channel::<Vec<u8>>(1);
    std::thread::scope(|scope| {
        let writer = scope.spawn(move || {
            crate::threads::give_way();
            for pixels in to_write {
                reel.add(pixels)?;
            }
            Ok(reel)
        });
        let mut writes = true;
        let mut take = |pixels: Vec<u8>| {
            if let Some(frame) = exposure.capture(pixels, timing.samples, clear) {
                writes &= developed.send(frame).is_ok();
                progress.done.fetch_add(1, Relaxed);
            }
            writes
        };
        let mut goes_on = true;
        let moments = (0..frames).flat_map(|frame| (0..timing.samples).map(move |sample| Some((frame, sample))));
        let mut drawn = Ok(());
        for moment in moments.chain([None]) {
            drawn = draw(moment, &mut |pixels| goes_on &= take(pixels));
            if drawn.is_err() || !goes_on {
                break;
            }
        }
        drop(developed);
        // What the writer has to say (a full disk) is why the drawing broke off.
        let reel = writer.join().unwrap_or_else(|_| Err(("ui-job-ended", String::new())));
        drawn?;
        reel?.finish(|| progress.cancel.load(Relaxed))
    })
}

/// The screen's scale (sRGB) and light, both 0 to 1.
pub fn to_linear(v: f32) -> f32 {
    if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
}

pub fn from_linear(v: f32) -> f32 {
    if v <= 0.0031308 { v * 12.92 } else { 1.055 * v.powf(1.0 / 2.4) - 0.055 }
}

/// `work` on bands of rows of a picture at once, each with the number of its first row.
pub fn in_bands<T: Send>(picture: &mut [T], width: usize, work: impl Fn(usize, &mut [T]) + Sync) {
    sim_components::analysis::in_rows(picture, width, work);
}

/// Saves a picture `size` wide and high of 8 bits each of red, green, blue and alpha as a PNG file, whole or not at all.
pub fn save_png(path: &Path, size: [u32; 2], pixels: Vec<u8>) -> Result<(), String> {
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
    let extent = Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 };
    let opaque = pixels.iter().skip(3).step_by(4).all(|a| *a == 255);
    let usage = bevy::asset::RenderAssetUsages::default();
    let picture = bevy::image::Image::new(extent, TextureDimension::D2, pixels, TextureFormat::Rgba8UnormSrgb, usage);
    let picture = picture.try_into_dynamic().map_err(|e| e.to_string())?;
    let said = |e: &dyn std::fmt::Display| std::io::Error::other(e.to_string());
    let saved = sim_core::files::write_atomic_via(path, |temp| {
        if opaque {
            picture.to_rgb8().save(temp).map_err(|e| said(&e))
        } else {
            picture.save(temp).map_err(|e| said(&e))
        }
    });
    saved.map_err(|e| e.to_string())
}

/// The ffmpeg to use: the one the user chose where it is there, else the first on the PATH.
pub fn find_ffmpeg(chosen: Option<&str>) -> Option<PathBuf> {
    ffmpeg_in(chosen, std::env::var_os("PATH").as_deref())
}

fn ffmpeg_in(chosen: Option<&str>, path: Option<&std::ffi::OsStr>) -> Option<PathBuf> {
    let named = chosen.map(PathBuf::from).filter(|file| file.is_file());
    let name = format!("ffmpeg{}", std::env::consts::EXE_SUFFIX);
    // An entry that names no place of its own is of the folder the app happens to be in.
    let mut folders = path.into_iter().flat_map(std::env::split_paths).filter(|folder| folder.is_absolute());
    named.or_else(|| folders.find_map(|folder| Some(folder.join(&name)).filter(|file| file.is_file())))
}

/// What ffmpeg is told for a .mp4, which plays while it is still being loaded.
pub const MP4: &[&str] = &["-movflags", "+faststart", "-f", "mp4"];

/// Has ffmpeg make a film `size` wide and high of what it reads, after the filters `first` (each followed by a comma).
pub fn coded(command: &mut Command, first: &str, size: [u32; 2], fps: u32, codec: &[&str]) {
    // The rate by the size: a tenth of a bit for each pixel shows no blocks on a drawn picture.
    let rate = (f64::from(size[0]) * f64::from(size[1]) * f64::from(fps) * 0.1).max(2e6) as u64;
    // The colours as every player takes them for a film of this size, and says so.
    command.args(["-vf", &format!("{first}scale=out_color_matrix=bt709:out_range=tv,format=yuv420p")]);
    command.args(["-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709"]);
    command.args(["-threads", &threads().to_string(), "-b:v", &rate.to_string()]).args(codec);
    #[cfg(windows)]
    {
        // No console window, and behind the app's own work.
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x0800_0000 | 0x0000_4000);
    }
}

/// Where a film's pictures go. Dropped before `finish`, nothing of it stays.
pub struct Reel {
    to: To,
    size: [u32; 2],
    /// What `finish` has made.
    path: PathBuf,
    done: bool,
}

enum To {
    /// ffmpeg, what it is fed by and what it complains of, and the file it writes, which gets its name at the end.
    Ffmpeg { child: Child, feed: Option<ChildStdin>, said: Option<std::thread::JoinHandle<String>>, part: PathBuf },
    /// Pictures 000001.png and so on in the folder `path`, so many so far.
    Pictures(usize),
}

impl Reel {
    /// A film `size` wide and high (even: the usual codecs store colour at half resolution) into `path`: a .mp4 or a .webm
    /// file by ffmpeg, or for a .png a new folder of that name without the ending.
    pub fn new(path: &Path, size: [u32; 2], fps: u32, ffmpeg: Option<&Path>) -> Result<Self, Message> {
        let failed = |e: std::io::Error| ("ui-film-failed", format!("{}: {e}", path.display()));
        let ending = path.extension().and_then(|e| e.to_str()).unwrap_or_default().to_ascii_lowercase();
        if ending == "png" {
            let path = path.with_extension("");
            // Not into one that is there already: its files are somebody's.
            std::fs::create_dir(&path).map_err(failed)?;
            return Ok(Self { to: To::Pictures(0), size, path, done: false });
        }
        // Of its own choice for .mp4 (H.264 where the user's build has it), VP9 for .webm.
        let codec: &[&str] = match ending.as_str() {
            "mp4" => MP4,
            "webm" => &["-c:v", "libvpx-vp9", "-row-mt", "1", "-cpu-used", "4", "-f", "webm"],
            _ => return Err(("ui-film-ending", path.display().to_string())),
        };
        let ffmpeg = ffmpeg.ok_or(("ui-film-no-ffmpeg", String::new()))?;
        // A new file beside the film, which nobody's file is lost to.
        let (part, _) = sim_core::files::create_beside(path).map_err(failed)?;
        let mut command = Command::new(ffmpeg);
        command.args(["-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba"]);
        command.args(["-s", &format!("{}x{}", size[0], size[1]), "-r", &fps.to_string(), "-i", "-", "-an"]);
        coded(&mut command, "", size, fps, codec);
        command.arg(&part).stdin(Stdio::piped()).stdout(Stdio::null()).stderr(Stdio::piped());
        let mut child = command.spawn().map_err(|e| {
            let _ = std::fs::remove_file(&part);
            ("ui-film-failed", format!("{}: {e}", ffmpeg.display()))
        })?;
        // Read as it comes: a full pipe would hold ffmpeg up. Its first words tell what is wrong.
        let said = child.stderr.take().map(|mut from| {
            std::thread::spawn(move || {
                let (mut kept, mut some) = (Vec::new(), [0; 1024]);
                while let Ok(n @ 1..) = from.read(&mut some) {
                    kept.extend(&some[..n.min(2000usize.saturating_sub(kept.len()))]);
                }
                String::from_utf8_lossy(&kept).trim().to_string()
            })
        });
        let feed = child.stdin.take();
        Ok(Self { to: To::Ffmpeg { child, feed, said, part }, size, path: path.to_path_buf(), done: false })
    }

    /// The next picture, 8 bits each of red, green, blue and alpha.
    pub fn add(&mut self, pixels: Vec<u8>) -> Result<(), Message> {
        match &mut self.to {
            To::Ffmpeg { feed, .. } => {
                let fed = feed.as_mut().is_some_and(|feed| feed.write_all(&pixels).is_ok());
                if fed { Ok(()) } else { Err(("ui-film-failed", self.complaint())) }
            }
            To::Pictures(count) => {
                *count += 1;
                let file = self.path.join(format!("{count:06}.png"));
                save_png(&file, self.size, pixels).map_err(|e| ("ui-film-failed", format!("{}: {e}", file.display())))
            }
        }
    }

    /// What ffmpeg said before it ended.
    fn complaint(&mut self) -> String {
        let To::Ffmpeg { feed, said, .. } = &mut self.to else { return String::new() };
        feed.take();
        said.take().and_then(|said| said.join().ok()).unwrap_or_default()
    }

    /// The film is whole: where it is. Asked now and then while ffmpeg writes the rest, `cancelled` ends it.
    pub fn finish(mut self, cancelled: impl Fn() -> bool) -> Result<PathBuf, Message> {
        let failed = |why: String| ("ui-film-failed", why);
        if let To::Ffmpeg { child, feed, .. } = &mut self.to {
            feed.take();
            let status = loop {
                if let Some(status) = child.try_wait().map_err(|e| failed(e.to_string()))? {
                    break status;
                }
                if cancelled() {
                    return Err(("ui-job-cancelled", String::new()));
                }
                std::thread::sleep(std::time::Duration::from_millis(20));
            };
            if !status.success() {
                return Err(failed(self.complaint()));
            }
        }
        if let To::Ffmpeg { part, .. } = &self.to {
            let named = sim_core::files::finish(part, &self.path, Ok(()));
            named.map_err(|e| failed(format!("{}: {e}", self.path.display())))?;
        }
        self.done = true;
        Ok(self.path.clone())
    }
}

impl Drop for Reel {
    fn drop(&mut self) {
        if self.done {
            return;
        }
        match &mut self.to {
            To::Ffmpeg { child, feed, part, .. } => {
                feed.take();
                let _ = child.kill();
                let _ = child.wait();
                let _ = std::fs::remove_file(part);
            }
            // The pictures one by one and then the folder, which goes only if nothing else was put there.
            To::Pictures(count) => {
                for n in 1..=*count {
                    let _ = std::fs::remove_file(self.path.join(format!("{n:06}.png")));
                }
                let _ = std::fs::remove_dir(&self.path);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("sim-app-film-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&folder);
        std::fs::create_dir_all(&folder).unwrap();
        folder
    }

    /// Two seconds at a tenth of the speed and 60 pictures a second are 1200 pictures. With the shutter open all the time
    /// their samples follow each other evenly, across from one picture to the next too.
    #[test]
    fn a_films_moments_are_evenly_spread() {
        let timing = Timing { start: 3.0, length: 2.0, speed: 0.1, fps: 60, samples: 8, open: 1.0 };
        assert_eq!(timing.frames(), 1200);
        let step = 0.1 / 60.0 / 8.0;
        assert!((timing.time(0, 0) - (3.0 + step / 2.0)).abs() < 1e-12);
        assert!((timing.time(5, 0) - timing.time(4, 7) - step).abs() < 1e-12);
        let half = Timing { open: 0.5, ..timing };
        assert!((half.time(1, 0) - half.time(0, 7) - 4.5 * step).abs() < 1e-12, "shut for half of it");
    }

    #[test]
    fn one_sample_reuses_the_readback_and_preserves_every_srgb_level() {
        let mut film = Exposure::new([16, 16]);
        let mut raw = Vec::new();
        for y in 0..16 {
            for x in 0..16 {
                let k = y * 16 + x;
                raw.extend([k, 255 - k, k, 91]);
            }
            raw.extend([88; 16]);
        }
        let mut reference = Exposure::new([16, 16]);
        reference.add(&raw);
        let address = raw.as_ptr();
        let direct = film.capture(raw, 1, false).unwrap();
        assert_eq!(direct.as_ptr(), address);
        assert!(film.sum.is_empty());
        assert_eq!(direct, reference.develop(false));
    }

    /// A white bar that crosses a black pixel for a quarter of the time leaves a quarter of white's light, which the screen
    /// shows as 137 of 255 (sRGB: 1.055 x 0.25^(1/2.4) - 0.055 = 0.5371), not as 64. A row's padding is no picture.
    #[test]
    fn light_is_averaged_not_the_screens_numbers() {
        let mut exposure = Exposure::new([2, 1]);
        for k in 0..16 {
            let bar = if k % 4 == 0 { 255 } else { 0 };
            exposure.add(&[bar, bar, bar, 255, 200, 100, 50, 255, 9, 9, 9, 9]);
        }
        let out = exposure.develop(false);
        assert_eq!(out, [137, 137, 137, 255, 200, 100, 50, 255]);
        assert_eq!(exposure.taken, 0);
        // On a transparent ground the bar keeps its colour, and covers a quarter.
        for k in 0..16 {
            let bar = if k % 4 == 0 { 255 } else { 0 };
            exposure.add(&[bar, 0, 0, bar, 0, 0, 0, 0]);
        }
        assert_eq!(exposure.develop(true), [255, 0, 0, 64, 0, 0, 0, 0]);
    }

    /// The pictures are numbered in their folder; given up on, they and the folder go, but not what somebody put there; a
    /// folder that is there is not written into.
    #[test]
    fn pictures_go_when_the_film_is_given_up() {
        let folder = scratch("pictures");
        let picture = || [10, 20, 30, 255].repeat(4);
        let film = |name: &str| Reel::new(&folder.join(name), [2, 2], 30, None);
        let mut reel = film("a.png").unwrap();
        (0..3).for_each(|_| reel.add(picture()).unwrap());
        let made = reel.finish(|| false).unwrap();
        assert_eq!(made, folder.join("a"));
        assert_eq!(std::fs::read_dir(&made).unwrap().count(), 3);
        assert!(film("a.png").is_err(), "it is there");

        let mut reel = film("b.png").unwrap();
        reel.add(picture()).unwrap();
        drop(reel);
        assert!(!folder.join("b").exists());
        let mut reel = film("c.png").unwrap();
        reel.add(picture()).unwrap();
        std::fs::write(folder.join("c/mine.txt"), "x").unwrap();
        drop(reel);
        assert!(folder.join("c/mine.txt").exists() && !folder.join("c/000001.png").exists());
        assert_eq!(film("d.mp4").err().unwrap().0, "ui-film-no-ffmpeg");
        assert_eq!(film("d.avi").err().unwrap().0, "ui-film-ending");
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// Every moment is drawn once and in its order, and each picture is of its own moments, though the pictures come one
    /// later than they are asked for, as the graphics card gives them. No more pictures exist at a time than a few, however
    /// long the film; cancelled in the middle, or where the drawing fails, nothing of it stays.
    #[test]
    fn a_film_is_made_of_its_moments_in_constant_memory() {
        use std::sync::atomic::AtomicUsize;
        let folder = scratch("made");
        let timing = Timing { start: 0.0, length: 2.0, speed: 1.0, fps: 20, samples: 4, open: 1.0 };
        let film = |name: &str, progress: &Progress, stop: Option<usize>| {
            let (asked, made, mut late) = (AtomicUsize::new(0), AtomicUsize::new(0), None);
            let reel = Reel::new(&folder.join(name), [4, 2], timing.fps, None).unwrap();
            let done = shoot(reel, &timing, false, progress, |moment, take| {
                if let Some(pixels) = late.take() {
                    made.fetch_add(1, Relaxed);
                    take(pixels);
                }
                if let Some((frame, sample)) = moment {
                    assert_eq!(frame * timing.samples + sample, asked.fetch_add(1, Relaxed));
                    // Handed on as fast as they are drawn: what waits is a picture's samples and two pictures at most.
                    assert!(asked.load(Relaxed) - made.load(Relaxed) <= 1);
                    // The samples of a picture average to its number.
                    let v = [frame as u8; 3];
                    late = Some([v[0], v[1], v[2], 255].repeat(8));
                    if stop == Some(frame) {
                        progress.cancel.store(true, Relaxed);
                        return Err(("ui-job-cancelled", String::new()));
                    }
                }
                Ok(())
            });
            (done, asked.into_inner())
        };
        let progress = Progress::default();
        let (made, asked) = film("a.png", &progress, None);
        assert_eq!((made.unwrap(), asked), (folder.join("a"), 160));
        assert_eq!((progress.done.load(Relaxed), progress.total.load(Relaxed)), (40, 40));
        for frame in [0, 1, 17, 39] {
            let file = std::fs::read(folder.join(format!("a/{:06}.png", frame + 1))).unwrap();
            let picture = bevy::image::Image::from_buffer(
                &file,
                bevy::image::ImageType::Extension("png"),
                Default::default(),
                true,
                bevy::image::ImageSampler::Default,
                Default::default(),
            );
            let pixels = picture.unwrap().try_into_dynamic().unwrap().to_rgb8().into_raw();
            assert_eq!(pixels, vec![frame as u8; 4 * 2 * 3]);
        }
        let (stopped, _) = film("b.png", &Progress::default(), Some(20));
        assert_eq!(stopped.unwrap_err().0, "ui-job-cancelled");
        assert!(!folder.join("b").exists());
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// The one chosen, else the first on the PATH, and never one in the folder the app is in.
    #[test]
    fn ffmpeg_is_the_one_chosen_or_on_the_path() {
        let folder = scratch("ffmpeg");
        let file = folder.join(format!("ffmpeg{}", std::env::consts::EXE_SUFFIX));
        std::fs::write(&file, b"").unwrap();
        let path = std::env::join_paths([PathBuf::from("."), folder.join("none"), folder.clone()]).unwrap();
        assert_eq!(ffmpeg_in(None, Some(&path)), Some(file.clone()));
        assert_eq!(ffmpeg_in(Some("gone"), Some(&path)), Some(file.clone()));
        assert_eq!(ffmpeg_in(file.to_str(), None), Some(file));
        assert_eq!(ffmpeg_in(None, None), None);
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// With the ffmpeg of this computer, where it has one: a film of twenty pictures is a file that says so, and one given up
    /// leaves none.
    #[test]
    fn ffmpeg_makes_the_film() {
        let Some(ffmpeg) = find_ffmpeg(None) else { return eprintln!("no ffmpeg here: not tested") };
        let folder = scratch("encoded");
        for name in ["a.mp4", "a.webm"] {
            let path = folder.join(name);
            // Somebody's own file, whatever it is called.
            let mine = path.with_extension(format!("part.{}", &name[2..]));
            std::fs::write(&mine, "mine").unwrap();
            let mut reel = Reel::new(&path, [64, 48], 30, Some(&ffmpeg)).unwrap();
            for k in 0..20u8 {
                reel.add([k * 12, 80, 200, 255].repeat(64 * 48)).unwrap();
            }
            match reel.finish(|| false) {
                Ok(made) => assert!(made == path && std::fs::metadata(&path).unwrap().len() > 500),
                // A build without that codec says so.
                Err((_, why)) => assert!(!why.is_empty(), "{name}"),
            }
            let mut reel = Reel::new(&path.with_file_name(format!("no-{name}")), [64, 48], 30, Some(&ffmpeg)).unwrap();
            let _ = reel.add([0, 0, 0, 255].repeat(64 * 48));
            drop(reel);
            assert_eq!(std::fs::read_to_string(&mine).unwrap(), "mine");
            // A program that does not start, and a folder that is not there.
            assert!(Reel::new(&path.with_file_name("no.mp4"), [64, 48], 30, Some(&mine)).is_err());
            assert!(Reel::new(&folder.join("none").join(name), [64, 48], 30, Some(&ffmpeg)).is_err());
        }
        let left: Vec<_> = std::fs::read_dir(&folder).unwrap().map(|f| f.unwrap().file_name()).collect();
        assert!(left.iter().all(|f| f.to_string_lossy().starts_with("a.")), "{left:?}");
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
