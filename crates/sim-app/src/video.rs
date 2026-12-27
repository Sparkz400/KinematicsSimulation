//! Recording the 3D view: numbered PNG frames in `<date-time>/` in the folder for recordings (`places`), made into
//! `<date-time>.mp4` beside it by ffmpeg, or by Blender where that is what is installed. Both are big, optional programs,
//! so they are looked for, not depended on; without them the frames stay for any other encoder.

use crate::model::Message;
use bevy::asset::RenderAssetUsages;
use bevy::ecs::observer::On;
use bevy::image::Image;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::render::view::screenshot::ScreenshotCaptured;
use std::ffi::OsString;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Frames per second of real time, in the frames and in the video: as films have them, or as smooth as most screens.
pub const RATES: [u32; 2] = [30, 60];

/// The Blender script that encodes the frames, carried in the program so that it works away from the sources too.
const SCRIPT: &str = include_str!("../tools/frames_to_mp4.py");

/// A cropped frame, which saves itself into the folder given under each of its numbers.
type Frame = Box<dyn FnOnce(&Path) -> Result<(), String> + Send>;

/// Frames waiting for the writer at most. Where the disk cannot keep up, more would only grow the memory (a frame
/// is some megabytes) or, waited for, hold up the window; past this many a frame is dropped and counted instead.
const QUEUE: usize = 8;

/// Threads that save the frames: one takes 30 to 60 ms for a frame [estimate], and 60 a second leave it 17.
const WRITERS: usize = 4;

/// A recording in progress. Frames are written on a thread of their own, since encoding a PNG takes about as long
/// as drawing a frame; that thread then runs the encoder, so the window never waits for either.
pub struct Recording {
    pub dir: PathBuf,
    fps: u32,
    started: Instant,
    next: u64,
    /// The size every frame is cut to, fixed at the first: the video is made at the first frame's size.
    size: Option<[u32; 2]>,
    frames: mpsc::SyncSender<Frame>,
    /// Frame numbers dropped since the queue was full.
    dropped: Arc<AtomicU64>,
    /// The app is closing: the writer stops at an empty queue rather than waiting for screenshots never taken.
    closing: Arc<AtomicBool>,
    writer: JoinHandle<Vec<Message>>,
}

/// The video being made from a stopped recording; its messages come once the encoder is done.
pub struct Encoding {
    video: PathBuf,
    closing: Arc<AtomicBool>,
    writer: Option<JoinHandle<Vec<Message>>>,
}

impl Encoding {
    /// The messages, once, when the video is made or given up on.
    pub fn poll(&mut self) -> Option<Vec<Message>> {
        let done = self.writer.take_if(|writer| writer.is_finished())?;
        Some(done.join().unwrap_or_else(|_| vec![("ui-video-refused", String::new())]))
    }

    /// At the app's exit: the frames still queued are written, and the video waited for until `deadline`. The encoder
    /// still working then is left to finish on its own, which it does without the app (it reads only the frames,
    /// all written by then); killing it would lose a video that is nearly made, and waiting longer would hold the
    /// closing window for minutes. The message says so, and where the video will be.
    pub fn finish(mut self, deadline: Instant) -> Vec<Message> {
        self.closing.store(true, Ordering::Relaxed);
        loop {
            if let Some(messages) = self.poll() {
                return messages;
            }
            if Instant::now() >= deadline {
                return vec![("ui-video-detached", self.video.display().to_string())];
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

impl Recording {
    /// Starts a recording into a new folder in `parent` named after the time now (UTC: the standard library knows no time
    /// zone), `fps` frames a second, made into a video by `ffmpeg` where there is one. `parent` is absolute: the encoders
    /// read relative paths from elsewhere, and the messages say where the files are.
    pub fn start(parent: &Path, fps: u32, ffmpeg: Option<PathBuf>) -> Result<Self, Message> {
        let refused = |e: std::io::Error| ("ui-video-refused", e.to_string());
        let dir = new_folder(parent, SystemTime::now()).map_err(refused)?;
        let (frames, received) = mpsc::sync_channel::<Frame>(QUEUE);
        let (dropped, closing) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
        let (folder, lost, close) = (dir.clone(), dropped.clone(), closing.clone());
        let writer = std::thread::spawn(move || {
            // Ends when every sender is gone: the recording's, and those of screenshots still on their way. At the
            // app's exit, once the queue is empty: the screenshots not yet taken then never come.
            let (received, failed, saved) = (Mutex::new(received), Mutex::new(None), AtomicBool::new(false));
            let write = || {
                loop {
                    let next = received.lock().map(|queue| queue.recv_timeout(Duration::from_millis(50)));
                    let frame: Frame = match next {
                        Ok(Ok(frame)) => frame,
                        Ok(Err(mpsc::RecvTimeoutError::Timeout)) if !close.load(Ordering::Relaxed) => continue,
                        _ => break,
                    };
                    match (frame(&folder), failed.lock()) {
                        (Err(why), Ok(mut failed)) => _ = failed.get_or_insert(why),
                        _ => saved.store(true, Ordering::Relaxed),
                    }
                }
            };
            std::thread::scope(|scope| (0..WRITERS).for_each(|_| _ = scope.spawn(write)));
            let mut messages = vec![match failed.into_inner().ok().flatten() {
                Some(why) => ("ui-video-refused", why),
                // No frame reached disk if recording ended before the
                // first screenshot. The encoder cannot make a video.
                None if !saved.into_inner() => ("ui-video-empty", String::new()),
                None => encode(&folder, fps, &encoders(ffmpeg, blender())),
            }];
            match lost.load(Ordering::Relaxed) {
                0 => {}
                n => messages.push(("ui-video-dropped", n.to_string())),
            }
            messages
        });
        Ok(Self { dir, fps, started: Instant::now(), next: 0, size: None, frames, dropped, closing, writer })
    }

    /// Seconds since the recording started.
    pub fn seconds(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    /// The frame numbers due by now, at `fps` of real time. Empty where the window draws faster than that: the
    /// frame is skipped. More than one where it draws slower: the picture stands for each, so the video keeps real
    /// time.
    pub fn due(&mut self) -> Range<u64> {
        let until = (self.seconds() * f64::from(self.fps)) as u64 + 1;
        let due = self.next..until.max(self.next);
        self.next = due.end;
        due
    }

    /// What saves a screenshot of the window as the frames `numbers`, cut to the view at `view` (left, top, width,
    /// height in physical pixels), for `Screenshot`'s `observe`. Every frame has the first one's size, made even
    /// (H.264 stores colour at half resolution), however the window or the panels change meanwhile (`cut`); `fill`
    /// is the window's clear colour, for where the view got smaller.
    pub fn saver(
        &mut self,
        view: [u32; 4],
        fill: [u8; 4],
        numbers: Range<u64>,
    ) -> impl FnMut(On<ScreenshotCaptured>) + use<> {
        let size = *self.size.get_or_insert([view[2] & !1, view[3] & !1]);
        let (frames, dropped) = (self.frames.clone(), self.dropped.clone());
        move |captured| {
            // All the work on it is the writers': the window's thread only hands it over.
            let image = captured.image.clone();
            let numbers = numbers.clone();
            let count = numbers.end - numbers.start;
            let save = move |folder: &Path| {
                let window = image.try_into_dynamic().map_err(|e| e.to_string())?.to_rgba8();
                let pixels = cut(&window, [window.width(), window.height()], view, size, fill);
                let extent = Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 };
                let picture = Image::new(
                    extent,
                    TextureDimension::D2,
                    pixels,
                    TextureFormat::Rgba8UnormSrgb,
                    RenderAssetUsages::default(),
                );
                let picture = picture.try_into_dynamic().map_err(|e| e.to_string())?.to_rgb8();
                save_numbered(folder, numbers, |file| picture.save(file).map_err(|e| e.to_string()))
            };
            // Never waits: a full queue would hold up the window until the disk caught up. The numbers left out are
            // held by the frame before in the video (`listed`, `frames_to_mp4.py`), so it keeps real time.
            if frames.try_send(Box::new(save)).is_err() {
                dropped.fetch_add(count, Ordering::Relaxed);
            }
        }
    }

    /// Stops recording; the video is made once the last frames are written.
    pub fn stop(self) -> Encoding {
        Encoding { video: self.dir.with_extension("mp4"), closing: self.closing, writer: Some(self.writer) }
    }
}

/// What saves a screenshot of the window, cut to `area` (left, top, width, height in physical pixels: a plot), as the
/// PNG file `path`, for `Screenshot`'s `observe`; what it says (saved, or why not) goes into `said`.
pub fn picture_saver(
    area: [u32; 4],
    path: PathBuf,
    said: Arc<std::sync::Mutex<Vec<Message>>>,
) -> impl FnMut(On<ScreenshotCaptured>) + use<> {
    move |captured| {
        let saved = (|| -> Result<(), String> {
            let window = captured.image.clone().try_into_dynamic().map_err(|e| e.to_string())?.to_rgba8();
            let size = [area[2].max(1), area[3].max(1)];
            let pixels = cut(&window, [window.width(), window.height()], area, size, [0, 0, 0, 255]);
            let extent = Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 };
            let picture = Image::new(
                extent,
                TextureDimension::D2,
                pixels,
                TextureFormat::Rgba8UnormSrgb,
                RenderAssetUsages::default(),
            );
            let picture = picture.try_into_dynamic().map_err(|e| e.to_string())?;
            sim_core::files::write_atomic_via(&path, |temp| {
                picture.to_rgb8().save(temp).map_err(|e| std::io::Error::other(e.to_string()))
            })
            .map_err(|e| e.to_string())
        })();
        let message = match saved {
            Ok(()) => ("ui-plot-saved", path.display().to_string()),
            Err(e) => ("ui-export-failed", format!("{}: {e}", path.display())),
        };
        if let Ok(mut said) = said.lock() {
            said.push(message);
        }
    }
}

/// A new folder in `parent`, named after `now`; a recording started in the same second gets "_2", "_3" and so on,
/// since its frames and video would otherwise go over the first one's.
fn new_folder(parent: &Path, now: SystemTime) -> std::io::Result<PathBuf> {
    std::fs::create_dir_all(parent)?;
    let name = timestamp(now);
    let mut n = 1;
    loop {
        let dir = parent.join(if n == 1 { name.clone() } else { format!("{name}_{n}") });
        // `create_dir`, not `create_dir_all`: it fails on a folder already there, which is how a taken name shows.
        match std::fs::create_dir(&dir) {
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => n += 1,
            made => return made.map(|()| dir),
        }
    }
}

/// The view at `view` (left, top, width, height) in a window's RGBA picture `[width, height]` across, cut to `size`:
/// from the view's top left, as much of the view as fits in `size` and in the picture, the rest `fill`.
fn cut(
    window: &[u8],
    [width, height]: [u32; 2],
    [left, top, view_width, view_height]: [u32; 4],
    size: [u32; 2],
    fill: [u8; 4],
) -> Vec<u8> {
    let (left, top) = (left.min(width) as usize, top.min(height) as usize);
    let (width, size_x) = (width as usize, size[0] as usize);
    let across = (view_width as usize).min(size_x).min(width - left);
    let down = (view_height.min(size[1]) as usize).min(height as usize - top);
    let mut out = fill.repeat(size_x * size[1] as usize);
    for y in 0..down {
        let from = ((top + y) * width + left) * 4;
        out[y * size_x * 4..][..across * 4].copy_from_slice(&window[from..][..across * 4]);
    }
    out
}

/// Saves one picture as the frame `numbers.start` in `folder` and, when the range is longer, as its last number too:
/// the numbers between are held by the frame before in the video (`listed`, `frames_to_mp4.py`), so it keeps its length
/// however long the window stalled.
fn save_numbered(
    folder: &Path,
    numbers: Range<u64>,
    write: impl Fn(&Path) -> Result<(), String>,
) -> Result<(), String> {
    let file = |n: u64| folder.join(format!("{n:06}.png"));
    write(&file(numbers.start))?;
    if numbers.end - numbers.start > 1 {
        write(&file(numbers.end - 1))?;
    }
    Ok(())
}

/// A program that makes a video of the frames.
#[derive(Debug, Clone, PartialEq)]
enum Encoder {
    Ffmpeg(PathBuf),
    Blender(PathBuf),
}

/// Those to try, in turn: ffmpeg, which takes seconds, before Blender, which takes minutes.
fn encoders(ffmpeg: Option<PathBuf>, blender: Option<PathBuf>) -> Vec<Encoder> {
    ffmpeg.map(Encoder::Ffmpeg).into_iter().chain(blender.map(Encoder::Blender)).collect()
}

/// Has the frames in `folder` made into `folder` with ".mp4" by the first of `encoders` that can; says where the video is,
/// or where the frames are where there is none or all failed.
fn encode(folder: &Path, fps: u32, encoders: &[Encoder]) -> Message {
    let video = folder.with_extension("mp4");
    // Somebody else's file is neither written over nor taken away.
    if video.exists() {
        return ("ui-video-failed", folder.display().to_string());
    }
    for encoder in encoders {
        let command = match encoder {
            Encoder::Ffmpeg(program) => by_ffmpeg(program, folder, fps),
            Encoder::Blender(program) => by_blender(program, folder, fps),
        };
        let made = command.and_then(|mut command| {
            command.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).arg(&video).status()
        });
        if made.is_ok_and(|status| status.success()) && video.is_file() {
            return ("ui-video-saved", video.display().to_string());
        }
        // Its own, in a place where there was none: half a video helps nobody.
        let _ = std::fs::remove_file(&video);
    }
    (if encoders.is_empty() { "ui-video-frames" } else { "ui-video-failed" }, folder.display().to_string())
}

/// ffmpeg reads the frames by a list, by itself: closed meanwhile, the app leaves it to finish.
fn by_ffmpeg(program: &Path, folder: &Path, fps: u32) -> std::io::Result<Command> {
    use std::io::Read;
    let numbers: Vec<u64> = std::fs::read_dir(folder)?
        .flatten()
        .filter_map(|file| file.file_name().to_str()?.strip_suffix(".png")?.parse().ok())
        .collect();
    let list = folder.join("frames.txt");
    let shown = listed(numbers);
    std::fs::write(&list, shown.iter().map(|n| format!("file '{n:06}.png'\n")).collect::<String>())?;
    // A PNG file has its size from its 17th byte on, 4 bytes each way, the highest first.
    let mut head = [0; 24];
    let first = shown.first().ok_or(std::io::ErrorKind::NotFound)?;
    std::fs::File::open(folder.join(format!("{first:06}.png")))?.read_exact(&mut head)?;
    let side = |at: usize| u32::from_be_bytes(std::array::from_fn(|i| head[at + i]));
    let mut command = Command::new(program);
    command.args(["-hide_banner", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i"]).arg(&list);
    // A list has no clock: the n-th picture is due at n / fps.
    let clock = format!("settb=1/{fps},setpts=N,");
    crate::film::coded(&mut command, &clock, [side(16), side(20)], fps, crate::film::MP4);
    // Counted, or the last would stay for as long as the list's own clock, 25 a second, has it.
    command.args(["-r", &fps.to_string(), "-frames:v", &shown.len().to_string()]);
    Ok(command)
}

/// The number of the frame shown at each moment from the first to the last: one that is missing (a stall, a full queue)
/// holds the one before, so that the video keeps real time.
fn listed(mut numbers: Vec<u64>) -> Vec<u64> {
    numbers.sort_unstable();
    let held = numbers.iter().zip(numbers.iter().skip(1)).flat_map(|(n, next)| (*n..*next).map(|_| *n));
    held.chain(numbers.last().copied()).collect()
}

fn by_blender(program: &Path, folder: &Path, fps: u32) -> std::io::Result<Command> {
    let script = folder.with_file_name("frames_to_mp4.py");
    std::fs::write(&script, SCRIPT)?;
    let mut command = Command::new(program);
    command
        .args(["--background", "--factory-startup", "--python"])
        .arg(&script)
        .args(["--", &fps.to_string()])
        .arg(folder);
    #[cfg(windows)]
    {
        // No console window flashing up over the app.
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x0800_0000);
    }
    Ok(command)
}

/// Blender: the environment variable BLENDER, else the newest of the standard installs on Windows.
fn blender() -> Option<PathBuf> {
    find_blender(std::env::var_os("BLENDER"), Path::new(r"C:\Program Files\Blender Foundation"))
}

/// `named` where that is a file, else the newest Blender in `installs`. A BLENDER naming no file (an install moved
/// or removed) is passed over, so that the message says no Blender was found rather than that Blender failed.
fn find_blender(named: Option<OsString>, installs: &Path) -> Option<PathBuf> {
    if let Some(path) = named.map(PathBuf::from).filter(|path| path.is_file()) {
        return Some(path);
    }
    let installs = std::fs::read_dir(installs).ok()?;
    let found = installs.flatten().filter_map(|entry| {
        let name = entry.file_name().into_string().ok()?;
        // "Blender 5.2" → [5, 2], so that 5.10 counts as newer than 5.9.
        let version: Vec<u32> =
            name.strip_prefix("Blender ")?.split('.').map(|n| n.parse().ok()).collect::<Option<_>>()?;
        let exe = entry.path().join("blender.exe");
        exe.is_file().then_some((version, exe))
    });
    found.max_by(|a, b| a.0.cmp(&b.0)).map(|(_, exe)| exe)
}

/// "2026-11-13_08-15-30" for now, in UTC: for names of files saved, so that one does not overwrite the last.
pub fn now_stamp() -> String {
    timestamp(SystemTime::now())
}

/// "2026-11-13_08-15-30" for a time, in UTC.
fn timestamp(time: SystemTime) -> String {
    let seconds = time.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (days, rest) = (seconds / 86_400, seconds % 86_400);
    // Days since 1970 to the civil date (Howard Hinnant's algorithm).
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02}_{:02}-{:02}-{:02}", rest / 3600, rest % 3600 / 60, rest % 60)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn names_the_folder_after_the_date_and_time() {
        assert_eq!(timestamp(UNIX_EPOCH), "1970-01-01_00-00-00");
        // 2024-02-29 23:59:58, a leap day.
        assert_eq!(timestamp(UNIX_EPOCH + Duration::from_secs(1_709_251_198)), "2024-02-29_23-59-58");
    }

    /// A folder of its own for the test, empty.
    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("sim-app-video-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// Two recordings started in the same second get folders of their own (and so videos of their own); they used
    /// to share one, the second writing over the first one's frames.
    #[test]
    fn recordings_started_in_one_second_get_folders_of_their_own() {
        let parent = scratch("folders");
        let now = UNIX_EPOCH + Duration::from_millis(1_709_251_198_250);
        let first = new_folder(&parent, now).unwrap();
        let second = new_folder(&parent, now + Duration::from_millis(500)).unwrap();
        let third = new_folder(&parent, now).unwrap();
        assert_eq!(first, parent.join("2024-02-29_23-59-58"));
        assert_eq!(second, parent.join("2024-02-29_23-59-58_2"));
        assert_eq!(third, parent.join("2024-02-29_23-59-58_3"));
        assert_ne!(first.with_extension("mp4"), second.with_extension("mp4"));
        std::fs::remove_dir_all(&parent).unwrap();
    }

    /// Every frame is cut to the size the first one fixed, even, whether the view later grew, shrank or moved, or
    /// the window got narrower than the cut: the view from its top left, the rest the fill.
    #[test]
    fn frames_keep_the_first_ones_even_size() {
        // A window whose every pixel tells where it is.
        let window = |w: u32, h: u32| {
            (0..h).flat_map(|y| (0..w).flat_map(move |x| [x as u8, y as u8, 0, 255])).collect::<Vec<u8>>()
        };
        let pixel = |out: &[u8], x: usize, y: usize| <[u8; 4]>::try_from(&out[(y * 4 + x) * 4..][..4]).unwrap();
        let fill = [9, 9, 9, 255];
        // The size as `saver` fixes it: the first view's, made even.
        let mut fixed = None;
        let mut size = |view: [u32; 4]| *fixed.get_or_insert([view[2] & !1, view[3] & !1]);
        // The first view, 5 by 3 at (1, 2) in a window 8 by 6: the cut is 4 by 2.
        let first = [1, 2, 5, 3];
        assert_eq!(size(first), [4, 2]);
        let out = cut(&window(8, 6), [8, 6], first, [4, 2], fill);
        assert_eq!((out.len(), pixel(&out, 0, 0), pixel(&out, 3, 1)), (4 * 2 * 4, [1, 2, 0, 255], [4, 3, 0, 255]));
        // Grown and moved: the same size, from the new top left.
        let grown = [0, 1, 7, 5];
        assert_eq!(size(grown), [4, 2]);
        let out = cut(&window(8, 6), [8, 6], grown, [4, 2], fill);
        assert_eq!((out.len(), pixel(&out, 0, 0)), (32, [0, 1, 0, 255]));
        // Shrunk to 3 by 1: padded right and below.
        let out = cut(&window(8, 6), [8, 6], [2, 2, 3, 1], [4, 2], fill);
        assert_eq!(
            (out.len(), pixel(&out, 2, 0), pixel(&out, 3, 0), pixel(&out, 0, 1)),
            (32, [4, 2, 0, 255], fill, fill)
        );
        // The window itself narrower than the cut, and a view reaching past it: nothing read outside the picture.
        let out = cut(&window(3, 1), [3, 1], [1, 0, 9, 9], [4, 2], fill);
        assert_eq!((out.len(), pixel(&out, 1, 0), pixel(&out, 2, 0)), (32, [2, 0, 0, 255], fill));
    }

    /// A BLENDER naming no file falls back to the search; it used to be run and to fail, saying that Blender could
    /// not make the video rather than that none was found.
    #[test]
    fn a_missing_blender_variable_falls_back_to_the_search() {
        let installs = scratch("blender");
        for version in ["Blender 5.9", "Blender 5.10", "Blender 4.2", "Other"] {
            std::fs::create_dir_all(installs.join(version)).unwrap();
            std::fs::write(installs.join(version).join("blender.exe"), b"").unwrap();
        }
        let newest = installs.join("Blender 5.10").join("blender.exe");
        assert_eq!(find_blender(Some(installs.join("gone.exe").into()), &installs), Some(newest.clone()));
        assert_eq!(find_blender(None, &installs), Some(newest));
        let named = installs.join("Blender 4.2").join("blender.exe");
        assert_eq!(find_blender(Some(named.clone().into()), &installs), Some(named));
        assert_eq!(find_blender(Some(installs.join("gone.exe").into()), &installs.join("none")), None);
        std::fs::remove_dir_all(&installs).unwrap();
    }

    /// ffmpeg first, Blender where there is only that, or where ffmpeg failed; with neither the frames stay, and are said to.
    #[test]
    fn the_video_is_made_by_what_there_is() {
        let (f, b) = (PathBuf::from("ffmpeg"), PathBuf::from("blender"));
        assert_eq!(
            encoders(Some(f.clone()), Some(b.clone())),
            [Encoder::Ffmpeg(f.clone()), Encoder::Blender(b.clone())]
        );
        assert_eq!(encoders(None, Some(b.clone())), [Encoder::Blender(b)]);
        assert_eq!(encoders(None, None), []);
        let folder = scratch("encoders");
        assert_eq!(encode(&folder, 30, &[]).0, "ui-video-frames");
        // Neither starts (no frames for the one, no such program for the other): said, and no half video.
        let gone = folder.join("gone.exe");
        assert_eq!(encode(&folder, 30, &[Encoder::Ffmpeg(f), Encoder::Blender(gone)]).0, "ui-video-failed");
        assert!(!folder.with_extension("mp4").exists());
        // A file of that name that is there already stays as it is.
        std::fs::write(folder.with_extension("mp4"), "mine").unwrap();
        assert_eq!(encode(&folder, 30, &[Encoder::Ffmpeg("ffmpeg".into())]).0, "ui-video-failed");
        assert_eq!(std::fs::read(folder.with_extension("mp4")).unwrap(), b"mine");
        std::fs::remove_file(folder.with_extension("mp4")).unwrap();
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// Frames 3, 4 and 7 are five moments: 3, 4, 4, 4, 7. At 60 a second that is a video of 5/60 = 0.083 s, which ffprobe
    /// reads back where this computer has ffmpeg.
    #[test]
    fn missing_frames_are_held_and_the_video_keeps_time() {
        assert_eq!(listed(vec![7, 3, 4]), [3, 4, 4, 4, 7]);
        assert_eq!(listed(vec![5]), [5]);
        assert!(listed(Vec::new()).is_empty());
        let Some(ffmpeg) = crate::film::find_ffmpeg(None) else { return eprintln!("no ffmpeg here: not tested") };
        let folder = scratch("held");
        for n in [3u8, 4, 7] {
            let picture = [n * 30, 90, 10, 255].repeat(64 * 48);
            crate::film::save_png(&folder.join(format!("{n:06}.png")), [64, 48], picture).unwrap();
        }
        let (key, video) = encode(&folder, 60, &[Encoder::Ffmpeg(ffmpeg.clone())]);
        assert_eq!(key, "ui-video-saved", "{video}");
        let asked =
            ["-v", "error", "-count_frames", "-show_entries", "stream=nb_read_frames,r_frame_rate", "-of", "csv=p=0"];
        let probe = ffmpeg.with_file_name(format!("ffprobe{}", std::env::consts::EXE_SUFFIX));
        if let Ok(said) = Command::new(probe).args(asked).arg(&video).output() {
            assert_eq!(String::from_utf8_lossy(&said.stdout).trim(), "60/1,5");
        }
        std::fs::remove_file(video).unwrap();
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// A stall of 3 frame numbers (7, 8, 9) writes the first and the last only: 2 files, not 3 (a 60 s stall is 2,
    /// not 1800); the script holds 7 over 8.
    #[test]
    fn a_stalled_window_writes_two_frames() {
        let folder = scratch("repeat");
        save_numbered(&folder, 7..10, |file| std::fs::write(file, b"picture").map_err(|e| e.to_string())).unwrap();
        assert!(folder.join("000007.png").exists() && folder.join("000009.png").exists());
        assert!(!folder.join("000008.png").exists() && !folder.join("000010.png").exists());
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
