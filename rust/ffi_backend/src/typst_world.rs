use std::collections::HashMap;
use std::fs;
use std::io::{BufReader, BufWriter};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};
use std::time::UNIX_EPOCH;

use serde::{Deserialize, Serialize};
use typst::diag::{FileError, FileResult};
use typst::foundations::{Bytes, Datetime, Duration};
use typst::layout::Abs;
use typst::syntax::{FileId, RootedPath, Source, VirtualPath, VirtualRoot};
use typst::text::{Font, FontBook, FontInfo};
use typst::utils::LazyHash;
use typst::{Library, LibraryExt, World};
use typst_kit::datetime::Time;
use typst_kit::downloader::SystemDownloader;
use typst_kit::fonts::{FontPath, FontStore};
use typst_kit::packages::SystemPackages;
use typst_layout::PagedDocument;
use typst_svg::SvgOptions;

const FONT_CACHE_MAGIC: u32 = 0x5446_4E54; // "TFNT"
const FONT_CACHE_VERSION: u32 = 2;

#[derive(Serialize, Deserialize)]
struct CachedFontEntry {
    path: PathBuf,
    index: u32,
    info: FontInfo,
}

#[derive(Serialize, Deserialize)]
struct CachedTypstFonts {
    magic: u32,
    version: u32,
    dir_fingerprint: u64,
    entries: Vec<CachedFontEntry>,
}

fn fnv1a_update(h: &mut u64, bytes: &[u8]) {
    for &b in bytes {
        *h ^= b as u64;
        *h = h.wrapping_mul(1099511628211);
    }
}

fn hash_font_dir_tree(dir: &Path, h: &mut u64) {
    let Ok(meta) = fs::metadata(dir) else {
        return;
    };
    fnv1a_update(h, dir.to_string_lossy().as_bytes());
    if let Ok(mtime) = meta.modified()
        && let Ok(dur) = mtime.duration_since(UNIX_EPOCH)
    {
        fnv1a_update(h, &dur.as_secs().to_le_bytes());
        fnv1a_update(h, &dur.subsec_nanos().to_le_bytes());
    }
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    let mut subdirs: Vec<PathBuf> = Vec::new();
    for entry in entries.flatten() {
        let p = entry.path();
        if let Ok(ft) = entry.file_type()
            && ft.is_dir()
        {
            subdirs.push(p);
        }
    }
    subdirs.sort();
    for sub in subdirs {
        hash_font_dir_tree(&sub, h);
    }
}

fn system_font_dir_fingerprint() -> u64 {
    let mut h: u64 = 14695981039346656037;
    let mut dirs: Vec<PathBuf> = vec![
        PathBuf::from("/usr/share/fonts"),
        PathBuf::from("/usr/local/share/fonts"),
    ];
    if let Ok(home) = std::env::var("HOME")
        && !home.is_empty()
    {
        let hp = PathBuf::from(home);
        dirs.push(hp.join(".local/share/fonts"));
        dirs.push(hp.join(".fonts"));
    }
    for d in &dirs {
        hash_font_dir_tree(d, &mut h);
    }
    h
}

fn typst_font_cache_path() -> PathBuf {
    let base = if let Ok(home) = std::env::var("HOME")
        && !home.is_empty()
    {
        PathBuf::from(home).join(".StuCanvas/cache")
    } else {
        std::env::temp_dir().join("stucanvas_cache")
    };
    base.join("typst_fonts_v1.bin")
}

fn fingerprint_font_files(mut hash: u64, entries: &[CachedFontEntry]) -> Option<u64> {
    use std::os::unix::fs::MetadataExt;

    for entry in entries {
        let meta = fs::metadata(&entry.path).ok()?;
        fnv1a_update(&mut hash, &meta.dev().to_le_bytes());
        fnv1a_update(&mut hash, &meta.ino().to_le_bytes());
        fnv1a_update(&mut hash, &meta.len().to_le_bytes());
        fnv1a_update(&mut hash, &meta.ctime().to_le_bytes());
        fnv1a_update(&mut hash, &meta.ctime_nsec().to_le_bytes());
    }
    Some(hash)
}

fn load_system_fonts_cached(fonts: &mut FontStore) {
    let fp = system_font_dir_fingerprint();
    let cache_path = typst_font_cache_path();
    if let Ok(file) = fs::File::open(&cache_path)
        && let Ok(cached) = bincode::deserialize_from::<_, CachedTypstFonts>(BufReader::new(file))
        && cached.magic == FONT_CACHE_MAGIC
        && cached.version == FONT_CACHE_VERSION
        && !cached.entries.is_empty()
        && fingerprint_font_files(fp, &cached.entries) == Some(cached.dir_fingerprint)
    {
        for e in cached.entries {
            fonts.push((FontPath { path: e.path, index: e.index }, e.info));
        }
        return;
    }

    let mut entries = Vec::new();
    for (fp_entry, info) in typst_kit::fonts::system() {
        entries.push(CachedFontEntry {
            path: fp_entry.path.clone(),
            index: fp_entry.index,
            info: info.clone(),
        });
        fonts.push((fp_entry, info));
    }

    if !entries.is_empty()
        && let Some(fingerprint) = fingerprint_font_files(fp, &entries)
    {
        if let Some(parent) = cache_path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        if let Ok(file) = fs::File::create(&cache_path) {
            let payload = CachedTypstFonts {
                magic: FONT_CACHE_MAGIC,
                version: FONT_CACHE_VERSION,
                dir_fingerprint: fingerprint,
                entries,
            };
            let _ = bincode::serialize_into(BufWriter::new(file), &payload);
        }
    }
}

struct SharedTypstResources {
    library: LazyHash<Library>,
    fonts: FontStore,
    packages: SystemPackages,
    time: Time,
}

fn shared_resources() -> &'static SharedTypstResources {
    static RES: OnceLock<SharedTypstResources> = OnceLock::new();
    RES.get_or_init(|| {
        let mut fonts = FontStore::new();
        fonts.extend(typst_kit::fonts::embedded());
        load_system_fonts_cached(&mut fonts);
        let packages = SystemPackages::new(SystemDownloader::new("StuCanvas-Typst/0.15"));
        SharedTypstResources {
            library: LazyHash::new(Library::default()),
            fonts,
            packages,
            time: Time::system(),
        }
    })
}

struct FileSlot {
    source: Option<Source>,
    file: Option<Bytes>,
}

pub struct StuCanvasTypstWorld {
    res: &'static SharedTypstResources,
    root: PathBuf,
    main_id: FileId,
    main_source: Source,
    slots: Mutex<HashMap<FileId, FileSlot>>,
}

impl StuCanvasTypstWorld {
    pub fn from_source(source_text: String, root_dir: Option<&Path>) -> Self {
        let root = root_dir
            .map(PathBuf::from)
            .or_else(|| std::env::current_dir().ok())
            .unwrap_or_else(|| PathBuf::from("."));
        let vpath = VirtualPath::new("main.typ")
            .unwrap_or_else(|_| panic!("invalid virtual path"));
        let main_id = FileId::new(RootedPath::new(VirtualRoot::Project, vpath));
        let main_source = Source::new(main_id, source_text);
        Self {
            res: shared_resources(),
            root,
            main_id,
            main_source,
            slots: Mutex::new(HashMap::new()),
        }
    }

    pub fn from_file(path: &Path) -> Result<Self, String> {
        let abs = if path.is_absolute() {
            path.to_path_buf()
        } else {
            std::env::current_dir()
                .map_err(|e| format!("current_dir failed: {e}"))?
                .join(path)
        };
        let text = fs::read_to_string(&abs)
            .map_err(|e| format!("failed to read typst file '{}': {e}", abs.display()))?;
        let root = abs.parent().map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
        let file_name = abs
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("main.typ");
        let vpath = VirtualPath::new(file_name)
            .map_err(|e| format!("invalid typst file virtual path '{file_name}': {e:?}"))?;
        let main_id = FileId::new(RootedPath::new(VirtualRoot::Project, vpath));
        let main_source = Source::new(main_id, text);
        Ok(Self {
            res: shared_resources(),
            root,
            main_id,
            main_source,
            slots: Mutex::new(HashMap::new()),
        })
    }

    fn read_file_bytes(&self, id: FileId) -> FileResult<Bytes> {
        let path = match id.root() {
            VirtualRoot::Package(spec) => {
                let pkg_root = self
                    .res
                    .packages
                    .obtain(spec)
                    .map_err(FileError::Package)?;
                id.vpath()
                    .realize(pkg_root.path())
                    .map_err(|_| FileError::AccessDenied)?
            }
            VirtualRoot::Project => id
                .vpath()
                .realize(&self.root)
                .map_err(|_| FileError::AccessDenied)?,
        };
        let data = fs::read(&path).map_err(|e| FileError::from_io(e, &path))?;
        Ok(Bytes::new(data))
    }
}

impl World for StuCanvasTypstWorld {
    fn library(&self) -> &LazyHash<Library> {
        &self.res.library
    }

    fn book(&self) -> &LazyHash<FontBook> {
        self.res.fonts.book()
    }

    fn main(&self) -> FileId {
        self.main_id
    }

    fn source(&self, id: FileId) -> FileResult<Source> {
        if id == self.main_id {
            return Ok(self.main_source.clone());
        }
        let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(slot) = slots.get(&id)
            && let Some(src) = &slot.source
        {
            return Ok(src.clone());
        }
        let bytes = self.read_file_bytes(id)?;
        let text = std::str::from_utf8(bytes.as_slice())
            .map_err(|_| FileError::InvalidUtf8)?
            .to_owned();
        let src = Source::new(id, text);
        slots.insert(
            id,
            FileSlot {
                source: Some(src.clone()),
                file: Some(bytes),
            },
        );
        Ok(src)
    }

    fn file(&self, id: FileId) -> FileResult<Bytes> {
        if id == self.main_id {
            return Ok(Bytes::from_string(self.main_source.text().to_owned()));
        }
        let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(slot) = slots.get(&id)
            && let Some(bytes) = &slot.file
        {
            return Ok(bytes.clone());
        }
        let bytes = self.read_file_bytes(id)?;
        slots.insert(
            id,
            FileSlot {
                source: None,
                file: Some(bytes.clone()),
            },
        );
        Ok(bytes)
    }

    fn font(&self, index: usize) -> Option<Font> {
        self.res.fonts.font(index)
    }

    fn today(&self, offset: Option<Duration>) -> Option<Datetime> {
        self.res.time.today(offset)
    }
}

pub fn compile_world_to_svg(world: &StuCanvasTypstWorld, page_index: i32) -> Result<String, String> {
    let warned = typst::compile::<PagedDocument>(world);
    let doc = warned.output.map_err(|errs| {
        errs.iter()
            .map(|d| d.message.to_string())
            .collect::<Vec<_>>()
            .join("; ")
    })?;
    let pages = doc.pages();
    if pages.is_empty() {
        return Err("Typst compiled 0 pages".to_owned());
    }
    if page_index < 0 {
        Ok(typst_svg::svg_merged(&doc, &SvgOptions::default(), Abs::pt(0.0)))
    } else {
        let idx = page_index as usize;
        if idx >= pages.len() {
            return Err(format!(
                "Typst page index {} out of range (total pages: {})",
                idx,
                pages.len()
            ));
        }
        Ok(typst_svg::svg(&pages[idx], &SvgOptions::default()))
    }
}
