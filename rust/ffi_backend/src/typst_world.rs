use std::collections::{HashMap, HashSet, VecDeque};
use std::fs;
use std::hash::{Hash, Hasher};
use std::io::{BufReader, BufWriter};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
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

struct FileStamp {
    secs: u64,
    nanos: u32,
    len: u64,
}

fn file_stamp(path: &Path) -> Option<FileStamp> {
    let meta = fs::metadata(path).ok()?;
    let dur = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok());
    Some(FileStamp {
        secs: dur.map(|d| d.as_secs()).unwrap_or(0),
        nanos: dur.map(|d| d.subsec_nanos()).unwrap_or(0),
        len: meta.len(),
    })
}

impl PartialEq for FileStamp {
    fn eq(&self, other: &Self) -> bool {
        self.secs == other.secs && self.nanos == other.nanos && self.len == other.len
    }
}

struct FileSlot {
    stamp: Option<FileStamp>,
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
        let root = resolve_root_dir(root_dir);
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
        let abs = resolve_abs_file(path)?;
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

    /// Incrementally update main source in place so Typst's `comemo` reuses
    /// unchanged syntax/layout/shaping memoized computations across frames.
    fn update_main_source(&mut self, new_text: &str) {
        if self.main_source.text() != new_text {
            self.main_source.replace(new_text);
        }
    }

    fn resolve_slot_path(&self, id: FileId) -> FileResult<PathBuf> {
        match id.root() {
            VirtualRoot::Package(spec) => {
                let pkg_root = self
                    .res
                    .packages
                    .obtain(spec)
                    .map_err(FileError::Package)?;
                id.vpath()
                    .realize(pkg_root.path())
                    .map_err(|_| FileError::AccessDenied)
            }
            VirtualRoot::Project => id
                .vpath()
                .realize(&self.root)
                .map_err(|_| FileError::AccessDenied),
        }
    }

    fn read_file_bytes_with_stamp(&self, id: FileId) -> FileResult<(PathBuf, Bytes, Option<FileStamp>)> {
        let path = self.resolve_slot_path(id)?;
        let stamp = file_stamp(&path);
        let data = fs::read(&path).map_err(|e| FileError::from_io(e, &path))?;
        Ok((path, Bytes::new(data), stamp))
    }
}

fn resolve_root_dir(root_dir: Option<&Path>) -> PathBuf {
    root_dir
        .map(PathBuf::from)
        .or_else(|| std::env::current_dir().ok())
        .unwrap_or_else(|| PathBuf::from("."))
}

fn resolve_abs_file(path: &Path) -> Result<PathBuf, String> {
    if path.is_absolute() {
        Ok(path.to_path_buf())
    } else {
        Ok(std::env::current_dir()
            .map_err(|e| format!("current_dir failed: {e}"))?
            .join(path))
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
        let path = self.resolve_slot_path(id)?;
        let cur_stamp = file_stamp(&path);
        let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(slot) = slots.get_mut(&id)
            && slot.stamp == cur_stamp
        {
            if let Some(src) = &slot.source {
                return Ok(src.clone());
            }
            if let Some(bytes) = &slot.file {
                let text = std::str::from_utf8(bytes.as_slice())
                    .map_err(|_| FileError::InvalidUtf8)?
                    .to_owned();
                let src = Source::new(id, text);
                slot.source = Some(src.clone());
                return Ok(src);
            }
        }
        let (_path, bytes, stamp) = self.read_file_bytes_with_stamp(id)?;
        let text = std::str::from_utf8(bytes.as_slice())
            .map_err(|_| FileError::InvalidUtf8)?
            .to_owned();
        let src = if let Some(prev) = slots.get_mut(&id).and_then(|s| s.source.as_mut()) {
            prev.replace(&text);
            prev.clone()
        } else {
            Source::new(id, text)
        };
        slots.insert(
            id,
            FileSlot {
                stamp,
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
        let path = self.resolve_slot_path(id)?;
        let cur_stamp = file_stamp(&path);
        let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(slot) = slots.get(&id)
            && slot.stamp == cur_stamp
            && let Some(bytes) = &slot.file
        {
            return Ok(bytes.clone());
        }
        let (_path, bytes, stamp) = self.read_file_bytes_with_stamp(id)?;
        slots.insert(
            id,
            FileSlot {
                stamp,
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

// Keep Typst's native label and expose it as a standard SVG ID for usvg.
fn add_typst_label_ids(svg: String) -> Result<String, String> {
    const LABEL: &str = "data-typst-label";
    if !svg.contains(LABEL) {
        return Ok(svg);
    }
    let doc = usvg::roxmltree::Document::parse(&svg)
        .map_err(|err| format!("Could not read Typst SVG labels: {err}"))?;
    let mut used_ids: HashSet<String> = doc
        .descendants()
        .filter_map(|node| node.attribute("id").map(str::to_owned))
        .collect();
    let groups = doc.descendants().filter(|node| {
        node.has_tag_name(("http://www.w3.org/2000/svg", "g")) && !node.has_attribute("id")
    });
    let labels: Vec<_> = groups
        .filter_map(|node| node.attribute_node(LABEL))
        .filter(|label| !label.value().is_empty())
        .map(|label| {
            // SVG IDs cannot contain ASCII whitespace.
            let id = label.value().replace([' ', '\t', '\n', '\r'], "_");
            (label.range().end, id)
        })
        .collect();
    let reserved: HashSet<_> = labels.iter().map(|(_, id)| id.as_str()).collect();
    let mut next_suffix = HashMap::<&str, usize>::new();
    let mut insertions = Vec::with_capacity(labels.len());
    for (offset, base) in &labels {
        let mut id = base.clone();
        if !used_ids.insert(id.clone()) {
            let suffix = next_suffix.entry(base).or_insert(2);
            loop {
                id = format!("{base}-{suffix}");
                *suffix += 1;
                if !reserved.contains(id.as_str()) && used_ids.insert(id.clone()) {
                    break;
                }
            }
        }
        let escaped = id.replace('&', "&amp;").replace('<', "&lt;").replace('"', "&quot;");
        insertions.push((*offset, format!(" id=\"{escaped}\"")));
    }
    if insertions.is_empty() {
        return Ok(svg);
    }
    let extra_bytes: usize = insertions.iter().map(|(_, attr)| attr.len()).sum();
    let mut output = String::with_capacity(svg.len() + extra_bytes);
    let mut start = 0;
    for (offset, attr) in insertions {
        output.push_str(&svg[start..offset]);
        output.push_str(&attr);
        start = offset;
    }
    output.push_str(&svg[start..]);
    Ok(output)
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
        comemo::evict(10);
        return Err("Typst compiled 0 pages".to_owned());
    }
    let res = if page_index < 0 {
        Ok(typst_svg::svg_merged(&doc, &SvgOptions::default(), Abs::pt(0.0)))
    } else {
        let idx = page_index as usize;
        if idx >= pages.len() {
            Err(format!(
                "Typst page index {} out of range (total pages: {})",
                idx,
                pages.len()
            ))
        } else {
            Ok(typst_svg::svg(&pages[idx], &SvgOptions::default()))
        }
    };
    comemo::evict(10);
    res.and_then(add_typst_label_ids)
}

#[derive(Clone, Eq, PartialEq, Hash)]
struct SvgCacheKey {
    source_hash: u64,
    source_len: usize,
    root: PathBuf,
    main_name: String,
    page_index: i32,
}

struct SvgCacheEntry {
    source: Arc<str>,
    svg: Arc<str>,
}

struct SvgLruCache {
    max_entries: usize,
    max_bytes: usize,
    cur_bytes: usize,
    order: VecDeque<SvgCacheKey>,
    map: HashMap<SvgCacheKey, SvgCacheEntry>,
}

impl SvgLruCache {
    fn new(max_entries: usize, max_bytes: usize) -> Self {
        Self {
            max_entries,
            max_bytes,
            cur_bytes: 0,
            order: VecDeque::new(),
            map: HashMap::new(),
        }
    }

    fn get(&mut self, key: &SvgCacheKey, source_text: &str) -> Option<String> {
        let entry = self.map.get(key)?;
        if entry.source.as_ref() != source_text {
            return None;
        }
        let svg = entry.svg.as_ref().to_owned();
        if let Some(pos) = self.order.iter().position(|k| k == key) {
            self.order.remove(pos);
        }
        self.order.push_back(key.clone());
        Some(svg)
    }

    fn insert(&mut self, key: SvgCacheKey, source_text: &str, svg: &str) {
        let entry_bytes = source_text.len() + svg.len();
        if entry_bytes > self.max_bytes {
            return;
        }
        if let Some(old) = self.map.remove(&key) {
            self.cur_bytes = self.cur_bytes.saturating_sub(old.source.len() + old.svg.len());
            if let Some(pos) = self.order.iter().position(|k| k == &key) {
                self.order.remove(pos);
            }
        }
        while (self.map.len() >= self.max_entries || self.cur_bytes + entry_bytes > self.max_bytes)
            && let Some(evict_key) = self.order.pop_front()
        {
            if let Some(old) = self.map.remove(&evict_key) {
                self.cur_bytes = self.cur_bytes.saturating_sub(old.source.len() + old.svg.len());
            }
        }
        self.cur_bytes += entry_bytes;
        self.map.insert(
            key.clone(),
            SvgCacheEntry {
                source: Arc::from(source_text),
                svg: Arc::from(svg),
            },
        );
        self.order.push_back(key);
    }
}

fn svg_cache() -> &'static Mutex<SvgLruCache> {
    static CACHE: OnceLock<Mutex<SvgLruCache>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(SvgLruCache::new(128, 24 * 1024 * 1024)))
}

#[derive(Clone, Eq, PartialEq, Hash)]
struct WorldKey {
    root: PathBuf,
    main_name: String,
}

struct WorldPool {
    max_worlds: usize,
    order: VecDeque<WorldKey>,
    worlds: HashMap<WorldKey, StuCanvasTypstWorld>,
}

impl WorldPool {
    fn new(max_worlds: usize) -> Self {
        Self {
            max_worlds,
            order: VecDeque::new(),
            worlds: HashMap::new(),
        }
    }

    fn compile_incremental(
        &mut self,
        root: PathBuf,
        main_name: &str,
        source_text: &str,
        page_index: i32,
    ) -> Result<(String, bool), String> {
        let key = WorldKey {
            root: root.clone(),
            main_name: main_name.to_owned(),
        };
        if let Some(pos) = self.order.iter().position(|k| k == &key) {
            self.order.remove(pos);
        } else if !self.worlds.contains_key(&key) {
            while self.worlds.len() >= self.max_worlds
                && let Some(old_key) = self.order.pop_front()
            {
                self.worlds.remove(&old_key);
            }
            let vpath = VirtualPath::new(main_name)
                .map_err(|e| format!("invalid typst virtual path '{main_name}': {e:?}"))?;
            let main_id = FileId::new(RootedPath::new(VirtualRoot::Project, vpath));
            let world = StuCanvasTypstWorld {
                res: shared_resources(),
                root,
                main_id,
                main_source: Source::new(main_id, source_text.to_owned()),
                slots: Mutex::new(HashMap::new()),
            };
            self.worlds.insert(key.clone(), world);
        }
        self.order.push_back(key.clone());

        let world = self.worlds.get_mut(&key).expect("world just inserted");
        world.update_main_source(source_text);
        // Discover dependencies from actual World accesses, including nested
        // imports and aliased read/image calls. Never reuse old file stamps
        // across compiles (an in-place rewrite can preserve length and mtime).
        world.slots.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        let svg = compile_world_to_svg(world, page_index)?;
        let standalone = world.slots.get_mut().unwrap_or_else(|e| e.into_inner()).is_empty();
        Ok((svg, standalone))
    }
}

fn world_pool() -> &'static Mutex<WorldPool> {
    static POOL: OnceLock<Mutex<WorldPool>> = OnceLock::new();
    POOL.get_or_init(|| Mutex::new(WorldPool::new(16)))
}

fn hash_source(s: &str) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    s.hash(&mut h);
    h.finish()
}

pub fn compile_str_incremental_to_svg(
    source_text: &str,
    root_dir: Option<&Path>,
    page_index: i32,
) -> Result<String, String> {
    let root = resolve_root_dir(root_dir);
    let cache_key = SvgCacheKey {
        source_hash: hash_source(source_text),
        source_len: source_text.len(),
        root: root.clone(),
        main_name: "main.typ".to_owned(),
        page_index,
    };
    {
        let mut cache = svg_cache().lock().unwrap_or_else(|e| e.into_inner());
        if let Some(hit) = cache.get(&cache_key, source_text) {
            return Ok(hit);
        }
    }

    let (svg, standalone) = {
        let mut pool = world_pool().lock().unwrap_or_else(|e| e.into_inner());
        pool.compile_incremental(root, "main.typ", source_text, page_index)?
    };
    if standalone {
        let mut cache = svg_cache().lock().unwrap_or_else(|e| e.into_inner());
        cache.insert(cache_key, source_text, &svg);
    }
    Ok(svg)
}

pub enum FileCompileError {
    Io(String),
    Compile(String),
}

pub fn compile_file_incremental_to_svg(
    path: &Path,
    page_index: i32,
) -> Result<String, FileCompileError> {
    let abs = resolve_abs_file(path).map_err(FileCompileError::Io)?;
    let text = fs::read_to_string(&abs)
        .map_err(|e| FileCompileError::Io(format!("failed to read typst file '{}': {e}", abs.display())))?;
    let root = abs.parent().map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
    let file_name = abs
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("main.typ")
        .to_owned();

    let cache_key = SvgCacheKey {
        source_hash: hash_source(&text),
        source_len: text.len(),
        root: root.clone(),
        main_name: file_name.clone(),
        page_index,
    };
    {
        let mut cache = svg_cache().lock().unwrap_or_else(|e| e.into_inner());
        if let Some(hit) = cache.get(&cache_key, &text) {
            return Ok(hit);
        }
    }

    let (svg, standalone) = {
        let mut pool = world_pool().lock().unwrap_or_else(|e| e.into_inner());
        pool.compile_incremental(root, &file_name, &text, page_index)
            .map_err(FileCompileError::Compile)?
    };
    if standalone {
        let mut cache = svg_cache().lock().unwrap_or_else(|e| e.into_inner());
        cache.insert(cache_key, &text, &svg);
    }
    Ok(svg)
}
