use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use typst::diag::{FileError, FileResult};
use typst::foundations::{Bytes, Datetime, Duration};
use typst::layout::Abs;
use typst::syntax::{FileId, RootedPath, Source, VirtualPath, VirtualRoot};
use typst::text::{Font, FontBook};
use typst::utils::LazyHash;
use typst::{Library, LibraryExt, World};
use typst_kit::datetime::Time;
use typst_kit::downloader::SystemDownloader;
use typst_kit::fonts::FontStore;
use typst_kit::packages::SystemPackages;
use typst_layout::PagedDocument;
use typst_svg::SvgOptions;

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
        fonts.extend(typst_kit::fonts::system());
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
