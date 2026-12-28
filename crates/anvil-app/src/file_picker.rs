//! Non-blocking native OS file picker integration via `rfd` (XDG Desktop Portal on Linux,
//! native dialogs on macOS and Windows).

use anvil_core::{ExportFormat, ExportLayout};
use eframe::egui;
use std::path::PathBuf;
use std::sync::mpsc;

/// Parameters for launching a native open or save file dialog.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FilePickRequest {
    OpenScript {
        start_dir: Option<PathBuf>,
    },
    SaveScript {
        start_dir: Option<PathBuf>,
        default_name: String,
    },
    ExportModel {
        format: ExportFormat,
        include_payloads: bool,
        layout: ExportLayout,
        start_dir: Option<PathBuf>,
        default_name: String,
    },
    ExportGuide {
        start_dir: Option<PathBuf>,
        default_name: String,
    },
}

impl FilePickRequest {
    pub fn purpose(&self) -> FilePickPurpose {
        match self {
            Self::OpenScript { .. } => FilePickPurpose::OpenScript,
            Self::SaveScript { .. } => FilePickPurpose::SaveScript,
            Self::ExportModel {
                format,
                include_payloads,
                layout,
                ..
            } => FilePickPurpose::ExportModel {
                format: *format,
                include_payloads: *include_payloads,
                layout: *layout,
            },
            Self::ExportGuide { .. } => FilePickPurpose::ExportGuide,
        }
    }
}

/// Action to run once the native file picker returns a chosen path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilePickPurpose {
    OpenScript,
    SaveScript,
    ExportModel {
        format: ExportFormat,
        include_payloads: bool,
        layout: ExportLayout,
    },
    ExportGuide,
}

/// Handle to an in-flight background native file dialog.
pub struct PendingFilePick {
    pub purpose: FilePickPurpose,
    rx: mpsc::Receiver<Option<PathBuf>>,
}

impl PendingFilePick {
    pub fn try_recv(&self) -> Result<Option<PathBuf>, mpsc::TryRecvError> {
        self.rx.try_recv()
    }

    #[cfg(test)]
    pub fn resolved(purpose: FilePickPurpose, path: Option<PathBuf>) -> Self {
        let (tx, rx) = mpsc::channel();
        let _ = tx.send(path);
        Self { purpose, rx }
    }
}

/// Picks a sensible starting directory for a file dialog: the active file's folder if any,
/// otherwise `./examples` when opening scripts from the repository root, else the working directory.
pub fn default_start_dir(current_file: Option<&PathBuf>, prefer_examples: bool) -> Option<PathBuf> {
    if let Some(dir) = current_file
        .and_then(|path| path.parent())
        .filter(|dir| !dir.as_os_str().is_empty() && dir.is_dir())
    {
        return Some(dir.to_path_buf());
    }
    if prefer_examples {
        let examples = PathBuf::from("examples");
        if examples.is_dir() {
            return Some(examples);
        }
    }
    std::env::current_dir().ok().filter(|dir| dir.is_dir())
}

/// Launches the OS file picker on a background thread so the GUI keeps rendering smoothly.
pub fn spawn_native_picker(ctx: &egui::Context, request: FilePickRequest) -> PendingFilePick {
    let purpose = request.purpose();
    let (tx, rx) = mpsc::channel();
    let ctx = ctx.clone();

    std::thread::spawn(move || {
        let picked = run_dialog(request);
        let _ = tx.send(picked);
        ctx.request_repaint();
    });

    PendingFilePick { purpose, rx }
}

fn run_dialog(request: FilePickRequest) -> Option<PathBuf> {
    match request {
        FilePickRequest::OpenScript { start_dir } => {
            let mut dialog = rfd::FileDialog::new()
                .set_title("Open Anvil Script")
                .add_filter("Anvil CAD Script", &["js"]);
            if let Some(dir) = start_dir.filter(|d| d.is_dir()) {
                dialog = dialog.set_directory(dir);
            }
            dialog.pick_file()
        }
        FilePickRequest::SaveScript {
            start_dir,
            default_name,
        } => {
            let mut dialog = rfd::FileDialog::new()
                .set_title("Save Anvil Script")
                .set_file_name(&default_name)
                .add_filter("Anvil CAD Script", &["js"]);
            if let Some(dir) = start_dir.filter(|d| d.is_dir()) {
                dialog = dialog.set_directory(dir);
            }
            dialog.save_file()
        }
        FilePickRequest::ExportModel {
            format,
            start_dir,
            default_name,
            ..
        } => {
            let (title, filter_name, ext) = match format {
                ExportFormat::Stl => ("Export Binary STL", "STL Mesh", "stl"),
                ExportFormat::ThreeMf => ("Export 3MF Assembly", "3MF Model", "3mf"),
            };
            let mut dialog = rfd::FileDialog::new()
                .set_title(title)
                .set_file_name(&default_name)
                .add_filter(filter_name, &[ext]);
            if let Some(dir) = start_dir.filter(|d| d.is_dir()) {
                dialog = dialog.set_directory(dir);
            }
            dialog.save_file()
        }
        FilePickRequest::ExportGuide {
            start_dir,
            default_name,
        } => {
            let mut dialog = rfd::FileDialog::new()
                .set_title("Export Build Guide")
                .set_file_name(&default_name)
                .add_filter("Markdown", &["md"]);
            if let Some(dir) = start_dir.filter(|d| d.is_dir()) {
                dialog = dialog.set_directory(dir);
            }
            dialog.save_file()
        }
    }
}
