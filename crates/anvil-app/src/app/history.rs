//! Undo and redo of design changes.

use super::{AnvilApp, Commit, Intent, SUPERSEDED};
use anvil_core::ParamOverrides;
use eframe::egui::{self, Key, Modifiers};
use std::path::PathBuf;

/// Design changes that can be undone.
pub const MAX_UNDO_STEPS: usize = 50;

/// The script and parameters of a design, and where the script is from.
#[derive(Debug, Clone)]
pub struct Snapshot {
    script: String,
    params: ParamOverrides,
    document_id: u64,
    file: Option<PathBuf>,
    example_id: Option<&'static str>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Direction {
    Undo,
    Redo,
}

/// Designs before and after the one on screen, with the nearest ones last.
#[derive(Debug, Default)]
pub struct History {
    undo: Vec<Snapshot>,
    redo: Vec<Snapshot>,
}

impl History {
    /// Notes that the design `before` was changed.
    fn record(&mut self, before: Snapshot) {
        self.redo.clear();
        self.undo.push(before);
        if self.undo.len() > MAX_UNDO_STEPS {
            self.undo.remove(0);
        }
    }

    fn next(&self, direction: Direction) -> Option<&Snapshot> {
        match direction {
            Direction::Undo => self.undo.last(),
            Direction::Redo => self.redo.last(),
        }
    }

    /// Notes that the next design in `direction` took the place of `current`.
    fn advance(&mut self, direction: Direction, current: Snapshot) {
        let (from, to) = match direction {
            Direction::Undo => (&mut self.undo, &mut self.redo),
            Direction::Redo => (&mut self.redo, &mut self.undo),
        };
        from.pop();
        to.push(current);
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
}

impl AnvilApp {
    pub(super) fn snapshot(&self) -> Snapshot {
        Snapshot {
            script: self.active_script.clone(),
            params: self.params.clone(),
            document_id: self.document_id,
            file: self.current_file.clone(),
            example_id: self.active_example_id,
        }
    }

    fn shows(&self, snapshot: &Snapshot) -> bool {
        snapshot.script == self.active_script && snapshot.params == self.params
    }

    /// Makes the change from `before` to the current design undoable, if there is any. Returns
    /// whether there is. The empty start has no script to go back to, so leaving it is not undoable.
    pub(super) fn record_change(&mut self, before: Snapshot) -> bool {
        self.param_gesture = None;
        let changed = !self.shows(&before) && !before.script.trim().is_empty();
        if changed {
            self.history.record(before);
        }
        changed
    }

    /// Like [`Self::record_change`], for a parameter edit that may be part of a longer `gesture` on
    /// that parameter. All edits of a gesture are undone at once.
    pub(super) fn record_param_change(&mut self, before: Snapshot, gesture: Option<&str>) {
        if gesture.is_none() || self.param_gesture.as_deref() != gesture {
            if self.record_change(before) {
                self.param_gesture = gesture.map(str::to_owned);
            }
        } else if self.history.undo.last().is_some_and(|s| self.shows(s)) {
            // Back where the gesture began, which leaves nothing to undo.
            self.history.undo.pop();
            self.param_gesture = None;
        }
    }

    /// Makes the next parameter edit start a new undo step.
    pub(crate) fn end_param_gesture(&mut self) {
        self.param_gesture = None;
    }

    /// Notes that the script on screen has nothing to do with the previous file or example.
    pub(super) fn start_document(&mut self, file: Option<PathBuf>, example: Option<&'static str>) {
        self.last_document_id += 1;
        self.document_id = self.last_document_id;
        self.current_file = file;
        self.active_example_id = example;
    }

    pub(crate) fn undo(&mut self) {
        self.travel(Direction::Undo);
    }

    pub(crate) fn redo(&mut self) {
        self.travel(Direction::Redo);
    }

    fn travel(&mut self, direction: Direction) {
        let Some(target) = self.history.next(direction).cloned() else {
            return;
        };
        let current = self.snapshot();
        // A file that the same document was saved to in the meantime is still the right one.
        let reopens = target.document_id != self.document_id;
        let intent = if reopens { Intent::Open } else { Intent::Edit };
        match self.commit_design(target.script.clone(), target.params, intent) {
            Commit::Applied => {
                self.param_gesture = None;
                // Text that was not evaluated yet outlasts changes of the parameters.
                if target.script != current.script {
                    self.script_editor = target.script;
                }
                if reopens {
                    self.document_id = target.document_id;
                    self.current_file = target.file;
                    self.active_example_id = target.example_id;
                }
                self.history.advance(direction, current);
            }
            Commit::Invalid(err) => self.set_status(format!("{direction:?} failed: {err}"), true),
            Commit::Superseded => self.set_status(SUPERSEDED, true),
        }
    }

    /// Handles the keys for undo and redo, except in text fields, which undo their own edits.
    pub(super) fn handle_history_keys(&mut self, ctx: &egui::Context) {
        if ctx.text_edit_focused() {
            return;
        }
        // Undo would also match with Shift held, so redo comes first.
        let redo = ctx.input_mut(|i| {
            i.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z)
                || i.consume_key(Modifiers::COMMAND, Key::Y)
        });
        if redo {
            self.redo();
        } else if ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::Z)) {
            self.undo();
        }
    }
}
