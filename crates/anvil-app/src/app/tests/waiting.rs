//! Startup without a file, and closing the window on request of an MCP client.

use super::*;

fn empty_gui(bridge_status: BridgeStatus, launched_by_mcp: bool) -> Gui {
    let design = InitialDesign::load(None).unwrap();
    Gui::start(design, bridge_status, launched_by_mcp)
}

/// Fails unless the whole model is in view: fitting centers it and moves to its size.
fn assert_fitted(app: &AnvilApp) {
    let mut fitted = app.camera;
    fitted.fit_bounds(&visible_bounds(&app.assembly, &app.render_options));
    assert_eq!(app.camera, fitted);
}

#[test]
fn startup_without_a_file_waits_for_a_design() {
    for (waiting, status) in [
        (true, "Waiting for agent design on port 4321…"),
        (false, "Ready for an MCP agent on port 4321"),
    ] {
        let mut gui = empty_gui(BridgeStatus::Listening(4321), waiting);
        assert!(gui.app.is_waiting_for_design());
        assert_eq!(gui.app.launched_by_mcp, waiting);
        assert!(gui.app.script_editor.is_empty());
        assert!(gui.app.assembly.parts.is_empty());
        for text in ["Anvil CAD Studio", status, "Open .js File…"] {
            assert!(gui.shows_text(text), "no `{text}`");
        }
        // No built-in examples or example picker appear anywhere in the UI.
        for absent in [
            "Load Example",
            "Phone Stand",
            "Meshing Gears",
            "Pixel 8 Pro MagSafe Case",
        ] {
            assert!(!gui.shows_text(absent), "unexpected example UI `{absent}`");
        }

        let response = handle_command(&gui.app.shared, BridgeCommand::GetState);
        let BridgeResponse::Ok { state: Some(state), .. } = response else {
            panic!("unexpected {response:?}");
        };
        assert_eq!(state.script, "");
        assert!(state.params.is_empty());
    }
}

#[test]
fn waiting_card_explains_a_missing_bridge() {
    let unavailable = BridgeStatus::Unavailable("port 4321 is in use".into());
    assert!(empty_gui(unavailable, true).shows_text("port 4321 is in use"));
    assert!(empty_gui(BridgeStatus::Disabled, false).shows_text("--no-bridge"));
}

#[test]
fn startup_with_a_file_opens_it() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/phone_stand.js");
    let design = InitialDesign::load(Some(path.clone())).unwrap();
    let mut gui = Gui::start(design, BridgeStatus::Listening(4321), true);
    assert!(!gui.app.is_waiting_for_design());
    assert_eq!(gui.app.current_file, Some(path));
    assert_eq!(gui.app.active_script, PHONE_STAND_JS);
    assert!(!gui.shows_text("Anvil CAD Studio"));
    gui.assert_consistent();

    assert!(InitialDesign::load(Some("no/such/file.js".into())).is_err());
}

#[test]
fn an_agent_script_replaces_the_waiting_card() {
    for mode in WorkspaceMode::ALL {
        let mut gui = empty_gui(BridgeStatus::Listening(4321), true);
        gui.app.set_mode(mode);
        gui.frame();
        gui.mcp_script(PHONE_STAND_JS);
        gui.frame();
        assert!(!gui.app.is_waiting_for_design());
        assert!(!gui.shows_text("Anvil CAD Studio"), "{mode:?}");
        assert_eq!(gui.app.script_editor, PHONE_STAND_JS);
        gui.assert_consistent();
        if mode == WorkspaceMode::Cad {
            assert_fitted(&gui.app);
        }
        // An empty script cannot be evaluated, so there is no step back to it.
        assert!(!gui.app.history.can_undo());
    }
}

#[test]
fn the_waiting_card_opens_files_via_native_picker() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/meshing_gears.js");
    let mut gui = empty_gui(BridgeStatus::Disabled, false);
    assert!(!gui.shows_text("Load Example"));
    assert!(!gui.shows_text("Meshing Gears"));

    // Cancelling the native picker keeps the waiting card up cleanly.
    gui.app.file_picker_hook = Some(Box::new(|req| {
        assert!(matches!(req, FilePickRequest::OpenScript { .. }));
        None
    }));
    gui.click_text("Open .js File…");
    gui.frame();
    assert!(gui.app.is_waiting_for_design());

    // Picking a .js file loads it immediately, dismisses the waiting card, and fits the camera.
    let picked = path.clone();
    gui.app.file_picker_hook = Some(Box::new(move |req| {
        assert!(matches!(req, FilePickRequest::OpenScript { .. }));
        Some(picked.clone())
    }));
    gui.click_text("Open .js File…");
    gui.frame();
    assert!(!gui.app.is_waiting_for_design());
    assert_eq!(gui.app.current_file, Some(path));
    assert_eq!(gui.app.active_script, MESHING_GEARS_JS);
    assert!(!gui.shows_text("Anvil CAD Studio"));
    assert_fitted(&gui.app);
    gui.assert_consistent();
}

#[test]
fn every_mode_works_without_a_model() {
    let mut gui = empty_gui(BridgeStatus::Listening(4321), true);
    gui.app.parts_sidebar_open = true;
    for mode in WorkspaceMode::ALL {
        gui.click_text(mode.label());
        assert_eq!(gui.app.mode, mode);
        for drawer_open in [true, false] {
            gui.app.drawer_open = drawer_open;
            assert!(gui.shows_text("Waiting for agent design"), "{mode:?}");
        }
        let camera = gui.app.camera;
        assert!(camera.target.is_finite() && camera.distance.is_finite());
    }

    gui.app.set_mode(WorkspaceMode::Cad);
    gui.click_text("Section");
    gui.app.fit_camera();
    gui.app.set_mode(WorkspaceMode::Physics);
    for button in ["Play", "Reset"] {
        gui.click_text(button);
    }
    assert!(!gui.app.live_playing);
    assert_eq!(gui.app.live_error, None);
    gui.app.step_live_sim();
    let ctx = gui.ctx.clone();
    gui.app.start_background_sim_test(&ctx);
    gui.wait_for_sim();
    gui.app.set_mode(WorkspaceMode::Stress);
    gui.app.run_stress_analysis();
    gui.app.set_stress_resolution(StressResolution::Fast);
    gui.app.set_mode(WorkspaceMode::Assembly);
    gui.app.toggle_assembly_autoplay();
    gui.app.replay_build_step();
    gui.app.select_build_step(3);
    gui.frame();
    assert!(gui.app.is_waiting_for_design());
}

#[test]
fn close_window_closes_the_viewport_once() {
    let mut gui = empty_gui(BridgeStatus::Listening(4321), true);
    let closes = |output: egui::FullOutput| {
        let commands = &output.viewport_output[&egui::ViewportId::ROOT].commands;
        commands.contains(&egui::ViewportCommand::Close)
    };
    assert!(!closes(gui.frame()));

    gui.mcp(BridgeCommand::CloseWindow);
    {
        let state = lock_state(&gui.app.shared);
        assert!(state.close_requested);
        assert_eq!(state.last_mcp_event.as_deref(), Some("CloseWindow"));
    }
    assert!(gui.ctx.has_requested_repaint(), "the window must wake up to close");

    assert!(closes(gui.frame()));
    assert!(!lock_state(&gui.app.shared).close_requested);
    assert!(!closes(gui.frame()));
}
