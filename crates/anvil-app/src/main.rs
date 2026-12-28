//! Entry point for the `anvil` binary (desktop GUI, MCP server, and headless CAD CLI).

mod app;
mod bridge;
mod cli;
#[cfg(test)]
mod examples;
mod file_picker;
mod http;
mod overlay;
mod panels;
mod placement;
mod section_gizmo;
mod strength;
mod theme;
mod viewcube;

use anyhow::Result;
use clap::Parser;
use cli::{Cli, Commands, OpenArgs};
use std::process::ExitCode;
use tracing_subscriber::EnvFilter;

fn init_tracing(ansi: bool) {
    let filter = EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| EnvFilter::new("anvil=info,warn"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr)
        .with_ansi(ansi)
        .try_init();
}

fn run(cli: Cli) -> Result<ExitCode> {
    match cli.command {
        None => {
            init_tracing(true);
            app::launch_gui(OpenArgs::default())?;
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Open(args)) => {
            init_tracing(true);
            app::launch_gui(args)?;
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Mcp(args)) => {
            // Diagnostics go strictly to stderr so stdout carries pure MCP JSON-RPC frames.
            init_tracing(false);
            let config = anvil_mcp::McpConfig {
                bridge_port: if args.no_bridge {
                    None
                } else {
                    Some(args.port)
                },
                initial_script_path: args.script,
            };
            let runtime = tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()?;
            runtime.block_on(anvil_mcp::serve_stdio(config))?;
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Render(args)) => {
            init_tracing(false);
            let summary = cli::run_render(&args)?;
            println!(
                "Rendered `{}` -> {} ({} bytes)",
                summary.assembly_name,
                summary.out_path.display(),
                summary.bytes
            );
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Sim(args)) => {
            init_tracing(false);
            let result = cli::run_sim(&args)?;
            if args.json {
                println!("{}", serde_json::to_string_pretty(&result)?);
            } else {
                print!("{}", cli::format_sim_summary(&result));
            }
            if result.is_failed() {
                Ok(ExitCode::FAILURE)
            } else {
                Ok(ExitCode::SUCCESS)
            }
        }
        Some(Commands::Check(args)) => {
            init_tracing(false);
            let report = cli::run_check(&args)?;
            if args.json {
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else {
                print!("{}", cli::format_printability_report(&report, &args.fail_on));
            }
            if cli::check_passes(&report, &args.fail_on) {
                Ok(ExitCode::SUCCESS)
            } else {
                Ok(ExitCode::FAILURE)
            }
        }
        Some(Commands::Export(args)) => {
            init_tracing(false);
            let summary = cli::run_export(&args)?;
            println!(
                "Exported `{}` ({:?}, {:?} layout) -> {} ({} bytes)",
                summary.assembly_name,
                summary.format,
                summary.layout,
                summary.out_path.display(),
                summary.bytes
            );
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Stress(args)) => {
            init_tracing(false);
            let output = cli::run_stress(&args)?;
            if args.json {
                println!("{}", serde_json::to_string_pretty(&output.report)?);
            } else {
                print!("{}", cli::format_stress_report(&output.report));
                if let (Some(out), Some(bytes)) = (&args.out, output.heatmap_bytes) {
                    println!("Heatmap -> {} ({bytes} bytes)", out.display());
                }
            }
            Ok(ExitCode::SUCCESS)
        }
        Some(Commands::Guide(args)) => {
            init_tracing(false);
            let guide = cli::run_guide(&args)?;
            if args.json {
                println!("{}", serde_json::to_string_pretty(&guide)?);
            } else if let Some(out) = &args.out {
                println!(
                    "Build guide of `{}` ({} steps) -> {}",
                    guide.assembly,
                    guide.steps.len(),
                    out.display()
                );
            } else {
                print!("{}", guide.markdown);
            }
            Ok(ExitCode::SUCCESS)
        }
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(cli) {
        Ok(code) => code,
        Err(err) => {
            eprintln!("error: {err:#}");
            ExitCode::FAILURE
        }
    }
}
