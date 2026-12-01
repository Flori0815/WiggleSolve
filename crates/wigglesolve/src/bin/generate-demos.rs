//! Regenerates the demo definitions produced by parametric generators:
//! `cargo run -p wigglesolve --bin generate-demos`.

use std::path::Path;

use wigglesolve::format::to_pretty_json;
use wigglesolve::generators::generated_demos;

fn main() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../demos");
    for (file, def) in generated_demos() {
        std::fs::write(dir.join(file), to_pretty_json(&def)).expect("demo file is writable");
        println!("wrote demos/{file}");
    }
}
