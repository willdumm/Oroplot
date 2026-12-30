//! Runs recorded solves on this machine, for comparison with a phone: `bench <name.json>...`
fn main() {
    for path in std::env::args().skip(1) {
        match mobile_ffi::bench(path, 3) {
            Ok(rows) => rows.iter().for_each(|r| println!("{}", serde_json::to_string(r).unwrap())),
            Err(e) => eprintln!("{e}"),
        }
    }
}
