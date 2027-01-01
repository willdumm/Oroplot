//! Tests against the recorded states, `app/ui/scenarios/<screen>/`, which the gallery shows and the apps draw.

use serde_json::Value;
use std::fs;
use std::path::Path;

/// Runs `view` on the `given` of each state that has one, and compares with its `expect`. Returns how many there were.
pub fn check(screen: &str, skip: &[&str], view: impl Fn(Value) -> Value) -> usize {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../app/ui/scenarios").join(screen);
    let mut checked = 0;
    for file in fs::read_dir(dir).unwrap() {
        let path = file.unwrap().path();
        let mut state: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        if state["given"].is_null() {
            continue;
        }
        let (mut got, mut want) = (view(state["given"].take()), state["expect"].take());
        for v in [&mut got, &mut want] {
            without(v, skip);
        }
        assert_eq!(got, want, "{}", path.display());
        checked += 1;
    }
    checked
}

fn without(v: &mut Value, skip: &[&str]) {
    match v {
        Value::Object(o) => {
            skip.iter().for_each(|k| drop(o.remove(*k)));
            o.values_mut().for_each(|v| without(v, skip));
        }
        Value::Array(a) => a.iter_mut().for_each(|v| without(v, skip)),
        // 8 and 8.0 are the same.
        Value::Number(n) => *v = n.as_f64().into(),
        _ => {}
    }
}
