//! Calls on the Java main thread (Activity and View methods) all go through
//! `jni::ui::on_activity`, which keeps the activity's reference alive for as long as the
//! call and does nothing once the activity is destroyed: a closure posted just before
//! onDestroy runs after it, on the same thread.

use std::path::{Path, PathBuf};

fn sources(dir: &Path, out: &mut Vec<(String, String)>) {
    for e in std::fs::read_dir(dir).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            sources(&p, out);
        } else if p.extension().is_some_and(|x| x == "rs") {
            let rel = p.strip_prefix(env!("CARGO_MANIFEST_DIR")).unwrap().display().to_string();
            out.push((rel, std::fs::read_to_string(&p).unwrap()));
        }
    }
}

fn all() -> Vec<(String, String)> {
    let mut out = Vec::new();
    sources(&PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src"), &mut out);
    out
}

#[test]
fn only_on_activity_posts_to_the_java_main_thread() {
    // Regression: `ask_permissions` posted its own closure, which used the activity
    // whether or not it had been destroyed by the time it ran.
    let posts: Vec<_> = all().into_iter().filter(|(_, t)| t.contains("run_on_java_main_thread(")).map(|(f, t)| (f, t.matches("run_on_java_main_thread(").count())).collect();
    assert_eq!(posts, vec![("src/jni/ui.rs".to_string(), 1)], "post through jni::ui::on_activity");
}

#[test]
fn on_activity_holds_the_app_and_checks_the_activity_is_alive() {
    let text = std::fs::read_to_string(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src/jni/ui.rs")).unwrap();
    let start = text.find("pub fn on_activity(").expect("on_activity");
    let body = &text[start..start + text[start..].find("\n}\n").unwrap()];
    let at = |s: &str| body.find(s).unwrap_or_else(|| panic!("on_activity has no {s:?}"));
    // Its own AndroidApp, moved into the closure: android-activity's global reference to
    // the activity lives as long as that.
    assert!(at("let own = app.clone();") < at("run_on_java_main_thread(Box::new(move ||"));
    assert!(at("run_on_java_main_thread(Box::new(move ||") < at("own.activity_as_ptr()"));
    // isDestroyed, on the main thread, before the call.
    assert!(at("own.activity_as_ptr()") < at("jni_str!(\"isDestroyed\")"));
    assert!(at("jni_str!(\"isDestroyed\")") < at("return Ok(());"));
    assert!(at("return Ok(());") < at("f(env, &activity)"));
}

#[test]
fn the_activity_pointer_is_used_only_where_the_app_is_alive() {
    // On android_main (its AndroidApp lives for the call) and in on_activity.
    for (file, text) in all() {
        let n = text.matches("activity_as_ptr()").count();
        let allowed = match file.as_str() {
            "src/jni/ui.rs" => 1,
            "src/app/activity.rs" => 1, // init_app_context, from android_main
            _ => 0,
        };
        assert_eq!(n, allowed, "{file}: activity_as_ptr() {n} times");
    }
}
