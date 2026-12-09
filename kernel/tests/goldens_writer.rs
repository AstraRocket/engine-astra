//! The goldens writer's build (goldens/): Gradle verifies its dependencies only by the root build's
//! gradle/verification-metadata.xml, which is engine-java's, copied in by run.mjs before it starts Gradle through
//! engine-java's pinned wrapper; started any other way, settings.gradle refuses to go on without that same file.
use std::path::PathBuf;

fn goldens(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../goldens")
        .join(name);
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
        .replace("\r\n", "\n")
}

#[test]
fn run_copies_engine_javas_metadata_before_it_starts_gradle() {
    let run = goldens("run.mjs");
    let copy = run
        .find("copyFileSync(resolve(engineJava, 'gradle', 'verification-metadata.xml'), resolve(here, 'gradle', 'verification-metadata.xml'))")
        .expect("run.mjs copies engine-java's verification-metadata.xml in");
    let start = run.find("spawnSync(").expect("run.mjs starts Gradle");
    assert!(copy < start, "the copy comes before Gradle starts");
    assert!(
        run[start..].contains("gradleArgv(engineJava,"),
        "Gradle starts through engine-java's pinned wrapper"
    );
    assert!(
        !run.contains("gradlew"),
        "never an unchecked wrapper script"
    );
}

#[test]
fn settings_refuse_a_build_without_engine_javas_metadata() {
    let settings = goldens("settings.gradle");
    let guard = settings
        .find("metadata.bytes != new File(engineJava, 'gradle/verification-metadata.xml').bytes")
        .expect("settings.gradle compares the metadata with engine-java's");
    assert!(settings[guard..].contains("throw new GradleException"));
    let include = settings
        .find("includeBuild(")
        .expect("includes engine-java");
    assert!(
        guard < include,
        "the check comes before engine-java is included"
    );
    assert!(
        !goldens("build.gradle").contains("verify-metadata"),
        "no verification setting of its own"
    );
}
