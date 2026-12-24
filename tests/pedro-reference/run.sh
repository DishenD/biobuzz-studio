# bash tests/pedro-reference/run.sh   (needs a JDK and the com.pedropathing:core:3.0.1 jar)
JB="${JB:-/c/Program Files/Android/Android Studio/jbr/bin}"; JAR="${JAR:-$(cygpath -m "$HOME")/ftc-sim/runner/build/ftc-libs/com.pedropathing_core-3.0.1.jar}"; T=$(cygpath -m "$(mktemp -d)")
"$JB/javac" -cp "$JAR" -d "$T" tests/pedro-reference/Ref.java && "$JB/java" -cp "$JAR;$T" Ref > tests/fixtures/pedro-3.0.1-reference.json
