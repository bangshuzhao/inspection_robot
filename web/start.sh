#!/usr/bin/env bash
set -e

WEB_DIR="$(cd "$(dirname "$0")" && pwd)"
ROBOT_WORKSPACE="${ROBOT_WORKSPACE:-/home/ubuntu/share/yuhesen/inspection_robot}"
JAVA_CANDIDATES=(
  "${JAVA_HOME:+$JAVA_HOME/bin/java}"
  "$(command -v java || true)"
  /usr/lib/jvm/*/bin/java
  /tmp/inspection-robot-build/jdkroot/usr/lib/jvm/java-25-openjdk-amd64/bin/java
)
JAVA_HOME=""
for candidate in "${JAVA_CANDIDATES[@]}"; do
  [ -x "$candidate" ] || continue
  version="$("$candidate" -version 2>&1 | sed -n '1s/.*version "\([0-9]*\).*/\1/p')"
  if [ -n "$version" ] && [ "$version" -ge 25 ]; then
    JAVA_HOME="$(dirname "$(dirname "$(readlink -f "$candidate")")")"
    break
  fi
done
[ -n "${JAVA_HOME:-}" ] || { echo 'JDK 25+ not found' >&2; exit 1; }
MAVEN="$(command -v mvn || echo /tmp/inspection-robot-build/toolchain/apache-maven-3.9.11/bin/mvn)"
export JAVA_HOME
export PATH="$JAVA_HOME/bin:$PATH"
export ROBOT_WORKSPACE
cd "$WEB_DIR"
source /opt/ros/humble/setup.bash
source "$ROBOT_WORKSPACE/install/local_setup.bash"
mkdir -p data "$ROBOT_WORKSPACE/maps"
redis-cli -h 127.0.0.1 -p 6379 ping >/dev/null 2>&1 || \
  redis-server --bind 127.0.0.1 --port 6379 --daemonize yes \
    --pidfile "$WEB_DIR/data/redis.pid" --logfile "$WEB_DIR/data/redis.log" \
    --dir "$WEB_DIR/data" --appendonly yes
cd frontend
npm ci
npm run build
cd ../backend
"$MAVEN" -DskipTests clean package
cd "$WEB_DIR"
java -jar backend/target/robot-web-1.1.0.jar
