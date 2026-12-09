#!/usr/bin/env bash
set -e

WEB_DIR="$(cd "$(dirname "$0")" && pwd)"
ROBOT_WORKSPACE="${ROBOT_WORKSPACE:-$(dirname "$WEB_DIR")}"
JAVA_CANDIDATES=(
  "${JAVA_HOME:+$JAVA_HOME/bin/java}"
  "$(command -v java || true)"
  /usr/lib/jvm/*/bin/java
  /tmp/inspection-robot-toolchain/jdk/root/usr/lib/jvm/java-25-openjdk-amd64/bin/java
  /tmp/inspection-robot-build/jdkroot/usr/lib/jvm/java-25-openjdk-amd64/bin/java
)
JAVA_HOME=""
for candidate in "${JAVA_CANDIDATES[@]}"; do
  [ -x "$candidate" ] || continue
  candidate_home="$(dirname "$(dirname "$(readlink -f "$candidate")")")"
  [ -x "$candidate_home/bin/javac" ] || continue
  version="$("$candidate" -version 2>&1 | sed -n '1s/.*version "\([0-9]*\).*/\1/p')"
  if [ -n "$version" ] && [ "$version" -ge 25 ]; then
    JAVA_HOME="$candidate_home"
    break
  fi
done
[ -n "$JAVA_HOME" ] || { echo 'JDK 25+ with javac not found' >&2; exit 1; }
for MAVEN in "$(command -v mvn || true)" \
  /tmp/inspection-robot-toolchain/maven/bin/mvn \
  /tmp/inspection-robot-build/toolchain/apache-maven-3.9.11/bin/mvn; do
  if [ -x "$MAVEN" ]; then break; fi
done
[ -x "$MAVEN" ] || { echo 'Maven not found' >&2; exit 1; }
export JAVA_HOME ROBOT_WORKSPACE
export PATH="$JAVA_HOME/bin:$PATH"
cd "$WEB_DIR"
source /opt/ros/humble/setup.bash
[ -r "$ROBOT_WORKSPACE/install/local_setup.bash" ] || { echo "Build the ROS workspace with colcon first: $ROBOT_WORKSPACE" >&2; exit 1; }
source "$ROBOT_WORKSPACE/install/local_setup.bash"
(
  unset ADMIN_PASSWORD
  cd frontend
  npm ci --include=dev
  npm run build
  cd ../backend
  "$MAVEN" -DskipTests clean package
)
cd "$WEB_DIR"
mkdir -p data "${ROBOT_DATA_DIR:-./data}" "$ROBOT_WORKSPACE/maps"
redis_host="${SPRING_DATA_REDIS_HOST:-${REDIS_HOST:-127.0.0.1}}"
redis_port="${SPRING_DATA_REDIS_PORT:-${REDIS_PORT:-6379}}"
redis_cli=(redis-cli -h "$redis_host" -p "$redis_port" --raw)
if [ -n "${SPRING_DATA_REDIS_USERNAME:-}" ]; then redis_cli+=(--user "$SPRING_DATA_REDIS_USERNAME"); fi
redis_ping() (
  if [ -n "${SPRING_DATA_REDIS_PASSWORD:-}" ]; then export REDISCLI_AUTH="$SPRING_DATA_REDIS_PASSWORD"; fi
  "${redis_cli[@]}" ping
)
command -v redis-cli >/dev/null || { echo 'redis-cli not found' >&2; exit 1; }
if ! reply="$(redis_ping 2>/dev/null)"; then
  if [[ "$redis_host" != 127.0.0.1 && "$redis_host" != localhost || "$redis_port" != 6379
        || -n ${SPRING_DATA_REDIS_USERNAME:-}${SPRING_DATA_REDIS_PASSWORD:-}${REDISCLI_AUTH:-} ]]; then
    echo "Configured Redis unavailable: $redis_host:$redis_port" >&2; exit 1
  fi
  env -u ADMIN_PASSWORD redis-server --bind 127.0.0.1 --port "$redis_port" --daemonize yes \
    --pidfile "$WEB_DIR/data/redis.pid" --logfile "$WEB_DIR/data/redis.log" \
    --dir "$WEB_DIR/data" --appendonly yes
  for ((i=0; i<50; i++)); do
    if reply="$(redis_ping 2>/dev/null)" && [ "$reply" = PONG ]; then break; fi
    sleep 0.1
  done
fi
[ "$reply" = PONG ] || { echo 'Configured Redis did not return PONG' >&2; exit 1; }
exec "$JAVA_HOME/bin/java" -jar backend/target/robot-web-1.1.0.jar
