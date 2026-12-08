#!/usr/bin/env bash
set -e

WEB_DIR="$(cd "$(dirname "$0")" && pwd)"
ROBOT_WORKSPACE="${ROBOT_WORKSPACE:-/home/ubuntu/share/yuhesen/inspection_robot}"
JAVA_HOME="${JAVA_HOME:-/usr/lib/jvm/java-25-openjdk-amd64}"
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
mvn -DskipTests clean package
cd "$WEB_DIR"
java -jar backend/target/robot-web-1.0.0.jar
