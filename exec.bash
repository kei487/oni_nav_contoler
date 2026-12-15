#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<'EOF'
Usage:
  ./exec.bash [key:=value ...]               Launch on the robot (nav_controller.launch.py)
  ./exec.bash mock [MODE] [key:=value ...]   Mock sensors and /system/state, no hardware
                                             (MODE: chase|idle|lost|stop, default chase)

Examples:
  ./exec.bash
  ./exec.bash override_params_file:=$HOME/robot_nav.yaml
  ./exec.bash system_state:=chase            # hold CHASE and publish /system/state
  ./exec.bash mock lost

Environment:
  ONI_WS              colcon workspace root (default: this repository, or the
                      workspace containing it as <ws>/src/<repo>)
  ACADOS_INSTALL_DIR  Acados install (default: <repo>/deps/acados_install)
EOF
}

case "${1:-}" in
  -h|--help|help)
    usage
    exit 0
    ;;
  chase|idle|lost|stop)
    echo "'$1' alone is ambiguous. Use one of:" >&2
    echo "  ./exec.bash mock $1             # mock sensors, no hardware" >&2
    echo "  ./exec.bash system_state:=$1    # hold that state on the real robot" >&2
    exit 1
    ;;
esac

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
  exit 1
fi

WS=""
for candidate in "${ONI_WS:-}" "$SCRIPT_DIR" "$SCRIPT_DIR/../.."; do
  if [[ -n "$candidate" && -f "$candidate/install/setup.bash" ]]; then
    WS="$(cd "$candidate" && pwd)"
    break
  fi
done
if [[ -z "$WS" ]]; then
  echo "Built workspace not found (no install/setup.bash). Build first:" >&2
  echo "  source /opt/ros/humble/setup.bash" >&2
  echo "  colcon build --symlink-install --packages-up-to oni_nav_controller" >&2
  echo "or set ONI_WS=<workspace root>." >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

if ! ros2 pkg prefix oni_nav_controller >/dev/null 2>&1; then
  echo "oni_nav_controller is not built in $WS. Run:" >&2
  echo "  colcon build --symlink-install --packages-up-to oni_nav_controller" >&2
  exit 1
fi

export ACADOS_INSTALL_DIR="${ACADOS_INSTALL_DIR:-$SCRIPT_DIR/deps/acados_install}"
if [[ ! -f "$ACADOS_INSTALL_DIR/lib/libacados.so" ]]; then
  echo "Acados not found at $ACADOS_INSTALL_DIR (NMPC needs it)." >&2
  echo "Build it first (README.md: Acados) or set ACADOS_INSTALL_DIR." >&2
  exit 1
fi

echo "[exec.bash] workspace: $WS"
case "${1:-}" in
  mock)
    shift
    MODE="chase"
    if [[ $# -gt 0 && "$1" != *":="* ]]; then
      MODE="$1"
      shift
    fi
    exec ros2 launch oni_nav_controller mock_nav_test.launch.py "mode:=${MODE}" "$@"
    ;;
  ""|*:=*)
    exec ros2 launch oni_nav_controller nav_controller.launch.py "$@"
    ;;
  *)
    echo "Unknown argument: $1" >&2
    usage
    exit 1
    ;;
esac
