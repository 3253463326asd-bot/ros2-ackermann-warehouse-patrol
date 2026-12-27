# Source from a Bash session to use the project-local Humble Nav2 overlay.
if [[ "$0" == "${BASH_SOURCE[0]}" ]]; then
    echo "Run: source scripts/source_nav2.sh" >&2
    exit 2
fi
_nav_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
_nav_bundle="$_nav_workspace/../vendor/nav2_humble_1.1.20/root"
_nav_prefix="$_nav_bundle/opt/ros/humble"
if [[ ! -x "$_nav_prefix/lib/nav2_bt_navigator/bt_navigator" ]]; then
    # A standard Humble installation can supply Nav2 on other machines.
    source /opt/ros/humble/setup.bash || return 1
    source "$_nav_workspace/install/ros_stage3/local_setup.bash" || return 1
    ros2 pkg prefix nav2_bt_navigator >/dev/null || {
        echo "Nav2 Humble is required. See README.md." >&2
        return 1
    }
    unset _nav_workspace _nav_bundle _nav_prefix
    return 0
fi
source /opt/ros/humble/setup.bash || return
source "$_nav_workspace/install/ros_stage3/local_setup.bash" || return
export AMENT_PREFIX_PATH="$_nav_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$_nav_prefix/lib:$_nav_prefix/lib/x86_64-linux-gnu:$_nav_bundle/usr/lib:$_nav_bundle/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$_nav_prefix/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
unset _nav_workspace _nav_bundle _nav_prefix

