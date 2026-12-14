# Sourced by pixi when the ros environment is activated (`pixi run -e ros`, a ros task, `pixi shell -e ros`), in the
# shell in use: bash on Fedora, zsh by default on macOS. From robostack-test, where it was tried on both.

_ws_root="${PIXI_PROJECT_ROOT:-}"
if [ -n "${ZSH_VERSION-}" ]; then
  _ws_shell=zsh
elif [ -n "${BASH_VERSION-}" ]; then
  _ws_shell=bash
else
  _ws_shell=sh
fi

# 1. The colcon overlay of ros/src, once built - the setup file of the current shell: setup.bash fails under zsh.
if [ -f "$_ws_root/ros/install/setup.$_ws_shell" ]; then
  . "$_ws_root/ros/install/setup.$_ws_shell"
fi

# 2. Tab completion for `ros2` and `colcon` in an interactive shell (`pixi shell -e ros`). RoboStack activates ROS
#    through the POSIX setup.sh, which skips these shell hooks; a non-interactive `pixi run` needs none.
case $- in
  *i*)
    if [ "$_ws_shell" != sh ]; then
      . "$CONDA_PREFIX/share/ros2cli/environment/ros2-argcomplete.$_ws_shell"
      . "$CONDA_PREFIX/share/colcon_argcomplete/hook/colcon-argcomplete.$_ws_shell"
    fi
    ;;
esac

unset _ws_root _ws_shell
