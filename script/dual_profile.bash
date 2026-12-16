# Shared by the dual Ackermann simulation and offline validation entry points.
neupan_select_profile() {
  local pkg_dir="$1" profile_name="$2" default_file="$3"
  case "$profile_name" in
    default) config="$default_file" ;;
    v2) config="$pkg_dir/config/fw_mini_dual_ackermann.yaml" ;;
    v3) config="$pkg_dir/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v3.yaml" ;;
    trial16) config="$pkg_dir/test/data/indoor_trial16.yaml" ;;
    v7) config="$pkg_dir/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml" ;;
    *) echo "未知配置 $profile_name" >&2; return 2 ;;
  esac
  [[ -r "$config" ]] || { echo "无法读取 $config" >&2; return 1; }
  echo "规划配置 $config"
  if [[ "$check_only" == true ]]; then
    sha256sum "$config"
    exit 0
  fi
}

neupan_dual_validation_args() {
  local default_config="$1" profile=default check_only=false arg
  shift
  output=
  for arg in "$@"; do
    case "$arg" in
      --indoor-v7) profile=v7 ;;
      --check-only) check_only=true ;;
      -h|--help) echo "bash $0 [输出目录] [--indoor-v7] [--check-only]"; exit 0 ;;
      -*) echo "未知参数 $arg" >&2; return 2 ;;
      *) [[ -z "$output" ]] || { echo '只能指定一个输出目录' >&2; return 2; }; output="$arg" ;;
    esac
  done
  neupan_select_profile "$pkg" "$profile" "$default_config"
}
