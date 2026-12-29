#!/usr/bin/env bash

set -euo pipefail

github_repository="HowardWhile/arc_visualization"
supported_distros=("humble" "jazzy" "lyrical")

ros_distro="${ROS_DISTRO:-}"
release_tag="latest"

usage() {
  cat <<'EOF'
Usage: install-arc-visualization.sh [OPTIONS]

Download and install the latest (or specified) arc_visualization Debian packages
from GitHub Releases for the current CPU architecture and ROS 2 distribution.

Options:
  --distro <name>   ROS 2 distro (humble, jazzy, lyrical). Defaults to $ROS_DISTRO
                    or auto-detection from /opt/ros and /etc/os-release.
  --version <tag>   GitHub Release tag to install (default: latest).
                    Use "nightly" for the nightly pre-release, or specify a
                    version tag directly (e.g. v0.2.0).
  -h, --help        Show this help message.

Examples:
  wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash
  wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash -s -- --distro jazzy
  wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash -s -- --version nightly
EOF
}

while (( $# > 0 )); do
  case "$1" in
    --distro)
      if (( $# < 2 )); then
        echo "Missing value for --distro" >&2
        exit 2
      fi
      ros_distro="$2"
      shift 2
      ;;
    --version)
      if (( $# < 2 )); then
        echo "Missing value for --version" >&2
        exit 2
      fi
      release_tag="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

require_command() {
  local command_name="$1"
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "Required command not found: $command_name" >&2
    exit 1
  fi
}

is_supported_distro() {
  local candidate="$1"
  local d
  for d in "${supported_distros[@]}"; do
    if [[ "$d" == "$candidate" ]]; then
      return 0
    fi
  done
  return 1
}

detect_ros_distro() {
  if [[ -n "$ros_distro" ]]; then
    return 0
  fi

  local installed=()
  local d
  for d in "${supported_distros[@]}"; do
    if [[ -f "/opt/ros/${d}/setup.bash" ]]; then
      installed+=("$d")
    fi
  done

  if (( ${#installed[@]} == 1 )); then
    ros_distro="${installed[0]}"
    return 0
  elif (( ${#installed[@]} > 1 )); then
    echo "Multiple ROS 2 distros detected in /opt/ros: ${installed[*]}" >&2
    echo "Please specify one with --distro <distro> or source /opt/ros/<distro>/setup.bash first." >&2
    exit 1
  fi

  if [[ -r /etc/os-release ]]; then
    local codename
    codename="$(. /etc/os-release && printf '%s' "${VERSION_CODENAME:-}")"
    case "$codename" in
      jammy) ros_distro="humble" ;;
      noble) ros_distro="jazzy" ;;
    esac
  fi

  if [[ -z "$ros_distro" ]]; then
    echo "Could not auto-detect ROS 2 distro." >&2
    echo "Please specify one with --distro <humble|jazzy|lyrical> or source /opt/ros/<distro>/setup.bash." >&2
    exit 1
  fi
}

require_command uname
require_command wget
require_command mktemp
require_command sed
require_command tr
require_command grep
require_command find
require_command apt-get

system_name="$(uname -s)"
machine_architecture="$(uname -m)"

case "${system_name}:${machine_architecture}" in
  Linux:x86_64|Linux:amd64)
    deb_arch="amd64"
    ;;
  Linux:aarch64|Linux:arm64)
    deb_arch="arm64"
    ;;
  *)
    echo "Unsupported system or CPU architecture: ${system_name} ${machine_architecture}" >&2
    echo "Supported platforms: Linux amd64 (x86_64) and arm64 (aarch64)." >&2
    exit 1
    ;;
esac

detect_ros_distro
if ! is_supported_distro "$ros_distro"; then
  echo "Unsupported ROS 2 distro: ${ros_distro}" >&2
  echo "Supported distros: ${supported_distros[*]}" >&2
  exit 1
fi

if [[ "$release_tag" == "latest" ]]; then
  github_release_api_url="https://api.github.com/repos/${github_repository}/releases/latest"
else
  github_release_api_url="https://api.github.com/repos/${github_repository}/releases/tags/${release_tag}"
fi

temporary_directory="$(mktemp -d)"
release_metadata_path="$temporary_directory/release.json"
extract_directory="$temporary_directory/extracted"
mkdir -p "$extract_directory"

cleanup() {
  rm -rf -- "$temporary_directory"
}
trap cleanup EXIT

echo "Target: ROS 2 ${ros_distro} (${deb_arch})"
echo "Fetching GitHub release metadata (${release_tag})..."

if ! wget --quiet \
  --header='Accept: application/vnd.github+json' \
  --header='X-GitHub-Api-Version: 2022-11-28' \
  --output-document="$release_metadata_path" \
  "$github_release_api_url"; then
  echo "Failed to fetch GitHub release (${release_tag}) from ${github_repository}." >&2
  echo "Verify that a release exists at https://github.com/${github_repository}/releases" >&2
  exit 1
fi

resolved_tag="$(
  tr ',' '\n' < "$release_metadata_path" |
    sed -n 's/.*"tag_name"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' |
    head -n 1
)"

mapfile -t all_asset_urls < <(
  tr ',' '\n' < "$release_metadata_path" |
    sed -n 's/.*"browser_download_url"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p'
)

if (( ${#all_asset_urls[@]} == 0 )); then
  echo "Release ${resolved_tag:-$release_tag} has no downloadable assets." >&2
  exit 1
fi

# Expected release asset: ros-<distro>-arc_visualization-<version>-<arch>.zip
expected_asset_name="ros-${ros_distro}-arc_visualization-${resolved_tag:-*}-${deb_arch}.zip"
archive_url=""

if [[ -n "$resolved_tag" ]]; then
  for url in "${all_asset_urls[@]}"; do
    if [[ "${url##*/}" == "$expected_asset_name" ]]; then
      archive_url="$url"
      break
    fi
  done
fi

if [[ -z "$archive_url" ]]; then
  for url in "${all_asset_urls[@]}"; do
    filename="${url##*/}"
    case "$filename" in
      "ros-${ros_distro}-arc_visualization-"*"-${deb_arch}.zip")
        archive_url="$url"
        break
        ;;
    esac
  done
fi

if [[ -z "$archive_url" ]]; then
  echo "Release ${resolved_tag:-$release_tag} does not contain an archive for ROS 2 ${ros_distro} (${deb_arch})." >&2
  exit 1
fi

archive_filename="${archive_url##*/}"
archive_path="$temporary_directory/$archive_filename"
echo "Downloading: ${archive_filename}"
if ! wget --progress=bar:force:noscroll --output-document="$archive_path" "$archive_url"; then
  echo "Download failed: ${archive_url}" >&2
  exit 1
fi

if [[ ! -s "$archive_path" ]]; then
  echo "Downloaded archive is empty: ${archive_path}" >&2
  exit 1
fi

echo "Extracting: ${archive_filename}"
if command -v unzip >/dev/null 2>&1; then
  unzip -q "$archive_path" -d "$extract_directory"
elif command -v python3 >/dev/null 2>&1; then
  python3 -m zipfile -e "$archive_path" "$extract_directory"
else
  echo "Neither unzip nor python3 is available to extract ${archive_filename}." >&2
  exit 1
fi

mapfile -t deb_files < <(find "$extract_directory" -type f -name '*.deb' | sort)

if (( ${#deb_files[@]} == 0 )); then
  echo "No .deb packages found inside ${archive_filename}." >&2
  exit 1
fi

echo "Installing Debian packages:"
printf '  - %s\n' "${deb_files[@]##*/}"

if (( EUID == 0 )); then
  apt-get update
  apt-get install -y "${deb_files[@]}"
else
  require_command sudo
  sudo apt-get update
  sudo apt-get install -y "${deb_files[@]}"
fi

echo
echo "arc_visualization installed successfully (${resolved_tag:-$release_tag}, ROS 2 ${ros_distro}, ${deb_arch})."
echo
echo "Source ROS 2 and launch:"
echo "  source /opt/ros/${ros_distro}/setup.bash"
echo "  ros2 run arc_rqt_plugins arc_image_view"
echo
echo "To uninstall:"
echo "  sudo apt remove ros-${ros_distro}-arc-rqt-plugins ros-${ros_distro}-arc-rviz-plugins"
