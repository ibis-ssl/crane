#!/usr/bin/env bash
# crane のビルド・テスト・ros2 を行う開発用コンテナの入口。手順は docs/docker.md を参照。
#
# 使い方:
#   scripts/dev-container.sh build [docker build の引数...]   イメージを作る
#   scripts/dev-container.sh [--host-net] <コマンド> [引数...] 今のディレクトリのままコンテナ内で実行する
#   scripts/dev-container.sh [--host-net] exec <コマンド>...   同上（up などと同名のコマンドを実行するとき）
#   scripts/dev-container.sh [--host-net] shell               対話シェルを開く
#   scripts/dev-container.sh [--host-net] up | down           コンテナの起動・削除（実行時には自動で起動する）
#
# --host-net はシミュレータへつなぐときだけ使う。マルチキャストの隔離を確認できなければ実行しない。
# 実機へは使わない。
set -euo pipefail

readonly IMAGE="${CRANE_DEV_IMAGE:-crane:dev}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
readonly SCRIPT_DIR

die() {
    echo "[dev-container] $*" >&2
    exit 1
}

usage() {
    sed -n '2,/^set -euo/{/^#/s/^# \{0,1\}//p}' "${BASH_SOURCE[0]}"
}

build_image() {
    docker build --target dev -t "$IMAGE" -f "$SCRIPT_DIR/../docker/Dockerfile" "$@" "$SCRIPT_DIR/.."
}

# worktree から呼ばれても、本体の <ワークスペース>/src/<リポジトリ>/.git からルートを求める。
find_workspace_root() {
    local git_dir src_dir
    git_dir=$(git -C "$SCRIPT_DIR" rev-parse --path-format=absolute --git-common-dir)
    src_dir=$(dirname "$(dirname "$(realpath "$git_dir")")")
    [[ $(basename "$src_dir") == src ]] || die "リポジトリが <ワークスペース>/src/ の直下にありません: $src_dir"
    dirname "$src_dir"
}

check_network() {
    [[ $NETWORK == host ]] || return 0
    "$SCRIPT_DIR/setup-multicast.sh" --check >&2 ||
        die "マルチキャストがホスト内に隔離されていないため、host ネットワークでは実行しません。docs/network.md を参照してください。"
}

is_running() {
    [[ $(docker container inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null) == true ]]
}

start_container() {
    docker image inspect "$IMAGE" >/dev/null 2>&1 ||
        die "イメージ $IMAGE がありません。先に scripts/dev-container.sh build を実行してください。"
    # bind mount 元が無いと Docker が root で作るので、先に作る。
    mkdir -p "$HOME_DIR"
    # 同時に呼ばれても 1 つだけ起動する。
    (
        flock 9
        is_running && exit 0
        local network_args=(--network bridge --shm-size 1g)
        # 同じホストの ROS 2 とは共有メモリで通信するので、ipc も揃える。
        [[ $NETWORK == host ]] && network_args=(--network host --ipc host)
        # 共有のマシンを占有しないよう、CPU は 3/4 までにする。
        # DDS の探索は隔離の確認対象に入らないので、LAN へ出ないよう LOCALHOST に限る。
        docker run --detach --rm --init --name "$CONTAINER" \
            --user "$(id -u):$(id -g)" \
            --cpus "$((($(nproc) * 3 + 3) / 4))" \
            "${network_args[@]}" \
            --volume "$WORKSPACE:$WORKSPACE" \
            --volume "$HOME_DIR:/home/crane" \
            --workdir "$WORKSPACE" \
            --env HOME=/home/crane \
            --env USER=crane \
            --env CCACHE_BASEDIR="$WORKSPACE" \
            --env ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
            "$IMAGE" sleep infinity >/dev/null
    ) 9>"$HOME_DIR/.dev-container.lock"
}

ensure_container() {
    check_network
    is_running || start_container
    if [[ $(docker container inspect -f '{{.Image}}' "$CONTAINER") != $(docker image inspect -f '{{.Id}}' "$IMAGE" 2>/dev/null) ]]; then
        echo "[dev-container] 警告: 古いイメージのコンテナで実行します。down すると次の実行から新しいイメージになります。" >&2
    fi
}

run_in_container() {
    local cwd
    cwd=$(pwd -P)
    [[ $cwd/ == "$WORKSPACE"/* ]] || die "ワークスペース $WORKSPACE の中で実行してください。"
    ensure_container

    if [[ -t 0 && -t 1 ]]; then
        exec docker exec --interactive --tty --workdir "$cwd" "$CONTAINER" crane-dev-entry "$@"
    fi

    # TTY が無いと docker exec はシグナルを伝えず、呼び出し元が止まってもビルドが残る。
    # コンテナ内のプロセスグループへ自分で伝える。
    local pid_file="/tmp/crane-dev-$$-$RANDOM.pid" stdin_args=() child status=0 signal=""
    # 端末の標準入力をバックグラウンドで読むと止められるので、端末のときはつながない。
    [[ -t 0 ]] || stdin_args=(--interactive)
    trap 'signal=INT' INT
    trap 'signal=TERM' TERM HUP
    docker exec "${stdin_args[@]}" --env CRANE_DEV_PID_FILE="$pid_file" --workdir "$cwd" \
        "$CONTAINER" crane-dev-entry "$@" <&0 &
    child=$!
    while true; do
        status=0
        wait "$child" || status=$?
        [[ -n $signal ]] || break
        local pending=$signal
        signal=""
        # 起動直後は PID がまだ書かれていないことがあるので、書かれるまで待ってから伝える。
        kill -0 "$child" 2>/dev/null &&
            docker exec "$CONTAINER" bash -c \
                'for _ in {1..50}; do [[ -s $2 ]] && break; sleep 0.1; done; kill -s "$1" -- "-$(<"$2")"' \
                _ "$pending" "$pid_file" || true
    done
    docker exec "$CONTAINER" rm -f "$pid_file" || true
    return "$status"
}

NETWORK=bridge
if [[ ${1:-} == --host-net ]]; then
    NETWORK=host
    shift
fi

case "${1:-}" in
"" | -h | --help | help)
    usage
    exit 0
    ;;
build)
    shift
    build_image "$@"
    exit
    ;;
-*) die "不明なオプションです: $1" ;;
esac

WORKSPACE=$(find_workspace_root)
CONTAINER="crane-dev-$(id -u)-$(sha256sum <<<"$WORKSPACE" | head -c 8)-$NETWORK"
HOME_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/crane-dev"
readonly NETWORK WORKSPACE CONTAINER HOME_DIR

case "$1" in
up) ensure_container ;;
down)
    if docker container inspect "$CONTAINER" >/dev/null 2>&1; then
        docker rm --force "$CONTAINER" >/dev/null
    fi
    ;;
shell) run_in_container bash ;;
exec)
    shift
    (($# > 0)) || die "実行するコマンドを指定してください。"
    run_in_container "$@"
    ;;
*) run_in_container "$@" ;;
esac
