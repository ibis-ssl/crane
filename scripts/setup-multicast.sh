#!/usr/bin/env bash
# シミュレータ利用時、SSL Vision/Referee/Tracker のマルチキャストがホスト内で
# 完結するように設定する（simモード専用。realモードでは使用しないこと）。
#
# 1. lo にマルチキャストを有効化し、224.0.0.0/4 の送信経路を lo に向ける。
#    network_mode: host で動く Docker コンテナ同士の multicast 通信を
#    ホスト内で完結させるための前提設定。
# 2. 224.5.23.0/24 (SSL Vision: 224.5.23.2, Game Controller: 224.5.23.1) と
#    224.5.20.0/24 (ロボット feedback: 224.5.20.(100+id)) について、
#    lo 以外のインターフェースへの送出を iptables で強制遮断する。
#    ssl-game-controller 等の一部ツールは送信元アドレスを各インターフェースのIPに
#    明示バインドしてマルチキャストを送信するため、1. のルーティング設定だけでは
#    Wi-Fi/LAN への漏洩を防げない（送信元バインドがルーティングテーブルより優先される）。
#    実際に Wi-Fi アクセスポイントが高頻度マルチキャストで過負荷になり落ちた実績があるため、
#    ルーティングとは独立してパケットフィルタでも確実に遮断する。
#    ホスト内の同一ネームスペースへの配送は IP_MULTICAST_LOOP により
#    物理インターフェースの状態に関わらず継続されるため、lo 以外への送出を
#    遮断するだけでコンテナ間通信は維持される。
#
# --check を付けると、root 権限なしで設定済みかどうかだけを調べる（設定済みなら 0 で終わる）。
# 起動スクリプトはこれで設定済みと分かれば sudo を呼ばない。
#
# 冪等: すでに設定済みならスキップ。OS再起動やdockerネットワークの作り直しで失われるので
# 必要に応じて再実行すること。realモードで起動する際は scripts/restore-real-network.sh で
# 必ず解除すること（残っていると実機Vision/Refereeを受信できなくなる）。
set -euo pipefail

# 224.5.20.0/24 は cm4_sim がロボット feedback を実機と同じ形で再配信する帯。
# 実機では crane は受信専用でこの帯に送出しないが、シミュレータ構成では
# cm4_sim と scenario_test/inject_feedback.py が送出側になる。
readonly MULTICAST_SUBNETS=("224.5.23.0/24" "224.5.20.0/24")
readonly IPTABLES_COMMENT="crane-sim-multicast-confine"

# root 権限なしで、lo 以外への送出が遮断されているかを調べる。
#
# iptables のルールは root でないと読めないので、ルールを読む代わりに実際に送ってみる。
# 起動中の lo 以外の全インターフェースから、各サブネット宛ての空の UDP を 1 個ずつ送り、
# すべて EPERM（OUTPUT チェーンの DROP）で拒否されれば遮断済みと判定する。
# TTL を 0 にするので、遮断されていない場合でもパケットはホストの外へ出ない
# （OUTPUT チェーンは通るが、インターフェースへ渡す前にカーネルが捨てる）。
# 1 つでも送信が通るか、EPERM 以外で失敗したら未設定として扱う。
check_egress_blocked() {
    python3 - "${MULTICAST_SUBNETS[@]}" <<'PYTHON'
import errno
import ipaddress
import os
import socket
import struct
import sys

IFF_UP = 0x1
IFF_LOOPBACK = 0x8

confined = True
for name in sorted(os.listdir("/sys/class/net")):
    with open(f"/sys/class/net/{name}/flags") as f:
        flags = int(f.read(), 16)
    if not flags & IFF_UP or flags & IFF_LOOPBACK:
        continue
    for subnet in sys.argv[1:]:
        destination = str(ipaddress.ip_network(subnet).network_address + 1)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 0)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 0)
            # ip_mreqn: 送出インターフェースを番号で指定する
            sock.setsockopt(
                socket.IPPROTO_IP,
                socket.IP_MULTICAST_IF,
                struct.pack("@4s4si", bytes(4), bytes(4), socket.if_nametoindex(name)),
            )
            sock.sendto(b"", (destination, 9))
            result = "送出できる"
        except OSError as e:
            if e.errno == errno.EPERM:
                continue
            result = f"判定できない ({errno.errorcode.get(e.errno, e.errno)})"
        finally:
            sock.close()
        print(f"  - {name} から {subnet} へ: {result}", file=sys.stderr)
        confined = False
sys.exit(0 if confined else 1)
PYTHON
}

if [[ ${1:-} == "--check" ]]; then
    if ! grep -q MULTICAST < <(ip link show lo); then
        echo "[setup-multicast] 未設定: lo の MULTICAST が無効" >&2
        exit 1
    fi
    if ! grep -q "dev lo" < <(ip route show 224.0.0.0/4); then
        echo "[setup-multicast] 未設定: 224.0.0.0/4 の経路が lo に向いていない" >&2
        exit 1
    fi
    if ! check_egress_blocked; then
        echo "[setup-multicast] 未設定: lo 以外への送出が遮断されていない" >&2
        exit 1
    fi
    echo "[setup-multicast] 設定済み (lo MULTICAST 有効 / 224.0.0.0/4 ルート済み / ${MULTICAST_SUBNETS[*]} 遮断済み)"
    exit 0
fi

# iptables -C はroot権限が無いと「ルール不在」ではなく Permission denied で失敗し、
# 判定を誤って sudo iptables -I が毎回実行され、遮断ルールが際限なく重複追加される。
# 誤判定を防ぐため、設定の適用はスクリプト全体をsudoで実行することを必須にする。
if [[ $EUID -ne 0 ]]; then
    echo "[setup-multicast] root権限が必要です。次のように実行してください: sudo $0" >&2
    exit 1
fi

need_multicast=false
if ! grep -q MULTICAST < <(ip link show lo); then
    need_multicast=true
fi

need_route=false
if ! grep -q "dev lo" < <(ip route show 224.0.0.0/4); then
    need_route=true
fi

missing_subnets=()
for subnet in "${MULTICAST_SUBNETS[@]}"; do
    if ! iptables -C OUTPUT -d "$subnet" ! -o lo -m comment --comment "$IPTABLES_COMMENT" -j DROP 2>/dev/null; then
        missing_subnets+=("$subnet")
    fi
done
need_egress_block=false
if [[ ${#missing_subnets[@]} -gt 0 ]]; then
    need_egress_block=true
fi

if [[ $need_multicast == false && $need_route == false && $need_egress_block == false ]]; then
    echo "[setup-multicast] すでに設定済み (lo MULTICAST 有効 / 224.0.0.0/4 ルート済み / ${MULTICAST_SUBNETS[*]} 遮断済み)"
    exit 0
fi

echo "[setup-multicast] マルチキャスト設定を適用します (sudo が必要)"
if [[ $need_multicast == true ]]; then
    echo "  - lo に MULTICAST フラグを設定"
    sudo ip link set multicast on lo
fi
if [[ $need_route == true ]]; then
    echo "  - 224.0.0.0/4 を lo に向ける"
    sudo ip route replace 224.0.0.0/4 dev lo
fi
for subnet in "${missing_subnets[@]}"; do
    echo "  - ${subnet} の lo 以外への送出を iptables で遮断"
    sudo iptables -I OUTPUT -d "$subnet" ! -o lo -m comment --comment "$IPTABLES_COMMENT" -j DROP
done
echo "[setup-multicast] 完了"
