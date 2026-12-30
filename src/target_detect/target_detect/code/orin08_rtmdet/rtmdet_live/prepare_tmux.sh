#!/usr/bin/env bash
set -Eeuo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
session=orin08-rtmdet
if [[ $# -gt 1 || ( $# == 1 && $1 != --detach ) ]]; then
    printf '用法：%s [--detach]\n' "$0" >&2
    exit 2
fi

if ! tmux has-session -t "=$session" 2>/dev/null; then
    pane=$(tmux new-session -d -P -F '#{pane_id}' -s "$session" -n D455-RTMDet \
        'bash --noprofile --norc -i')
    printf -v command 'bash %q new' "$here/start_live.sh"
    tmux send-keys -t "$pane" -l "$command"
fi
if ! tmux list-windows -t "=$session" -F '#{window_name}' | grep -Fxq Record-Bag; then
    pane=$(tmux new-window -d -P -F '#{pane_id}' -t "$session:" -n Record-Bag \
        'bash --noprofile --norc -i')
    printf -v command 'bash %q' "$here/record_annotated.sh"
    tmux send-keys -t "$pane" -l "$command"
fi
tmux set-option -t "$session" mouse on
if [[ ${1:-} == --detach ]]; then
    printf 'tmux attach -t %s\nD455-RTMDet 和 Record-Bag 已准备好，分别按回车启动。\n' "$session"
elif [[ -n ${TMUX:-} ]]; then
    exec tmux switch-client -t "=$session"
else
    exec tmux attach-session -t "=$session"
fi
