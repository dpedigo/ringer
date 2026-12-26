#!/usr/bin/env bash
# container.sh [--build|--sandbox] [-p <path>]... [-e <VAR[=value]>]... [command...]:
# run a command in one of the project's containers, so the host needs only
# podman or docker. The container's image is built when this version of it
# hasn't been yet (several minutes); without a command, that is all.
#
# The default is the emulator's (qemu/Containerfile), which has the emulator
# and every tool the firmware scripts and tests use, and the host's network
# and pids: forwarded ports and pidfiles are the host's.
# --build: the one build.sh runs in (image/Containerfile).
# --sandbox (sandbox.sh): the emulator's, privileged, for bwrap, with the
# host's files read-only at /host and all of the environment passed on, PATH
# as HOST_PATH.
#
# The repository is mounted at its own path, and so is the directory of each
# -p path: paths mean the same inside.
set -euo pipefail
fw="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$fw/.." && pwd)"
die() { echo "container.sh: $*" >&2; exit 1; }
image=qemu paths=() opts=()
while [ $# -gt 0 ]; do
    case "$1" in
        -p) paths+=("$2"); shift 2 ;;
        -e) opts+=(-e "$2"); shift 2 ;;
        --build) image=build; shift ;;
        --sandbox)
            opts+=(--privileged -v /:/host:ro -e HOST_PATH="$PATH")
            while IFS= read -r v; do
                [ "$v" = PATH ] || opts+=(-e "$v")
            done < <(compgen -e)
            shift ;;
        -*) die "unknown option $1" ;;
        *) break ;;
    esac
done
engine=$(command -v podman || command -v docker) || die "needs podman or docker"

# What the image is made from, a hash of which is its tag.
case "$image" in
    build)
        file="$fw/image/Containerfile"
        inputs=("$file" "$fw/requirements.txt")
        # cargo's: podman's network helper looks for libraries in
        # the directories it names, and SELinux reports each try.
        unset LD_LIBRARY_PATH ;;
    qemu)
        file="$fw/qemu/Containerfile"
        inputs=("$file" "$fw/requirements.txt" "$fw/sandbox/mtdshim.c")
        # PAKFS_OWN: files pakfs.sh unpacks here are the caller's.
        opts+=(-i --network host --pid host -e PAKFS_OWN=1
            -e RINGER_QEMU=/opt/qemu/bin/qemu-system-arm)
        # With a terminal, Ctrl-C reaches everything in the container.
        [ -t 0 ] && [ -t 1 ] && opts+=(-t) ;;
esac
name="ringer-$image"
tag="$name:$(cat "${inputs[@]}" | { sha256sum 2>/dev/null || shasum -a 256; } | cut -c1-12)"
built() { "$engine" image inspect "$tag" > /dev/null 2>&1; }
if ! built; then
    log="$fw/work/$name.log"
    mkdir -p "$fw/work"
    exec 9> "$log.lock"
    # macOS has no flock.
    ! command -v flock > /dev/null || flock 9
    if ! built; then
        echo "container.sh: making the container $tag (once; several minutes)" >&2
        "$engine" build -t "$tag" -f "$file" "$fw" > "$log" 2>&1 9>&- ||
            { tail -20 "$log" >&2; die "making the container failed (log: $log)"; }
        # Older versions of the image, and the stage that compiled QEMU (2 GB).
        "$engine" image ls --format '{{.Repository}}:{{.Tag}}' | grep -E "(^|/)$name:" |
            grep -v ":${tag#*:}\$" | xargs -r "$engine" rmi > /dev/null 2>&1 || true
        "$engine" image prune -f --filter "label=ringer=$image" > /dev/null 2>&1 || true
    fi
    exec 9>&-
fi
[ $# -gt 0 ] || exit 0

mounts=(-v "$repo:$repo") seen=" $repo "
for p in "${paths[@]}"; do
    d=$(dirname "$(realpath -m "$p")")
    mkdir -p "$d"
    case "$d/" in "$repo"/*) continue ;; esac
    case "$seen" in *" $d "*) continue ;; esac
    mounts+=(-v "$d:$d") seen+="$d "
done
cwd="$PWD"
case "$cwd/" in "$repo"/*) ;; *) cwd="$repo" ;; esac
# Rootless podman maps the container's root to you; docker needs telling.
[ "$(basename "$engine")" != docker ] || opts+=(--user "$(id -u):$(id -g)" -e HOME=/tmp)
exec "$engine" run --rm --security-opt label=disable "${mounts[@]}" "${opts[@]}" \
    -w "$cwd" "$tag" "$@"
