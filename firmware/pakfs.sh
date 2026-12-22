#!/usr/bin/env bash
# pakfs: drive the Reolink firmware unpack/repack chain.
#
#   PAK  --pakler-->  section (UBI)  --ubi_reader-->  files
#   files  --mkfs.ubifs + ubinize-->  section (UBI)  --pakler-->  PAK
#
# The stock updater checks only magic + CRC + board-type + AES (no RSA
# signature), and pakler recomputes the CRC, so a repacked PAK is accepted.
# version.json's forbid_ol_up keeps the updater from writing loader, fdt and
# uboot. Flash only with serial + a NAND backup in hand.
#
# Usage:
#   pakfs.sh list    <pak>
#   pakfs.sh unpack  <pak> <outdir>         # sections + file trees
#   pakfs.sh repack  <pak> <outdir> [<out.pak>]
#       rebuild each section from <outdir>/<name>_tree/ as
#       <outdir>/new_<name>.bin, and splice them into <out.pak> if given.
#
# Section 6 = rootfs, section 7 = app (both UBIFS-in-UBI). SECTION picks
# which: 6 (default), 7, or "6 7" for both in one run.
set -euo pipefail
# Tools live next to this script; <pak>/<outdir> stay relative to the caller.
HERE="$(cd "$(dirname "$0")" && pwd)"
SECTION="${SECTION:-6}"

# UBI geometry for this board (ubireader_utils_info on 06_rootfs.bin).
LEB=126976; PEB=131072; MINIO=2048; SUBPAGE=2048; MAXLEB=239

die() { echo "pakfs: $*" >&2; exit 1; }
# pakler and ubi_reader (requirements.txt), fakeroot and mtd-utils are in both
# containers, which name the first two's place in PAKFS_PY. On the host, run in
# the emulator's; the paths are the arguments after the command.
if [ -z "${PAKFS_PY:-}" ]; then
  args=() opts=()
  for a in "${@:2}"; do
    a="$(realpath -m "$a")"; args+=("$a"); opts+=(-p "$a")
  done
  exec "$HERE/container.sh" "${opts[@]}" -e SECTION="$SECTION" \
    "$HERE/pakfs.sh" "${@:1:1}" "${args[@]}"
fi
PY="$PAKFS_PY"
name() { case "$1" in 6) echo rootfs ;; 7) echo app ;; *) die "no section $1 (6 or 7)" ;; esac; }
for n in $SECTION; do name "$n" > /dev/null; done
section_file() { printf '%s/sections/%02d_%s.bin' "$1" "$2" "$(name "$2")"; }

cmd="${1:-}"; shift || true
case "$cmd" in
  list)
    [ $# -ge 1 ] || die "usage: pakfs.sh list <pak>"
    "$PY/python" -I -m pakler -l "$1" ;;

  unpack)
    [ $# -ge 2 ] || die "usage: pakfs.sh unpack <pak> <outdir>"
    pak="$1"; out="$2"; mkdir -p "$out"
    "$PY/python" -I -m pakler -e "$pak" -d "$out/sections"
    for n in $SECTION; do
      tree="$out/$(name "$n")_tree"
      fakeroot "$PY/ubireader_extract_files" -k -o "$tree" "$(section_file "$out" "$n")"
      # Unpacked as root (rootless podman), the files keep the image's owners,
      # which outside the container are other users' and can't be deleted:
      # PAKFS_OWN=1 (container.sh) makes them the caller's.
      if [ -n "${PAKFS_OWN:-}" ] && [ "$(id -u)" = 0 ]; then chown -R 0:0 "$tree"; fi
    done
    echo "unpacked: $out/sections/ and the trees in $out/ (edit them, then repack)" ;;

  repack)
    [ $# -ge 2 ] || die "usage: pakfs.sh repack <pak> <outdir> [<out.pak>]"
    command -v mkfs.ubifs >/dev/null || die "mkfs.ubifs missing"
    command -v ubinize   >/dev/null || die "ubinize missing"
    pak="$1"; out="$2"; outpak="${3:-}"
    for n in $SECTION; do
      nm=$(name "$n")
      tree=$(echo "$out/${nm}_tree"/*/"$nm")   # ubireader nests <imageseq>/<vol>
      [ -d "$tree" ] || die "no file tree at $tree (run unpack first)"
      # Match the original volume's declared size (ubinize won't take a stray
      # vol_flags=0; omit it for a plain dynamic volume). Match in bash: a pipe
      # into `head` can SIGPIPE the reader, which fails under pipefail.
      sec=$(section_file "$out" "$n")
      info=$("$PY/ubireader_utils_info" -o "$out/ubi-info" "$sec" 2>/dev/null) || true
      [[ $info =~ vol_size=([0-9]+) ]] || die "could not read original vol_size from $sec"
      printf '%s\n' "[$nm]" "mode = ubi" "image = $out/new_$nm.ubifs" \
        "vol_type = dynamic" "vol_id = 0" "vol_name = $nm" \
        "vol_size = ${BASH_REMATCH[1]}" > "$out/ubinize-$nm.ini"
      fakeroot mkfs.ubifs -r "$tree" -m "$MINIO" -e "$LEB" -c "$MAXLEB" -o "$out/new_$nm.ubifs"
      ubinize -o "$out/new_$nm.bin" -m "$MINIO" -p "$PEB" -s "$SUBPAGE" "$out/ubinize-$nm.ini"
    done
    [ -n "$outpak" ] || exit 0
    # pakler replaces one section per run: chain them through $out.
    cur=$pak
    for n in $SECTION; do
      next="$out/step-$n.pak"
      "$PY/python" -I -m pakler -r "$cur" -n "$n" -f "$out/new_$(name "$n").bin" -o "$next"
      cur=$next
    done
    mv "$cur" "$outpak"
    echo "repacked: $outpak"
    "$PY/python" -I -m pakler -l "$outpak" | tail -1 ;;

  *)
    sed -n '2,20p' "$0"; exit 1 ;;
esac
