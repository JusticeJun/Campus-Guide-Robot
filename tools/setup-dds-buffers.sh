#!/usr/bin/env bash
# Check by default. --apply installs one persistent receive-buffer ceiling.
set -euo pipefail

dds_requested_bytes=8388608
dds_ceiling_bytes=16777216
dds_sysctl_file=/etc/sysctl.d/90-campus-dds.conf

usage() {
    printf 'Usage: bash %s [--check|--apply]\n' "${BASH_SOURCE[0]}"
}

dds_mode=${1:---check}
if (( $# > 1 )); then
    usage >&2
    exit 2
fi
case "$dds_mode" in
    --check|--apply) ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

dds_actual_bytes=$(sysctl -n net.core.rmem_max)
if [[ ! "$dds_actual_bytes" =~ ^[0-9]+$ ]]; then
    printf 'Cannot read a numeric net.core.rmem_max.\n' >&2
    exit 1
fi

if [[ "$dds_mode" == --apply ]]; then
    if (( EUID != 0 )); then
        printf 'Use sudo bash %q --apply to install %s.\n' \
            "${BASH_SOURCE[0]}" "$dds_sysctl_file" >&2
        exit 1
    fi
    # Preserve a larger ceiling already chosen for this host.
    if (( dds_actual_bytes > dds_ceiling_bytes )); then
        dds_ceiling_bytes=$dds_actual_bytes
    fi
    dds_temporary_file=$(mktemp)
    trap 'rm -f -- "$dds_temporary_file"' EXIT
    {
        printf '# Campus rover: allow Cyclone DDS to request an 8 MiB image receive buffer.\n'
        printf 'net.core.rmem_max = %s\n' "$dds_ceiling_bytes"
    } > "$dds_temporary_file"
    install -m 0644 -- "$dds_temporary_file" "$dds_sysctl_file"
    sysctl -p "$dds_sysctl_file"
    dds_actual_bytes=$(sysctl -n net.core.rmem_max)
fi

printf 'net.core.rmem_max=%s bytes; Cyclone DDS requests %s bytes.\n' \
    "$dds_actual_bytes" "$dds_requested_bytes"
if (( dds_actual_bytes < dds_requested_bytes )); then
    printf 'WARNING: the kernel caps the DDS receive buffer below the RGB-D setting.\n' >&2
    printf 'Install it with: sudo bash %q --apply\n' "${BASH_SOURCE[0]}" >&2
    exit 1
fi
if [[ "$dds_mode" == --apply ]]; then
    printf 'Persistent setting installed. Restart camera/navigation nodes to recreate their sockets.\n'
fi
