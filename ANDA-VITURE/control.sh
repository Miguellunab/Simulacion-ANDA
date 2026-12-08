#!/usr/bin/env bash
set -euo pipefail

ros=(docker exec anda-viture-ros /ros_entrypoint.sh ros2)
case "${1:-ayuda}" in
    calibrar|ver_camaras|ocultar_camaras|salir)
        exec timeout 15 "${ros[@]}" service call "/anda/$1" std_srvs/srv/Trigger '{}'
        ;;
    altura)
        if [[ $# != 2 || ! $2 =~ ^[0-9]+([.][0-9]+)?$ ]]; then
            printf 'Uso: bash control.sh altura 1.70\n' >&2
            exit 2
        fi
        height=$2
        [[ $height == *.* ]] || height="$height.0"
        exec timeout 15 "${ros[@]}" param set /anda/visor altura_ocular "$height"
        ;;
    estado)
        exec timeout 15 "${ros[@]}" topic echo /anda/estado --once --full-length
        ;;
    *)
        printf '%s\n' 'Uso: bash control.sh calibrar | ver_camaras | ocultar_camaras | altura 1.70 | estado | salir'
        ;;
esac
