#!/usr/bin/env bash
# Recorrido de banco de una trampa, con registro en banco/ para revisarlo despues.
#
#   tools/banco.sh [puerto]          sube [env:bench_check] y abre el monitor
#   tools/banco.sh monitor [puerto]  solo el monitor de bench_check, sin subir
#   tools/banco.sh trap [puerto]     vuelve a subir [env:trap_pcb] (firmware real)
#   tools/banco.sh gateway [puerto]  convierte la placa en la gateway de la estacion
#
# Sin puerto, usa el unico que haya en /dev/serial/by-id. Con la gateway
# conectada hay dos: pasa el de la trampa (el script los lista).
set -euo pipefail
cd "$(dirname "$0")/.."

mode=bench
if [[ "${1:-}" == "trap" || "${1:-}" == "monitor" || "${1:-}" == "gateway" ]]; then
    mode="$1"
    shift
fi

if command -v pio >/dev/null 2>&1; then
    PIO=pio
else
    PIO="$HOME/.platformio/penv/bin/pio"
fi

port="${1:-}"
if [[ -z "$port" ]]; then
    shopt -s nullglob
    ports=(/dev/serial/by-id/*)
    if (( ${#ports[@]} == 1 )); then
        port="${ports[0]}"
    else
        echo "Hay ${#ports[@]} puertos serie; pasa el de la trampa como argumento:"
        for p in "${ports[@]}"; do echo "  $p -> $(readlink -f "$p")"; done
        exit 1
    fi
fi

# The gateway is the one board with a CP2102 that reports serial 0001; the
# traps use CH340s (1a86). Writing trap firmware to the gateway (5 dic, 8:52)
# leaves the station deaf, so the two are never mixed up here.
GATEWAY_ID="usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001"
real_port="$(readlink -f "$port")"
gateway_port=""
for p in /dev/serial/by-id/${GATEWAY_ID}*; do
    [[ -e "$p" ]] && gateway_port="$(readlink -f "$p")"
done
if [[ "$mode" != "gateway" && -n "$gateway_port" && "$real_port" == "$gateway_port" ]]; then
    echo "Ese puerto es la GATEWAY ($port). No le subo firmware de trampa."
    echo "Conecta la trampa y pasa su puerto (usb-1a86_...)."
    exit 1
fi
if [[ "$mode" == "gateway" && "$real_port" != "$gateway_port" ]]; then
    read -r -p "Ese puerto no es la gateway de siempre (CP2102 0001). ¿Subir firmware de gateway igual? [s/N] " answer
    [[ "$answer" == "s" || "$answer" == "S" ]] || exit 1
fi

mkdir -p banco
stamp="$(date +%Y%m%d-%H%M%S)"
echo "Puerto: $port ($(readlink -f "$port"))"

if [[ "$mode" == "gateway" ]]; then
    "$PIO" run -e gateway -t upload --upload-port "$port" 2>&1 | tee "banco/$stamp-gateway-upload.log"
    echo "Gateway lista. Dejala sola por USB (debe quedar en /dev/ttyUSB0) y abre la estacion."
    exit 0
fi

if [[ "$mode" == "trap" ]]; then
    "$PIO" run -e trap_pcb -t upload --upload-port "$port" 2>&1 | tee "banco/$stamp-trap_pcb-upload.log"
    echo "trap_pcb subido. Conecta la gateway y abre la estacion."
    exit 0
fi

if [[ "$mode" == "bench" ]]; then
    "$PIO" run -e bench_check -t upload --upload-port "$port" 2>&1 | tee "banco/$stamp-upload.log"
    echo
fi
echo "Monitor (registro en banco/$stamp-monitor.log). Pasa un tag; Ctrl+C para salir."
# tee -i: Ctrl+C detiene el monitor, no el registro, asi no se pierde el final.
"$PIO" device monitor -e bench_check -p "$port" 2>&1 | tee -i "banco/$stamp-monitor.log"
