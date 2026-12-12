
import math
import struct
import time
from ESP_NOW import NODE1_FORMAT, NODE1_SIZE, NODE2_FORMAT, NODE2_SIZE, Node3

PRINT_RX_DATA = True
RX_PRINT_INTERVAL_MS = 0  # 0 = print every valid packet; e.g. 100 = throttle to >=100 ms per node


def _format_mac(host):
    if not host:
        return "unknown"
    try:
        return ":".join("{:02x}".format(b) for b in host)
    except Exception:
        return str(host)


def attach_rx_logger(app, enabled=True, min_interval_ms=0):
    if app.esp is None:
        print("[RX] ESP-NOW is not active; no wireless packets will arrive.")
        return app

    orig_irecv = app.esp.irecv
    last_print_ms = {1: None, 2: None}
    state = {"enabled": enabled}
    app._rx_log_state = state

    def logged_irecv(timeout_ms=0):
        host, msg = orig_irecv(timeout_ms)
        if not state["enabled"] or host is None or not msg:
            return host, msg

        now_ms = time.ticks_ms()
        mac_str = _format_mac(host)

        if len(msg) == NODE1_SIZE and msg[0] == 1:
            node_id, force, imu = struct.unpack(NODE1_FORMAT, msg)
            if math.isfinite(force) and math.isfinite(imu):
                last_t = last_print_ms[1]
                if min_interval_ms <= 0 or last_t is None or time.ticks_diff(now_ms, last_t) >= min_interval_ms:
                    last_print_ms[1] = now_ms
                    print(
                        "[RX N1 from {}] id={} force={:.2f} imu={:.3f}".format(
                            mac_str, node_id, force, imu
                        )
                    )
        elif len(msg) == NODE2_SIZE and msg[0] == 2:
            node_id, seat_cm = struct.unpack(NODE2_FORMAT, msg)
            if math.isfinite(seat_cm):
                last_t = last_print_ms[2]
                if min_interval_ms <= 0 or last_t is None or time.ticks_diff(now_ms, last_t) >= min_interval_ms:
                    last_print_ms[2] = now_ms
                    print(
                        "[RX N2 from {}] id={} seat_cm={:.2f}".format(
                            mac_str, node_id, seat_cm
                        )
                    )
        else:
            print(
                "[RX UNKNOWN from {}] len={} raw={}".format(
                    mac_str, len(msg), msg
                )
            )

        return host, msg

    app.esp.irecv = logged_irecv

    # Optional shell toggle: RX_PRINT=1 or RX_PRINT=0
    orig_handle_command = app.handle_command

    def logged_handle_command(cmd):
        up = cmd.strip().upper().replace(" ", "")
        if up in ("RX_PRINT=1", "RX_PRINT=0"):
            state["enabled"] = up.endswith("1")
            print("[RX] Packet printing:", "ON" if state["enabled"] else "OFF")
            return
        return orig_handle_command(cmd)

    app.handle_command = logged_handle_command
    return app


def main():
    print("========================================")
    print("ERG FORCE CURVE - NODE 3")
    print("========================================")
    app = Node3()
    attach_rx_logger(app, enabled=PRINT_RX_DATA, min_interval_ms=RX_PRINT_INTERVAL_MS)
    try:
        while True:
            app.loop_once()
            time.sleep_ms(5)
    except KeyboardInterrupt:
        app.outputs_off()
        print("\nStopped.")


if __name__ == "__main__":
    main()