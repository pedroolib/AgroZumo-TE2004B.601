#!/usr/bin/env python3
"""Waypoint on the gradient board (1.19 m square) for the waypoint mode of WaypointLap_Zumo.

Run it on a laptop joined to the "embedded" Wi-Fi network (same ufw rule as lp_tool.py).

  calibrate  Place S3 (center line sensor) of the Zumo on three board points and
             press Enter at each one: (0.10, 0.10), (1.09, 0.10) and (0.10, 1.09),
             in m from the white corner, x along one edge and y along the other.
             Writes tools/board.json (board to camera frame).
  click      Opens the board. Each click sends that point as the waypoint, through
             the Pico 2 W, to the Zumo. Needs matplotlib:
             uv run --with matplotlib tools/waypoint_click.py click
"""
import argparse
import json
import math
import re
import select
import socket
import sys
from pathlib import Path

from lp_tool import ROOT, heading, mean_pose, open_socket, read_defines, read_marker

BOARD_JSON = ROOT / "tools" / "board.json"
POLAR_H = ROOT / "WaypointLap_Zumo" / "polar.h"
BOARD_M = 1.19   # side of the gradient board in the lab, measured on 2026-12-02 (the handout says at least 1.5 m)
CAL_PTS = [(0.10, 0.10), (BOARD_M - 0.10, 0.10), (0.10, BOARD_M - 0.10)]
EDGE_M = 0.06   # a waypoint keeps this far from the board edges, so the whole Zumo stays on the board
CAL_R = (0.75, 1.17)   # GRAY_CAL range: inside it the Zumo also adjusts the radius with the floor reading


def s3_from_marker(x, y, a):
    """S3 position in the camera frame. The marker is behind the turning center, S3 is in front."""
    sign, offset, marker_offset = read_defines()
    ahead = float(re.search(r"#define SENSOR_AHEAD_M\s+(-?[\d.]+)f", POLAR_H.read_text()).group(1))
    h = heading(a, sign, offset)
    return x + (marker_offset + ahead) * math.cos(h), y + (marker_offset + ahead) * math.sin(h)


def board_to_camera(b, x, y):
    return b["o"][0] + x * b["ex"][0] + y * b["ey"][0], b["o"][1] + x * b["ex"][1] + y * b["ey"][1]


def cmd_calibrate(args):
    sock = open_socket(args.port)
    pts = []
    print(f"Listening on UDP {args.port} for marker {args.marker}.")
    for bx, by in CAL_PTS:
        print(f"Place S3 on ({bx:.2f}, {by:.2f}) m. Press Enter to save it.")
        recent = []
        while True:
            ready, _, _ = select.select([sock, sys.stdin], [], [])
            if sock in ready:
                p = read_marker(sock, args.marker)
                if p:
                    recent = (recent + [p])[-10:]
            if sys.stdin in ready:
                sys.stdin.readline()
                if recent:
                    break
                print("No pose of the marker yet. Is the marker in view?")
        pts.append(s3_from_marker(*mean_pose(recent)))
        print(f"  camera x={pts[-1][0]:.3f} y={pts[-1][1]:.3f}")

    # camera = o + x * ex + y * ey. Two edges give ex and ey, so a mirrored camera image also works.
    (x0, y0), (x1, y1), (x2, y2) = pts
    span_x, span_y = CAL_PTS[1][0] - CAL_PTS[0][0], CAL_PTS[2][1] - CAL_PTS[0][1]
    ex = ((x1 - x0) / span_x, (y1 - y0) / span_x)
    ey = ((x2 - x0) / span_y, (y2 - y0) / span_y)
    o = (x0 - CAL_PTS[0][0] * ex[0] - CAL_PTS[0][1] * ey[0], y0 - CAL_PTS[0][0] * ex[1] - CAL_PTS[0][1] * ey[1])
    BOARD_JSON.write_text(json.dumps({"o": o, "ex": ex, "ey": ey}, indent=2))
    scale = (math.hypot(*ex), math.hypot(*ey))
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (ex[0] * ey[0] + ex[1] * ey[1]) / (scale[0] * scale[1])))))
    print(f"White corner at camera x={o[0]:.3f} y={o[1]:.3f}. Axis scale {scale[0]:.3f}, {scale[1]:.3f} "
          f"(1.000 is exact). Angle between axes {angle:.1f} deg (90 is exact).")
    if abs(scale[0] - 1) > 0.05 or abs(scale[1] - 1) > 0.05 or abs(angle - 90) > 5:
        print("WARNING: the points do not match the board. Place S3 again and repeat.")
    print(f"Wrote {BOARD_JSON}")
    c = board_to_camera({"o": o, "ex": ex, "ey": ey}, BOARD_M / 2, BOARD_M / 2)
    print("Tone B drives to the board center. Copy these lines into WaypointLap_Zumo/main.c:")
    for name, v in (("CORNER_X", o[0]), ("CORNER_Y", o[1]), ("CENTER_X", c[0]), ("CENTER_Y", c[1])):
        print(f"#define BOARD_{name}  ({v:.3f}f)")


def cmd_click(args):
    import matplotlib.pyplot as plt

    if not BOARD_JSON.exists():
        sys.exit(f"{BOARD_JSON} is missing. Run calibrate first.")
    board = json.loads(BOARD_JSON.read_text())
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    fig, ax = plt.subplots(figsize=(7, 7))
    n = 300
    grid = [[math.hypot((i + 0.5) * BOARD_M / n, (j + 0.5) * BOARD_M / n) for i in range(n)] for j in range(n)]
    ax.imshow(grid, cmap="gray_r", origin="lower", extent=(0, BOARD_M, 0, BOARD_M), vmin=0, vmax=BOARD_M * 1.5)
    for r in (0.25, 0.5, 0.75, 1.0, 1.25):
        ax.add_patch(plt.Circle((0, 0), r, fill=False, ls=":", color="tab:blue", lw=0.8))
    # White John Deere square in the dark corner of the lab board (6 x 6 in). The line sensors read it as
    # white, so it lies outside the green circles on purpose.
    logo = 0.152
    ax.add_patch(plt.Rectangle((BOARD_M - logo, BOARD_M - logo), logo, logo, facecolor="white", edgecolor="black", lw=1))
    img = plt.imread(ROOT / "tools" / "john_deere_logo.png")
    h = logo * img.shape[0] / img.shape[1]   # keep the aspect of the logo, centered in the square
    y0 = BOARD_M - logo / 2 - h / 2
    # x grows to the left on this plot, so the image starts at the larger x to read the right way.
    ax.imshow(img, extent=(BOARD_M, BOARD_M - logo, y0, y0 + h), zorder=3)
    for r in CAL_R:   # between these two circles the floor reading adjusts the radius at the end
        ax.add_patch(plt.Circle((0, 0), r, fill=False, color="tab:green", lw=2))
    ax.add_patch(plt.Rectangle((EDGE_M, EDGE_M), BOARD_M - 2 * EDGE_M, BOARD_M - 2 * EDGE_M,
                               fill=False, ls="--", color="tab:red", lw=1))   # clicks are accepted inside
    # In the lab the x edge runs to the left of the white corner (calibration point 2), so x grows to
    # the left here: the screen then shows the board as you see it, white corner at the bottom right.
    ax.set(xlim=(BOARD_M, 0), ylim=(0, BOARD_M), xlabel="x (m)", ylabel="y (m)",
           title="Click inside the red square. Green ring: floor adjust (white corner at the bottom right)")
    ax.set_aspect("equal")
    mark, = ax.plot([], [], "rx", ms=12, mew=3)

    def on_click(ev):
        if ev.inaxes is not ax or ev.xdata is None:
            return
        x, y = ev.xdata, ev.ydata
        r, th = math.hypot(x, y), math.atan2(y, x)
        if not (EDGE_M <= x <= BOARD_M - EDGE_M and EDGE_M <= y <= BOARD_M - EDGE_M):
            print(f"Rejected ({x:.2f}, {y:.2f}): keep it {EDGE_M * 100:.0f} cm from the board edges.")
            return
        cx, cy = board_to_camera(board, x, y)
        msg = json.dumps({"waypoint": {"id": args.marker, "x": round(cx, 4), "y": round(cy, 4),
                                       "cx": round(board["o"][0], 4), "cy": round(board["o"][1], 4)}},
                         separators=(",", ":"))   # no spaces: the Pico 2 W searches for "waypoint":{"id":3,
        for _ in range(3):   # UDP can drop a packet
            sock.sendto(msg.encode(), (args.dest, args.port))
        mark.set_data([x], [y])
        ax.set_title(f"Waypoint ({x:.2f}, {y:.2f}) m, r = {r:.2f} m, theta = {math.degrees(th):.0f} deg. Sent"
                     + (" (floor adjust)." if CAL_R[0] <= r <= CAL_R[1] else " (camera only)."))
        fig.canvas.draw_idle()
        print(f"Sent {msg} to {args.dest}:{args.port}")

    fig.canvas.mpl_connect("button_press_event", on_click)
    plt.show()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--marker", type=int, default=3, help="our ArUco id, the Pico 2 W ignores other ids")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("calibrate")
    c = sub.add_parser("click")
    c.add_argument("--dest", default="255.255.255.255", help="Pico 2 W address, or broadcast")
    args = p.parse_args()
    {"calibrate": cmd_calibrate, "click": cmd_click}[args.cmd](args)


if __name__ == "__main__":
    main()
