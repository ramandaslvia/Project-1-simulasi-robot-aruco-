#!/usr/bin/env python3
"""Coba warna LED langsung di Gazebo (simulasi jalan, robot berLED sudah di-spawn).

Contoh:
  python3 led_color.py blue 0 0.2 1       # LED biru menyala dengan warna R=0 G=0.2 B=1
  python3 led_color.py blue 0 0 1         # biru murni
  python3 led_color.py blue 0 0 1 --glow 4   # pendar x4 (lebih terang)
  python3 led_color.py blue 0 0 1 --unlit    # tanpa bayangan/pencahayaan (warna rata)
  python3 led_color.py blue off           # matikan
  python3 led_color.py green 0 1 0
"""
import subprocess
import sys

WORLD = "track_world"
OFF_DIM = {"green": (0.0, 0.25, 0.0), "blue": (0.0, 0.0, 0.3)}


def req(led, rgb, on, glow=1.0, unlit=False):
    c = "{r: %s g: %s b: %s a: 1}" % rgb
    em = "{r: %s g: %s b: %s a: 1}" % tuple(v * glow for v in rgb) if on else "{r: 0 g: 0 b: 0 a: 1}"
    spec = " specular {r: 0 g: 0 b: 0 a: 1}" if led == "blue" else ""
    lit = " lighting: false" if unlit else ""
    return (f'name: "led_{led}_link_visual" parent_name: "led_{led}_link" '
            f"material {{{lit} ambient {c} diffuse {c}{spec} emissive {em} }}")


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in OFF_DIM:
        sys.exit(__doc__)
    args = sys.argv[1:]
    glow, unlit = 1.0, False
    if "--unlit" in args:
        unlit = True
        args.remove("--unlit")
    if "--glow" in args:
        i = args.index("--glow")
        glow = float(args[i + 1])
        del args[i:i + 2]
    led = args[0]
    if args[1] == "off":
        r = req(led, OFF_DIM[led], False, unlit=unlit)
    else:
        rgb = tuple(float(v) for v in args[1:4])
        r = req(led, rgb, True, glow, unlit)
    out = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/visual_config",
                          "--reqtype", "gz.msgs.Visual", "--reptype", "gz.msgs.Boolean",
                          "--timeout", "1500", "--req", r], capture_output=True, text=True)
    print((out.stdout + out.stderr).strip() or "(kosong)")


if __name__ == "__main__":
    main()
