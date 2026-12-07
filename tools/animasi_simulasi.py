"""Simulasi numerik robot (memakai fungsi kontroler yang sama), gambar rinci, dan animasi.

Pakai (dari folder repositori):   python3 tools/animasi_simulasi.py
Hasil: docs/images/fig_*.png dan docs/video/animasi_simulasi.mp4 / .gif
Butuh: pip install numpy matplotlib imageio imageio-ffmpeg pillow
Catatan: ini BUKAN rekaman Gazebo, melainkan simulasi numerik robot ideal dengan tundaan perintah 0,2 detik.
"""
import sys, os, json, csv, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyArrowPatch, Wedge

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import aruco_route_follower_v7 as F

L = json.load(open(os.path.join(ROOT, "worlds", "layout.json")))
route_pts = F.load_route(os.path.join(ROOT, "worlds", "route.csv"))
zones, arena = F.load_zones(os.path.join(ROOT, "worlds", "zones.json"))
OUT = os.path.join(ROOT, "docs", "images") + os.sep
VID = os.path.join(ROOT, "docs", "video") + os.sep
os.makedirs(OUT, exist_ok=True); os.makedirs(VID, exist_ok=True)

# ------------------------------------------------------------------ simulasi numerik
DT, DELAY = 0.05, 0.2
R = F.Route(route_pts)
x, y, yaw = 1.068, -1.052 + 0.023, math.pi / 2          # titik kendali = pusat marker (poros roda)
events_led, events_shot = [], []
t = 0.0
leds = F.LedController("track_world", zones, 0.20, runner=lambda c: None,
                       log=lambda m: events_led.append((t, m)), latch=True)
shots = F.ShotTrigger(zones, 0.20, lambda n, fr, xx, yy, px, d: events_shot.append((t, n, xx, yy, d)), 0.02)
rec = []                      # t, x, y, yaw, v, w, blue, green, fase
queue = [(0.0, 0.0)] * int(DELAY / DT)
finished_at = None
while t < 400:
    leds.update(x, y)
    shots.update(x, y, (0, 0), lambda: np.zeros((2, 2, 3), np.uint8), lambda n: bool(leds.state.get(n)))
    if t < 2.0:
        v, w, fase = 0.04, 0.0, "Kalibrasi arah"                  # maju pelan 2 detik
    else:
        R.update(x, y)
        if R.finished(x, y, 0.02):
            finished_at = t if finished_at is None else finished_at
            v, w, fase = 0.0, 0.0, "Selesai (finis)"
            if t > finished_at + 3.0:
                break
        else:
            dend = math.hypot(R.p[-1][0] - x, R.p[-1][1] - y)
            slow = min(1.0, max(0.35, dend / 0.10))
            v, w = F.control(x, y, yaw, R.lookahead(0.06), 0.05 * slow, 2.0, 1.5)
            fase = "Mengikuti rute"
    queue.append((v, w))
    va, wa = queue.pop(0)
    rec.append((t, x, y, yaw, va, wa, bool(leds.state.get("blue")), bool(leds.state.get("green")), fase))
    x += va * math.cos(yaw) * DT
    y += va * math.sin(yaw) * DT
    yaw = F.wrap(yaw + wa * DT)
    t += DT
rec_a = np.array([r[:8] for r in rec], dtype=float)
print("simulasi selesai:", f"{t:.0f} s,", len(rec), "langkah")
print("LED:", [(round(a, 1), b) for a, b in events_led])
print("screenshot:", [(round(a, 1), n, round(d * 100, 1)) for a, n, _, _, d in events_shot])
end = R.p[-1]
print(f"berhenti di x={x:.3f} y={y:.3f}; titik akhir rute x={end[0]:.3f} y={end[1]:.3f}")

BLUE, GREEN = "#1f4fff", "#1faa1f"

def draw_arena(ax, route=True, zones_on=True, labels=True, pairs=False):
    ax.add_patch(Rectangle((-1.5, -1.5), 3, 3, fc="#eeeeee", ec="#444444", lw=1.5))
    if zones_on:
        for name, pts in L["zones"].items():
            for px_, py_ in pts:
                ax.add_patch(Circle((px_, py_), 0.20, fc={"blue": "#8888ff", "green": "#66cc66"}[name], alpha=0.22, ec="none"))
    if route:
        ax.plot([p[0] for p in route_pts], [p[1] for p in route_pts], color="#e6a800", lw=1.0, ls="--", zorder=2, alpha=0.8)
    for b in L["balls"]:
        ax.add_patch(Circle((b["x"], b["y"]), L["ball_r"], fc=b["color"], ec="black", lw=0.4, zorder=3))
    for b in L["blocks"]:
        ax.add_patch(Rectangle((b["x"] - b["w"] / 2, b["y"] - b["d"] / 2), b["w"], b["d"], fc=b["color"], ec="black", lw=0.6, zorder=3))
    ax.set_xlim(-1.65, 1.65); ax.set_ylim(-1.6, 1.65); ax.set_aspect("equal")

# ------------------------------------------------------------------ gambar 1: lapangan rinci
fig, ax = plt.subplots(figsize=(7.2, 7.2), dpi=200)
draw_arena(ax)
bl = {b["name"]: b for b in L["blocks"]}
for k in range(10):
    a, c = L["balls"][2 * k], L["balls"][2 * k + 1]
    mx, my = (a["x"] + c["x"]) / 2, (a["y"] + c["y"]) / 2
    off = (0.0, 0.0)
    ax.text(mx + (0.17 if k < 3 else (-0.17 if k >= 7 else 0)), my + (0.0 if (k < 3 or k >= 7) else 0.20),
            f"P{k+1}", fontsize=8, fontweight="bold", ha="center", va="center", color="#333333")
# arah rute (panah tiap ~0.5 m)
acc = 0.0
for i in range(1, len(route_pts)):
    d = math.hypot(route_pts[i][0] - route_pts[i - 1][0], route_pts[i][1] - route_pts[i - 1][1]); acc += d
    if acc > 0.55 and i < len(route_pts) - 6:
        acc = 0
        ax.add_patch(FancyArrowPatch(route_pts[i - 2], route_pts[i + 2], arrowstyle="-|>", mutation_scale=9, color="#b07a00", lw=0, zorder=4))
# sumbu koordinat
ax.add_patch(FancyArrowPatch((0, 0), (0.35, 0), arrowstyle="-|>", mutation_scale=10, color="black", lw=1.3))
ax.add_patch(FancyArrowPatch((0, 0), (0, 0.35), arrowstyle="-|>", mutation_scale=10, color="black", lw=1.3))
ax.text(0.40, 0.0, "x", fontsize=9, va="center"); ax.text(0.0, 0.42, "y (depan)", fontsize=9, ha="center")
ax.plot([0], [0], "ko", ms=3); ax.text(0.04, -0.09, "(0, 0) pusat arena", fontsize=7.5)
# kotak jangkauan kamera
cov = 2 * 3.5 * math.tan(0.92 / 2)
ax.add_patch(Rectangle((-cov / 2, -cov / 2), cov, cov, fill=False, ec="#7a4aa5", lw=0.9, ls=":"))
ax.text(-1.78, -1.73, f"Jangkauan kamera atas ≈ {cov:.2f} m (garis titik-titik)", fontsize=7, color="#7a4aa5", va="bottom")
# start & finis
sx, sy = L["start"]
ax.add_patch(FancyArrowPatch((sx, sy), (sx, sy + 0.28), arrowstyle="-|>", mutation_scale=12, color="black", lw=1.6, zorder=5))
ax.annotate(f"START robot\n({sx:.2f}; {sy:.2f}) m, hadap +y", (sx, sy), (0.2, -0.55), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.8))
ex, ey = route_pts[-1]
ax.plot([ex], [ey], marker="*", color="#d4003c", ms=11, zorder=6)
ax.annotate(f"FINIS (titik akhir rute)\n({ex:.2f}; {ey:.2f}) m", (ex, ey), (-0.45, -1.40), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.8))
for nm, lab, pos in (("balok_biru", "Balok biru kecil\nZona LED biru", (-1.45, -0.55)), ("balok_hijau", "Balok hijau\nZona LED hijau", (-1.45, -1.40))):
    b = bl[nm]
    ax.annotate(f"{lab}\n({b['x']:.2f}; {b['y']:.2f}) m", (b["x"], b["y"]), pos, fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.8))
b = bl["balok_start"]
ax.annotate("Balok start/finis (biru)\n+ 3 bola biru", (b["x"], b["y"]), (0.55, -1.02 - 0.55), fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.8))
ax.text(-1.78, 1.76, "P1…P10 = pasangan bola berurutan sesuai arah rute (berlawanan arah jarum jam)\nHijau = kanan arah jalan, Merah = kiri | panah oranye = arah rute | lingkaran = zona LED (20 cm)",
        fontsize=7, va="top")
ax.set_xlim(-1.82, 1.82); ax.set_ylim(-1.78, 1.78)
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.grid(alpha=0.2)
fig.tight_layout(); fig.savefig(OUT + "fig_lapangan_detail.png"); plt.close(fig)

# ------------------------------------------------------------------ gambar 2: celah di antara bola
fig, ax = plt.subplots(figsize=(7.4, 6.2), dpi=200)
ax.set_xlim(-17, 17); ax.set_ylim(-14.5, 14.5); ax.set_aspect("equal")
for sgn, colr in ((-1, "#1faa1f"), (1, "#d01010")):
    ax.add_patch(Circle((0, sgn * 10), 3, fc=colr, ec="black", zorder=3)); ax.plot([0], [sgn * 10], "k.", ms=3, zorder=4)
ax.add_patch(Rectangle((-5.6, -4.5), 12.3, 9.0, fc="none", ec="black", lw=1.0, ls="--", zorder=2))
ax.add_patch(Rectangle((-5.6, -4.0), 12.3, 8.0, fc="#555555", ec="black", lw=1.2, alpha=0.9, zorder=2))
for sgn in (-1, 1):
    ax.add_patch(Rectangle((2.3 - 2.0, sgn * 4.2 - 0.25), 4.0, 0.5, fc="#222222", ec="black", zorder=3))
ax.add_patch(Rectangle((2.3 - 4.75, -4.75), 9.5, 9.5, fill=False, ec="#7a4aa5", lw=1.2, ls=":", zorder=4))
ax.add_patch(Rectangle((2.3 - 4.0, -4.0), 8.0, 8.0, fc="white", ec="black", lw=0.8, alpha=0.95, zorder=4))
ax.text(2.3, 0, "ArUco\n8 cm", ha="center", va="center", fontsize=8, zorder=5)
ax.add_patch(FancyArrowPatch((9.5, 0), (14.5, 0), arrowstyle="-|>", mutation_scale=12, color="black"))
ax.text(12.0, 1.0, "arah maju", ha="center", fontsize=8)
ax.annotate("", (-9.5, -7), (-9.5, 7), arrowprops=dict(arrowstyle="<->", lw=1.0))
ax.text(-10.2, 0, "celah bersih ≈ 14 cm", rotation=90, va="center", ha="right", fontsize=8)
ax.annotate("", (-14.5, -10), (-14.5, 10), arrowprops=dict(arrowstyle="<->", lw=1.0))
ax.text(-15.2, 0, "jarak pusat bola 20 cm", rotation=90, va="center", ha="right", fontsize=8)
ax.text(3.8, 10.0, "bola Ø 6 cm", fontsize=8, va="center")
ax.text(-5.6, -6.0, "badan 12,3 × 8 cm", fontsize=8, va="center")
ax.text(7.6, 5.7, "roda luar ≈ 9 cm\n(perkiraan)", fontsize=8, va="center")
ax.text(9.4, -2.8, "pelat marker 9,5 cm\n(di atas tinggi bola)", fontsize=8, color="#7a4aa5", va="center")
ax.annotate("sisa ≈ 2,5 cm per sisi", (4.5, -5.75), (8.0, -8.2), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.8))
ax.set_xticks([]); ax.set_yticks([]); ax.set_title("Tampak atas: robot di tengah dua bola (perkiraan ukuran dalam cm)", fontsize=9.5)
fig.tight_layout(); fig.savefig(OUT + "fig_celah.png"); plt.close(fig)

# ------------------------------------------------------------------ gambar 3: geometri kamera
fig, ax = plt.subplots(figsize=(7.4, 5.0), dpi=200)
ax.set_xlim(-3.3, 3.3); ax.set_ylim(-0.55, 4.25); ax.set_aspect("equal")
ax.plot([-1.5, 1.5], [0, 0], lw=4, color="#888888"); ax.text(0, 0.1, "arena 3,0 m", ha="center", fontsize=8)
ax.add_patch(Rectangle((-0.12, 3.5), 0.24, 0.16, fc="#333333"))
half = cov / 2
ax.plot([0, -half], [3.5, 0], color="#7a4aa5", lw=1.0); ax.plot([0, half], [3.5, 0], color="#7a4aa5", lw=1.0)
ax.annotate("", (-half, -0.14), (half, -0.14), arrowprops=dict(arrowstyle="<->", lw=0.9, color="#7a4aa5"))
ax.text(0, -0.30, f"jangkauan di lantai ≈ {cov:.2f} m", ha="center", fontsize=8, color="#7a4aa5")
ax.text(0.15, 3.58, "kamera atas, z = 3,5 m", fontsize=8, va="center")
ax.annotate("", (0.0, 0.0), (0.0, 3.5), arrowprops=dict(arrowstyle="<->", lw=0.9)); ax.text(0.07, 1.4, "3,5 m", fontsize=8)
ax.text(0.0, 2.55, f"FOV horizontal 0,92 rad (≈ {math.degrees(0.92):.0f}°)", ha="center", fontsize=8, color="#7a4aa5",
        bbox=dict(fc="white", ec="none", pad=1.5))
ax.add_patch(Rectangle((0.78, 0.0), 0.12, 0.08, fc="#555555")); ax.add_patch(Rectangle((0.78, 0.126), 0.12, 0.01, fc="black"))
ax.annotate("marker di tinggi 0,131 m\n→ jarak ke kamera 3,369 m", (0.9, 0.131), (1.5, 1.1), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.7))
ax.text(-3.2, 4.2, "Skala di bidang marker:\n  m/piksel = 2 · (3,5 − 0,131) · tan(0,92/2) / 1000 ≈ 3,34 mm/piksel\nx = (cx − 500) · m/piksel,   y = (500 − cy) · m/piksel",
        fontsize=7.5, va="top")
ax.set_xticks([]); ax.set_yticks([]); ax.set_title("Tampak samping: geometri kamera atas (tidak sesuai skala vertikal)", fontsize=9.5)
fig.tight_layout(); fig.savefig(OUT + "fig_kamera.png"); plt.close(fig)

# ------------------------------------------------------------------ gambar 4: pure pursuit
fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=200)
pts = np.array([(0, 0), (0.1, 0.0), (0.2, 0.03), (0.3, 0.09), (0.4, 0.17), (0.5, 0.27)])
ax.plot(pts[:, 0], pts[:, 1], color="#e6a800", lw=2, label="rute")
rx, ry, rth = 0.12, -0.05, math.radians(20)
ax.add_patch(Polygon([(rx + 0.04 * math.cos(rth) - 0.03 * math.sin(rth), ry + 0.04 * math.sin(rth) + 0.03 * math.cos(rth)),
                      (rx + 0.04 * math.cos(rth) + 0.03 * math.sin(rth), ry + 0.04 * math.sin(rth) - 0.03 * math.cos(rth)),
                      (rx - 0.04 * math.cos(rth) + 0.03 * math.sin(rth), ry - 0.04 * math.sin(rth) - 0.03 * math.cos(rth)),
                      (rx - 0.04 * math.cos(rth) - 0.03 * math.sin(rth), ry - 0.04 * math.sin(rth) + 0.03 * math.cos(rth))], fc="#444444"))
tx, ty = 0.3, 0.09
ax.plot([rx, tx], [ry, ty], "--", color="#1f4fff"); ax.plot([tx], [ty], "o", color="#1f4fff")
ax.add_patch(FancyArrowPatch((rx, ry), (rx + 0.2 * math.cos(rth), ry + 0.2 * math.sin(rth)), arrowstyle="-|>", mutation_scale=10, color="black"))
ang_t = math.atan2(ty - ry, tx - rx)
ax.add_patch(Wedge((rx, ry), 0.12, math.degrees(rth), math.degrees(ang_t), fc="#ffcccc", ec="#d01010"))
ax.text(rx + 0.13, ry + 0.07, "α", fontsize=11, color="#d01010")
ax.text(tx + 0.01, ty - 0.035, "titik tujuan\n(0,06 m di depan)", fontsize=8, color="#1f4fff")
ax.text(rx - 0.05, ry - 0.075, "robot (x, y, yaw)", fontsize=8)
ax.text(0.0, 0.33, "α = arah ke titik tujuan − arah robot\nv = vmax · cos²(α) · pelambatan,   v = 0 jika |α| > 0,8 rad\nω = 2,0 · α   (dibatasi ±1,5 rad/s)\npelambatan = batas(jarak ke ujung rute / 0,10 m; 0,35 … 1)",
        fontsize=8, va="top")
ax.set_xlim(-0.1, 0.62); ax.set_ylim(-0.15, 0.36); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
ax.set_title("Prinsip pengendali jalur (pure pursuit)", fontsize=9)
fig.tight_layout(); fig.savefig(OUT + "fig_pure_pursuit.png"); plt.close(fig)

# ------------------------------------------------------------------ gambar 5: garis waktu LED & screenshot
fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.5, 4.8), dpi=200, gridspec_kw={"width_ratios": [1.0, 1.1]})
draw_arena(a1, route=False, zones_on=True)
a1.set_xlim(-1.55, 1.55); a1.set_ylim(-1.55, 1.55)
st = np.where(rec_a[:, 6] + rec_a[:, 7] == 0, 0, np.where(rec_a[:, 7] == 0, 1, 2))
cols = {0: "#888888", 1: BLUE, 2: "#0a8a8a"}
for i in range(len(rec_a) - 1):
    a1.plot(rec_a[i:i + 2, 1], rec_a[i:i + 2, 2], color=cols[st[i]], lw=2.0, zorder=4)
for tt, nm, xx, yy, d in events_shot:
    a1.plot([xx], [yy], marker="s", color="#d4003c", ms=8, zorder=6)
    a1.annotate("screenshot\n" + ("balok biru" if nm == "blue" else "balok hijau"), (xx, yy), (xx + 0.15, yy + (0.35 if nm == "blue" else -0.3)), fontsize=7.5,
                arrowprops=dict(arrowstyle="->", lw=0.7))
a1.set_title("Jejak robot (simulasi numerik)\nabu-abu: LED mati | biru: LED biru | hijau-biru: keduanya", fontsize=8.5)
a1.set_xticks([]); a1.set_yticks([])
tt = rec_a[:, 0]
spd = rec_a[:, 4]
a2.plot(tt, spd * 100, color="black", lw=1.2)
a2.set_xlabel("waktu (detik)"); a2.set_ylabel("kecepatan maju (cm/s)"); a2.grid(alpha=0.3)
for tev, msg in events_led:
    if "MENYALA" in msg:
        nm = "LED biru" if "blue" in msg else "LED hijau"
        a2.axvline(tev, color=BLUE if "blue" in msg else GREEN, ls="--", lw=1)
        if "blue" in msg:
            a2.text(tev - 1.5, 3.0, f"{nm} menyala\n(t = {tev:.0f} s)", fontsize=7.5, color=BLUE, va="top", ha="right")
        else:
            a2.text(tev + 1.5, 2.2, f"{nm} menyala\n(t = {tev:.0f} s)", fontsize=7.5, color=GREEN, va="top", ha="left")
for tev, nm, xx, yy, d in events_shot:
    a2.plot([tev], [spd[min(int(tev / DT), len(spd) - 1)] * 100], marker="s", color="#d4003c")
a2.axvspan(0, 2.0, color="#ffe9a0", alpha=0.6); a2.text(1.0, 1.2, "kalibrasi", rotation=90, fontsize=7.5, ha="center")
a2.set_ylim(0, 5.6); a2.set_title("Profil kecepatan dan kejadian (kotak merah = screenshot)", fontsize=8.5)
fig.tight_layout(); fig.savefig(OUT + "fig_timeline.png"); plt.close(fig)
print("gambar rinci selesai")

if os.environ.get("SKIP_VIDEO"):
    sys.exit(0)
# ------------------------------------------------------------------ animasi
import imageio.v2 as imageio
SPEED, FPS = 8, 20
step = int(round(SPEED / FPS / DT))                 # langkah simulasi per frame
frames_idx = list(range(0, len(rec_a), step)) + [len(rec_a) - 1] * 25
fig = plt.figure(figsize=(6.4, 6.8), dpi=100)
ax = fig.add_axes([0.02, 0.02, 0.96, 0.86])
draw_arena(ax, route=True, zones_on=True)
ax.set_xticks([]); ax.set_yticks([])
trail, = ax.plot([], [], color="#d000d0", lw=1.6, zorder=5)
body = Polygon([(0, 0)] * 4, closed=True, fc="#222222", ec="black", zorder=7); ax.add_patch(body)
head, = ax.plot([], [], color="white", lw=1.5, zorder=8)
ledb = Circle((0, 0), 0.028, fc="#222a66", ec="black", zorder=9); ledg = Circle((0, 0), 0.028, fc="#224422", ec="black", zorder=9)
ax.add_patch(ledb); ax.add_patch(ledg)
title = fig.text(0.5, 0.965, "Animasi simulasi numerik (BUKAN rekaman Gazebo)", ha="center", fontsize=11, fontweight="bold")
sub = fig.text(0.5, 0.935, "logika kontroler sama dengan program asli: pure pursuit, LED permanen, screenshot di titik terdekat", ha="center", fontsize=7.5)
clock = fig.text(0.03, 0.895, "", fontsize=9, va="center")
fase_t = fig.text(0.97, 0.895, "", fontsize=9, va="center", ha="right")
ax.add_patch(Rectangle((0.9, 1.04), 0.66, 0.50, transform=ax.transData, fc="white", ec="#444444", alpha=0.9, zorder=10)) if False else None
pan_b = Circle((-1.50, 1.52), 0.065, fc="#222a66", ec="black", zorder=11); pan_g = Circle((-1.50, 1.36), 0.065, fc="#224422", ec="black", zorder=11)
ax.add_patch(pan_b); ax.add_patch(pan_g)
txt_b = ax.text(-1.40, 1.52, "LED BIRU: mati", fontsize=8, va="center", zorder=11); txt_g = ax.text(-1.40, 1.36, "LED HIJAU: mati", fontsize=8, va="center", zorder=11)
flash = Rectangle((-1.65, -1.6), 3.3, 3.25, fc="white", alpha=0.0, zorder=12); ax.add_patch(flash)
flash_txt = ax.text(0, 0.0, "", ha="center", va="center", fontsize=16, fontweight="bold", color="#d4003c", zorder=13)
shot_frames = [(int(te / DT) // step, nm) for te, nm, _, _, _ in events_shot]
FLASH_N = 10
out_frames = []
for fi, i in enumerate(frames_idx):
    tt_, xx, yy, th, vv, ww, bb, gg = rec_a[i]
    bx, by = xx - 0.023 * math.cos(th), yy - 0.023 * math.sin(th)       # pusat bodi (base_link)
    c, s_ = math.cos(th), math.sin(th)
    body.set_xy([(bx + px_ * c - py_ * s_, by + px_ * s_ + py_ * c) for px_, py_ in ((-0.056, -0.04), (0.067, -0.04), (0.067, 0.04), (-0.056, 0.04))])
    head.set_data([bx, bx + 0.09 * c], [by, by + 0.09 * s_])
    trail.set_data(rec_a[:i + 1, 1], rec_a[:i + 1, 2])
    ledb.set_center((bx - 0.045 * c + 0.02 * s_, by - 0.045 * s_ - 0.02 * c)); ledg.set_center((bx - 0.045 * c - 0.02 * s_, by - 0.045 * s_ + 0.02 * c))
    for circ, on, col, off in ((ledb, bb, "#2a5bff", "#222a66"), (ledg, gg, "#22dd22", "#224422")):
        circ.set_facecolor(col if on else off)
    pan_b.set_facecolor("#2a5bff" if bb else "#222a66"); pan_g.set_facecolor("#22dd22" if gg else "#224422")
    txt_b.set_text("LED BIRU: MENYALA" if bb else "LED BIRU: mati"); txt_g.set_text("LED HIJAU: MENYALA" if gg else "LED HIJAU: mati")
    clock.set_text(f"t = {tt_:5.1f} s  (video {SPEED}x)   v = {vv*100:3.1f} cm/s")
    fase_t.set_text(rec[i][8])
    a_ = 0.0; msg = ""
    for sf, nm in shot_frames:
        if 0 <= fi - sf < FLASH_N:
            a_ = 0.55 * (1 - (fi - sf) / FLASH_N); msg = "SCREENSHOT\n" + ("BALOK BIRU" if nm == "blue" else "BALOK HIJAU")
    flash.set_alpha(a_); flash_txt.set_text(msg)
    fig.canvas.draw()
    out_frames.append(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
plt.close(fig)
print("frame:", len(out_frames), out_frames[0].shape)
imageio.mimsave(VID + "animasi_simulasi.mp4", out_frames, fps=FPS, codec="libx264", quality=7, macro_block_size=1, pixelformat="yuv420p")
from PIL import Image
gif = [Image.fromarray(f).resize((480, 510), Image.LANCZOS) for f in out_frames[::2]]
gif[0].save(VID + "animasi_simulasi.gif", save_all=True, append_images=gif[1:], duration=int(1000 / (FPS / 2)), loop=0, optimize=True, disposal=2)
print("video dan gif selesai")
