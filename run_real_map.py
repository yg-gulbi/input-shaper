"""실물 미로 지도에서 흑백 지도(Nav2)와 벽을 피하는 경로를 만든다. 로봇과 통신하지 않는다.

python3 run_real_map.py                      # maze/real/map_20261218.json → pgm/yaml/미리보기 png
python3 run_real_map.py --from 470,-48       # 임의 BASE XY에서 출발지로 돌아가는 경로
"""
import argparse
import json
from pathlib import Path

from src.planning.real_map import RealMap, length, route

ROOT = Path(__file__).resolve().parent
DEFAULT = ROOT / "maze" / "real" / "map_20261218.json"


def preview(m, routes, path, title):
    from PIL import Image, ImageDraw, ImageFont
    S = 3  # px/mm 격자칸 → 확대
    W, H = m.cols * S, m.rows * S
    img = Image.new("RGB", (W + 360, H + 60), "white")
    d = ImageDraw.Draw(img)
    # 로봇 쪽(아래)에서 본 모습: 화면 위 = +X, 왼쪽 = +Y
    for r in range(m.rows):
        for c in range(m.cols):
            if m.occupied[r][c]:
                x, y = (m.rows - 1 - r) * S, (m.cols - 1 - c) * S
                d.rectangle([x, y + 40, x + S - 1, y + 40 + S - 1], fill="black")

    def px(x, y):
        c, r = (x - m.min_x) / m.res, (y - m.min_y) / m.res
        return (m.rows - r) * S, (m.cols - c) * S + 40

    def font(size):
        for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                  "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"):
            try:
                return ImageFont.truetype(f, size)
            except OSError:
                pass
        return ImageFont.load_default()

    f13, f16 = font(13), font(16)
    d.text((6, 8), title, fill="#182d48", font=f16)
    tx, ty = W + 20, 50
    for name, pts, color in routes:
        d.line([px(*p) for p in pts], fill=color, width=4)
        for p in pts:
            x, y = px(*p)
            d.ellipse([x - 4, y - 4, x + 4, y + 4], fill=color)
        d.text((tx, ty), f"{name} · {length(pts):.0f} mm · 꼭짓점 {len(pts)}", fill=color, font=f16)
        ty += 24
        for i, p in enumerate(pts):
            d.text((tx, ty), f"{i:>2}  X {p[0]:7.1f}  Y {p[1]:7.1f}", fill="#182d48", font=f13)
            ty += 18
        ty += 12
    sx, sy = px(*routes[0][1][0])
    d.ellipse([sx - 19 * S / m.res, sy - 19 * S / m.res, sx + 19 * S / m.res, sy + 19 * S / m.res],
              outline="#d73e47", width=2)
    d.text((6, H + 44), "검정 = 벽·자갈·판 바깥 · 흰색 = 이동 가능 · 아래 = 로봇 쪽, 위 = +X, 왼쪽 = +Y",
           fill="#576f8e", font=f13)
    img.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT)
    parser.add_argument("--resolution", type=float, default=2.0, help="격자 크기 mm")
    parser.add_argument("--from", dest="origin", default=None, help="복귀 경로 시작 BASE 'X,Y' (mm)")
    args = parser.parse_args()

    data = json.loads(args.map.read_text(encoding="utf-8"))
    m = RealMap(data, resolution_mm=args.resolution)
    radius = data["ball_diameter_mm"] / 2
    start = tuple(data["start_base_xyz_mm"][:2])
    goal = m.uv_to_base(*data["goal_uv"])
    out = args.map.parent
    name = args.map.stem
    pgm, yaml = m.write_nav2(out, name)

    go, tight_go = route(m, start, goal, radius)
    origin = tuple(float(v) for v in args.origin.split(",")) if args.origin else goal
    back, tight_back = route(m, origin, start, radius)
    result = {
        "map": str(args.map.relative_to(ROOT) if args.map.is_relative_to(ROOT) else args.map),
        "nav2": [pgm.name, yaml.name],
        "ball_radius_mm": radius,
        "z_mm": data["start_base_xyz_mm"][2],
        "to_goal": {"points": [[round(x, 1), round(y, 1)] for x, y in go], "length_mm": round(length(go), 1),
                    "min_wall_distance_mm": round(m.min_clearance(go), 1),
                    "min_wall_distance_middle_mm": round(m.min_clearance(go[1:-1]), 1),
                    "tight_endpoint": dict(zip(("start", "goal"), tight_go))},
        "to_start": {"points": [[round(x, 1), round(y, 1)] for x, y in back], "length_mm": round(length(back), 1),
                     "min_wall_distance_mm": round(m.min_clearance(back), 1),
                     "min_wall_distance_middle_mm": round(m.min_clearance(back[1:-1]), 1),
                     "tight_endpoint": dict(zip(("start", "goal"), tight_back))},
    }
    (out / f"{name}_routes.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    preview(m, [("출발 → 목표", go, "#2364e8"), ("복귀 → 출발", back, "#e07b16")],
            out / f"{name}_nav.png", "실물 미로 흑백 지도와 경로")
    print(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
