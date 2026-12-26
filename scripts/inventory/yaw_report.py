"""Create a local plot from a verified hold capture. No serial access."""
import csv
from pathlib import Path
import sys

from audit_hold import audit


def render(folder, output):
    audit(folder)
    with (folder / "serial.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    start = int(rows[0]["before_ns"])
    times = [(int(r["rx_end_ns"]) - start) / 1e9 for r in rows]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="900" height="514" '
           'viewBox="0 0 900 514" font-family="sans-serif" fill="#183047">',
           '<rect width="900" height="514" fill="#f7fafc"/>',
           '<text x="30" y="34" font-size="21" font-weight="bold">P0-B   /   UART1 偏航反馈</text>',
           f'<text x="30" y="60" font-size="14">{len(rows)} 组零速请求与应答 · 横轴为接收时刻（秒） · 两图纵轴量程不同</text>']
    for field, label, top, low, high, color in [
        ("mtr_yaw", "电机相对角", 109, -60, 20, "#b34c21"),
        ("cam_yaw", "相机姿态角", 319, -81.5, -80, "#00766c"),
    ]:
        values = [int(r[field])/100 for r in rows]
        print(field, "start,min,max,end", values[0], min(values), max(values), values[-1],
              "min_at_s", times[values.index(min(values))])
        if min(values) < low or max(values) > high:
            raise ValueError("Update plot scale before rendering this session")
        svg.append(f'<text x="30" y="{top-14}" fill="{color}" font-weight="bold">'
                   f'{label}  {field}     {min(values):.2f}° 至 {max(values):.2f}°</text>')
        for i in range(5):
            y = top + i*35
            tick = high - (high-low)*i/4
            svg.append(f'<path d="M85 {y}h780" stroke="#ccd9e1"/>'
                       f'<text x="75" y="{y+5}" font-size="12" text-anchor="end">{tick:g}°</text>')
        for s in range(0, 61, 10):
            x = 85 + s*13
            svg.append(f'<text x="{x}" y="{top+160}" font-size="13" text-anchor="middle">{s}</text>')
        points = " ".join(f"{85+13*t:.2f},{top+140*(high-v)/(high-low):.2f}" for t,v in zip(times,values))
        svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.6" points="{points}"/>')
    svg.append('<text x="30" y="503" font-size="14">未同步记录底座与画面，无法从回包单独判定运动原因或增稳效果。</text></svg>')
    with output.open("x", encoding="utf-8") as out:
        out.write("\n".join(svg))


if __name__ == "__main__":
    render(Path(sys.argv[1]), Path(sys.argv[2]))
